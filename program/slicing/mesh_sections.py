"""Trace scalar level sections on indexed triangle meshes for isosurface paths."""

import math

import numpy as np


def _snapped_offset(values, level):
    offset = np.asarray(values, dtype=float) - level
    offset[np.abs(offset) <= 8 * math.ulp(level)] = 0
    return offset


def _side(offset):
    return np.sign(offset).astype(np.int8)


def _face_plane_cuts(triangles, side):
    """Return faces with two plane cuts and their sorted vertex-pair nodes.

    A zero vertex is represented by the node ``(vertex, vertex)``. A crossing
    edge is represented by its sorted endpoint indices. Coplanar face indices
    are returned separately so callers can apply their own plateau rules.
    """
    faces = np.asarray(triangles, dtype=np.intp).reshape(-1, 3)
    if not len(faces):
        empty_ids = np.empty(0, dtype=np.intp)
        empty_pairs = np.empty((0, 2), dtype=np.intp)
        return empty_ids, empty_pairs, empty_pairs, empty_ids

    ends = np.roll(faces, -1, axis=1)
    start_side = side[faces]
    end_side = side[ends]
    zero = start_side == 0
    cuts = zero | (start_side * end_side < 0)
    face_ids = np.flatnonzero(cuts.sum(axis=1) == 2)
    coplanar_ids = np.flatnonzero(np.all(start_side == 0, axis=1))
    if not len(face_ids):
        empty_pairs = np.empty((0, 2), dtype=np.intp)
        return face_ids, empty_pairs, empty_pairs, coplanar_ids

    cut_rows, cut_cols = np.nonzero(cuts[face_ids])
    selected = faces[face_ids]
    a = selected[cut_rows, cut_cols]
    b = selected[cut_rows, (cut_cols + 1) % 3]
    zero_a = side[a] == 0
    lo = np.where(zero_a, a, np.minimum(a, b))
    hi = np.where(zero_a, a, np.maximum(a, b))
    pairs = np.column_stack((lo, hi)).reshape(-1, 2, 2)
    first, second = pairs[:, 0], pairs[:, 1]
    swap = _pair_less(second, first)
    first, second = np.where(swap[:, None], second, first), np.where(swap[:, None], first, second)
    return face_ids, first, second, coplanar_ids


def _pair_less(left, right):
    return (left[:, 0] < right[:, 0]) | (
        (left[:, 0] == right[:, 0]) & (left[:, 1] < right[:, 1])
    )


def _canonical_segments(first, second):
    """Sort both segment endpoints and each endpoint's vertex pair."""
    swap = _pair_less(second, first)
    low = np.where(swap[:, None], second, first)
    high = np.where(swap[:, None], first, second)
    return np.column_stack((low[:, 0], low[:, 1], high[:, 0], high[:, 1]))


def _pair_keys(pairs, vertex_count):
    if not len(pairs):
        return np.empty(0, dtype=np.int64)
    return pairs[:, 0].astype(np.int64) * max(int(vertex_count), 1) + pairs[:, 1]


def _group_keys(first, second):
    """Return sorted first-occurrence indices and inverse IDs for two key arrays."""
    order = np.lexsort((second, first))
    first = first[order]
    second = second[order]
    unique_mask = np.r_[
        True,
        (first[1:] != first[:-1]) | (second[1:] != second[:-1]),
    ]
    inverse = np.empty(len(order), dtype=np.intp)
    inverse[order] = np.cumsum(unique_mask) - 1
    return order[unique_mask], inverse


def _pair_coordinates(pairs, positions, offset, plane_z=None):
    if not len(pairs):
        return np.empty((0, 3), dtype=float)
    lo, hi = pairs[:, 0], pairs[:, 1]
    same = lo == hi
    divisor = offset[lo] - offset[hi]
    fraction = np.divide(offset[lo], divisor, out=np.zeros(len(pairs)), where=~same)
    coordinates = positions[lo] + fraction[:, None] * (positions[hi] - positions[lo])
    if plane_z is not None:
        coordinates[:, 2] = plane_z
    return coordinates


def _pair_field(pairs, values, offset, shift=0.0):
    if not len(pairs):
        return np.empty(0, dtype=float)
    lo, hi = pairs[:, 0], pairs[:, 1]
    same = lo == hi
    divisor = offset[lo] - offset[hi]
    fraction = np.divide(offset[lo], divisor, out=np.zeros(len(pairs)), where=~same)
    return (1 - fraction) * values[lo] + fraction * values[hi] - shift


def _descriptor_less(left, right):
    """Lexicographic comparison for padded four-column node descriptors."""
    result = np.zeros(len(left), dtype=bool)
    decided = np.zeros(len(left), dtype=bool)
    for column in range(4):
        different = ~decided & (left[:, column] != right[:, column])
        result |= different & (left[:, column] < right[:, column])
        decided |= different
    return result


def _stitch_indexed(edges, coordinates):
    """Trace paths with integer adjacency arrays while preserving node order."""
    coordinates = np.asarray(coordinates, dtype=float).reshape(-1, 3)
    edge_array = np.asarray(edges, dtype=np.intp).reshape(-1, 2)
    if not len(edge_array):
        return []
    node_count = len(coordinates)
    node_span = max(node_count, 1)
    low = np.minimum(edge_array[:, 0], edge_array[:, 1])
    high = np.maximum(edge_array[:, 0], edge_array[:, 1])
    valid = low != high
    if not valid.any():
        return []
    keys = np.unique(low[valid].astype(np.int64) * node_span + high[valid])
    edge_array = np.column_stack((keys // node_span, keys % node_span))

    degree = np.bincount(edge_array.ravel(), minlength=node_count)
    starts = np.cumsum(degree) - degree
    ends = starts + degree
    source = np.concatenate((edge_array[:, 0], edge_array[:, 1]))
    neighbor = np.concatenate((edge_array[:, 1], edge_array[:, 0]))
    edge_at = np.concatenate((np.arange(len(edge_array)), np.arange(len(edge_array))))
    order = np.lexsort((neighbor, source))
    neighbor = neighbor[order]
    edge_at = edge_at[order]
    unused = np.ones(len(edge_array), dtype=bool)
    paths = []

    def trace(start, next_node, edge_id):
        path = [start]
        current = start
        while True:
            unused[edge_id] = False
            if next_node == start:
                closed = True
                break
            path.append(next_node)
            if degree[next_node] != 2:
                closed = False
                break
            slot = starts[next_node]
            if neighbor[slot] != current:
                following = neighbor[slot]
                next_edge = edge_at[slot]
            else:
                following = neighbor[slot + 1]
                next_edge = edge_at[slot + 1]
            current, next_node, edge_id = next_node, following, next_edge
        paths.append({
            "closed": closed,
            "points": coordinates[path].ravel().tolist(),
        })

    for node in np.flatnonzero(degree != 2):
        for slot in range(starts[node], ends[node]):
            edge_id = edge_at[slot]
            if unused[edge_id]:
                trace(node, neighbor[slot], edge_id)
    for edge_id in np.flatnonzero(unused):
        if not unused[edge_id]:
            continue
        start, next_node = edge_array[edge_id]
        trace(start, next_node, edge_id)
    return paths


def _extract_paths(positions, triangles, values, level, plane_z=None):
    positions = np.asarray(positions, dtype=float).reshape(-1, 3)
    triangles = np.asarray(triangles, dtype=np.intp).reshape(-1, 3)
    offset = _snapped_offset(values, level)
    side = _side(offset)
    face_ids, first, second, coplanar_ids = _face_plane_cuts(triangles, side)

    if len(face_ids):
        segments = _canonical_segments(first, second)
    else:
        segments = np.empty((0, 4), dtype=np.intp)

    if len(coplanar_ids):
        coplanar = np.unique(np.sort(triangles[coplanar_ids], axis=1), axis=0)
        plateau_edges = np.vstack((
            coplanar[:, :2],
            coplanar[:, 1:3],
            coplanar[:, [0, 2]],
        ))
        plateau_edges, counts = np.unique(plateau_edges, axis=0, return_counts=True)
        usable = plateau_edges[:, 0] != plateau_edges[:, 1]
        interior = plateau_edges[(counts > 1) & usable]
        boundary = plateau_edges[(counts == 1) & usable]
        if len(interior) and len(segments):
            interior_rows = np.column_stack((
                interior[:, 0], interior[:, 0], interior[:, 1], interior[:, 1],
            ))
            combined = np.vstack((segments, interior_rows))
            unique, inverse = np.unique(combined, axis=0, return_inverse=True)
            removed = np.zeros(len(unique), dtype=bool)
            removed[inverse[len(segments):]] = True
            segments = segments[~removed[inverse[:len(segments)]]]
        if len(boundary):
            boundary_rows = np.column_stack((
                boundary[:, 0], boundary[:, 0], boundary[:, 1], boundary[:, 1],
            ))
            segments = np.vstack((segments, boundary_rows)) if len(segments) else boundary_rows
        if len(segments):
            segments = np.unique(segments, axis=0)

    if not len(segments):
        return []
    endpoints = np.stack((segments[:, :2], segments[:, 2:]), axis=1).reshape(-1, 2)
    nodes = np.unique(endpoints, axis=0)
    vertex_count = len(positions)
    point_ids = np.searchsorted(_pair_keys(nodes, vertex_count),
                                _pair_keys(endpoints, vertex_count))
    point_ids = point_ids.reshape(-1, 2)
    coordinates = _pair_coordinates(nodes, positions, offset, plane_z)
    keep = ~np.all(coordinates[point_ids[:, 0]] == coordinates[point_ids[:, 1]], axis=1)
    return _stitch_indexed(point_ids[keep], coordinates)
