"""Estimate overhang along isosurface outlines from local surface normals."""

import math

import numpy as np
from scipy.spatial import cKDTree


DEFAULT_OVERHANG_THRESHOLD_DEG = 60.0
_NEIGHBOR_TRIANGLES = 24
_OUTLINE_SAMPLES_PER_EDGE = 3
_QUERY_BATCH = 4096
_EPS = 1e-12


def _face_normals(positions, triangles):
    corners = positions[triangles]
    cross = np.cross(
        corners[:, 1] - corners[:, 0],
        corners[:, 2] - corners[:, 0],
    )
    double_area = np.linalg.norm(cross, axis=1)
    unit = np.divide(
        cross,
        double_area[:, None],
        out=np.zeros_like(cross),
        where=double_area[:, None] > _EPS,
    )
    return cross, unit, double_area


def _model_surface_data(positions, triangles):
    positions = np.asarray(positions, dtype=float).reshape(-1, 3)
    triangles = np.asarray(triangles, dtype=np.intp).reshape(-1, 3)
    _, face_normals, _ = _face_normals(positions, triangles)
    triangle_positions = positions[triangles]
    centers = triangle_positions.mean(axis=1)
    return {
        "triangles": triangles,
        "triangle_positions": triangle_positions,
        "tree": cKDTree(centers),
        "face_normals": face_normals,
    }


def _isosurface_outline(layer):
    positions = np.asarray(layer["positions"], dtype=float).reshape(-1, 3)
    triangles = np.asarray(layer["triangles"], dtype=np.intp).reshape(-1, 3)
    _, face_unit, double_area = _face_normals(positions, triangles)
    all_edges = np.concatenate((
        triangles[:, [0, 1]],
        triangles[:, [1, 2]],
        triangles[:, [2, 0]],
    ))
    face_ids = np.tile(np.arange(len(triangles), dtype=np.intp), 3)
    sorted_edges = np.sort(all_edges, axis=1)
    edges, first, counts = np.unique(
        sorted_edges,
        axis=0,
        return_index=True,
        return_counts=True,
    )
    boundary = counts == 1
    boundary_edges = edges[boundary]
    boundary_faces = face_ids[first[boundary]]
    valid = double_area[boundary_faces] > _EPS
    return {
        "positions": positions,
        "edges": boundary_edges[valid],
        "normals": face_unit[boundary_faces[valid]],
    }


def _closest_on_triangles(points, triangles):
    """Return closest points and squared distances."""
    a, b, c = triangles[:, :, 0], triangles[:, :, 1], triangles[:, :, 2]
    p = points[:, None, :]

    def edge_point(start, end):
        edge = end - start
        length_sq = np.einsum("mkj,mkj->mk", edge, edge)
        fraction = np.divide(
            np.einsum("mkj,mkj->mk", p - start, edge),
            length_sq,
            out=np.zeros_like(length_sq),
            where=length_sq > _EPS,
        )
        return start + np.clip(fraction, 0.0, 1.0)[..., None] * edge

    edge_ab = edge_point(a, b)
    edge_bc = edge_point(b, c)
    edge_ca = edge_point(c, a)

    ab = b - a
    ac = c - a
    normal = np.cross(ab, ac)
    normal_sq = np.einsum("mkj,mkj->mk", normal, normal)
    plane_offset = np.divide(
        np.einsum("mkj,mkj->mk", p - a, normal),
        normal_sq,
        out=np.zeros_like(normal_sq),
        where=normal_sq > _EPS,
    )
    projected = p - plane_offset[..., None] * normal
    from_a = projected - a
    ab_sq = np.einsum("mkj,mkj->mk", ab, ab)
    ac_sq = np.einsum("mkj,mkj->mk", ac, ac)
    ab_ac = np.einsum("mkj,mkj->mk", ab, ac)
    from_ab = np.einsum("mkj,mkj->mk", from_a, ab)
    from_ac = np.einsum("mkj,mkj->mk", from_a, ac)
    denominator = ab_sq * ac_sq - ab_ac * ab_ac
    v = np.divide(
        ac_sq * from_ab - ab_ac * from_ac,
        denominator,
        out=np.zeros_like(denominator),
        where=denominator > _EPS,
    )
    w = np.divide(
        ab_sq * from_ac - ab_ac * from_ab,
        denominator,
        out=np.zeros_like(denominator),
        where=denominator > _EPS,
    )
    u = 1.0 - v - w
    inside = (
        (denominator > _EPS)
        & (u >= -1e-9)
        & (v >= -1e-9)
        & (w >= -1e-9)
    )

    candidates = np.stack((edge_ab, edge_bc, edge_ca, projected), axis=2)
    valid = np.stack((
        np.ones_like(inside),
        np.ones_like(inside),
        np.ones_like(inside),
        inside,
    ), axis=2)
    delta = candidates - p[:, :, None, :]
    distance_sq = np.einsum("mkij,mkij->mki", delta, delta)
    distance_sq = np.where(valid, distance_sq, np.inf)
    choice = np.argmin(distance_sq, axis=2)
    rows = np.arange(len(points))[:, None]
    columns = np.arange(triangles.shape[1])[None, :]
    closest = candidates[rows, columns, choice]
    minimum = distance_sq[rows, columns, choice]

    return closest, minimum


def _model_normals_at(points, surface):
    normals = np.zeros_like(points)
    neighbors = min(_NEIGHBOR_TRIANGLES, len(surface["triangles"]))
    for start in range(0, len(points), _QUERY_BATCH):
        end = min(start + _QUERY_BATCH, len(points))
        batch = points[start:end]
        _, indices = surface["tree"].query(batch, k=neighbors)
        indices = np.asarray(indices, dtype=np.intp)
        if indices.ndim == 1:
            indices = indices[:, None]
        candidate_triangles = surface["triangle_positions"][indices]
        _, distance_sq = _closest_on_triangles(batch, candidate_triangles)
        best = np.argmin(distance_sq, axis=1)
        row = np.arange(end - start)
        triangle_ids = indices[row, best]
        normals[start:end] = surface["face_normals"][triangle_ids]
    return normals


def _outline_samples(outline):
    positions = outline["positions"]
    edges = outline["edges"]
    if not len(edges):
        empty = np.empty((0, 3), dtype=float)
        return empty, empty, np.empty(0, dtype=float)
    first = positions[edges[:, 0]]
    second = positions[edges[:, 1]]
    length = np.linalg.norm(second - first, axis=1)
    keep = length > _EPS
    first, second, length = first[keep], second[keep], length[keep]
    normals = outline["normals"][keep]
    fractions = (
        np.arange(_OUTLINE_SAMPLES_PER_EDGE, dtype=float) + 0.5
    ) / _OUTLINE_SAMPLES_PER_EDGE
    points = (
        first[:, None, :] * (1.0 - fractions[None, :, None])
        + second[:, None, :] * fractions[None, :, None]
    ).reshape(-1, 3)
    sample_normals = np.repeat(normals, _OUTLINE_SAMPLES_PER_EDGE, axis=0)
    weights = np.repeat(
        length / _OUTLINE_SAMPLES_PER_EDGE,
        _OUTLINE_SAMPLES_PER_EDGE,
    )
    return points, sample_normals, weights


def analyze_isosurface_overhangs(
    layers,
    surface_positions,
    surface_triangles,
    threshold_deg=DEFAULT_OVERHANG_THRESHOLD_DEG,
):
    """Compare model-surface normals with local isosurface normals on outlines."""
    threshold = float(threshold_deg)
    if not math.isfinite(threshold) or not 0.0 <= threshold <= 90.0:
        raise ValueError("悬垂阈值须在 0 到 90° 之间。")
    layer_count = len(layers)
    if not layer_count:
        return {
            "mode": "outline_normal",
            "threshold_deg": threshold,
            "layer_count": 0,
            "support_layer_count": 0,
            "requires_support": False,
            "max_overhang_deg": 0.0,
            "layers": [],
        }

    model_surface = _model_surface_data(surface_positions, surface_triangles)
    sample_data = [_outline_samples(_isosurface_outline(layer)) for layer in layers]
    sample_counts = np.asarray([len(item[0]) for item in sample_data], dtype=np.intp)
    total_samples = int(sample_counts.sum())

    outline_length = np.zeros(layer_count, dtype=float)
    overhang_length = np.zeros(layer_count, dtype=float)
    max_deg = np.zeros(layer_count, dtype=float)
    p95_deg = np.zeros(layer_count, dtype=float)
    all_points = np.empty((0, 3), dtype=float)
    all_angles = np.empty(0, dtype=float)
    if total_samples:
        points = np.concatenate([item[0] for item in sample_data if len(item[0])], axis=0)
        layer_normals = np.concatenate([item[1] for item in sample_data if len(item[1])], axis=0)
        weights = np.concatenate([item[2] for item in sample_data if len(item[2])], axis=0)
        layer_ids = np.repeat(np.arange(layer_count, dtype=np.intp), sample_counts)

        model_normals = _model_normals_at(points, model_surface)
        cosine = np.einsum("ij,ij->i", model_normals, layer_normals)
        # 0° is vertical or upward-facing, 90° is a horizontal underside.
        angles = np.degrees(np.arcsin(np.clip(-cosine, 0.0, 1.0)))
        all_points = points
        all_angles = angles
        over = angles > threshold + 1e-9

        outline_length = np.bincount(layer_ids, weights=weights, minlength=layer_count)
        overhang_length = np.bincount(
            layer_ids,
            weights=weights * over,
            minlength=layer_count,
        )
        np.maximum.at(max_deg, layer_ids, angles)

        order = np.lexsort((angles, layer_ids))
        sorted_layers = layer_ids[order]
        sorted_angles = angles[order]
        sorted_weights = weights[order]
        cumulative = np.cumsum(sorted_weights)
        weight_starts = np.r_[0.0, np.cumsum(outline_length)[:-1]]
        layer_offsets = np.repeat(weight_starts, sample_counts)
        target = np.repeat(outline_length * 0.95, sample_counts)
        marked = cumulative - layer_offsets >= target
        marked_indices = np.flatnonzero(marked)
        marked_layers = sorted_layers[marked_indices]
        unique_layers, first_marked = np.unique(marked_layers, return_index=True)
        p95_deg[unique_layers] = sorted_angles[marked_indices[first_marked]]

    support_required = overhang_length > _EPS
    support_required[0] = False
    support_layers = int(np.count_nonzero(support_required))
    sample_starts = np.r_[0, np.cumsum(sample_counts)[:-1]]
    results = []
    for index, layer in enumerate(layers):
        count = int(sample_counts[index])
        start = int(sample_starts[index])
        end = start + count
        slope_length = float(outline_length[index])
        results.append({
            "layer": index + 1,
            "kind": layer["kind"],
            "level_mm": layer["level_mm"],
            "has_lower_layer": index > 0,
            "has_outline": count > 0,
            "outline_sample_count": count,
            "outline_length_mm": round(slope_length, 4),
            "outline_positions": (
                np.round(all_points[start:end], 6).ravel().tolist()
                if count else []
            ),
            "outline_angles_deg": (
                np.round(all_angles[start:end], 3).tolist()
                if count else []
            ),
            "max_deg": round(float(max_deg[index]), 3),
            "p95_deg": round(float(p95_deg[index]), 3),
            "overhang_length_mm": round(float(overhang_length[index]), 4),
            "overhang_length_ratio_pct": round(
                float(overhang_length[index] / slope_length * 100.0)
                if slope_length > _EPS else 0.0,
                3,
            ),
            "support_required": bool(support_required[index]),
        })
    return {
        "mode": "outline_normal",
        "threshold_deg": threshold,
        "outline_samples_per_edge": _OUTLINE_SAMPLES_PER_EDGE,
        "layer_count": layer_count,
        "support_layer_count": support_layers,
        "requires_support": support_layers > 0,
        "max_overhang_deg": round(float(max(max_deg[1:], default=0.0)), 3),
        "layers": results,
    }
