"""Generate deposition paths directly on indexed slicing surfaces."""

import math

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from slicing.mesh_geometry import _heat_method
from slicing.mesh_sections import (
    _descriptor_less,
    _extract_paths,
    _face_plane_cuts,
    _group_keys,
    _pair_coordinates,
    _pair_field,
    _stitch_indexed,
)


_MAX_REFINED_FACES = 36_000
_MAX_PLANES = 20_000
_ROLES = {0: "sparse_infill", 1: "top_solid", 2: "bottom_solid"}
_NEXT = [1, 2, 0]

# Refine any subset of a triangle's edges with shared midpoints. The extra
# columns at indices 3 to 5 are the midpoints of AB, BC, and CA.
_REFINEMENT = (
    [[0, 1, 2]],
    [[0, 3, 2], [3, 1, 2]],
    [[1, 4, 0], [4, 2, 0]],
    [[0, 3, 2], [3, 4, 2], [3, 1, 4]],
    [[2, 5, 1], [5, 0, 1]],
    [[2, 5, 1], [5, 3, 1], [5, 0, 3]],
    [[1, 4, 0], [4, 5, 0], [4, 2, 5]],
    [[0, 3, 5], [3, 1, 4], [5, 4, 2], [3, 4, 5]],
)


def _edge_map(faces):
    pairs = np.stack((faces, faces[:, _NEXT]), axis=2).reshape(-1, 2)
    if not len(pairs):
        empty_edges = np.empty((0, 2), dtype=np.intp)
        return empty_edges, np.empty(faces.shape, dtype=np.intp), np.empty(0, dtype=np.intp)
    pairs = np.sort(pairs, axis=1)
    vertex_count = max(int(pairs.max()) + 1, 1)
    keys = pairs[:, 0].astype(np.int64) * vertex_count + pairs[:, 1]
    _, first_index, inverse, counts = np.unique(
        keys, return_index=True, return_inverse=True, return_counts=True,
    )
    return pairs[first_index], inverse.reshape(faces.shape), counts


def _components(faces):
    _, inverse, counts = _edge_map(faces)
    if np.any(counts > 2):
        raise ValueError("切片网格有非流形边，无法生成可靠的路径。")
    elements = np.argsort(inverse.ravel(), kind="stable") // 3
    starts = np.cumsum(counts) - counts
    shared = starts[counts == 2]
    graph = coo_matrix((np.ones(len(shared), bool), (elements[shared], elements[shared + 1])),
                       shape=(len(faces), len(faces))).tocsr()
    _, labels = connected_components(graph, directed=False)
    order = np.argsort(labels, kind="stable")
    return np.split(order, np.flatnonzero(np.diff(labels[order])) + 1)


def _refine(positions, faces, roles, target):
    while True:
        edges, inverse, counts = _edge_map(faces)
        delta = positions[edges[:, 0]] - positions[edges[:, 1]]
        split = np.einsum("ij,ij->i", delta, delta) > target ** 2
        if not split.any():
            return positions, faces, roles, edges[counts == 1], False
        if len(faces) + counts[split].sum() > _MAX_REFINED_FACES:
            return positions, faces, roles, edges[counts == 1], True

        midpoint_ids = np.full(len(edges), -1, dtype=np.intp)
        midpoint_ids[split] = np.arange(len(positions), len(positions) + np.count_nonzero(split))
        positions = np.vstack((positions, positions[edges[split]].mean(axis=1)))
        expanded = np.column_stack((faces, midpoint_ids[inverse]))
        cases = split[inverse] @ np.array([1, 2, 4])
        refined = [expanded[cases == i][:, template].reshape(-1, 3)
                   for i, template in enumerate(_REFINEMENT)]
        inherited = [np.repeat(roles[cases == i], len(template)) for i, template in enumerate(_REFINEMENT)]
        faces = np.vstack(refined)
        roles = np.concatenate(inherited)


def _planar_boundary_distance(positions, boundary):
    starts = positions[boundary[:, 0]]
    direction = positions[boundary[:, 1]] - starts
    edge_square = np.einsum("ij,ij->i", direction, direction)
    result = np.empty(len(positions))
    # Bound the temporary point-by-segment array for finely sampled sections.
    batch = max(1, 60_000 // len(boundary))
    for start in range(0, len(positions), batch):
        section = slice(start, start + batch)
        displacement = positions[section, None, :] - starts
        fraction = np.clip(np.einsum("fij,ij->fi", displacement, direction) / edge_square, 0, 1)
        perpendicular = displacement - fraction[:, :, None] * direction
        square = np.einsum("fij,fij->fi", perpendicular, perpendicular)
        result[section] = np.sqrt(square.min(axis=1))
    return result


def _boundary_distance(positions, faces, boundary):
    a, b, c = np.moveaxis(positions[faces], 1, 0)
    normals = np.cross(b - a, c - a)
    norm_sq = np.einsum("ij,ij->i", normals, normals)
    reference = int(np.argmax(norm_sq))
    scale = max(1, float(np.ptp(positions, axis=0).max()))
    plane_distances = (positions - a[reference]) @ normals[reference]
    if np.max(np.abs(plane_distances)) <= 1e-10 * scale * math.sqrt(norm_sq[reference]):
        return _planar_boundary_distance(positions, boundary)

    source = np.zeros(len(positions), dtype=bool)
    source[boundary.ravel()] = True
    if source.all():
        return np.zeros(len(positions))
    return _heat_method(positions, faces, source)


def _wall_reference_normal(face_normals):
    lengths = np.linalg.norm(face_normals, axis=1)
    normal = face_normals.sum(axis=0)
    length = np.linalg.norm(normal)
    if length <= 1e-12 * lengths.sum():
        largest = int(np.argmax(lengths))
        return face_normals[largest] / lengths[largest]
    return normal / length


def _counterclockwise_wall(positions, reference_normal):
    relative = positions - positions[0]
    cross = np.cross(relative[:-1], relative[1:])
    area = cross.sum(axis=0)
    tolerance = 1e-10 * np.linalg.norm(cross, axis=1).sum()
    # Use CAD's top view. A nearly vertical loop instead uses the surface orientation.
    winding = area[2]
    if abs(winding) <= tolerance:
        winding = area @ reference_normal
        if abs(winding) <= tolerance:
            winding = area[np.argmax(np.abs(area))]
    if winding < 0:
        return np.concatenate((positions[:1], positions[:0:-1]))
    return positions


def _decorate(paths, role, width, wall_normal=None):
    result = []
    for path in paths:
        positions = np.asarray(path["points"]).reshape(-1, 3)
        closed = path["closed"]
        if len(positions) > 2:
            incoming = positions - np.roll(positions, 1, axis=0)
            outgoing = np.roll(positions, -1, axis=0) - positions
            cross = np.cross(incoming, outgoing)
            sine_square = np.einsum("ij,ij->i", cross, cross)
            length_square = np.einsum("ij,ij->i", incoming, incoming) * np.einsum("ij,ij->i", outgoing, outgoing)
            same_direction = np.einsum("ij,ij->i", incoming, outgoing) > 0
            keep = ~same_direction | (sine_square > 1e-22 * length_square)
            if not closed:
                keep[[0, -1]] = True
            # Remove redundant subdivisions without rounding off the curve.
            if np.count_nonzero(keep) >= (3 if closed else 2):
                positions = positions[keep]
        if closed and len(positions) >= 3 and wall_normal is not None:
            positions = _counterclockwise_wall(positions, wall_normal)
        result.append({"role": role, "closed": closed, "points": positions.ravel().tolist(),
                       "line_width_mm": width})
    return result


def _plane_levels(low, high, pitch):
    lower, upper = float(low) / pitch - 0.5, float(high) / pitch - 0.5
    if not math.isfinite(lower) or not math.isfinite(upper):
        raise ValueError("填充平面间距无法分辨，请增大打印线宽。")
    first, last = math.ceil(lower), math.floor(upper)
    if last - first + 1 > _MAX_PLANES:
        raise ValueError("填充路径过密，请增大打印线宽或降低填充率。")
    return [(i + 0.5) * pitch for i in range(first, last + 1)]


def _raster_level_paths(positions, faces, roles, offset, side, valid,
                        distance, clearance, tolerance, width):
    """Cut one filling plane across all active faces using batched operations."""
    if not valid.any():
        return [], False
    selected_faces = faces[valid]
    selected_roles = roles[valid]
    face_ids, first, second, coplanar_ids = _face_plane_cuts(selected_faces, side)
    coplanar = bool(len(coplanar_ids))
    if not len(face_ids):
        return [], coplanar

    selected_roles = selected_roles[face_ids]
    xyz0 = _pair_coordinates(first, positions, offset)
    xyz1 = _pair_coordinates(second, positions, offset)
    if distance is None:
        gap0 = np.zeros(len(first), dtype=float)
        gap1 = gap0
    else:
        gap0 = _pair_field(first, distance, offset, clearance)
        gap1 = _pair_field(second, distance, offset, clearance)

    below0 = gap0 < -tolerance
    below1 = gap1 < -tolerance
    keep = ~(below0 & below1)
    mixed = below0 != below1
    fraction = np.divide(gap0, gap0 - gap1, out=np.zeros(len(first)), where=mixed)
    fraction = np.clip(fraction, 0, 1)
    keep &= ~(mixed & ((fraction == 0) | (fraction == 1)))

    padding = np.full((len(first), 2), -1, dtype=np.intp)
    base0 = np.hstack((first, padding))
    base1 = np.hstack((second, padding))
    clipped = np.hstack((first, second))
    clipped_xyz = xyz0 + fraction[:, None] * (xyz1 - xyz0)
    endpoint0 = np.where(below0[:, None], clipped, base0)
    endpoint1 = np.where(below1[:, None], clipped, base1)
    endpoint_xyz0 = np.where(below0[:, None], clipped_xyz, xyz0)
    endpoint_xyz1 = np.where(below1[:, None], clipped_xyz, xyz1)
    keep &= ~np.all(endpoint_xyz0 == endpoint_xyz1, axis=1)
    if not keep.any():
        return [], coplanar

    endpoint0 = endpoint0[keep]
    endpoint1 = endpoint1[keep]
    endpoint_xyz0 = endpoint_xyz0[keep]
    endpoint_xyz1 = endpoint_xyz1[keep]
    selected_roles = selected_roles[keep]

    swap = _descriptor_less(endpoint1, endpoint0)
    low = np.where(swap[:, None], endpoint1, endpoint0)
    high = np.where(swap[:, None], endpoint0, endpoint1)
    low_xyz = np.where(swap[:, None], endpoint_xyz1, endpoint_xyz0)
    high_xyz = np.where(swap[:, None], endpoint_xyz0, endpoint_xyz1)

    coordinates = np.vstack((low_xyz, high_xyz))
    vertex_count = max(len(positions), 1)
    first_pair = np.r_[low[:, 0], high[:, 0]].astype(np.int64) * vertex_count
    first_key = first_pair + np.r_[low[:, 1], high[:, 1]] + 1
    second_low = np.where(low[:, 2] >= 0,
                          low[:, 2].astype(np.int64) * vertex_count + low[:, 3] + 1,
                          0)
    second_high = np.where(high[:, 2] >= 0,
                           high[:, 2].astype(np.int64) * vertex_count + high[:, 3] + 1,
                           0)
    second_key = np.r_[second_low, second_high]
    representative, inverse = _group_keys(first_key, second_key)
    node_coordinates = coordinates[representative]
    count = len(low)
    edge0 = inverse[:count]
    edge1 = inverse[count:]

    order = np.lexsort((selected_roles, edge1, edge0))
    edge0, edge1, selected_roles = edge0[order], edge1[order], selected_roles[order]
    unique_edge = np.r_[
        True,
        np.any(np.diff(np.column_stack((edge0, edge1)), axis=0) != 0, axis=1),
    ]
    edge0, edge1, selected_roles = edge0[unique_edge], edge1[unique_edge], selected_roles[unique_edge]
    edges = np.column_stack((edge0, edge1))

    row = []
    for role in (1, 2, 0):
        role_edges = edges[selected_roles == role]
        if len(role_edges):
            row.extend(_decorate(_stitch_indexed(role_edges, node_coordinates),
                                 _ROLES[role], width))
    return row, coplanar


def _ordered_raster_row(paths, tangent, forward):
    sign = 1 if forward else -1
    ordered = []
    for path in paths:
        points = np.asarray(path["points"]).reshape(-1, 3)
        along = points @ (sign * tangent)
        height = sign * points[:, 2]
        if path["closed"]:
            # Curved layers can produce loops in the vertical cutting plane.
            # Use the loop's winding and a seam on the entering side of the row.
            x, z = along - along[0], points[:, 2] - points[0, 2]
            if np.dot(x, np.roll(z, -1)) < np.dot(z, np.roll(x, -1)):
                points = points[::-1]
                along = along[::-1]
                height = height[::-1]
            seam = np.lexsort((height, along))[0]
            points = np.roll(points, -seam, axis=0)
        else:
            if (along[-1], height[-1]) < (along[0], height[0]):
                points = points[::-1]
                along = along[::-1]
                height = height[::-1]
            seam = 0
        path["points"] = points.ravel().tolist()
        path["_preserve_direction"] = True
        ordered.append(((along[seam], height[seam]), path))
    return [path for _, path in sorted(ordered, key=lambda item: item[0])]


def _raster_paths(positions, faces, roles, direction, width, sparse_pitch,
                  distance, clearance):
    values = positions @ direction
    min_face, max_face = values[faces].min(axis=1), values[faces].max(axis=1)
    tolerance = 64 * np.finfo(float).eps * max(1, float(np.abs(values).max()), width)
    solid = roles > 0
    plane_roles = []
    for use_solid, pitch in ((True, width), (False, sparse_pitch)):
        selected = solid == use_solid
        if pitch is not None and selected.any():
            low, high = min_face[selected].min(), max_face[selected].max()
            plane_roles.extend((level, use_solid) for level in _plane_levels(low, high, pitch))

    levels = []
    for level, use_solid in sorted(plane_roles):
        if levels and abs(levels[-1][0] - level) <= tolerance:
            levels[-1][1].add(use_solid)
        else:
            levels.append((level, {use_solid}))

    printable = np.ones(len(faces), dtype=bool) if distance is None else distance[faces].max(axis=1) >= clearance
    tangent = np.array([direction[1], -direction[0], 0.])
    forward = True
    paths = []
    coplanar = False
    for level, active in levels:
        enabled = np.ones(len(faces), dtype=bool) if len(active) == 2 else solid == next(iter(active))
        valid = enabled & printable & (min_face <= level + tolerance) & (max_face >= level - tolerance)
        if not valid.any():
            continue
        offset = values - level
        offset[np.abs(offset) <= tolerance] = 0
        side = np.sign(offset).astype(np.int8)
        row, level_coplanar = _raster_level_paths(
            positions, faces, roles, offset, side, valid,
            distance, clearance, tolerance, width,
        )
        coplanar |= level_coplanar
        if row:
            paths.extend(_ordered_raster_row(row, tangent, forward))
            forward = not forward
    return paths, coplanar


def _concentric_paths(positions, faces, values, first, pitch, width):
    if not len(faces):
        return []
    span = (float(values[faces].max()) - first) / pitch
    if not math.isfinite(span) or span >= _MAX_PLANES:
        raise ValueError("同心填充过密，请增大打印线宽或降低填充率。")
    paths = []
    for i in range(math.floor(span) + 1):
        level = first + i * pitch
        paths.extend(_decorate(_extract_paths(positions, faces, values, level), "sparse_infill", width))
    return paths


def build_layer_paths(layer, settings, skin_roles=None):
    """Return typed 3D centerlines and warnings for one triangulated layer."""
    positions = np.asarray(layer["positions"], dtype=float).reshape(-1, 3)
    faces = np.asarray(layer["triangles"], dtype=np.intp).reshape(-1, 3)
    if not len(faces):
        return [], []
    if not np.isfinite(positions).all() or faces.min() < 0 or faces.max() >= len(positions):
        raise ValueError("切片位置或三角面索引无效。")
    roles = np.zeros(len(faces), dtype=np.int8) if skin_roles is None else np.asarray(skin_roles).reshape(-1)
    if len(roles) != len(faces) or not np.isin(roles, [0, 1, 2, 3]).all():
        raise ValueError("切片实心区域与三角面数量不一致。")
    # A layer that belongs to both skins gets a single set of solid lines.
    roles = np.where(roles == 3, 1, roles)
    width = float(settings["line_width_mm"])
    wall_count = int(settings["wall_count"])
    density = float(settings["infill_density_pct"]) / 100
    pattern = settings["infill_pattern"]
    angle = float(settings.get("infill_angle_deg", 45))
    overlap = float(settings.get("infill_wall_overlap_pct", 30.0)) / 100
    if not math.isfinite(width) or width <= 0 or not 0 <= density <= 1 or wall_count < 0:
        raise ValueError("打印线宽、墙数量或稀疏填充率无效。")
    if not math.isfinite(overlap) or not 0 <= overlap <= 1:
        raise ValueError("填充与内墙重叠率须在 0 到 100% 之间。")
    if pattern not in ("alternating", "concentric") or not math.isfinite(angle):
        raise ValueError("填充纹理或填充角度无效。")
    angle = math.radians(angle % 360 + ((int(layer.get("layer", 1)) - 1) % 2) * 90)
    direction = np.array([-math.sin(angle), math.cos(angle), 0.])
    direction[np.abs(direction) < 1e-14] = 0

    a, b, c = np.moveaxis(positions[faces], 1, 0)
    face_normals = np.cross(b - a, c - a)
    valid = np.any(face_normals != 0, axis=1)
    warnings = []
    if not valid.all():
        warnings.append("切片中的零面积三角面已跳过。")
    faces, roles, face_normals = faces[valid], roles[valid], face_normals[valid]
    if not len(faces):
        return [], warnings

    sparse_pitch = width / density if density > 0 else None
    clearance = (wall_count + 0.5) * width
    if wall_count:
        clearance -= overlap * width
    paths = []
    for component in _components(faces):
        used, inverse = np.unique(faces[component], return_inverse=True)
        points = positions[used]
        mesh = inverse.reshape(-1, 3)
        labels = roles[component]
        if not wall_count and sparse_pitch is None and not labels.any():
            continue
        distance = None
        edges, _, counts = _edge_map(mesh)
        boundary = edges[counts == 1]
        if len(boundary):
            points, mesh, labels, boundary, limited = _refine(points, mesh, labels, width * 0.75)
            if limited:
                warnings.append("切片细化已达到面数上限，局部路径间距为近似值。")
            distance = _boundary_distance(points, mesh, boundary)
            height = float(distance.max())
            produced = wall_count
            if wall_count and height < (wall_count - 0.5) * width:
                produced = math.floor(height / width + 0.5)
            if produced < wall_count:
                warnings.append("局部切片过窄，无法容纳全部指定墙线。")
            wall_normal = _wall_reference_normal(face_normals[component]) if produced else None
            for i in range(produced):
                wall_paths = _extract_paths(points, mesh, distance, (i + 0.5) * width)
                paths.extend(_decorate(wall_paths, "outer_wall" if i == 0 else "inner_wall", width, wall_normal))
        elif wall_count or (pattern == "concentric" and sparse_pitch is not None):
            warnings.append("封闭切片区域没有边界，无法生成沿边墙线或同心填充。")

        alternating_pitch = sparse_pitch if pattern == "alternating" or distance is None else None
        raster_faces = labels > 0 if alternating_pitch is None else np.ones(len(labels), dtype=bool)
        if distance is not None:
            raster_faces &= distance[mesh].max(axis=1) >= clearance
        if raster_faces.any():
            p, q, r = np.moveaxis(points[mesh[raster_faces]], 1, 0)
            normal = np.cross(q - p, r - p)
            area = np.linalg.norm(normal, axis=1)
            # Below this projection, on-surface spacing exceeds twice the plane pitch.
            grazing = np.abs(normal @ direction) > math.sqrt(0.75) * area
            if area[grazing].sum() > 0.05 * area.sum():
                warnings.append("部分填充区的沿面线距偏大，可调整填充角度或使用同心纹理。")
        raster, coplanar = _raster_paths(points, mesh, labels, direction, width,
                                       alternating_pitch, distance, clearance)
        paths.extend(raster)
        if coplanar:
            warnings.append("部分面与填充平面重合，可调整填充角度。")
        if pattern == "concentric" and sparse_pitch is not None and distance is not None:
            paths.extend(_concentric_paths(points, mesh[labels == 0], distance,
                                           clearance, sparse_pitch, width))
    if not paths and (wall_count or sparse_pitch is not None or roles.any()):
        warnings.append("当前切片没有容纳所选线宽的打印路径。")
    return paths, list(dict.fromkeys(warnings))
