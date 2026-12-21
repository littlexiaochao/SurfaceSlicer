"""Extract triangulated height and mixed-field levels from a tetrahedral mesh."""

import math

import numpy as np

if __package__:
    from .mesh_geometry import _split_at_height
else:
    from mesh_geometry import _split_at_height


DEFAULT_FIRST_LAYER_HEIGHT_MM = 0.2
_MAX_LEVELS = 10000
_MAX_SCAN = 200_000_000
_MAX_TRIANGLES = 1_000_000
_LEVEL_LIMIT_MESSAGE = "切片层数过多，请增大间距。"
_BUDGET_MESSAGE = "等值面提取规模过大，请增大切片间距或四面体尺寸。"
_REFERENCE = np.vstack((np.zeros((1, 3)), np.eye(3)))
_EDGES = [(a, b) for a in range(4) for b in range(a + 1, 4)]
_CASE_WEIGHTS = np.array([1, 3, 9, 27], dtype=np.intp)


def _level_count(first, last, spacing):
    tolerance = min(spacing / 4, 8 * math.ulp(last))
    if first > last + tolerance:
        return 0
    span = (last - first) / spacing
    if not math.isfinite(span) or span >= _MAX_LEVELS:
        raise ValueError(_LEVEL_LIMIT_MESSAGE)
    return math.floor(max(0, span) + 8 * math.ulp(span)) + 1


def _first_layer_plane(base, height):
    height = float(height)
    if not math.isfinite(height) or height <= 0:
        raise ValueError("首层高度须为大于零的有限数值。")
    plane = base + height
    if not math.isfinite(plane) or plane <= base:
        raise ValueError("首层高度超出模型坐标精度。")
    return height, plane


def _planar_levels(height, top, spacing, first_height):
    """Regular horizontal levels from the first layer, with the anchor counted separately."""
    last = min(max(height, first_height), top)
    count = _level_count(first_height, last, spacing)
    if count and first_height <= height <= top:
        tolerance = min(spacing / 4, 8 * math.ulp(height))
        if abs(first_height + (count - 1) * spacing - height) <= tolerance:
            count -= 1
    return count


def _intersection_cases():
    """Order each reference cut toward increasing scalar, including exact vertices."""
    cases = np.full((81, 2, 3, 2), -1, dtype=np.intp)
    for digits in np.ndindex(3, 3, 3, 3):
        side = np.asarray(digits) - 1
        cuts = [(i, i) for i in range(4) if side[i] == 0]
        cuts.extend((a, b) for a, b in _EDGES if side[a] * side[b] < 0)
        if len(cuts) < 3 or not side.any():
            continue
        points = _REFERENCE[np.asarray(cuts)].mean(axis=1)
        radial = points - points.mean(axis=0)
        normal = side[1:] - side[0]
        normal = normal / np.linalg.norm(normal)
        u = radial[0]
        v = np.cross(normal, u)
        order = np.argsort(np.arctan2(radial @ v, radial @ u))
        polygon = np.asarray(cuts)[order]
        code = np.dot(digits, _CASE_WEIGHTS)
        cases[code, 0] = polygon[[0, 1, 2]]
        if len(cuts) == 4:
            cases[code, 1] = polygon[[0, 2, 3]]
    return cases


_CASES = _intersection_cases()


def _section(positions, tetrahedra, reversed_winding, values, level, spacing,
             minimum, maximum, triangle_budget, plane_z, clip_z=None):
    tolerance = min(spacing / 8, 8 * math.ulp(level))
    candidates = np.flatnonzero((minimum <= level + tolerance) & (maximum >= level - tolerance))
    if not len(candidates):
        return [], []

    offsets = values[tetrahedra[candidates]] - level
    digits = 1 + (offsets > tolerance).astype(np.int8) - (offsets < -tolerance)
    cuts = _CASES[digits @ _CASE_WEIGHTS]
    cell, slot = np.nonzero(cuts[:, :, 0, 0] >= 0)
    if not len(cell):
        return [], []
    if len(cell) > _MAX_TRIANGLES:
        raise ValueError(_BUDGET_MESSAGE)

    owners = candidates[cell]
    pairs = tetrahedra[owners[:, None, None], cuts[cell, slot]]
    reverse = reversed_winding[owners]
    pairs[reverse] = pairs[reverse][:, [0, 2, 1]]
    # An exact mesh vertex uses (v, v). Every strict edge crossing uses the
    # unordered pair of original vertices, so all incident tets share one point.
    edges, inverse = np.unique(np.sort(pairs, axis=2).reshape(-1, 2), axis=0, return_inverse=True)
    triangles = inverse.reshape(-1, 3)
    _, keep = np.unique(np.sort(triangles, axis=1), axis=0, return_index=True)
    triangles = triangles[np.sort(keep)]
    if len(triangles) > triangle_budget:
        raise ValueError(_BUDGET_MESSAGE)

    a, b = edges.T
    points = positions[a].copy()
    crossing = a != b
    a_cross = a[crossing]
    b_cross = b[crossing]
    first = values[a_cross] - level
    second = values[b_cross] - level
    fraction = first / (first - second)
    points[crossing] += fraction[:, None] * (positions[b_cross] - points[crossing])
    if plane_z is not None:
        points[:, 2] = plane_z

    p, q, r = np.moveaxis(points[triangles], 1, 0)
    triangles = triangles[np.any(np.cross(q - p, r - p) != 0, axis=1)]
    if clip_z is not None and len(triangles):
        active = (points[triangles, 2] > clip_z).any(axis=1)
        triangles = triangles[active]
        if np.any(points[triangles, 2] < clip_z):
            points, triangles = _split_at_height(points, triangles, clip_z)
            heights = points[triangles, 2]
            triangles = triangles[(heights >= clip_z).all(axis=1) & (heights > clip_z).any(axis=1)]
        if len(triangles) > triangle_budget:
            raise ValueError(_BUDGET_MESSAGE)
    if not len(triangles):
        return [], []
    used, remapped = np.unique(triangles, return_inverse=True)
    return points[used].ravel().tolist(), remapped.ravel().tolist()


def build_isosurfaces(volume, values, source_z_mm, spacing_mm,
                      first_layer_height_mm=DEFAULT_FIRST_LAYER_HEIGHT_MM):
    """Return filled horizontal and mixed levels as indexed triangle meshes.

    Planar and anchor levels are measured from the base. Heat levels are scalar
    distances from the anchor. A constant tetrahedron occupies a volume, so it
    contributes a level face only through a neighboring nonconstant tetrahedron.
    """
    spacing = float(spacing_mm)
    source = float(source_z_mm)
    if not math.isfinite(spacing) or spacing <= 0:
        raise ValueError("切片间距须为大于零的有限数值。")
    if not math.isfinite(source):
        raise ValueError("加热平面高度须为有限数值。")

    positions = np.asarray(volume.positions, dtype=float)
    tetrahedra = np.asarray(volume.tetrahedra, dtype=np.intp).reshape(-1, 4)
    values = np.asarray(values, dtype=float).reshape(-1)
    if len(values) != len(positions):
        raise ValueError("四面体顶点数与混合场值数量不一致。")
    if not len(tetrahedra):
        return []

    a, b, c, d = np.moveaxis(positions[tetrahedra], 1, 0)
    determinant = np.einsum("ij,ij->i", np.cross(b - a, c - a), d - a)
    valid = determinant != 0
    tetrahedra = tetrahedra[valid]
    reversed_winding = determinant[valid] < 0
    if not len(tetrahedra):
        return []

    vertical = positions[:, 2]
    cell_heights = vertical[tetrahedra]
    minimum_z, maximum_z = cell_heights.min(axis=1), cell_heights.max(axis=1)
    base, top = float(minimum_z.min()), float(maximum_z.max())
    first_height, first_z = _first_layer_plane(base, first_layer_height_mm)
    if first_z > top:
        return []
    height = first_height if source == first_z else source - base
    top_height = first_height if top == first_z else top - base
    reachable = np.isfinite(values[tetrahedra]).all(axis=1)
    upper = reachable & (minimum_z >= source) & (maximum_z > first_z)
    upper_tets = tetrahedra[upper]
    upper_reversed = reversed_winding[upper]
    upper_values = values[upper_tets]
    minimum_value, maximum_value = upper_values.min(axis=1), upper_values.max(axis=1)
    upper_nodes = np.unique(upper_tets)
    height_only = np.array_equal(values[upper_nodes], vertical[upper_nodes] - source)
    first_heat_level = spacing + (max(0., first_height - height) if height_only else 0.)

    try:
        plane_count = _planar_levels(height, top_height, spacing, first_height)
        heat_count = _level_count(first_heat_level, float(maximum_value.max(initial=0)), spacing)
    except ValueError as exc:
        raise ValueError(_LEVEL_LIMIT_MESSAGE) from exc

    anchor_in_range = first_z <= source <= top
    if plane_count + heat_count + int(anchor_in_range) > _MAX_LEVELS:
        raise ValueError(_LEVEL_LIMIT_MESSAGE)
    if (plane_count + int(anchor_in_range)) * len(tetrahedra) + heat_count * len(upper_tets) > _MAX_SCAN:
        raise ValueError(_BUDGET_MESSAGE)

    layers = []
    triangle_budget = _MAX_TRIANGLES

    def add(kind, label, parts, winding, scalars, level, minimum, maximum, plane_z=None, clip_z=None):
        nonlocal triangle_budget
        points, triangles = _section(positions, parts, winding, scalars, level, spacing,
                                     minimum, maximum, triangle_budget, plane_z, clip_z)
        if triangles:
            triangle_budget -= len(triangles) // 3
            layers.append({"kind": kind, "level_mm": label,
                           "positions": points, "triangles": triangles})

    for i in range(plane_count):
        level = first_height + i * spacing
        plane = base + level
        if anchor_in_range and plane == source:
            continue
        add("planar", level, tetrahedra, reversed_winding, vertical, plane, minimum_z, maximum_z,
            plane_z=plane)

    if anchor_in_range:
        add("anchor", height, tetrahedra, reversed_winding, vertical, source, minimum_z, maximum_z,
            plane_z=source)

    if heat_count:
        for i in range(heat_count):
            level = first_heat_level + i * spacing
            add("heat", level, upper_tets, upper_reversed, values, level, minimum_value,
                maximum_value, plane_z=source + level if height_only else None,
                clip_z=first_z if source < first_z and not height_only else None)

    return layers
