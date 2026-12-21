"""Shared OBJ geometry, plane splitting, and surface heat-distance utilities."""

from dataclasses import dataclass

import numpy as np
from scipy.sparse import coo_matrix, diags
from scipy.sparse.linalg import spsolve


CAD_COORDINATE_SYSTEM = "right_handed_z_up"
DEFAULT_HEAT_HEIGHT_MM = 2.0


@dataclass(frozen=True)
class Surface:
    positions: np.ndarray
    triangles: np.ndarray


def load_obj(path):
    """Read an OBJ in millimeters and convert it to CAD coordinates."""
    with open(path, encoding="utf-8-sig") as source:
        return parse_obj(source)


def parse_obj(lines):
    """Read Y-up OBJ text as right-handed Z-up geometry."""
    positions = []
    triangles = []
    for line in lines:
        fields = line.partition("#")[0].split()
        if not fields:
            continue
        if fields[0] == "v":
            if len(fields) < 4:
                raise ValueError("OBJ vertex needs three coordinates")
            positions.append(tuple(map(float, fields[1:4])))
        elif fields[0] == "f":
            if len(fields) < 4:
                raise ValueError("OBJ face needs at least three vertices")
            face = []
            for field in fields[1:]:
                index = int(field.split("/", 1)[0])
                if index == 0 or index < -len(positions):
                    raise ValueError("OBJ face references an invalid vertex index")
                face.append(index - 1 if index > 0 else len(positions) + index)
            triangles.extend((face[0], a, b) for a, b in zip(face[1:-1], face[2:]))

    positions = np.asarray(positions, dtype=np.float64)
    triangles = np.asarray(triangles, dtype=np.intp)
    if not positions.size or not triangles.size or not np.isfinite(positions).all():
        raise ValueError("OBJ needs finite vertices and at least one face")
    if triangles.max() >= len(positions):
        raise ValueError("OBJ face references an invalid vertex index")
    # Rotate 90 degrees around X, preserving the original triangle winding.
    positions = positions[:, (0, 2, 1)]
    positions[:, 1] *= -1
    return Surface(positions, triangles)


def _face_geometry(positions, triangles):
    left, middle, right = np.moveaxis(positions[triangles], 1, 0)
    ab = middle - left
    ac = right - left
    normal = np.cross(ab, ac)
    double_area = np.linalg.norm(normal, axis=1)
    return normal, double_area


def _split_at_height(positions, triangles, cut_z):
    positions = positions.copy()
    offsets = positions[:, 2] - cut_z
    # Snap roundoff near the plane so an existing vertex can act as a cut vertex.
    on_cut = np.abs(offsets) <= 32 * np.finfo(float).eps * max(1, abs(cut_z))
    positions[on_cut, 2] = cut_z
    offsets[on_cut] = 0
    face_offsets = offsets[triangles]
    crosses = (face_offsets.min(axis=1) < 0) & (face_offsets.max(axis=1) > 0)
    if not crosses.any():
        return positions, triangles

    intersections = {}
    cut_positions = []
    cut_triangles = []
    for first, second, third in triangles[crosses]:
        below = []
        above = []
        for a, b in ((first, second), (second, third), (third, first)):
            if offsets[a] <= 0:
                below.append(a)
            if offsets[a] >= 0:
                above.append(a)
            if (offsets[a] < 0 < offsets[b]) or (offsets[b] < 0 < offsets[a]):
                edge = (min(a, b), max(a, b))
                if edge not in intersections:
                    fraction = offsets[a] / (offsets[a] - offsets[b])
                    point = positions[a] + fraction * (positions[b] - positions[a])
                    point[2] = cut_z
                    intersections[edge] = len(positions) + len(cut_positions)
                    cut_positions.append(point)
                below.append(intersections[edge])
                above.append(intersections[edge])

        for polygon in (below, above):
            cut_triangles.extend((polygon[0], a, b) for a, b in zip(polygon[1:-1], polygon[2:]))

    return np.vstack((positions, cut_positions)), np.vstack((triangles[~crosses], cut_triangles))


def _heat_method(positions, triangles, source):
    normal, double_area = _face_geometry(positions, triangles)
    area = double_area / 2
    vertex_count = len(positions)

    a = triangles.ravel()
    b = triangles[:, [1, 2, 0]].ravel()
    # Use one integer per undirected edge when selecting unique edge lengths.
    index_shape = (vertex_count, vertex_count)
    edge_keys = np.ravel_multi_index((np.minimum(a, b), np.maximum(a, b)), index_shape)
    start, end = np.unravel_index(np.unique(edge_keys), index_shape)
    time = np.linalg.norm(positions[start] - positions[end], axis=1).mean() ** 2

    left = positions[triangles[:, [1, 2, 0]]]
    right = positions[triangles[:, [2, 0, 1]]]
    unit_normal = normal / double_area[:, None]
    gradient = np.cross(unit_normal[:, None, :], right - left) / double_area[:, None, None]
    stiffness = np.einsum("fic,fjc,f->fij", gradient, gradient, area)
    matrix = coo_matrix(
        (stiffness.ravel(), (np.repeat(triangles, 3, axis=1).ravel(), np.tile(triangles, (1, 3)).ravel())),
        shape=(vertex_count, vertex_count),
    ).tocsr()
    mass = np.bincount(triangles.ravel(), weights=np.repeat(area / 3, 3), minlength=vertex_count)
    free = ~source
    reduced = matrix[free][:, free].tocsc()

    # Backward Euler with a uniform source on the front and zero initial heat above it.
    # The unprescribed mesh boundary has the natural no-flux condition.
    heat = source.astype(np.float64)
    mass_matrix = diags(mass[free], format="csc")
    source_load = -(matrix @ heat)[free]
    limits = np.finfo(heat.dtype)
    minimum_heat = limits.tiny / limits.eps
    for _ in range(5):
        diffusion = mass_matrix + time * reduced
        heat[free] = spsolve(diffusion, time * source_load)
        if not np.isfinite(heat).all():
            raise ValueError("Surface heat solve did not yield finite values")
        magnitude = np.abs(heat[free])
        if not np.any((magnitude > 0) & (magnitude < minimum_heat)):
            break
        # A longer step keeps distant heat values representable for the gradient.
        time *= 2
    else:
        raise ValueError("Heat values underflowed across the surface")

    local_heat = heat[triangles]
    flow = -np.einsum("fic,fi->fc", gradient, local_heat - local_heat[:, :1])
    scale = np.abs(flow).max(axis=1, keepdims=True)
    np.divide(flow, scale, out=flow, where=scale > 0)
    length = np.linalg.norm(flow, axis=1, keepdims=True)
    np.divide(flow, length, out=flow, where=length > 0)

    # Recover a distance whose gradient fits the unit direction field in least squares.
    local_rhs = np.einsum("fic,fc,f->fi", gradient, flow, area)
    rhs = np.bincount(triangles.ravel(), weights=local_rhs.ravel(), minlength=vertex_count)
    distance = np.zeros(vertex_count)
    distance[free] = spsolve(reduced, rhs[free])
    if not np.isfinite(distance).all():
        raise ValueError("Surface distance solve did not yield finite values")
    return np.maximum(distance, 0)
