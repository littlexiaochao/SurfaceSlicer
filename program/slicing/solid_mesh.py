"""Import OBJ surfaces and form closed shells for volume meshing."""

from dataclasses import dataclass
import math

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

if __package__:
    from .mesh_geometry import load_obj, parse_obj
else:
    from mesh_geometry import load_obj, parse_obj


_WELD_TOLERANCE_MM = 1e-6


@dataclass(frozen=True)
class Solid:
    positions: np.ndarray
    triangles: np.ndarray
    original_vertex_count: int


@dataclass(frozen=True)
class ImportedMesh:
    positions: np.ndarray
    triangles: np.ndarray
    original_vertex_count: int
    boundary_edges: np.ndarray
    face_components: np.ndarray

    @property
    def boundary_edge_count(self):
        return len(self.boundary_edges)


def _weld(surface):
    positions, inverse = np.unique(surface.positions, axis=0, return_inverse=True)
    triangles = inverse[surface.triangles]
    pairs = cKDTree(positions).query_pairs(_WELD_TOLERANCE_MM, output_type="ndarray")
    if len(pairs):
        graph = coo_matrix((np.ones(len(pairs), dtype=bool), (pairs[:, 0], pairs[:, 1])),
                           shape=(len(positions), len(positions)))
        _, components = connected_components(graph, directed=False)
        _, representatives = np.unique(components, return_index=True)
        positions = positions[representatives]
        triangles = components[triangles]

    used, inverse = np.unique(triangles, return_inverse=True)
    return positions[used], inverse.reshape(triangles.shape)


def _normals(positions, triangles):
    a, b, c = np.moveaxis(positions[triangles], 1, 0)
    return np.cross(b - a, c - a)


def _orient_faces(triangles, first, second, same_direction, repair):
    if not repair and same_direction.any():
        raise ValueError("实体网格的相邻三角面绕向不一致。")

    neighbors = [[] for _ in triangles]
    for a, b, same in zip(first // 3, second // 3, same_direction):
        sign = -1 if same else 1
        neighbors[a].append((b, sign))
        neighbors[b].append((a, sign))

    signs = np.zeros(len(triangles), dtype=np.int8)
    components = np.empty(len(triangles), dtype=np.intp)
    component = 0
    for seed in range(len(triangles)):
        if signs[seed]:
            continue
        signs[seed] = 1
        pending = [seed]
        while pending:
            face = pending.pop()
            components[face] = component
            for neighbor, sign in neighbors[face]:
                required = signs[face] * sign
                if not signs[neighbor]:
                    signs[neighbor] = required
                    pending.append(neighbor)
                elif signs[neighbor] != required:
                    raise ValueError("OBJ 的曲面不可统一定向。")
        component += 1

    flipped = signs < 0
    if flipped.any():
        triangles = triangles.copy()
        triangles[flipped] = triangles[flipped][:, [0, 2, 1]]
    return triangles, components, flipped


def _topology(positions, triangles, *, require_closed=False, repair=True):
    normal = _normals(positions, triangles)
    if not np.isfinite(normal).all() or np.any((normal == 0).all(axis=1)):
        raise ValueError("OBJ 网格含退化三角面。")
    if len(np.unique(np.sort(triangles, axis=1), axis=0)) != len(triangles):
        raise ValueError("OBJ 网格含重复三角面。")

    corners = triangles.ravel()
    next_corner = np.arange(len(corners)).reshape(-1, 3)[:, [1, 2, 0]].ravel()
    ends = corners[next_corner]
    edges = np.column_stack((np.minimum(corners, ends), np.maximum(corners, ends)))
    _, edge_index, counts = np.unique(edges, axis=0, return_inverse=True, return_counts=True)
    boundary = np.count_nonzero(counts == 1)
    nonmanifold = np.count_nonzero(counts > 2)
    if nonmanifold or (require_closed and boundary):
        raise ValueError(
            f"合并相距不超过 {_WELD_TOLERANCE_MM:g} mm 的顶点后，网格有"
            f" {boundary} 条边界边、{nonmanifold} 条非流形边，无法构成有效的实体边界。"
        )

    order = np.argsort(edge_index, kind="stable")
    starts = np.cumsum(counts) - counts
    paired = starts[counts == 2]
    first, second = order[paired], order[paired + 1]
    same_direction = corners[first] == corners[second]

    # A manifold vertex has one connected fan of incident faces. This admits
    # both cyclic fans and open fans at the boundary of an open surface.
    left = np.concatenate((first, next_corner[first]))
    right = np.concatenate((
        np.where(same_direction, second, next_corner[second]),
        np.where(same_direction, next_corner[second], second),
    ))
    link_graph = coo_matrix((np.ones(len(left), dtype=bool), (left, right)),
                            shape=(len(corners), len(corners)))
    fan_count = connected_components(link_graph, directed=False, return_labels=False)
    if fan_count != len(positions):
        raise ValueError("OBJ 网格含非流形顶点。")

    triangles, components, flipped = _orient_faces(triangles, first, second, same_direction, repair)
    half_edges = order[starts[counts == 1]]
    boundary_edges = np.column_stack((corners[half_edges], ends[half_edges]))
    reverse = flipped[half_edges // 3]
    boundary_edges[reverse] = boundary_edges[reverse][:, ::-1]
    return triangles, boundary_edges, components


def load_solid_obj(path):
    """Read a consistently oriented closed OBJ shell from disk."""
    surface = load_obj(path)
    positions, triangles = _weld(surface)
    triangles, _, _ = _topology(positions, triangles, require_closed=True, repair=False)
    return Solid(positions, triangles, len(surface.positions))


def import_obj(text):
    """Read and weld an open or closed OBJ, orienting each component."""
    surface = parse_obj(text.lstrip("\ufeff").splitlines())
    positions, triangles = _weld(surface)
    triangles, boundary, components = _topology(positions, triangles)
    return ImportedMesh(positions, triangles, len(surface.positions), boundary, components)


def transform_imported_mesh(mesh, matrix, *, snap_to_xy=True):
    """Apply a positive-volume affine transform while preserving mesh topology."""
    transform = np.asarray(matrix, dtype=float)
    if transform.shape != (4, 4) or not np.isfinite(transform).all():
        raise ValueError('模型变换矩阵须为 4×4 有限数值。')
    if not np.allclose(transform[3], [0.0, 0.0, 0.0, 1.0], atol=1e-9):
        raise ValueError('模型变换矩阵的最后一行无效。')
    linear = transform[:3, :3]
    determinant = float(np.linalg.det(linear))
    if not math.isfinite(determinant) or determinant <= 1e-12:
        raise ValueError('模型缩放比例须大于 0，且变换不能退化。')
    positions = mesh.positions @ linear.T + transform[:3, 3]
    if snap_to_xy:
        positions[:, 2] -= float(positions[:, 2].min())
    return ImportedMesh(
        positions,
        mesh.triangles.copy(),
        mesh.original_vertex_count,
        mesh.boundary_edges.copy(),
        mesh.face_components.copy(),
    )


def _vertex_normals(positions, faces):
    corners = positions[faces]
    normals = _normals(positions, faces)
    normals /= np.linalg.norm(normals, axis=1, keepdims=True)
    vertex_normals = np.zeros_like(positions)
    for i, j, k in ((0, 1, 2), (1, 2, 0), (2, 0, 1)):
        a, b = corners[:, j] - corners[:, i], corners[:, k] - corners[:, i]
        angle = np.arctan2(
            np.linalg.norm(np.cross(a, b), axis=1),
            np.einsum("ij,ij->i", a, b),
        )
        np.add.at(vertex_normals, faces[:, i], normals * angle[:, None])
    return vertex_normals, normals


def _overlapping_triangles(left, right, shared_vertex, tolerance):
    # Shrink adjacent faces by a tiny relative distance to discount their
    # common edge or vertex while still finding overlaps beyond that contact.
    for points in (left, right):
        shared = points[shared_vertex]
        points[shared_vertex] = shared + 1e-7 * (shared.mean(axis=1, keepdims=True) - shared)
    reference = left[:, :1].copy()
    left -= reference
    right -= reference
    left_edges = left[:, [1, 2, 0]] - left
    right_edges = right[:, [1, 2, 0]] - right
    left_normal = np.cross(left_edges[:, 0], left_edges[:, 1])[:, None]
    right_normal = np.cross(right_edges[:, 0], right_edges[:, 1])[:, None]
    directions = np.concatenate((
        left_normal,
        right_normal,
        np.cross(left_edges[:, :, None], right_edges[:, None, :]).reshape(-1, 9, 3),
        np.cross(left_normal, left_edges),
        np.cross(right_normal, right_edges),
    ), axis=1)
    # Separating axes also include in-plane directions for coplanar facets.
    left_projection = np.einsum("fvc,fac->fva", left, directions)
    right_projection = np.einsum("fvc,fac->fva", right, directions)
    slack = tolerance * np.linalg.norm(directions, axis=2)
    separated = (
        (left_projection.max(axis=1) + slack < right_projection.min(axis=1))
        | (right_projection.max(axis=1) + slack < left_projection.min(axis=1))
    ).any(axis=1)
    return bool((~separated).any())


def _has_self_intersections(positions, faces):
    points = positions[faces]
    low, high = points.min(axis=1), points.max(axis=1)
    extent = np.ptp(positions, axis=0)
    tolerance = 64 * np.finfo(float).eps * max(1, extent.max())
    axis = int(np.argmax(extent))
    order = np.argsort(low[:, axis])
    stops = np.searchsorted(low[order, axis], high[order, axis] + tolerance, side="right")
    left_batch, right_batch = [], []
    batch_size = 0

    def inspect_batch():
        left, right = np.concatenate(left_batch), np.concatenate(right_batch)
        shared = (faces[left, :, None] == faces[right, None, :]).any(axis=(1, 2))
        return _overlapping_triangles(points[left], points[right], shared, tolerance)

    for i, face in enumerate(order):
        candidates = order[i + 1:stops[i]]
        candidates = candidates[
            ((low[candidates] <= high[face] + tolerance) & (high[candidates] >= low[face] - tolerance)).all(axis=1)
        ]
        if len(candidates):
            left_batch.append(np.full(len(candidates), face))
            right_batch.append(candidates)
            batch_size += len(candidates)
        if batch_size >= 4096:
            if inspect_batch():
                return True
            left_batch.clear()
            right_batch.clear()
            batch_size = 0
    return bool(left_batch) and inspect_batch()


def _contains_point(shell, point):
    a, b, c = np.moveaxis(shell - point, 1, 0)
    la, lb, lc = np.linalg.norm(shell - point, axis=2).T
    numerator = np.einsum("ij,ij->i", a, np.cross(b, c))
    denominator = (
        la * lb * lc
        + np.einsum("ij,ij->i", a, b) * lc
        + np.einsum("ij,ij->i", b, c) * la
        + np.einsum("ij,ij->i", c, a) * lb
    )
    return abs(np.arctan2(numerator, denominator).sum()) > math.pi


def _orient_closed_shells(positions, faces, components):
    order = np.argsort(components, kind="stable")
    groups = np.split(order, np.flatnonzero(np.diff(components[order])) + 1)
    shells = [positions[faces[group]] for group in groups]
    lows = np.asarray([shell.min(axis=(0, 1)) for shell in shells])
    highs = np.asarray([shell.max(axis=(0, 1)) for shell in shells])
    result = faces.copy()
    for i, (group, shell) in enumerate(zip(groups, shells)):
        a, b, c = np.moveaxis(shell - lows[i], 1, 0)
        volume = np.einsum("ij,ij->", a, np.cross(b, c)) / 6
        if not math.isfinite(volume) or volume == 0:
            raise ValueError("OBJ 的封闭壳体未形成有效体积。")
        inside_bounds = ((lows <= lows[i]) & (highs >= highs[i])).all(axis=1)
        inside_bounds[i] = False
        # Nested components alternate material and cavity. Their winding
        # must follow the same convention regardless of OBJ face order.
        enclosed = sum(
            _contains_point(shells[j], shell[0, 0])
            for j in np.flatnonzero(inside_bounds)
        )
        if (volume > 0) == bool(enclosed % 2):
            result[group] = result[group][:, [0, 2, 1]]
    return result


def build_printable_solid(mesh, thickness_mm):
    """Extrude open components opposite their normals and stitch the boundary loops."""
    if not mesh.boundary_edge_count:
        if _has_self_intersections(mesh.positions, mesh.triangles):
            raise ValueError("OBJ 的封闭壳体存在自交。")
        faces = _orient_closed_shells(mesh.positions, mesh.triangles, mesh.face_components)
        return Solid(mesh.positions, faces, mesh.original_vertex_count)
    try:
        thickness = float(thickness_mm)
    except (TypeError, ValueError) as error:
        raise ValueError("开放曲面的加厚厚度须为大于零的有限数值。") from error
    if not math.isfinite(thickness) or thickness <= 0:
        raise ValueError("开放曲面的加厚厚度须为大于零的有限数值。")

    positions, triangles = mesh.positions, mesh.triangles
    boundary = mesh.boundary_edges
    vertex_components = np.empty(len(positions), dtype=np.intp)
    vertex_components[triangles.ravel()] = np.repeat(mesh.face_components, 3)
    open_components = np.unique(vertex_components[boundary])
    open_faces = triangles[np.isin(mesh.face_components, open_components)]
    opened = np.unique(open_faces)
    vertex_normals, face_normals = _vertex_normals(positions, open_faces)
    normal_length = np.linalg.norm(vertex_normals[opened], axis=1)
    if not np.isfinite(normal_length).all() or np.any(normal_length <= 1e-12):
        raise ValueError("开放曲面上存在无法确定加厚方向的顶点。")
    # Keep the imported surface as the outer face and add the shell material
    # on the negative-normal side. Centering the offset would move the visible
    # Open surface away from its imported position.
    offset = (vertex_normals[opened] / normal_length[:, None]) * thickness

    outer = positions.copy()
    inner = np.empty(len(positions), dtype=np.intp)
    inner[opened] = np.arange(len(positions), len(positions) + len(opened))
    shell_positions = np.vstack((outer, positions[opened] - offset))
    distinct_sides = (shell_positions[opened] != shell_positions[inner[opened]]).any(axis=1)
    if not np.isfinite(shell_positions).all() or not distinct_sides.all():
        raise ValueError("指定厚度无法形成有效的实体边界。")

    for faces in (open_faces, inner[open_faces]):
        normals = _normals(shell_positions, faces)
        if np.any(np.einsum("ij,ij->i", normals, face_normals) <= 0):
            raise ValueError("加厚后网格出现反转或退化三角面，请减小厚度。")

    a, b = boundary.T
    walls = np.concatenate((
        np.column_stack((b, a, inner[a])),
        np.column_stack((b, inner[a], inner[b])),
    ))
    shell_faces = np.vstack((triangles, inner[open_faces][:, [0, 2, 1]], walls))
    shell_faces, _, components = _topology(shell_positions, shell_faces, require_closed=True, repair=False)
    if _has_self_intersections(shell_positions, shell_faces):
        raise ValueError("加厚后的实体外壳存在自交，请减小厚度或修复原曲面。")
    shell_faces = _orient_closed_shells(shell_positions, shell_faces, components)
    return Solid(shell_positions, shell_faces, mesh.original_vertex_count)
