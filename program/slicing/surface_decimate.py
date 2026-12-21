"""Conservative quadric edge-collapse decimation for closed triangle shells."""

from dataclasses import dataclass
import heapq
import math

import numpy as np


@dataclass(frozen=True)
class DecimatedSurface:
    positions: np.ndarray
    triangles: np.ndarray
    original_triangles: int

    @property
    def reduced(self):
        return len(self.triangles) < self.original_triangles


def _vertex_quadrics(positions, triangles):
    a, b, c = np.moveaxis(positions[triangles], 1, 0)
    normal = np.cross(b - a, c - a)
    double_area = np.linalg.norm(normal, axis=1)
    valid = double_area > 1e-15
    unit = np.zeros_like(normal)
    unit[valid] = normal[valid] / double_area[valid, None]
    plane = np.column_stack((unit, -np.einsum("ij,ij->i", unit, a)))
    face_q = np.einsum("fi,fj->fij", plane, plane) * (double_area / 2)[:, None, None]
    quadrics = np.zeros((len(positions), 4, 4), dtype=np.float64)
    np.add.at(quadrics, triangles.ravel(), np.repeat(face_q, 3, axis=0))
    return quadrics, valid


def _optimal_position(quadrics, u, v, positions):
    combined = quadrics[u] + quadrics[v]
    a = combined[:3, :3]
    b = combined[:3, 3]
    edge_length = float(np.linalg.norm(positions[u] - positions[v]))
    midpoint = (positions[u] + positions[v]) * 0.5
    if edge_length <= 1e-15:
        return 0.0, midpoint
    try:
        point = np.linalg.solve(a, -b)
    except np.linalg.LinAlgError:
        point = midpoint
    if (not np.isfinite(point).all()
            or max(np.linalg.norm(point - positions[u]),
                   np.linalg.norm(point - positions[v])) > 2.5 * edge_length):
        point = midpoint
    homogeneous = np.append(point, 1.0)
    cost = float(homogeneous @ combined @ homogeneous)
    return max(0.0, cost), point


def _edge_points_costs(quadrics, u, v, positions):
    combined = quadrics[u] + quadrics[v]
    a = combined[:, :3, :3]
    b = combined[:, :3, 3]
    midpoint = (positions[u] + positions[v]) * 0.5
    points = midpoint.copy()
    determinant = np.linalg.det(a)
    valid = np.isfinite(determinant) & (np.abs(determinant) > 1e-12)
    if valid.any():
        try:
            points[valid] = np.linalg.solve(a[valid], -b[valid, :, None])[..., 0]
        except np.linalg.LinAlgError:
            pass
    edge_length = np.linalg.norm(positions[u] - positions[v], axis=1)
    displacement = np.maximum(
        np.linalg.norm(points - positions[u], axis=1),
        np.linalg.norm(points - positions[v], axis=1),
    )
    fallback = (~np.isfinite(points).all(axis=1)) | (displacement > 2.5 * edge_length)
    points[fallback] = midpoint[fallback]
    homogeneous = np.column_stack((points, np.ones(len(points))))
    costs = np.einsum("ei,eij,ej->e", homogeneous, combined, homogeneous)
    costs = np.maximum(0.0, costs)
    return costs, points


def _initial_edges(faces, quadrics, positions):
    edges = np.vstack((faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]))
    edges = np.unique(np.sort(edges, axis=1), axis=0)
    u, v = edges[:, 0], edges[:, 1]
    costs, _ = _edge_points_costs(quadrics, u, v, positions)
    return u, v, costs


def decimate_closed_surface(positions, triangles, target_triangles):
    """Reduce a closed manifold shell while protecting its local topology."""
    positions = np.asarray(positions, dtype=np.float64)
    faces = np.asarray(triangles, dtype=np.intp).copy()
    original_triangles = len(faces)
    target = max(4, int(target_triangles))
    if original_triangles <= target:
        return DecimatedSurface(positions, faces, original_triangles)

    quadrics, valid_faces = _vertex_quadrics(positions, faces)
    if not valid_faces.all():
        faces = faces[valid_faces]
        quadrics, _ = _vertex_quadrics(positions, faces)
        original_triangles = len(faces)
        if original_triangles <= target:
            return DecimatedSurface(positions, faces, original_triangles)

    vertex_faces = [set() for _ in range(len(positions))]
    neighbors = [set() for _ in range(len(positions))]
    for index, (a, b, c) in enumerate(faces):
        vertex_faces[a].add(index)
        vertex_faces[b].add(index)
        vertex_faces[c].add(index)
        neighbors[a].update((b, c))
        neighbors[b].update((a, c))
        neighbors[c].update((a, b))

    active_vertices = np.ones(len(positions), dtype=bool)
    active_faces = np.ones(len(faces), dtype=bool)
    versions = np.zeros(len(positions), dtype=np.int64)
    active_count = len(faces)

    u, v, costs = _initial_edges(faces, quadrics, positions)
    heap = [(float(costs[i]), i, int(u[i]), int(v[i]), 0, 0) for i in range(len(u))]
    heapq.heapify(heap)
    serial = len(heap)

    def face_normal(coords):
        return np.cross(coords[:, 1] - coords[:, 0], coords[:, 2] - coords[:, 0])

    while active_count > target and heap:
        _, _, u_id, v_id, u_version, v_version = heapq.heappop(heap)
        if not active_vertices[u_id] or not active_vertices[v_id]:
            continue
        if versions[u_id] != u_version or versions[v_id] != v_version:
            continue
        if v_id not in neighbors[u_id]:
            continue

        shared = vertex_faces[u_id] & vertex_faces[v_id]
        common = neighbors[u_id] & neighbors[v_id]
        if len(shared) != 2 or len(common) != 2:
            continue

        _, point = _optimal_position(quadrics, u_id, v_id, positions)
        keep_indices = list((vertex_faces[v_id] - shared) | (vertex_faces[u_id] - shared))
        if not keep_indices:
            continue
        old_triangles = faces[np.asarray(keep_indices, dtype=np.intp)]
        old_coords = positions[old_triangles]
        old_normals = face_normal(old_coords)
        new_triangles = old_triangles.copy()
        new_triangles[new_triangles == u_id] = v_id
        if np.any(
            (new_triangles[:, 0] == new_triangles[:, 1])
            | (new_triangles[:, 1] == new_triangles[:, 2])
            | (new_triangles[:, 2] == new_triangles[:, 0])
        ):
            continue
        new_coords = positions[new_triangles].copy()
        new_coords[new_triangles == v_id] = point
        new_normals = face_normal(new_coords)
        old_length = np.linalg.norm(old_normals, axis=1)
        new_length = np.linalg.norm(new_normals, axis=1)
        if (np.any(new_length <= 1e-14) or np.any(old_length <= 1e-14)
                or np.any(np.einsum("ij,ij->i", old_normals, new_normals)
                          <= 0.1 * old_length * new_length)):
            continue

        affected = {v_id}
        affected.update(neighbors[u_id])
        affected.update(neighbors[v_id])
        affected.discard(u_id)

        positions[v_id] = point
        quadrics[v_id] += quadrics[u_id]
        versions[v_id] += 1

        for face_index in shared:
            active_faces[face_index] = False
            active_count -= 1
            for vertex in faces[face_index]:
                vertex_faces[vertex].discard(face_index)

        for face_index in vertex_faces[u_id] - shared:
            triangle = faces[face_index]
            triangle[triangle == u_id] = v_id
            faces[face_index] = triangle
            vertex_faces[v_id].add(face_index)
        vertex_faces[u_id].clear()
        active_vertices[u_id] = False
        versions[u_id] += 1
        neighbors[u_id].clear()

        for vertex in affected:
            updated = set()
            for face_index in vertex_faces[vertex]:
                if active_faces[face_index]:
                    updated.update(int(other) for other in faces[face_index] if other != vertex)
            neighbors[vertex] = updated

        others = np.asarray(
            [other for other in neighbors[v_id] if active_vertices[other]],
            dtype=np.intp,
        )
        if len(others):
            neighbor_costs, _ = _edge_points_costs(
                quadrics,
                np.full(len(others), v_id, dtype=np.intp),
                others,
                positions,
            )
            for other, cost in zip(others, neighbor_costs):
                heapq.heappush(heap, (
                    float(cost),
                    serial,
                    int(v_id),
                    int(other),
                    int(versions[v_id]),
                    int(versions[other]),
                ))
                serial += 1

    final_faces = faces[active_faces]
    used, inverse = np.unique(final_faces, return_inverse=True)
    return DecimatedSurface(
        positions[used],
        inverse.reshape(final_faces.shape),
        original_triangles,
    )


def recommended_surface_triangles(positions, triangles, target_edge_mm):
    positions = np.asarray(positions, dtype=np.float64)
    triangles = np.asarray(triangles, dtype=np.intp)
    a, b, c = np.moveaxis(positions[triangles], 1, 0)
    area = float(np.linalg.norm(np.cross(b - a, c - a), axis=1).sum() / 2)
    equilateral = math.sqrt(3) * float(target_edge_mm) ** 2 / 4
    return max(8000, int(math.ceil(4 * area / max(equilateral, 1e-15))))
