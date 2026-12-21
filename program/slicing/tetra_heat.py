"""Tetrahedral finite-element Heat Method using millimeter coordinates."""

import numpy as np
from scipy.sparse import coo_matrix, diags
from scipy.sparse.csgraph import connected_components
from scipy.sparse.linalg import spsolve


_MAX_ACTIVE_VERTICES = 100_000
_EDGE_START, _EDGE_END = np.triu_indices(4, k=1)


def _basis_gradients(positions, tetrahedra):
    corners = positions[tetrahedra]
    edges = corners[:, 1:] - corners[:, :1]
    a, b, c = np.moveaxis(edges, 1, 0)
    normals = np.stack((np.cross(b, c), np.cross(c, a), np.cross(a, b)), axis=1)
    determinant = np.einsum("ij,ij->i", a, normals[:, 0])
    length = np.max(np.abs(edges), axis=(1, 2))
    valid = np.abs(determinant) > 8 * np.finfo(float).eps * length ** 3
    gradients = np.full((len(tetrahedra), 4, 3), np.nan)
    gradients[valid, 1:] = normals[valid] / determinant[valid, None, None]
    gradients[valid, 0] = -gradients[valid, 1:].sum(axis=1)
    return gradients, np.where(valid, np.abs(determinant) / 6, 0)


def _reachable_vertices(tetrahedra, source):
    first = np.repeat(tetrahedra[:, 0], 3)
    others = tetrahedra[:, 1:].ravel()
    graph = coo_matrix((np.ones(len(first), dtype=bool), (first, others)),
                       shape=(len(source), len(source))).tocsr()
    _, components = connected_components(graph, directed=False)
    return np.isin(components, np.unique(components[source]))


def _solve_reachable(positions, tetrahedra, gradients, volumes, source):
    vertex_count = len(positions)
    free = ~source
    if np.count_nonzero(free) > _MAX_ACTIVE_VERTICES:
        raise ValueError(f"四面体求解区域超过 {_MAX_ACTIVE_VERTICES:,} 个活动顶点，请增大网格尺寸。")

    edge_a = tetrahedra[:, _EDGE_START].ravel()
    edge_b = tetrahedra[:, _EDGE_END].ravel()
    shape = (vertex_count, vertex_count)
    keys = np.ravel_multi_index((np.minimum(edge_a, edge_b), np.maximum(edge_a, edge_b)), shape)
    a, b = np.unravel_index(np.unique(keys), shape)
    time = np.linalg.norm(positions[a] - positions[b], axis=1).mean() ** 2

    local_stiffness = np.einsum("tic,tjc,t->tij", gradients, gradients, volumes)
    stiffness = coo_matrix((local_stiffness.ravel(),
                            (np.repeat(tetrahedra, 4, axis=1).ravel(), np.tile(tetrahedra, (1, 4)).ravel())),
                           shape=shape).tocsr()
    mass = np.bincount(tetrahedra.ravel(), weights=np.repeat(volumes / 4, 4), minlength=vertex_count)
    reduced = stiffness[free][:, free].tocsc()
    mass_free = diags(mass[free], format="csc")

    # One implicit diffusion step with the source held at one. Free exterior
    # faces have the natural zero-flux condition of the weak formulation.
    heat = source.astype(float)
    load = -(stiffness @ heat)[free]
    limits = np.finfo(float)
    for _ in range(5):
        heat[free] = spsolve(mass_free + time * reduced, time * load)
        if not np.isfinite(heat).all():
            raise ValueError("四面体热扩散未能求得有限结果。")
        magnitude = np.abs(heat[free])
        if not np.any((magnitude > 0) & (magnitude < limits.tiny / limits.eps)):
            break
        time *= 2
    else:
        raise ValueError("四面体远场热量已低于数值精度，请尝试增大网格尺寸。")

    local_heat = heat[tetrahedra]
    flow = -np.einsum("tic,ti->tc", gradients, local_heat - local_heat[:, :1])
    scale = np.abs(flow).max(axis=1, keepdims=True)
    np.divide(flow, scale, out=flow, where=scale > 0)
    length = np.linalg.norm(flow, axis=1, keepdims=True)
    np.divide(flow, length, out=flow, where=length > 0)

    # Minimize the volume-weighted squared difference between grad(distance)
    # and the normalized downhill heat direction, with distance zero at the source.
    local_load = np.einsum("tic,tc,t->ti", gradients, flow, volumes)
    rhs = np.bincount(tetrahedra.ravel(), weights=local_load.ravel(), minlength=vertex_count)
    distance = np.zeros(vertex_count)
    distance[free] = spsolve(reduced, rhs[free])
    if not np.isfinite(distance).all():
        raise ValueError("四面体距离重建未能得出有限结果。")
    return np.maximum(distance, 0)


def solve_tetra_distance(volume, source_z_mm):
    """Return distance in mm per vertex of a solid mesh conformed to the source plane.

    The lower region and source plane have distance zero. Vertices above the plane
    that belong to a component without a source have distance NaN.
    """
    source_z_mm = float(source_z_mm)
    if not np.isfinite(source_z_mm):
        raise ValueError("热源高度必须是有限数值。")

    positions = np.asarray(volume.positions, dtype=float)
    tetrahedra = np.asarray(volume.tetrahedra, dtype=np.intp)
    height = positions[:, 2]
    source = height <= source_z_mm
    distance = np.full(len(positions), np.nan)
    distance[source] = 0
    tetrahedra = tetrahedra[~source[tetrahedra].all(axis=1)]
    if not len(tetrahedra) or not source[tetrahedra].any():
        return distance
    if np.any(height[tetrahedra] < source_z_mm):
        raise ValueError("四面体网格必须沿热源平面切分后才能求解。")

    gradients, volumes = _basis_gradients(positions, tetrahedra)
    valid = volumes > 0
    tetrahedra = tetrahedra[valid]
    if not len(tetrahedra):
        return distance

    vertices, local = np.unique(tetrahedra, return_inverse=True)
    local = local.reshape(tetrahedra.shape)
    reachable = _reachable_vertices(local, source[vertices])
    if not reachable.any():
        return distance
    kept = reachable[local[:, 0]]
    kept_vertices = vertices[reachable]
    indices = np.cumsum(reachable) - 1
    distance[kept_vertices] = _solve_reachable(positions[kept_vertices], indices[local[kept]],
                                               gradients[valid][kept], volumes[valid][kept],
                                               source[kept_vertices])
    return distance
