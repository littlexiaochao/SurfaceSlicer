"""Build boundary-conforming tetrahedra and an optional shared heat-source face."""

from dataclasses import dataclass
import io
import math
from pathlib import Path
import subprocess
import sys
from threading import Lock
from types import SimpleNamespace
from typing import Optional

import gmsh
import numpy as np
import triangle
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

if __package__:
    from .mesh_geometry import _split_at_height
    from .solid_mesh import _contains_point
    from .surface_decimate import decimate_closed_surface, recommended_surface_triangles
else:
    from mesh_geometry import _split_at_height
    from solid_mesh import _contains_point
    from surface_decimate import decimate_closed_surface, recommended_surface_triangles


_GMSH_LOCK = Lock()
_MAX_TETRAHEDRA = 250_000


@dataclass(frozen=True)
class TetraVolume:
    positions: np.ndarray
    tetrahedra: np.ndarray
    surface_positions: Optional[np.ndarray] = None
    surface_triangles: Optional[np.ndarray] = None


def _boundary_edges(triangles):
    edges = np.column_stack((triangles.ravel(), triangles[:, [1, 2, 0]].ravel()))
    unique, count = np.unique(np.sort(edges, axis=1), axis=0, return_counts=True)
    return unique[count == 1]


def _cut_cap(positions, edges, source_z, size):
    vertices, inverse = np.unique(edges, return_inverse=True)
    segments = inverse.reshape(edges.shape).astype(np.int32)
    plane = positions[vertices, :2]
    edge_size = min(size, float(np.ptp(plane, axis=0).max()))
    area = math.sqrt(3) * edge_size ** 2 / 4
    try:
        result = triangle.triangulate(
            {"vertices": plane, "segments": segments},
            f"pq22a{area:.18f}YYQS{_MAX_TETRAHEDRA // 4}",
        )
    except (ValueError, RuntimeError) as error:
        raise ValueError("无法三角剖分热源平面的截面。") from error
    if "triangles" not in result or not np.array_equal(result["vertices"][:len(plane)], plane):
        raise ValueError("热源平面的截面无法保持与实体边界的共形连接。")

    planar_points = result["vertices"]
    faces = result["triangles"].astype(np.intp)
    centers = planar_points[faces].mean(axis=1)
    inside = np.zeros(len(centers), dtype=bool)
    # The constrained triangulation can contain holes without a marker.
    # Keep triangles whose centers are inside the section by ray parity.
    for start, end in plane[segments]:
        rows = np.flatnonzero((start[1] > centers[:, 1]) != (end[1] > centers[:, 1]))
        if len(rows):
            t = (centers[rows, 1] - start[1]) / (end[1] - start[1])
            inside[rows] ^= centers[rows, 0] < start[0] + t * (end[0] - start[0])
    faces = faces[inside]

    original_positions = len(positions)
    extra = planar_points[len(plane):]
    extra_xyz = np.column_stack((extra, np.full(len(extra), source_z)))
    positions = np.vstack((positions, extra_xyz))
    cap = np.concatenate((vertices, np.arange(original_positions, len(positions))))[faces]
    # The cap closes the lower volume along positive Z.
    a, b, c = np.moveaxis(positions[cap], 1, 0)
    down = np.cross(b - a, c - a)[:, 2] < 0
    cap[down] = cap[down][:, [0, 2, 1]]
    if not len(cap) or not np.array_equal(_boundary_edges(cap), edges):
        raise ValueError("热源平面截面边界与实体截线不一致。")
    return positions, cap


def _partition_shell(positions, faces, source_z, size):
    if source_z is None or not positions[:, 2].min() < source_z < positions[:, 2].max():
        return positions, [faces], [(1,)]

    positions, faces = _split_at_height(positions, faces, source_z)
    heights = positions[faces, 2]
    lower = (heights <= source_z).all(axis=1)
    coplanar = (heights == source_z).all(axis=1)
    a, b, c = np.moveaxis(positions[faces[coplanar]], 1, 0)
    lower[coplanar] = np.cross(b - a, c - a)[:, 2] > 0
    low_faces, high_faces = faces[lower], faces[~lower]
    edges = _boundary_edges(low_faces)
    if not np.array_equal(_boundary_edges(high_faces), edges):
        raise ValueError("热源平面两侧没有形成共形的截线。")
    if not len(edges):
        surfaces = [region for region in (low_faces, high_faces) if len(region)]
        return positions, surfaces, [(i,) for i in range(1, len(surfaces) + 1)]
    if not np.all(positions[edges, 2] == source_z):
        raise ValueError("切分后的实体边界不在热源平面上。")
    positions, cap = _cut_cap(positions, edges, source_z, size)
    return positions, [low_faces, high_faces, cap], [(1, 3), (2, -3)]


def _face_components(faces):
    vertices, local = np.unique(faces, return_inverse=True)
    local = local.reshape(faces.shape)
    first = np.repeat(local[:, 0], 2)
    others = local[:, 1:].ravel()
    graph = coo_matrix((np.ones(len(first), dtype=bool), (first, others)),
                       shape=(len(vertices), len(vertices)))
    _, labels = connected_components(graph, directed=False)
    return labels[local[:, 0]]


def _volume_layout(positions, surfaces, regions):
    """Give detached shells their own volumes and attach cavity loops to their exterior."""
    parts = []
    surface_tags = []
    for faces in surfaces:
        labels = _face_components(faces)
        order = np.argsort(labels, kind='stable')
        cuts = np.flatnonzero(np.diff(labels[order])) + 1
        first_tag = len(parts) + 1
        parts.extend(np.split(faces[order], cuts))
        surface_tags.append(range(first_tag, len(parts) + 1))

    volumes = []
    for region in regions:
        tags = [tag if surface > 0 else -tag
                for surface in region for tag in surface_tags[abs(surface) - 1]]
        faces = [parts[tag - 1] if tag > 0 else parts[-tag - 1][:, [0, 2, 1]] for tag in tags]
        starts = np.cumsum([0] + [len(part) for part in faces[:-1]])
        labels = _face_components(np.concatenate(faces))[starts]
        exterior = []
        cavities = []
        for component in np.unique(labels):
            members = np.flatnonzero(labels == component)
            shell_tags = [tags[i] for i in members]
            shell = positions[np.concatenate([faces[i] for i in members])]
            low, high = shell.min(axis=(0, 1)), shell.max(axis=(0, 1))
            a, b, c = np.moveaxis(shell - low, 1, 0)
            signed = float(np.einsum('ij,ij->', a, np.cross(b, c)) / 6)
            if signed > 0:
                exterior.append((signed, shell, low, high, [shell_tags]))
            elif signed < 0:
                cavities.append((shell[0, 0], low, high, shell_tags))
            else:
                raise ValueError('四面体区域包含无体积的封闭边界。')

        exterior.sort(key=lambda item: item[0])
        for sample, low, high, shell_tags in cavities:
            for _, outer, outer_low, outer_high, loops in exterior:
                if ((outer_low <= low).all() and (outer_high >= high).all()
                        and _contains_point(outer, sample)):
                    loops.append(shell_tags)
                    break
            else:
                raise ValueError('四面体区域的内腔缺少对应的外壳。')
        volumes.extend(item[-1] for item in exterior)

    return parts, volumes


def _mesh_volume(positions, surfaces, regions, size):
    with _GMSH_LOCK:
        gmsh.initialize([], readConfigFiles=False, interruptible=False)
        try:
            gmsh.option.setNumber("General.Terminal", 0)
            gmsh.option.setNumber("General.NumThreads", 1)
            gmsh.option.setNumber("Mesh.MeshOnlyEmpty", 1)
            gmsh.option.setNumber("Mesh.MeshSizeMin", size)
            gmsh.option.setNumber("Mesh.MeshSizeMax", size)
            gmsh.option.setNumber("Mesh.Algorithm3D", 1)
            gmsh.model.add("solid")
            assigned = np.zeros(len(positions), dtype=bool)
            element_tag = 1
            for tag, faces in enumerate(surfaces, start=1):
                gmsh.model.addDiscreteEntity(2, tag)
                nodes = np.unique(faces)
                nodes = nodes[~assigned[nodes]]
                if len(nodes):
                    gmsh.model.mesh.addNodes(2, tag, nodes + 1, positions[nodes].ravel())
                assigned[nodes] = True
                face_tags = np.arange(element_tag, element_tag + len(faces))
                gmsh.model.mesh.addElementsByType(tag, 2, face_tags, faces.ravel() + 1)
                element_tag += len(faces)
            for region in regions:
                loops = [gmsh.model.geo.addSurfaceLoop(shell) for shell in region]
                gmsh.model.geo.addVolume(loops)
            gmsh.model.geo.synchronize()
            gmsh.model.mesh.generate(3)
            build_options = gmsh.option.getString("General.BuildOptions").split()
            if "Netgen" in build_options:
                gmsh.model.mesh.optimize("Netgen")

            node_tags, coordinates, _ = gmsh.model.mesh.getNodes()
            _, connectivity = gmsh.model.mesh.getElementsByType(4)
        except Exception as error:
            raise ValueError("Gmsh 无法为该封闭边界生成共形四面体。") from error
        finally:
            gmsh.finalize()

    nodes = node_tags.argsort()
    points = coordinates.reshape(-1, 3)[nodes]
    tetrahedra = np.searchsorted(node_tags[nodes], connectivity).reshape(-1, 4)
    return points, tetrahedra


def tetrahedralize(solid, mesh_size_mm=1.5, source_z_mm=None):
    """Use uniformly sized constrained Delaunay tetrahedra with an exact Z cut."""
    size = float(mesh_size_mm)
    source_z = None if source_z_mm is None else float(source_z_mm)
    if not math.isfinite(size) or size <= 0:
        raise ValueError("四面体目标尺寸须为大于零的有限数值。")
    if source_z is not None and not math.isfinite(source_z):
        raise ValueError("热源平面的 Z 坐标须为有限数值。")

    positions = np.asarray(solid.positions, dtype=float)
    faces = np.asarray(solid.triangles, dtype=np.intp)
    surface_positions = None
    surface_triangles = None
    target_surface_triangles = recommended_surface_triangles(positions, faces, size)
    if len(faces) > target_surface_triangles * 1.5 and not len(_boundary_edges(faces)):
        decimated = decimate_closed_surface(positions, faces, target_surface_triangles)
        positions = decimated.positions
        faces = decimated.triangles
        surface_positions = positions.copy()
        surface_triangles = faces.copy()
    a, b, c = np.moveaxis(positions[faces] - positions.min(axis=0), 1, 0)
    boundary_volume = np.einsum("ij,ij->", a, np.cross(b, c)) / 6
    if not np.isfinite(boundary_volume) or boundary_volume == 0:
        raise ValueError("实体边界未形成有效体积。")
    if size < np.cbrt(abs(boundary_volume) / _MAX_TETRAHEDRA * 4):
        raise ValueError("预计四面体网格过密，请增大目标尺寸。")
    if boundary_volume < 0:
        faces = faces[:, [0, 2, 1]]

    shell_points, surfaces, regions = _partition_shell(positions, faces, source_z, size)
    surfaces, regions = _volume_layout(shell_points, surfaces, regions)
    nodes, tetrahedra = _mesh_volume(shell_points, surfaces, regions, size)
    if not len(tetrahedra):
        raise ValueError("四面体剖分没有生成内部单元。")
    if len(tetrahedra) > _MAX_TETRAHEDRA:
        raise ValueError("四面体网格过密，请增大目标尺寸。")
    a, b, c, d = np.moveaxis(nodes[tetrahedra], 1, 0)
    determinants = np.einsum("ij,ij->i", b - a, np.cross(c - a, d - a))
    if not np.isfinite(determinants).all() or np.any(determinants == 0):
        raise ValueError("四面体剖分包含退化单元。")
    inverted = determinants < 0
    tetrahedra[inverted] = tetrahedra[inverted][:, [0, 2, 1, 3]]
    if not math.isclose(np.abs(determinants).sum() / 6, abs(boundary_volume), rel_tol=1e-8, abs_tol=1e-9):
        raise ValueError("四面体网格的体积与原实体不一致。")
    if source_z is not None:
        heights = nodes[tetrahedra, 2]
        if np.any((heights.min(axis=1) < source_z) & (heights.max(axis=1) > source_z)):
            raise ValueError("四面体未在热源平面上形成共形切分。")

    used, inverse = np.unique(tetrahedra, return_inverse=True)
    return TetraVolume(
        nodes[used],
        inverse.reshape(tetrahedra.shape),
        surface_positions,
        surface_triangles,
    )


def mesh_solid(solid, mesh_size_mm, source_z_mm):
    """Send a validated in-memory shell to the isolated native mesher."""
    archive = io.BytesIO()
    np.savez(archive, positions=solid.positions, triangles=solid.triangles)
    return _run_mesh_worker('--stdin', mesh_size_mm, source_z_mm, archive.getvalue())


def _run_mesh_worker(source, mesh_size_mm, source_z_mm, body=None):
    source_z_arg = 'none' if source_z_mm is None else str(source_z_mm)
    command = [sys.executable, str(Path(__file__).resolve()), source, str(mesh_size_mm), source_z_arg]
    try:
        result = subprocess.run(command, input=body, capture_output=True, timeout=120)
    except subprocess.TimeoutExpired as error:
        raise ValueError("四面体剖分超时，请增大目标边长。") from error
    if result.returncode:
        detail = result.stderr.decode(errors="replace").strip().splitlines()
        raise ValueError(detail[-1] if detail else "四面体剖分进程异常退出。")
    with np.load(io.BytesIO(result.stdout), allow_pickle=False) as arrays:
        return TetraVolume(
            arrays["positions"],
            arrays["tetrahedra"],
            arrays["surface_positions"] if "surface_positions" in arrays else None,
            arrays["surface_triangles"] if "surface_triangles" in arrays else None,
        )


if __name__ == "__main__":
    if __package__:
        from .solid_mesh import load_solid_obj
    else:
        from solid_mesh import load_solid_obj

    try:
        if sys.argv[1] == '--stdin':
            with np.load(io.BytesIO(sys.stdin.buffer.read()), allow_pickle=False) as arrays:
                solid = SimpleNamespace(positions=arrays['positions'], triangles=arrays['triangles'])
        else:
            solid = load_solid_obj(sys.argv[1])
        source_z = None if sys.argv[3].lower() == 'none' else float(sys.argv[3])
        mesh = tetrahedralize(solid, float(sys.argv[2]), source_z)
    except (OSError, ValueError) as error:
        sys.exit(str(error))
    archive = io.BytesIO()
    arrays = {
        "positions": mesh.positions,
        "tetrahedra": mesh.tetrahedra,
    }
    if mesh.surface_positions is not None:
        arrays["surface_positions"] = mesh.surface_positions
        arrays["surface_triangles"] = mesh.surface_triangles
    np.savez(archive, **arrays)
    sys.stdout.buffer.write(archive.getbuffer())
