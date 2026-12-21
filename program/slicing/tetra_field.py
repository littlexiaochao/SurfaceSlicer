"""Combine a tetrahedral Heat Method solution with height and extract layers."""

import numpy as np
from scipy.spatial import cKDTree

if __package__:
    from .isosurfaces import DEFAULT_FIRST_LAYER_HEIGHT_MM, build_isosurfaces
    from .mesh_geometry import CAD_COORDINATE_SYSTEM
    from .overhang import DEFAULT_OVERHANG_THRESHOLD_DEG, analyze_isosurface_overhangs
    from .tetra_heat import solve_tetra_distance
else:
    from isosurfaces import DEFAULT_FIRST_LAYER_HEIGHT_MM, build_isosurfaces
    from mesh_geometry import CAD_COORDINATE_SYSTEM
    from overhang import DEFAULT_OVERHANG_THRESHOLD_DEG, analyze_isosurface_overhangs
    from tetra_heat import solve_tetra_distance


_FACES = np.array([[1, 2, 3], [0, 3, 2], [0, 1, 3], [0, 2, 1]])
_EDGES = np.array([[0, 1], [0, 2], [0, 3], [1, 2], [1, 3], [2, 3]])


def _geometry(volume):
    corners = volume.positions[volume.tetrahedra]
    vectors = corners[:, 1:] - corners[:, :1]
    determinant = np.einsum("ij,ij->i", vectors[:, 0], np.cross(vectors[:, 1], vectors[:, 2]))
    oriented = volume.tetrahedra.copy()
    inverted = determinant < 0
    oriented[inverted] = oriented[inverted][:, [1, 0, 2, 3]]
    faces = oriented[:, _FACES].reshape(-1, 3)
    _, representatives, counts = np.unique(np.sort(faces, axis=1), axis=0, return_index=True, return_counts=True)
    boundary = faces[representatives[counts == 1]]
    boundary_nodes, local = np.unique(boundary, return_inverse=True)

    differences = corners[:, _EDGES[:, 1]] - corners[:, _EDGES[:, 0]]
    edge_square_sum = np.einsum("ijk,ijk->i", differences, differences)
    # Unit mean ratio is a regular tetrahedron. It drops towards zero for flat cells.
    mean_ratio = 12 * (abs(determinant) / 2) ** (2 / 3) / edge_square_sum
    interior = np.ones(len(volume.positions), dtype=bool)
    interior[boundary_nodes] = False
    inside = volume.positions[interior]
    quality = {
        "mean_ratio_min": float(mean_ratio.min()),
        "mean_ratio_p05": float(np.quantile(mean_ratio, 0.05)),
        "mean_ratio_median": float(np.median(mean_ratio)),
        "interior_vertex_count": len(inside),
        "volume_mm3": float(abs(determinant).sum() / 6),
    }
    if len(inside) > 1:
        nearest = cKDTree(inside).query(inside, k=2)[0][:, 1]
        quality.update({
            "interior_spacing_p05_mm": float(np.quantile(nearest, 0.05)),
            "interior_spacing_median_mm": float(np.median(nearest)),
            "interior_spacing_p95_mm": float(np.quantile(nearest, 0.95)),
        })
    return boundary_nodes, local.ravel(), quality


def _json_values(values):
    return np.where(np.isfinite(values), values, None).tolist()


def prepare_tetra_field(volume, source_z_mm):
    return (volume, solve_tetra_distance(volume, source_z_mm), *_geometry(volume))


def build_tetra_result(prepared, height_mm, mesh_size_mm, strength, spacing,
                       first_layer_height_mm=DEFAULT_FIRST_LAYER_HEIGHT_MM,
                       overhang_threshold_deg=DEFAULT_OVERHANG_THRESHOLD_DEG):
    volume, distance, boundary_nodes, boundary_triangles, quality = prepared
    base_z = float(volume.positions[:, 2].min())
    source_z = base_z + height_mm
    vertical = volume.positions[:, 2] - source_z
    rise = np.maximum(0, vertical)
    if strength == 1:
        mixed = rise
    elif strength == 0:
        mixed = distance
    else:
        mixed = (1 - strength) * distance + strength * rise

    max_mixed = float(mixed[np.isfinite(mixed)].max(initial=0))
    boundary_mixed = mixed[boundary_nodes]
    finite = np.isfinite(boundary_mixed)
    relative = np.zeros_like(boundary_mixed)
    relative[finite] = 1 - boundary_mixed[finite] / max_mixed if max_mixed > 0 else 1
    field = {
        "mode": "tetra",
        "positions": volume.positions[boundary_nodes].ravel().tolist(),
        "triangles": boundary_triangles.tolist(),
        "distance_mm": _json_values(distance[boundary_nodes]),
        "slice_field_mm": _json_values(boundary_mixed),
        "relative_slice_field": relative.tolist(),
        "max_slice_field_mm": max_mixed,
        "height_mm": height_mm,
        "first_layer_height_mm": first_layer_height_mm,
        "base_z_mm": base_z,
        "height_strength": strength,
        "height_axis": "Z",
        "coordinate_system": CAD_COORDINATE_SYSTEM,
        "units": "mm",
        "tetra_grid": {
            "mesh_size_mm": mesh_size_mm,
            "positions": volume.positions.ravel().tolist(),
            "tetrahedra": volume.tetrahedra.ravel().tolist(),
            "distance_mm": _json_values(distance),
            "slice_field_mm": _json_values(mixed),
            "quality": quality,
        },
    }
    if spacing is not None:
        surfaces = build_isosurfaces(volume, mixed, source_z, spacing, first_layer_height_mm)
        field["spacing_mm"] = spacing
        field["isosurfaces"] = surfaces
        field["overhang"] = analyze_isosurface_overhangs(
            surfaces,
            volume.positions[boundary_nodes],
            boundary_triangles,
            overhang_threshold_deg,
        )
    return field
