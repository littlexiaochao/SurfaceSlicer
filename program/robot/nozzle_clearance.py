"""Fast workpiece collision screening from the tool-head clearance angle."""

import math
from pathlib import Path

import numpy as np

if __package__:
    from .robot_motion import _TOOL_FRAME, _tcp_rotation_batch
else:
    from robot_motion import _TOOL_FRAME, _tcp_rotation_batch


# Kept as the small preview marker profile in path_preview.js. Collision
# screening uses the real extruder mesh clearance angle below.
NOZZLE_PROFILE = {
    'tip_radius': 0.18,
    'shoulder_radius': 1.2,
    'shoulder_height': 2.4,
    'body_height': 4.0,
    'tip_contact_height': 0.06,
}
_EPS = 1e-8


def _convex_hull_2d(points):
    ordered = sorted(set(points))
    if len(ordered) <= 1:
        return ordered

    def cross(origin, first, second):
        return ((first[0] - origin[0]) * (second[1] - origin[1])
                - (first[1] - origin[1]) * (second[0] - origin[0]))

    lower = []
    for point in ordered:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 0:
            lower.pop()
        lower.append(point)
    upper = []
    for point in reversed(ordered):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 0:
            upper.pop()
        upper.append(point)
    return lower[:-1] + upper[:-1]


def nozzle_clearance_angle_deg(profile=None):
    """Fallback clearance angle from the small preview nozzle profile."""

    profile = profile or NOZZLE_PROFILE
    section = (
        (0.0, 0.0),
        (profile['tip_radius'], 0.0),
        (profile['shoulder_radius'], profile['shoulder_height']),
        (profile['shoulder_radius'], profile['body_height']),
        (0.0, profile['body_height']),
    )
    hull = _convex_hull_2d(section)
    rays = [
        math.degrees(math.atan2(height, radius))
        for radius, height in hull
        if height > 1e-9 and radius > 1e-9
    ]
    if not rays:
        raise ValueError('喷嘴轮廓无法计算最小避让角。')
    return min(rays)


def _toolhead_clearance_angle_deg():
    """Minimum apex-to-convex-hull angle of the actual extruder mesh."""

    path = Path(__file__).resolve().parent.parent.parent / '工具头' / '挤出头1.obj'
    if not path.is_file():
        return nozzle_clearance_angle_deg()
    vertices = []
    with path.open(encoding='utf-8', errors='ignore') as stream:
        for line in stream:
            if not line.startswith('v '):
                continue
            fields = line.split()
            if len(fields) < 4:
                continue
            x, y, z = (float(value) for value in fields[1:4])
            # Match robot_preview.js: Rx(90°) maps the OBJ's +Y to tool0 +Z.
            vertices.append([x, -z, y])
    if not vertices:
        return nozzle_clearance_angle_deg()

    tool0_m = np.asarray(vertices, dtype=float) / 1000.0
    tool0_rotation = _TOOL_FRAME[:3, :3]
    tool0_origin = _TOOL_FRAME[:3, 3]
    tcp_mm = ((tool0_m - tool0_origin) @ tool0_rotation) * 1000.0

    # The extruder body extends opposite the KUKA TCP +X axis. Each point has
    # axial distance z and radial distance r from the nozzle tip. The angle
    # atan2(z, r) is its clearance angle above the plane normal to the tool.
    axial = -tcp_mm[:, 0]
    radial = np.hypot(tcp_mm[:, 1], tcp_mm[:, 2])
    valid = (axial > 1e-6) & (radial > 1e-6)
    if not valid.any():
        return nozzle_clearance_angle_deg()
    profile_points = [
        (round(float(radius), 6), round(float(height), 6))
        for radius, height in zip(radial[valid], axial[valid])
    ]
    hull = _convex_hull_2d(profile_points)
    rays = [
        math.degrees(math.atan2(height, radius))
        for radius, height in hull
        if height > 1e-9 and radius > 1e-9
    ]
    return min(rays) if rays else nozzle_clearance_angle_deg()


TOOLHEAD_CLEARANCE_ANGLE_DEG = _toolhead_clearance_angle_deg()
NOZZLE_MIN_CLEARANCE_ANGLE_DEG = TOOLHEAD_CLEARANCE_ANGLE_DEG
WORKPIECE_COLLISION_TOLERANCE_DEG = 10.0


def max_surface_tilt_deg(paths):
    """Largest surface-normal tilt from +Z across the supplied path nodes."""

    maximum = 0.0
    for path in paths:
        values = path.get('surface_normals')
        if not values:
            continue
        normals = np.asarray(values, dtype=float).reshape(-1, 3)
        lengths = np.linalg.norm(normals, axis=1)
        valid = lengths > _EPS
        if not valid.any():
            continue
        cosine = np.clip(normals[valid, 2] / lengths[valid], -1.0, 1.0)
        maximum = max(maximum, float(np.degrees(np.arccos(cosine)).max()))
    return maximum


def _path_normals(path):
    point_count = len(path.get('points', [])) // 3
    if point_count <= 0:
        return np.zeros((0, 3), dtype=float)
    normals = np.tile(np.array([0.0, 0.0, 1.0]), (point_count, 1))
    values = path.get('surface_normals')
    if not values:
        return normals
    values = np.asarray(values, dtype=float).reshape(-1, 3)
    count = min(point_count, len(values))
    lengths = np.linalg.norm(values[:count], axis=1)
    valid = lengths > _EPS
    if valid.any():
        normals[:count][valid] = values[:count][valid] / lengths[valid, None]
    return normals


def check_nozzle_nodes(paths, surface=None, previous_surface=None, z_world_weight=1.0):
    """Compare rotated node normals with the tool axis and mark collisions."""

    del surface, previous_surface
    if not paths:
        return 0
    threshold = NOZZLE_MIN_CLEARANCE_ANGLE_DEG
    hit_count = 0
    normals_by_path = [_path_normals(path) for path in paths]
    nonempty_normals = [normals for normals in normals_by_path if len(normals)]
    if not nonempty_normals:
        return 0
    all_normals = np.vstack(nonempty_normals)
    frames = _tcp_rotation_batch(all_normals, z_world_weight)
    # In the existing KRL calibration the extruder body extends opposite TCP
    # +X, so -R[:, 0] is its actual outward axis. Comparing the node normal
    # with that axis is equivalent to rotating the normal into the tool frame.
    tool_axes = -frames[:, :, 0]
    global_cosine = np.clip(all_normals[:, 2], -1.0, 1.0)
    relative_cosine = np.clip(
        np.einsum('ij,ij->i', all_normals, tool_axes),
        -1.0,
        1.0,
    )
    global_tilts = np.degrees(np.arccos(global_cosine))
    relative_tilts = np.degrees(np.arccos(relative_cosine))
    offset = 0
    for path, normals in zip(paths, normals_by_path):
        count = len(normals)
        if not count:
            continue
        surface_tilt = global_tilts[offset:offset + count]
        toolhead_tilt = relative_tilts[offset:offset + count]
        offset += count
        excess = np.maximum(0.0, toolhead_tilt - threshold)
        collision = excess > WORKPIECE_COLLISION_TOLERANCE_DEG + 1e-9
        path['node_collision'] = collision.tolist()
        path['surface_tilt_deg'] = np.round(surface_tilt, 6).tolist()
        path['toolhead_tilt_deg'] = np.round(toolhead_tilt, 6).tolist()
        path['node_collision_excess_deg'] = np.round(excess, 6).tolist()
        path['collision_clearance_angle_deg'] = round(threshold, 6)
        path['collision_tolerance_deg'] = WORKPIECE_COLLISION_TOLERANCE_DEG
        hit_count += int(np.count_nonzero(collision))
    return hit_count


def recompute_layer_collisions(layer, z_world_weight):
    """Re-evaluate printed path nodes for the selected tool-head orientation."""

    paths = []
    for path in layer.get('paths', []):
        if not path.get('surface_normals'):
            continue
        role = path.get('role')
        printed = (
            path.get('from_layer', layer['layer']) == layer['layer']
            and path.get('line_width_mm', 0.0) > 0
            and role not in ('travel', 'flow_calibration')
        )
        filament_move = role in ('prime', 'retract')
        if printed or filament_move:
            paths.append(path)
    if not paths:
        return 0
    return check_nozzle_nodes(paths, z_world_weight=z_world_weight)
