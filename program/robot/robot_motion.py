"""Map slicer nozzle targets to the KR 10 R1100-2 simulation."""

from functools import lru_cache
import math
from pathlib import Path

import numpy as np

if __package__:
    from .kuka_kinematics import RobotModel, solve_ik, solve_ik_limit_violations
    from .kuka_kinematics.geometry import pose_matrix, translation
else:
    from kuka_kinematics import RobotModel, solve_ik, solve_ik_limit_violations
    from kuka_kinematics.geometry import pose_matrix, translation


_PLATFORM_XYZABC = (680.0, 0.0, -26.0, 0.0, 0.0, 0.0)
_TOOL_XYZABC = (-106.444, 0.0, 254.011, -180.0, -30.0, 0.0)
_MODEL_PATH = Path(__file__).resolve().parent.parent / 'assets' / 'robot' / 'kr10_r1100_2.json'
_DEFAULT_NORMAL = np.array([0.0, 0.0, 1.0])
_WORLD_Z = np.array([0.0, 0.0, 1.0])
_PLATFORM_Y = np.array([0.0, 1.0, 0.0])
_PLATFORM_X = np.array([1.0, 0.0, 0.0])
_MAX_COMMANDS = 64


def _kuka_frame(xyzabc):
    x, y, z, a, b, c = xyzabc
    # KUKA ABC are yaw, pitch and roll, while the source API takes RPY.
    return pose_matrix((x / 1000.0, y / 1000.0, z / 1000.0), (c, b, a))


_PLATFORM_FRAME = _kuka_frame(_PLATFORM_XYZABC)
_TOOL_FRAME = _kuka_frame(_TOOL_XYZABC)
_PLATFORM_INVERSE = np.linalg.inv(_PLATFORM_FRAME)
_TOOL_INVERSE = np.linalg.inv(_TOOL_FRAME)


@lru_cache(maxsize=1)
def _robot_model():
    return RobotModel.from_json(_MODEL_PATH)


def _json_matrix(matrix):
    return matrix.round(12).tolist()


def _snapshot(model, angles):
    forward = model.forward(angles)
    flange = forward.flange_matrix
    return {
        'joints_deg': np.degrees(angles).round(6).tolist(),
        'link_matrices': [_json_matrix(matrix) for matrix in forward.transforms],
        'flange_matrix': _json_matrix(flange),
        'tcp_matrix': _json_matrix(flange @ _TOOL_FRAME),
    }


def robot_model_payload():
    model = _robot_model()
    return {
        'name': model.name,
        'visuals': model.visuals,
        'joints': model.limits_payload(),
        'demo_pose': _snapshot(model, model.demo_pose_rad()),
        'platform_xyzabc_mm_deg': _PLATFORM_XYZABC,
        'tool_xyzabc_mm_deg': _TOOL_XYZABC,
        'nozzle_tcp_axis': '+X',
        'max_commands': _MAX_COMMANDS,
    }


def _finite_vector(value, count, label):
    try:
        vector = np.asarray(value, dtype=float)
    except (TypeError, ValueError, OverflowError) as error:
        raise ValueError(f'{label}须为 {count} 个有限数值。') from error
    if vector.shape != (count,) or not np.all(np.isfinite(vector)):
        raise ValueError(f'{label}须为 {count} 个有限数值。')
    return vector


def tcp_z_world_weight(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError('TCP Z 轴全局权重须为 0 到 1 之间的有限数值。')
    weight = float(value)
    if not math.isfinite(weight) or not 0.0 <= weight <= 1.0:
        raise ValueError('TCP Z 轴全局权重须为 0 到 1 之间的有限数值。')
    return weight


def _blend_direction(start, end, weight):
    """Linearly blend unit directions while keeping normalized endpoints exact."""
    if weight == 0.0:
        return start.copy()
    if weight == 1.0:
        return end.copy()
    blended = (1.0 - weight) * start + weight * end
    length = float(np.linalg.norm(blended))
    if length > 1e-9:
        return blended / length
    # Opposite vectors cancel at weight 0.5. Pick a deterministic tangent.
    for reference in (_PLATFORM_X, _PLATFORM_Y):
        tangent = np.cross(start, reference)
        tangent_length = float(np.linalg.norm(tangent))
        if tangent_length > 1e-9:
            return tangent / tangent_length
    raise ValueError('无法确定 TCP 局部 Z 轴的插值方向。')


def tcp_rotation(normal, z_world_weight=0.0):
    weight = tcp_z_world_weight(z_world_weight)
    normal = np.asarray(normal, dtype=float)
    scale = np.max(np.abs(normal))
    unit_normal = normal / scale if scale > 1e-9 else _DEFAULT_NORMAL
    unit_normal /= np.linalg.norm(unit_normal)

    # The extruder body extends opposite the KUKA TCP +X axis. Interpolate
    # that tool-head direction from the path normal toward world +Z while
    # keeping the existing KRL tool calibration unchanged.
    tool_axis = _blend_direction(unit_normal, _WORLD_Z, weight)
    x_axis = -tool_axis
    y_axis = _PLATFORM_Y - x_axis * float(_PLATFORM_Y @ x_axis)
    if np.linalg.norm(y_axis) < 1e-6:
        y_axis = _PLATFORM_X - x_axis * float(_PLATFORM_X @ x_axis)
    y_axis /= np.linalg.norm(y_axis)
    z_axis = np.cross(x_axis, y_axis)
    return np.column_stack((x_axis, y_axis, z_axis))


def _target_tcp(position_mm, normal, platform_origin_m, z_world_weight=0.0):
    target = np.eye(4)
    target[:3, :3] = tcp_rotation(normal, z_world_weight)
    target[:3, 3] = position_mm / 1000.0 - platform_origin_m
    return _PLATFORM_FRAME @ target


def _tcp_rotation_batch(normals, z_world_weight=0.0):
    """Vectorized equivalent of ``tcp_rotation`` for independent path nodes."""

    normal_values = np.asarray(normals, dtype=float).reshape(-1, 3)
    count = len(normal_values)
    if not count:
        return np.zeros((0, 3, 3), dtype=float)
    maximum = np.max(np.abs(normal_values), axis=1, keepdims=True)
    defaults = np.tile(_DEFAULT_NORMAL, (count, 1))
    scaled = np.divide(
        normal_values,
        maximum,
        out=defaults.copy(),
        where=maximum > 1e-9,
    )
    lengths = np.linalg.norm(scaled, axis=1, keepdims=True)
    unit_normal = np.divide(
        scaled,
        lengths,
        out=defaults,
        where=lengths > 1e-12,
    )

    weight = tcp_z_world_weight(z_world_weight)
    if weight == 0.0:
        tool_axis = unit_normal
    elif weight == 1.0:
        tool_axis = np.tile(_WORLD_Z, (count, 1))
    else:
        blended = (1.0 - weight) * unit_normal + weight * _WORLD_Z[None, :]
        blended_length = np.linalg.norm(blended, axis=1)
        tool_axis = np.divide(
            blended,
            blended_length[:, None],
            out=np.tile(_WORLD_Z, (count, 1)),
            where=blended_length[:, None] > 1e-9,
        )
        for index in np.flatnonzero(blended_length <= 1e-9):
            tangent = np.cross(unit_normal[index], _PLATFORM_X)
            if np.linalg.norm(tangent) <= 1e-9:
                tangent = np.cross(unit_normal[index], _PLATFORM_Y)
            if np.linalg.norm(tangent) > 1e-9:
                tool_axis[index] = tangent / np.linalg.norm(tangent)

    x_axis = -tool_axis
    y_axis = _PLATFORM_Y[None, :] - x_axis * (x_axis @ _PLATFORM_Y)[:, None]
    y_length = np.linalg.norm(y_axis, axis=1)
    fallback_y = y_length < 1e-6
    if np.any(fallback_y):
        candidate_y = _PLATFORM_X[None, :] - x_axis * (x_axis @ _PLATFORM_X)[:, None]
        y_axis[fallback_y] = candidate_y[fallback_y]
        y_length[fallback_y] = np.linalg.norm(y_axis[fallback_y], axis=1)
    y_axis = np.divide(
        y_axis,
        y_length[:, None],
        out=np.tile(_PLATFORM_Y, (count, 1)),
        where=y_length[:, None] > 1e-12,
    )
    z_axis = np.cross(x_axis, y_axis)
    return np.stack((x_axis, y_axis, z_axis), axis=2)


def _minimal_rotation_between_axes(start_axes, end_axes):
    """Return the shortest base-frame rotation mapping each start axis to end."""

    start = np.asarray(start_axes, dtype=float).reshape(-1, 3)
    end = np.asarray(end_axes, dtype=float).reshape(-1, 3)
    start = start / np.linalg.norm(start, axis=1, keepdims=True)
    end = end / np.linalg.norm(end, axis=1, keepdims=True)
    cross = np.cross(start, end)
    sine_squared = np.sum(cross * cross, axis=1)
    cosine = np.clip(np.sum(start * end, axis=1), -1.0, 1.0)
    identity = np.eye(3, dtype=float)[None, :, :]
    skew = np.zeros((len(start), 3, 3), dtype=float)
    skew[:, 0, 1] = -cross[:, 2]
    skew[:, 0, 2] = cross[:, 1]
    skew[:, 1, 0] = cross[:, 2]
    skew[:, 1, 2] = -cross[:, 0]
    skew[:, 2, 0] = -cross[:, 1]
    skew[:, 2, 1] = cross[:, 0]

    rotation = cosine[:, None, None] * identity + skew
    regular = sine_squared > 1e-12
    if regular.any():
        vectors = cross[regular]
        outer = vectors[:, :, None] * vectors[:, None, :]
        factor = (
            (1.0 - cosine[regular])
            / sine_squared[regular]
        )[:, None, None]
        rotation[regular] = (
            cosine[regular, None, None] * identity[0]
            + skew[regular]
            + outer * factor
        )
    aligned = (~regular) & (cosine > 0.0)
    rotation[aligned] = identity[0]
    opposite = (~regular) & (cosine <= 0.0)
    for index in np.flatnonzero(opposite):
        reference = (
            np.array([1.0, 0.0, 0.0])
            if abs(start[index, 0]) < 0.9
            else np.array([0.0, 1.0, 0.0])
        )
        axis = np.cross(start[index], reference)
        axis /= np.linalg.norm(axis)
        rotation[index] = 2.0 * np.outer(axis, axis) - np.eye(3)
    return rotation


def _continuous_tool_rotations(rotations):
    """Transport tool roll continuously along the sequence without changing axis."""

    source = np.asarray(rotations, dtype=float)
    if len(source) <= 1:
        return source.copy()
    output = np.empty_like(source)
    output[0] = source[0]
    axes = -source[:, :, 0]
    alignments = _minimal_rotation_between_axes(axes[:-1], axes[1:])
    current = source[0].copy()
    for index in range(1, len(source)):
        current = alignments[index - 1] @ current
        output[index] = current
    return output


def continue_tcp_rotation(previous_rotation, base_rotation):
    """Advance a transported tool frame to the next tool-axis direction."""

    previous = np.asarray(previous_rotation, dtype=float)
    base = np.asarray(base_rotation, dtype=float)
    previous_axis = -previous[:, 0]
    next_axis = -base[:, 0]
    alignment = _minimal_rotation_between_axes(
        previous_axis[None, :],
        next_axis[None, :],
    )[0]
    return alignment @ previous


def _targets_tcp_batch(
    positions_mm,
    normals,
    platform_origin_mm,
    z_world_weight=0.0,
    continuous_roll=False,
):
    """Build flange-solver targets, optionally transporting tool roll."""

    positions = np.asarray(positions_mm, dtype=float).reshape(-1, 3)
    count = len(positions)
    if not count:
        return np.zeros((0, 4, 4), dtype=float)
    normal_values = np.asarray(normals, dtype=float).reshape(-1, 3)
    if len(normal_values) != count:
        raise ValueError('路径点与法向量数量必须一致。')
    origin_m = np.asarray(platform_origin_mm, dtype=float) / 1000.0
    targets = np.broadcast_to(np.eye(4, dtype=float), (count, 4, 4)).copy()
    targets[:, :3, :3] = _tcp_rotation_batch(normal_values, z_world_weight)
    targets[:, :3, 3] = positions / 1000.0 - origin_m[None, :]
    output = np.einsum('ij,njk->nik', _PLATFORM_FRAME, targets)
    if continuous_roll:
        output[:, :3, :3] = _continuous_tool_rotations(output[:, :3, :3])
    return output


def solve_path_poses(commands, platform_origin_mm, seed_deg=None, z_world_weight=0.0):
    """Solve an ordered batch of nozzle targets, seeded by the last valid pose."""
    if not isinstance(commands, list) or not 1 <= len(commands) <= _MAX_COMMANDS:
        raise ValueError(f'机械臂仿真请求须包含 1 到 {_MAX_COMMANDS} 个路径点。')
    origin_m = _finite_vector(platform_origin_mm, 3, '平台中心坐标') / 1000.0
    weight = tcp_z_world_weight(z_world_weight)
    model = _robot_model()
    seed = model.demo_pose_deg if seed_deg is None else _finite_vector(seed_deg, 6, '机械臂关节角')
    if not model.within_limits(np.radians(seed), tolerance_rad=1e-8):
        raise ValueError('机械臂初始关节角超出模型限位。')

    poses = []
    previous_target = None
    previous_result = None
    for ordinal, command in enumerate(commands):
        if not isinstance(command, dict):
            raise ValueError('机械臂路径点格式无效。')
        index = command.get('index', ordinal)
        if type(index) is not int or index < -1:
            raise ValueError('机械臂路径点序号无效。')
        position = _finite_vector(command.get('position_mm'), 3, '路径点坐标')
        values = command.get('normal')
        normal = _DEFAULT_NORMAL if values is None else _finite_vector(values, 3, '路径点法向')
        target = _target_tcp(position, normal, origin_m, weight)

        # Stationary extrusion and retraction often share exactly the same pose.
        if previous_target is not None and np.array_equal(target, previous_target):
            poses.append({**previous_result, 'index': index})
            continue

        solutions = solve_ik(model, target @ _TOOL_INVERSE, seed_deg=seed)
        if solutions:
            nearest = solutions[0]
            seed = np.degrees(nearest.q_rad)
            pose = _snapshot(model, nearest.q_rad)
            tcp = np.asarray(pose['tcp_matrix'])
            previous_result = {
                'reachable': True,
                'pose': pose,
                'position_error_mm': round(float(np.linalg.norm(tcp[:3, 3] - target[:3, 3])) * 1000.0, 9),
                'orientation_error_deg': round(nearest.orientation_error_deg, 9),
                'near_wrist_singularity': 'Target near singularity.' in (nearest.warnings or ()),
            }
        else:
            outside = solve_ik_limit_violations(model, target @ _TOOL_INVERSE, seed_deg=seed)
            violations = (
                model.joint_limit_violations(np.degrees(outside[0].q_rad))
                if outside else []
            )
            if violations:
                snapshot = _snapshot(model, outside[0].q_rad)
                previous_result = {
                    'reachable': False,
                    'error': '该路径点会使关节超出限位。',
                    'pose': snapshot,
                    'joints_deg': snapshot['joints_deg'],
                    'joint_limit_violations': violations,
                }
            else:
                previous_result = {'reachable': False, 'error': '该路径点的喷嘴位姿无法求逆解。'}
        previous_target = target
        poses.append({**previous_result, 'index': index})

    cad_from_robot = translation(origin_m) @ _PLATFORM_INVERSE
    cad_from_robot[:3, 3] *= 1000.0
    return {
        'poses': poses,
        'seed_deg': seed.round(6).tolist(),
        'cad_from_robot_base_matrix_mm': _json_matrix(cad_from_robot),
    }
