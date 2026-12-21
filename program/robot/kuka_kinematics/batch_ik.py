"""Vectorized joint-limit screening using the Robots spherical-wrist solver."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Sequence

import numpy as np

from .geometry import rpy_rad_to_matrix, translation
from .robot import RobotModel
from .robots_solver import SINGLE_AXIS_CHANGE_PENALTY, SphericalWristKinematics


Array = np.ndarray
_TWO_PI = 2.0 * math.pi
_LIMIT_WRAP_TOLERANCE = 1e-10
_DEFAULT_LOOKAHEAD_NODES = 3
_DEFAULT_LOOKAHEAD_COMMIT_BLOCK = 8
_LOOKAHEAD_PROGRESS_NODES = 256


@dataclass
class BatchIKScan:
    reachable: Array
    in_limit_q_rad: Array
    in_limit_mask: Array
    violation_q_rad: Array
    fallback_indices: Array


def _safe_acos(values: Array) -> tuple[Array, Array]:
    bad = (
        ~np.isfinite(values)
        | (values < -1.0 - 1e-12)
        | (values > 1.0 + 1e-12)
    )
    return np.arccos(np.clip(values, -1.0, 1.0)), bad


def _safe_divide(numerator: Array, denominator: Array) -> Array:
    result = np.full_like(numerator, np.nan, dtype=float)
    np.divide(
        numerator,
        denominator,
        out=result,
        where=np.isfinite(denominator) & (np.abs(denominator) > 1e-15),
    )
    return result


def _solve_configuration_batch(
    solver: SphericalWristKinematics,
    target_dh: Array,
    shoulder: bool,
    elbow: bool,
    wrist: bool,
) -> tuple[Array, Array, Array]:
    """Vectorized port of Robots.SphericalWristKinematics.SolveConfiguration."""

    a1 = float(solver.a[0])
    a2 = -float(solver.a[2])
    c1 = float(solver.d[0])
    c2 = float(solver.a[1])
    c3 = float(solver.d[3])
    c4 = float(solver.d[5])
    b = -float(solver.d[1])

    origin = target_dh[:, :3, 3]
    normal = target_dh[:, :3, 2]
    center = origin - c4 * normal
    center_x = center[:, 0]
    center_y = center[:, 1]
    center_z = center[:, 2]
    nx1 = np.sqrt(np.maximum(0.0, center_x * center_x + center_y * center_y - b * b)) - a1

    tmp1 = np.arctan2(center_y, center_x)
    tmp2 = np.arctan2(b, nx1 + a1)
    joints = np.zeros((len(target_dh), 6), dtype=float)
    joints[:, 0] = tmp1 - tmp2 if not shoulder else tmp1 + tmp2 - math.pi

    tmp3 = center_z - c1
    kappa2 = a2 * a2 + c3 * c3
    c2_squared = c2 * c2
    s1_squared = nx1 * nx1 + tmp3 * tmp3
    tmp4 = nx1 + 2.0 * a1
    s2_squared = tmp4 * tmp4 + tmp3 * tmp3
    bad = np.zeros(len(target_dh), dtype=bool)

    if not shoulder:
        s1 = np.sqrt(np.maximum(0.0, s1_squared))
        denominator = 2.0 * s1 * c2
        tmp13, unsafe = _safe_acos(
            _safe_divide(s1_squared + c2_squared - kappa2, denominator)
        )
        bad |= unsafe
        tmp14 = np.arctan2(nx1, tmp3)
        joints[:, 1] = -tmp13 + tmp14 if not elbow else tmp13 + tmp14
    else:
        s2 = np.sqrt(np.maximum(0.0, s2_squared))
        denominator = 2.0 * s2 * c2
        tmp15, unsafe = _safe_acos(
            _safe_divide(s2_squared + c2_squared - kappa2, denominator)
        )
        bad |= unsafe
        tmp16 = np.arctan2(tmp4, tmp3)
        joints[:, 1] = tmp15 - tmp16 if not elbow else -tmp15 - tmp16

    tmp9 = 2.0 * c2 * math.sqrt(kappa2)
    tmp10 = math.atan2(a2, c3)
    if not shoulder:
        tmp11, unsafe = _safe_acos(
            _safe_divide(s1_squared - c2_squared - kappa2, np.full_like(nx1, tmp9))
        )
        bad |= unsafe
        joints[:, 2] = tmp11 - tmp10 if not elbow else -tmp11 - tmp10
    else:
        tmp12, unsafe = _safe_acos(
            _safe_divide(s2_squared - c2_squared - kappa2, np.full_like(nx1, tmp9))
        )
        bad |= unsafe
        joints[:, 2] = -tmp12 - tmp10 if not elbow else tmp12 - tmp10

    sin_q1 = np.sin(joints[:, 0])
    cos_q1 = np.cos(joints[:, 0])
    s23 = np.sin(joints[:, 1] + joints[:, 2])
    c23 = np.cos(joints[:, 1] + joints[:, 2])
    rotation = target_dh[:, :3, :3]

    m = (
        rotation[:, 0, 2] * s23 * cos_q1
        + rotation[:, 1, 2] * s23 * sin_q1
        + rotation[:, 2, 2] * c23
    )
    wrist_x = (
        rotation[:, 0, 2] * c23 * cos_q1
        + rotation[:, 1, 2] * c23 * sin_q1
        - rotation[:, 2, 2] * s23
    )
    wrist_y = rotation[:, 1, 2] * cos_q1 - rotation[:, 0, 2] * sin_q1
    joints[:, 4] = np.arctan2(np.hypot(wrist_x, wrist_y), m)
    if wrist:
        joints[:, 4] = -joints[:, 4]

    singular = (
        np.minimum(np.abs(joints[:, 4]), np.abs(math.pi - np.abs(joints[:, 4])))
        < 1.24e-2
    )

    joint4_regular = np.arctan2(wrist_y, wrist_x)
    j5_iy = (
        rotation[:, 0, 1] * s23 * cos_q1
        + rotation[:, 1, 1] * s23 * sin_q1
        + rotation[:, 2, 1] * c23
    )
    j5_ix = (
        -rotation[:, 0, 0] * s23 * cos_q1
        - rotation[:, 1, 0] * s23 * sin_q1
        - rotation[:, 2, 0] * c23
    )
    joint6_regular = np.arctan2(j5_iy, j5_ix)

    col1 = np.column_stack((-sin_q1, cos_q1, np.zeros_like(sin_q1)))
    col2 = rotation[:, :, 2]
    col0 = np.cross(col1, col2)
    columns = np.stack((col0, col1, col2), axis=2)
    x_axis = rotation[:, :, 0]
    x_axis_in_wrist = np.einsum("nij,ni->nj", columns, x_axis)
    joint4_singular = np.zeros(len(target_dh), dtype=float)
    joint6_singular = np.arctan2(x_axis_in_wrist[:, 1], x_axis_in_wrist[:, 0])

    joints[:, 3] = np.where(singular, joint4_singular, joint4_regular)
    joints[:, 5] = np.where(singular, joint6_singular, joint6_regular)
    if wrist:
        joints[:, 3] += math.pi
        joints[:, 5] -= math.pi

    signs = np.asarray(
        solver._SIGNS if hasattr(solver, "_SIGNS") else SphericalWristKinematics._SIGNS,
        dtype=float,
    )
    start = np.asarray(SphericalWristKinematics._START, dtype=float)
    joints = signs[None, :] * joints + start[None, :]
    for _ in range(3):
        above = joints > math.pi
        below = joints < -math.pi
        if not np.any(above) and not np.any(below):
            break
        joints = np.where(above, joints - _TWO_PI, joints)
        joints = np.where(below, joints + _TWO_PI, joints)
    nonfinite = ~np.all(np.isfinite(joints), axis=1)
    bad |= nonfinite
    joints[nonfinite] = 0.0
    return joints, bad, singular


def _batch_tool0_from_q(model: RobotModel, q_rad: Array) -> Array:
    count = len(q_rad)
    transform = np.broadcast_to(np.eye(4, dtype=float), (count, 4, 4)).copy()
    for index, joint in enumerate(model.joints):
        origin = translation(joint.origin_xyz_m) @ rpy_rad_to_matrix(*joint.origin_rpy_rad)
        axis = np.asarray(joint.axis, dtype=float)
        axis /= np.linalg.norm(axis)
        x, y, z = axis
        angles = q_rad[:, index]
        cosine = np.cos(angles)
        sine = np.sin(angles)
        one_minus = 1.0 - cosine
        rotation = np.zeros((count, 4, 4), dtype=float)
        rotation[:, 0, 0] = cosine + x * x * one_minus
        rotation[:, 0, 1] = x * y * one_minus - z * sine
        rotation[:, 0, 2] = x * z * one_minus + y * sine
        rotation[:, 1, 0] = y * x * one_minus + z * sine
        rotation[:, 1, 1] = cosine + y * y * one_minus
        rotation[:, 1, 2] = y * z * one_minus - x * sine
        rotation[:, 2, 0] = z * x * one_minus - y * sine
        rotation[:, 2, 1] = z * y * one_minus + x * sine
        rotation[:, 2, 2] = cosine + z * z * one_minus
        rotation[:, 3, 3] = 1.0
        transform = transform @ origin
        transform = transform @ rotation
    tool = translation(model.tool_transform_xyz_m) @ rpy_rad_to_matrix(
        *model.tool_transform_rpy_rad
    )
    return transform @ tool


def _pose_errors_batch(model: RobotModel, q_rad: Array, targets_tool0: Array) -> tuple[Array, Array]:
    actual = _batch_tool0_from_q(model, q_rad)
    position_error = np.linalg.norm(actual[:, :3, 3] - targets_tool0[:, :3, 3], axis=1)
    relative = targets_tool0[:, :3, :3] @ np.swapaxes(actual[:, :3, :3], 1, 2)
    trace = (
        relative[:, 0, 0]
        + relative[:, 1, 1]
        + relative[:, 2, 2]
    )
    skew = np.column_stack((
        relative[:, 2, 1] - relative[:, 1, 2],
        relative[:, 0, 2] - relative[:, 2, 0],
        relative[:, 1, 0] - relative[:, 0, 1],
    ))
    sine = 0.5 * np.linalg.norm(skew, axis=1)
    cosine = np.clip(0.5 * (trace - 1.0), -1.0, 1.0)
    orientation_error_deg = np.degrees(np.arctan2(sine, cosine))
    return position_error, orientation_error_deg


def _nearest_unbounded(q_rad: Array, seed_rad: Array) -> Array:
    turns = np.rint((seed_rad[None, None, :] - q_rad) / _TWO_PI)
    return q_rad + turns * _TWO_PI


def _nearest_within_limits(
    q_rad: Array,
    lower_rad: Array,
    upper_rad: Array,
    seed_rad: Array,
) -> tuple[Array, Array]:
    minimum_turn = np.ceil(
        (lower_rad[None, None, :] - _LIMIT_WRAP_TOLERANCE - q_rad) / _TWO_PI
    )
    maximum_turn = np.floor(
        (upper_rad[None, None, :] + _LIMIT_WRAP_TOLERANCE - q_rad) / _TWO_PI
    )
    valid = np.isfinite(q_rad) & (minimum_turn <= maximum_turn)
    nearest_turn = np.rint((seed_rad[None, None, :] - q_rad) / _TWO_PI)
    turn = np.clip(nearest_turn, minimum_turn, maximum_turn)
    wrapped = np.clip(
        q_rad + turn * _TWO_PI,
        lower_rad[None, None, :],
        upper_rad[None, None, :],
    )
    return wrapped, valid


def solve_ik_scan_batch(
    model: RobotModel,
    targets_tool0: Array,
    seed_deg: Optional[Sequence[float]] = None,
) -> BatchIKScan:
    """Classify independent targets using all eight analytical IK branches."""

    targets = np.asarray(targets_tool0, dtype=float)
    if targets.ndim != 3 or targets.shape[1:] != (4, 4):
        raise ValueError("Targets must have shape (N, 4, 4)")
    count = len(targets)
    empty_q = np.full((count, 6), np.nan, dtype=float)
    if not count:
        return BatchIKScan(
            reachable=np.zeros(0, dtype=bool),
            in_limit_q_rad=np.full((0, 8, 6), np.nan, dtype=float),
            in_limit_mask=np.zeros((0, 8), dtype=bool),
            violation_q_rad=empty_q,
            fallback_indices=np.zeros(0, dtype=int),
        )

    seed_rad = (
        model.demo_pose_rad()
        if seed_deg is None
        else np.radians(np.asarray(seed_deg, dtype=float))
    )
    if seed_rad.shape != (6,):
        raise ValueError("seed_deg must contain six values")

    conversion = model.kuka_conversion
    rotation_rpy = conversion.get("dh_to_tool0_rotation_rpy_rad") or [0.0, 0.0, math.pi]
    dh_to_tool = rpy_rad_to_matrix(
        float(rotation_rpy[0]),
        float(rotation_rpy[1]),
        float(rotation_rpy[2]),
    )
    target_dh = targets @ np.linalg.inv(dh_to_tool)
    solver = SphericalWristKinematics(model)

    q_dh_configs = []
    bad_configs = []
    singular_configs = []
    for shoulder in (False, True):
        for elbow in (False, True):
            for wrist in (False, True):
                q_dh, bad, singular = _solve_configuration_batch(
                    solver, target_dh, shoulder, elbow, wrist
                )
                q_dh_configs.append(q_dh)
                bad_configs.append(bad)
                singular_configs.append(singular)

    q_dh = np.stack(q_dh_configs, axis=1)
    singular = np.stack(singular_configs, axis=1)
    offset = np.asarray(
        conversion.get("external_zero_to_dh_offset_rad")
        or [0.0, 0.0, math.pi / 2.0, 0.0, 0.0, 0.0],
        dtype=float,
    )
    signs = np.asarray(
        conversion.get("external_to_dh_sign")
        or [-1.0, -1.0, -1.0, -1.0, -1.0, -1.0],
        dtype=float,
    )
    q_base = (q_dh - offset[None, None, :]) / signs[None, None, :]
    wrapped, valid_wrap = _nearest_within_limits(
        q_base, model.lower_rad, model.upper_rad, seed_rad
    )
    has_in_limit = np.all(valid_wrap, axis=2)
    q_unbounded = _nearest_unbounded(q_base, seed_rad)

    flat_q = q_unbounded.reshape(-1, 6)
    flat_targets = np.repeat(targets, q_unbounded.shape[1], axis=0)
    position_error, orientation_error = _pose_errors_batch(model, flat_q, flat_targets)
    position_tolerance = float(model.solver_config.get("position_tolerance_m", 5e-5))
    orientation_tolerance_deg = float(
        model.solver_config.get("orientation_tolerance_deg", 0.01)
    )
    valid_geometry = (
        (position_error <= position_tolerance)
        & (orientation_error <= orientation_tolerance_deg)
    ).reshape(count, q_unbounded.shape[1])

    in_limit_mask = valid_geometry & has_in_limit
    reachable = np.any(in_limit_mask, axis=1)
    in_limit_q_rad = np.full_like(wrapped, np.nan, dtype=float)
    in_limit_q_rad[in_limit_mask] = wrapped[in_limit_mask]
    outside_valid = valid_geometry & ~has_in_limit
    distance = np.sum(np.abs(q_unbounded - seed_rad[None, None, :]), axis=2)
    score = np.where(outside_valid, distance, np.inf)
    best = np.argmin(score, axis=1)
    has_outside = (~reachable) & np.any(outside_valid, axis=1)
    violation_q = np.full((count, 6), np.nan, dtype=float)
    rows = np.flatnonzero(has_outside)
    if len(rows):
        violation_q[rows] = q_unbounded[rows, best[rows]]

    fallback = (~reachable) & np.any(singular & has_in_limit, axis=1)
    return BatchIKScan(
        reachable=reachable,
        in_limit_q_rad=in_limit_q_rad,
        in_limit_mask=in_limit_mask,
        violation_q_rad=violation_q,
        fallback_indices=np.flatnonzero(fallback),
    )


def select_continuous_joint_sequence(
    candidates_rad: Array,
    candidate_mask: Array,
    previous_q_rad: Array,
    lower_rad: Array,
    upper_rad: Array,
) -> tuple[Array, Array]:
    """Choose one in-limit branch per node with a single-axis jump penalty."""

    candidates = np.asarray(candidates_rad, dtype=float)
    mask = np.asarray(candidate_mask, dtype=bool)
    count = len(candidates)
    selected = np.full((count, 6), np.nan, dtype=float)
    previous = np.asarray(previous_q_rad, dtype=float).copy()
    if previous.shape != (6,):
        raise ValueError("previous_q_rad must contain six values")

    for index in range(count):
        options = candidates[index, mask[index]]
        if not len(options):
            continue
        minimum_turn = np.ceil(
            (lower_rad[None, :] - _LIMIT_WRAP_TOLERANCE - options) / _TWO_PI
        )
        maximum_turn = np.floor(
            (upper_rad[None, :] + _LIMIT_WRAP_TOLERANCE - options) / _TWO_PI
        )
        nearest_turn = np.rint((previous[None, :] - options) / _TWO_PI)
        turn = np.clip(nearest_turn, minimum_turn, maximum_turn)
        adjusted = np.clip(
            options + turn * _TWO_PI,
            lower_rad[None, :],
            upper_rad[None, :],
        )
        changes = np.abs(adjusted - previous[None, :])
        score = (
            np.sum(changes, axis=1)
            + SINGLE_AXIS_CHANGE_PENALTY * np.max(changes, axis=1)
        )
        chosen = adjusted[int(np.argmin(score))]
        selected[index] = chosen
        previous = chosen
    return selected, previous


def _transition_smoothness_cost(previous_q: Array, current_q: Array) -> Array:
    changes = np.abs(current_q - previous_q)
    return (
        changes.sum(axis=-1)
        + SINGLE_AXIS_CHANGE_PENALTY * changes.max(axis=-1)
    )


def _direction_acceleration_cost(
    previous_delta: Array,
    current_delta: Array,
) -> Array:
    acceleration_change = np.abs(
        current_delta - previous_delta
    ).sum(axis=-1)
    opposite = previous_delta * current_delta < -1e-16
    reversal = np.where(
        opposite,
        np.minimum(np.abs(previous_delta), np.abs(current_delta)),
        0.0,
    ).sum(axis=-1)
    return acceleration_change + reversal


def _align_candidate_options(
    options: Array,
    valid: Array,
    reference_rad: Array,
    lower_rad: Array,
    upper_rad: Array,
) -> tuple[Array, Array]:
    aligned = np.zeros_like(options, dtype=float)
    if not valid.any():
        return aligned, valid
    candidate_values = options[valid]
    references = np.broadcast_to(
        reference_rad[:, None, :],
        options.shape,
    )[valid]
    minimum_turn = np.ceil(
        (lower_rad[None, :] - _LIMIT_WRAP_TOLERANCE - candidate_values) / _TWO_PI
    )
    maximum_turn = np.floor(
        (upper_rad[None, :] + _LIMIT_WRAP_TOLERANCE - candidate_values) / _TWO_PI
    )
    nearest_turn = np.rint(
        (references - candidate_values) / _TWO_PI
    )
    turn = np.clip(nearest_turn, minimum_turn, maximum_turn)
    aligned[valid] = np.clip(
        candidate_values + turn * _TWO_PI,
        lower_rad[None, :],
        upper_rad[None, :],
    )
    return aligned, valid


def _viterbi_lookahead_window(
    options: Array,
    mask: Array,
    previous_two_rad: Optional[Array],
    previous_one_rad: Array,
) -> Optional[list[int]]:
    count = len(options)
    if count <= 0 or not np.all(np.any(mask, axis=1)):
        return None

    q0 = options[0]
    cost0 = _transition_smoothness_cost(
        previous_one_rad[None, :],
        q0,
    )
    if previous_two_rad is not None:
        cost0 = cost0 + _direction_acceleration_cost(
            previous_one_rad[None, :] - previous_two_rad[None, :],
            q0 - previous_one_rad[None, :],
        )
    cost0[~mask[0]] = np.inf
    if count == 1:
        best = int(np.argmin(cost0))
        return [best] if np.isfinite(cost0[best]) else None

    q1 = options[1]
    delta0 = q0 - previous_one_rad[None, :]
    delta1 = q1[None, :, :] - q0[:, None, :]
    cost = (
        cost0[:, None]
        + _transition_smoothness_cost(
            q0[:, None, :],
            q1[None, :, :],
        )
        + _direction_acceleration_cost(
            delta0[:, None, :],
            delta1,
        )
    )
    valid_pair = mask[0][:, None] & mask[1][None, :]
    cost[~valid_pair] = np.inf

    if count == 2:
        first, second = np.unravel_index(int(np.argmin(cost)), cost.shape)
        if not np.isfinite(cost[first, second]):
            return None
        return [int(first), int(second)]

    back_by_node: dict[int, Array] = {}
    for node in range(2, count):
        q_previous_two = options[node - 2]
        q_previous = options[node - 1]
        q_current = options[node]
        previous_delta = (
            q_previous[None, :, :] - q_previous_two[:, None, :]
        )[:, :, None, :]
        current_delta = (
            q_current[None, :, :] - q_previous[:, None, :]
        )[None, :, :, :]
        transition = _transition_smoothness_cost(
            q_previous[:, None, :],
            q_current[None, :, :],
        )
        total = (
            cost[:, :, None]
            + transition[None, :, :]
            + _direction_acceleration_cost(previous_delta, current_delta)
        )
        total[:, ~mask[node - 1], :] = np.inf
        total[:, :, ~mask[node]] = np.inf
        back = np.argmin(total, axis=0)
        next_cost = total.min(axis=0)
        valid_pair = mask[node - 1][:, None] & mask[node][None, :]
        next_cost[~valid_pair] = np.inf
        cost = next_cost
        back_by_node[node] = back

    previous_index, last_index = np.unravel_index(
        int(np.argmin(cost)),
        cost.shape,
    )
    if not np.isfinite(cost[previous_index, last_index]):
        return None
    indices = [0] * count
    indices[-2] = int(previous_index)
    indices[-1] = int(last_index)
    for node in range(count - 1, 1, -1):
        earlier = int(
            back_by_node[node][indices[node - 1], indices[node]]
        )
        indices[node - 2] = earlier
    return indices


def select_lookahead_joint_sequence(
    candidates_rad: Array,
    candidate_mask: Array,
    previous_q_rad: Array,
    lower_rad: Array,
    upper_rad: Array,
    *,
    reference_sequence: Optional[Array] = None,
    lookahead_nodes: int = _DEFAULT_LOOKAHEAD_NODES,
    commit_block: int = _DEFAULT_LOOKAHEAD_COMMIT_BLOCK,
    progress_callback=None,
) -> tuple[Array, Array]:
    """Choose branches by rolling Viterbi windows with a 3-node lookahead."""

    candidates = np.asarray(candidates_rad, dtype=float)
    masks = np.asarray(candidate_mask, dtype=bool)
    if candidates.ndim != 3 or candidates.shape[2] != 6:
        raise ValueError("Candidates must have shape (N, K, 6)")
    if masks.shape != candidates.shape[:2]:
        raise ValueError("Candidate mask shape does not match candidates")
    if lookahead_nodes < 0 or commit_block < 1:
        raise ValueError("Lookahead and commit block sizes must be non-negative")
    previous = np.asarray(previous_q_rad, dtype=float).copy()
    if previous.shape != (6,):
        raise ValueError("previous_q_rad must contain six values")
    lower = np.asarray(lower_rad, dtype=float)
    upper = np.asarray(upper_rad, dtype=float)
    if lower.shape != (6,) or upper.shape != (6,):
        raise ValueError("Joint limits must contain six values")

    count = len(candidates)
    valid_mask = masks & np.all(np.isfinite(candidates), axis=-1)
    safe_candidates = np.where(valid_mask[:, :, None], candidates, 0.0)
    if count == 0:
        return np.zeros((0, 6), dtype=float), previous
    if reference_sequence is None:
        reference, _ = select_continuous_joint_sequence(
            candidates,
            valid_mask,
            previous,
            lower,
            upper,
        )
    else:
        reference = np.asarray(reference_sequence, dtype=float)
        if reference.shape != (count, 6):
            raise ValueError("Reference sequence shape does not match candidates")

    references_before = np.empty((count, 6), dtype=float)
    last_reference = previous.copy()
    for index in range(count):
        references_before[index] = last_reference
        if np.all(np.isfinite(reference[index])):
            last_reference = reference[index]

    selected = np.full((count, 6), np.nan, dtype=float)
    node_valid = np.any(valid_mask, axis=1)
    previous_one = previous.copy()
    previous_two = None
    checked_nodes = 0
    reported_nodes = 0
    index = 0

    def update_history(chosen):
        nonlocal previous_one, previous_two
        previous_two = previous_one
        previous_one = chosen

    def report(force=False):
        nonlocal reported_nodes
        if progress_callback is None:
            return
        if not force and checked_nodes - reported_nodes < _LOOKAHEAD_PROGRESS_NODES:
            return
        reported_nodes = checked_nodes
        progress_callback(
            checked_nodes / max(1, count),
            f'正在优化关节连续性 {checked_nodes}/{count}',
        )

    while index < count:
        if not node_valid[index]:
            index += 1
            continue
        run_start = index
        while index < count and node_valid[index]:
            index += 1
        run_end = index
        position = run_start
        while position < run_end:
            commit_end = min(run_end, position + commit_block)
            window_end = min(run_end, commit_end + lookahead_nodes)
            raw_options = safe_candidates[position:window_end]
            window_mask = valid_mask[position:window_end]
            aligned, aligned_mask = _align_candidate_options(
                raw_options,
                window_mask,
                references_before[position:window_end],
                lower,
                upper,
            )
            indices = _viterbi_lookahead_window(
                aligned,
                aligned_mask,
                previous_two,
                previous_one,
            )
            if indices is None:
                for offset in range(commit_end - position):
                    chosen = reference[position + offset]
                    if not np.all(np.isfinite(chosen)):
                        valid_options = aligned[offset, aligned_mask[offset]]
                        if not len(valid_options):
                            continue
                        chosen = valid_options[0]
                    selected[position + offset] = chosen
                    update_history(chosen)
                    checked_nodes += 1
            else:
                for offset in range(commit_end - position):
                    chosen = aligned[offset, indices[offset]]
                    selected[position + offset] = chosen
                    update_history(chosen)
                    checked_nodes += 1
            report()
            position = commit_end
    report(force=True)
    return selected, previous_one
