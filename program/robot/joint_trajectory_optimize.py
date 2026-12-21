"""Local bounded IK refinement for flagged joint jumps."""

from __future__ import annotations

import math
from typing import Dict, List, Optional, Sequence

import numpy as np
from scipy.optimize import least_squares

if __package__:
    from .kuka_kinematics import solve_ik_variants
    from .kuka_kinematics.batch_ik import (
        _batch_tool0_from_q,
        solve_ik_scan_batch,
    )
    from .kuka_kinematics.geometry import (
        rotation_about_axis,
    )
    from .robot_collision import (
        _joint_motion_diagnostics,
        _normalize_motion_thresholds,
    )
    from .robot_motion import _TOOL_FRAME, _TOOL_INVERSE
else:
    from kuka_kinematics import solve_ik_variants
    from kuka_kinematics.batch_ik import (
        _batch_tool0_from_q,
        solve_ik_scan_batch,
    )
    from kuka_kinematics.geometry import (
        rotation_about_axis,
    )
    from robot_collision import (
        _joint_motion_diagnostics,
        _normalize_motion_thresholds,
    )
    from robot_motion import _TOOL_FRAME, _TOOL_INVERSE


Array = np.ndarray

DEFAULT_OPTIMIZE_WINDOW_RADIUS = 4
DEFAULT_POSITION_TOLERANCE_MM = 0.15
DEFAULT_ORIENTATION_TOLERANCE_DEG = 0.30
_POSE_WEIGHT_SCHEDULE = (12.0, 60.0)
_FIRST_CHANGE_SCALE_RAD = math.radians(1.0)
_FIRST_CHANGE_WEIGHT = 0.35
_ACCELERATION_SCALE_RAD = math.radians(1.0)
_ACCELERATION_WEIGHT = 1.0
_MAX_NFEV = 18
_MIN_EVENT_IMPROVEMENT_DEG = 0.05
_TWO_PI = 2.0 * math.pi
_ROLL_OFFSETS_DEG = (-15.0, -10.0, -5.0, 0.0, 5.0, 10.0, 15.0)
_OPTIMIZE_JOINT_WEIGHTS = np.asarray(
    [1.0, 1.0, 1.0, 4.0, 1.0, 1.25],
    dtype=float,
)
_BEAM_WIDTH = 8


def _tool_axis_from_tool0(tool0_matrices: Array) -> Array:
    tcp_rotation = (
        tool0_matrices[:, :3, :3]
        @ _TOOL_FRAME[:3, :3]
    )
    return -tcp_rotation[:, :, 0]


def _free_roll_pose_errors(
    model,
    q_rad: Array,
    targets_tool0: Array,
) -> tuple[Array, Array, Array, Array]:
    actual = _batch_tool0_from_q(model, q_rad)
    position_error = targets_tool0[:, :3, 3] - actual[:, :3, 3]
    target_axes = _tool_axis_from_tool0(targets_tool0)
    actual_axes = _tool_axis_from_tool0(actual)
    axis_error = target_axes - actual_axes
    return position_error, axis_error, target_axes, actual_axes


def _nearest_allowed_turn(
    value: float,
    reference: float,
    lower: float,
    upper: float,
) -> float:
    minimum_turn = math.ceil((lower - 1e-10 - value) / _TWO_PI)
    maximum_turn = math.floor((upper + 1e-10 - value) / _TWO_PI)
    nearest_turn = round((reference - value) / _TWO_PI)
    turn = min(max(nearest_turn, minimum_turn), maximum_turn)
    return float(np.clip(value + turn * _TWO_PI, lower, upper))


def _unwrap_window(
    q_rad: Array,
    reference_rad: Optional[Array],
    lower_rad: Array,
    upper_rad: Array,
) -> Array:
    output = np.asarray(q_rad, dtype=float).copy()
    previous = None if reference_rad is None else np.asarray(reference_rad, dtype=float)
    for row_index in range(len(output)):
        row = output[row_index]
        if not np.all(np.isfinite(row)):
            continue
        if previous is not None:
            for joint_index in range(6):
                row[joint_index] = _nearest_allowed_turn(
                    float(row[joint_index]),
                    float(previous[joint_index]),
                    float(lower_rad[joint_index]),
                    float(upper_rad[joint_index]),
                )
        previous = row.copy()
    return output


def _difference_operators(
    sequence_length: int,
    variable_start: int,
    variable_count: int,
) -> tuple[Array, Array]:
    first = np.zeros((max(0, sequence_length - 1), variable_count), dtype=float)
    second = np.zeros((max(0, sequence_length - 2), variable_count), dtype=float)

    def add_row_coefficient(matrix, row, sequence_index, coefficient):
        variable_index = sequence_index - variable_start
        if 0 <= variable_index < variable_count:
            matrix[row, variable_index] += coefficient

    for row in range(len(first)):
        add_row_coefficient(first, row, row, -1.0)
        add_row_coefficient(first, row, row + 1, 1.0)
    for row in range(len(second)):
        add_row_coefficient(second, row, row, 1.0)
        add_row_coefficient(second, row, row + 1, -2.0)
        add_row_coefficient(second, row, row + 2, 1.0)
    return first, second


def _event_edge_indices(
    event_positions: Sequence[int],
    variable_start: int,
    variable_count: int,
    sequence_length: int,
) -> List[int]:
    edges = set()
    for position in event_positions:
        sequence_position = variable_start + int(position)
        for edge in (sequence_position - 1, sequence_position):
            if 0 <= edge < sequence_length - 1:
                edges.add(edge)
    return sorted(edges)


def _sequence_metrics(sequence: Array, event_edges: Sequence[int]) -> Dict[str, float]:
    first = np.diff(sequence, axis=0)
    second = np.diff(sequence, n=2, axis=0)
    maximum_change = (
        float(np.degrees(np.max(np.abs(first))))
        if len(first) else 0.0
    )
    acceleration = (
        float(np.degrees(np.sum(np.abs(second))))
        if len(second) else 0.0
    )
    if event_edges and len(first):
        event_change = float(np.degrees(np.max(np.abs(first[list(event_edges)]))))
    else:
        event_change = maximum_change
    return {
        'max_change_deg': maximum_change,
        'event_change_deg': event_change,
        'acceleration_deg': acceleration,
    }


def _weighted_transition_cost(
    previous_q: Array,
    current_q: Array,
    weights: Array,
) -> Array:
    changes = np.abs(current_q - previous_q) * weights
    return changes.sum(axis=-1) + 2.0 * changes.max(axis=-1)


def _weighted_acceleration_cost(
    previous_delta: Array,
    current_delta: Array,
    weights: Array,
) -> Array:
    acceleration = np.abs(
        (current_delta - previous_delta) * weights
    ).sum(axis=-1)
    opposite = previous_delta * current_delta < -1e-16
    reversal = np.where(
        opposite,
        np.minimum(np.abs(previous_delta), np.abs(current_delta)) * weights,
        0.0,
    ).sum(axis=-1)
    return acceleration + reversal


def _select_interval_candidates(
    candidates: Array,
    mask: Array,
    previous_one: Array,
    previous_two: Optional[Array],
    interval_node_count: int,
) -> Optional[Array]:
    """Beam-search roll and IK candidates across a local interval."""

    if len(candidates) == 0 or not np.all(np.any(mask[:interval_node_count], axis=1)):
        return None
    first_options = candidates[0]
    first_cost = _weighted_transition_cost(
        previous_one[None, :],
        first_options,
        _OPTIMIZE_JOINT_WEIGHTS,
    )
    if previous_two is not None:
        first_cost = first_cost + _weighted_acceleration_cost(
            (previous_one - previous_two)[None, :],
            first_options - previous_one[None, :],
            _OPTIMIZE_JOINT_WEIGHTS,
        )
    first_cost[~mask[0]] = np.inf
    order = np.argsort(first_cost)[:_BEAM_WIDTH]
    order = order[np.isfinite(first_cost[order])]
    if not len(order):
        return None

    beam_previous = np.tile(previous_one, (len(order), 1))
    beam_current = first_options[order].copy()
    beam_cost = first_cost[order].copy()
    beam_paths = [[int(index)] for index in order]

    for node in range(1, len(candidates)):
        options = candidates[node]
        option_count = len(options)
        previous_delta = beam_current - beam_previous
        candidate_delta = (
            options[None, :, :] - beam_current[:, None, :]
        )
        cost = (
            beam_cost[:, None]
            + _weighted_transition_cost(
                beam_current[:, None, :],
                options[None, :, :],
                _OPTIMIZE_JOINT_WEIGHTS,
            )
            + _weighted_acceleration_cost(
                previous_delta[:, None, :],
                candidate_delta,
                _OPTIMIZE_JOINT_WEIGHTS,
            )
        )
        cost[:, ~mask[node]] = np.inf
        flat_order = np.argsort(cost, axis=None)[:_BEAM_WIDTH]
        flat_order = flat_order[np.isfinite(cost.ravel()[flat_order])]
        if not len(flat_order):
            return None
        parents = flat_order // option_count
        children = flat_order % option_count
        beam_previous = beam_current[parents].copy()
        beam_current = options[children].copy()
        beam_cost = cost[parents, children].copy()
        beam_paths = [
            [*beam_paths[int(parent)], int(child)]
            for parent, child in zip(parents, children)
        ]

    best = int(np.argmin(beam_cost))
    path = beam_paths[best]
    selected = np.empty((interval_node_count, 6), dtype=float)
    for local_index in range(interval_node_count):
        selected[local_index] = candidates[local_index, path[local_index]]
    return selected


def _reseed_interval_with_ik(
    model,
    targets_tool0: Array,
    initial_q_rad: Array,
    left_fixed_rad: Array,
    right_fixed_rad: Array,
    lower_rad: Array,
    upper_rad: Array,
) -> Array:
    """Re-enumerate IK branches and tool roll angles before refinement."""

    initial = np.asarray(initial_q_rad, dtype=float)
    if len(initial) == 0:
        return initial
    seed = (
        np.asarray(left_fixed_rad[-1], dtype=float)
        if len(left_fixed_rad)
        else initial[0].copy()
    )
    base_tcp = np.asarray(targets_tool0, dtype=float) @ _TOOL_FRAME
    roll_count = len(_ROLL_OFFSETS_DEG)
    flat_targets = []
    for roll_deg in _ROLL_OFFSETS_DEG:
        rotation = rotation_about_axis(
            np.array([1.0, 0.0, 0.0]),
            math.radians(roll_deg),
        )
        for target in base_tcp:
            rolled = target.copy()
            rolled[:3, :3] = target[:3, :3] @ rotation[:3, :3]
            flat_targets.append(rolled @ _TOOL_INVERSE)
    flat_targets = np.stack(flat_targets)
    batch = solve_ik_scan_batch(
        model,
        flat_targets,
        seed_deg=np.degrees(seed),
    )
    node_count = len(initial)
    slots = batch.in_limit_mask.shape[1]
    candidates = batch.in_limit_q_rad.reshape(
        node_count,
        roll_count,
        slots,
        6,
    ).reshape(node_count, roll_count * slots, 6)
    candidate_mask = batch.in_limit_mask.reshape(
        node_count,
        roll_count * slots,
    )
    for flat_index in batch.fallback_indices:
        flat_index = int(flat_index)
        node = flat_index // roll_count
        roll_index = flat_index % roll_count
        solutions = solve_ik_variants(
            model,
            flat_targets[flat_index],
            seed_deg=np.degrees(seed),
        )
        start_slot = roll_index * slots
        end_slot = start_slot + slots
        candidate_mask[node, start_slot:end_slot] = False
        for slot, solution in enumerate(solutions[:slots]):
            candidate_mask[node, start_slot + slot] = True
            candidates[node, start_slot + slot] = solution.q_rad
    if not np.any(candidate_mask, axis=1).all():
        return initial

    fixed_count = len(right_fixed_rad)
    if fixed_count:
        option_count = candidates.shape[1]
        right_candidates = np.zeros(
            (fixed_count, option_count, 6),
            dtype=float,
        )
        right_mask = np.zeros((fixed_count, option_count), dtype=bool)
        right_candidates[:, 0, :] = np.asarray(right_fixed_rad, dtype=float)
        right_mask[:, 0] = True
        candidates = np.concatenate((candidates, right_candidates), axis=0)
        candidate_mask = np.concatenate((candidate_mask, right_mask), axis=0)

    previous_two = (
        np.asarray(left_fixed_rad[-2], dtype=float)
        if len(left_fixed_rad) >= 2
        else None
    )
    selected = _select_interval_candidates(
        candidates,
        candidate_mask,
        seed,
        previous_two,
        node_count,
    )
    if selected is None or not np.all(np.isfinite(selected)):
        return initial
    return selected


def _optimize_interval(
    model,
    targets_tool0: Array,
    initial_q_rad: Array,
    left_fixed_rad: Array,
    right_fixed_rad: Array,
    event_positions: Sequence[int],
    lower_rad: Array,
    upper_rad: Array,
    position_tolerance_m: float,
    orientation_tolerance_rad: float,
) -> Optional[Dict[str, object]]:
    initial = np.asarray(initial_q_rad, dtype=float)
    count = len(initial)
    if count == 0:
        return None
    reseeded = _reseed_interval_with_ik(
        model,
        targets_tool0,
        initial,
        left_fixed_rad,
        right_fixed_rad,
        lower_rad,
        upper_rad,
    )
    original = initial.copy()
    reference = (
        left_fixed_rad[-1]
        if len(left_fixed_rad)
        else None
    )
    initial = _unwrap_window(reseeded, reference, lower_rad, upper_rad)
    axis_residual_scale = 2.0 * math.sin(
        orientation_tolerance_rad * 0.5
    )

    left_count = len(left_fixed_rad)
    right_count = len(right_fixed_rad)
    sequence_length = left_count + count + right_count
    first_operator, second_operator = _difference_operators(
        sequence_length,
        left_count,
        count,
    )
    event_edges = _event_edge_indices(
        event_positions,
        left_count,
        count,
        sequence_length,
    )
    before_sequence = np.vstack((
        left_fixed_rad,
        original,
        right_fixed_rad,
    ))
    before_metrics = _sequence_metrics(before_sequence, event_edges)
    reseeded_sequence = np.vstack((
        left_fixed_rad,
        initial,
        right_fixed_rad,
    ))
    reseeded_metrics = _sequence_metrics(reseeded_sequence, event_edges)
    reseeded_improvement = (
        before_metrics['event_change_deg']
        - reseeded_metrics['event_change_deg']
    )
    reseeded_acceleration = (
        reseeded_metrics['acceleration_deg']
        < before_metrics['acceleration_deg'] * 0.995
    )
    reseeded_max_change_ok = (
        reseeded_metrics['max_change_deg']
        <= before_metrics['max_change_deg'] + 0.02
    )
    if (
        reseeded_max_change_ok
        and (
            reseeded_improvement >= _MIN_EVENT_IMPROVEMENT_DEG
            or reseeded_acceleration
        )
    ):
        position_error, _, target_axes, actual_axes = _free_roll_pose_errors(
            model,
            initial,
            targets_tool0,
        )
        max_position_error_mm = float(
            np.max(np.linalg.norm(position_error, axis=1)) * 1000.0
        )
        max_orientation_error_deg = float(np.degrees(np.max(np.arccos(
            np.clip(
                np.einsum('ij,ij->i', target_axes, actual_axes),
                -1.0,
                1.0,
            )
        ))))
        if (
            max_position_error_mm
            <= position_tolerance_m * 1000.0 * 1.01
            and max_orientation_error_deg
            <= math.degrees(orientation_tolerance_rad) * 1.01
        ):
            return {
                'q_rad': initial,
                'position_error_mm': max_position_error_mm,
                'orientation_error_deg': max_orientation_error_deg,
                'before': before_metrics,
                'after': reseeded_metrics,
                'pose_weight': 0.0,
            }

    bounds_lower = np.tile(lower_rad, count)
    bounds_upper = np.tile(upper_rad, count)
    x0 = initial.ravel()
    diagonal_weights = np.diag(_OPTIMIZE_JOINT_WEIGHTS)
    first_jacobian = (
        np.kron(first_operator, diagonal_weights)
        * (_FIRST_CHANGE_WEIGHT / _FIRST_CHANGE_SCALE_RAD)
    )
    second_jacobian = (
        np.kron(second_operator, diagonal_weights)
        * (_ACCELERATION_WEIGHT / _ACCELERATION_SCALE_RAD)
    )

    best = None
    for pose_weight in _POSE_WEIGHT_SCHEDULE:
        def residuals(flat_q):
            q = flat_q.reshape(count, 6)
            position_error, axis_error, _, _ = _free_roll_pose_errors(
                model,
                q,
                targets_tool0,
            )
            position_residual = (
                position_error / position_tolerance_m * pose_weight
            )
            axis_residual = (
                axis_error / axis_residual_scale * pose_weight
            )
            sequence = np.vstack((
                left_fixed_rad,
                q,
                right_fixed_rad,
            ))
            first = np.diff(sequence, axis=0)
            second = np.diff(sequence, n=2, axis=0)
            first_residual = (
                first
                * _OPTIMIZE_JOINT_WEIGHTS[None, :]
                * (_FIRST_CHANGE_WEIGHT / _FIRST_CHANGE_SCALE_RAD)
            )
            second_residual = (
                second
                * _OPTIMIZE_JOINT_WEIGHTS[None, :]
                * (_ACCELERATION_WEIGHT / _ACCELERATION_SCALE_RAD)
            )
            return np.concatenate((
                position_residual.ravel(),
                axis_residual.ravel(),
                first_residual.ravel(),
                second_residual.ravel(),
            ))

        def jacobian(flat_q):
            q = flat_q.reshape(count, 6)
            _, _, _, actual_axes = _free_roll_pose_errors(
                model,
                q,
                targets_tool0,
            )
            pose_jacobian = np.zeros((6 * count, 6 * count), dtype=float)
            for node in range(count):
                node_jacobian = model.jacobian(q[node])
                columns = slice(node * 6, node * 6 + 6)
                position_rows = slice(node * 3, node * 3 + 3)
                axis_rows = slice(
                    count * 3 + node * 3,
                    count * 3 + node * 3 + 3,
                )
                pose_jacobian[position_rows, columns] = (
                    -node_jacobian[:3, :]
                    / position_tolerance_m
                    * pose_weight
                )
                axis = actual_axes[node]
                angular_jacobian = node_jacobian[3:, :]
                axis_jacobian = np.cross(
                    axis[None, :],
                    angular_jacobian.T,
                ).T
                pose_jacobian[axis_rows, columns] = (
                    axis_jacobian
                    / axis_residual_scale
                    * pose_weight
                )
            return np.vstack((
                pose_jacobian,
                first_jacobian,
                second_jacobian,
            ))

        try:
            result = least_squares(
                residuals,
                x0,
                jac=jacobian,
                bounds=(bounds_lower, bounds_upper),
                method='trf',
                x_scale='jac',
                max_nfev=_MAX_NFEV,
                ftol=1e-7,
                xtol=1e-7,
                gtol=1e-7,
            )
        except (ValueError, np.linalg.LinAlgError):
            return None
        q_optimized = result.x.reshape(count, 6)
        position_error, _, target_axes, actual_axes = _free_roll_pose_errors(
            model,
            q_optimized,
            targets_tool0,
        )
        max_position_error_mm = float(
            np.max(np.linalg.norm(position_error, axis=1)) * 1000.0
        )
        max_orientation_error_deg = float(np.degrees(np.max(np.arccos(
            np.clip(
                np.einsum('ij,ij->i', target_axes, actual_axes),
                -1.0,
                1.0,
            )
        ))))
        if (
            max_position_error_mm
            > position_tolerance_m * 1000.0 * 1.01
            or max_orientation_error_deg
            > math.degrees(orientation_tolerance_rad) * 1.01
        ):
            continue

        after_sequence = np.vstack((
            left_fixed_rad,
            q_optimized,
            right_fixed_rad,
        ))
        after_metrics = _sequence_metrics(after_sequence, event_edges)
        improvement_deg = (
            before_metrics['event_change_deg']
            - after_metrics['event_change_deg']
        )
        acceleration_improved = (
            after_metrics['acceleration_deg']
            < before_metrics['acceleration_deg'] * 0.995
        )
        max_change_ok = (
            after_metrics['max_change_deg']
            <= before_metrics['max_change_deg'] + 0.02
        )
        if (
            max_change_ok
            and (
                improvement_deg >= _MIN_EVENT_IMPROVEMENT_DEG
                or acceleration_improved
            )
        ):
            best = {
                'q_rad': q_optimized,
                'position_error_mm': max_position_error_mm,
                'orientation_error_deg': max_orientation_error_deg,
                'before': before_metrics,
                'after': after_metrics,
                'pose_weight': pose_weight,
            }
            break
        # The pose is already feasible. A stronger pose penalty cannot improve
        # smoothness, so stop instead of spending another full solve.
        break
    return best


def _merge_intervals(
    intervals: Sequence[tuple[int, int]],
    gap: int = 2,
) -> List[tuple[int, int]]:
    merged: List[list[int]] = []
    for start, end in sorted(intervals):
        if merged and start <= merged[-1][1] + gap:
            merged[-1][1] = max(merged[-1][1], end)
        else:
            merged.append([start, end])
    return [(start, end) for start, end in merged]


def optimize_joint_jumps(
    model,
    targets_tool0: Array,
    base_result: Dict[str, object],
    *,
    joint_jump_threshold_deg=None,
    a4_a6_reversal_threshold_deg=None,
    window_radius: int = DEFAULT_OPTIMIZE_WINDOW_RADIUS,
    progress_callback=None,
) -> Dict[str, object]:
    """Refine joint-jump windows while keeping TCP pose errors bounded."""

    layers = base_result.get('layers')
    if not isinstance(layers, list) or not layers:
        raise ValueError('当前结果没有可优化的机械臂路径。')
    jump_threshold, reversal_threshold = _normalize_motion_thresholds(
        joint_jump_threshold_deg,
        a4_a6_reversal_threshold_deg,
    )
    diagnostics = base_result.get('motion_diagnostics')
    if not isinstance(diagnostics, dict):
        diagnostics = _joint_motion_diagnostics(
            [],
            layers,
            jump_threshold,
            reversal_threshold,
        )
    events = list(diagnostics.get('events') or [])
    layers_by_number = {int(layer['layer']): layer for layer in layers}

    global_rows = []
    for layer in layers:
        for row in layer.get('joints_deg', []):
            global_rows.append(
                np.radians(np.asarray(row, dtype=float))
                if row is not None else np.full(6, np.nan)
            )
    initial_joints = np.vstack(global_rows)
    targets = np.asarray(targets_tool0, dtype=float)
    if len(targets) != len(initial_joints):
        raise ValueError('关节序列与路径目标数量不一致。')

    event_positions = []
    event_radii: Dict[int, int] = {}
    for event in events:
        kinds = set(event.get('kinds') or [])
        if not kinds & {'joint_jump', 'a4_a6_reversal'}:
            continue
        layer = layers_by_number.get(int(event['layer']))
        if layer is None:
            continue
        position = int(layer['global_step_start']) + int(event['step'])
        if 0 <= position < len(initial_joints):
            event_positions.append(position)
            radius = window_radius
            deltas = event.get('joint_deltas_deg')
            if (
                isinstance(deltas, list)
                and len(deltas) > 3
                and isinstance(deltas[3], (int, float))
                and abs(float(deltas[3])) > 80.0
            ):
                radius += 4
            event_radii[position] = max(
                radius,
                event_radii.get(position, window_radius),
            )

    intervals = []
    for position in sorted(set(event_positions)):
        radius = event_radii.get(position, window_radius)
        start = max(0, position - radius)
        end = min(len(initial_joints) - 1, position + radius)
        if np.all(np.isfinite(initial_joints[start:end + 1])):
            intervals.append((start, end))
    intervals = _merge_intervals(intervals)

    optimized_joints = initial_joints.copy()
    interval_results = []
    position_tolerance_m = DEFAULT_POSITION_TOLERANCE_MM / 1000.0
    orientation_tolerance_rad = math.radians(
        DEFAULT_ORIENTATION_TOLERANCE_DEG
    )
    total_intervals = max(1, len(intervals))

    for interval_index, (start, end) in enumerate(intervals, 1):
        left_fixed = optimized_joints[max(0, start - 2):start]
        right_fixed = optimized_joints[end + 1:min(len(optimized_joints), end + 3)]
        local_events = [
            position - start
            for position in event_positions
            if start <= position <= end
        ]
        result = _optimize_interval(
            model,
            targets[start:end + 1],
            optimized_joints[start:end + 1],
            left_fixed,
            right_fixed,
            local_events,
            model.lower_rad,
            model.upper_rad,
            position_tolerance_m,
            orientation_tolerance_rad,
        )
        if result is not None:
            optimized_joints[start:end + 1] = result['q_rad']
            interval_results.append({
                'start_step': start,
                'end_step': end,
                'node_count': end - start + 1,
                'position_error_mm': round(result['position_error_mm'], 6),
                'orientation_error_deg': round(result['orientation_error_deg'], 6),
                'before': {
                    key: round(value, 6)
                    for key, value in result['before'].items()
                },
                'after': {
                    key: round(value, 6)
                    for key, value in result['after'].items()
                },
            })
        if progress_callback is not None:
            progress_callback(
                interval_index / total_intervals,
                f'正在优化关节跳变 {interval_index}/{len(intervals)}',
            )

    updated_layers = []
    optimized_layers = []
    for layer in layers:
        updated = dict(layer)
        offset = int(layer['global_step_start'])
        sequence = []
        for row in optimized_joints[offset:offset + int(layer['step_count'])]:
            if np.all(np.isfinite(row)):
                sequence.append([
                    round(float(value), 4)
                    for value in np.degrees(row)
                ])
            else:
                sequence.append(None)
        original = layer.get('joints_deg', [])
        changed = any(
            first != second
            for first, second in zip(original, sequence)
        )
        updated['joints_deg'] = sequence
        updated_layers.append(updated)
        if changed:
            optimized_layers.append({
                'layer': layer['layer'],
                'joints_deg': sequence,
            })

    motion_diagnostics = _joint_motion_diagnostics(
        [],
        updated_layers,
        jump_threshold,
        reversal_threshold,
    )
    changed_nodes = int(np.any(
        (np.isfinite(initial_joints) & np.isfinite(optimized_joints))
        & (np.abs(initial_joints - optimized_joints) > 1e-7),
        axis=1,
    ).sum())
    return {
        'optimized_layers': optimized_layers,
        'motion_diagnostics': motion_diagnostics,
        'optimization': {
            'interval_count': len(intervals),
            'accepted_interval_count': len(interval_results),
            'changed_node_count': changed_nodes,
            'before_event_count': len(events),
            'after_event_count': motion_diagnostics['event_count'],
            'position_tolerance_mm': DEFAULT_POSITION_TOLERANCE_MM,
            'orientation_tolerance_deg': DEFAULT_ORIENTATION_TOLERANCE_DEG,
            'intervals': interval_results,
        },
    }
