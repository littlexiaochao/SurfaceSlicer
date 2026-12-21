"""Combine workpiece collisions with joint-limit self-collision checks."""

import math

import numpy as np

if __package__:
    from .kuka_kinematics import (
        select_continuous_joint_sequence,
        select_lookahead_joint_sequence,
        solve_ik_variants,
        solve_ik_limit_violations,
        solve_ik_scan_batch,
    )
    from .nozzle_clearance import (
        NOZZLE_MIN_CLEARANCE_ANGLE_DEG,
        WORKPIECE_COLLISION_TOLERANCE_DEG,
        recompute_layer_collisions,
    )
    from .robot_motion import (
        _robot_model,
        _targets_tcp_batch,
        _TOOL_INVERSE,
        tcp_z_world_weight,
    )
else:
    from kuka_kinematics import (
        select_continuous_joint_sequence,
        select_lookahead_joint_sequence,
        solve_ik_variants,
        solve_ik_limit_violations,
        solve_ik_scan_batch,
    )
    from nozzle_clearance import (
        NOZZLE_MIN_CLEARANCE_ANGLE_DEG,
        WORKPIECE_COLLISION_TOLERANCE_DEG,
        recompute_layer_collisions,
    )
    from robot_motion import (
        _robot_model,
        _targets_tcp_batch,
        _TOOL_INVERSE,
        tcp_z_world_weight,
    )


_IK_SCAN_BATCH_SIZE = 4096
_FILAMENT_MOVES = {'prime', 'retract'}
_UP = np.array([0.0, 0.0, 1.0])
DEFAULT_JOINT_JUMP_THRESHOLD_DEG = 50.0
DEFAULT_A4_A6_REVERSAL_THRESHOLD_DEG = 70.0
_MOTION_VERIFICATION_NOTICE = '必须用 KUKA 控制器或实机验证。'


def _normalize_motion_thresholds(
    joint_jump_threshold_deg=None,
    a4_a6_reversal_threshold_deg=None,
):
    def normalize(value, default, label):
        if value is None:
            return default
        if isinstance(value, bool):
            raise ValueError(f'{label}须为 0 到 180° 之间的有限数值。')
        try:
            number = float(value)
        except (TypeError, ValueError) as error:
            raise ValueError(
                f'{label}须为 0 到 180° 之间的有限数值。'
            ) from error
        if not math.isfinite(number) or not 0.0 < number <= 180.0:
            raise ValueError(f'{label}须为 0 到 180° 之间的有限数值。')
        return number

    return (
        normalize(
            joint_jump_threshold_deg,
            DEFAULT_JOINT_JUMP_THRESHOLD_DEG,
            '单节点关节跳变阈值',
        ),
        normalize(
            a4_a6_reversal_threshold_deg,
            DEFAULT_A4_A6_REVERSAL_THRESHOLD_DEG,
            'A4/A6 反向阈值',
        ),
    )


def _report_progress(progress_callback, fraction, stage):
    if progress_callback is None:
        return
    progress_callback(max(0.0, min(1.0, float(fraction))), stage)


def check_robot_self_collision(pose):
    """A pose self-collides when any joint angle is outside its limits."""
    model = _robot_model()
    joints_deg = pose.get('joints_deg')
    if joints_deg is None:
        return list(pose.get('joint_limit_violations') or [])
    return model.joint_limit_violations(joints_deg)


def _layer_commands(layer, include_incoming=True):
    """Enumerate commands in the same order as path_preview's slider."""
    commands = []
    paths = layer.get('paths', [])
    layer_number = layer['layer']
    starts_at_first_point = False
    command_index = 0
    for path in paths:
        role = path.get('role')
        if (
            role == 'travel'
            and not include_incoming
            and path.get('from_layer', layer_number) < layer_number
        ):
            continue
        points = np.asarray(path.get('points', []), dtype=float).reshape(-1, 3)
        point_count = len(points)
        if point_count < 1:
            continue
        filament_move = role in _FILAMENT_MOVES
        segment_count = 1 if filament_move else point_count - int(not path['closed'])
        if segment_count <= 0:
            continue
        if not commands and not filament_move:
            starts_at_first_point = True
        target_indices = (
            np.zeros(1, dtype=int)
            if filament_move
            else (np.arange(segment_count, dtype=int) + 1) % point_count
        )
        normal_values = path.get('surface_normals')
        if normal_values:
            normals = np.asarray(normal_values, dtype=float).reshape(-1, 3)[target_indices].copy()
            zero_normals = np.max(np.abs(normals), axis=1) <= 1e-12
            normals[zero_normals] = _UP
        else:
            normals = np.tile(_UP, (len(target_indices), 1))
        selected_points = points[target_indices]
        node_collision = path.get('node_collision') or []
        node_tilt = path.get('toolhead_tilt_deg') or path.get('surface_tilt_deg') or []
        node_excess = path.get('node_collision_excess_deg') or []
        clearance = path.get('collision_clearance_angle_deg', NOZZLE_MIN_CLEARANCE_ANGLE_DEG)
        tolerance = path.get('collision_tolerance_deg', WORKPIECE_COLLISION_TOLERANCE_DEG)
        segment_collision = path.get('segment_collision') or []
        for segment in range(segment_count):
            target = int(target_indices[segment])
            point = tuple(float(value) for value in selected_points[segment])
            normal = tuple(float(value) for value in normals[segment])
            workpiece = []
            collision_tilt = None
            collision_clearance = None
            collision_excess = None
            if isinstance(segment_collision, list) and segment < len(segment_collision):
                if segment_collision[segment] is True:
                    workpiece.append('空走轨迹与工件层面相交。')
            if isinstance(node_collision, list) and target < len(node_collision):
                if node_collision[target] is True:
                    tilt = node_tilt[target] if target < len(node_tilt) else None
                    excess = node_excess[target] if target < len(node_excess) else None
                    if (
                        isinstance(tilt, (int, float))
                        and isinstance(excess, (int, float))
                        and np.isfinite(tilt)
                        and np.isfinite(excess)
                        and isinstance(clearance, (int, float))
                        and np.isfinite(clearance)
                        and isinstance(tolerance, (int, float))
                        and np.isfinite(tolerance)
                    ):
                        collision_tilt = float(tilt)
                        collision_clearance = float(clearance)
                        collision_excess = float(excess)
                        workpiece.append(
                            f'节点法线与工具头轴线夹角 {tilt:.2f}°，'
                            f'工具头避让角 {clearance:.2f}°，'
                            f'超出 {excess:.2f}°，碰撞余量 {tolerance:.2f}°。'
                        )
                    else:
                        workpiece.append('节点法线与工具头轴线夹角超过碰撞阈值。')
            commands.append({
                'command_index': command_index,
                'segment_index': segment,
                'path_role': role,
                'position_mm': point,
                'normal': normal,
                'workpiece_details': workpiece,
                **(
                    {
                        'workpiece_collision_tilt_deg': collision_tilt,
                        'workpiece_collision_clearance_deg': collision_clearance,
                        'workpiece_collision_excess_deg': collision_excess,
                        'workpiece_collision_tolerance_deg': tolerance,
                    }
                    if collision_excess is not None else {}
                ),
            })
            command_index += 1
    step_offset = int(starts_at_first_point)
    for command in commands:
        command['step'] = command['command_index'] + step_offset
    return commands, command_index + step_offset, starts_at_first_point


def _layer_start_target(layer):
    """Return the geometry at slider step zero for layers with a start point."""

    for path in layer.get('paths', []):
        points = np.asarray(path.get('points', []), dtype=float).reshape(-1, 3)
        point_count = len(points)
        role = path.get('role')
        filament_move = role in _FILAMENT_MOVES
        segment_count = 1 if filament_move else point_count - int(not path['closed'])
        if segment_count <= 0 or point_count < 1 or filament_move:
            continue
        normal_values = path.get('surface_normals')
        if normal_values:
            normal = np.asarray(normal_values, dtype=float).reshape(-1, 3)[0]
            normal = normal if np.max(np.abs(normal)) > 1e-12 else _UP
        else:
            normal = _UP
        return (
            tuple(float(value) for value in points[0]),
            tuple(float(value) for value in normal),
        )
    return None


def _combine_event(command, solution, layer_number, global_offset, order):
    if 'pose' not in solution and 'joint_limit_violations' in solution:
        self_collisions = list(solution.get('joint_limit_violations') or [])
    else:
        self_collisions = (
            check_robot_self_collision(solution['pose'])
            if solution['reachable']
            else list(solution.get('joint_limit_violations') or [])
        )
    workpiece_details = list(command['workpiece_details'])
    types = []
    details = []
    if workpiece_details:
        types.append('workpiece')
        details.extend(workpiece_details)
    if self_collisions:
        types.append('self')
        for violation in self_collisions:
            above_upper = violation['angle_deg'] > violation['upper_deg']
            limit = violation['upper_deg'] if above_upper else violation['lower_deg']
            details.append(
                f"{violation['joint']} = {violation['angle_deg']:.1f}°，"
                f"超出{'上限' if above_upper else '下限'} {limit:.1f}°"
                f"（超限 {violation['excess_deg']:.1f}°）。"
            )
    if not types:
        return None
    if types == ['workpiece']:
        label = '机器人对工件碰撞'
    elif types == ['self']:
        label = '机器人自碰撞'
    else:
        label = '机器人对工件及自身碰撞'
    workpiece_collision = None
    if command.get('workpiece_collision_excess_deg') is not None:
        workpiece_collision = {
            'tilt_deg': command['workpiece_collision_tilt_deg'],
            'clearance_deg': command['workpiece_collision_clearance_deg'],
            'excess_deg': command['workpiece_collision_excess_deg'],
            'tolerance_deg': command['workpiece_collision_tolerance_deg'],
        }
    return {
        'order': order,
        'layer': layer_number,
        'step': command['step'],
        'global_step': global_offset + command['step'],
        'command_index': command['command_index'],
        'path_role': command['path_role'],
        'position_mm': list(command['position_mm']),
        'types': types,
        'label': label,
        'details': details,
        'self_collisions': self_collisions,
        'workpiece_collision': workpiece_collision,
    }


def scan_workpiece_collisions(
    layers,
    z_world_weight=1.0,
    progress_callback=None,
    total_layers=None,
):
    """Scan workpiece collisions for the selected tool-head orientation."""
    weight = tcp_z_world_weight(z_world_weight)
    global_offset = 0
    order = 1
    layer_payloads = []
    all_events = []
    total = max(1, int(total_layers)) if total_layers is not None else None
    for layer_index, layer in enumerate(layers, 1):
        recompute_layer_collisions(layer, weight)
        commands, step_count, starts_at_first_point = _layer_commands(
            layer, include_incoming=False)
        events = []
        for command in commands:
            details = list(command['workpiece_details'])
            if not details:
                continue
            workpiece_collision = (
                {
                    'tilt_deg': command['workpiece_collision_tilt_deg'],
                    'clearance_deg': command['workpiece_collision_clearance_deg'],
                    'excess_deg': command['workpiece_collision_excess_deg'],
                    'tolerance_deg': command['workpiece_collision_tolerance_deg'],
                }
                if command.get('workpiece_collision_excess_deg') is not None else None
            )
            event = {
                'order': order,
                'layer': layer['layer'],
                'step': command['step'],
                'global_step': global_offset + command['step'],
                'command_index': command['command_index'],
                'path_role': command['path_role'],
                'position_mm': list(command['position_mm']),
                'types': ['workpiece'],
                'label': '机器人对工件碰撞',
                'details': details,
                'self_collisions': [],
                'workpiece_collision': workpiece_collision,
            }
            events.append(event)
            all_events.append(event)
            order += 1
        layer_payloads.append({
            'layer': layer['layer'],
            'step_count': step_count,
            'starts_at_first_point': starts_at_first_point,
            'global_step_start': global_offset,
            'collision_count': len(events),
            'unreachable_count': 0,
            'events': events,
        })
        global_offset += step_count
        if total is not None:
            _report_progress(
                progress_callback,
                0.04 + 0.92 * layer_index / total,
                f'正在检查第 {layer["layer"]} 层工件碰撞',
            )
    _report_progress(progress_callback, 0.98, '正在汇总工件碰撞结果')
    return {
        'tcp_z_world_weight': weight,
        'collision_model': 'toolhead_orientation_workpiece_only',
        'self_collision_scanning': 'on_demand_during_pose_solving',
        'collision_count': len(all_events),
        'unreachable_count': 0,
        'step_count': global_offset,
        'starts_at_first_point': (
            layer_payloads[0]['starts_at_first_point'] if len(layer_payloads) == 1 else None),
        'events': all_events,
        'layers': layer_payloads,
    }


def _joint_motion_diagnostics(
    layer_records,
    layer_payloads,
    joint_jump_threshold_deg=None,
    a4_a6_reversal_threshold_deg=None,
):
    """Flag adjacent-node joint jumps and opposing A4/A6 reversals."""

    commands_by_step = {}
    for record in layer_records:
        for command in record['commands']:
            commands_by_step[(record['layer'], command['step'])] = command

    pending = {}

    def add_event(layer_number, step, kind, detail, **fields):
        key = (layer_number, step)
        event = pending.get(key)
        if event is None:
            command = commands_by_step.get(key, {})
            event = {
                'layer': layer_number,
                'step': step,
                'global_step': (
                    layer_payloads_by_number[layer_number]['global_step_start'] + step
                ),
                'command_index': command.get('command_index'),
                'path_role': command.get('path_role'),
                'position_mm': command.get('position_mm'),
                'types': ['motion'],
                'kinds': [],
                'label': '关节跳变',
                'details': [],
            }
            pending[key] = event
        if kind not in event['kinds']:
            event['kinds'].append(kind)
        if detail not in event['details']:
            event['details'].append(detail)
        event.update(fields)
        return event

    layer_payloads_by_number = {
        layer['layer']: layer for layer in layer_payloads
    }
    jump_threshold, reversal_threshold = _normalize_motion_thresholds(
        joint_jump_threshold_deg,
        a4_a6_reversal_threshold_deg,
    )

    previous_q = None
    for layer in layer_payloads:
        layer_number = layer['layer']
        sequence = layer['joints_deg']
        for step, raw_q in enumerate(sequence):
            if raw_q is None or not all(math.isfinite(value) for value in raw_q):
                previous_q = None
                continue
            q = np.asarray(raw_q, dtype=float)
            if previous_q is not None:
                deltas = q - previous_q
                jump_indices = [
                    index for index, delta in enumerate(deltas)
                    if abs(float(delta)) > jump_threshold + 1e-9
                ]
                if jump_indices:
                    changes = '、'.join(
                        f'A{index + 1} {float(deltas[index]):+.2f}°'
                        for index in jump_indices
                    )
                    add_event(
                        layer_number,
                        step,
                        'joint_jump',
                        f'单关节变化过大：相邻节点关节变化超过 '
                        f'{jump_threshold:.1f}°，{changes}。',
                        joint_deltas_deg=[round(float(value), 4) for value in deltas],
                        max_joint_delta_deg=round(
                            float(np.max(np.abs(deltas))), 4
                        ),
                        jump_joints=[f'A{index + 1}' for index in jump_indices],
                    )
                delta_a4 = float(deltas[3])
                delta_a6 = float(deltas[5])
                if (
                    delta_a4 * delta_a6 < 0
                    and abs(delta_a4) > reversal_threshold + 1e-9
                    and abs(delta_a6) > reversal_threshold + 1e-9
                ):
                    add_event(
                        layer_number,
                        step,
                        'a4_a6_reversal',
                        f'A4/A6 反向变化过大：A4 与 A6 反向且均超过 '
                        f'{reversal_threshold:.1f}°，'
                        f'A4 {delta_a4:+.2f}°，A6 {delta_a6:+.2f}°。',
                        a4_delta_deg=round(delta_a4, 4),
                        a6_delta_deg=round(delta_a6, 4),
                    )
            previous_q = q

    events = sorted(
        pending.values(),
        key=lambda event: (event['layer'], event['step']),
    )
    for order, event in enumerate(events, 1):
        event['order'] = order
        jump = 'joint_jump' in event['kinds']
        reversal = 'a4_a6_reversal' in event['kinds']
        if jump and reversal:
            event['label'] = '单关节变化过大、A4/A6 反向变化过大'
        elif jump:
            event['label'] = '单关节变化过大'
        elif reversal:
            event['label'] = 'A4/A6 反向变化过大'
        event['details'].append(_MOTION_VERIFICATION_NOTICE)
    return {
        'label': '关节跳变',
        'notice': _MOTION_VERIFICATION_NOTICE,
        'thresholds_deg': {
            'joint_jump': jump_threshold,
            'a4_a6_reversal': reversal_threshold,
        },
        'event_count': len(events),
        'layer_count': len({event['layer'] for event in events}),
        'events': events,
    }


def evaluate_motion_diagnostics(
    result,
    joint_jump_threshold_deg=None,
    a4_a6_reversal_threshold_deg=None,
):
    """Re-evaluate motion warnings from cached joint sequences without solving IK."""

    layers = result.get('layers') if isinstance(result, dict) else None
    if not layers or not any(layer.get('joints_deg') for layer in layers):
        return result
    diagnostics = _joint_motion_diagnostics(
        [],
        layers,
        joint_jump_threshold_deg,
        a4_a6_reversal_threshold_deg,
    )
    return {**result, 'motion_diagnostics': diagnostics}


def scan_robot_collisions(
    layers,
    platform_origin_mm,
    z_world_weight=0.0,
    initial_seed_deg=None,
    joint_jump_threshold_deg=None,
    a4_a6_reversal_threshold_deg=None,
    progress_callback=None,
    total_layers=None,
):
    """Vectorized, independent per-node scan of workpiece and joint-limit collisions."""
    weight = tcp_z_world_weight(z_world_weight)
    jump_threshold, reversal_threshold = _normalize_motion_thresholds(
        joint_jump_threshold_deg,
        a4_a6_reversal_threshold_deg,
    )
    model = _robot_model()
    seed = model.demo_pose_deg if initial_seed_deg is None else np.asarray(initial_seed_deg, dtype=float)
    if seed.shape != (6,) or not np.all(np.isfinite(seed)):
        raise ValueError('机械臂初始关节角必须包含六个有限数值。')
    if not model.within_limits(np.radians(seed), tolerance_rad=1e-8):
        raise ValueError('机械臂初始关节角超出模型限位。')
    global_offset = 0
    layer_records = []
    preview_positions = []
    preview_normals = []
    total = max(1, int(total_layers)) if total_layers is not None else None
    for layer_index, layer in enumerate(layers, 1):
        recompute_layer_collisions(layer, weight)
        commands, step_count, starts_at_first_point = _layer_commands(layer)
        preview_base = len(preview_positions)
        start_offset = int(starts_at_first_point)
        if starts_at_first_point:
            start_target = _layer_start_target(layer)
            if start_target is None and commands:
                start_target = (
                    tuple(commands[0]['position_mm']),
                    tuple(commands[0]['normal']),
                )
            if start_target is not None:
                preview_positions.append(start_target[0])
                preview_normals.append(start_target[1])
        for command in commands:
            preview_positions.append(command['position_mm'])
            preview_normals.append(command['normal'])
        layer_records.append({
            'layer': layer['layer'],
            'step_count': step_count,
            'starts_at_first_point': starts_at_first_point,
            'global_step_start': global_offset,
            'preview_base': preview_base,
            'start_offset': start_offset,
            'commands': commands,
        })
        global_offset += step_count
        if total is not None:
            _report_progress(
                progress_callback,
                0.02 + 0.10 * layer_index / total,
                f'正在准备第 {layer["layer"]} 层位姿',
            )

    count = len(preview_positions)
    reachable = np.zeros(count, dtype=bool)
    violation_q_rad = np.full((count, 6), np.nan, dtype=float)
    preview_q_rad = np.full((count, 6), np.nan, dtype=float)
    reference_q_rad = np.full((count, 6), np.nan, dtype=float)
    candidate_q_rad = None
    candidate_mask = None
    if count:
        _report_progress(progress_callback, 0.13, '正在准备批量逆解目标')
        targets = _targets_tcp_batch(
            preview_positions,
            preview_normals,
            platform_origin_mm,
            weight,
            continuous_roll=True,
        ) @ _TOOL_INVERSE
        previous_q_rad = np.radians(seed.copy())
        for start in range(0, count, _IK_SCAN_BATCH_SIZE):
            end = min(start + _IK_SCAN_BATCH_SIZE, count)
            batch = solve_ik_scan_batch(model, targets[start:end], seed_deg=seed)
            for local_index in batch.fallback_indices:
                local_index = int(local_index)
                index = start + local_index
                target = targets[index]
                solutions = solve_ik_variants(
                    model,
                    target,
                    seed_deg=np.degrees(previous_q_rad),
                )
                if solutions:
                    batch.reachable[local_index] = True
                    batch.violation_q_rad[local_index] = np.nan
                    batch.in_limit_mask[local_index, :] = False
                    for slot, solution in enumerate(solutions[:batch.in_limit_mask.shape[1]]):
                        batch.in_limit_mask[local_index, slot] = True
                        batch.in_limit_q_rad[local_index, slot] = solution.q_rad
                    continue
                batch.violation_q_rad[local_index] = np.nan
                outside = solve_ik_limit_violations(model, target, seed_deg=seed)
                if outside:
                    batch.violation_q_rad[local_index] = outside[0].q_rad
            reachable[start:end] = batch.reachable
            violation_q_rad[start:end] = batch.violation_q_rad
            if candidate_q_rad is None:
                slots = batch.in_limit_q_rad.shape[1]
                candidate_q_rad = np.full((count, slots, 6), np.nan, dtype=float)
                candidate_mask = np.zeros((count, slots), dtype=bool)
            candidate_q_rad[start:end] = batch.in_limit_q_rad
            candidate_mask[start:end] = batch.in_limit_mask
            selected, previous_q_rad = select_continuous_joint_sequence(
                batch.in_limit_q_rad,
                batch.in_limit_mask,
                previous_q_rad,
                model.lower_rad,
                model.upper_rad,
            )
            reference_q_rad[start:end] = selected
            _report_progress(
                progress_callback,
                0.13 + 0.62 * end / count,
                f'正在批量求解逆解 {end}/{count}',
            )
        if candidate_q_rad is not None:
            def report_lookahead(fraction, stage):
                _report_progress(
                    progress_callback,
                    0.75 + 0.10 * fraction,
                    stage,
                )

            preview_q_rad, _ = select_lookahead_joint_sequence(
                candidate_q_rad,
                candidate_mask,
                np.radians(seed.copy()),
                model.lower_rad,
                model.upper_rad,
                reference_sequence=reference_q_rad,
                progress_callback=report_lookahead,
            )
        display_violations = (
            ~np.all(np.isfinite(preview_q_rad), axis=1)
            & np.all(np.isfinite(violation_q_rad), axis=1)
        )
        rows = np.flatnonzero(display_violations)
        if len(rows):
            preview_q_rad[rows] = violation_q_rad[rows]

    violation_valid = (~reachable) & np.all(np.isfinite(violation_q_rad), axis=1)
    angles_deg = np.zeros((count, 6), dtype=float)
    angles_deg[violation_valid] = np.degrees(violation_q_rad[violation_valid])
    below_lower = angles_deg < model.lower_deg[None, :] - 1e-6
    above_upper = angles_deg > model.upper_deg[None, :] + 1e-6
    violated_joints = violation_valid[:, None] & (below_lower | above_upper)
    excess_deg = np.where(
        below_lower,
        model.lower_deg[None, :] - angles_deg,
        np.where(above_upper, angles_deg - model.upper_deg[None, :], 0.0),
    )

    order = 1
    layer_payloads = []
    all_events = []
    unreachable_count = 0
    record_count = max(1, len(layer_records))
    for record_index, record in enumerate(layer_records, 1):
        events = []
        layer_unreachable = 0
        cursor = record['preview_base'] + record['start_offset']
        for command in record['commands']:
            index = cursor
            cursor += 1
            if reachable[index]:
                violations = []
            else:
                layer_unreachable += 1
                violations = []
                for joint_index in np.flatnonzero(violated_joints[index]):
                    joint_index = int(joint_index)
                    violations.append({
                        'joint': f'A{joint_index + 1}',
                        'joint_name': model.joints[joint_index].name,
                        'angle_deg': round(float(angles_deg[index, joint_index]), 6),
                        'lower_deg': round(float(model.lower_deg[joint_index]), 6),
                        'upper_deg': round(float(model.upper_deg[joint_index]), 6),
                        'excess_deg': round(float(excess_deg[index, joint_index]), 6),
                    })
            event = _combine_event(
                command,
                {
                    'reachable': bool(reachable[index]),
                    'joint_limit_violations': violations,
                },
                record['layer'],
                record['global_step_start'],
                order,
            )
            if event is not None:
                events.append(event)
                all_events.append(event)
                order += 1
        unreachable_count += layer_unreachable
        layer_q = preview_q_rad[
            record['preview_base']:record['preview_base'] + record['step_count']
        ]
        joint_sequence_deg = []
        for q_rad in layer_q:
            if np.all(np.isfinite(q_rad)):
                joint_sequence_deg.append(
                    [round(float(value), 4) for value in np.degrees(q_rad)]
                )
            else:
                joint_sequence_deg.append(None)
        layer_payloads.append({
            'layer': record['layer'],
            'step_count': record['step_count'],
            'starts_at_first_point': record['starts_at_first_point'],
            'global_step_start': record['global_step_start'],
            'joints_deg': joint_sequence_deg,
            'collision_count': len(events),
            'unreachable_count': layer_unreachable,
            'events': events,
        })
        _report_progress(
            progress_callback,
            0.85 + 0.10 * record_index / record_count,
            f'正在整理第 {record["layer"]} 层检查结果',
        )
    _report_progress(progress_callback, 0.96, '正在检查关节跳变')
    motion_diagnostics = _joint_motion_diagnostics(
        layer_records,
        layer_payloads,
        jump_threshold,
        reversal_threshold,
    )
    _report_progress(progress_callback, 0.99, '正在汇总检查结果')
    return {
        'tcp_z_world_weight': weight,
        'collision_model': 'joint_limits',
        'ik_scan': 'vectorized_robots_batch',
        'independent_nodes': True,
        'collision_count': len(all_events),
        'unreachable_count': unreachable_count,
        'step_count': global_offset,
        'starts_at_first_point': (
            layer_payloads[0]['starts_at_first_point'] if len(layer_payloads) == 1 else None),
        'events': all_events,
        'layers': layer_payloads,
        'motion_diagnostics': motion_diagnostics,
    }
