"""Disk-backed path layers for interactive preview and streamed exports."""

from datetime import datetime, timezone
import gzip
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

if __package__:
    from .toolpath_extrusion import apply_print_settings, estimate_print_time, filament_cross_section, temperature_profile
    from .toolpath_gcode import export_gcode
else:
    from toolpath_extrusion import apply_print_settings, estimate_print_time, filament_cross_section, temperature_profile
    from toolpath_gcode import export_gcode


_EPS = 1e-12
_DEFAULT_NORMAL = (0.0, 0.0, 1.0)


def encode_json(value):
    return json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(',', ':')).encode('utf-8')


def _path_normal(path, endpoint):
    normals = path.get('surface_normals')
    if not normals:
        return _DEFAULT_NORMAL
    offset = 0 if endpoint == 'start' else len(normals) - 3
    return tuple(float(value) for value in normals[offset:offset + 3])


def _path_collision(path, endpoint):
    values = path.get('node_collision')
    if not isinstance(values, list) or not values:
        return None
    return values[0] if endpoint == 'start' else values[-1]


def _printed_terminal(path):
    endpoint = 'start' if path.get('closed') else 'end'
    points = path['points']
    point = points[:3] if endpoint == 'start' else points[-3:]
    return point, _path_normal(path, endpoint), _path_collision(path, endpoint)


def _filament_command(role, point, normal, collision, amount):
    return {
        'role': role,
        'closed': False,
        'points': [float(value) for value in point],
        'line_width_mm': 0.0,
        'length_mm': 0.0,
        'segment_volume_mm3': [0.0],
        'segment_filament_mm': [float(amount)],
        'surface_normals': [float(value) for value in normal],
        'node_collision': [collision],
    }


def _resample_travel_normals(path):
    normals = path.get('surface_normals')
    points = path['points']
    if not normals or len(points) < 6:
        return
    first = np.asarray(normals[:3], dtype=float)
    last = np.asarray(normals[-3:], dtype=float)
    first /= np.linalg.norm(first)
    last /= np.linalg.norm(last)
    cosine = float(np.clip(first @ last, -1.0, 1.0))
    turn = float(np.arccos(cosine))
    if turn <= 1e-8:
        path['surface_normals'] = np.round(np.tile(first, (len(points) // 3, 1)), 6).ravel().tolist()
        return
    lateral = last - cosine * first
    length = float(np.linalg.norm(lateral))
    if length <= 1e-8:
        axis = int(np.abs(first).argmin())
        lateral = np.eye(3)[axis] - first[axis] * first
        length = float(np.linalg.norm(lateral))
    coordinates = np.asarray(points, dtype=float).reshape(-1, 3)
    arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(coordinates, axis=0), axis=1))]
    angle = arc[:, None] * (turn / arc[-1])
    sampled = np.cos(angle) * first + np.sin(angle) * (lateral / length)
    sampled[[0, -1]] = first, last
    path['surface_normals'] = np.round(sampled, 6).ravel().tolist()


def _shift_clearance(path, delta, clearance):
    points = path['points']
    if path.get('travel_mode') != 'lifted' or len(points) < 9 or abs(delta) <= _EPS:
        return
    if 'lift_ceiling_mm' in path:
        lift = min(max(points[2], points[-1]) + clearance, path['lift_ceiling_mm'])
        delta = lift - points[5]
    for offset in range(3, len(points) - 3, 3):
        points[offset + 2] += delta
    length = 0.0
    for offset in range(0, len(points) - 3, 3):
        length += math.hypot(
            points[offset + 3] - points[offset],
            points[offset + 4] - points[offset + 1],
            points[offset + 5] - points[offset + 2],
        )
    path['length_mm'] = length
    _resample_travel_normals(path)


def _with_retraction(paths, number, retraction):
    inbound = any(path['role'] == 'travel' and path['from_layer'] < number for path in paths)
    start_primed = inbound
    last_print = None
    for path in paths:
        role = path['role']
        if role == 'travel':
            if path['from_layer'] == number:
                yield _filament_command(
                    'retract', path['points'][:3], _path_normal(path, 'start'),
                    _path_collision(path, 'start'), -retraction,
                )
            yield path
            yield _filament_command(
                'prime', path['points'][-3:], _path_normal(path, 'end'),
                _path_collision(path, 'end'), retraction,
            )
            continue
        if path['line_width_mm'] > 0:
            last_print = path
            if not start_primed:
                yield _filament_command(
                    'prime', path['points'][:3], _path_normal(path, 'start'),
                    _path_collision(path, 'start'), retraction,
                )
                start_primed = True
        yield path

    if last_print is not None:
        point, normal, collision = _printed_terminal(last_print)
        yield _filament_command(
            'retract', point, normal, collision, -retraction,
        )


def _robot_layer_steps(paths):
    """Count path preview steps including the layer's incoming travel."""
    step_count = 0
    calibration = False
    first_print = None
    for path in paths:
        role = path['role']
        point_count = len(path['points']) // 3
        filament_move = role in ('prime', 'retract')
        if not point_count:
            continue
        steps = 1 if filament_move else point_count - int(not path['closed'])
        if steps <= 0:
            continue
        if not step_count and not filament_move:
            # The viewer displays the initial point before the first motion.
            step_count += 1
        if role == 'flow_calibration':
            calibration = True
        elif path['line_width_mm'] > 0 and first_print is None:
            first_print = step_count
        step_count += steps
    if not calibration:
        return step_count, 0
    return step_count, first_print if first_print is not None else step_count


def apply_secondary_settings(layer, settings, base_settings, metadata):
    """Apply non-geometric parameters to a cached canonical layer in place."""
    paths = layer.get('paths', [])
    number = layer['layer']
    retraction = float(settings['retraction_length_mm'])
    clearance = float(settings['travel_clearance_mm'])
    clearance_delta = clearance - float(base_settings['travel_clearance_mm'])
    requested_diameter = float(settings['filament_diameter_mm'])
    base_diameter = float(base_settings['filament_diameter_mm'])
    rescale = (
        requested_diameter != base_diameter
        or settings['extrusion_multiplier'] != 1
        or settings['flow_calibration_extrusion_multiplier'] != 1
    )
    filament_area = filament_cross_section(requested_diameter) if rescale else None

    for path in paths:
        if path['role'] == 'travel':
            _shift_clearance(path, clearance_delta, clearance)
    apply_print_settings(layer, settings, filament_area)

    if retraction > 0:
        layer['paths'] = list(_with_retraction(paths, number, retraction))
    return layer


class LayeredToolpathRun:
    """Keep the completed layers on disk and hold them while readers use the run."""

    def __init__(self, run_id, slice_run_id, export_metadata):
        self.id = run_id
        self.slice_run_id = slice_run_id
        self.export_metadata = export_metadata
        self.directory = TemporaryDirectory(prefix='heat-slicer-toolpaths-')
        self.inbound_layers = []
        self.robot_layer_steps = []
        self.path_count = 0
        self.first_layer_warning = None
        self.travel_count = 0
        self.extra_layer_runs = 0
        self.travel_endpoint_collisions = 0
        self.extra_layer_collisions = 0
        self.clearance_legs = []
        self.calibration_lifts = []
        self.robot_collision_cache = {}
        self.robot_optimization_original = {}
        self.first_printed_layer = None
        self.last_printed_layer = None
        self.last_printed_collision = False
        self.base_settings = None
        self.base_stats = None
        self.base_warnings = None
        self.base_metadata = None
        self.metadata = None

    @property
    def layer_count(self):
        return len(self.inbound_layers)

    def layer_file(self, layer):
        return Path(self.directory.name) / f'{layer}.json.gz'

    def _record_travel(self, path, number):
        self.travel_count += 1
        collisions = path.get('node_collision')
        if isinstance(collisions, list) and len(collisions) >= 2:
            self.travel_endpoint_collisions += int(collisions[0] is True)
            self.travel_endpoint_collisions += int(collisions[-1] is True)
        points = path.get('points', [])
        if path.get('travel_mode') != 'lifted' or len(points) < 9:
            return
        if 'lift_ceiling_mm' in path:
            self.calibration_lifts.append((points[5], max(points[2], points[-1]), path['lift_ceiling_mm']))
            return
        count = len(points) // 3
        first = 0
        top = 3
        end = (count - 1) * 3
        before_end = (count - 2) * 3
        first_radius = math.hypot(points[top] - points[first], points[top + 1] - points[first + 1])
        last_radius = math.hypot(points[end] - points[before_end], points[end + 1] - points[before_end + 1])
        self.clearance_legs.append((first_radius ** 2, points[top + 2] - points[first + 2], 1.0))
        self.clearance_legs.append((last_radius ** 2, points[end + 2] - points[before_end + 2], -1.0))

    def write_layer(self, layer):
        number = layer['layer']
        if number != self.layer_count + 1:
            raise ValueError('生成的路径层顺序无效。')
        with gzip.open(self.layer_file(number), 'wb', compresslevel=1) as stream:
            stream.write(encode_json(layer))
        paths = layer['paths']
        inbound = min((path['from_layer'] for path in paths if path['role'] == 'travel'), default=number)
        self.inbound_layers.append(inbound)
        self.robot_layer_steps.append((
            _robot_layer_steps(paths),
            _robot_layer_steps(_with_retraction(paths, number, 1.0)),
        ))
        self.path_count += sum(path['line_width_mm'] > 0 for path in paths)
        printed_paths = [path for path in paths if path['line_width_mm'] > 0]
        for path in paths:
            if path['role'] == 'travel':
                self._record_travel(path, number)
        if printed_paths:
            has_inbound = any(path['role'] == 'travel' and path['from_layer'] < number for path in paths)
            if self.first_printed_layer is None:
                self.first_printed_layer = number
                first_collision = _path_collision(printed_paths[0], 'start')
                self.extra_layer_collisions += int(first_collision is True)
            elif not has_inbound:
                self.extra_layer_runs += 1
                self.extra_layer_collisions += int(self.last_printed_collision is True)
                first_collision = _path_collision(printed_paths[0], 'start')
                self.extra_layer_collisions += int(first_collision is True)
            self.last_printed_layer = number
            _, _, terminal_collision = _printed_terminal(printed_paths[-1])
            self.last_printed_collision = terminal_collision is True
        if self.first_layer_warning is None and layer['warnings']:
            self.first_layer_warning = {'layer': number, 'warning': layer['warnings'][0]}

    def finish(self, result, requested_settings):
        self.base_settings = dict(result['settings'])
        requested_settings = {
            **requested_settings,
            'first_layer_height_mm': result['settings']['first_layer_height_mm'],
        }
        self.base_stats = dict(result['stats'])
        self.base_warnings = list(result['warnings'])
        self.base_metadata = {
            **{key: value for key, value in result.items()
               if key not in ('layers', 'settings', 'stats', 'warnings', 'reused_core')},
            'path_run_id': self.id,
            'slice_run_id': self.slice_run_id,
            'layer_count': self.layer_count,
            'path_count': self.path_count,
            'first_layer_warning': self.first_layer_warning,
        }
        self.metadata = self.describe(requested_settings)
        return self.metadata

    def _adjusted_stats(self, settings):
        stats = dict(self.base_stats)
        model_volume = stats.get('nominal_model_volume_mm3')
        calibration_volume = stats.get('nominal_flow_calibration_volume_mm3', 0.0)
        if model_volume is None:
            stats['resolved_volume_mm3'] *= settings['extrusion_multiplier']
        else:
            stats['resolved_volume_mm3'] = (
                model_volume * settings['extrusion_multiplier']
                + calibration_volume * settings['flow_calibration_extrusion_multiplier']
            )
        lengths = dict(stats.get('length_mm_by_role', {}))
        clearance_delta = float(settings['travel_clearance_mm']) - float(
            self.base_settings['travel_clearance_mm'])
        if abs(clearance_delta) > _EPS and (self.clearance_legs or self.calibration_lifts):
            delta = 0.0
            for radius_squared, height, sign in self.clearance_legs:
                radius = math.sqrt(radius_squared)
                changed_height = height + sign * clearance_delta
                delta += math.hypot(radius, changed_height) - math.hypot(radius, height)
            for lift, endpoint, ceiling in self.calibration_lifts:
                delta += 2 * (min(endpoint + settings['travel_clearance_mm'], ceiling) - lift)
            lengths['travel'] = lengths.get('travel', 0.0) + delta
        stats['length_mm_by_role'] = lengths

        retraction = float(settings['retraction_length_mm'])
        collision_count = int(stats.get('nozzle_collision_node_count', 0))
        if retraction > 0 and self.first_printed_layer is not None:
            pairs = self.travel_count + self.extra_layer_runs + 1
            stats['point_count'] = int(stats['point_count']) + 2 * pairs
            stats['filament_move_count'] += 2 * pairs
            collision_count += (
                self.travel_endpoint_collisions
                + self.extra_layer_collisions
                + int(self.last_printed_collision)
            )
            stats['nozzle_collision_node_count'] = collision_count
        stats['estimated_time_s'] = estimate_print_time(stats, settings)
        return stats, collision_count

    def describe(self, requested_settings, reused_core=False):
        requested_settings = {
            **requested_settings,
            'first_layer_height_mm': self.base_settings['first_layer_height_mm'],
        }
        stats, collision_count = self._adjusted_stats(requested_settings)
        warnings = list(self.base_warnings)
        for index, warning in enumerate(warnings):
            if (
                '个指令节点的表面倾角' in warning
                or '个指令节点的喷嘴体' in warning
                or '个指令节点的工具头夹角' in warning
            ):
                warnings[index] = (
                    f'{collision_count} 个指令节点的工具头夹角超过碰撞阈值，已在路径中标记。'
                )
                break
        else:
            if collision_count > 0:
                warnings.append(
                    f'{collision_count} 个指令节点的工具头夹角超过碰撞阈值，已在路径中标记。'
                )
        return {
            **self.base_metadata,
            'settings': dict(requested_settings),
            'commands': {**self.base_metadata['commands'], 'temperatures_c': temperature_profile(requested_settings)},
            'stats': stats,
            'warnings': warnings,
            'reused_core': bool(reused_core),
        }

    def read_layer(self, number, settings):
        with gzip.open(self.layer_file(number), 'rb') as stream:
            layer = json.load(stream)
        metadata = {
            'first_printed_layer': self.first_printed_layer,
            'last_printed_layer': self.last_printed_layer,
            'travel_count': self.travel_count,
        }
        return apply_secondary_settings(layer, settings, self.base_settings, metadata)

    def robot_timeline(self, settings):
        retraction = int(settings['retraction_length_mm'] > 0)
        layers = []
        for layer, counts in enumerate(self.robot_layer_steps, 1):
            steps, calibration = counts[retraction]
            layers.append({'layer': layer, 'step_count': steps, 'calibration_steps': calibration})
        return {'layers': layers, 'step_count': sum(layer['step_count'] for layer in layers)}

    def robot_collisions(
        self,
        settings,
        z_world_weight=0.0,
        layer=None,
        workpiece_only=False,
        joint_jump_threshold_deg=None,
        a4_a6_reversal_threshold_deg=None,
        progress_callback=None,
    ):
        if __package__:
            from robot.robot_collision import (
                _normalize_motion_thresholds,
                evaluate_motion_diagnostics,
                scan_robot_collisions,
                scan_workpiece_collisions,
            )
            from robot.robot_motion import tcp_z_world_weight
        else:
            from robot.robot_collision import (
                _normalize_motion_thresholds,
                evaluate_motion_diagnostics,
                scan_robot_collisions,
                scan_workpiece_collisions,
            )
            from robot.robot_motion import tcp_z_world_weight

        weight = tcp_z_world_weight(z_world_weight)
        jump_threshold, reversal_threshold = _normalize_motion_thresholds(
            joint_jump_threshold_deg,
            a4_a6_reversal_threshold_deg,
        )
        first = 1 if layer is None else int(layer)
        last = self.layer_count if layer is None else first
        key = (
            first,
            last,
            round(weight, 9),
            round(float(settings['retraction_length_mm']), 9),
            round(float(settings['travel_clearance_mm']), 9),
            bool(workpiece_only),
        )
        cached = self.robot_collision_cache.get(key)
        if cached is not None:
            if progress_callback is not None:
                progress_callback(0.05, '正在根据缓存更新关节跳变')
            result = (
                cached
                if workpiece_only
                else evaluate_motion_diagnostics(
                    cached,
                    jump_threshold,
                    reversal_threshold,
                )
            )
            result = {**result, 'reused_joint_sequence': True}
            if progress_callback is not None:
                progress_callback(1.0, '检查完成')
            return result

        bounds = self.metadata['commands'].get('build_volume')
        if not bounds:
            raise ValueError('机械臂碰撞检查缺少打印平台范围。')
        low, high = bounds['min_mm'], bounds['max_mm']
        origin = ((low[0] + high[0]) / 2.0, (low[1] + high[1]) / 2.0, low[2])
        total_layers = last - first + 1
        layers = (
            self.read_layer(number, settings)
            for number in range(first, last + 1)
        )
        if progress_callback is not None:
            progress_callback(0.01, '正在准备检查路径')
        if workpiece_only:
            result = scan_workpiece_collisions(
                layers,
                weight,
                progress_callback=progress_callback,
                total_layers=total_layers,
            )
        else:
            result = scan_robot_collisions(
                layers,
                origin,
                weight,
                joint_jump_threshold_deg=jump_threshold,
                a4_a6_reversal_threshold_deg=reversal_threshold,
                progress_callback=progress_callback,
                total_layers=total_layers,
            )
        result['reused_joint_sequence'] = False
        if layer is not None:
            result['layer'] = first
        self.robot_collision_cache[key] = result
        while len(self.robot_collision_cache) > 16:
            self.robot_collision_cache.pop(next(iter(self.robot_collision_cache)))
        return result

    def optimize_robot_motion(
        self,
        settings,
        z_world_weight=0.0,
        joint_jump_threshold_deg=None,
        a4_a6_reversal_threshold_deg=None,
        progress_callback=None,
    ):
        if __package__:
            from robot.joint_trajectory_optimize import optimize_joint_jumps
            from robot.robot_collision import (
                _layer_commands,
                _layer_start_target,
                _normalize_motion_thresholds,
            )
            from robot.robot_motion import (
                _robot_model,
                _targets_tcp_batch,
                _TOOL_INVERSE,
                tcp_z_world_weight,
            )
        else:
            from robot.joint_trajectory_optimize import optimize_joint_jumps
            from robot.robot_collision import (
                _layer_commands,
                _layer_start_target,
                _normalize_motion_thresholds,
            )
            from robot.robot_motion import (
                _robot_model,
                _targets_tcp_batch,
                _TOOL_INVERSE,
                tcp_z_world_weight,
            )

        weight = tcp_z_world_weight(z_world_weight)
        jump_threshold, reversal_threshold = _normalize_motion_thresholds(
            joint_jump_threshold_deg,
            a4_a6_reversal_threshold_deg,
        )
        if progress_callback is not None:
            progress_callback(0.01, '正在读取已缓存的关节序列')
        base_result = self.robot_collisions(
            settings,
            weight,
            joint_jump_threshold_deg=jump_threshold,
            a4_a6_reversal_threshold_deg=reversal_threshold,
            progress_callback=None,
        )
        bounds = self.metadata['commands'].get('build_volume')
        if not bounds:
            raise ValueError('关节优化缺少打印平台范围。')
        low, high = bounds['min_mm'], bounds['max_mm']
        origin = (
            (low[0] + high[0]) / 2.0,
            (low[1] + high[1]) / 2.0,
            low[2],
        )

        positions = []
        normals = []
        for number in range(1, self.layer_count + 1):
            layer = self.read_layer(number, settings)
            commands, _, starts_at_first_point = _layer_commands(layer)
            if starts_at_first_point:
                start_target = _layer_start_target(layer)
                if start_target is None and commands:
                    start_target = (
                        tuple(commands[0]['position_mm']),
                        tuple(commands[0]['normal']),
                    )
                if start_target is not None:
                    positions.append(start_target[0])
                    normals.append(start_target[1])
            for command in commands:
                positions.append(command['position_mm'])
                normals.append(command['normal'])
        targets_tool0 = (
            _targets_tcp_batch(
                positions,
                normals,
                origin,
                weight,
                continuous_roll=True,
            )
            @ _TOOL_INVERSE
        )

        def report(fraction, stage):
            if progress_callback is not None:
                progress_callback(0.04 + 0.92 * fraction, stage)

        result = optimize_joint_jumps(
            _robot_model(),
            targets_tool0,
            base_result,
            joint_jump_threshold_deg=jump_threshold,
            a4_a6_reversal_threshold_deg=reversal_threshold,
            progress_callback=report,
        )
        if progress_callback is not None:
            progress_callback(0.98, '正在更新关节序列')

        updates = {
            int(layer['layer']): layer['joints_deg']
            for layer in result['optimized_layers']
        }
        if updates:
            key = (
                1,
                self.layer_count,
                round(weight, 9),
                round(float(settings['retraction_length_mm']), 9),
                round(float(settings['travel_clearance_mm']), 9),
                False,
            )
            self.robot_optimization_original.setdefault(
                key,
                {
                    int(layer['layer']): [
                        list(row) for row in layer['joints_deg']
                    ]
                    for layer in base_result.get('layers', [])
                },
            )
            for layer in base_result.get('layers', []):
                replacement = updates.get(int(layer['layer']))
                if replacement is not None:
                    layer['joints_deg'] = replacement
            base_result['motion_diagnostics'] = result['motion_diagnostics']
            self.robot_collision_cache[key] = base_result
        return result

    def restore_robot_motion_optimization(
        self,
        settings,
        z_world_weight=0.0,
        joint_jump_threshold_deg=None,
        a4_a6_reversal_threshold_deg=None,
    ):
        """Restore the joint sequence captured before the last optimization."""
        if __package__:
            from robot.robot_collision import (
                _normalize_motion_thresholds,
                evaluate_motion_diagnostics,
            )
            from robot.robot_motion import tcp_z_world_weight
        else:
            from robot.robot_collision import (
                _normalize_motion_thresholds,
                evaluate_motion_diagnostics,
            )
            from robot.robot_motion import tcp_z_world_weight

        weight = tcp_z_world_weight(z_world_weight)
        jump_threshold, reversal_threshold = _normalize_motion_thresholds(
            joint_jump_threshold_deg,
            a4_a6_reversal_threshold_deg,
        )
        key = (
            1,
            self.layer_count,
            round(weight, 9),
            round(float(settings['retraction_length_mm']), 9),
            round(float(settings['travel_clearance_mm']), 9),
            False,
        )
        original = self.robot_optimization_original.pop(key, None)
        base_result = self.robot_collisions(
            settings,
            weight,
            joint_jump_threshold_deg=jump_threshold,
            a4_a6_reversal_threshold_deg=reversal_threshold,
            progress_callback=None,
        )
        if original is None:
            return {
                'restored': False,
                'optimized_layers': [],
                'motion_diagnostics': base_result.get('motion_diagnostics'),
            }

        restored_layers = []
        for layer in base_result.get('layers', []):
            number = int(layer['layer'])
            joints = original.get(number)
            if joints is None:
                continue
            layer['joints_deg'] = joints
            restored_layers.append({
                'layer': number,
                'joints_deg': joints,
            })
        restored = evaluate_motion_diagnostics(
            base_result,
            jump_threshold,
            reversal_threshold,
        )
        self.robot_collision_cache[key] = restored
        return {
            'restored': True,
            'optimized_layers': restored_layers,
            'motion_diagnostics': restored.get('motion_diagnostics'),
        }

    def _export_metadata(self, first, last, range_mode, settings):
        described = self.describe(settings)
        return {
            **self.export_metadata,
            'application': 'heat-field-slicer',
            'version': 2,
            'slice_run_id': self.slice_run_id,
            'exported_at': datetime.now(timezone.utc).isoformat(timespec='milliseconds').replace('+00:00', 'Z'),
            'result_type': 'toolpaths',
            'toolpath_settings': settings,
            'extrusion': described['extrusion'],
            'commands': described['commands'],
            'warnings': described['warnings'],
            'exported_range': {
                'mode': range_mode,
                'first_layer': first,
                'last_layer': last,
                'layer_count': last - first + 1,
            },
        }

    def export(self, first, last, range_mode, settings=None):
        requested_settings = dict(settings or self.metadata['settings'])
        metadata = self._export_metadata(first, last, range_mode, requested_settings)
        yield encode_json(metadata)[:-1] + b',"layers":['
        for number in range(first, last + 1):
            if number != first:
                yield b','
            layer = self.read_layer(number, requested_settings)
            if self.inbound_layers[number - 1] < first:
                layer['paths'] = [path for path in layer['paths']
                                  if path['role'] != 'travel' or path['from_layer'] >= first]
            yield encode_json(layer)
        yield b']}'

    def _validate_machine_export(self, settings, format_name, validate_layer=None):
        first, last = 1, self.layer_count
        metadata = self._export_metadata(first, last, 'all', settings)
        stats, _ = self._adjusted_stats(settings)
        metadata['stats'] = stats
        bounds = metadata['commands']['build_volume']
        if self.path_count == 0:
            raise ValueError('当前结果没有可以导出的打印路径。')
        if not bounds or not bounds['model_fits']:
            raise ValueError('模型超出打印平台范围，请调整平台尺寸后重新生成路径。')
        if stats['unresolved_segment_count']:
            raise ValueError(f'存在送丝量无法确定的路径段，请先处理后再导出 {format_name}。')

        low = np.asarray(bounds['min_mm']) - 1e-6
        high = np.asarray(bounds['max_mm']) + 1e-6
        for number in range(first, last + 1):
            layer = self.read_layer(number, settings)
            for path in layer['paths']:
                points = np.asarray(path['points']).reshape(-1, 3)
                if not np.isfinite(points).all() or np.any(points < low) or np.any(points > high):
                    raise ValueError(f'第 {number} 层含超出平台范围的路径指令。')
                if not all(value is not None and math.isfinite(value) for value in path['segment_filament_mm']):
                    raise ValueError(f'第 {number} 层含无效的送丝量。')
            if validate_layer is not None:
                validate_layer(layer)
        return metadata

    def gcode(self, settings):
        metadata = self._validate_machine_export(settings, 'G-code')
        return export_gcode(metadata, (self.read_layer(number, settings) for number in range(1, self.layer_count + 1)))

    def krl(self, settings, robot_settings, module_name):
        if __package__:
            from robot.krl_download import package_krl
            from robot.robot_krl import build_krl_sections, validate_krl_layer
        else:
            from robot.krl_download import package_krl
            from robot.robot_krl import build_krl_sections, validate_krl_layer

        metadata = self._validate_machine_export(settings, 'KUKA KRL',
                                                 lambda layer: validate_krl_layer(layer, robot_settings))
        layers = (self.read_layer(number, settings) for number in range(1, self.layer_count + 1))
        return package_krl(module_name, *build_krl_sections(metadata, layers, robot_settings, module_name))

    def close(self):
        self.directory.cleanup()
