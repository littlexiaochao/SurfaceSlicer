"""KSS 8.x source written from the sliced job and configured process IO.

Motion and analog IO syntax follow KUKA KSS 8.3 SI V4, sections 11.5 and 11.8.
"""

from itertools import chain, islice
import math
import re

if __package__:
    from .kuka_kinematics.geometry import matrix_to_rpy_deg
    from .robot_motion import (
        continue_tcp_rotation,
        robot_model_payload,
        solve_path_poses,
        tcp_rotation,
    )
else:
    from kuka_kinematics.geometry import matrix_to_rpy_deg
    from robot_motion import (
        continue_tcp_rotation,
        robot_model_payload,
        solve_path_poses,
        tcp_rotation,
    )


_HEATERS = ('bed', 'nozzle')
_EXTRUDER_MODES = ('off', 'digital', 'analog', 'position')
_FAN_MODES = ('off', 'digital', 'analog')
_INTS = {
    'base_index': (2, 1, 32), 'tool_index': (2, 0, 16), 'fan_start_layer': (1, 1, 1000000),
    'permit_input': (0, 0, 4096),
    'extruder_digital_output': (16, 0, 4096), 'extruder_analog_output': (3, 0, 32),
    'extruder_trigger_output': (15, 0, 4096),
    'fan_digital_output': (3, 0, 4096), 'fan_analog_output': (0, 0, 32),
    'panel_green_light_output': (4, 0, 4096),
    'safety_relay_output': (6, 0, 4096),
}
_NUMBERS = {
    'approach_height_mm': (10.0, 0.1, 1000.0), 'approach_ptp_speed_pct': (100.0, 1.0, 100.0),
    'tcp_z_world_weight': (0.0, 0.0, 1.0),
    'extruder_full_scale_mm_s': (30.0, 0.001, 10000.0), 'fan_speed_pct': (100.0, 0.0, 100.0),
    'extruder_trigger_pulse_s': (0.2, 0.01, 10.0),
    'z_action_speed_mm_s': (12.0, 0.001, 10000.0),
    'retract_speed_mm_s': (40.0, 0.001, 10000.0),
    'nozzle_temperature_full_scale_c': (300.0, 0.001, 10000.0),
    'bed_temperature_full_scale_c': (120.0, 0.001, 10000.0),
}
_POLARITIES = {
    'permit_active_high',
    'extruder_active_high',
    'fan_active_high',
    'panel_green_light_active_high',
    'safety_relay_active_high',
}
_BOOLEANS = {'extruder_reset_after_retract'}
for _heater in _HEATERS:
    _INTS.update({
        f'{_heater}_heater_enable_output': (1 if _heater == 'bed' else 2, 0, 4096),
        f'{_heater}_temperature_analog_output': (0, 0, 32),
        f'{_heater}_temperature_ready_input': (1 if _heater == 'bed' else 2, 0, 4096),
    })
    _POLARITIES.update((f'{_heater}_heater_active_high', f'{_heater}_temperature_ready_active_high'))
_FILAMENT_SPEED = 30.0


def normalize_krl_settings(values):
    if not isinstance(values, dict):
        raise ValueError('KUKA 设置须为 JSON 对象。')
    defaults = {key: value[0] for key, value in {**_INTS, **_NUMBERS}.items()}
    defaults.update(dict.fromkeys(_POLARITIES, True))
    defaults.update(dict.fromkeys(_BOOLEANS, True))
    defaults['extruder_mode'] = 'position'
    defaults['fan_mode'] = 'digital'
    if values.keys() - defaults.keys():
        raise ValueError('KUKA 设置含有未知项目。')
    settings = {**defaults, **values}
    for key, (_, low, high) in {**_INTS, **_NUMBERS}.items():
        value = settings[key]
        expected = (int,) if key in _INTS else (int, float)
        if type(value) not in expected or not low <= value <= high:
            raise ValueError(f'KUKA 参数 {key} 须在 {low:g} 到 {high:g} 之间。')
    for key in _POLARITIES:
        if type(settings[key]) is not bool:
            raise ValueError(f'KUKA 参数 {key} 须为布尔值。')
    for key in _BOOLEANS:
        if type(settings[key]) is not bool:
            raise ValueError(f'KUKA 参数 {key} 须为布尔值。')
    if settings['extruder_mode'] not in _EXTRUDER_MODES:
        raise ValueError('KUKA 参数 extruder_mode 的输出类型无效。')
    if settings['fan_mode'] not in _FAN_MODES:
        raise ValueError('KUKA 参数 fan_mode 的输出类型无效。')

    digital, analog = [], []
    for device, name in (('extruder', '挤出设备'), ('fan', '模型冷却风扇')):
        mode = settings[f'{device}_mode']
        if mode == 'off':
            continue
        switch = settings[f'{device}_digital_output']
        channel = settings[f'{device}_analog_output']
        if mode in ('digital', 'position') and not switch:
            raise ValueError(f'请为{name}设置数字输出口。')
        if mode in ('analog', 'position') and not channel:
            raise ValueError(f'请为{name}设置模拟输出口。')
        if mode in ('analog', 'position'):
            analog.append(channel)
        if switch and mode != 'off':
            digital.append(switch)
    trigger = settings['extruder_trigger_output']
    if settings['extruder_mode'] == 'position' and trigger:
        digital.append(trigger)
    for key in ('panel_green_light_output', 'safety_relay_output'):
        channel = settings[key]
        if channel:
            digital.append(channel)

    for heater, name in (('nozzle', '喷嘴加热'), ('bed', '平台加热')):
        switch = settings[f'{heater}_heater_enable_output']
        setpoint = settings[f'{heater}_temperature_analog_output']
        ready = settings[f'{heater}_temperature_ready_input']
        if not (switch or setpoint or ready):
            continue
        if setpoint and not ready:
            raise ValueError(f'请为{name}设置温度就绪输入。')
        if setpoint:
            analog.append(setpoint)
        if switch:
            digital.append(switch)
    if len(digital) != len(set(digital)) or len(analog) != len(set(analog)):
        raise ValueError('多个设备占用了同一个 KUKA 输出口。')
    return settings


def _number(value, digits=6):
    return f'{0.0 if abs(value) < .5 * 10 ** -digits else value:.{digits}f}'


def _compact_number(value, digits=6):
    return _number(value, digits).rstrip('0').rstrip('.')


def _bool(value):
    return 'TRUE' if value else 'FALSE'


def _motion_point(path, index):
    start = index * 3
    point = tuple(path['points'][start:start + 3])
    normals = path.get('surface_normals')
    normal = tuple(normals[start:start + 3]) if normals else (0.0, 0.0, 1.0)
    return point, normal


def _advance_tool_rotation(rotation_state, normal, z_world_weight):
    base_rotation = tcp_rotation(normal, z_world_weight)
    if rotation_state[0] is None:
        rotation_state[0] = base_rotation
    else:
        rotation_state[0] = continue_tcp_rotation(
            rotation_state[0],
            base_rotation,
        )
    return rotation_state[0]


def _lin(target, origin, rotation):
    position, _ = target
    roll, pitch, yaw = matrix_to_rpy_deg(rotation)
    xyzabc = (*[value - shift for value, shift in zip(position, origin)], yaw, pitch, roll)
    return 'LIN {' + ', '.join(
        f'{axis} {_number(value, 5)}'
        for axis, value in zip('XYZABC', xyzabc)
    ) + '} C_DIS'


def _frame_literal(xyzabc):
    return '{FRAME: ' + ', '.join(
        f'{axis} {_number(value, 3)}'
        for axis, value in zip('XYZABC', xyzabc)
    ) + '}'


def _heater_start_lines(settings):
    for heater in _HEATERS:
        channel = settings[f'{heater}_heater_enable_output']
        if channel:
            active = settings[f'{heater}_heater_active_high']
            yield f'$OUT[{channel}] = {_bool(active)}'


def _heater_startup_wait(settings):
    expressions = []
    for heater in _HEATERS:
        if settings[f'{heater}_temperature_analog_output']:
            continue
        channel = settings[f'{heater}_temperature_ready_input']
        if not channel:
            continue
        active = settings[f'{heater}_temperature_ready_active_high']
        expressions.append(f'$IN[{channel}] == {_bool(active)}')
    if expressions:
        yield f'WAIT FOR {" AND ".join(expressions)}'


def _position_mode(settings):
    return settings['extruder_mode'] == 'position'


def _trigger_lines(settings):
    if not _position_mode(settings):
        return ()
    channel = settings['extruder_trigger_output']
    if not channel:
        return ()
    pulse = _compact_number(settings['extruder_trigger_pulse_s'], 3)
    return (
        f'TRIGGER WHEN PATH = -3.0 DELAY =-3 DO PULSE('
        f'$OUT[{channel}], TRUE, {pulse})',
    )


def _temperature_ready(heater, settings):
    channel = settings[f'{heater}_temperature_ready_input']
    return f'$IN[{channel}] == {_bool(settings[f"{heater}_temperature_ready_active_high"])}'


def _temperature_lines(previous, target, settings):
    for heater in _HEATERS:
        channel = settings[f'{heater}_temperature_analog_output']
        if not channel or previous.get(heater) == target[heater]:
            continue
        value = target[heater] / settings[f'{heater}_temperature_full_scale_c']
        yield f'$ANOUT[{channel}] = {_number(value)}'
        enable = settings[f'{heater}_heater_enable_output']
        if enable:
            active = settings[f'{heater}_heater_active_high']
            yield f'$OUT[{enable}] = {_bool(active if value else not active)}'
        previous[heater] = target[heater]
        if value:
            yield f'WAIT FOR {_temperature_ready(heater, settings)}'


def _device_switch(device, enable, settings):
    channel = settings[f'{device}_digital_output']
    if channel and settings[f'{device}_mode'] != 'off':
        yield f'$OUT[{channel}] = {_bool(enable == settings[f"{device}_active_high"])}'


def _fan_lines(layer_number, settings):
    mode = settings['fan_mode']
    speed = settings['fan_speed_pct'] / 100.0 if layer_number >= settings['fan_start_layer'] else 0.0
    if mode == 'analog':
        yield f'$ANOUT[{settings["fan_analog_output"]}] = {_number(speed)}'
    if mode != 'off':
        yield from _device_switch('fan', bool(speed), settings)


def _extruder_start_lines(settings):
    if not _position_mode(settings):
        return
    yield from _device_switch('extruder', True, settings)
    for output_key, polarity_key in (
        ('panel_green_light_output', 'panel_green_light_active_high'),
        ('safety_relay_output', 'safety_relay_active_high'),
    ):
        channel = settings[output_key]
        if not channel:
            continue
        yield f'$OUT[{channel}] = {_bool(settings[polarity_key])}'
    if settings['fan_start_layer'] <= 1:
        yield from _fan_lines(1, settings)
    yield f'$ANOUT[{settings["extruder_analog_output"]}] = 0.0'


def _outputs_off(settings, *, include_fans=True):
    yield from _device_switch('extruder', False, settings)
    if settings['extruder_mode'] in ('analog', 'position'):
        yield f'$ANOUT[{settings["extruder_analog_output"]}] = 0.0'
    if include_fans:
        yield from _fan_lines(0, settings)
    for heater in _HEATERS:
        enable = settings[f'{heater}_heater_enable_output']
        channel = settings[f'{heater}_temperature_analog_output']
        if enable:
            yield f'$OUT[{enable}] = {_bool(not settings[f"{heater}_heater_active_high"])}'
        if channel:
            yield f'$ANOUT[{channel}] = 0.0'


def _position_outputs_off(settings):
    """Match the tested linear print-head shutdown sequence."""
    yield f'$ANOUT[{settings["extruder_analog_output"]}] = 0.0'
    for heater in _HEATERS:
        enable = settings[f'{heater}_heater_enable_output']
        channel = settings[f'{heater}_temperature_analog_output']
        if enable:
            active = settings[f'{heater}_heater_active_high']
            yield f'$OUT[{enable}] = {_bool(not active)}'
        if channel:
            yield f'$ANOUT[{channel}] = 0.0'
    yield from _device_switch('extruder', False, settings)
    yield from _fan_lines(0, settings)


def _permit_guard(settings):
    channel = settings['permit_input']
    if channel:
        yield f'IF $IN[{channel}] <> {_bool(settings["permit_active_high"])} THEN'
        yield from (f'  {line}' for line in _outputs_off(settings))
        yield '  SLC_CONTINUE = FALSE'
        yield '  HALT'
        yield '  RETURN'
        yield 'ENDIF'


def _moving_segments(path):
    count = len(path['points']) // 3
    length = count if path['closed'] else count - 1
    for segment in range(length):
        start = _motion_point(path, segment)
        end = _motion_point(path, (segment + 1) % count)
        amount = path['segment_filament_mm'][segment]
        yield start, end, amount


def validate_krl_layer(layer, settings):
    """Check process-rate mappings before a streamed response is started."""
    if settings['extruder_mode'] != 'analog':
        return
    full_scale = settings['extruder_full_scale_mm_s']
    for path in layer['paths']:
        if path['line_width_mm'] <= 0:
            continue
        for start, end, amount in _moving_segments(path):
            distance = math.dist(start[0], end[0])
            if amount and (distance == 0 or amount * path['speed_mm_s'] > full_scale * distance + 1e-9):
                raise ValueError(f'第 {layer["layer"]} 层的挤出速度超过已设模拟输出满量程。')


def _stationary_lines(path, settings, extruder_state):
    amount = path['segment_filament_mm'][0]
    yield f'; {path["role"]}: E {_number(amount)} mm'
    if not amount:
        return
    if _position_mode(settings):
        channel = settings['extruder_analog_output']
        position = extruder_state['position'] + float(amount)
        extruder_state['position'] = position
        yield f'$VEL.CP = {_number(settings["retract_speed_mm_s"] / 1000.0, 5)}'
        yield f'$ANOUT[{channel}] = {_number(position, 5)}'
        if amount < 0 and settings['extruder_reset_after_retract']:
            yield f'$ANOUT[{channel}] = 0.0'
            extruder_state['position'] = 0.0
        return
    if settings['extruder_mode'] == 'analog':
        full_scale = settings['extruder_full_scale_mm_s']
        speed = min(full_scale, _FILAMENT_SPEED)
        level = math.copysign(speed / full_scale, amount)
        channel = settings['extruder_analog_output']
        yield from _device_switch('extruder', True, settings)
        yield f'$ANOUT[{channel}] = {_number(level)}'
        yield f'WAIT SEC {_number(abs(amount) / speed)}'
        yield f'$ANOUT[{channel}] = 0.0'
        yield from _device_switch('extruder', False, settings)


def _movement_speed_m_s(path, start, end, settings):
    speed_mm_s = float(path['speed_mm_s'])
    if path['line_width_mm'] <= 0 and path.get('role') == 'travel':
        horizontal = math.hypot(end[0][0] - start[0][0], end[0][1] - start[0][1])
        vertical = abs(end[0][2] - start[0][2])
        if horizontal <= 1e-4 and vertical > 1e-4:
            speed_mm_s = float(settings['z_action_speed_mm_s'])
    return speed_mm_s / 1000.0


def _speed_lines(extruder_state, speed_m_s):
    if extruder_state.get('speed_m_s') == speed_m_s:
        return
    extruder_state['speed_m_s'] = speed_m_s
    yield f'$VEL.CP = {_number(speed_m_s, 5)}'


def _move_lines(
    path,
    segments,
    origin,
    settings,
    rotation_state,
    extruder_state,
):
    depositing = path['line_width_mm'] > 0
    mode = settings['extruder_mode'] if depositing else 'off'
    position_mode = _position_mode(settings) and depositing
    channel = settings['extruder_analog_output']
    enabled = False
    coefficient = None
    for start, end, amount in segments:
        speed = _movement_speed_m_s(path, start, end, settings)
        yield from _speed_lines(extruder_state, speed)
        if position_mode:
            if amount:
                extruder_state['position'] += float(amount)
                yield (
                    f'$ANOUT[{channel}] = '
                    f'{_number(extruder_state["position"], 5)}'
                )
            rotation = _advance_tool_rotation(
                rotation_state,
                end[1],
                settings['tcp_z_world_weight'],
            )
            yield from _trigger_lines(settings)
            yield _lin(end, origin, rotation)
            yield 'CONTINUE'
            continue
        if mode != 'off' and bool(amount) != enabled:
            enabled = bool(amount)
            yield from _device_switch('extruder', enabled, settings)
        if mode == 'analog':
            distance = math.dist(start[0], end[0])
            factor = _number(1000.0 * amount / (distance * settings['extruder_full_scale_mm_s'])) if amount else None
            if coefficient != factor:
                if coefficient is not None:
                    yield 'ANOUT OFF SLC_E'
                coefficient = factor
                if factor is not None:
                    yield f'ANOUT ON SLC_E = {factor} * $VEL_ACT MINIMUM = 0.0 MAXIMUM = 1.0'
                else:
                    yield 'SLC_E = 0.0'
        rotation = _advance_tool_rotation(
            rotation_state,
            end[1],
            settings['tcp_z_world_weight'],
        )
        yield from _trigger_lines(settings)
        yield _lin(end, origin, rotation) + (
            f' ; E {_number(amount)} mm' if depositing else '')
        yield 'CONTINUE'
    if coefficient is not None:
        yield 'ANOUT OFF SLC_E'
        yield 'SLC_E = 0.0'
    if enabled:
        yield from _device_switch('extruder', False, settings)


def _indented(lines):
    return tuple(f'  {line}' for line in lines)


def build_krl_sections(metadata, layers, settings, module_name):
    """Build the main prologue and blocks that may run in subprograms."""
    if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]{0,23}', module_name):
        raise ValueError('KRL 模块名须以英文字母开头，最多 24 个字母、数字或下划线。')
    commands = metadata['commands']
    bounds = commands['build_volume']
    low, high = bounds['min_mm'], bounds['max_mm']
    origin = ((low[0] + high[0]) / 2.0, (low[1] + high[1]) / 2.0, low[2])
    temperatures = commands['temperatures_c']
    for heater in _HEATERS:
        if settings[f'{heater}_temperature_analog_output'] and any(
                x[heater] > settings[f'{heater}_temperature_full_scale_c'] for x in temperatures.values()):
            raise ValueError('打印温度超过设定的模拟输出温度满量程。')

    layers = iter(layers)
    first_layer = next((layer for layer in layers if layer['paths']), None)
    if first_layer is None:
        raise ValueError('当前结果没有可以导出的 KUKA 路径。')
    start, normal = _motion_point(first_layer['paths'][0], 0)
    approach = (start[0], start[1], start[2] + settings['approach_height_mm'])
    if approach[2] > high[2] + 1e-6:
        raise ValueError('KUKA 进场高度超出已设置的打印空间。')
    start_targets = [{'position_mm': position, 'normal': normal} for position in (approach, start)]
    results = solve_path_poses(
        start_targets, origin, z_world_weight=settings['tcp_z_world_weight'])['poses']
    if not all(result['reachable'] for result in results):
        raise ValueError('KUKA 无法到达首个路径点或其进场位姿，请核对平台位置与进场高度。')
    angles = results[0]['pose']['joints_deg']
    first_axes = ', '.join(f'A{axis} {_number(value, 5)}' for axis, value in enumerate(angles, start=1))
    tools = robot_model_payload()
    header = [
        '&ACCESS RVO',
        '&REL 1',
        f'DEF {module_name}()',
        '  EXT BAS (BAS_COMMAND :IN,REAL :IN)',
    ]
    if settings['permit_input']:
        header.append('  DECL BOOL SLC_CONTINUE')
    if settings['extruder_mode'] == 'analog':
        header.append(f'  SIGNAL SLC_E $ANOUT[{settings["extruder_analog_output"]}]')
    header.extend(_indented((
        '; KUKA KSS 8.x. Coordinates are mm/deg, CP speed is m/s.',
        '; First PTP is the calculated approach. Verify its route from cell entry.',
        f'; Program selects BASE_DATA[{settings["base_index"]}].',
        f'; Expected taught BASE XYZABC {tools["platform_xyzabc_mm_deg"]}',
        '; $TOOL is written explicitly from the current simulation TCP.',
        f'; TCP Z world +Z weight {_number(settings["tcp_z_world_weight"], 4)}',
        '; TCP Z is linearly blended from the normal-defined frame to world +Z.',
        '; At weight 1, TCP local Z equals world +Z exactly.',
        '; Heater and ready feedback IO are configurable in KUKA settings.',
    )))
    if _position_mode(settings):
        header.append(
            '  ; Position pulse mode follows the RoboDK linear print-head reference.'
        )
        trigger_note = (
            f', trigger OUT[{settings["extruder_trigger_output"]}]'
            if settings['extruder_trigger_output']
            else ''
        )
        header.append(
            '  ; Extruder position ANOUT'
            f'[{settings["extruder_analog_output"]}]'
            f'{trigger_note}, enable OUT'
            f'[{settings["extruder_digital_output"]}].'
        )
        header.append(
            '  ; Machine outputs: bed heat OUT'
            f'[{settings["bed_heater_enable_output"]}], nozzle heat OUT'
            f'[{settings["nozzle_heater_enable_output"]}], fan OUT'
            f'[{settings["fan_digital_output"]}], green lamp OUT'
            f'[{settings["panel_green_light_output"]}], safety relay OUT'
            f'[{settings["safety_relay_output"]}].'
        )
    elif settings['extruder_mode'] != 'analog':
        header.append('  ; E comments report dose. Stationary prime/retract uses signed analog mode.')
    else:
        header.append('  ; Analog metering uses $VEL_ACT in m/s with the default $VEL_FLT_OFF=TRUE.')
    header.extend(_indented((
        'BAS (#INITMOV,0)',
        f'BAS (#VEL_PTP,{_number(settings["approach_ptp_speed_pct"], 3)})',
        'BAS (#ACC_PTP,20)',
        '$VEL.CP=0.2',
        f'BAS (#TOOL,{settings["tool_index"]})',
        f'BAS (#BASE,{settings["base_index"]})',
        '$ADVANCE = 5',
        '$APO.CPTP = 1.000',
        '$APO.CDIS = 1.000',
        f'$BASE = BASE_DATA[{settings["base_index"]}]',
        f'$TOOL = {_frame_literal(tools["tool_xyzabc_mm_deg"])}',
        *_heater_start_lines(settings),
        '$IPO_MODE = #BASE', '$ORI_TYPE = #VAR',
        *_permit_guard(settings),
    )))
    header.extend(_indented((
        f'PTP {{{first_axes}}} C_PTP',
        *_heater_startup_wait(settings),
        '$TIMER[1]=0',
        '$TIMER_STOP[1]=FALSE',
        *_extruder_start_lines(settings),
    )))
    approach_speed = metadata['toolpath_settings']['travel_speed_mm_s']
    blocks = _motion_blocks(chain((first_layer,), layers), origin, temperatures, (approach, normal),
                            approach_speed, settings)
    footer = [
        *_indented(
            _position_outputs_off(settings)
            if _position_mode(settings)
            else _outputs_off(settings)
        ),
        'END',
    ]
    return header, blocks, footer


def _motion_blocks(layers, origin, temperatures, current, approach_speed, settings):
    previous_temperature = {}
    fan_on = _position_mode(settings) and settings['fan_start_layer'] <= 1
    rotation_state = [tcp_rotation(
        current[1],
        settings['tcp_z_world_weight'],
    )]
    extruder_state = {
        'position': 0.0,
        'speed_m_s': None,
    }
    for layer in layers:
        yield (f'  ; layer {layer["layer"]}',)
        target_temperature = layer.get('temperatures_c', temperatures['first_layer' if layer['layer'] == 1 else 'other_layers'])
        turn_on = layer['layer'] >= settings['fan_start_layer']
        if turn_on != fan_on:
            yield _indented(_fan_lines(layer['layer'], settings))
            fan_on = turn_on
        for index, path in enumerate(layer['paths']):
            if not path['points']:
                continue
            start_lines = list(_permit_guard(settings))
            if path['line_width_mm'] > 0 or path['role'] == 'prime':
                heat_reference = path
                if path['role'] == 'prime' and index + 1 < len(layer['paths']):
                    heat_reference = layer['paths'][index + 1]
                default = temperatures['first_layer'] if heat_reference['role'] == 'flow_calibration' else target_temperature
                target = heat_reference.get('temperatures_c', default)
                start_lines.extend(_temperature_lines(previous_temperature, target, settings))
            target = _motion_point(path, 0)
            if current != target:
                horizontal = math.hypot(
                    target[0][0] - current[0][0],
                    target[0][1] - current[0][1],
                )
                vertical = abs(target[0][2] - current[0][2])
                transition_speed = (
                    settings['z_action_speed_mm_s']
                    if horizontal <= 1e-4 and vertical > 1e-4
                    else approach_speed
                ) / 1000.0
                rotation = _advance_tool_rotation(
                    rotation_state,
                    target[1],
                    settings['tcp_z_world_weight'],
                )
                start_lines.extend(_speed_lines(extruder_state, transition_speed))
                start_lines.extend(_trigger_lines(settings))
                start_lines.extend((
                    _lin(target, origin, rotation),
                    'CONTINUE',
                ))
            if path['role'] in ('prime', 'retract'):
                yield _indented(chain(
                    start_lines,
                    _stationary_lines(path, settings, extruder_state),
                ))
                current = target
            else:
                start_lines.append(f'; path {path["role"]}')
                segments = _moving_segments(path)
                block = tuple(islice(segments, 400))
                if block:
                    yield _indented(chain(
                        start_lines,
                        _move_lines(
                            path,
                            block,
                            origin,
                            settings,
                            rotation_state,
                            extruder_state,
                        ),
                    ))
                while block:
                    block = tuple(islice(segments, 400))
                    if block:
                        yield _indented(_move_lines(
                            path,
                            block,
                            origin,
                            settings,
                            rotation_state,
                            extruder_state,
                        ))
                current = target if path['closed'] else _motion_point(path, len(path['points']) // 3 - 1)
