"""Plan the optional manual flow check before the first model toolpath."""

import math

import numpy as np

if __package__:
    from .toolpath_extrusion import assign_extrusion, filament_cross_section
else:
    from toolpath_extrusion import assign_extrusion, filament_cross_section


_LANE_SPACING_MM = 0.4
_BOUNDS_TOLERANCE_MM = 1e-8
_UP = [0.0, 0.0, 1.0]


def _inside_bed(points, bed_low, bed_high):
    return bool(
        np.all(points >= bed_low - _BOUNDS_TOLERANCE_MM)
        and np.all(points <= bed_high + _BOUNDS_TOLERANCE_MM)
    )


def _calibration_lanes(settings, bed_low, bed_high):
    start_local = np.array([
        settings['flow_calibration_start_x_mm'],
        settings['flow_calibration_start_y_mm'],
    ])
    end_local = np.array([
        settings['flow_calibration_end_x_mm'],
        settings['flow_calibration_end_y_mm'],
    ])
    direction_xy = end_local - start_local
    direction_length = float(np.linalg.norm(direction_xy))
    if not math.isfinite(direction_length) or direction_length <= _BOUNDS_TOLERANCE_MM:
        return None, '流量校准线起点和终点重合，已跳过校准线。'
    direction = direction_xy / direction_length

    z = bed_low[2] + settings['first_layer_height_mm']
    if not math.isfinite(z) or z <= bed_low[2]:
        return None, '首层高度无效，已跳过打印前预挤出。'
    if z > bed_high[2] + _BOUNDS_TOLERANCE_MM:
        return None, '平台高度不足以完成流量校准线，已跳过预挤出。'

    start_xy = bed_low[:2] + start_local
    end_xy = bed_low[:2] + end_local
    first = np.array([
        [start_xy[0], start_xy[1], z],
        [end_xy[0], end_xy[1], z],
    ])
    if not _inside_bed(first, bed_low, bed_high):
        return None, '流量校准线超出打印平台范围，已跳过预挤出。'

    bed_center = (bed_low[:2] + bed_high[:2]) * 0.5
    offset = np.array([-direction[1], direction[0]]) * _LANE_SPACING_MM
    candidates = [offset, -offset]
    candidates.sort(key=lambda offset: -float(offset @ (bed_center - start_xy)))
    second = None
    for offset in candidates:
        candidate = first[::-1].copy()
        candidate[:, :2] += offset
        if _inside_bed(candidate, bed_low, bed_high):
            second = candidate
            break
    if second is None:
        return None, '平台边缘没有足够空间放置第二条流量校准线，已跳过预挤出。'
    return (first, second), None


def _lifted_travel(departure, arrival, lift_z, ceiling, layer, normal):
    trip = np.array([departure, [*departure[:2], lift_z], [*arrival[:2], lift_z], arrival])
    segments = len(trip) - 1
    return {
        'role': 'travel', 'closed': False, 'points': trip.ravel().tolist(),
        'line_width_mm': 0.0, 'length_mm': sum(math.dist(a, b) for a, b in zip(trip, trip[1:])),
        'from_layer': layer, 'travel_mode': 'lifted', 'lift_ceiling_mm': float(ceiling),
        'segment_volume_mm3': [0.0] * segments, 'segment_filament_mm': [0.0] * segments,
        'segment_collision': [False] * segments,
        'surface_normals': [*_UP, *_UP, *normal, *normal],
        'node_collision': [False] * len(trip),
    }


def plan_flow_calibration(settings, build_bounds, model_bounds, first_path, layer_number):
    """Return two configured test strokes and their lifted transfers in CAD coordinates."""
    if not settings['flow_calibration_enabled'] or first_path is None:
        return [], None
    if build_bounds is None or model_bounds is None:
        return [], '无法确定模型和平台范围，已跳过打印前流量校准线。'

    bed_low, bed_high = np.asarray(build_bounds, dtype=float)
    model_low, model_high = np.asarray(model_bounds, dtype=float)
    arrival = np.asarray(first_path['points'][:3], dtype=float)
    if not _inside_bed(arrival, bed_low, bed_high) or np.any(model_low < bed_low - _BOUNDS_TOLERANCE_MM) or np.any(
            model_high > bed_high + _BOUNDS_TOLERANCE_MM):
        return [], '模型或首条打印路径超出平台范围，已跳过打印前流量校准线。'

    lanes, warning = _calibration_lanes(settings, bed_low, bed_high)
    if lanes is None:
        return [], warning
    first, second = lanes
    z = float(first[0, 2])
    width = settings['line_width_mm']
    height = settings['first_layer_height_mm']

    filament_area = filament_cross_section(settings['filament_diameter_mm'])
    lines = [{
        'role': 'flow_calibration', 'closed': False, 'points': points.ravel().tolist(),
        'line_width_mm': width, 'length_mm': math.dist(*points), 'node_collision': [False, False],
    } for points in lanes]
    _, unresolved, _ = assign_extrusion(list(zip(lines, lanes)), None, None, height, filament_area,
                                        height, first_layer=True)
    if unresolved:
        return [], '无法计算流量校准线的送丝量，已跳过打印前预挤出。'

    arrival_normal = (first_path.get('surface_normals') or _UP)[:3]
    if not any(arrival_normal):
        arrival_normal = _UP
    connector_z = min(z + settings['travel_clearance_mm'], bed_high[2])
    transfer_z = min(max(z, arrival[2]) + settings['travel_clearance_mm'], bed_high[2])
    connector = _lifted_travel(first[-1], second[0], connector_z, bed_high[2], layer_number, _UP)
    transfer = _lifted_travel(second[-1], arrival, transfer_z, bed_high[2], layer_number,
                              arrival_normal)
    return [lines[0], connector, lines[1], transfer], None
