"""Batch deposition calculations for sampled 3D paths."""

import math

import numpy as np


UNKNOWN, INTERSECTION, PREVIOUS, FIRST_LAYER, DEFAULT_SPACING = range(5)
_ROUND_END_FACTOR = 1 - np.pi / 4


def filament_cross_section(diameter_mm):
    radius = diameter_mm / 2
    area = math.pi * radius * radius
    if not math.isfinite(area) or area <= 0:
        raise ValueError('耗材直径超出可计算范围。')
    return area


def sample_path(points, segments, closed, step_mm):
    """Keep corners and sample long segments at most one line width apart."""
    counts = np.maximum(1, np.ceil(segments / step_mm))
    count = counts.sum() + int(not closed)
    if not np.isfinite(count) or count >= np.iinfo(np.intp).max:
        raise OverflowError('路径采样尺寸超出数组索引范围。')
    if count == len(points):
        return points

    counts = counts.astype(np.intp)
    offsets = np.cumsum(counts) - counts
    ends = np.roll(points, -1, axis=0)[:len(segments)]
    source = np.repeat(np.arange(len(segments)), counts)
    fraction = (np.arange(len(source)) - offsets[source]) / counts[source]
    sampled = points[source] + fraction[:, None] * (ends - points[:len(segments)])[source]
    return sampled if closed else np.vstack((sampled, points[-1:]))


def extrusion_metadata():
    return {
        'layer_thickness_source_codes': {
            'unresolved': UNKNOWN, 'adjacent_surface_intersection': INTERSECTION,
            # Keep the source code used in older path exports.
            'previous_on_path': PREVIOUS, 'first_layer_setting': FIRST_LAYER,
            'slice_spacing_fallback': DEFAULT_SPACING,
        },
        'sample_spacing_max_line_widths': 1,
        'segment_order': 'point_i_to_point_i_plus_1_with_closing_segment_last',
        'cross_section': 'rounded_rectangle_up_to_line_width_else_ellipse',
        'surface_normals': 'merged_vertex_smooth_xyz_per_point_for_nonhorizontal_paths',
    }


def temperature_profile(settings):
    return {
        'first_layer': {'nozzle': settings['first_layer_nozzle_temperature_c'],
                        'bed': settings['first_layer_bed_temperature_c']},
        'other_layers': {'nozzle': settings['nozzle_temperature_c'],
                         'bed': settings['bed_temperature_c']},
    }


def estimate_print_time(stats, settings):
    """Estimate motion at the configured feed rates, in seconds."""
    lengths = stats['length_mm_by_role']
    travel = lengths.get('travel', 0.0)
    calibration = lengths.get('flow_calibration', 0.0)
    first = stats['first_speed_deposition_mm']
    remaining = max(0.0, sum(lengths.values()) - travel - first)
    first_model = max(0.0, first - calibration)
    seconds = (first_model / settings['first_layer_speed_mm_s']
               + calibration / settings['flow_calibration_speed_mm_s']
               + remaining / settings['print_speed_mm_s']
               + travel / settings['travel_speed_mm_s']
               + stats['filament_move_count'] * (settings['retraction_length_mm'] / 30))
    if not math.isfinite(seconds):
        raise ValueError('预计时间超出可计算范围，请核对打印与空驶速度。')
    return seconds


def apply_print_settings(layer, settings, filament_area=None):
    """Attach feed rates and targets, and scale nominal deposition when requested."""
    first_layer = layer['layer'] == 1
    temperatures = temperature_profile(settings)
    layer['temperatures_c'] = temperatures['first_layer' if first_layer else 'other_layers']
    for path in layer['paths']:
        role = path['role']
        if role == 'travel':
            path['speed_mm_s'] = settings['travel_speed_mm_s']
        elif path['line_width_mm'] > 0:
            if role == 'flow_calibration':
                path['speed_mm_s'] = settings['flow_calibration_speed_mm_s']
                path['temperatures_c'] = temperatures['first_layer']
            else:
                path['speed_mm_s'] = settings[
                    'first_layer_speed_mm_s' if first_layer else 'print_speed_mm_s'
                ]
            if filament_area is not None:
                multiplier = (
                    settings['flow_calibration_extrusion_multiplier']
                    if role == 'flow_calibration'
                    else settings['extrusion_multiplier']
                )
                volumes = path['segment_volume_mm3']
                if multiplier != 1:
                    volumes = [None if value is None else value * multiplier for value in volumes]
                    path['segment_volume_mm3'] = volumes
                path['segment_filament_mm'] = [None if value is None else value / filament_area for value in volumes]
    return layer


def assign_extrusion(records, geometry, previous, first_height, filament_area, fallback_height, *, first_layer):
    """Calculate all point thicknesses and segment extrusion for one layer.

    Records contain the final path order. The previous surface index is shared
    across all rays in the layer. Unmeasured points use the slice spacing.
    """
    if not records:
        return 0.0, 0, 0

    paths, polylines = zip(*records)
    counts = np.array([len(points) for points in polylines], dtype=np.intp)
    ends = np.cumsum(counts)
    starts = ends - counts
    closed = np.array([path['closed'] for path in paths])
    widths = np.array([path['line_width_mm'] for path in paths])
    points = np.concatenate(polylines)
    path = np.repeat(np.arange(len(counts)), counts)
    point = np.arange(len(points))
    terminal = point == ends[path] - 1
    successors = np.where(terminal, np.where(closed[path], starts[path], point), point + 1)
    lengths = np.linalg.norm(points[successors] - points, axis=1)
    thickness = np.full(len(points), first_height if first_layer else fallback_height, dtype=float)
    source = np.full(len(points), FIRST_LAYER if first_layer else DEFAULT_SPACING, dtype=np.uint8)
    normals = geometry.normals_at(points) if geometry is not None else None
    if not first_layer and normals is not None and previous is not None:
        valid = np.any(normals, axis=1)
        faces, distances = previous.hits(points[valid], -normals[valid])
        matched = faces >= 0
        hit = np.flatnonzero(valid)[matched]
        thickness[hit] = distances[matched]
        source[hit] = INTERSECTION

        if hit.size and not geometry.horizontal and not valid.all():
            # Preserve the tool pose when the current surface normal is missing.
            missing = np.flatnonzero(~valid)
            before = np.searchsorted(hit, missing)
            has_previous = before > 0
            missing = missing[has_previous]
            preceding_hit = hit[before[has_previous] - 1]
            same_path = preceding_hit >= starts[path[missing]]
            normals[missing[same_path]] = normals[preceding_hit[same_path]]

    active = ~terminal | closed[path]
    a, b = point[active], successors[active]
    width = widths[path]
    tall = thickness > width
    area = np.empty_like(thickness)
    area[tall] = (np.pi / 4 * width[tall]) * thickness[tall]
    area[~tall] = thickness[~tall] * (width[~tall] - _ROUND_END_FACTOR * thickness[~tall])
    volume = lengths[a] * (area[a] / 2 + area[b] / 2)
    filament = volume / filament_area
    resolved = (area[a] > 0) & (area[b] > 0) & np.isfinite(volume) & np.isfinite(filament)
    thick = (thickness[a] > width[a] + 1e-8) | (thickness[b] > width[b] + 1e-8)

    splits = np.cumsum(counts - ~closed)[:-1]
    point_fields = (np.split(np.where(np.isfinite(thickness), thickness, None), ends[:-1]),
                    np.split(source, ends[:-1]))
    segment_fields = (np.split(np.where(resolved, volume, None), splits),
                      np.split(np.where(resolved, filament, None), splits))
    for record, h, status, dv, de in zip(paths, *point_fields, *segment_fields):
        record.update(layer_thickness_mm=h.tolist(), layer_thickness_source=status.tolist(),
                      segment_volume_mm3=dv.tolist(), segment_filament_mm=de.tolist())
    if normals is not None and not geometry.horizontal:
        for record, normal in zip(paths, np.split(np.round(normals, 6), ends[:-1])):
            record['surface_normals'] = normal.ravel().tolist()

    return (float(volume[resolved].sum()), int(np.count_nonzero(~resolved)),
            int(np.count_nonzero(thick)))
