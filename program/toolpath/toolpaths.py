"""Plan preview toolpaths on existing nonplanar slice geometry."""

from contextlib import closing
import math

import numpy as np

if __package__:
    from .flow_calibration import plan_flow_calibration
    from slicing.mesh_geometry import CAD_COORDINATE_SYSTEM
    from robot.nozzle_clearance import (
        NOZZLE_MIN_CLEARANCE_ANGLE_DEG, NOZZLE_PROFILE, check_nozzle_nodes,
        max_surface_tilt_deg,
    )
    from .toolpath_extrusion import (
        apply_print_settings, assign_extrusion, estimate_print_time, extrusion_metadata, filament_cross_section,
        sample_path, temperature_profile,
    )
    from .travel_clearance import TravelClearance
else:
    from flow_calibration import plan_flow_calibration
    from slicing.mesh_geometry import CAD_COORDINATE_SYSTEM
    from robot.nozzle_clearance import (
        NOZZLE_MIN_CLEARANCE_ANGLE_DEG, NOZZLE_PROFILE, check_nozzle_nodes,
        max_surface_tilt_deg,
    )
    from toolpath_extrusion import (
        apply_print_settings, assign_extrusion, estimate_print_time, extrusion_metadata, filament_cross_section,
        sample_path, temperature_profile,
    )
    from travel_clearance import TravelClearance


DEFAULT_SETTINGS = {
    'line_width_mm': 0.4,
    'first_layer_height_mm': 0.2,
    'filament_diameter_mm': 1.75,
    'retraction_length_mm': 0.8,
    'travel_clearance_mm': 0.3,
    'wall_count': 2,
    'top_solid_layers': 3,
    'bottom_solid_layers': 3,
    'infill_density_pct': 15.0,
    'infill_pattern': 'alternating',
    'infill_angle_deg': 45.0,
    'short_travel_max_mm': 1.0,
    'infill_wall_overlap_pct': 30.0,
    'cooling_fan_pct': 100.0,
    'first_layer_fan_enabled': False,
    # P1S 0.4 mm, its 0.20 mm Standard process, and Bambu PLA Basic on textured PEI.
    'first_layer_speed_mm_s': 50.0,
    'print_speed_mm_s': 200.0,
    'travel_speed_mm_s': 500.0,
    'bed_width_mm': 256.0,
    'bed_depth_mm': 256.0,
    'build_height_mm': 256.0,
    'first_layer_nozzle_temperature_c': 220.0,
    'nozzle_temperature_c': 220.0,
    'first_layer_bed_temperature_c': 55.0,
    'bed_temperature_c': 55.0,
    'extrusion_multiplier': 0.98,
    'flow_calibration_enabled': True,
    'flow_calibration_start_x_mm': 10.0,
    'flow_calibration_start_y_mm': 10.0,
    'flow_calibration_end_x_mm': 110.0,
    'flow_calibration_end_y_mm': 10.0,
    'flow_calibration_speed_mm_s': 50.0,
    'flow_calibration_extrusion_multiplier': 1.0,
}
_MAX_SKIN_FACES = 500_000
_DISTANCE_EPS_MM = 1e-8
_VERTEX_MERGE_TOLERANCE_MM = 1e-5


def _cross3(left, right):
    """Batch 3D cross product without NumPy's per-call axis overhead."""
    return np.stack((
        left[..., 1] * right[..., 2] - left[..., 2] * right[..., 1],
        left[..., 2] * right[..., 0] - left[..., 0] * right[..., 2],
        left[..., 0] * right[..., 1] - left[..., 1] * right[..., 0],
    ), axis=-1)


# These values change the deposited centerlines and therefore require a new
# geometry calculation. The remaining path settings are applied to cached
# layers as lightweight post-processing.
CORE_PATH_SETTING_KEYS = (
    'line_width_mm',
    'wall_count',
    'top_solid_layers',
    'bottom_solid_layers',
    'infill_density_pct',
    'infill_pattern',
    'infill_angle_deg',
    'short_travel_max_mm',
    'infill_wall_overlap_pct',
    'bed_width_mm',
    'bed_depth_mm',
    'build_height_mm',
    'flow_calibration_enabled',
    'flow_calibration_start_x_mm',
    'flow_calibration_start_y_mm',
    'flow_calibration_end_x_mm',
    'flow_calibration_end_y_mm',
)
SECONDARY_PATH_SETTING_KEYS = (
    'retraction_length_mm',
    'travel_clearance_mm',
    'filament_diameter_mm',
    'cooling_fan_pct',
    'first_layer_fan_enabled',
    'first_layer_speed_mm_s',
    'print_speed_mm_s',
    'travel_speed_mm_s',
    'first_layer_nozzle_temperature_c',
    'nozzle_temperature_c',
    'first_layer_bed_temperature_c',
    'bed_temperature_c',
    'extrusion_multiplier',
    'flow_calibration_speed_mm_s',
    'flow_calibration_extrusion_multiplier',
)
CANONICAL_SECONDARY_SETTINGS = {
    'retraction_length_mm': 0.0,
    'travel_clearance_mm': 0.3,
    'filament_diameter_mm': 1.75,
    'extrusion_multiplier': 1.0,
    'flow_calibration_extrusion_multiplier': 1.0,
}

_TEMPERATURE_LIMITS = {
    'first_layer_nozzle_temperature_c': 500,
    'nozzle_temperature_c': 500,
    'first_layer_bed_temperature_c': 200,
    'bed_temperature_c': 200,
}
_POSITIVE_SETTINGS = {
    'line_width_mm', 'first_layer_height_mm', 'filament_diameter_mm', 'travel_clearance_mm',
    'first_layer_speed_mm_s', 'print_speed_mm_s', 'travel_speed_mm_s',
    'bed_width_mm', 'bed_depth_mm', 'build_height_mm', 'extrusion_multiplier',
    'flow_calibration_speed_mm_s', 'flow_calibration_extrusion_multiplier',
}


def normalize_settings(values):
    if not isinstance(values, dict):
        raise ValueError('路径设置须为 JSON 对象。')
    if values.keys() - DEFAULT_SETTINGS.keys():
        raise ValueError('路径设置中包含未知参数。')
    settings = {**DEFAULT_SETTINGS, **values}
    inputs = (
        ('line_width_mm', '打印线宽'),
        ('first_layer_height_mm', '首层层厚'),
        ('filament_diameter_mm', '耗材直径'),
        ('retraction_length_mm', '回抽长度'),
        ('travel_clearance_mm', '空走净空'),
        ('infill_density_pct', '稀疏填充率'),
        ('infill_angle_deg', '填充角度'),
        ('wall_count', '墙数量'),
        ('top_solid_layers', '顶部实心层数'),
        ('bottom_solid_layers', '底部实心层数'),
        ('short_travel_max_mm', '短距离空走阈值'),
        ('infill_wall_overlap_pct', '填充与内墙重叠率'),
        ('cooling_fan_pct', '模型冷却风扇'),
        ('first_layer_speed_mm_s', '首层速度'),
        ('print_speed_mm_s', '打印速度'),
        ('travel_speed_mm_s', '空驶速度'),
        ('bed_width_mm', '平台宽度'),
        ('bed_depth_mm', '平台深度'),
        ('build_height_mm', '打印高度'),
        ('first_layer_nozzle_temperature_c', '首层喷嘴温度'),
        ('nozzle_temperature_c', '喷嘴温度'),
        ('first_layer_bed_temperature_c', '首层平台温度'),
        ('bed_temperature_c', '平台温度'),
        ('extrusion_multiplier', '挤出倍率'),
        ('flow_calibration_start_x_mm', '流量校准起点 X'),
        ('flow_calibration_start_y_mm', '流量校准起点 Y'),
        ('flow_calibration_end_x_mm', '流量校准终点 X'),
        ('flow_calibration_end_y_mm', '流量校准终点 Y'),
        ('flow_calibration_speed_mm_s', '流量校准速度'),
        ('flow_calibration_extrusion_multiplier', '流量校准挤出倍率'),
    )
    for key, label in inputs:
        value = settings[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f'{label}须为有限数值。')
        try:
            value = float(value)
        except OverflowError as error:
            raise ValueError(f'{label}须为有限数值。') from error
        if not math.isfinite(value):
            raise ValueError(f'{label}须为有限数值。')
        if key in _POSITIVE_SETTINGS and value <= 0:
            raise ValueError(f'{label}须大于 0。')
        if key in _TEMPERATURE_LIMITS and not 0 <= value <= _TEMPERATURE_LIMITS[key]:
            raise ValueError(f'{label}须在 0 到 {_TEMPERATURE_LIMITS[key]} °C 之间。')
        if key in ('extrusion_multiplier', 'flow_calibration_extrusion_multiplier') and value > 10:
            raise ValueError(f'{label}须小于或等于 10。')
        if key == 'retraction_length_mm' and value < 0:
            raise ValueError('回抽长度须为非负数。')
        if key == 'short_travel_max_mm' and value < 0:
            raise ValueError('短距离空走阈值须为非负数。')
        if key == 'infill_density_pct' and not 0 <= value <= 100:
            raise ValueError('稀疏填充率须在 0 到 100% 之间。')
        if key in ('infill_wall_overlap_pct', 'cooling_fan_pct') and not 0 <= value <= 100:
            raise ValueError(f'{label}须在 0 到 100% 之间。')
        if key == 'infill_angle_deg':
            value %= 180
        if key in ('wall_count', 'top_solid_layers', 'bottom_solid_layers'):
            if value < 0 or not value.is_integer():
                raise ValueError(f'{label}须为非负整数。')
            value = int(value)
        settings[key] = value
    if settings['infill_pattern'] not in ('alternating', 'concentric'):
        raise ValueError('请选择交替直线或同心填充。')
    for key, label in (
        ('flow_calibration_enabled', '打印前流量校准'),
        ('first_layer_fan_enabled', '首层冷却风扇'),
    ):
        if not isinstance(settings[key], bool):
            raise ValueError(f'{label}须为布尔值。')
    if settings['flow_calibration_enabled']:
        for prefix in ('start', 'end'):
            x = settings[f'flow_calibration_{prefix}_x_mm']
            y = settings[f'flow_calibration_{prefix}_y_mm']
            if not 0 <= x <= settings['bed_width_mm'] or not 0 <= y <= settings['bed_depth_mm']:
                raise ValueError('流量校准线起点和终点须位于打印平台范围内。')
        if (settings['flow_calibration_start_x_mm'] == settings['flow_calibration_end_x_mm']
                and settings['flow_calibration_start_y_mm'] == settings['flow_calibration_end_y_mm']):
            raise ValueError('流量校准线起点和终点不能重合。')
    filament_cross_section(settings['filament_diameter_mm'])
    return settings


def slice_snapshot(field):
    """Keep just the compact slice geometry needed by the independent planner."""
    source = field.get('isosurfaces', [])
    layers = []
    byte_size = 0
    exterior = None
    model = np.asarray(field.get('positions', []), dtype=float).reshape(-1, 3)
    model_bounds = _point_bounds((model,))
    if source:
        exterior = (model, np.asarray(field['triangles'], dtype=np.intp).reshape(-1, 3))
        byte_size += sum(array.nbytes for array in exterior)
    for ordinal, item in enumerate(source, start=1):
        layer = {'layer': ordinal, 'kind': item['kind'], 'level_mm': item['level_mm']}
        layer['positions'] = np.asarray(item['positions'], dtype=float)
        layer['triangles'] = np.asarray(item['triangles'], dtype=np.intp)
        byte_size += layer['positions'].nbytes + layer['triangles'].nbytes
        layers.append(layer)
    return {'layers': layers, 'exterior': exterior, 'byte_size': byte_size, 'model_bounds': model_bounds,
            'spacing_mm': field.get('spacing_mm'),
            'first_layer_height_mm': field.get('first_layer_height_mm')}


def translate_slice_snapshot(snapshot, offset_mm):
    """Translate a cached slice snapshot without repeating the field solve."""
    offset = np.asarray(offset_mm, dtype=float)
    if offset.shape != (3,) or not np.isfinite(offset).all():
        raise ValueError('切片平移量须包含三个有限数值。')
    if np.max(np.abs(offset)) <= _DISTANCE_EPS_MM:
        return snapshot

    layers = []
    for layer in snapshot['layers']:
        translated = dict(layer)
        translated['positions'] = (
            layer['positions'].reshape(-1, 3) + offset
        ).ravel()
        layers.append(translated)

    exterior = snapshot.get('exterior')
    if exterior is not None:
        exterior = (
            (exterior[0].reshape(-1, 3) + offset).ravel(),
            exterior[1],
        )
    model_bounds = snapshot.get('model_bounds')
    if model_bounds is not None:
        model_bounds = (
            model_bounds[0] + offset,
            model_bounds[1] + offset,
        )
    return {
        **snapshot,
        'layers': layers,
        'exterior': exterior,
        'model_bounds': model_bounds,
    }


def _point_bounds(point_sets):
    low = np.full(3, np.inf)
    high = np.full(3, -np.inf)
    for points in point_sets:
        if points.size:
            low = np.minimum(low, points.reshape(-1, 3).min(axis=0))
            high = np.maximum(high, points.reshape(-1, 3).max(axis=0))
    return (low, high) if np.isfinite((low, high)).all() else None


def _build_volume(snapshot, settings):
    model_bounds = snapshot.get('model_bounds')
    if model_bounds is None:
        model_bounds = _point_bounds(layer['positions'] for layer in snapshot['layers'])
        if model_bounds is not None:
            model_bounds[0][2] -= settings['first_layer_height_mm']
    width, depth, height = (settings[key] for key in ('bed_width_mm', 'bed_depth_mm', 'build_height_mm'))
    if model_bounds is None:
        return None, None
    low, high = model_bounds
    center = low[:2] / 2 + high[:2] / 2
    half_size = np.array([width, depth]) / 2
    bed_low = [*(center - half_size), low[2]]
    bed_high = [*(center + half_size), float(low[2]) + height]
    if not np.isfinite((bed_low, bed_high)).all():
        raise ValueError('打印平台尺寸超出可计算范围。')
    model_fits = bool(np.all(high - low <= np.array([width, depth, height]) + _DISTANCE_EPS_MM))
    return {'min_mm': bed_low, 'max_mm': bed_high, 'model_fits': model_fits}, model_bounds


class _TriangleRayIndex:
    """Axis-aligned bounding boxes for nearest positive ray/triangle intersections."""

    def __init__(self, positions, triangles):
        self.positions = positions
        self.triangles = triangles
        self.smooth_vertex_normals = None
        points = positions[triangles]
        self.a = points[:, 0]
        self.ab = points[:, 1] - self.a
        self.ac = points[:, 2] - self.a
        self.determinant_limit = 1e-12 * np.linalg.norm(_cross3(self.ab, self.ac), axis=1)
        self.horizontal = bool(len(points) and np.ptp(points[:, :, 2]) == 0
                               and self.determinant_limit.any())
        low, high = points.min(axis=1), points.max(axis=1)
        center = (low + high) / 2
        self.point_tolerance = max(_DISTANCE_EPS_MM, 64 * np.finfo(float).eps
                                   * float(np.abs(points).max(initial=0)))

        def split(indices):
            minimum, maximum = low[indices].min(axis=0), high[indices].max(axis=0)
            if len(indices) <= 16:
                return minimum, maximum, indices, ()
            axis = np.ptp(center[indices], axis=0).argmax()
            median = len(indices) // 2
            ordered = indices[np.argpartition(center[indices, axis], median)]
            return minimum, maximum, None, (split(ordered[:median]), split(ordered[median:]))

        self.root = split(np.arange(len(points))) if len(points) else None

    def _merged_vertex_normals(self, face_cross, face_unit):
        if self.smooth_vertex_normals is not None:
            return self.smooth_vertex_normals
        if not len(self.triangles):
            self.smooth_vertex_normals = np.zeros((0, 3, 3), dtype=float)
            return self.smooth_vertex_normals
        quantized = np.rint(
            self.positions / _VERTEX_MERGE_TOLERANCE_MM
        ).astype(np.int64)
        _, inverse = np.unique(
            quantized,
            axis=0,
            return_inverse=True,
        )
        welded = inverse[self.triangles]
        vertex_normals = np.zeros((int(inverse.max()) + 1, 3), dtype=float)
        for corner in range(3):
            corner_vertices = welded[:, corner]
            for coordinate in range(3):
                vertex_normals[:, coordinate] += np.bincount(
                    corner_vertices,
                    weights=face_cross[:, coordinate],
                    minlength=len(vertex_normals),
                )
        lengths = np.linalg.norm(vertex_normals, axis=1, keepdims=True)
        unit_vertex_normals = np.divide(
            vertex_normals,
            lengths,
            out=np.zeros_like(vertex_normals),
            where=lengths > 1e-15,
        )
        normals = unit_vertex_normals[welded]
        missing = np.linalg.norm(normals, axis=2) <= 1e-12
        if missing.any():
            fallback = np.broadcast_to(face_unit[:, None, :], normals.shape)
            normals[missing] = fallback[missing]
        self.smooth_vertex_normals = normals
        return normals

    def normals_at(self, points):
        """Interpolate merged-vertex normals at each path point."""
        normals = np.zeros_like(points)
        if self.horizontal:
            normals[:, 2] = 1
            return normals
        if self.root is None:
            return normals

        cross = _cross3(self.ab, self.ac)
        area = np.linalg.norm(cross, axis=1, keepdims=True)
        unit = np.divide(cross, area, out=np.zeros_like(cross), where=area > 0)
        vertex_normals = self._merged_vertex_normals(cross, unit)
        du = np.divide(_cross3(self.ac, unit), area, out=np.zeros_like(cross), where=area > 0)
        dv = np.divide(_cross3(unit, self.ab), area, out=np.zeros_like(cross), where=area > 0)
        best = np.full(len(points), np.inf)
        face_ids = np.full(len(points), -1, dtype=np.intp)
        tolerance = self.point_tolerance
        for start in range(0, len(points), 4096):
            stack = [(self.root, np.arange(start, min(start + 4096, len(points))))]
            while stack:
                (low, high, faces, children), ids = stack.pop()
                coords = points[ids]
                ids = ids[((coords >= low - tolerance) & (coords <= high + tolerance)).all(axis=1)]
                if not len(ids):
                    continue
                if children:
                    stack.extend((child, ids) for child in children)
                    continue

                offset = points[ids, None, :] - self.a[faces]
                u = np.einsum('rfc,fc->rf', offset, du[faces])
                v = np.einsum('rfc,fc->rf', offset, dv[faces])
                distance = np.abs(np.einsum('rfc,fc->rf', offset, unit[faces]))
                inside = ((u >= -1e-8) & (v >= -1e-8) & (u + v <= 1 + 1e-8)
                          & (area[faces, 0] > 0) & (distance <= tolerance))
                candidate = np.where(inside, distance, np.inf)
                nearest = np.argmin(candidate, axis=1)
                gap = candidate[np.arange(len(ids)), nearest]
                update = gap < best[ids]
                best[ids[update]] = gap[update]
                face_ids[ids[update]] = faces[nearest[update]]
        found = (face_ids >= 0) & (area[face_ids, 0] > 0)
        if not found.any():
            return normals
        faces = face_ids[found]
        offset = points[found] - self.a[faces]
        u = np.einsum('fc,fc->f', offset, du[faces])
        v = np.einsum('fc,fc->f', offset, dv[faces])
        weights = np.column_stack((1.0 - u - v, u, v))
        interpolated = np.einsum(
            'fc,fcd->fd',
            weights,
            vertex_normals[faces],
        )
        lengths = np.linalg.norm(interpolated, axis=1, keepdims=True)
        interpolated = np.divide(
            interpolated,
            lengths,
            out=unit[faces],
            where=lengths > 1e-15,
        )
        normals[found] = interpolated
        return normals

    def hits(self, origins, directions, limits=None):
        face_ids = np.full(len(origins), -1, dtype=np.intp)
        distances = np.full(len(origins), np.inf) if limits is None else np.array(limits, copy=True)
        if self.root is None:
            return face_ids, distances

        parked = np.abs(directions) < 1e-15
        inverse = np.divide(1, directions, out=np.zeros_like(directions), where=~parked)
        tolerance = _DISTANCE_EPS_MM
        for start in range(0, len(origins), 4096):
            rays = np.arange(start, min(start + 4096, len(origins)))
            stack = [(self.root, rays)]
            while stack:
                (low, high, faces, children), rays = stack.pop()
                origin = origins[rays]
                parallel = parked[rays]
                a = (low - tolerance - origin) * inverse[rays]
                b = (high + tolerance - origin) * inverse[rays]
                enter = np.where(parallel, -np.inf, np.minimum(a, b)).max(axis=1)
                leave = np.where(parallel, np.inf, np.maximum(a, b)).min(axis=1)
                within = (~parallel | ((origin >= low - tolerance) & (origin <= high + tolerance))).all(axis=1)
                active = within & (leave >= np.maximum(enter, tolerance)) & (enter <= distances[rays])
                rays = rays[active]
                if not len(rays):
                    continue
                if children:
                    stack.extend((child, rays) for child in children)
                    continue
                self._leaf_hits(faces, origins[rays], directions[rays], rays, face_ids, distances)

        return face_ids, distances

    def _leaf_hits(self, faces, origins, directions, rays, face_ids, distances):
        ab, ac = self.ab[faces], self.ac[faces]
        edge_cross = _cross3(directions[:, None, :], ac)
        determinant = np.einsum('rfc,fc->rf', edge_cross, ab)
        valid = np.abs(determinant) > self.determinant_limit[faces]
        inverse = np.divide(1, determinant, out=np.zeros_like(determinant), where=valid)
        offset = origins[:, None, :] - self.a[faces]
        u = np.einsum('rfc,rfc->rf', offset, edge_cross) * inverse
        cross = _cross3(offset, ab)
        v = np.einsum('rfc,rc->rf', cross, directions) * inverse
        t = np.einsum('rfc,fc->rf', cross, ac) * inverse
        inside = (u >= -1e-10) & (v >= -1e-10) & (u + v <= 1 + 1e-10)
        passable = valid & inside & (t > _DISTANCE_EPS_MM) & (t < distances[rays, None])
        candidate = np.where(passable, t, np.inf)
        match = np.argmin(candidate, axis=1)
        length = candidate[np.arange(len(rays)), match]
        update = np.isfinite(length)
        distances[rays[update]] = length[update]
        face_ids[rays[update]] = faces[match[update]]


def _surface_geometry(layer):
    return layer['positions'].reshape(-1, 3), layer['triangles'].reshape(-1, 3)


def _report_progress(progress_callback, fraction, stage):
    if progress_callback is not None:
        progress_callback(max(0.0, min(1.0, float(fraction))), stage)


def _skin_roles(snapshot, settings, progress_callback=None):
    layers = snapshot['layers']
    roles = [np.zeros(len(layer['triangles']) // 3, dtype=np.uint8) for layer in layers]
    if not settings['top_solid_layers'] and not settings['bottom_solid_layers']:
        _report_progress(progress_callback, 1.0, '检查顶底实心区域')
        return roles, []

    count = sum(len(role) for role in roles)
    if count > _MAX_SKIN_FACES:
        raise ValueError('用于顶底识别的切片三角面过多，请增大切片间距或体网格尺寸。')
    total_steps = sum(len(layers) for limit in (
        settings['top_solid_layers'], settings['bottom_solid_layers'],
    ) if limit)
    completed = 0
    exterior = _TriangleRayIndex(*snapshot['exterior']) if snapshot['exterior'] is not None else None
    barycentric = np.asarray([[0.6, 0.2, 0.2], [0.2, 0.6, 0.2], [0.2, 0.2, 0.6]])
    geometry = [_surface_geometry(layer) for layer in layers]
    for indices, sign, mark, limit in (
        (range(len(layers) - 1, -1, -1), 1, 1, settings['top_solid_layers']),
        (range(len(layers)), -1, 2, settings['bottom_solid_layers']),
    ):
        if not limit:
            continue
        maximum_depth = min(limit, len(layers)) + 1
        neighbor_depth = None
        neighbor = None
        for i in indices:
            positions, triangles = geometry[i]
            depth = np.ones(len(triangles), dtype=np.intp)
            if neighbor is not None:
                corners = positions[triangles]
                samples = np.einsum('ij,fjc->fic', barycentric, corners).reshape(-1, 3)
                normals = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
                length = np.linalg.norm(normals, axis=1, keepdims=True)
                unit = np.divide(normals, length, out=np.zeros_like(normals), where=length > 0)
                directions = np.repeat(sign * unit, len(barycentric), axis=0)
                hit, distances = neighbor.hits(samples, directions)
                matched = hit >= 0
                if exterior is not None and matched.any():
                    obstruction, _ = exterior.hits(samples[matched], directions[matched],
                                                   distances[matched] - _DISTANCE_EPS_MM)
                    matched[matched] = obstruction < 0
                covered_depth = np.ones(len(hit), dtype=np.intp)
                covered_depth[matched] += neighbor_depth[hit[matched]]
                depth = np.minimum(covered_depth.reshape(-1, len(barycentric)).min(axis=1), maximum_depth)
            roles[i][depth <= limit] |= mark
            neighbor_depth = depth
            neighbor = _TriangleRayIndex(positions, triangles)
            completed += 1
            _report_progress(progress_callback, completed / max(1, total_steps),
                             f'预计算顶底实心区域 {completed}/{total_steps} 层')
    return roles, []


def _filament_move(role, point, amount):
    return {'role': role, 'closed': False, 'points': point.tolist(),
            'line_width_mm': 0.0, 'length_mm': 0.0, 'segment_volume_mm3': [0.0],
            'segment_filament_mm': [amount]}


def _travel_clearance(layer):
    if 'positions' in layer:
        points = layer['positions'].reshape(-1, 3)
    else:
        points = np.concatenate([path['points'].reshape(-1, 3) for path in layer['paths']])
    return TravelClearance(points)


def _point_normal(node):
    path, i = node
    values = path.get('surface_normals')
    if values is not None:
        normal = np.asarray(values[i * 3:i * 3 + 3])
        length = np.linalg.norm(normal)
        if length > _DISTANCE_EPS_MM:
            return normal / length
    return np.array([0., 0., 1.])


def _set_stationary_pose(command, node, inherit_collision=False):
    command['surface_normals'] = np.round(_point_normal(node), 6).tolist()
    if inherit_collision:
        path, i = node
        command['node_collision'] = [path['node_collision'][i]]
        return int(command['node_collision'][0] is True)
    return 0


def _travel_normals(trip, departure, arrival):
    """Interpolate the shorter turn between the printed endpoint orientations."""
    first, last = _point_normal(departure), _point_normal(arrival)
    cosine = np.clip(first @ last, -1., 1.)
    turn = np.arccos(cosine)
    if turn <= _DISTANCE_EPS_MM:
        return np.tile(first, (len(trip), 1))
    lateral = last - cosine * first
    length = np.linalg.norm(lateral)
    if length <= _DISTANCE_EPS_MM:
        axis = np.abs(first).argmin()
        lateral = np.eye(3)[axis] - first[axis] * first
        length = np.linalg.norm(lateral)
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(trip, axis=0), axis=1))]
    angle = arc[:, None] * (turn / arc[-1])
    normals = np.cos(angle) * first + np.sin(angle) * (lateral / length)
    normals[[0, -1]] = first, last
    return normals


def build_toolpaths(snapshot, values, *, geometry_workers=None, layer_sink=None,
                    progress_callback=None):
    """Plan the slice run and optionally send each finalized layer to a consumer."""
    def report(fraction, stage):
        _report_progress(progress_callback, fraction, stage)

    report(0.0, '准备路径数据')
    settings = normalize_settings(values)
    if snapshot.get('first_layer_height_mm') is not None:
        settings['first_layer_height_mm'] = snapshot['first_layer_height_mm']
    fallback_height = snapshot.get('spacing_mm') or settings['first_layer_height_mm']
    filament_area = filament_cross_section(settings['filament_diameter_mm'])

    source = snapshot['layers']
    if not source:
        raise ValueError('当前切片没有可生成路径的层。')
    build_volume, model_bounds = _build_volume(snapshot, settings)
    if __package__:
        from .toolpath_layers import iter_layer_paths
    else:
        from toolpath_layers import iter_layer_paths
    skin, warnings = _skin_roles(
        snapshot, settings,
        lambda fraction, stage: report(0.12 * fraction, stage),
    )
    planned = iter_layer_paths(source, settings, skin, geometry_workers)
    if build_volume is not None and not build_volume['model_fits']:
        warnings.append('模型超出设定的打印平台范围，请核对平台尺寸和打印高度。')
    with closing(planned):
        result = _assemble_toolpaths(source, planned, settings, warnings,
                                     fallback_height=fallback_height, filament_area=filament_area,
                                     build_volume=build_volume, model_bounds=model_bounds,
                                     layer_sink=layer_sink, report=report)
    report(1.0, '生成完成')
    return result


def _assemble_toolpaths(source, planned, settings, warnings, *,
                        fallback_height, filament_area, build_volume, model_bounds, layer_sink, report):
    """Choose seams and connect independently generated paths in print order."""
    layers = []
    previous = None
    previous_node = None
    previous_layer = None
    previous_paths = None
    departure_layer = None
    departure_clearance = None
    departure_surface = None
    retraction = settings['retraction_length_mm']
    clearance = settings['travel_clearance_mm']
    short_travel = settings['short_travel_max_mm']
    infill_roles = {'sparse_infill', 'top_solid', 'bottom_solid'}
    point_count = 0
    lengths = {}
    first_speed_deposition = 0.0
    filament_move_count = 0
    lower_surface = None
    resolved_volume = 0.0
    unresolved_segments = 0
    thin_width_segments = 0
    blocked_travels = 0
    travel_collision_segments = 0
    unchecked_travel_segments = 0
    nozzle_collision_nodes = 0
    calibration_volume = 0.0
    calibration_pending = settings['flow_calibration_enabled']
    flow_calibration = None
    nonvertical_tool_axis = False
    build_bounds = (build_volume['min_mm'], build_volume['max_mm']) if build_volume else None
    scaled_area = filament_area if (
        settings['extrusion_multiplier'] != 1
        or settings['flow_calibration_extrusion_multiplier'] != 1
    ) else None
    planned_iterator = iter(planned)
    total_layers = len(source)
    previous_role = None
    for layer_index, layer in enumerate(source):
        report(0.12 + 0.84 * layer_index / total_layers,
               f'正在生成第 {layer_index + 1}/{total_layers} 层路径')
        print_paths, layer_warnings = next(planned_iterator)
        paths = []
        deposition = []
        travels = []
        stationary = []
        layer_clearance = None
        for path in print_paths:
            role = path['role']
            points = np.asarray(path['points'], dtype=float).reshape(-1, 3)
            closed = bool(path['closed'])
            if len(points) < 2 or not np.isfinite(points).all():
                continue
            segments = (np.roll(points, -1, axis=0) - points) if closed else np.diff(points, axis=0)
            segments = np.linalg.norm(segments, axis=1)
            length = float(segments.sum())
            if length <= _DISTANCE_EPS_MM:
                continue
            travel = 0.0
            if previous is not None:
                preserve_direction = path.get('_preserve_direction', False)
                if closed and not preserve_direction:
                    seam = int(np.argmin(np.linalg.norm(points - previous, axis=1)))
                    if seam:
                        points = np.roll(points, -seam, axis=0)
                        segments = np.roll(segments, -seam)
                elif (not closed and not preserve_direction
                      and np.linalg.norm(points[-1] - previous) < np.linalg.norm(points[0] - previous)):
                    points = points[::-1]
                    segments = segments[::-1]
                travel = float(np.linalg.norm(points[0] - previous))
            has_travel = travel > _DISTANCE_EPS_MM
            starts_run = has_travel or previous_layer != layer['layer']
            trip = None
            prime = None
            if starts_run and retraction and previous_paths is not None:
                # Keep the retraction in the departure layer for range previews and exports.
                retract = _filament_move('retract', previous, -retraction)
                previous_paths.append(retract)
                if previous_layer == layer['layer']:
                    stationary.append((retract, previous_node))
                else:
                    nozzle_collision_nodes += _set_stationary_pose(retract, previous_node, inherit_collision=True)
                point_count += 1
                filament_move_count += 1
            if has_travel:
                between_infill = (
                    previous_layer == layer['layer']
                    and previous_role in infill_roles
                    and role in infill_roles
                )
                direct = travel <= short_travel + _DISTANCE_EPS_MM or between_infill
                if direct:
                    trip = np.vstack((previous, points[0]))
                else:
                    if layer_clearance is None:
                        layer_clearance = _travel_clearance(layer)
                    other = None
                    if previous_layer != layer['layer']:
                        if departure_clearance is None:
                            departure_clearance = _travel_clearance(departure_layer)
                        other = departure_clearance
                    trip = layer_clearance.route(previous, points[0], clearance, departure=other)
                travel = float(np.linalg.norm(np.diff(trip, axis=0), axis=1).sum())
                point_count += len(trip)
                no_extrusion = [0.0] * (len(trip) - 1)
                command = {'role': 'travel', 'closed': False, 'points': trip.ravel().tolist(),
                           'line_width_mm': 0.0, 'length_mm': travel, 'from_layer': previous_layer,
                           'travel_mode': 'direct' if direct else 'lifted',
                           'segment_volume_mm3': no_extrusion, 'segment_filament_mm': no_extrusion,
                           'segment_collision': [False] * len(no_extrusion),
                           'node_collision': [False] * len(trip)}
                paths.append(command)
                lengths['travel'] = lengths.get('travel', 0.0) + travel
            if starts_run and retraction:
                prime = _filament_move('prime', points[0], retraction)
                paths.append(prime)
                point_count += 1
                filament_move_count += 1
            points = sample_path(points, segments, closed, path['line_width_mm'])
            point_count += len(points)
            record = {**path, 'closed': closed, 'points': points.ravel().tolist(), 'length_mm': length}
            record.pop('_preserve_direction', None)
            paths.append(record)
            deposition.append((record, points))
            if trip is not None:
                travels.append((command, trip, previous_node, (record, 0)))
            if prime is not None:
                stationary.append((prime, (record, 0)))
            lengths[role] = lengths.get(role, 0.0) + length
            if layer_index == 0:
                first_speed_deposition += length
            previous = points[0] if closed else points[-1]
            previous_node = (record, 0 if closed else len(points) - 1)
            previous_layer = layer['layer']
            previous_role = role
            previous_paths = paths

        surface = _TriangleRayIndex(*_surface_geometry(layer))
        volume, unresolved, thin = assign_extrusion(
            deposition, surface, lower_surface, settings['first_layer_height_mm'], filament_area,
            fallback_height, first_layer=layer_index == 0,
        )
        for command, trip, origin_node, arrival_node in travels:
            command['surface_normals'] = np.round(_travel_normals(trip, origin_node, arrival_node), 6).ravel().tolist()
        for command, node in stationary:
            _set_stationary_pose(command, node)
        current = [
            path for path in paths
            if path.get('from_layer', layer['layer']) == layer['layer']
            and path.get('line_width_mm', 0.0) > 0
            and path['role'] not in ('travel', 'flow_calibration')
        ]
        if current:
            maximum_tilt = max_surface_tilt_deg(current)
            if maximum_tilt + 1e-9 < NOZZLE_MIN_CLEARANCE_ANGLE_DEG:
                for path in current:
                    path['node_collision'] = [False] * (len(path['points']) // 3)
                collision_mode = 'angle_clear'
            else:
                nozzle_collision_nodes += check_nozzle_nodes(current, surface, departure_surface)
                collision_mode = 'max_tilt_threshold'
        else:
            maximum_tilt = 0.0
            collision_mode = 'not_applicable'
        if calibration_pending and deposition:
            calibration_pending = False
            prelude, warning = plan_flow_calibration(settings, build_bounds, model_bounds,
                                                     deposition[0][0], layer['layer'])
            if warning:
                warnings.append(warning)
            if prelude:
                flow_calibration = {'layer': layer['layer'], 'segments_mm': []}
                startup_paths = []
                for line, transfer in zip(prelude[::2], prelude[1::2]):
                    flow_calibration['segments_mm'].append(line['points'])
                    lengths['flow_calibration'] = lengths.get('flow_calibration', 0.0) + line['length_mm']
                    lengths['travel'] = lengths.get('travel', 0.0) + transfer['length_mm']
                    first_speed_deposition += line['length_mm']
                    calibration_volume += sum(line['segment_volume_mm3'])
                    point_count += (len(line['points']) + len(transfer['points'])) // 3
                    if retraction:
                        prime = _filament_move('prime', np.asarray(line['points'][:3]), retraction)
                        retract = _filament_move('retract', np.asarray(line['points'][-3:]), -retraction)
                        for command in (prime, retract):
                            command.update(surface_normals=[0., 0., 1.], node_collision=[None])
                        startup_paths.extend((prime, line, retract, transfer))
                        point_count += 2
                        filament_move_count += 2
                    else:
                        startup_paths.extend((line, transfer))
                paths[:0] = startup_paths
        if not nonvertical_tool_axis:
            for path in paths:
                if path.get('surface_normals'):
                    normals = np.asarray(path['surface_normals']).reshape(-1, 3)
                    if np.any((np.abs(normals[:, :2]) > 1e-4).any(axis=1) | (normals[:, 2] < -1e-4)):
                        nonvertical_tool_axis = True
                        break
        lower_surface = surface
        if deposition:
            departure_layer = layer
            departure_clearance = layer_clearance
            departure_surface = surface
        resolved_volume += volume
        unresolved_segments += unresolved
        thin_width_segments += thin
        if layer_sink is not None and deposition:
            # Starting a new printed layer closes the previous one, including
            # its final retraction even if several empty layers came between.
            for finished in layers:
                layer_sink(finished)
            layers.clear()
        output = {
            'layer': layer['layer'], 'kind': layer['kind'], 'level_mm': layer['level_mm'],
            'paths': paths, 'warnings': layer_warnings,
            'max_surface_tilt_deg': round(maximum_tilt, 6),
            'workpiece_collision_mode': collision_mode,
            'nozzle_clearance_angle_deg': round(NOZZLE_MIN_CLEARANCE_ANGLE_DEG, 6),
        }
        layers.append(apply_print_settings(output, settings, scaled_area))
        report(0.12 + 0.84 * (layer_index + 1) / total_layers,
               f'已完成第 {layer_index + 1}/{total_layers} 层路径')

    if retraction and previous_paths is not None:
        retract = _filament_move('retract', previous, -retraction)
        nozzle_collision_nodes += _set_stationary_pose(retract, previous_node, inherit_collision=True)
        previous_paths.append(retract)
        point_count += 1
        filament_move_count += 1
    if layer_sink is not None:
        report(0.97, '正在保存路径层')
        for finished in layers:
            layer_sink(finished)
        layers.clear()
    report(0.99, '路径收尾')

    if thin_width_segments:
        warnings.append(f'{thin_width_segments} 段局部层厚超过线宽，按等线宽椭圆截面计算。')
    if blocked_travels:
        warnings.append(f'{blocked_travels} 条空走的喷嘴中心轨迹与层面相交，已在路径中标记。')
    if nozzle_collision_nodes:
        warnings.append(
            f'{nozzle_collision_nodes} 个指令节点的工具头夹角超过碰撞阈值，已在路径中标记。'
        )

    stats = {'length_mm_by_role': lengths, 'point_count': point_count,
             'first_speed_deposition_mm': first_speed_deposition, 'filament_move_count': filament_move_count,
             'nominal_model_volume_mm3': resolved_volume,
             'nominal_flow_calibration_volume_mm3': calibration_volume,
             'resolved_volume_mm3': (
                 resolved_volume * settings['extrusion_multiplier']
                 + calibration_volume * settings['flow_calibration_extrusion_multiplier']
             ),
             'unresolved_segment_count': unresolved_segments, 'blocked_travel_count': blocked_travels,
             'travel_collision_segment_count': travel_collision_segments,
             'unchecked_travel_segment_count': unchecked_travel_segments, 'nozzle_collision_node_count': nozzle_collision_nodes,
             'thickness_exceeds_width_segment_count': thin_width_segments}
    stats['estimated_time_s'] = estimate_print_time(stats, settings)
    return {'settings': settings, 'extrusion': extrusion_metadata(), 'layers': layers, 'warnings': warnings,
            'coordinate_system': CAD_COORDINATE_SYSTEM, 'height_axis': 'Z',
            'commands': {'extrusion_mode': 'relative_filament_mm',
                         'speed_unit': 'mm/s', 'temperatures_c': temperature_profile(settings),
                         'build_volume': build_volume,
                         'flow_calibration': flow_calibration,
                         'nonvertical_tool_axis': nonvertical_tool_axis,
                         'travel_strategy': 'convex_hull_upper_profile',
                         'short_travel_max_mm': short_travel,
                         'infill_wall_overlap_pct': settings['infill_wall_overlap_pct'],
                         'nozzle_profile_mm': NOZZLE_PROFILE,
                         'workpiece_collision': {
                             'method': 'node_tilt_vs_toolhead_clearance_angle',
                             'minimum_nozzle_angle_deg': round(NOZZLE_MIN_CLEARANCE_ANGLE_DEG, 6),
                             'travel': 'assumed_clear',
                         },
                         'stationary_roles': ['prime', 'retract']},
            'stats': stats}
