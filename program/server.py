import argparse
from collections import OrderedDict
from dataclasses import dataclass
import errno
from functools import lru_cache
import json
import math
import os
import re
import signal
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from secrets import token_urlsafe
from threading import Lock
from time import perf_counter
from urllib.parse import parse_qs, quote, urlsplit

import numpy as np

from slicing.isosurfaces import DEFAULT_FIRST_LAYER_HEIGHT_MM
from slicing.mesh_geometry import CAD_COORDINATE_SYSTEM, DEFAULT_HEAT_HEIGHT_MM
from slicing.overhang import DEFAULT_OVERHANG_THRESHOLD_DEG
from slicing.solid_mesh import (
    Solid,
    build_printable_solid,
    import_obj,
    transform_imported_mesh,
)
from slicing.tetra_field import _geometry, build_tetra_result, prepare_tetra_field
from slicing.tetra_grid import mesh_solid
from toolpath.toolpath_store import LayeredToolpathRun, encode_json
from toolpath.toolpaths import (
    CANONICAL_SECONDARY_SETTINGS,
    CORE_PATH_SETTING_KEYS,
    SECONDARY_PATH_SETTING_KEYS,
    build_toolpaths,
    normalize_settings,
    slice_snapshot,
    translate_slice_snapshot,
)


PROGRAM = Path(__file__).resolve().parent
MODEL = PROGRAM.parent / 'input' / 'test1_surface.obj'
SOLID_MODEL = PROGRAM.parent / 'input' / 'test1_solid.obj'
FRONTEND = PROGRAM / 'frontend'
FRONTEND_JS = FRONTEND / 'js'
ROBOT_ASSETS = PROGRAM / 'assets' / 'robot'
JAVASCRIPT = 'text/javascript; charset=utf-8'
ROUTES = {
    '/': (FRONTEND / 'index.html', 'text/html; charset=utf-8'),
    '/viewer.css': (FRONTEND / 'styles' / 'viewer.css', 'text/css; charset=utf-8'),
    '/viewer.js': (FRONTEND_JS / 'viewer.js', JAVASCRIPT),
    '/model_gumball.js': (FRONTEND_JS / 'components' / 'model_gumball.js', JAVASCRIPT),
    '/path_preview.js': (FRONTEND_JS / 'path' / 'path_preview.js', JAVASCRIPT),
    '/path_bead.js': (FRONTEND_JS / 'path' / 'path_bead.js', JAVASCRIPT),
    '/path_background.js': (FRONTEND_JS / 'path' / 'path_background.js', JAVASCRIPT),
    '/path_ribbon.js': (FRONTEND_JS / 'path' / 'path_ribbon.js', JAVASCRIPT),
    '/path_layer_worker.js': (FRONTEND_JS / 'path' / 'path_layer_worker.js', JAVASCRIPT),
    '/path_worker_pool.js': (FRONTEND_JS / 'path' / 'path_worker_pool.js', JAVASCRIPT),
    '/robot_preview.js': (FRONTEND_JS / 'robot' / 'robot_preview.js', JAVASCRIPT),
    '/robot_simulation.js': (FRONTEND_JS / 'robot' / 'robot_simulation.js', JAVASCRIPT),
    '/robot_timeline.js': (FRONTEND_JS / 'robot' / 'robot_timeline.js', JAVASCRIPT),
    '/robot-assets/kr10_r1100_2.json': (ROBOT_ASSETS / 'kr10_r1100_2.json', 'application/json'),
    '/robot-assets/extruder.obj': (PROGRAM.parent / '工具头' / '挤出头1.obj', 'text/plain; charset=utf-8'),
    '/input/test1_surface.obj': (MODEL, 'text/plain; charset=utf-8'),
    '/input/test1_solid.obj': (SOLID_MODEL, 'text/plain; charset=utf-8'),
}
for robot_link in ('base_link', 'link_1', 'link_2', 'link_3', 'link_4', 'link_5', 'link_6'):
    ROUTES[f'/robot-assets/{robot_link}.dae'] = (
        ROBOT_ASSETS / f'{robot_link}.dae', 'model/vnd.collada+xml',
    )
VENDOR_MODULE = re.compile(r'/vendor/three/((?:build|examples/jsm)/(?:[\w-]+/)*[\w.-]+\.js)')
MAX_UPLOAD_BYTES = 10 * 1024 * 1024
MAX_IMPORTED_MODELS = 4
MAX_TETRA_FIELDS = 3
MAX_SIMPLIFIED_SURFACES = 3
MAX_SLICE_RUNS = 4
MAX_SLICE_BYTES = 128 * 1024 * 1024
MAX_TOOLPATH_RUNS = 2
MAX_PROGRESS_JOBS = 8
MAX_TOOLPATH_REQUEST_BYTES = 16 * 1024
MAX_ROBOT_REQUEST_BYTES = 64 * 1024
DEFAULT_THICKNESS_MM = 1.0
JSON_TYPE = 'application/json; charset=utf-8'
TETRA_FIELD_LOCK = Lock()
TOOLPATH_LOCK = Lock()

EXAMPLE_MODELS = {
    'example_solid': SOLID_MODEL,
    'example_surface': MODEL,
}


@dataclass(frozen=True, eq=False)
class ImportedModel:
    filename: str
    mesh: object


@lru_cache(maxsize=2)
def example_mesh(path):
    return import_obj(path.read_text(encoding='utf-8-sig'))


def tetra_key(model_id, height, mesh_size, thickness):
    return ('tetra', model_id, height, mesh_size, thickness)


class ViewerHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        request = urlsplit(self.path)
        if request.path == '/api/heat-field':
            self.handle_heat_field(request.query)
            return
        if request.path == '/api/example':
            self.handle_example(request.query)
            return
        if request.path == '/api/thicken-preview':
            self.handle_thicken_preview(request.query)
            return
        if request.path == '/api/tetrahedralize':
            self.handle_tetrahedralize(request.query)
            return
        if request.path == '/api/toolpaths/layer':
            self.handle_toolpath_layer(request.query)
            return
        if request.path == '/api/toolpaths/robot-timeline':
            self.handle_robot_timeline(request.query)
            return
        if request.path == '/api/toolpaths/robot-collisions':
            self.handle_robot_collisions(request.query)
            return
        if request.path == '/api/toolpaths/robot-motion-optimize':
            self.handle_robot_motion_optimize(request.query)
            return
        if request.path == '/api/toolpaths/export':
            self.handle_toolpath_export(request.query)
            return
        if request.path == '/api/toolpath-progress':
            self.handle_toolpath_progress(request.query)
            return
        if request.path == '/api/robot/model':
            from robot.robot_motion import robot_model_payload

            self.send_json(200, robot_model_payload())
            return

        vendor = VENDOR_MODULE.fullmatch(request.path)
        route = (PROGRAM / 'node_modules' / 'three' / vendor[1], JAVASCRIPT) if vendor else ROUTES.get(request.path)
        if route is None:
            self.send_error(404)
            return

        path, content_type = route
        try:
            body = path.read_bytes()
        except FileNotFoundError:
            self.send_error(404)
        except OSError:
            self.send_error(500)
        else:
            self.send_body(200, body, content_type)

    do_HEAD = do_GET

    def do_POST(self):
        request = urlsplit(self.path)
        if request.path == '/api/toolpaths':
            self.handle_toolpaths()
            return
        if request.path == '/api/robot/poses':
            self.handle_robot_poses()
            return
        if request.path == '/api/toolpath-cancel':
            self.handle_toolpath_cancel()
            return
        if request.path == '/api/model-transform':
            self.handle_model_transform(request.query)
            return
        if request.path != '/api/import-obj':
            self.send_error(404)
            return

        lengths = self.headers.get_all('Content-Length', [])
        if (self.headers.get('Transfer-Encoding') or len(lengths) != 1
                or not re.fullmatch(r'[0-9]{1,12}', lengths[0])):
            self.close_connection = True
            self.send_json(411, {'error': '上传 OBJ 时须提供有效的文件长度。'})
            return
        size = int(lengths[0])
        if size > MAX_UPLOAD_BYTES:
            self.close_connection = True
            self.send_json(413, {'error': 'OBJ 文件须小于或等于 10 MiB。'})
            return
        body = self.rfile.read(size)
        if not body or len(body) != size:
            self.send_json(400, {'error': 'OBJ 文件为空或上传不完整。'})
            return

        parameters = parse_qs(request.query, keep_blank_values=True)
        names = parameters.get('filename', ['model.obj'])
        if len(names) != 1:
            self.send_json(400, {'error': '请选择一个 OBJ 文件。'})
            return
        name = names[0].replace('\\', '/').rsplit('/', 1)[-1]
        filename = ''.join(char for char in name if char.isprintable()).strip()[:255] or 'model.obj'
        try:
            mesh = import_obj(body.decode('utf-8-sig'))
        except UnicodeDecodeError:
            self.send_json(422, {'error': 'OBJ 须使用 UTF-8 文本编码。'})
            return
        except ValueError as error:
            self.send_json(422, {'error': f'无法导入 OBJ。{error}'})
            return

        model_id = token_urlsafe(16)
        with self.server.upload_lock:
            uploads = self.server.uploads
            uploads[model_id] = ImportedModel(filename, mesh)
            if len(uploads) > MAX_IMPORTED_MODELS:
                uploads.popitem(last=False)

        self.send_json(200, {
            'model_id': model_id,
            'filename': filename,
            'coordinate_system': CAD_COORDINATE_SYSTEM,
            'height_axis': 'Z',
            'positions': mesh.positions.ravel().tolist(),
            'triangles': mesh.triangles.ravel().tolist(),
            'original_vertex_count': mesh.original_vertex_count,
            'boundary_edge_count': mesh.boundary_edge_count,
            'is_open': mesh.boundary_edge_count > 0,
        })

    def handle_model_transform(self, query):
        lengths = self.headers.get_all('Content-Length', [])
        if (
            self.headers.get('Transfer-Encoding')
            or len(lengths) != 1
            or not re.fullmatch(r'[0-9]{1,12}', lengths[0])
        ):
            self.send_json(411, {'error': '模型变换须提供有效的请求长度。'})
            return
        size = int(lengths[0])
        if size > MAX_ROBOT_REQUEST_BYTES:
            self.send_json(413, {'error': '模型变换请求过大。'})
            return
        try:
            request = json.loads(self.rfile.read(size))
            if not isinstance(request, dict):
                raise ValueError
            matrix = request.get('matrix')
            snap_to_xy = request.get('snap_to_xy', True)
            values = np.asarray(matrix, dtype=float).reshape(4, 4)
            if not isinstance(snap_to_xy, bool):
                raise ValueError
        except (TypeError, ValueError, RecursionError):
            self.send_json(400, {'error': '模型变换参数无效。'})
            return

        parameters = parse_qs(query, keep_blank_values=True)
        _, imported = self.resolve_model(parameters)
        if imported is None:
            return
        try:
            mesh = transform_imported_mesh(
                imported.mesh,
                values,
                snap_to_xy=snap_to_xy,
            )
        except ValueError as error:
            self.send_json(422, {'error': str(error)})
            return

        model_id = token_urlsafe(16)
        with self.server.upload_lock:
            uploads = self.server.uploads
            uploads[model_id] = ImportedModel(imported.filename, mesh)
            if len(uploads) > MAX_IMPORTED_MODELS:
                uploads.popitem(last=False)
        self.send_json(200, {
            'model_id': model_id,
            'filename': imported.filename,
            'coordinate_system': CAD_COORDINATE_SYSTEM,
            'height_axis': 'Z',
            'positions': mesh.positions.ravel().tolist(),
            'triangles': mesh.triangles.ravel().tolist(),
            'original_vertex_count': mesh.original_vertex_count,
            'boundary_edge_count': mesh.boundary_edge_count,
            'is_open': mesh.boundary_edge_count > 0,
        })

    def handle_robot_poses(self):
        lengths = self.headers.get_all('Content-Length', [])
        if (self.headers.get('Transfer-Encoding') or len(lengths) != 1
                or not re.fullmatch(r'[0-9]{1,12}', lengths[0])):
            self.close_connection = True
            self.send_json(411, {'error': '机械臂位姿请求须提供有效的长度。'})
            return
        size = int(lengths[0])
        if size > MAX_ROBOT_REQUEST_BYTES:
            self.close_connection = True
            self.send_json(413, {'error': '机械臂位姿请求过大。'})
            return
        try:
            body = self.rfile.read(size)
            request = json.loads(body)
            if len(body) != size or not isinstance(request, dict):
                raise ValueError
        except (ValueError, RecursionError):
            self.send_json(400, {'error': '机械臂位姿须使用有效的 JSON。'})
            return

        from robot.robot_motion import solve_path_poses

        try:
            result = solve_path_poses(request.get('commands'), request.get('platform_origin_mm'),
                                      request.get('seed_deg'), request.get('tcp_z_world_weight', 0.0))
            from robot.robot_collision import check_robot_self_collision

            for pose in result['poses']:
                if pose.get('reachable'):
                    pose['joint_limit_violations'] = check_robot_self_collision(pose['pose'])
        except ValueError as error:
            self.send_json(422, {'error': str(error)})
            return
        self.send_json(200, result)

    def handle_toolpaths(self):
        lengths = self.headers.get_all('Content-Length', [])
        if (self.headers.get('Transfer-Encoding') or len(lengths) != 1
                or not re.fullmatch(r'[0-9]{1,12}', lengths[0])):
            self.close_connection = True
            self.send_json(411, {'error': '生成路径须提供有效的请求长度。'})
            return
        size = int(lengths[0])
        if size > MAX_TOOLPATH_REQUEST_BYTES:
            self.close_connection = True
            self.send_json(413, {'error': '路径设置请求过大。'})
            return
        try:
            body = self.rfile.read(size)
            if len(body) != size:
                raise ValueError
            request = json.loads(body)
            if not isinstance(request, dict):
                raise ValueError
        except (ValueError, RecursionError):
            self.send_json(400, {'error': '路径设置须使用有效的 JSON。'})
            return

        run_id = request.get('slice_run_id')
        if not isinstance(run_id, str) or not run_id or len(run_id) > 128:
            self.send_json(400, {'error': '切片结果编号无效。'})
            return
        try:
            settings = normalize_settings(request.get('settings'))
        except ValueError as error:
            self.send_json(400, {'error': str(error)})
            return
        storage = request.get('storage')
        if storage not in (None, 'layered'):
            self.send_json(400, {'error': '路径结果存储方式无效。'})
            return
        try:
            slice_offset = np.asarray(
                request.get('slice_offset_mm', [0.0, 0.0, 0.0]),
                dtype=float,
            )
            if slice_offset.shape != (3,) or not np.isfinite(slice_offset).all():
                raise ValueError
        except (TypeError, ValueError):
            self.send_json(400, {'error': '切片平移量无效。'})
            return
        job_id = request.get('job_id')
        if job_id is not None and (not isinstance(job_id, str) or not job_id or len(job_id) > 128):
            self.send_json(400, {'error': '路径进度任务编号无效。'})
            return
        export_metadata = {}
        if storage == 'layered':
            metadata = request.get('export_metadata', {})
            if not isinstance(metadata, dict):
                self.send_json(400, {'error': '导出信息须为 JSON 对象。'})
                return
            export_metadata = {key: metadata[key] for key in ('model', 'parameters') if key in metadata}
            try:
                encode_json(export_metadata)
            except (ValueError, RecursionError):
                self.send_json(400, {'error': '导出信息的数值无效。'})
                return

        with self.server.cache_lock:
            snapshot = self.server.slice_runs.get(run_id)
            if snapshot is not None:
                self.server.slice_runs.move_to_end(run_id)
        if snapshot is None:
            self.send_json(404, {'error': '切片结果已过期，请重新计算切片。'})
            return
        if snapshot.get('size_limited'):
            self.send_json(422, {'error': '切片几何过大，请增大切片间距或体网格尺寸后重算。'})
            return
        snapshot = translate_slice_snapshot(snapshot, slice_offset)

        start = perf_counter()
        disk_run = None
        published = False
        core_key = None
        if job_id:
            self.set_toolpath_progress(job_id, 0.0, '等待路径计算')
        try:
            with TOOLPATH_LOCK:
                if job_id:
                    self.set_toolpath_progress(job_id, 0.0, '开始生成路径')
                progress = None if job_id is None else (
                    lambda fraction, stage: self.set_toolpath_progress(job_id, fraction, stage)
                )
                if storage == 'layered':
                    core_key = (
                        run_id,
                        tuple(round(float(value), 9) for value in slice_offset),
                        tuple((key, settings[key]) for key in CORE_PATH_SETTING_KEYS),
                    )
                    with self.server.cache_lock:
                        cached_id = self.server.toolpath_cache.get(core_key)
                        cached_run = self.server.toolpath_runs.get(cached_id) if cached_id else None
                        if cached_run is not None:
                            self.server.toolpath_runs.move_to_end(cached_id)
                    if cached_run is not None:
                        if job_id:
                            self.set_toolpath_progress(job_id, 0.0, '复用已有核心路径')
                        result = cached_run.describe(settings, reused_core=True)
                        cached_run.metadata = result
                    else:
                        canonical_settings = {**settings, **CANONICAL_SECONDARY_SETTINGS}
                        disk_run = LayeredToolpathRun(token_urlsafe(16), run_id, export_metadata)
                        plan = build_toolpaths(snapshot, canonical_settings, layer_sink=disk_run.write_layer,
                                               progress_callback=progress)
                        result = disk_run.finish(plan, settings)
                else:
                    result = build_toolpaths(snapshot, settings, progress_callback=progress)
                    result['slice_run_id'] = run_id
            if disk_run is not None:
                with self.server.cache_lock:
                    runs = self.server.toolpath_runs
                    runs[disk_run.id] = disk_run
                    expired = ()
                    while len(runs) > MAX_TOOLPATH_RUNS:
                        _, expired_run = runs.popitem(last=False)
                        expired += (expired_run,)
                        for key, value in list(self.server.toolpath_cache.items()):
                            if value == expired_run.id:
                                del self.server.toolpath_cache[key]
                    self.server.toolpath_cache[core_key] = disk_run.id
                # In-flight handlers keep their own references until reads finish.
                del expired
                published = True
        except OverflowError:
            message = '路径设置的数值超出当前几何可计算的范围。'
            if job_id:
                self.set_toolpath_progress(job_id, 0.0, message, 'error')
            self.send_json(422, {'error': message})
            return
        except ValueError as error:
            if job_id:
                self.set_toolpath_progress(job_id, 0.0, str(error), 'error')
            self.send_json(422, {'error': str(error)})
            return
        except MemoryError:
            message = '当前路径计算的可用内存不足。'
            if job_id:
                self.set_toolpath_progress(job_id, 0.0, message, 'error')
            self.send_json(503, {'error': message})
            return
        except OSError as error:
            self.log_error('Path storage failed: %s', error)
            if error.errno in (errno.ENOSPC, errno.EDQUOT):
                message = '磁盘剩余空间不足，无法写入分层路径。'
                code = 507
            else:
                message = '无法写入分层路径。'
                code = 500
            if job_id:
                self.set_toolpath_progress(job_id, 0.0, message, 'error')
            self.send_json(code, {'error': message})
            return
        finally:
            if disk_run is not None and not published:
                disk_run.close()
        if job_id:
            self.set_toolpath_progress(job_id, 1.0, '生成完成', 'complete')
        self.send_json(200, result, elapsed_ms=(perf_counter() - start) * 1000)

    def set_toolpath_progress(self, job_id, fraction, stage, state='running'):
        percent = round(max(0.0, min(1.0, float(fraction))) * 100.0, 1)
        with self.server.progress_lock:
            jobs = self.server.toolpath_progress
            jobs[job_id] = {
                'job_id': job_id,
                'percent': percent,
                'stage': stage,
                'state': state,
            }
            jobs.move_to_end(job_id)
            while len(jobs) > MAX_PROGRESS_JOBS:
                jobs.popitem(last=False)

    def handle_toolpath_progress(self, query):
        parameters = parse_qs(query, keep_blank_values=True)
        values = parameters.get('job_id', [])
        if len(values) != 1 or not 1 <= len(values[0]) <= 128:
            self.send_json(400, {'error': '路径进度任务编号无效。'})
            return
        job_id = values[0]
        with self.server.progress_lock:
            record = self.server.toolpath_progress.get(job_id)
            if record is not None:
                self.server.toolpath_progress.move_to_end(job_id)
                record = dict(record)
        if record is None:
            self.send_json(404, {'error': '路径进度任务尚未开始或已过期。'}, elapsed_ms=0)
            return
        self.send_json(200, record, elapsed_ms=0)

    def resolve_toolpath_run(self, parameters):
        run_ids = parameters.get('path_run_id', [])
        if len(run_ids) != 1 or not 1 <= len(run_ids[0]) <= 128:
            self.send_json(400, {'error': '路径结果编号无效。'})
            return None
        with self.server.cache_lock:
            runs = self.server.toolpath_runs
            result = runs.get(run_ids[0])
            if result is not None:
                runs.move_to_end(run_ids[0])
        if result is None:
            self.send_json(404, {'error': '路径结果已过期，请重新生成路径。'})
        return result

    def render_settings_from_query(self, parameters, run):
        settings = dict(run.metadata['settings'])
        for key in SECONDARY_PATH_SETTING_KEYS:
            values = parameters.get(key, [str(settings[key])])
            if len(values) != 1:
                self.send_json(400, {'error': '路径后处理参数无效。'})
                return None
            try:
                if key == 'first_layer_fan_enabled':
                    token = values[0].strip().lower()
                    if token not in ('true', 'false', '1', '0'):
                        raise ValueError
                    settings[key] = token in ('true', '1')
                else:
                    settings[key] = float(values[0])
            except ValueError:
                self.send_json(400, {'error': '路径后处理参数须为有效的有限数值。'})
                return None
        try:
            return normalize_settings(settings)
        except ValueError as error:
            self.send_json(400, {'error': str(error)})
            return None

    def handle_robot_timeline(self, query):
        parameters = parse_qs(query, keep_blank_values=True)
        run = self.resolve_toolpath_run(parameters)
        if run is None:
            return
        settings = self.render_settings_from_query(parameters, run)
        if settings is not None:
            self.send_json(200, run.robot_timeline(settings), elapsed_ms=0)

    def handle_robot_collisions(self, query):
        parameters = parse_qs(query, keep_blank_values=True)
        run = self.resolve_toolpath_run(parameters)
        if run is None:
            return
        settings = self.render_settings_from_query(parameters, run)
        if settings is None:
            return
        weights = parameters.get('tcp_z_world_weight', ['0'])
        only_values = parameters.get('workpiece_only', ['0'])
        layers = parameters.get('layer')
        job_ids = parameters.get('job_id')
        jump_values = parameters.get('joint_jump_threshold_deg')
        reversal_values = parameters.get('a4_a6_reversal_threshold_deg')
        if (len(weights) != 1 or len(only_values) != 1
                or layers is not None and len(layers) != 1
                or job_ids is not None and len(job_ids) != 1
                or jump_values is not None and len(jump_values) != 1
                or reversal_values is not None and len(reversal_values) != 1):
            self.send_json(400, {'error': '机械臂仿真检查参数无效。'})
            return
        try:
            from robot.robot_motion import tcp_z_world_weight

            weight = tcp_z_world_weight(float(weights[0]))
            only_token = only_values[0].strip().lower()
            if only_token not in ('0', '1', 'false', 'true'):
                raise ValueError
            workpiece_only = only_token in ('1', 'true')
            layer = int(layers[0]) if layers is not None else None
            if layer is not None and not 1 <= layer <= run.layer_count:
                raise ValueError
            job_id = job_ids[0] if job_ids is not None else None
            if job_id is not None and not 1 <= len(job_id) <= 128:
                raise ValueError
            jump_threshold = (
                float(jump_values[0]) if jump_values is not None else None
            )
            reversal_threshold = (
                float(reversal_values[0]) if reversal_values is not None else None
            )
        except (TypeError, ValueError):
            self.send_json(400, {'error': '机械臂仿真检查参数无效。'})
            return
        progress = None
        if job_id is not None:
            self.set_toolpath_progress(job_id, 0.0, '准备检查')
            progress = lambda fraction, stage: self.set_toolpath_progress(
                job_id, fraction, stage
            )
        try:
            result = run.robot_collisions(
                settings,
                weight,
                layer,
                workpiece_only=workpiece_only,
                joint_jump_threshold_deg=jump_threshold,
                a4_a6_reversal_threshold_deg=reversal_threshold,
                progress_callback=progress,
            )
            if job_id is not None:
                self.set_toolpath_progress(job_id, 1.0, '检查完成', 'complete')
        except ValueError as error:
            if job_id is not None:
                self.set_toolpath_progress(job_id, 0.0, str(error), 'error')
            self.send_json(422, {'error': str(error)})
            return
        except (OSError, RuntimeError) as error:
            self.log_error('Robot collision scan failed: %s', error)
            if job_id is not None:
                self.set_toolpath_progress(job_id, 0.0, '机械臂仿真检查失败', 'error')
            self.send_json(500, {'error': '机械臂仿真检查失败。'})
            return
        self.send_json(200, result)

    def handle_robot_motion_optimize(self, query):
        parameters = parse_qs(query, keep_blank_values=True)
        run = self.resolve_toolpath_run(parameters)
        if run is None:
            return
        settings = self.render_settings_from_query(parameters, run)
        if settings is None:
            return
        weight_values = parameters.get('tcp_z_world_weight', ['0'])
        job_ids = parameters.get('job_id')
        jump_values = parameters.get('joint_jump_threshold_deg')
        reversal_values = parameters.get('a4_a6_reversal_threshold_deg')
        restore_values = parameters.get('restore', ['0'])
        if (
            len(weight_values) != 1
            or job_ids is not None and len(job_ids) != 1
            or jump_values is not None and len(jump_values) != 1
            or reversal_values is not None and len(reversal_values) != 1
            or restore_values not in (['0'], ['1'])
        ):
            self.send_json(400, {'error': '机械臂关节优化参数无效。'})
            return
        try:
            from robot.robot_motion import tcp_z_world_weight

            weight = tcp_z_world_weight(float(weight_values[0]))
            jump_threshold = (
                float(jump_values[0]) if jump_values is not None else None
            )
            reversal_threshold = (
                float(reversal_values[0]) if reversal_values is not None else None
            )
            job_id = job_ids[0] if job_ids is not None else None
            if job_id is not None and not 1 <= len(job_id) <= 128:
                raise ValueError
            restore = restore_values == ['1']
        except (TypeError, ValueError):
            self.send_json(400, {'error': '机械臂关节优化参数无效。'})
            return
        if restore:
            try:
                result = run.restore_robot_motion_optimization(
                    settings,
                    weight,
                    joint_jump_threshold_deg=jump_threshold,
                    a4_a6_reversal_threshold_deg=reversal_threshold,
                )
            except (OSError, RuntimeError, ValueError) as error:
                self.log_error('Robot motion optimization restore failed: %s', error)
                self.send_json(500, {'error': '取消关节优化失败。'})
                return
            self.send_json(200, result)
            return
        if job_id is None:
            progress = None
        else:
            self.set_toolpath_progress(job_id, 0.0, '准备优化关节跳变')

            def progress(fraction, stage):
                if self.job_cancellation_requested(job_id):
                    raise RuntimeError('机械臂关节优化已取消。')
                self.set_toolpath_progress(job_id, fraction, stage)
        try:
            result = run.optimize_robot_motion(
                settings,
                weight,
                joint_jump_threshold_deg=jump_threshold,
                a4_a6_reversal_threshold_deg=reversal_threshold,
                progress_callback=progress,
            )
            if job_id is not None:
                self.clear_job_cancellation(job_id)
                self.set_toolpath_progress(job_id, 1.0, '关节优化完成', 'complete')
        except ValueError as error:
            if job_id is not None:
                self.set_toolpath_progress(job_id, 0.0, str(error), 'error')
            self.send_json(422, {'error': str(error)})
            return
        except (OSError, RuntimeError) as error:
            if job_id is not None and self.job_cancellation_requested(job_id):
                self.clear_job_cancellation(job_id)
                self.set_toolpath_progress(job_id, 0.0, '已取消关节优化', 'cancelled')
                return
            self.log_error('Robot motion optimization failed: %s', error)
            if job_id is not None:
                self.set_toolpath_progress(job_id, 0.0, '关节优化失败', 'error')
            self.send_json(500, {'error': '机械臂关节优化失败。'})
            return
        self.send_json(200, result)

    def handle_toolpath_cancel(self):
        lengths = self.headers.get_all('Content-Length', [])
        if (
            self.headers.get('Transfer-Encoding')
            or len(lengths) != 1
            or not re.fullmatch(r'[0-9]{1,12}', lengths[0])
        ):
            self.send_json(411, {'error': '取消任务须提供有效的请求长度。'})
            return
        size = int(lengths[0])
        if size > 4096:
            self.send_json(413, {'error': '取消任务请求过大。'})
            return
        try:
            request = json.loads(self.rfile.read(size))
            job_id = request.get('job_id') if isinstance(request, dict) else None
            if not isinstance(job_id, str) or not 1 <= len(job_id) <= 128:
                raise ValueError
        except (ValueError, TypeError, RecursionError):
            self.send_json(400, {'error': '待取消任务编号无效。'})
            return
        with self.server.progress_lock:
            self.server.cancelled_jobs.add(job_id)
            self.server.toolpath_progress[job_id] = {
                'job_id': job_id,
                'percent': 0.0,
                'stage': '正在取消',
                'state': 'cancelling',
            }
        self.send_json(200, {'cancelled': True, 'job_id': job_id})

    def job_cancellation_requested(self, job_id):
        with self.server.progress_lock:
            return job_id in self.server.cancelled_jobs

    def clear_job_cancellation(self, job_id):
        with self.server.progress_lock:
            self.server.cancelled_jobs.discard(job_id)

    def handle_toolpath_layer(self, query):
        parameters = parse_qs(query, keep_blank_values=True)
        run = self.resolve_toolpath_run(parameters)
        if run is None:
            return
        settings = self.render_settings_from_query(parameters, run)
        if settings is None:
            return
        values = parameters.get('layer', [])
        weights = parameters.get('tcp_z_world_weight')
        try:
            if len(values) != 1:
                raise ValueError
            layer = int(values[0])
            if not 1 <= layer <= run.layer_count:
                raise ValueError
        except ValueError:
            self.send_json(400, {'error': '请求的路径层无效。'})
            return
        try:
            if weights is None:
                weight = 1.0
            else:
                if len(weights) != 1:
                    raise ValueError
                from robot.robot_motion import tcp_z_world_weight

                weight = tcp_z_world_weight(float(weights[0]))
        except ValueError:
            self.send_json(400, {'error': 'TCP Z 轴全局权重须为 0 到 1 之间的有限数值。'})
            return
        try:
            value = run.read_layer(layer, settings)
            from robot.nozzle_clearance import recompute_layer_collisions

            recompute_layer_collisions(value, weight)
            value['tcp_z_world_weight'] = weight
        except (OSError, ValueError) as error:
            self.log_error('Path layer read failed: %s', error)
            self.send_json(500, {'error': '读取路径层失败。'})
            return
        self.send_json(200, value, elapsed_ms=0)

    def handle_toolpath_export(self, query):
        parameters = parse_qs(query, keep_blank_values=True)
        run = self.resolve_toolpath_run(parameters)
        if run is None:
            return
        settings = self.render_settings_from_query(parameters, run)
        if settings is None:
            return
        first_values = parameters.get('first_layer', ['1'])
        last_values = parameters.get('last_layer', [str(run.layer_count)])
        modes = parameters.get('range_mode', ['all'])
        formats = parameters.get('format', ['json'])
        gcode = formats == ['gcode']
        krl = formats == ['krl']
        fallback_name = 'toolpaths.src' if krl else ('toolpaths.gcode' if gcode else 'toolpaths.json')
        filenames = parameters.get('filename', [fallback_name])
        try:
            if formats not in (['json'], ['gcode'], ['krl']) or any(
                    len(values) != 1 for values in (first_values, last_values, modes, filenames)):
                raise ValueError
            first, last = int(first_values[0]), int(last_values[0])
            if not 1 <= first <= last <= run.layer_count or modes[0] not in ('all', 'current'):
                raise ValueError
        except ValueError:
            self.send_json(400, {'error': '导出的路径层范围无效。'})
            return
        name = filenames[0].replace('\\', '/').rsplit('/', 1)[-1]
        name = ''.join(char for char in name if char.isprintable()).strip()[:512] or fallback_name
        content_type = 'text/plain; charset=utf-8' if gcode or krl else JSON_TYPE
        if gcode or krl:
            format_name = 'KUKA KRL' if krl else 'G-code'
            if first != 1 or last != run.layer_count:
                self.send_json(400, {'error': f'{format_name} 须包含完整打印任务。'})
                return
            try:
                if krl:
                    from robot.robot_krl import normalize_krl_settings

                    robot_values = parameters.get('krl_settings', ['{}'])
                    if len(robot_values) != 1 or len(robot_values[0]) > 8192:
                        raise ValueError('KUKA 设置参数无效。')
                    try:
                        robot_settings = normalize_krl_settings(json.loads(robot_values[0]))
                    except (json.JSONDecodeError, RecursionError) as error:
                        raise ValueError('KUKA 设置须使用有效的 JSON。') from error
                    stem = name[:-4] if name.lower().endswith('.src') else name
                    stem = re.sub(r'[^a-z0-9_]+', '_', stem.lower()).strip('_').removeprefix('print_')
                    module_name = 'print_' + (stem[:18] or 'job')
                    extension, chunks = run.krl(settings, robot_settings, module_name)
                    name = fallback_name = f'{module_name}.{extension}'
                    if extension == 'zip':
                        content_type = 'application/zip'
                else:
                    if not name.lower().endswith('.gcode'):
                        name += '.gcode'
                    chunks = run.gcode(settings)
            except ValueError as error:
                self.send_json(422, {'error': str(error)})
                return
            except OSError as error:
                self.log_error('%s export failed: %s', format_name, error)
                self.send_json(500, {'error': '读取打印路径失败。'})
                return
        else:
            chunks = run.export(first, last, modes[0], settings)
        encoded_name = quote(name, safe='')
        disposition = f"attachment; filename=\"{fallback_name}\"; filename*=UTF-8''{encoded_name}"
        headers = {'Content-Disposition': disposition, 'X-Toolpath-Format': formats[0]}
        self.send_toolpath_stream(chunks, headers, content_type)

    def send_toolpath_stream(self, chunks, headers, content_type=JSON_TYPE):
        self.send_response(200)
        self.send_header('Content-Type', content_type)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Connection', 'close')
        self.close_connection = True
        for key, value in headers.items():
            self.send_header(key, value)
        self.end_headers()
        if self.command != 'HEAD':
            try:
                for chunk in chunks:
                    self.wfile.write(chunk)
            except (BrokenPipeError, ConnectionResetError):
                return
            except OSError as error:
                self.log_error('Path stream failed: %s', error)

    def handle_example(self, query):
        parameters = parse_qs(query, keep_blank_values=True)
        kinds = parameters.get('kind', ['solid'])
        aliases = {
            'solid': 'example_solid',
            'surface': 'example_surface',
            'open': 'example_surface',
            'closed': 'example_solid',
        }
        if len(kinds) != 1 or kinds[0] not in aliases:
            self.send_json(400, {'error': '示例模型类型无效。'})
            return
        model_id = aliases[kinds[0]]
        mesh = example_mesh(EXAMPLE_MODELS[model_id])
        self.send_json(200, {
            'model_id': model_id,
            'filename': EXAMPLE_MODELS[model_id].name,
            'coordinate_system': CAD_COORDINATE_SYSTEM,
            'height_axis': 'Z',
            'positions': mesh.positions.ravel().tolist(),
            'triangles': mesh.triangles.ravel().tolist(),
            'original_vertex_count': mesh.original_vertex_count,
            'boundary_edge_count': mesh.boundary_edge_count,
            'is_open': mesh.boundary_edge_count > 0,
        })

    def handle_thicken_preview(self, query):
        parameters = parse_qs(query, keep_blank_values=True)
        model_id, imported = self.resolve_model(parameters)
        if imported is None:
            return
        if not imported.mesh.boundary_edge_count:
            self.send_json(400, {'error': '封闭实体无需加厚，可直接进入四面体剖分。'})
            return

        thickness = self.parse_positive_float(parameters, 'thickness', DEFAULT_THICKNESS_MM,
                                              '开放网格加厚厚度须为大于 0 的有限数值。')
        if thickness is None:
            return
        try:
            shell = build_printable_solid(imported.mesh, thickness)
        except ValueError as error:
            self.send_json(422, {'error': f'无法生成加厚壳体。{error}'})
            return
        self.send_json(200, {
            'model_id': model_id,
            'filename': imported.filename,
            'coordinate_system': CAD_COORDINATE_SYSTEM,
            'height_axis': 'Z',
            'positions': shell.positions.ravel().tolist(),
            'triangles': shell.triangles.ravel().tolist(),
            'original_vertex_count': shell.original_vertex_count,
            'shell_thickness_mm': thickness,
        })

    def handle_tetrahedralize(self, query):
        parameters = parse_qs(query, keep_blank_values=True)
        model_id, imported = self.resolve_model(parameters)
        if imported is None:
            return

        mesh_size = self.parse_positive_float(parameters, 'mesh_size', 1.0,
                                              '体网格目标边长须大于 0。')
        if mesh_size is None:
            return
        thickness = None
        if imported.mesh.boundary_edge_count:
            thickness = self.parse_positive_float(parameters, 'thickness', DEFAULT_THICKNESS_MM,
                                                  '开放网格加厚厚度须为大于 0 的有限数值。')
            if thickness is None:
                return

        start = perf_counter()
        cache_key = (
            model_id,
            round(mesh_size, 9),
            None if thickness is None else round(thickness, 9),
        )
        with self.server.cache_lock:
            cached = self.server.tetra_preview_cache.get(cache_key)
            if cached is not None:
                self.server.tetra_preview_cache.move_to_end(cache_key)
                self.send_json(200, cached, elapsed_ms=0)
                return
        try:
            with TETRA_FIELD_LOCK:
                with self.server.cache_lock:
                    cached = self.server.tetra_preview_cache.get(cache_key)
                    if cached is not None:
                        self.server.tetra_preview_cache.move_to_end(cache_key)
                        self.send_json(200, cached, elapsed_ms=0)
                        return
                solid = build_printable_solid(imported.mesh, thickness)
                mesh_input = self.use_cached_surface(model_id, solid, mesh_size, thickness)
                volume = mesh_solid(mesh_input, mesh_size, None)
                self.cache_simplified_surface(model_id, mesh_size, thickness, volume)
                _, _, quality = _geometry(volume)
        except (OSError, ValueError, RuntimeError) as error:
            self.log_error('Tetrahedralization failed: %s', error)
            self.send_json(422, {'error': f'四面体划分失败。{error}'})
            return

        payload = {
            'model_id': model_id,
            'filename': imported.filename,
            'coordinate_system': CAD_COORDINATE_SYSTEM,
            'height_axis': 'Z',
            'mesh_size_mm': mesh_size,
            'shell_thickness_mm': thickness,
            'vertex_count': len(volume.positions),
            'tetrahedron_count': len(volume.tetrahedra),
            'quality': quality,
            'surface_simplified': volume.surface_triangles is not None,
            'surface_triangle_count': (
                len(volume.surface_triangles) if volume.surface_triangles is not None else None
            ),
            'retopology': (
                self.retopology_payload(volume.surface_positions, volume.surface_triangles)
                if volume.surface_triangles is not None else None
            ),
            'wireframe': {
                'positions': volume.positions.ravel().tolist(),
                'edges': np.unique(
                    np.sort(
                        volume.tetrahedra[:, [[0, 1], [0, 2], [0, 3], [1, 2], [1, 3], [2, 3]]]
                        .reshape(-1, 2),
                        axis=1,
                    ),
                    axis=0,
                ).ravel().tolist(),
            },
        }
        with self.server.cache_lock:
            cache = self.server.tetra_preview_cache
            cache[cache_key] = payload
            cache.move_to_end(cache_key)
            while len(cache) > 4:
                cache.popitem(last=False)
        self.send_json(200, payload, elapsed_ms=(perf_counter() - start) * 1000)

    def handle_heat_field(self, query):
        parameters = parse_qs(query, keep_blank_values=True)
        modes = parameters.get('mode', ['tetra'])
        if modes != ['tetra']:
            self.send_json(400, {'error': '当前仅支持等值面计算。'})
            return

        model_id, imported = self.resolve_model(
            parameters,
            default='example_solid',
        )
        if imported is None:
            return

        height = self.parse_nonnegative_float(
            parameters, 'height', DEFAULT_HEAT_HEIGHT_MM, '加热高度须为非负的有限数值。'
        )
        if height is None:
            return
        strength = self.parse_optional_float(parameters, 'height_strength', 0, 1,
                                             '高度场强度须在 0 到 1 之间。')
        if strength is False:
            return
        overhang_threshold = self.parse_optional_float(
            parameters,
            'overhang_threshold_deg',
            0,
            90,
            '悬垂阈值须在 0 到 90° 之间。',
        )
        if overhang_threshold is False:
            return
        if overhang_threshold is None:
            overhang_threshold = DEFAULT_OVERHANG_THRESHOLD_DEG
        spacing = self.parse_positive_float(parameters, 'spacing', None, '切片间距须大于 0。')
        if spacing is None and 'spacing' in parameters:
            return
        first_height = self.parse_positive_float(parameters, 'first_layer_height_mm', DEFAULT_FIRST_LAYER_HEIGHT_MM,
                                                 '首层高度须大于 0。')
        if first_height is None:
            return

        mesh_size = self.parse_positive_float(parameters, 'mesh_size', 1.0,
                                              '体网格目标边长须大于 0。')
        if mesh_size is None:
            return
        thickness = None
        if imported.mesh.boundary_edge_count:
            thickness = self.parse_positive_float(parameters, 'thickness', DEFAULT_THICKNESS_MM,
                                                  '开放网格加厚厚度须为大于 0 的有限数值。')
            if thickness is None:
                return

        start = perf_counter()
        try:
            prepared = self.get_tetra_field(model_id, imported, height, mesh_size, thickness)
            field = build_tetra_result(prepared, height, mesh_size, strength if strength is not None else 0,
                                       spacing, first_height, overhang_threshold)
        except (OSError, ValueError, RuntimeError) as error:
            self.log_error('Heat field solve failed: %s', error)
            self.send_json(422, {'error': f'四面体求解失败。{error}'})
            return

        field['first_layer_height_mm'] = first_height
        field['result_type'] = 'surface'
        field['model_id'] = model_id
        field['model_filename'] = imported.filename
        field['model_is_open'] = imported.mesh.boundary_edge_count > 0
        field['shell_thickness_mm'] = thickness
        simplified = self.get_simplified_surface(model_id, mesh_size, thickness)
        if simplified is not None:
            field['retopology'] = self.retopology_payload(*simplified)
        field['slice_run_id'] = token_urlsafe(16)
        if self.command != 'HEAD':
            self.store_slice_run(field)
        self.send_json(200, field, elapsed_ms=(perf_counter() - start) * 1000)

    def store_slice_run(self, field):
        snapshot = slice_snapshot(field)
        if snapshot['byte_size'] > MAX_SLICE_BYTES:
            snapshot = {'size_limited': True, 'byte_size': 0}
        with self.server.cache_lock:
            runs = self.server.slice_runs
            runs[field['slice_run_id']] = snapshot
            byte_size = sum(run['byte_size'] for run in runs.values())
            while len(runs) > MAX_SLICE_RUNS or byte_size > MAX_SLICE_BYTES:
                _, removed = runs.popitem(last=False)
                byte_size -= removed['byte_size']

    def resolve_model(self, parameters, default=None):
        values = parameters.get('model_id', [])
        if values:
            if len(values) != 1 or not values[0]:
                self.send_json(400, {'error': '导入模型编号无效。'})
                return None, None
            model_id = values[0]
        elif default is not None:
            model_id = default
        else:
            self.send_json(400, {'error': '请选择要计算的模型。'})
            return None, None

        if model_id in EXAMPLE_MODELS:
            path = EXAMPLE_MODELS[model_id]
            return model_id, ImportedModel(path.name, example_mesh(path))

        with self.server.upload_lock:
            imported = self.server.uploads.get(model_id)
            if imported is not None:
                self.server.uploads.move_to_end(model_id)
        if imported is None:
            self.send_json(404, {'error': '导入模型已失效，请重新导入 OBJ。'})
            return None, None
        return model_id, imported

    def get_tetra_field(self, model_id, imported, height, mesh_size, thickness):
        key = tetra_key(model_id, height, mesh_size, thickness)
        with self.server.cache_lock:
            cached = self.server.tetra_fields.get(key)
            if cached is not None:
                self.server.tetra_fields.move_to_end(key)
                return cached

        with TETRA_FIELD_LOCK:
            with self.server.cache_lock:
                cached = self.server.tetra_fields.get(key)
                if cached is not None:
                    self.server.tetra_fields.move_to_end(key)
                    return cached
            solid = build_printable_solid(imported.mesh, thickness)
            source_z = float(solid.positions[:, 2].min()) + height
            mesh_input = self.use_cached_surface(model_id, solid, mesh_size, thickness)
            volume = mesh_solid(mesh_input, mesh_size, source_z)
            self.cache_simplified_surface(model_id, mesh_size, thickness, volume)
            prepared = prepare_tetra_field(volume, source_z)

        with self.server.cache_lock:
            fields = self.server.tetra_fields
            fields[key] = prepared
            fields.move_to_end(key)
            while len(fields) > MAX_TETRA_FIELDS:
                fields.popitem(last=False)
        return prepared

    def use_cached_surface(self, model_id, solid, mesh_size, thickness):
        cached = self.get_simplified_surface(model_id, mesh_size, thickness)
        if cached is not None:
            positions, triangles = cached
            return Solid(positions, triangles, solid.original_vertex_count)
        return solid

    def get_simplified_surface(self, model_id, mesh_size, thickness):
        key = ('surface', model_id, float(mesh_size), thickness)
        with self.server.cache_lock:
            cached = self.server.simplified_surfaces.get(key)
            if cached is not None:
                self.server.simplified_surfaces.move_to_end(key)
            return cached

    @staticmethod
    def retopology_payload(positions, triangles):
        return {
            'vertex_count': len(positions),
            'triangle_count': len(triangles),
            'positions': positions.ravel().tolist(),
            'triangles': triangles.ravel().tolist(),
        }

    def cache_simplified_surface(self, model_id, mesh_size, thickness, volume):
        if volume.surface_positions is None or volume.surface_triangles is None:
            return
        key = ('surface', model_id, float(mesh_size), thickness)
        with self.server.cache_lock:
            cache = self.server.simplified_surfaces
            cache[key] = (volume.surface_positions, volume.surface_triangles)
            cache.move_to_end(key)
            while len(cache) > MAX_SIMPLIFIED_SURFACES:
                cache.popitem(last=False)

    def parse_optional_float(self, parameters, name, minimum, maximum, message):
        values = parameters.get(name, [])
        if not values:
            return None
        if len(values) != 1:
            self.send_json(400, {'error': message})
            return False
        try:
            value = float(values[0])
            if not math.isfinite(value) or not minimum <= value <= maximum:
                raise ValueError
        except ValueError:
            self.send_json(400, {'error': message})
            return False
        return value

    def parse_nonnegative_float(self, parameters, name, default, message):
        values = parameters.get(name, [str(default)])
        if len(values) != 1:
            self.send_json(400, {'error': message})
            return None
        try:
            value = float(values[0])
            if not math.isfinite(value) or value < 0:
                raise ValueError
        except ValueError:
            self.send_json(400, {'error': message})
            return None
        return value

    def parse_positive_float(self, parameters, name, default, message):
        values = parameters.get(name, [] if default is None else [str(default)])
        if not values:
            return None
        if len(values) != 1:
            self.send_json(400, {'error': message})
            return None
        try:
            value = float(values[0])
            if not math.isfinite(value) or value <= 0:
                raise ValueError
        except ValueError:
            self.send_json(400, {'error': message})
            return None
        return value

    def send_json(self, status, value, elapsed_ms=None):
        self.send_body(status, encode_json(value), JSON_TYPE, elapsed_ms)

    def send_body(self, status, body, content_type, elapsed_ms=None):
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        if elapsed_ms is not None:
            self.send_header('Server-Timing', f'solve;dur={elapsed_ms:.2f}')
        self.end_headers()
        if self.command != 'HEAD':
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                return


def stop_on_sigterm(_signal, _frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description='Run the local Three.js hybrid slicing viewer.')
    parser.add_argument('--port', type=int, default=os.environ.get('PORT', '8000'))
    args = parser.parse_args()
    signal.signal(signal.SIGTERM, stop_on_sigterm)
    with ThreadingHTTPServer(('127.0.0.1', args.port), ViewerHandler) as server:
        server.upload_lock = Lock()
        server.cache_lock = Lock()
        server.uploads = OrderedDict()
        server.tetra_fields = OrderedDict()
        server.simplified_surfaces = OrderedDict()
        server.tetra_preview_cache = OrderedDict()
        server.slice_runs = OrderedDict()
        server.toolpath_runs = OrderedDict()
        server.toolpath_cache = {}
        server.toolpath_progress = OrderedDict()
        server.progress_lock = Lock()
        server.cancelled_jobs = set()
        print(f'SurfaceSlicer: http://127.0.0.1:{server.server_port}/', flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            return
        finally:
            server.toolpath_runs.clear()
            server.toolpath_cache.clear()
            server.toolpath_progress.clear()
            server.cancelled_jobs.clear()
            server.tetra_preview_cache.clear()


if __name__ == '__main__':
    main()
