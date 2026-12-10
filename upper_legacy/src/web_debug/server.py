"""Local control backend shared by the R1 screen, browser UI and PC UI."""
from __future__ import annotations

import argparse
import json
import mimetypes
import os
import re
import struct
import sys
import threading
import time
import urllib.parse
import urllib.request
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from queue import Empty
from urllib.error import HTTPError, URLError

SRC = Path(__file__).resolve().parents[1]
ROOT = SRC.parent
VENDOR = SRC / 'vendor'
for path in (SRC, VENDOR):
    if path.is_dir() and str(path) not in sys.path:
        sys.path.insert(0, str(path))

import qr_maker  # noqa: E402
from nav import nav_wire as W  # noqa: E402
from nav.nav_map import Field  # noqa: E402
from nav.nav_mission import plan_competition  # noqa: E402
from nav.nav_serial import SerialLink  # noqa: E402
from rk import rk_protocol as R  # noqa: E402

STATIC = Path(__file__).resolve().parent / 'static'
PLAN_SPEED_MM_S = 150
MISSION_PHASES = {
    'connecting', 'align', 'upload', 'starting', 'running', 'stopping',
    'estopping',
}
ARM_OPS = {
    R.OP_HOME, R.OP_MOVE, R.OP_STOP, R.OP_CLEAR, R.OP_SETZERO, R.OP_JOG,
    R.OP_CLEAR_PROTECT, R.OP_TRAVEL_TEST, R.OP_GRIPPER,
    R.OP_GRIPPER_SET, R.OP_GRIPPER_BAUD, R.OP_SET_MPR, R.OP_SET_MAX,
    R.OP_GRIP_ZERO,
}
SAFE_KEY = re.compile(r'^[A-Za-z0-9_]+$')


def _http_bytes(url, timeout=2.0):
    request = urllib.request.Request(
        url, headers={'Accept': 'application/json, image/jpeg, */*'})
    try:
        with urllib.request.urlopen(request, timeout=timeout) as response:
            return response.read(), response.headers, response.status
    except HTTPError as exc:
        body = exc.read()
        try:
            payload = json.loads(body.decode('utf-8', 'replace'))
            error = payload.get('error') or payload
            if isinstance(error, dict):
                message = error.get('message') or json.dumps(
                    error, ensure_ascii=False)
            else:
                message = str(error)
        except Exception:
            message = body.decode('utf-8', 'replace')[:400] or str(exc)
        raise RuntimeError(message) from exc
    except URLError as exc:
        raise RuntimeError(f'无法连接 {url}：{exc.reason}') from exc


def _http_json(url, timeout=2.0):
    raw, _headers, _status = _http_bytes(url, timeout=timeout)
    try:
        return json.loads(raw.decode('utf-8', 'replace'))
    except Exception as exc:
        raise RuntimeError(f'上游接口不是 JSON：{url}') from exc


class Runtime:
    def __init__(self, *, serial_port, baud, board_api, vision_url):
        self.serial_port = str(serial_port or '')
        self.baud = int(baud)
        self.board_api = str(board_api or '').rstrip('/')
        self.vision_url = str(vision_url or '').rstrip('/')
        self._lock = threading.RLock()
        self._closed = threading.Event()
        self.serial = None
        self.serial_owner = ''
        self.field = None
        self.mission = None
        self.zone = None
        self.route_id = 0
        self.plan_revision = 0
        self.phase = 'idle'
        self.error = ''
        self.status = None
        self.rpm = None
        self.debug_state = {}
        self.board_state = {}
        self.board_manifest = {}
        self.board_actions = {}
        self.qr_result = {}
        self.updated = 0.0
        self._stop_emergency = False
        self.events = []
        self._tick_thread = threading.Thread(
            target=self._tick_loop, name='web-runtime', daemon=True)
        self._poll_thread = threading.Thread(
            target=self._poll_upstreams, name='web-upstream', daemon=True)
        self._tick_thread.start()
        self._poll_thread.start()

    def log(self, text):
        with self._lock:
            self.events.append((time.time(), str(text)))
            self.events = self.events[-160:]

    @property
    def mission_active(self):
        return self.phase in MISSION_PHASES

    def plan(self, zone):
        zone = int(zone)
        if zone not in (1, 2):
            raise ValueError('启停区只能是 1 或 2')
        if self.mission_active:
            raise ValueError('比赛任务正在执行，不能重新规划')
        mission = plan_competition(
            Field(), zone, speed=PLAN_SPEED_MM_S)
        if len(mission.route.points) > W.MAX_POINTS:
            raise ValueError('路线超过下位机 512 点上限')
        if any(point.speed > PLAN_SPEED_MM_S for point in mission.route.points):
            raise ValueError('路线速度超过 150 mm/s 上限')
        with self._lock:
            self.field = Field()
            self.mission = mission
            self.zone = zone
            self.plan_revision += 1
            self.phase = 'planned'
            self.error = ''
        self.log(f'启停区{zone}路线规划完成：{len(mission.route.points)}点')
        return self.plan_document()

    def plan_summary(self):
        with self._lock:
            if self.mission is None:
                return {
                    'available': False,
                    'revision': self.plan_revision,
                    'zone': self.zone,
                    'distance_mm': 0,
                    'point_count': 0,
                    'checkpoint_count': 0,
                }
            route = self.mission.route
            return {
                'available': True,
                'revision': self.plan_revision,
                'zone': self.zone,
                'distance_mm': route.distance,
                'point_count': len(route.points),
                'checkpoint_count': len(self.mission.checkpoints),
            }

    def plan_document(self):
        with self._lock:
            if self.mission is None:
                return {'available': False}
            route = self.mission.route
            return {
                'available': True,
                'revision': self.plan_revision,
                'zone': self.zone,
                'distance_mm': route.distance,
                'points': [
                    {'x': p.pose.x, 'y': p.pose.y, 'yaw': p.pose.yaw,
                     'speed': p.speed, 'stop': p.stop}
                    for p in route.points
                ],
                'checkpoints': [
                    {'name': c.name, 'x': c.pose.x, 'y': c.pose.y,
                     'yaw': c.pose.yaw}
                    for c in self.mission.checkpoints
                ],
            }

    def _new_serial_locked(self, owner):
        if not self.serial_port:
            raise ValueError('未配置主控串口')
        if self.serial is None:
            self.serial = SerialLink(self.serial_port)
            self.serial_owner = str(owner)
        return self.serial

    def connect_serial(self, owner='debug'):
        with self._lock:
            link = self._new_serial_locked(owner)
            self.serial_owner = str(owner)
            link.set_velocity(0, 0, 0, False)
            ready = link.is_open()
        if ready:
            self.log(f'{owner}串口已连接：{self.serial_port}')
        else:
            self.log(f'{owner}正在打开串口：{self.serial_port}')
        return {'opened': ready, 'owner': owner}

    def disconnect_serial(self):
        with self._lock:
            link, self.serial = self.serial, None
            self.serial_owner = ''
            if link is not None:
                link.set_velocity(0, 0, 0, False)
        if link is not None:
            link.close()
            self.log('调试串口已断开')
        return {'ok': True}

    def start(self):
        with self._lock:
            if self.mission is None or self.zone is None:
                raise ValueError('请先选择启停区并完成路线规划')
            if self.mission_active:
                raise ValueError('任务已经启动')
            self.phase = 'connecting'
            self.error = ''
            self.route_id = (self.route_id + 1) & 0xFFFF or 1
            link = self._new_serial_locked('screen')
            self.serial_owner = 'screen'
            link.set_velocity(0, 0, 0, False)
            already_open = link.is_open()
        self.log('开始比赛：等待主控串口连接')
        if already_open:
            self._submit_align()
        return {'route_id': self.route_id}

    def stop(self, emergency=False):
        with self._lock:
            link = self.serial
            if link is None:
                raise ValueError('主控串口尚未连接')
            self._stop_emergency = bool(emergency)
            link.set_velocity(0, 0, 0, False)
            link.stop(bool(emergency))
            self.phase = 'estopping' if emergency else 'stopping'
        self.log('急停命令已提交' if emergency else '停止命令已提交')
        return {'ok': True}

    def debug_command(self, kind, body):
        if kind not in ('stop', 'estop') and self.mission_active:
            raise ValueError('比赛主流程运行中，调试控制已锁定')
        with self._lock:
            link = self._new_serial_locked('debug')
            self.serial_owner = 'debug'
        kind = str(kind)
        if kind == 'velocity':
            vx = int(body.get('vx', 0))
            vy = int(body.get('vy', 0))
            yaw = int(body.get('yaw', 0))
            if abs(vx) > 600 or abs(vy) > 600 or abs(yaw) > 360000:
                raise ValueError('速度超限')
            enabled = bool(body.get('enabled', True))
            link.set_velocity(
                vx, vy, yaw, enabled, bool(body.get('estop', False)))
            return {'ok': True, 'lease_s': 0.35}
        if kind == 'arm':
            op = int(body.get('op', 0))
            axis = int(body.get('axis', 0))
            if op not in ARM_OPS or axis not in (0, 1):
                raise ValueError('机械臂动作或轴号超出白名单')
            link.submit_arm(
                op, axis, int(body.get('target_cmm', 0)),
                int(body.get('speed', 0)), int(body.get('accel', 0)),
                int(body.get('goal', 0)))
            return {'ok': True}
        if kind == 'gripper':
            pos = max(0, min(4095, int(body.get('position', 0))))
            speed = max(0, min(65535, int(body.get('speed', 0))))
            link.submit_arm(R.OP_GRIPPER, 0, pos, speed)
            return {'ok': True}
        if kind == 'ops':
            command = str(body.get('command') or '').strip()
            if not command or len(command.encode('ascii', 'ignore')) > R.OPS_CMD_MAX:
                raise ValueError('OPS 命令为空或超过 32 字节')
            link.submit_ops(command)
            return {'ok': True}
        if kind == 'service_reset':
            link.submit_service_reset()
            return {'ok': True}
        if kind == 'motor':
            action = str(body.get('action') or '')
            if action == 'wheel':
                wheel = int(body.get('wheel', 0))
                if wheel not in range(4):
                    raise ValueError('轮号必须是 0..3')
                link.submit_motor_debug(wheel, int(body.get('rpm', 0)))
            elif action == 'all':
                link.submit_motor_debug(-1, int(body.get('rpm', 0)))
            elif action == 'reinit':
                link.submit_motor_reinit()
            elif action == 'clear':
                link.submit_motor_clear()
            elif action == 'position_scale':
                link.submit_position_scale(float(body.get('scale', 1.0)))
            else:
                raise ValueError('未知底盘调试动作')
            return {'ok': True}
        raise ValueError('未知调试命令')

    def _tick_loop(self):
        while not self._closed.wait(0.05):
            self._service_serial()

    def _service_serial(self):
        with self._lock:
            link = self.serial
        if link is None:
            return
        while True:
            try:
                event, value = link.events.get_nowait()
            except Empty:
                break
            if event == 'opened':
                with self._lock:
                    should_start = self.phase == 'connecting'
                if should_start:
                    self._submit_align()
                else:
                    self.log(f'调试串口已打开：{value}')
            elif event == W.ALIGN:
                self._submit_upload()
            elif event == 'upload':
                self._submit_start()
            elif event == W.START:
                with self._lock:
                    self.phase = 'running'
                self.log('下位机已确认启动比赛路线')
            elif event == W.STOP:
                with self._lock:
                    self.phase = 'stopped'
                self.log('下位机已停止')
            elif event == W.ESTOP:
                with self._lock:
                    self.phase = 'estopped'
                self.log('下位机已执行急停')
            elif event == 'stopped':
                with self._lock:
                    self.phase = (
                        'estopped' if self._stop_emergency else 'stopped')
                self.log('下位机已确认停机')
            elif event == 'error':
                with self._lock:
                    if self.phase in MISSION_PHASES:
                        self.phase = 'error'
                    self.error = str(value)
                self.log(f'主控链路错误：{value}')
            elif event == 'closed':
                with self._lock:
                    if self.phase in MISSION_PHASES:
                        self.phase = 'disconnected'
                    if self.serial is link:
                        self.serial = None
                        self.serial_owner = ''
                self.log('主控串口已关闭')
        status, rpm, updated = link.snapshot()
        debug = link.debug_snapshot()
        with self._lock:
            self.debug_state = debug
            if status is not None:
                self.status, self.rpm, self.updated = status, rpm, updated
                if status.state == W.DONE:
                    self.phase = 'done'
                elif status.state == W.ERROR:
                    self.phase = 'error'
                    self.error = W.error_text(status.error)

    def _submit_align(self):
        with self._lock:
            if self.field is None or self.zone is None:
                return
            pose = self.field.start(self.zone)
            self.phase = 'align'
            link = self.serial
        if link:
            link.submit(
                W.ALIGN,
                struct.pack(
                    '<HHi', round(pose.x), round(pose.y),
                    round(pose.yaw * 1000)))

    def _submit_upload(self):
        with self._lock:
            self.phase = 'upload'
            link, mission, route_id = self.serial, self.mission, self.route_id
        if link and mission:
            link.submit('upload', mission.route.points, route_id)
            self.log('起点对齐完成，开始上传路线')

    def _submit_start(self):
        with self._lock:
            self.phase = 'starting'
            link, route_id = self.serial, self.route_id
        if link:
            link.submit(W.START, struct.pack('<H', route_id))
            self.log('路线已提交，开始启动')

    def _poll_upstreams(self):
        last_manifest = 0.0
        while not self._closed.wait(0.5):
            if self.board_api:
                try:
                    data = _http_json(self.board_api + '/state')
                    if isinstance(data, dict):
                        with self._lock:
                            self.board_state = data.get('data') or data
                except Exception:
                    pass
                if time.monotonic() - last_manifest > 10.0:
                    last_manifest = time.monotonic()
                    try:
                        data = _http_json(self.board_api + '/manifest', 3.0)
                        with self._lock:
                            self.board_manifest = data
                    except Exception:
                        pass
                    try:
                        data = _http_json(self.board_api + '/actions', 3.0)
                        with self._lock:
                            self.board_actions = data
                    except Exception:
                        pass
            if self.vision_url:
                try:
                    qr = _http_json(self.vision_url + '/qr/result')
                    if isinstance(qr, dict):
                        with self._lock:
                            self.qr_result = qr
                except Exception:
                    pass

    def board_action(self, feature, action, query=None):
        feature = str(feature or '')
        action = str(action or '')
        if not SAFE_KEY.fullmatch(feature) or not SAFE_KEY.fullmatch(action):
            raise ValueError('板端接口名称非法')
        if not self.board_api:
            raise ValueError('未配置 R1 视觉服务')
        url = f'{self.board_api}/{feature}/{action}'
        clean = {
            str(k): str(v) for k, v in (query or {}).items()
            if SAFE_KEY.fullmatch(str(k))
        }
        if clean:
            url += '?' + urllib.parse.urlencode(clean)
        return _http_json(url, timeout=12.0)

    def board_preview(self, feature, query):
        if not SAFE_KEY.fullmatch(str(feature or '')):
            raise ValueError('预览接口名称非法')
        if not self.board_api:
            raise ValueError('未配置 R1 视觉服务')
        url = f'{self.board_api}/{feature}/preview'
        if query:
            url += '?' + query
        return _http_bytes(url, timeout=15.0)

    def snapshot(self):
        with self._lock:
            status = None
            if self.status is not None:
                status = {
                    'state': self.status.state,
                    'error': self.status.error,
                    'flags': self.status.flags,
                    'identifier': self.status.identifier,
                    'index': self.status.index,
                    'count': self.status.count,
                    'x': self.status.x,
                    'y': self.status.y,
                    'yaw': self.status.yaw,
                    'uptime': self.status.uptime,
                    'ops_ready': self.status.ops_ready,
                    'pose_valid': self.status.pose_valid,
                    'motor_ready': self.status.motor_ready,
                    'stopped': self.status.stopped,
                    'estop': self.status.estop,
                }
            return {
                'phase': self.phase,
                'error': self.error,
                'zone': self.zone,
                'route_id': self.route_id,
                'plan': self.plan_summary(),
                'status': status,
                'rpm': list(self.rpm or (None, None, None, None)),
                'debug': self.debug_state,
                'board': self.board_state,
                'qr': self.qr_result,
                'events': list(self.events[-60:]),
                'serial_port': self.serial_port,
                'serial_open': bool(self.serial and self.serial.is_open()),
                'control_owner': self.serial_owner,
            }

    def close(self):
        self._closed.set()
        with self._lock:
            link, self.serial = self.serial, None
        if link is not None:
            try:
                link.close()
            except Exception:
                pass


class Handler(BaseHTTPRequestHandler):
    runtime: Runtime

    def log_message(self, fmt, *args):
        return

    def _send_json(self, data, status=200):
        raw = json.dumps(data, ensure_ascii=False).encode('utf-8')
        self.send_response(status)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(raw)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(raw)

    def _send_bytes(self, raw, content_type, status=200, headers=None):
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(raw)))
        self.send_header('Cache-Control', 'no-store')
        for key, value in (headers or {}).items():
            self.send_header(key, value)
        self.end_headers()
        self.wfile.write(raw)

    def _body_json(self):
        size = int(self.headers.get('Content-Length') or 0)
        if size <= 0 or size > 1024 * 1024:
            return {}
        return json.loads(self.rfile.read(size).decode('utf-8'))

    def do_GET(self):
        url = urllib.parse.urlsplit(self.path)
        query = urllib.parse.parse_qs(url.query, keep_blank_values=True)
        flat = {key: values[-1] for key, values in query.items()}
        try:
            if url.path == '/api/state':
                self._send_json(self.runtime.snapshot())
                return
            if url.path == '/api/plan':
                self._send_json({
                    'ok': True,
                    'plan': self.runtime.plan_document(),
                })
                return
            if url.path in ('/api/board/manifest', '/api/board/actions'):
                key = ('board_manifest' if url.path.endswith('manifest')
                       else 'board_actions')
                with self.runtime._lock:
                    data = getattr(self.runtime, key)
                if not data:
                    suffix = '/manifest' if key == 'board_manifest' else '/actions'
                    data = _http_json(
                        self.runtime.board_api + suffix, timeout=5.0)
                self._send_json(data)
                return
            if url.path.startswith('/api/board/action/'):
                parts = url.path.strip('/').split('/')
                if len(parts) != 5:
                    raise ValueError('板端动作路径无效')
                self._send_json(self.runtime.board_action(
                    parts[3], parts[4], flat))
                return
            if url.path.startswith('/api/board/preview/'):
                feature = url.path.rsplit('/', 1)[-1]
                raw, headers, status = self.runtime.board_preview(
                    feature, url.query)
                meta = headers.get('X-Preview-Meta')
                self._send_bytes(
                    raw, headers.get('Content-Type', 'image/jpeg'), status,
                    {'X-Preview-Meta': meta} if meta else None)
                return
            if url.path == '/api/vision/stream':
                self._proxy_stream(url.query)
                return
            if url.path == '/api/tools/qr.png':
                code = flat.get('code', '156+123+516+231')
                ok, errors, _notes = qr_maker.validate(code)
                if not ok:
                    raise ValueError('；'.join(errors))
                px = max(256, min(2048, int(flat.get('px', '945'))))
                grid = qr_maker.encode(
                    code,
                    ec=flat.get('ec', 'M'),
                    version=int(flat['version']) if flat.get('version') else None,
                    mask=int(flat['mask']) if flat.get('mask') else None,
                )
                self._send_bytes(
                    qr_maker.qr_png(grid, px=px), 'image/png')
                return
            if url.path == '/api/tools/qr.pdf':
                code = flat.get('code', '156+123+516+231')
                ok, errors, _notes = qr_maker.validate(code)
                if not ok:
                    raise ValueError('；'.join(errors))
                grid = qr_maker.encode(code, ec='M')
                self._send_bytes(
                    qr_maker.board_pdf(grid), 'application/pdf',
                    headers={'Content-Disposition':
                             'attachment; filename="competition-task.pdf"'})
                return
            if url.path == '/api/tools/qr/info':
                code = flat.get('code', '156+123+516+231')
                ok, errors, notes = qr_maker.validate(code)
                info = qr_maker.encode_info(code) if ok else {}
                self._send_json({
                    'ok': ok, 'code': code, 'errors': errors,
                    'notes': notes, 'description': qr_maker.describe(code),
                    'info': info,
                })
                return
            if url.path == '/api/health':
                self._send_json({'ok': True, 'pid': os.getpid()})
                return
            rel = 'index.html' if url.path in ('', '/') else url.path.lstrip('/')
            file = (STATIC / rel).resolve()
            if STATIC.resolve() not in file.parents or not file.is_file():
                self.send_error(HTTPStatus.NOT_FOUND)
                return
            raw = file.read_bytes()
            ctype = mimetypes.guess_type(str(file))[0] or 'application/octet-stream'
            self._send_bytes(
                raw, ctype + ('; charset=utf-8'
                              if ctype.startswith('text/') else ''))
        except Exception as exc:
            self._send_json({'ok': False, 'error': str(exc)}, 400)

    def do_POST(self):
        url = urllib.parse.urlsplit(self.path)
        try:
            body = self._body_json()
            if url.path == '/api/screen/plan':
                self._send_json({
                    'ok': True,
                    'plan': self.runtime.plan(body.get('zone')),
                })
            elif url.path == '/api/screen/start':
                self._send_json({'ok': True, **self.runtime.start()})
            elif url.path == '/api/control/connect':
                self._send_json({
                    'ok': True,
                    **self.runtime.connect_serial('debug'),
                })
            elif url.path == '/api/control/disconnect':
                self._send_json({
                    'ok': True, **self.runtime.disconnect_serial()})
            elif url.path == '/api/control/stop':
                self._send_json({
                    'ok': True, **self.runtime.stop(False)})
            elif url.path == '/api/control/estop':
                self._send_json({
                    'ok': True, **self.runtime.stop(True)})
            elif url.path.startswith('/api/control/'):
                kind = url.path.rsplit('/', 1)[-1]
                self._send_json({
                    'ok': True,
                    **self.runtime.debug_command(kind, body),
                })
            elif url.path.startswith('/api/board/action/'):
                parts = url.path.strip('/').split('/')
                if len(parts) != 5:
                    raise ValueError('板端动作路径无效')
                query = {k: v for k, v in body.items() if v is not None}
                self._send_json(self.runtime.board_action(
                    parts[3], parts[4], query))
            else:
                self.send_error(HTTPStatus.NOT_FOUND)
        except Exception as exc:
            self._send_json({'ok': False, 'error': str(exc)}, 400)

    def _proxy_stream(self, query):
        if not self.runtime.vision_url:
            self.send_error(
                HTTPStatus.SERVICE_UNAVAILABLE,
                'Vision stream URL is not configured')
            return
        target = self.runtime.vision_url + '/stream'
        if query:
            target += '?' + query
        try:
            upstream = urllib.request.urlopen(target, timeout=10)
        except Exception as exc:
            self.send_error(HTTPStatus.BAD_GATEWAY, str(exc))
            return
        try:
            self.send_response(200)
            self.send_header(
                'Content-Type',
                upstream.headers.get(
                    'Content-Type',
                    'multipart/x-mixed-replace; boundary=frame'))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            while True:
                chunk = upstream.read(32768)
                if not chunk:
                    break
                self.wfile.write(chunk)
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, TimeoutError):
            pass
        finally:
            upstream.close()


def _default_serial():
    return os.environ.get(
        'UPPER_SERIAL_PORT', '/dev/ttyS7' if os.name != 'nt' else 'COM3')


def main(argv=None):
    parser = argparse.ArgumentParser(description='Smart transport web debug UI')
    parser.add_argument('--host', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=8088)
    parser.add_argument('--serial-port', default=_default_serial())
    parser.add_argument('--baud', type=int, default=int(os.environ.get(
        'UPPER_SERIAL_BAUD', '460800')))
    parser.add_argument('--board-api', default=os.environ.get(
        'R1_BOARD_API', 'http://127.0.0.1:8091/api/v3'))
    parser.add_argument('--vision-url', default=os.environ.get(
        'R1_VISION_URL', 'http://127.0.0.1:8090'))
    parser.add_argument('--selftest', action='store_true')
    args = parser.parse_args(argv)
    if args.selftest:
        for zone in (1, 2):
            mission = plan_competition(
                Field(), zone, speed=PLAN_SPEED_MM_S)
            assert mission.route.points
            assert len(mission.route.points) <= W.MAX_POINTS
            assert max(
                point.speed for point in mission.route.points
            ) <= PLAN_SPEED_MM_S
        png = qr_maker.qr_png(qr_maker.encode('156+123+516+231'))
        assert png.startswith(b'\x89PNG\r\n\x1a\n')
        assert len(png) > 500
        print('PASS web backend planning, state split and QR selftest')
        return 0
    runtime = Runtime(
        serial_port=args.serial_port, baud=args.baud,
        board_api=args.board_api, vision_url=args.vision_url)
    Handler.runtime = runtime
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.daemon_threads = True
    print(f'web debug listening on http://{args.host}:{args.port}', flush=True)
    try:
        server.serve_forever()
    finally:
        server.shutdown()
        runtime.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
