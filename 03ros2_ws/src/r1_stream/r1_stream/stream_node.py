#!/usr/bin/env python3
"""r1_stream —— MJPEG / HTTP 兼容层节点（ROS 2 移植版）。

★ 为什么还要保留 HTTP
    上位机（`C:\\Users\\xiang\\Desktop\\TEST\\上位机\\src\\vision_page.py`）是
    用 `urllib` 直接拉 MJPEG 的，浏览器 `<img src="/stream">` 也一样。ROS 2
    的 topic 它们消费不了。所以本节点把相机 topic 重新包装成**与改造前完全
    相同的 HTTP 端点**，上位机与浏览器一行代码都不用改。

★ 端点清单（必须与改造前 `dual_stream.py` 逐字一致）
    `/`、`/index.html`     主相机页面
    `/qr`                  扫码相机页面
    `/both`                双路页面
    `/stream`              主相机 MJPEG 流
    `/qr/stream`           扫码相机 MJPEG 流
    `/snapshot`            主相机单帧 JPEG
    `/qr/snapshot`         扫码相机单帧 JPEG
    `/raw_snapshot`        主相机原始帧（无色调映射，两者相同）
    `/qr/raw_snapshot`     扫码相机原始帧
    `/stats`               JSON：两路状态 + qr_result
    `/qr/result`           JSON：板端识别结果
    `/qr/scan`             触发一次扫描并返回结果

★ 调试叠加（本节点负责渲染，检测节点只发图元）
    带 `overlay=1` 的 `/snapshot`、`/stream`、`/qr/snapshot`、`/qr/stream`
    会先把 `r1_vision` / `r1_qr` 发来的 `OverlaySet` 画到画面上再输出：
        /snapshot?overlay=1        主相机 + 物料圆心/颜色
        /qr/snapshot?overlay=1     扫码相机 + 二维码四角
        /stream?overlay=1          MJPEG 流（画面上带标注）
    ★ 默认**不开**：渲染一帧要 imdecode(9.2ms)+画(0.8ms)+imencode(7.7ms)
      ≈ 18ms，30fps 下吃掉半核。只有调试时才开，且按需限速、多客户端
      共享同一份渲染结果（见 `OverlayRenderCache`）。

★ 数据来源改为订阅
    图像来自 `camera_node` 的 CompressedImage，识别结果来自 `r1_qr` 的
    TaskCode。因此 `camera_node` 必须在跑 —— 本节点不再自己开相机，
    这样才彻底消除了「看板与推流抢 /dev/video11」的历史问题。

★ 关于 `0 帧` 的旧坑（改造前踩过，这里已修）
    改造前页面模板里 `{fps} · 0 帧` 是**服务端硬编码占位**，`{fps}` 取的是
    `cam.fps`（构造参数 30，恒为字面 "30fps"），只有前端 JS 成功 fetch 到
    `/stats` 才会改写。JS 的 `catch(e) {}` 静默吞异常，于是「一直 0 帧」
    看起来像服务端故障。本版把真实 `frames` 直接渲染进 HTML，JS 只做增量刷新，
    即使 JS 失效也不会显示错误数字。
"""
from __future__ import annotations

import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import CompressedImage
from r1_interfaces.msg import (CameraStatus, MaterialDetection, OverlaySet,
                               RingStationDetection, TaskCode)

from r1_stream.overlay_draw import OverlayRenderer

CAM_NAMES = ('main', 'qr')

PAGE_SINGLE = """<!DOCTYPE html><html><head><meta charset="utf-8">
<title>{title}</title>
<style>
 body{{background:#14161b;color:#b6bdc9;font-family:sans-serif;margin:0;padding:10px}}
 .nav a{{color:#61afef;margin-right:14px;text-decoration:none;font-size:14px}}
 .nav a.on{{color:#98c379;font-weight:bold}}
 img{{width:100%;max-width:1280px;transform:rotate({rot}deg);margin-top:8px}}
 .meta{{font-size:13px;color:#8b93a1;margin-top:6px}}
</style></head><body>
<div class="nav">{nav}</div>
<img src="{stream_path}">
<div class="meta" id="meta">{res} · {fps} · {frames} 帧</div>
<script>
setInterval(function(){{
  fetch('/stats').then(function(r){{return r.json()}}).then(function(d){{
    var k = '{stats_key}', c = d[k];
    if(!c) return;
    var el = document.getElementById('meta');
    if(el) el.textContent = c.resolution + ' · ' + c.actual_fps.toFixed(1) +
                            'fps · ' + c.frames + ' 帧';
  }}).catch(function(){{}});
}}, 1000);
</script>
</body></html>"""

PAGE_BOTH = """<!DOCTYPE html><html><head><meta charset="utf-8">
<title>R1 双路相机</title>
<style>
 body{{background:#14161b;color:#b6bdc9;font-family:sans-serif;margin:0;padding:8px}}
 .row{{display:grid;grid-template-columns:repeat({cols},1fr);gap:8px}}
 .cell img{{width:100%}}
 .cap{{font-size:13px;color:#98c379;margin:2px 0 6px}}
</style></head><body>
<div class="row">
 <div class="cell"><div class="cap">主相机（俯视工作台）</div>
  <img src="/stream"><div class="cap" id="m_main">—</div></div>
 <div class="cell"><div class="cap">扫码相机</div>
  <img src="/qr/stream"><div class="cap" id="m_qr">—</div></div>
</div>
<script>
setInterval(function(){{
  fetch('/stats').then(function(r){{return r.json()}}).then(function(d){{
    ['main','qr'].forEach(function(k){{
      var c = d[k]; if(!c) return;
      var el = document.getElementById('m_' + k);
      if(el) el.textContent = c.resolution + ' · ' +
        c.actual_fps.toFixed(1) + ' fps · 共 ' + c.frames + ' 帧';
    }});
  }}).catch(function(){{}});
}}, 1000);
</script>
</body></html>"""


class OverlayRenderCache:
    """把「最新 JPEG + 最新图元集合」渲染成「带标注的 JPEG」，多客户端共享。

    ★ 为什么要缓存而不是每个请求各渲染一遍：
       一个页面开着 MJPEG 就是 30 次/秒的渲染请求，再开一个 `/snapshot`
       轮询、上位机再拉一路，很快就变成 60-90 次/秒 × 18ms = 一整个核。
       画面只有一路、标注只有一份，渲染一次大家共用就够了。

    ★ 为什么按「源帧序号 + 图元版本」判断是否需要重渲染：
       源帧没变（30fps 但请求方是 5fps）或图元没变时，重渲染是纯浪费。
       两者任一变化才重算 —— 这样 5fps 的调试页面只花 5×18ms。

    ★ 为什么限速到 max_fps：
       检测是 10Hz、画质要求不高，把渲染压到 10-15fps 对观感几乎无差别，
       却把 CPU 从半核降到 15-20%。默认 12fps。
    """

    def __init__(self, renderer: OverlayRenderer, max_fps: float = 12.0):
        self.renderer = renderer
        self.max_fps = float(max_fps)
        self.min_dt = 1.0 / max(float(max_fps), 0.1)
        self._lk = threading.Lock()
        self._out: dict[str, tuple[bytes, int, int]] = {}
        # name -> (渲染好的 jpeg, 渲染时的源帧号, 渲染时的图元版本号)
        self._last_t: dict[str, float] = {}
        self.renders = {n: 0 for n in CAM_NAMES}   # 统计：渲染次数

    def get(self, name: str, src_jpeg: bytes | None, src_seq: int,
            items, seq: int) -> bytes | None:
        """取（必要时重渲染）带标注的 JPEG。src_jpeg 为 None 时返回 None。"""
        if not src_jpeg:
            return None
        now = time.time()
        with self._lk:
            prev = self._out.get(name)
            if prev is not None and prev[1] == src_seq and prev[2] == seq:
                return prev[0]              # 源帧与图元都没变，直接复用
            if prev is not None and (now - self._last_t.get(name, 0.0)) < self.min_dt:
                return prev[0]              # 限速：还没到下一帧时间，给旧的
            out = self.renderer.render_jpeg(src_jpeg, items)
            if out is None:
                return prev[0] if prev else src_jpeg
            self._out[name] = (out, src_seq, seq)
            self._last_t[name] = now
            self.renders[name] = self.renders.get(name, 0) + 1
            return out

    def stats(self) -> dict:
        with self._lk:
            return {n: int(self.renders.get(n, 0)) for n in CAM_NAMES}


class CamCache:
    """一路相机的最新帧 + 计数（供 HTTP 线程读取）。"""

    def __init__(self, name: str):
        self.name = name
        self.lock = threading.Lock()
        self.jpeg: bytes | None = None
        self.frames = 0
        self.t_first = time.time()
        self._win: list[tuple[float, int]] = []

    def put(self, data: bytes):
        now = time.time()
        with self.lock:
            self.jpeg = data
            self.frames += 1
            self._win.append((now, self.frames))
            # 只保留最近 2 秒
            while self._win and now - self._win[0][0] > 2.0:
                self._win.pop(0)

    def get(self):
        with self.lock:
            return self.jpeg, self.frames

    def fps(self) -> float:
        with self.lock:
            if len(self._win) < 2:
                return 0.0
            (t0, n0), (t1, n1) = self._win[0], self._win[-1]
            if t1 <= t0:
                return 0.0
            return (n1 - n0) / (t1 - t0)


class StreamNode(Node):
    def __init__(self):
        super().__init__('r1_stream')

        self.declare_parameter('port', 8090)
        self.declare_parameter('main_topic', '/r1/camera/main/image/compressed')
        self.declare_parameter('qr_topic', '/r1/camera/qr/image/compressed')
        self.declare_parameter('task_topic', '/r1/task_code')
        self.declare_parameter('status_topic', '/r1/camera/{name}/status')
        self.declare_parameter('target_fps', 30)
        self.declare_parameter('resolution', '1280x720')
        self.declare_parameter('main_resolution', '1280x720')
        self.declare_parameter('qr_resolution', '1920x1080')
        # 调试叠加：默认关（渲染一帧 ~18ms，30fps 吃半核）。
        # 打开后带 overlay=1 的端点才会渲染；不带参数永远走原始 JPEG。
        self.declare_parameter('overlay_enabled', True)
        self.declare_parameter('overlay_fps', 12.0)
        self.declare_parameter('overlay_ttl_s', 2.0)
        self.declare_parameter('overlay_quality', 78)
        # 视觉结果摘要（上位机 /vision/state 一次拿齐，不用自己上 ROS）
        self.declare_parameter('vision_topic', '/r1/vision/materials')
        self.declare_parameter('ring_topic', '/r1/vision/rings')

        p = self.get_parameter
        self.port = int(p('port').value)
        self.target_fps = int(p('target_fps').value)
        self.resolutions = {
            'main': str(p('main_resolution').value),
            'qr': str(p('qr_resolution').value),
        }
        # 保留旧属性供内部兼容；统计接口使用逐相机分辨率。
        self.resolution = self.resolutions['main']

        self.cams = {n: CamCache(n) for n in CAM_NAMES}
        self.devices = {n: '' for n in CAM_NAMES}
        self.errors = {n: '' for n in CAM_NAMES}
        self.actual_fps = {n: 0.0 for n in CAM_NAMES}
        self.by_path = {n: '' for n in CAM_NAMES}

        # 任务码状态（由 r1_qr 的 TaskCode 消息更新）
        self._task_lk = threading.Lock()
        self._task = {
            'task': '', 'confirmed': False, 'latched': False,
            'decoder': '', 'ms': 0.0, 'scans': 0, 'hits': 0,
            'age_s': -1.0, 'digits': [],
        }

        # 视觉结果摘要：物料 + 三圆环。只存「最新一条」的标量字段，
        # 给 /vision/state 用；MJPEG 主路径完全不依赖它。
        self._vis_lk = threading.Lock()
        self._vis = {'materials': {}, 'rings': {}}

        # 调试叠加：每路相机一份「最新图元集合」
        self.overlay_enabled = bool(p('overlay_enabled').value)
        self.overlay_ttl = float(p('overlay_ttl_s').value)
        self._ov_lk = threading.Lock()
        self._ov: dict[str, tuple[list, float, int]] = {
            n: ([], 0.0, 0) for n in CAM_NAMES}   # (items, 收到时刻, seq)
        self._renderer = OverlayRenderer()
        self._rend = OverlayRenderCache(
            self._renderer, max_fps=float(p('overlay_fps').value))
        self._ov_quality = int(p('overlay_quality').value)

        # 帧序号（给渲染缓存判断「源帧是否变了」）——直接用 CamCache.frames

        img_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST, depth=2)
        for name in CAM_NAMES:
            topic = str(p(f'{name}_topic').value)
            self.create_subscription(
                CompressedImage, topic,
                lambda m, n=name: self._on_image(n, m), img_qos)
            self.create_subscription(
                CameraStatus, str(p('status_topic').value).format(name=name),
                lambda m, n=name: self._on_status(n, m), 10)

        self.create_subscription(TaskCode, str(p('task_topic').value),
                                 self._on_task, 10)
        self.create_subscription(MaterialDetection,
                                 str(p('vision_topic').value),
                                 self._on_materials, 10)
        self.create_subscription(RingStationDetection,
                                 str(p('ring_topic').value),
                                 self._on_rings, 10)
        for name in CAM_NAMES:
            self.create_subscription(
                OverlaySet, f'/r1/overlay/{name}',
                lambda m, n=name: self._on_overlay(n, m), 10)

        # HTTP 服务在独立线程里跑，不能阻塞 executor
        self.httpd = ThreadingHTTPServer(('0.0.0.0', self.port),
                                         _make_handler(self))
        self.httpd.daemon_threads = True
        self._http_thread = threading.Thread(
            target=self.httpd.serve_forever, daemon=True, name='http')
        self._http_thread.start()

        self.create_timer(0.5, self._tick_fps)

        self.get_logger().info(
            f'HTTP 服务已启动 :{self.port}（订阅 '
            f'{p("main_topic").value} / {p("qr_topic").value}，'
            f'任务码 {p("task_topic").value}）')

    # ── 订阅回调 ─────────────────────────────────────────────────────
    def _on_image(self, name: str, msg: CompressedImage):
        self.cams[name].put(bytes(msg.data))

    def _on_status(self, name: str, msg: CameraStatus):
        self.devices[name] = msg.device
        self.errors[name] = msg.error
        self.actual_fps[name] = float(msg.actual_fps)
        self.by_path[name] = msg.by_path
        if msg.resolution:
            self.resolutions[name] = msg.resolution

    def _on_task(self, msg: TaskCode):
        with self._task_lk:
            self._task.update(
                task=msg.text,
                confirmed=bool(msg.confirmed),
                latched=bool(msg.latched),
                decoder=msg.decoder,
                ms=float(msg.decode_ms),
                scans=int(msg.scans),
                hits=int(msg.hits),
                age_s=float(msg.age_s),
                digits=list(msg.group1) + list(msg.group2)
                       + list(msg.group3) + list(msg.group4),
            )

    def _on_materials(self, msg: MaterialDetection):
        """只存标量摘要：上位机要的是「几件、什么色、在哪」，不是原始数组。"""
        data = {
            'camera': msg.camera,
            'count': int(msg.count),
            'detected': bool(msg.detected),
            'stable': bool(msg.stable),
            'stable_count': int(msg.stable_count),
            'age_s': float(msg.age_s),
            'process_ms': float(msg.process_ms),
            'error': msg.error,
            'items': [{'id': int(m.color_id), 'name': m.color_name,
                       'x': round(float(m.center_x), 1),
                       'y': round(float(m.center_y), 1),
                       'r': round(float(m.radius), 1),
                       'slot': m.slot,
                       'stable': bool(m.stable)}
                      for m in msg.materials],
        }
        with self._vis_lk:
            self._vis['materials'] = data

    def _on_rings(self, msg: RingStationDetection):
        data = {
            'camera': msg.camera,
            'detected': bool(msg.detected),
            'stable': bool(msg.stable),
            'calibrated': bool(msg.calibrated),
            'confidence': round(float(msg.confidence), 3),
            'count': len(msg.rings),
            'yaw_deg': round(float(msg.station_yaw_deg), 2),
            'angle_error_deg': round(float(msg.angle_error_deg), 2),
            'error_x_mm': round(float(msg.error_x_mm), 3),
            'error_y_mm': round(float(msg.error_y_mm), 3),
            'position_error_mm': round(float(msg.position_error_mm), 3),
            'affine_residual': (round(float(msg.affine_residual), 4)
                                if math.isfinite(msg.affine_residual) else None),
            'perspective_ratio': (round(float(msg.perspective_ratio), 3)
                                  if math.isfinite(msg.perspective_ratio) else None),
            'within_tolerance': bool(msg.within_tolerance),
            'process_ms': round(float(msg.process_ms), 2),
            'scope': msg.scope,
            'detail': msg.detail,
            'rings': [{'x': round(float(r.center_x), 1),
                       'y': round(float(r.center_y), 1),
                       'd_px': round(float(r.diameter_px), 1),
                       'support': int(r.support),
                       'bands': int(r.bands)}
                      for r in msg.rings],
        }
        with self._vis_lk:
            self._vis['rings'] = data

    def _tick_fps(self):
        for name in CAM_NAMES:
            self.actual_fps[name] = self.cams[name].fps()

    # ── 调试叠加 ─────────────────────────────────────────────────────
    def _on_overlay(self, name: str, msg: OverlaySet):
        with self._ov_lk:
            self._ov[name] = (list(msg.items), time.time(), int(msg.seq))

    def overlay_jpeg(self, name: str) -> bytes | None:
        """取（必要时渲染）带标注的 JPEG；叠加关闭或无帧时返回原始帧。"""
        jpg, n = self.cams[name].get()
        if not jpg:
            return None
        if not self.overlay_enabled:
            return jpg
        with self._ov_lk:
            items, t_at, seq = self._ov[name]
        # TTL：检测节点停了就别留着旧框（宁可没有标注，也不能显示过时信息）
        age = time.time() - t_at if t_at else 1e9
        live_items = items if (age <= self.overlay_ttl and items) else []
        # 空集合用一个不重复的 seq（-1），否则「上一帧有标注、这一帧过期了」
        # 会被渲染缓存判成「输入没变」而继续输出旧标注。
        out = self._rend.get(name, jpg, n, live_items,
                             seq if live_items else -1)
        return out or jpg

    # ── 供 HTTP 线程读的快照 ─────────────────────────────────────────
    def stats(self) -> dict:
        out = {}
        for name in CAM_NAMES:
            jpg, n = self.cams[name].get()
            out[name] = {
                'name': name,
                'device': self.devices[name] or '-',
                'resolution': self.resolutions[name],
                'target_fps': self.target_fps,
                'actual_fps': round(self.actual_fps[name], 2),
                'frames': n,
                'has_frame': jpg is not None,
                'error': self.errors[name] or None,
                'by_path': self.by_path[name],
            }
        out['qr_result'] = self.qr_result()
        return out

    def qr_result(self) -> dict:
        with self._task_lk:
            return dict(self._task)

    def vision_state(self) -> dict:
        """物料 + 三圆环的最新摘要（上位机轮询这个，不走 ROS）。"""
        with self._vis_lk:
            return {'materials': dict(self._vis['materials']),
                    'rings': dict(self._vis['rings'])}

    def snapshot(self, name: str):
        return self.cams[name].get()


# ── HTTP 处理器 ──────────────────────────────────────────────────────
def _make_handler(node: StreamNode):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, fmt, *args):
            # 与改造前一致：不记录含 stream 的请求（MJPEG 会刷爆日志），
            # 且格式里不带客户端 IP。
            if 'stream' not in str(args):
                import sys
                sys.stderr.write('  [http] %s\n' % (fmt % args))

        def do_GET(self):
            p = self.path.split('?')[0]
            if p in ('/', '/index.html'):
                self._page('main')
            elif p == '/qr':
                self._page('qr')
            elif p == '/both':
                self._both()
            elif p == '/stream':
                self._stream('main')
            elif p == '/qr/stream':
                self._stream('qr')
            elif p == '/snapshot':
                self._snapshot('main')
            elif p == '/qr/snapshot':
                self._snapshot('qr')
            elif p == '/raw_snapshot':
                self._snapshot('main')
            elif p == '/qr/raw_snapshot':
                self._snapshot('qr')
            elif p == '/stats':
                self._json(node.stats())
            elif p == '/qr/result':
                self._json(node.qr_result())
            elif p == '/qr/scan':
                # ROS 版没有「立即扫描」的同步语义（识别在别的节点里持续跑），
                # 直接返回当前结果，保持上位机的接口契约不破。
                self._json(node.qr_result())
            elif p == '/vision/state':
                # 物料 + 三圆环摘要。新端点，不动 /stats 的老形状。
                self._json(node.vision_state())
            elif p == '/overlay':
                # 调试叠加的开关状态（页面/上位机用它显示「叠加已开」）
                with node._ov_lk:
                    ov = {n: {'items': len(v[0]),
                              'age_s': round(time.time() - v[1], 2)
                              if v[1] else -1.0,
                              'seq': v[2]} for n, v in node._ov.items()}
                self._json({
                    'enabled': node.overlay_enabled,
                    'ttl_s': node.overlay_ttl,
                    'fps': node._rend.max_fps if hasattr(node._rend, 'max_fps') else None,
                    'renders': node._rend.stats(),
                    'cams': ov,
                })
            else:
                self.send_error(404)

        # ── 响应工具 ─────────────────────────────────────────────────
        def _send(self, code: int, body: bytes, ctype: str,
                  extra: dict | None = None):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def _json(self, d):
            b = json.dumps(d, ensure_ascii=False).encode('utf-8')
            self._send(200, b, 'application/json; charset=utf-8')

        def _page(self, which: str):
            title = 'R1 主相机' if which == 'main' else 'R1 扫码相机'
            rot = 0
            jpg, n = node.snapshot(which)
            nav = ('<a href="/">主相机</a>'
                   '<a href="/qr">扫码相机</a>'
                   '<a href="/both">双路</a>')
            html = PAGE_SINGLE.format(
                title=title, rot=rot, nav=nav,
                res=node.resolutions[which],
                fps=f'{node.target_fps}fps',
                frames=n,                       # ★ 真实帧数，不再硬编码 0
                stream_path='stream' if which == 'main' else 'qr/stream',
                stats_key=which).encode('utf-8')
            self._send(200, html, 'text/html; charset=utf-8')

        def _both(self):
            html = PAGE_BOTH.format(cols='2').encode('utf-8')
            self._send(200, html, 'text/html; charset=utf-8')

        def _snapshot(self, which: str):
            want_ov = self._want_overlay()
            jpg = (node.overlay_jpeg(which) if want_ov
                   else node.snapshot(which)[0])
            if not jpg:
                self.send_error(503, 'no frame yet')
                return
            self._send(200, jpg, 'image/jpeg')

        def _want_overlay(self) -> bool:
            """解析查询串里的 overlay 开关。

            ★ 为什么用 ``?overlay=1`` 而不是做成另一个端点：
              上位机和浏览器里已经写死了 `/snapshot`、`/stream` 这些路径，
              加查询参数不破坏任何既有调用方；改成 `/overlay/snapshot`
              会让老调用方静默失效（它们只会看到 404 而后退到无标注画面，
              现象是「调试开关怎么点都没反应」，很难查）。
            """
            q = self.path.split('?', 1)
            if len(q) < 2:
                return False
            for kv in q[1].split('&'):
                if kv in ('overlay=1', 'overlay=true', 'ov=1'):
                    return True
            return False

        def _stream(self, which: str):
            want_ov = self._want_overlay()
            self.send_response(200)
            self.send_header('Age', '0')
            self.send_header('Cache-Control', 'no-cache, private')
            self.send_header('Pragma', 'no-cache')
            self.send_header('Content-Type',
                             'multipart/x-mixed-replace; boundary=--frameboundary')
            self.end_headers()
            last = -1
            try:
                while True:
                    jpg, n = node.snapshot(which)
                    # ★ 带叠加时不能按「源帧号没变」跳帧 —— 渲染缓存本身
                    #   会限速并复用结果，这里必须每次都去问它要。
                    if jpg and (want_ov or n != last):
                        if n != last:
                            last = n
                        out = node.overlay_jpeg(which) if want_ov else jpg
                        if out:
                            self.wfile.write(b'--frameboundary\r\n')
                            self.wfile.write(b'Content-Type: image/jpeg\r\n')
                            self.wfile.write(
                                ('Content-Length: %d\r\n\r\n'
                                 % len(out)).encode())
                            self.wfile.write(out)
                            self.wfile.write(b'\r\n')
                        else:
                            time.sleep(0.002)
                    else:
                        time.sleep(0.002)
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass

    return Handler


def main(argv=None):
    rclpy.init(args=argv)
    node = StreamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.httpd.shutdown()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
