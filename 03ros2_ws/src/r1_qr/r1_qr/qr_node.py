#!/usr/bin/env python3
"""r1_qr —— 二维码任务码识别节点（ROS 2 移植版）。

与改造前 `src/dual_stream.py` 里的 `BoardQrWorker` 行为等价：
订阅扫码相机的 JPEG 图像，解码出四组三位数的任务码，做连续帧投票，
确认后发布 `r1_interfaces/TaskCode`。

★ 与改造前的三点关键差异
    1. **不再自己开相机**。改造前看板与推流争抢 `/dev/video11`，靠
       「推流在跑就让出相机、改读 HTTP」的双模切换来绕开独占。现在相机
       由 `camera_node` 独占发布，本节点纯订阅 —— 争抢问题从架构上消失。
    2. **锁存改为 ROS 参数 + 文件**。改造前用 `/dev/shm/r1_task_latch.json`
       跨进程重启存活、但不跨整机重启（tmpfs 会被清）。行为保持不变，
       只是文件路径可由参数覆盖。
    3. **投票与过期语义完全保留**：连续 N 次读到同一个码才 `confirmed`；
       未命中不清空已确认结果（现场手抖/反光常见），超过 `stale_s` 才置
       `confirmed=False`。这条是从实战里总结出来的，不能简化成「一帧定音」。

★ 为什么要锁存（业务原因，不是技术偏好）
    扫码相机走 `usb 2-1` 反复 USB 重枚举，推流重启后 `/qr/result` 返回空；
    而机器人开走后不会再回到二维码板前 —— 若不锁存，整场比赛屏幕就只剩
    「等待任务码」，直接违反命题「比赛过程中始终显示任务码」。
"""
from __future__ import annotations

import json
import mmap
import os
import sys
import threading
import time

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import CompressedImage
from r1_interfaces.msg import Overlay, OverlaySet, TaskCode

# qr_detect 与 camera_node 同属板端既有实现，用绝对路径加载，
# 避免为了 import 而把 /home/youyeetoo/src 塞进 PYTHONPATH（那会让
# 改造前的老脚本意外被 import 到）。
_QRDET = os.environ.get('R1_QR_DETECT', '/home/youyeetoo/src/qr_detect.py')


def _load_qr_detect(path: str = _QRDET):
    """按文件路径加载 qr_detect 模块（不依赖 sys.path）。"""
    import importlib.util
    name = 'r1_legacy_qr_detect'
    if name in sys.modules:
        return sys.modules[name]
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise ImportError(f'无法加载 qr_detect: {path}')
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


# ── 锁存（与改造前 qr_board_v4.py 的语义逐条对齐）────────────────────
def load_latch(path: str) -> str:
    """读已确认任务码；缺失/损坏都退化成空串，绝不抛。

    为什么放 tmpfs（默认 /dev/shm）：必须跨**节点重启**存活，但不能跨
    **整机重启** —— 否则上一场的码在开机时被当有效码显示，比不显示更糟。
    """
    try:
        with open(path, 'r', encoding='utf-8') as fh:
            d = json.load(fh)
    except (OSError, ValueError):
        return ''
    task = str(d.get('task') or '').strip()
    parts = task.split('+')
    if len(parts) != 4 or any(len(p) != 3 or not p.isdigit() for p in parts):
        return ''
    return task


def save_latch(path: str, task: str) -> None:
    """落盘锁存码。尽力而为：失败只打日志，绝不能让节点崩。"""
    try:
        tmp = path + '.tmp'
        with open(tmp, 'w', encoding='utf-8') as fh:
            json.dump({'task': task, 'ts': time.time()}, fh)
        os.replace(tmp, path)
    except OSError as e:
        print(f'WARN 锁存写入失败 {path}: {e}', file=sys.stderr, flush=True)


def parse_roi(text: str):
    """Parse normalized x0,y0,x1,y1; empty means the full image."""
    raw = str(text or '').strip()
    if not raw:
        return None
    try:
        values = tuple(float(item) for item in raw.split(','))
    except ValueError as exc:
        raise ValueError('ROI 必须是 x0,y0,x1,y1') from exc
    if len(values) != 4:
        raise ValueError('ROI 必须包含四个数')
    x0, y0, x1, y1 = values
    if not (0.0 <= x0 < x1 <= 1.0 and 0.0 <= y0 < y1 <= 1.0):
        raise ValueError('ROI 必须是 0..1 且 x0<x1、y0<y1')
    return values


class _MppProbe:
    """Optional 1080p motion probe. Never feed hardware pixels to the QR decoder."""

    def __init__(self):
        import gi
        for name in ('Gst', 'GstVideo', 'GstAllocators'):
            gi.require_version(name, '1.0')
        from gi.repository import Gst, GstAllocators, GstVideo
        self.gst, self.alloc, self.video = Gst, GstAllocators, GstVideo
        Gst.init(None)
        self.pipe = Gst.parse_launch(
            'appsrc name=src format=time is-live=true '
            'caps="image/jpeg,parsed=true,framerate=8/1,width=1920,height=1080" ! '
            'mppjpegdec ! appsink name=sink sync=false max-buffers=1 drop=true')
        self.src, self.sink = self.pipe.get_by_name('src'), self.pipe.get_by_name('sink')
        self.pts = 0
        self.pipe.set_state(Gst.State.PLAYING)

    def close(self):
        self.pipe.set_state(self.gst.State.NULL)

    def read(self, jpeg):
        gst = self.gst
        b = gst.Buffer.new_wrapped(jpeg)
        b.pts, b.duration = self.pts, gst.SECOND // 8
        self.pts += b.duration
        if self.src.emit('push-buffer', b) != gst.FlowReturn.OK:
            raise RuntimeError('MPP input')
        sample = self.sink.emit('try-pull-sample', 35 * gst.MSECOND)
        if not sample:
            raise RuntimeError('MPP timeout')
        out = sample.get_buffer()
        meta = self.video.buffer_get_video_meta(out)
        mem = out.peek_memory(0)
        if (out.pts != b.pts or not meta or meta.width != 1920 or meta.height != 1080
                or not self.alloc.is_dmabuf_memory(mem) or mem.offset or meta.offset[0]
                or meta.stride[0] < 1920 or meta.stride[0]*1080 > mem.size
                or meta.format not in (self.video.VideoFormat.NV12, self.video.VideoFormat.NV16)):
            raise RuntimeError('MPP layout or sequence')
        # Copy only centre samples of the full Y plane. Mapping through
        # PyGObject's MapInfo.data would copy the whole ~3 MB video frame.
        fd = self.alloc.dmabuf_memory_get_fd(mem)
        with mmap.mmap(fd, meta.stride[0]*1080, access=mmap.ACCESS_READ) as plane:
            return np.ndarray((36, 64), dtype=np.uint8, buffer=plane,
                              offset=15*meta.stride[0]+15, strides=(30*meta.stride[0], 30)).copy()


class _ScanGate:
    """Use only the last completed full scan as a motion reference."""

    def __init__(self, motion_thresh, idle_misses, heartbeat_s, hold_s, locked_hz):
        self.threshold = max(0., motion_thresh)
        self.idle_misses = max(1, idle_misses)
        self.heartbeat = max(.125, heartbeat_s)
        self.hold = max(0., hold_s)
        self.locked_dt = 1. / max(.5, locked_hz)
        self.misses = 0
        self.since_miss = self.fast_until = -float('inf')
        self.last_full = -float('inf')
        self.last_probe = -float('inf')
        self.reference = self.jpeg = None
        self.quiet_negative = False
        self.quiet = False

    @staticmethod
    def change(cv2, reference, thumb):
        diff = cv2.absdiff(reference, thumb)
        # A distant QR can change just a few cells on a 1080p frame.
        # Also test local contrast, ignoring isolated noisy samples.
        return cv2.mean(diff)[0], cv2.minMaxLoc(diff)[1]

    def due(self, cv2, thumb, now, locked):
        self.quiet = False
        if self.reference is None:
            return True
        mean, peak = self.change(cv2, self.reference, thumb)
        age = now - self.last_full
        if locked:
            return mean >= 1. or peak >= 12. or age >= self.heartbeat
        if mean >= self.threshold or peak >= 16.:
            self.fast_until = now + self.hold
            return True
        if now < self.fast_until:
            return True
        self.quiet = mean < .85 and peak < 7.
        if self.quiet and self.quiet_negative:
            return age >= 30.
        if self.misses < self.idle_misses:
            return True
        if mean >= 1. or peak >= 12.:
            return now - self.since_miss < 2. or age >= .5
        return age >= self.heartbeat

    def record(self, now, thumb, jpeg, task, complete):
        self.last_full, self.reference, self.jpeg = now, thumb, jpeg
        self.last_probe = now
        self.quiet_negative = complete and not task
        if task:
            self.misses = 0
        else:
            if not self.misses:
                self.since_miss = now
            self.misses += 1


class QrNode(Node):
    def __init__(self):
        super().__init__('r1_qr')

        # ── 参数 ─────────────────────────────────────────────────────
        self.declare_parameter('image_topic', '/r1/camera/qr/image/compressed')
        self.declare_parameter('confirm_need', 3)      # 连续 N 次一致才确认
        self.declare_parameter('stale_s', 10.0)        # 多久没命中算过期
        # 1080P 输入已有足够像素；默认不做 2 倍放大，现场小码可调回 1.5/2。
        self.declare_parameter('upscale', 1.0)
        self.declare_parameter('latch_file', '/dev/shm/r1_task_latch.json')
        self.declare_parameter('use_latch', True)
        self.declare_parameter('status_hz', 2.0)
        # 处理节流上限（Hz）。二维码是静态目标，30fps 全跑没有收益：
        # 多解码器在 1280×720×upscale 上实测吃 1.7 个核，是板上最大单一
        # CPU 开销；限制到 8Hz 后降到 1/3，把大核让给物料识别。
        self.declare_parameter('process_hz', 8.0)
        self.declare_parameter('motion_thresh', 3.0)
        self.declare_parameter('idle_misses', 8)
        self.declare_parameter('idle_heartbeat_s', 2.0)
        self.declare_parameter('motion_hold_s', 2.25)
        self.declare_parameter('locked_hz', 1.0)
        self.declare_parameter('use_mpp_probe', True)
        # 发布调试叠加图元（推流画面上画二维码四角+内容）。
        self.declare_parameter('publish_overlay', True)
        # 传统二维码链路：zxing 负责文字解码，OpenCV 负责定位、透视和增强。
        self.declare_parameter('use_zxing', True)
        self.declare_parameter('use_opencv', True)
        self.declare_parameter('adaptive_variants', True)
        self.declare_parameter('adaptive_every', 4)
        self.declare_parameter('roi', '')
        self.declare_parameter('perspective_fallback', True)

        p = self.get_parameter
        self.confirm_need = max(1, int(p('confirm_need').value))
        self.stale_s = float(p('stale_s').value)
        self.latch_file = str(p('latch_file').value)
        self.use_latch = bool(p('use_latch').value)
        # 注意：参数 declare 了还必须**显式赋值**，否则用到时才 AttributeError，
        # 而那时已经在 timer 回调里 —— 表现为节点反复崩、systemd 反复重启。
        self.publish_overlay = bool(p('publish_overlay').value)
        self._min_dt = 1.0 / max(0.5, float(p('process_hz').value))
        self._last_scan_t = -float('inf')
        self._vote_until = -float('inf')
        self._gate = _ScanGate(float(p('motion_thresh').value), int(p('idle_misses').value),
                               float(p('idle_heartbeat_s').value), float(p('motion_hold_s').value),
                               float(p('locked_hz').value))
        self.roi = None
        try:
            self.roi = parse_roi(str(p('roi').value))
        except ValueError as exc:
            self.get_logger().warning(f'二维码 ROI 无效，使用全画面：{exc}')

        # ── 解码器 ───────────────────────────────────────────────────
        self.qrd = _load_qr_detect()
        self.detector = self.qrd.QrDetector(upscale=float(p('upscale').value),
                                            require_task_format=True,
                                            use_zxing=bool(p('use_zxing').value),
                                            use_opencv=bool(p('use_opencv').value),
                                            adaptive_variants=bool(
                                                p('adaptive_variants').value),
                                            perspective_fallback=bool(
                                                p('perspective_fallback').value),
                                            adaptive_every=int(
                                                p('adaptive_every').value))
        self.get_logger().info(f'解码器：{self.detector.decoders()}')
        self._probe = None
        if bool(p('use_mpp_probe').value) and os.path.exists('/dev/mpp_service'):
            try:
                self._probe = _MppProbe()
            except Exception as exc:
                self.get_logger().warning(f'缩略图改用 OpenCV：{exc}')

        # ── 状态（全部在锁内访问）────────────────────────────────────
        self._lk = threading.Lock()
        self._streak_task = ''
        self._streak = 0
        self._cur = ''              # 已确认的任务码
        self._confirmed = False
        self._confirmed_at = 0.0
        self._last_hit_at = 0.0
        self._scans = 0
        self._hits = 0
        self._decode_ms = 0.0
        self._decoder = ''
        self._error = ''

        # 启动时恢复锁存
        self._latched = ''
        if self.use_latch:
            self._latched = load_latch(self.latch_file)
            if self._latched:
                self.get_logger().info(f'锁存恢复：{self._latched}')

        # ── QoS：图像用 BEST_EFFORT（丢帧可接受，绝不阻塞相机线程）──
        img_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST, depth=2)

        self.sub = self.create_subscription(
            CompressedImage, str(p('image_topic').value),
            self._on_image, img_qos)

        self.pub_task = self.create_publisher(TaskCode, '/r1/task_code', 10)
        self.pub_ov = self.create_publisher(OverlaySet, '/r1/overlay/qr', 10)
        self._ov_seq = 0
        self._last_pts = None       # 最近一次命中的四角（原图坐标）
        self._last_pts_at = 0.0

        self.create_timer(1.0 / max(0.5, float(p('status_hz').value)),
                          self._publish_task)

        self.get_logger().info(
            f'二维码节点启动：订阅 {p("image_topic").value}，'
            f'连续 {self.confirm_need} 次一致才确认，'
            f'ROI {"全画面" if self.roi is None else self.roi}，'
            f'锁存 {"开" if self.use_latch else "关"} ({self.latch_file})')

    def _thumbnail(self, cv2, jpeg):
        if self._probe is not None:
            sof = jpeg.find(b'\xff\xc0', 0, 4096)
            if sof >= 0 and jpeg[sof+5:sof+9] == b'\x04\x38\x07\x80':
                try:
                    return cv2.blur(self._probe.read(jpeg), (3, 3))
                except Exception as exc:
                    self.get_logger().warning(f'缩略图改用 OpenCV：{exc}')
                    self._probe.close()
                    self._probe = None
                    self._gate.reference = None
        sample = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_REDUCED_GRAYSCALE_8)
        if sample is not None:
            return cv2.blur(cv2.resize(sample, (64, 36), interpolation=cv2.INTER_LINEAR), (3, 3))

    def _heartbeat(self, cv2, buf):
        # On an unchanged scene a full 1080p miss can take >300 ms of CPU.
        # Check a fresh reduced JPEG with ZXing every heartbeat. A candidate
        # always goes to native resolution with the original ROI to vote.
        probe = getattr(self.detector, '_decode_zxing', None)
        if not probe or not getattr(self.detector, 'use_zxing', False):
            return True
        reduced = cv2.imdecode(buf, cv2.IMREAD_REDUCED_GRAYSCALE_8)
        return reduced is None or probe(reduced, 1., self.qrd.qr_formats()) is not None

    # ── 图像回调 ─────────────────────────────────────────────────────
    def _on_image(self, msg: CompressedImage):
        # 节流：不到间隔就直接丢帧（解 JPEG 之前就丢，省掉解码开销）。
        t_now = time.monotonic()
        gate = self._gate
        with self._lk:
            voting = (0 < self._streak < self.confirm_need or t_now < self._vote_until)
            locked = bool(self._cur or self._latched) and not voting
        dt = max(self._min_dt, gate.locked_dt) if locked else self._min_dt
        if t_now - self._last_scan_t < dt:
            return
        self._last_scan_t = t_now
        try:
            import cv2
            jpeg = bytes(msg.data)
            same = jpeg == gate.jpeg
            buf = np.frombuffer(jpeg, np.uint8)
            thumb = gate.reference if same and gate.reference is not None else self._thumbnail(cv2, jpeg)
            if thumb is None:
                return
            if not voting and not gate.due(cv2, thumb, t_now, locked):
                if (locked or not gate.quiet or not gate.quiet_negative
                        or t_now - gate.last_probe < gate.heartbeat):
                    return
                gate.last_probe = t_now
                if not self._heartbeat(cv2, buf):
                    return
            # ★ 按灰度解码：实测比彩色省 57%（7.8ms → 3.4ms），
            #   而 83 例语料里彩色候选的独立贡献为 0。
            frame = cv2.imdecode(buf, cv2.IMREAD_GRAYSCALE)
            if frame is None:
                return
            t0 = time.perf_counter()
            # Front-load all enabled variants when starting from rest or
            # entering deep idle. Normal video retains its adaptive cadence.
            complete = (not locked and not voting and
                        (gate.reference is None or (gate.quiet and
                         (gate.quiet_negative or gate.misses >= gate.idle_misses-1))))
            cadence = getattr(self.detector, 'adaptive_every', None)
            try:
                if complete and cadence is not None:
                    self.detector.adaptive_every = 1
                res = self.detector.detect(frame, roi=self.roi)
            finally:
                if complete and cadence is not None:
                    self.detector.adaptive_every = cadence
            ms = (time.perf_counter() - t0) * 1000.0
        except Exception as e:
            with self._lk:
                self._error = f'{type(e).__name__}: {e}'[:120]
            return

        now = time.time()
        with self._lk:
            self._scans += 1
            self._decode_ms = ms
            self._error = ''
            task = ''
            if res is not None and getattr(res, 'task', None) is not None:
                task = str(res.task).strip()
            gate.record(t_now, thumb, jpeg, task, complete)

            if task:
                self._hits += 1
                self._last_hit_at = now
                self._decoder = getattr(res, 'decoder', '') or ''
                # 记下四角（原图坐标），供叠加调试画框。
                pts = getattr(res, 'points', None)
                if pts is not None:
                    try:
                        arr = np.asarray(pts, dtype=np.float32).reshape(-1, 2)
                        if arr.shape[0] >= 4:
                            self._last_pts = arr[:4].copy()
                            self._last_pts_at = now
                    except Exception:
                        pass
                if task == self._streak_task:
                    self._streak += 1
                else:
                    self._streak_task, self._streak = task, 1

                # 连续 N 次一致才认可 —— 宁可晚一点显示，也不能把误读的码亮出来
                if self._streak >= self.confirm_need:
                    if task != self._cur:
                        self._cur = task
                        self._confirmed_at = now
                        self.get_logger().info(
                            f'识别到任务码 {task}（连续 {self._streak} 次）')
                        if self.use_latch and task != self._latched:
                            self._latched = task
                            save_latch(self.latch_file, task)
                    self._confirmed = True
                    self._vote_until = -float('inf')
                else:
                    self._vote_until = t_now + gate.hold
            else:
                # A skipped probe is not a vote. A decoded miss breaks
                # pending votes but never clears an existing task or latch.
                if self._streak < self.confirm_need:
                    self._streak = 0
                # 未命中不清空 —— 手抖/反光很常见，清空会让屏幕闪烁。
                # 只有超过 stale_s 没命中才标记过期。
                if self._last_hit_at and (now - self._last_hit_at) > self.stale_s:
                    self._confirmed = False
                    self._streak = 0

    # ── 发布 ─────────────────────────────────────────────────────────
    def _publish_task(self):
        with self._lk:
            # Skipping static images must not postpone stale status.
            if self._last_hit_at and time.time() - self._last_hit_at > self.stale_s:
                self._confirmed = False
                self._streak = 0
            cur = self._cur
            confirmed = self._confirmed
            latched_task = self._latched if self.use_latch else ''
            scans = self._scans
            hits = self._hits
            ms = self._decode_ms
            decoder = self._decoder
            err = self._error
            last_hit = self._last_hit_at
            confirmed_at = self._confirmed_at

        # 显示用任务码：live 有码用 live；否则用锁存的码顶上
        shown = cur or latched_task
        is_latched = bool(shown) and not cur

        msg = TaskCode()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'r1/qr'
        msg.text = shown
        if shown:
            groups = shown.split('+')
            msg.group1 = [int(c) for c in groups[0]]
            msg.group2 = [int(c) for c in groups[1]]
            msg.group3 = [int(c) for c in groups[2]]
            msg.group4 = [int(c) for c in groups[3]]
        else:
            msg.group1 = msg.group2 = msg.group3 = msg.group4 = []
        msg.confirmed = bool(confirmed and cur)
        msg.latched = is_latched
        msg.decoder = decoder
        msg.decode_ms = float(ms)
        msg.scans = int(scans)
        msg.hits = int(hits)
        msg.age_s = (round(time.time() - last_hit, 1) if last_hit else -1.0)
        self.pub_task.publish(msg)

        if self.publish_overlay:
            self._publish_overlay(shown, cur, confirmed, last_hit)

    # ── 调试叠加 ─────────────────────────────────────────────────────
    def _publish_overlay(self, shown, cur, confirmed, last_hit):
        """把二维码四角 + 内容发给 r1_stream，由它画到推流画面上。

        ★ 四角只在「最近一次命中」时有值。验证语义（为什么画旧框）：
          现场调参关心的是「这个码到底能不能解、框得准不准」，扫码相机
          是固定对着码板的，一帧前的框和现在几乎一样。所以只要还在
          stale_s 内就继续画，超时自动撤掉（不留下「还在识别」的假象）。
        """
        ov = OverlaySet()
        ov.header.stamp = self.get_clock().now().to_msg()
        ov.header.frame_id = 'r1/qr'
        ov.camera = 'qr'
        self._ov_seq += 1
        ov.seq = int(self._ov_seq)
        items = []
        now = time.time()
        with self._lk:
            pts = None if self._last_pts is None else self._last_pts.copy()
            pts_at = self._last_pts_at
        if pts is not None and (now - pts_at) <= self.stale_s:
            it = Overlay()
            it.header.stamp = ov.header.stamp
            it.kind = Overlay.KIND_RECT
            it.pts = [float(v) for v in pts.reshape(-1)]
            # 二维码用绿色（= 已确认）或琥珀色（= 见过但还没连续确认）
            it.color_id = 4 if (confirmed and cur) else 2
            it.width = 3.0
            it.ttl_s = 2.0
            it.label = shown or ''
            items.append(it)
        ov.items = items
        self.pub_ov.publish(ov)


def main(argv=None):
    rclpy.init(args=argv)
    node = QrNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node._probe is not None:
            node._probe.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
