"""r1_camera —— 相机所有者节点（ROS 2 化后的唯一相机持有者）

★ 为什么要有这个节点
    改造前，`dual_stream.py`、`qr_board_v4.py` 都想直接打开 `/dev/video*`，
    于是产生了三类反复出现的故障：
      ① USB 重枚举导致 videoN 漂移，服务抱着已删除的节点（`(deleted)` fd），
         帧号停滞但进程不退出 → 客户端静默冻结；
      ② 看板与推流争用相机，需要「让位窗口」握手（实测 0.48s 竞态窗口），
         端口判定还会晚 10 秒；
      ③ 同型号相机无序列号，重启后可能互换，必须靠 by-path 解析。
    本节点成为**唯一**的相机持有者后，这三件事全部收敛到一处：
      · 每 `restat_interval` 秒重新解析 by-path，节点变了就重开（自愈）；
      · 别人不再碰设备，只订阅 topic；
      · by-path 是稳定标识，解析结果写进状态消息。

★ 话题
    发布  /r1/camera/{main,qr}/image/compressed   sensor_msgs/CompressedImage
          —— 相机原生输出就是 MJPEG，这里**原样透传字节**，不重新编码。
             实测重新编码会多花 6-10ms/帧且画质二次损失。
    发布  /r1/camera/{main,qr}/status             r1_interfaces/CameraStatus

★ 参数（全部可在 launch/命令行覆盖）
    main_by_path / qr_by_path   物理位置标识（默认取自 resolve_cams.sh 的两个 by-path）
    width / height              主相机采集规格（默认 1920x1080）
    qr_width / qr_height        扫码相机采集规格（默认 1920x1080）
    fps                         两路共同帧率（默认 30）
    publish_hz                  发布轮询频率（默认 60，高于帧率以免漏帧）
    restat_interval             设备重解析间隔（默认 5.0s）
    stall_s                     帧停滞判定阈值（默认 12.0s）
    frame_id                    消息 frame_id 前缀（默认 'r1'）
"""

from __future__ import annotations

import os
import array
import subprocess
import threading
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage

from r1_interfaces.msg import CameraStatus

# by-path 稳定标识：由 systemd/udev 按 USB 物理拓扑生成，跨重启不变。
# 角色分配（2026-10-14 抓帧比对确认）：
#   直连板子 USB 口 (usb-fc880000) → 扫码相机（拍二维码）
#   经 7 口 Hub    (usb-fc800000) → 主相机（俯视工作台）
DEFAULT_MAIN_BP = ('/dev/v4l/by-path/'
                   'platform-fc800000.usb-usb-0:1.1:1.0-video-index0')
DEFAULT_QR_BP = ('/dev/v4l/by-path/'
                 'platform-fc880000.usb-usb-0:1:1.0-video-index0')

# 相机只输出 MJPEG，因此管线里不需要 videoconvert/编码器
PIPELINE = ('v4l2src device={dev} {exclude} ! '
            'image/jpeg,width={w},height={h},framerate={fps}/1 ! '
            'appsink name=sink max-buffers=1 drop=true sync=false '
            'emit-signals=true')

# 设备被别处占用时 v4l2src 会打印的典型错误，用于给出可读原因
BUSY_HINTS = ('Device or resource busy', 'busy', 'Cannot open')

# ★ V4L2 控制量不跨整机重启存活：驱动上电回到出厂默认（自动 AE），
#   而两路相机的默认值恰好都是过曝配置（扫码过曝 16.8%、主相机木桌
#   85% 像素饱和）。改造前由 dualstream.service 的 ExecStartPre 调
#   bin/apply_cam_params.sh 固化；ROS2 化后 dualstream 已退役，这一步
#   必须由 camera_node 自己接上 —— 否则整机重启后画面就悄悄变回过曝，
#   而看板/推流都照常工作，不报任何错（本缺陷就是这样潜伏到重启验收
#   才暴露的）。
APPLY_PARAMS = '/home/youyeetoo/bin/apply_cam_params.sh'

# ★ GStreamer 必须在**任何** gst 调用前显式初始化。
#   不初始化直接 parse_launch 会触发
#       GStreamer-CRITICAL: gst_element_factory_make_with_properties:
#       assertion 'gst_is_initialized ()' failed
#   随后进程直接 **Segmentation fault**（实测，不是抛异常可捕获的）。
#   改造前的 dual_stream.py 在 main() 里做过 Gst.init，这里必须等价处理。
_gst_ready = False


def _ensure_gst():
    """惰性初始化 GStreamer（幂等）。返回 (Gst 模块, 是否成功)。"""
    global _gst_ready
    import gi
    gi.require_version('Gst', '1.0')
    from gi.repository import Gst
    if not _gst_ready:
        Gst.init(None)
        _gst_ready = True
    return Gst


def resolve_by_path(bp: str) -> str | None:
    """把 by-path 链接解析成真实的 /dev/videoN；解析不到返回 None。"""
    try:
        real = os.path.realpath(bp)
        if real and os.path.exists(real):
            return real
    except OSError:
        pass
    return None


def apply_cam_params(log=None) -> bool:
    """调 bin/apply_cam_params.sh 把两路相机的曝光/增益/gamma 等固化下来。

    ★ 必须由 camera_node 负责（不能指望别处）：
      这些是 V4L2 控制量，属驱动状态，不随进程退出复位，但**整机重启后
      回到出厂默认**。改造前靠 dualstream.service 的 ExecStartPre 兜底；
      ROS2 化后 dualstream 退役，若不在这里补上，重启后画面会静默变回过曝
      （扫码 16.8% 过曝、主相机木桌 85% 饱和），且没有任何报错。

    幂等：脚本内部只是逐项 v4l2-ctl --set-ctrl，重复执行无副作用。
    失败不致命：相机仍可用，只是画质退化，所以只记 warning 不抛。
    """
    if not os.path.exists(APPLY_PARAMS):
        if log:
            log.warning(f'相机参数脚本不存在，跳过：{APPLY_PARAMS}')
        return False
    try:
        r = subprocess.run([APPLY_PARAMS], capture_output=True, text=True,
                           timeout=15.0)
    except (OSError, subprocess.SubprocessError) as e:
        if log:
            log.warning(f'相机参数固化失败：{e}')
        return False
    if r.returncode != 0:
        if log:
            log.warning(f'相机参数固化返回 {r.returncode}：'
                        f'{(r.stderr or r.stdout or "").strip()[:200]}')
        return False
    if log:
        log.info('相机参数已固化：' + ' '.join(
            (r.stdout or '').strip().splitlines()[-2:])[:300])
    return True


class CameraStream:
    """单路相机的 GStreamer 采集 + 最新 JPEG 缓存。

    与改造前 `dual_stream.py` 的 CameraStream 保持同样的管线形状，
    但去掉了色调映射（tone）—— 那是调试用的，生产从未启用。

    ★ 为什么帧从回调线程直接发布（而不是定时器轮询）
        最初用 60Hz 定时器轮询「有新帧就发」，实测发布率只有 26.4Hz
        （相机实际 29.5fps）—— 两次 tick 之间若到达 2 帧，其中 1 帧被跳过。
        改为在 `_on_sample` 里直接 publish 后，每一帧都恰好发布一次。
        rclpy 的 Publisher.publish() 是线程安全的，可以跨线程调用。
    """

    def __init__(self, name: str, by_path: str, width: int, height: int,
                 fps: int, stall_s: float = 12.0):
        self.name = name
        self.by_path = by_path
        self.width = width
        self.height = height
        self.fps = fps
        self.stall_s = stall_s

        self.lock = threading.Lock()
        self.latest: bytes | None = None
        self.frames = 0
        self.t0 = time.time()
        self.error: str | None = None
        self.device: str | None = None
        # 由 CameraNode 注入：每帧调用一次，签名 (jpeg_bytes, frame_index) -> None
        self.on_frame = None
        self._pipeline = None
        self._sink = None
        self._fps_win: deque[tuple[float, int]] = deque(maxlen=60)

    # ── 采集 ─────────────────────────────────────────────────────────
    def open(self, device: str) -> bool:
        """打开指定设备。失败时 self.error 说明原因，不抛异常。"""
        self.close()
        self.device = device
        self.error = None
        try:
            Gst = _ensure_gst()
        except Exception as e:                       # pragma: no cover
            self.error = f'GStreamer 不可用: {e}'
            return False

        desc = PIPELINE.format(dev=device, exclude='', w=self.width,
                               h=self.height, fps=self.fps)
        try:
            self._pipeline = Gst.parse_launch(desc)
        except Exception as e:
            self.error = f'管线构建失败: {e}'
            return False

        self._sink = self._pipeline.get_by_name('sink')
        self._sink.connect('new-sample', self._on_sample)
        st = self._pipeline.set_state(Gst.State.PLAYING)
        if st == Gst.StateChangeReturn.FAILURE:
            self.error = '管线启动失败（相机可能被占用或不存在）'
            self._pipeline = None
            return False
        return True

    def _on_sample(self, sink, *_a):
        """GStreamer 回调线程：拷字节、记账、发布。

        发布必须在这里做（而不是定时器轮询），否则两次 tick 之间到达的
        多余帧会被跳过 —— 实测会丢掉约 10% 的帧。

        ★ 为什么交给发布回调的是 array.array 而不是 bytes
            实测（100KB JPEG，RK3588）：`msg.data = bytes` 单帧 **16.0ms**
            （≈6.25MB/s，慢得反常），而 `msg.data = array.array("B", ...)`
            只要 **0.013ms**，端到端可达 2999fps。两者字节完全一致。
            原因在 rclpy 的 bytes→C 序列化走了逐元素路径，array 有缓冲协议
            快路径。**这是 ROS2 Python 发布图像的硬性要求**，否则双路 30fps
            根本发不出去（16ms×2 帧就吃满 32ms 预算）。
        """
        from gi.repository import Gst
        s = sink.emit('pull-sample')
        if s is None:
            return Gst.FlowReturn.OK
        buf = s.get_buffer()
        ok, mi = buf.map(Gst.MapFlags.READ)
        if ok:
            raw = bytes(mi.data)          # 一次 memcpy，供 snapshot/本地识别用
            buf.unmap(mi)
            with self.lock:
                self.latest = raw
                self.frames += 1
                n = self.frames
                self._fps_win.append((time.time(), n))
            cb = self.on_frame
            if cb is not None:
                try:
                    cb(array.array('B', raw), n)
                except Exception:
                    # 发布异常绝不能把 GStreamer 管线带崩
                    pass
        return Gst.FlowReturn.OK

    def close(self):
        if self._pipeline is not None:
            try:
                from gi.repository import Gst
                self._pipeline.set_state(Gst.State.NULL)
            except Exception:
                pass
        self._pipeline = None
        self._sink = None

    # ── 观测 ─────────────────────────────────────────────────────────
    def snapshot(self) -> tuple[bytes | None, int]:
        with self.lock:
            return self.latest, self.frames

    def actual_fps(self) -> float:
        """用滑动窗口算实测帧率（不用累计值，避免长跑后失真）。"""
        with self.lock:
            if len(self._fps_win) < 2:
                return 0.0
            t0, f0 = self._fps_win[0]
            t1, f1 = self._fps_win[-1]
        dt = t1 - t0
        return (f1 - f0) / dt if dt > 0 else 0.0

    def stalled(self) -> bool:
        """帧号在 stall_s 窗口内没有增长即判定停滞。

        ★ 这是历史故障 ① 的正确判据：进程没崩、端口还在，但相机节点已经
          换了名字（旧的变成 `(deleted)`），帧号永远不动。只看「进程活着」
          或「端口在听」都发现不了。
        """
        with self.lock:
            if self.frames == 0:
                return True
            last_t = self._fps_win[-1][0] if self._fps_win else self.t0
        return (time.time() - last_t) > self.stall_s


class CameraNode(Node):
    def __init__(self):
        super().__init__('r1_camera')

        self.declare_parameter('main_by_path', DEFAULT_MAIN_BP)
        self.declare_parameter('qr_by_path', DEFAULT_QR_BP)
        # width/height 保留旧语义，继续控制主相机。
        self.declare_parameter('width', 1920)
        self.declare_parameter('height', 1080)
        self.declare_parameter('qr_width', 1920)
        self.declare_parameter('qr_height', 1080)
        self.declare_parameter('fps', 30)
        self.declare_parameter('publish_hz', 60.0)
        self.declare_parameter('restat_interval', 5.0)
        self.declare_parameter('stall_s', 12.0)
        self.declare_parameter('frame_id', 'r1')

        p = self.get_parameter
        main_w = int(p('width').value)
        main_h = int(p('height').value)
        qr_w = int(p('qr_width').value)
        qr_h = int(p('qr_height').value)
        if min(main_w, main_h, qr_w, qr_h) <= 0:
            raise ValueError('camera width/height parameters must be positive')
        fps = int(p('fps').value)
        stall_s = float(p('stall_s').value)
        self.publish_hz = float(p('publish_hz').value)
        self.restat_interval = float(p('restat_interval').value)
        self.frame_id = str(p('frame_id').value)

        self.cams = {
            'main': CameraStream('main', str(p('main_by_path').value),
                                 main_w, main_h, fps, stall_s),
            'qr': CameraStream('qr', str(p('qr_by_path').value),
                               qr_w, qr_h, fps, stall_s),
        }
        self.resolution = {
            'main': f'{main_w}x{main_h}',
            'qr': f'{qr_w}x{qr_h}',
        }
        self.target_fps = fps

        # 图像话题用 best-effort + 深度 1：订阅者来不及时宁可丢帧，
        # 绝不能积压（积压会让看板显示几秒前的画面）。
        img_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.pub_img = {
            k: self.create_publisher(
                CompressedImage, f'/r1/camera/{k}/image/compressed', img_qos)
            for k in self.cams
        }
        self.pub_st = {
            k: self.create_publisher(
                CameraStatus, f'/r1/camera/{k}/status', 10)
            for k in self.cams
        }

        # 记录上次发布的帧号，避免同一帧被发两次
        self._last_sent = {k: -1 for k in self.cams}

        # ★ 每帧直接从 GStreamer 回调线程发布（见 CameraStream 文档字符串）
        for name, cam in self.cams.items():
            cam.on_frame = self._make_publisher(name)

        self._open_all()
        self.create_timer(self.restat_interval, self._restat_tick)
        self.create_timer(1.0, self._status_tick)

        self.get_logger().info(
            f'相机节点启动：main={self.resolution["main"]}@{fps}fps，'
            f'qr={self.resolution["qr"]}@{fps}fps，'
            f'每帧直接发布，设备每 {self.restat_interval:.0f}s 重解析')

    def _make_publisher(self, name: str):
        """返回一个绑定到指定相机的发布回调（在 GStreamer 线程里执行）。

        `jpg` 是 array.array('B')（见 CameraStream._on_sample 的说明）：
        直接赋给 msg.data，不做 bytes 转换，否则单帧要 16ms。
        """
        pub = self.pub_img[name]
        clock = self.get_clock()

        def _publish(jpg, n: int):
            msg = CompressedImage()
            msg.header.stamp = clock.now().to_msg()
            msg.header.frame_id = f'{self.frame_id}/{name}'
            msg.format = 'jpeg'
            msg.data = jpg
            pub.publish(msg)

        return _publish

    # ── 启动 ─────────────────────────────────────────────────────────
    def _open_all(self):
        # ★ 必须在打开任何相机前初始化 GStreamer（否则 parse_launch 段错误）
        try:
            _ensure_gst()
        except Exception as e:
            self.get_logger().error(f'GStreamer 初始化失败：{e}')
            return
        for name, cam in self.cams.items():
            dev = resolve_by_path(cam.by_path)
            if dev is None:
                cam.error = f'by-path 解析失败: {cam.by_path}'
                self.get_logger().error(f'[{name}] {cam.error}')
                continue
            ok = cam.open(dev)
            if ok:
                self.get_logger().info(f'[{name}] 已打开 {dev}')
            else:
                self.get_logger().error(f'[{name}] 打开 {dev} 失败：{cam.error}')

        # ★ 打开相机后再固化参数：V4L2 控制量在设备打开后可写，
        #   且整机重启后必然回到出厂默认（见 APPLY_PARAMS 的说明）。
        #   放在 open 之后、任何一帧发布之前，避免首帧用过曝画面。
        apply_cam_params(self.get_logger())
        # ★ 再补一次：GStreamer 的 caps 协商（首次取帧）发生在 open 之后，
        #   协商过程会让驱动重算部分控制量。实测整机重启后第一次读到的
        #   video13 saturation 是 74（既非出厂 76 也非目标 48）——正是
        #   「写完之后被协商覆盖」的痕迹。延迟 2s 再固化一次即可稳定在 48。
        self.create_timer(2.0, self._reapply_once)

    def _reapply_once(self):
        """启动后延迟一次的参数复固化（见 _open_all 里的说明），只跑一次。"""
        if getattr(self, '_reapplied', False):
            return
        self._reapplied = True
        apply_cam_params(self.get_logger())

    # ── 定时器 ───────────────────────────────────────────────────────
    def _restat_tick(self):
        """定期重新解析 by-path：节点漂移时自动重开。

        ★ 这是历史故障 ① 的自愈点。改造前 `resolve_cams.sh` 只在
          systemd ExecStartPre 跑一次，运行中设备换代就永久失效。
        """
        for name, cam in self.cams.items():
            want = resolve_by_path(cam.by_path)
            if want is None:
                continue
            held_gone = (cam.device is None or not os.path.exists(cam.device))
            if want != cam.device or held_gone:
                self.get_logger().warning(
                    f'[{name}] 设备换代：持有 {cam.device}，当前应为 {want}，重开')
                with cam.lock:
                    cam._fps_win.clear()
                if cam.open(want):
                    self.get_logger().info(f'[{name}] 重开后恢复：{want}')
                    # ★ 重开也要重固化参数：USB 重枚举等同于重新上电，
                    #   V4L2 控制量回到出厂默认（过曝）。
                    apply_cam_params(self.get_logger())
                else:
                    self.get_logger().error(f'[{name}] 重开失败：{cam.error}')

    def _status_tick(self):
        now = self.get_clock().now().to_msg()
        for name, cam in self.cams.items():
            _, frames = cam.snapshot()
            m = CameraStatus()
            m.header.stamp = now
            m.header.frame_id = f'{self.frame_id}/{name}'
            m.name = name
            m.device = cam.device or ''
            m.resolution = self.resolution[name]
            m.target_fps = int(self.target_fps)
            m.actual_fps = float(cam.actual_fps())
            m.frames = int(frames)
            m.has_frame = frames > 0
            m.stalled = cam.stalled()
            m.error = cam.error or ''
            m.by_path = cam.by_path
            self.pub_st[name].publish(m)

    def destroy_node(self):
        for cam in self.cams.values():
            cam.close()
        super().destroy_node()


def main(argv=None):
    rclpy.init(args=argv)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
