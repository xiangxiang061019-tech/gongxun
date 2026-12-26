#!/usr/bin/env python3
"""物料识别 ROS 2 节点。

订阅 `/r1/camera/main/image/compressed`（camera_node 发布的原始 MJPG 帧），
解码 → 调 `disk_detect.scan()` → 发 `/r1/vision/materials`。

════════════════════════════════════════════════════════════════════
检测路线为什么是「Hough 圆 + 圆盘统计」而不是「颜色分割 + 连通域」
════════════════════════════════════════════════════════════════════
物料是**圆柱**，只有顶面是稳定的有色面。早前的 `det_material.ColorModel`
路线是「全图逐像素分类 → 每色连通域 → 判几何」，在真实场景里全崩：

  · 侧面/阴影/高光把相邻圆柱**连成一坨**（最大连通域跨了 227x232 像素）；
  · 木台面 HSV 是宽谱（H 6-120 / S 7-71 / V 43-222），色相分割会漏大片；
  · 台面反光/线缆/纸盒被判成黑色 —— 旧规则「黑 = V<=60」在本相机+本
    光照下**完全失效**（黑物料顶面实测 V=150、S=47，只是 chroma 低）。

改成 Hough 先给圆候选、再在圆盘内做统计后，闸门判据变成：

  · **chroma = S*V/255 内部均值** —— 真物料 27..128，背景/白盒/机械臂
    只有 8..20 → 单条阈值 `>= 23.5` 就清掉了全部误检；
  · **cvs / cvv / hstd** —— 拒「圆内不均匀」的假圆（机械臂法兰、反光斑）。

实测 12 帧 × 4 件：**TP 48/48、FP 0、17.6ms/帧**（见 `_disk_bench.py`）。

════════════════════════════════════════════════════════════════════
为什么不在这里重新开相机
════════════════════════════════════════════════════════════════════
相机的唯一所有者是 `r1_camera` 节点：它按 by-path 解析设备、5 秒重解析
一次、USB 重枚举时自动重开。踩过的坑是「服务抱着已删除的 /dev/videoN
不退出、帧号停滞但客户端静默冻结」—— 所以绝不允许出现第二个进程去
抢 /dev/video*。本节点只消费 topic。

════════════════════════════════════════════════════════════════════
为什么用 CompressedImage 而不是 Image
════════════════════════════════════════════════════════════════════
相机原生输出就是 MJPEG，camera_node 直接把原始 JPEG 字节塞进消息，没做
任何重编码。若改成 sensor_msgs/Image（raw rgb8），1280x720@30fps 是
79 MB/s，且要在这里多一次 imdecode→cvtColor→再序列化的往返。

════════════════════════════════════════════════════════════════════
速率控制
════════════════════════════════════════════════════════════════════
相机 30fps，检测一帧约 10~17ms（解码 6.7 + 扫描 7.3~10.5）。
`process_hz=0`（默认）= **每帧都算**，发布率跟到相机帧率（实测 28~30Hz）。
★ 之前默认 10Hz、服务里又写 15Hz：66.7ms 的门限撞上 30fps 的 33.3ms 网格，
  每 3 帧才过 1 帧（实测 13.4Hz），画面上标记每 75ms 才动一次 —— 用户看到
  的「帧率低」和一部分「圆心不稳」就是这么来的，算力其实还余 2 倍。
  要限速就设成 >0 的 Hz 值，但那会按帧网格量化，别设 30 这种贴着相机帧率的数。

════════════════════════════════════════════════════════════════════
关于帧丢弃
════════════════════════════════════════════════════════════════════
用 BEST_EFFORT + KEEP_LAST depth=1 订阅：宁可丢帧也不积压。物料检测是
「看现在」而不是「看历史」，积压的旧帧只会让结果滞后。
"""
from __future__ import annotations

import copy
from functools import cached_property
import math
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from sensor_msgs.msg import CompressedImage

from r1_interfaces.msg import (Material, MaterialDetection, Overlay,
                               OverlaySet, PickupDetection, RingObs,
                               RingStationDetection, TurntableDetection, TaskCode)
from r1_interfaces.srv import SetVisionMode

from . import tune_server
from .color_calib import ColorCalib
from .disk_detect import (COLOR_NAMES, COLOR_SLUGS, DiskCfg, DiskHit,
                          label_map, pick_sample, sample_pool, scan, scan_hsv_contours)
from .kalman_2d import Kalman2D
from .ring_detect import RingStationDetector, load_ring_cfg
from .vision_mode import compute_mode_flags, normalize_vision_mode

_NODE = 'r1_vision'

# --interp 的字符串取值（ROS 参数传递空值/无意义字符串时退回默认）
_INTERP_NAMES = {
    'nearest': cv2.INTER_NEAREST,
    'linear': cv2.INTER_LINEAR,
    'linear_exact': cv2.INTER_LINEAR_EXACT,
    'area': cv2.INTER_AREA,
    'cubic': cv2.INTER_CUBIC,
}


# 发布半径用平滑值时，内部采样盘半径按这个比例跟随（disk_detect 默认值）
_DISC_FRAC_FALLBACK = 0.82


class _Track:
    """一件物料的跨帧轨迹（含发布用的平滑坐标）。

    ★ 为什么要平滑：HoughCircles 的圆心被累加器离散化，实测静态场景同一件料
      相邻帧位移 p50≈5px、p95≈11-14px（相机整帧位移只有 0.05px，不是抖动是
      Hough 本身在跳）。下游拿这个坐标做抓取/纠偏会来回打。
      实测「中值+EMA+跳变计数」把 p50 压到 0.3-0.6px、p95 压到 1-2px 级；
      注意不能见「散度大就清窗跟」—— Hough 在 green/light_blue 上是**双峰**
      跳法（两个解相距 ~11px 交替），清窗等于把双峰之一当真实位移，越跟越跳。
      盘内质心细化对锥形料无效（0.55r 圆盘完全在纯色顶面内部，质心恒等于
      Hough 圆心，还多花 8.8ms/帧），径向边界拟合能到 0.5px 但要 13ms/帧且
      黄/浅蓝会被同色侧壁带偏 —— 所以稳定性走时间轴，空间细化不做。
    """

    __slots__ = ('color_id', 'x', 'y', 'count', 'since', 'hist', 'sx', 'sy',
                 'miss', 'rmed', 'jump', 'r_jump', 'kf')

    def __init__(self, color_id, x, y, now, radius=0.0):
        self.color_id = color_id
        self.x = x
        self.y = y
        self.sx = x
        self.sy = y
        self.hist = [(x, y)]
        self.count = 1
        self.since = now
        self.miss = 0
        self.rmed = float(radius)        # 半径基准（算半径闸门用）
        self.jump = 0                    # 连续「疑似真位移」帧数
        self.r_jump = 0                  # 连续「半径跳变」帧数
        self.kf = Kalman2D(x, y, now)


class _Tracker:
    """**逐件**跨帧稳定性判定。

    ★ 为什么不是「整帧签名一致」：
      Hough 圆心每帧抖 3-8px，偶尔还会多解出一个假圆（实测画面里静止的
      四件物料中，蓝会偶发解出两个圆心相距约 60px 的候选）。整帧签名只要
      差一件就整串作废 —— 实测 stable 恒为 false，且假目标一出现就把四件
      真物料已经积累的确认帧数一起清零。这是「一个坏目标否定全部」的错误
      建模。

      改成逐件追踪后：每件物料各自累计「连续多少帧在 tol 像素内被同色
      找到」，互不影响。偶发假目标自己 count=1 后消失，不会干扰别人。
    """

    __slots__ = ('need', 'stale_s', 'tol', 'miss_grace', '_tracks')

    def __init__(self, need=3, stale_s=10.0, tol=55.0, miss_grace=2):
        self.need = max(1, int(need))
        self.stale_s = float(stale_s)
        self.tol = float(tol)
        self.miss_grace = max(0, int(miss_grace))
        self._tracks = []

    def update(self, hits, now=0.0):
        """返回 list[(stable, count, age_s)]，与 hits 一一对应。"""
        tracks = self._tracks
        free = list(tracks)
        matched = []
        # 先近后远地一对一匹配，避免两件物料抢同一条轨迹
        # ★ 2026-10-18 第二轮：匹配半径从固定 55px 改成「至少一个直径」。
        #   斜视几何下同一件料会**交替**只解出顶面圆和整块轮廓圆，两者中心
        #   能差 60~130px（实测绿 62、红 125、浅蓝 163）。如果按 55px 判「不是
        #   同一条轨迹」，那一帧就会新建轨迹、直接把**未平滑的霍夫值**发布出去
        #   —— 现场看到的单帧跳 60~130px 就是这么来的（中值窗根本来不及挡）。
        #   放宽到 2r 后，这种偏解会被认成同一条轨迹的「坏样本」，交给下面的
        #   半径闸门 + 中值跳变闸门处理：单帧偏解被按住，连中 3 帧才认。
        pairs = []
        for i, h in enumerate(hits):
            hr = float(getattr(h, 'radius', 0.0) or 0.0)
            for j, t in enumerate(tracks):
                if t.color_id != h.color_id:
                    continue
                # 同色只允许一条轨迹（六色各一件的命题下，同色第二件不存在），
                # 所以同色的任何候选都算「这条轨迹的观测」，位置是不是偏了交给
                # 下面的半径闸门 + 中值跳变闸门判决。这样单帧偏解永远进不了
                # 「新建轨迹 → 原样发布」这条路，宁可按住 3 帧再动。
                d = math.hypot(h.center_x - t.x, h.center_y - t.y)
                if d <= max(self.tol, 4.0 * max(hr, t.rmed)):
                    pairs.append((d, i, j))
        pairs.sort()
        used_i, used_j = set(), set()
        for d, i, j in pairs:
            if i in used_i or j in used_j:
                continue
            used_i.add(i)
            used_j.add(j)
            t = tracks[j]
            raw = (hits[i].center_x, hits[i].center_y)
            rraw = float(getattr(hits[i], 'radius', 0.0) or 0.0)
            # ── 半径闸门：同一件静止物料的顶面半径基本不变，而 Hough 偶发会
            #    解出「内圈/同色侧壁/阴影」这类假圆（半径差 20% 以上）。
            #    这类样本一律不进平滑窗、也不推进 sx/sy —— 只保留「还在」的
            #    事实，避免单个坏帧把发布坐标拽走（green/light_blue 的
            #    p95≈11-17px 跳变就是它）。
            #   ★ 阈值 0.30 → 0.15：实测绿料「整块轮廓圆」半径 100~102.5 对
            #     顶面 82.5~85（差 20.6%）、红料杯身圆 95~107 对顶面 85（差
            #     17.6%），都逃得过 30%；0.15 能把这批偏解挡住，而真实半径
            #     帧间变化只有 1~3%，不会被误杀。
            #   ★ 2026-10-18 第六轮：闸门改**非对称** —— 半径突然变大 8% 以上
            #     一律按住。物料顶面圆的半径必然小于整块轮廓圆（圆柱侧壁只会让
            #     轮廓更大），所以「变大」只可能是霍夫切到了轮廓解：现场浅蓝
            #     端盖 r=82.5、轮廓 r=92.5（+12%），旧对称闸门 15% 放它进来，
            #     发布值跟着在两者之间跳（std 1.8px、max step 12.5px）。变小则
            #     允许接受：那是从轮廓收敛回端盖，rmed 会自己往下走。
            bad_r = (t.rmed > 0.0 and rraw > 0.0
                     and (rraw > 1.25 * t.rmed or rraw < 0.65 * t.rmed))
            if bad_r and t.r_jump < 1:
                t.r_jump += 1
            else:
                if bad_r:
                    t.rmed = rraw
                else:
                    t.rmed = rraw if t.rmed <= 0.0 else 0.70 * t.rmed + 0.30 * rraw
                t.r_jump = 0
                raw_jump = math.hypot(raw[0] - t.sx, raw[1] - t.sy)
                prev_step = math.hypot(raw[0] - t.x, raw[1] - t.y)
                if raw_jump > 120.0:
                    # Huge jump: guard against single-frame outlier before resetting Kalman
                    if prev_step <= 120.0 or t.jump >= 1:
                        t.kf.reset(raw[0], raw[1], now)
                        t.sx, t.sy = raw
                        t.jump = 0
                    else:
                        t.jump += 1
                elif bad_r:
                    t.kf.reset(raw[0], raw[1], now)
                    t.sx, t.sy = raw
                    t.jump = 0
                else:
                    t.jump = 0
                    t.sx, t.sy = t.kf.update(raw[0], raw[1], now)
            t.x, t.y = raw
            t.miss = 0
            hits[i].center_x, hits[i].center_y = t.sx, t.sy
            # ★ 半径也发**平滑值**：霍夫偶尔会给同色侧壁/内圈圆（实测红 72.5~102.5、
            #   黑 72.5~90），只平滑圆心时上位机画出来的圈大小会跳 20%+，看起来
            #   像「圆不稳」。rmed 是只吃通过 15% 闸门样本的 EMA，本身就是稳定的。
            if t.rmed > 0.0:
                hits[i].radius = t.rmed
                hits[i].disc_radius = t.rmed * _DISC_FRAC_FALLBACK
            t.count += 1
            free.remove(t)
            matched.append((i, t))
        # 没匹配上的：新目标（count=1）；旧轨迹先留 miss_grace 帧再丢 ——
        # 偶发漏检（一帧没检到）如果立刻删轨，恢复那帧的平滑窗口要从头开始，
        # 发布坐标就会跳一下（实测 green/light_blue 的 p95 跳变就是这个）。
        survivors = []
        for t in free:
            t.miss += 1
            t.kf.damp_velocity(0.5)
            if t.miss <= self.miss_grace:
                survivors.append(t)
        # 没匹配上的：新目标（count=1）；旧轨迹直接丢弃（物料走了）
        for i, h in enumerate(hits):
            if i in used_i:
                continue
            t = _Track(h.color_id, h.center_x, h.center_y, now,
                       getattr(h, 'radius', 0.0))
            matched.append((i, t))
        self._tracks = [t for _, t in matched] + survivors
        # matched 的顺序是「先已匹配、后新建」，与 hits 顺序不一致 → 按下标重排
        res = [(False, 0, 0.0)] * len(hits)
        for i, t in matched:
            res[i] = (t.count >= self.need, t.count,
                      max(0.0, now - t.since) if now else 0.0)
        return res

    def reset(self):
        self._tracks = []


def filter_material_overlay_hits(hits, min_frames: int = 2):
    """Keep only confirmed valid-color (1..6) material hits for clean stream overlays."""
    need = max(1, int(min_frames))
    out = []
    for hit in hits or ():
        cid = int(getattr(hit, 'color_id', 0) or 0)
        if cid not in (1, 2, 3, 4, 5, 6):
            continue
        stable = bool(getattr(hit, 'stable', False))
        frames = int(getattr(hit, 'stable_frames', 0) or 0)
        if stable or frames >= need:
            out.append(hit)
    return out


class _PreviewJPEG:
    """One immutable idle exposure. Only HTTP consumers pay for decoding."""

    def __init__(self, data):
        self.data = bytes(data)

    @cached_property
    def bgr(self):
        try:
            return cv2.imdecode(np.frombuffer(self.data, np.uint8), cv2.IMREAD_COLOR)
        except cv2.error:
            return None


class VisionNode(Node):
    def __init__(self):
        super().__init__(_NODE)

        # ── 参数 ──────────────────────────────────────────────────
        self.declare_parameter('image_topic',
                               '/r1/camera/main/image/compressed')
        self.declare_parameter('camera', 'main')
        # ★ 0 = 每帧都算（默认）。原先默认 10，服务里写 15，撞上相机 30fps
        #   的整数分频 → 实测只有 13.4Hz，白扔一半算力。见模块 docstring。
        self.declare_parameter('process_hz', 0.0)
        # 检测参数（默认值来自 _disk_bench.py 的调参结论）
        # ★ 这一组必须与 features/detection.py 的 PARAM_TABLE 一一对应：在线
        #   调参靠 get_parameter 拿「出厂默认」，缺一个就会让界面上那个滑条
        #   没有基线。
        self.declare_parameter('scale', 0.40)
        self.declare_parameter('interp', 'linear_exact')
        self.declare_parameter('param2', 22)
        self.declare_parameter('chroma_min', 23.5)
        self.declare_parameter('chroma_black_max', 45.0)
        self.declare_parameter('sat_blue_min', 130.0)
        self.declare_parameter('disc_frac', 0.60)
        self.declare_parameter('min_visible', 0.40)
        # 圆内外色度差闸门：挡住「整块同质表面里圈出来的假圆」
        # （木板纹理、金属反光）。实测真物料 dch≥20.7、误检≤13.8。
        self.declare_parameter('dch_min', 17.2)
        # 黑料专用：黑与黑没有色度差，只能靠「盘面暗 + 环外亮」认。
        # 实测黑料盘内 V=35.6、环外台面 V=201（dval=165）。
        self.declare_parameter('black_val_max', 90.0)
        self.declare_parameter('dval_min', 40.0)
        # 黑料第二种摆法：金属顶面朝上（盘内 V≈135 不暗），靠盘外一圈黑身认。
        self.declare_parameter('black_ring_min', 0.20)
        self.declare_parameter('ring_in', 1.12)
        self.declare_parameter('ring_out', 1.38)
        self.declare_parameter('hstd_max', 26.0)
        self.declare_parameter('cvs_max', 0.45)
        self.declare_parameter('cvv_max', 0.45)
        self.declare_parameter('max_count', 6)
        self.declare_parameter('confirm_need', 3)
        self.declare_parameter('stale_s', 10.0)
        # 方位角参考点。空 = 图像中心。
        self.declare_parameter('center_x', 0.0)
        self.declare_parameter('center_y', 0.0)
        self.declare_parameter('use_image_center', True)
        # 抓取区（原始像素 x,y,w,h）：'left:0,0,426,720;right:852,0,428,720'
        self.declare_parameter('slots', '')
        self.declare_parameter('publish_empty', True)
        # 调试：把每个候选的保留/拒绝原因打到日志
        self.declare_parameter('verbose_candidates', False)
        # 发布调试叠加图元（推流画面上的圈+颜色+圆心）。检测本身不受影响，
        # 只是多发一条轻量消息；渲染与否由 r1_stream 决定。
        self.declare_parameter('publish_overlay', True)
        # 默认仅在叠加层画通过闸门并连续确认的有效物料，过滤干扰圆（需要排查拒因时再设 True）。
        self.declare_parameter('overlay_rejected', False)
        # 在线调参 HTTP 服务（上位机走 SSH 隧道直连）。
        # 0 = 关闭；默认 8091。关掉是因为「比赛时不需要」，但默认开着方便现场。
        self.declare_parameter('tune_port', 8091)
        # 颜色标定文件路径。空 = 默认 ~/.config/r1_vision/color_calib.json。
        # 单独开个参数是为了能「用一份标定跑 A/B」：临时指定另一个文件，
        # 不用动正式那份。
        self.declare_parameter('calib_path', '')

        # ── 三圆环工位（P1）───────────────────────────────────────
        # 默认开：没找到环只是不发结果，不影响物料链路；现场不需要时
        # 用 -p rings_enable:=false 关掉即可。
        self.declare_parameter('rings_enable', True)
        # 每 N 个「已处理帧」跑一次环检测。物料 10Hz 时 1 就是 10Hz；
        # 板子忙就设 2（5Hz），稳定窗口仍是 3 帧 → 约 0.6s 才判稳。
        self.declare_parameter('rings_every', 1)
        # ★ 没找到环时的降频间隔（默认 4）：全帧 Canny+findContours 实测
        #   9.5ms/次，没环时每帧跑纯属浪费；一旦检出环立刻回到每帧。
        #   物料改成每帧处理（~30Hz）后，4 就是 ~7.5Hz，占比仍可忽略。
        self.declare_parameter('rings_every_missed', 4)
        # 标定文件路径；空 = ~/.config/r1_vision/ring_station.json（不存在则
        # 用出厂默认 = 未标定，只出像素）。
        self.declare_parameter('rings_calib_path', '')
        # 下面是现场最常调的 5 个（其余门槛在 JSON 里，P1 不开滑条）
        self.declare_parameter('ring_canny_low', 60)
        self.declare_parameter('ring_canny_high', 160)
        self.declare_parameter('ring_min_confidence', 0.90)
        self.declare_parameter('ring_confirm_need', 3)
        self.declare_parameter('ring_max_jitter_px', 1.5)
        # 没找到环时是否也发「detected=false」—— 上位机靠它显示「搜索中」
        self.declare_parameter('ring_publish_empty', True)

        # ── 三个可选算法（参考工程移植：转盘 / 叠放位 / 抓取区）─────
        # ★ 默认全关：现场没有这三样实物，开着只是白烧 CPU，而且任何
        #   算法异常都可能影响主链路。上位机点按钮走 /api/v3/<name>/run
        #   单帧强制跑一次，不依赖这些开关。
        self.declare_parameter('turntable_enable', False)
        self.declare_parameter('stacked_enable', False)
        self.declare_parameter('pickup_enable', False)
        # 打开后每 N 个已处理帧跑一次（默认 3 ≈ 10Hz）；叠放位要连续帧
        # 才判稳，所以默认 3 是「既积累样本又不拖帧率」的折中。
        self.declare_parameter('turntable_every', 3)
        self.declare_parameter('stacked_every', 3)
        self.declare_parameter('pickup_every', 3)
        self.declare_parameter('initial_mode', 'default')

        gp = self.get_parameter
        self.image_topic = str(gp('image_topic').value)
        self.camera = str(gp('camera').value)
        self.process_hz = float(gp('process_hz').value)
        self.max_count = int(gp('max_count').value)
        self.verbose = bool(gp('verbose_candidates').value)
        self.publish_overlay = bool(gp('publish_overlay').value)
        self.overlay_rejected = bool(gp('overlay_rejected').value)

        # ── 颜色标定：必须在 _build_cfg 之前把盘载入 ────────────────
        # 顺序反了的话第一帧会用出厂阈值跑一遍，而现场最怕的就是
        # 「开机头几帧判错色」被上层当成真值。
        calib_path = str(gp('calib_path').value or '').strip() or None
        self.calib = ColorCalib(path=calib_path)
        self._calib_load = self.calib.load()
        self.calib.set_base(chroma_min=float(gp('chroma_min').value),
                            chroma_black_max=float(gp('chroma_black_max').value),
                            sat_blue_min=float(gp('sat_blue_min').value))

        self.cfg = self._build_cfg({})

        self.center = None
        if not bool(gp('use_image_center').value):
            self.center = (float(gp('center_x').value),
                           float(gp('center_y').value))
        self.slots = _parse_slots(str(gp('slots').value))
        self.publish_empty = bool(gp('publish_empty').value)
        self.tracker = _Tracker(int(gp('confirm_need').value),
                                float(gp('stale_s').value))
        # 框选学习的撤销点（只留最近一次；框错了就撤回，不至于把标定弄坏）
        self._rect_undo = None

        # ── 三圆环检测器 ───────────────────────────────────────────
        # ★ 初始化失败只禁用圆环，绝不能让整个视觉节点起不来：
        #   这个节点还担着物料识别，环是 P1 新增功能。
        self.rings_enable = bool(gp('rings_enable').value)
        self.rings_every = max(1, int(gp('rings_every').value))
        # 没找到环时降频跑：现场大部分时间画面里没有环，全帧 Canny+轮廓
        # 白烧 ~9.5ms/帧（10Hz 就是 ~10% 单核）。有环时立刻恢复每帧。
        self.rings_every_missed = max(1, int(gp('rings_every_missed').value))
        self._ring_last_detected = False
        self.ring_publish_empty = bool(gp('ring_publish_empty').value)
        self.ring_det = None
        self._ring_last = None
        self._ring_frames = 0
        if self.rings_enable:
            try:
                ring_path = str(gp('rings_calib_path').value or '').strip()
                if not ring_path:
                    # 与 ~/tools/ring_calib.py 的默认输出路径一致：
                    # 标定工具写这一份 → 重启节点即生效，不需要改 systemd。
                    _default = os.path.expanduser(
                        '~/.config/r1_vision/ring_station.json')
                    ring_path = _default if os.path.exists(_default) else ''
                ring_cfg = load_ring_cfg(
                    ring_path or None,
                    overrides=dict(
                        canny_low=int(gp('ring_canny_low').value),
                        canny_high=int(gp('ring_canny_high').value),
                        minimum_confidence=float(
                            gp('ring_min_confidence').value),
                        stable_frame_count=int(
                            gp('ring_confirm_need').value),
                        maximum_center_jitter_px=float(
                            gp('ring_max_jitter_px').value)))
                self.ring_det = RingStationDetector(ring_cfg)
                self.get_logger().info(
                    '圆环检测器就绪：%s，Canny(%d,%d)，置信度≥%.2f，'
                    '确认 %d 帧'
                    % ('已标定' if ring_cfg.calibrated else '未标定（只出像素）',
                       ring_cfg.canny_low, ring_cfg.canny_high,
                       ring_cfg.minimum_confidence,
                       ring_cfg.stable_frame_count))
            except Exception as exc:                       # noqa: BLE001
                self.rings_enable = False
                self.get_logger().warning(
                    '圆环检测器初始化失败，已禁用（物料识别不受影响）：%s'
                    % exc)

        # ── 发布/订阅 ─────────────────────────────────────────────
        sub_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST, depth=1,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE)
        pub_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST, depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE)
        self.pub = self.create_publisher(MaterialDetection,
                                        '/r1/vision/materials', pub_qos)
        self.pub_ov = self.create_publisher(OverlaySet, '/r1/overlay/main',
                                            10)
        # 三圆环结果单独一条话题：上位机可以只订它，不必解析物料消息
        self.pub_rings = self.create_publisher(
            RingStationDetection, '/r1/vision/rings', pub_qos)
        self.pub_turntable = self.create_publisher(
            TurntableDetection, '/r1/vision/turntable', pub_qos)
        self.pub_pickup = self.create_publisher(
            PickupDetection, '/r1/vision/pickup', pub_qos)
        from .station_qr import StationQR
        self._station_qr = StationQR(self, sub_qos, CompressedImage, TaskCode,
            self.create_publisher(TaskCode, '/r1/vision/station_qr', pub_qos))
        self._ov_seq = 0
        self.sub = self.create_subscription(
            CompressedImage, self.image_topic, self._on_image, sub_qos)

        self._last_process = 0.0
        self._min_interval = (1.0 / self.process_hz) if self.process_hz > 0 else 0.0
        self._frames_in = 0
        self._frames_done = 0
        self._frames_skipped = 0
        self._decode_fail = 0
        # 发布帧率 EMA + 最后一次处理的时刻：/api/v3/state 的「连接健康」用。
        # 只看 frames_in 涨没涨分不出「相机停了 3 秒」和「帧率本来就低」，
        # 所以额外记一个单调时钟，让上位机能显示「最后一帧在 0.3 秒前」。
        self._fps_ema = 0.0
        self._last_proc_t = 0.0
        self._last = None                       # (hits, stable, count, age, ms)
        self._preview_source = None
        self._last_image_t = 0.0
        self._tuning = {}
        self._t_status = self.create_timer(5.0, self._status_tick)

        self.get_logger().info(
            '物料识别节点启动：订阅 %s，处理上限 %s，缩放 %.2f，'
            'param2=%d，chroma_min=%.1f，确认帧数 %d，抓取区 %d 个'
            % (self.image_topic,
               ('每帧（不限速）' if self.process_hz <= 0
                else '%.1fHz' % self.process_hz),
               self.cfg.scale,
               self.cfg.param2, self.cfg.chroma_min,
               self.tracker.need, len(self.slots)))
        if self.ring_det is not None:
            self.get_logger().info(
                '圆环检测：每 %d 帧一次，标定=%s'
                % (self.rings_every,
                   '是' if self.ring_det.cfg.calibrated else '否（只出像素）'))

        # ── 三个可选算法：只建对象、不做检测（失败只记日志）───────
        self._mode_lock = threading.Lock()
        self._init_algorithms(gp)
        self._default_mode_flags = {
            'materials': True,
            'rings': bool(self.rings_enable and self.ring_det is not None),
            'turntable': bool(self._algo_enable.get('turntable', False)),
            'pickup': bool(self._algo_enable.get('pickup', False)),
            'stacked': bool(self._algo_enable.get('stacked', False)),
            'turntable_every': int(self._algo_every.get('turntable', 3)),
            'pickup_every': int(self._algo_every.get('pickup', 3)),
            'stacked_every': int(self._algo_every.get('stacked', 3)),
        }
        self._vision_mode = 'default'
        self._raw_vision_mode = 'default'
        self._ov_had_items = False
        self._run_materials = True
        self._run_rings = bool(self.rings_enable and self.ring_det is not None)
        init_mode = str(gp('initial_mode').value or 'default').strip()
        if init_mode and init_mode.lower() != 'default':
            self.set_vision_mode(init_mode, reset_history=False)
        self.srv_mode = self.create_service(
            SetVisionMode, '/r1/vision/set_mode', self._on_set_mode)

        # ── 在线调参服务（后台线程，不影响检测回调）─────────────
        self._tune_srv = None
        self._tune_thread = None
        self._start_tune_server(int(gp('tune_port').value))

    # ── 在线调参服务 ────────────────────────────────────────────
    def _start_tune_server(self, port):
        """把调参 HTTP 服务跑在**本进程的守护线程**里。

        ★ 为什么不独立成进程：独立进程改参数要走 ROS 参数服务，单次往返
          1.2-2s（每次都是新进程启动），拖滑条根本没法用。进程内直连是
          唯一能做到「改完下一帧就是新参数」的形态。
        ★ 为什么用守护线程：主线程退出（systemctl stop）时它不能拖住进程。
        ★ 端口被占时只警告不崩：调参是辅助功能，不能因为它让识别挂掉。
        """
        if port <= 0:
            self.get_logger().info('HTTP API v3 服务已关闭（tune_port<=0）')
            return
        state = tune_server.STATE
        state.attach(self, defaults=self.defaults())
        srv_holder = {}

        def run():
            try:
                from http.server import ThreadingHTTPServer
                srv = ThreadingHTTPServer(('0.0.0.0', port), tune_server.Handler)
                srv.daemon_threads = True
                srv_holder['srv'] = srv
                self.get_logger().info(
                    'HTTP API v3 服务：http://0.0.0.0:%d/api/v3/health' % port)
                srv.serve_forever()
            except OSError as exc:
                self.get_logger().warning(
                    'HTTP API v3 服务启动失败（端口 %d）：%s —— 识别不受影响'
                    % (port, exc))
            except Exception as exc:                       # noqa: BLE001
                self.get_logger().warning('HTTP API v3 服务异常退出：%s' % exc)

        th = threading.Thread(target=run, name='tune-http', daemon=True)
        th.start()
        self._tune_thread = th
        self._tune_srv = srv_holder

    def destroy_node(self):
        # 先关 HTTP 服务再销毁节点：否则 ROS 端点已销毁，请求进来会报错刷屏
        tune_server.STATE.detach()
        holder = getattr(self, '_tune_srv', None) or {}
        srv = holder.get('srv')
        if srv is not None:
            try:
                srv.shutdown()
                srv.server_close()
            except Exception:                              # noqa: BLE001
                pass
        return super().destroy_node()

    # ── 主回调 ──────────────────────────────────────────────────
    # ── 三个可选算法（转盘 / 叠放位 / 抓取区）────────────────────
    # 算法本体在 turntable_detect.py / stacked_detect.py / pickup_detect.py，
    # 都是纯 cv2/numpy、不 import ROS。这里只做「建对象 / 单帧跑 / 缓存 /
    # 参数读写」，HTTP 层（features/<name>.py）通过下面的方法访问。
    def _preview_bgr(self):
        # Capture one reference. A slow HTTP decode cannot overwrite a newer
        # callback, publish a result, or enter the detector stability window.
        src = self._preview_source
        return src.bgr if isinstance(src, _PreviewJPEG) else src

    def latest_frame(self):
        """最近一帧 BGR 的拷贝；还没收到帧时返回 None。"""
        frame = self._preview_bgr()
        return None if frame is None else frame.copy()

    def _encode_jpeg(self, frame, quality=88):
        ok, buffer = cv2.imencode('.jpg', frame,
                                  [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
        if not ok:
            raise RuntimeError('JPEG 编码失败')
        return buffer.tobytes()

    @staticmethod
    def _param_bool(gp, name, default=False):
        try:
            return bool(gp(name).value)
        except Exception:                              # noqa: BLE001
            return default

    @staticmethod
    def _param_int(gp, name, default):
        try:
            return int(gp(name).value)
        except Exception:                              # noqa: BLE001
            return default

    def _scan_cv(self, bgr, want_rows):
        """主链路颜色分割路径。"""
        if self._vision_mode == 'turntable_pick':
            return scan_hsv_contours(bgr, self.cfg, top_only=True), None
        if want_rows:
            return scan(bgr, self.cfg, return_all=True)
        return scan(bgr, self.cfg), None

    def _init_algorithms(self, gp):
        """建三个检测器（默认关，不进主链路）。失败只记日志，识别照跑。"""
        self._algo = {}
        self._algo_errors = {}
        self._last_hits = []
        self._algo_enable = {
            'turntable': self._param_bool(gp, 'turntable_enable'),
            'stacked': self._param_bool(gp, 'stacked_enable'),
            'pickup': self._param_bool(gp, 'pickup_enable'),
        }
        self._algo_every = {
            name: max(1, self._param_int(gp, name + '_every', 3))
            for name in ('turntable', 'stacked', 'pickup')
        }
        self._algo_count = {name: 0 for name in self._algo_every}

        # 转盘仅在初始化和重载时读取标定、颜色与三物料种子。
        try:
            from . import turntable_detect as _module
            document = _module.load_document()
            detector, seed_error = _module.make_detector(document=document, warn=self.get_logger().warning)
            self._algo['turntable'] = {
                'module': _module, 'document': document, 'detector': detector,
                'last': None, 'last_obj': None, 'last_ms': 0.0, 'stamp': 0.0,
                'seed_error': seed_error,
            }
        except Exception as exc:                       # noqa: BLE001
            self._algo_errors['turntable'] = '%s: %s' % (type(exc).__name__, exc)
            self.get_logger().warning('转盘检测模块加载失败（不影响识别）：%s' % exc)

        # 叠放位（依赖三圆环工位标定；未标定时检测会诚实返回失败）
        try:
            from . import stacked_detect as _module
            document = _module.load_document()
            ring_config = self._stack_profile()
            detector = _module.make_detector(document=document,
                                             ring_config=ring_config)
            self._algo['stacked'] = {
                'module': _module, 'document': document, 'detector': detector,
                'ring_config': ring_config,
                'last': None, 'last_obj': None, 'last_ms': 0.0, 'stamp': 0.0,
            }
        except Exception as exc:                       # noqa: BLE001
            self._algo_errors['stacked'] = '%s: %s' % (type(exc).__name__, exc)
            self.get_logger().warning('叠放位模块加载失败（不影响识别）：%s' % exc)

        # 抓取区（复用主链路 hits + 平滑坐标，不做颜色识别）
        try:
            from . import pickup_detect as _module
            document = _module.load_document()
            _module.reset_motion()
            self._algo['pickup'] = {
                'module': _module, 'document': document, 'detector': None,
                'last': None, 'last_obj': None, 'last_ms': 0.0, 'stamp': 0.0,
            }
        except Exception as exc:                       # noqa: BLE001
            self._algo_errors['pickup'] = '%s: %s' % (type(exc).__name__, exc)
            self.get_logger().warning('抓取区模块加载失败（不影响识别）：%s' % exc)

        self.get_logger().info(
            '可选算法已就绪：%s（默认关；上位机点按钮单帧跑）'
            % ('、'.join(sorted(self._algo)) or '无'))

    def _algo_positions(self):
        """主链路 _Tracker 的平滑坐标 {color_id: (sx, sy)}，抓取区判「动/停」用。"""
        positions = {}
        try:
            for track in list(getattr(self.tracker, '_tracks', ()) or ()):
                try:
                    positions[int(track.color_id)] = (float(track.sx),
                                                     float(track.sy))
                except Exception:                      # noqa: BLE001
                    continue
        except Exception:                              # noqa: BLE001
            return {}
        return positions

    def _algo_state(self, name):
        """算法当前状态（严格按契约字段；模块没加载/没跑过也返回诚实结果）。"""
        entry = self._algo.get(name)
        if entry is None:
            return {'available': False, 'enabled': False, 'detected': False,
                    'detail': '算法模块未加载：%s'
                              % (self._algo_errors.get(name) or name)}
        state = entry.get('last')
        if state is None:
            state = entry['module'].empty_state(
                '还没跑过：点「跑一次」或打开 %s_enable' % name)
            if name == 'turntable' and entry.get('detector') is not None:
                cfg = entry['detector'].config
                state['effective_radius_px'] = [cfg.minimum_radius_px, min(720., cfg.maximum_radius_px)]
        state = dict(state)
        state['available'] = True
        state['enabled'] = bool(self._algo_enable.get(name, False))
        return state

    def _algo_put(self, name, state, obj, ms):
        entry = self._algo[name]
        entry['last'] = state
        entry['last_obj'] = obj
        entry['last_ms'] = float(ms)
        entry['stamp'] = time.monotonic()

    def _algo_summary(self):
        summary = {}
        for name in ('turntable', 'stacked', 'pickup'):
            try:
                state = self._algo_state(name)
            except Exception:                          # noqa: BLE001
                continue
            summary[name] = {
                'available': bool(state.get('available')),
                'enabled': bool(state.get('enabled')),
                'detected': bool(state.get('detected')),
                'process_ms': round(float(state.get('process_ms') or 0.0), 2),
                'detail': str(state.get('detail') or ''),
            }
        return summary

    def algorithm_status(self, name):
        return self._algo_state(name)

    def algorithm_run(self, name, frame=None, *, with_object=False):
        """对最近一帧强制跑一次（单帧，不依赖 enable 开关）。"""
        entry = self._algo.get(name)
        if entry is None:
            raise RuntimeError('算法模块未加载：%s'
                               % (self._algo_errors.get(name) or name))
        frame = self.latest_frame() if frame is None else frame
        if frame is None:
            raise RuntimeError('还没有收到过图像帧（相机流未就绪？）')
        module = entry['module']
        started = time.monotonic()
        if name == 'pickup':
            if not with_object and self._vision_mode == 'idle':
                # A cold idle node has no live hits. Scan the requested image
                # once without updating tracks or publishing a control sample.
                hits, _ = self._scan_cv(frame, False)
                hits = self._decorate(hits, frame.shape)
                positions = {}
            else:
                hits = list(getattr(self, '_last_hits', ()) or ())
                positions = self._algo_positions()
            state = module.detect_frame(
                hits, document=entry['document'],
                positions=positions, timestamp=time.monotonic())
            obj = state
        else:
            if entry.get('detector') is None:
                raise RuntimeError('检测器未就绪：%s'
                                   % (self._algo_errors.get(name) or name))
            obj = module.detect_frame(entry['detector'], frame)
            if name == 'stacked':
                state = module.result_to_state(obj, entry['document'])
            else:
                state = module.result_to_state(obj)
        ms = (time.monotonic() - started) * 1000.0
        state = dict(state)
        state['available'] = True
        state['enabled'] = bool(self._algo_enable.get(name, False))
        self._algo_put(name, state, obj, ms)
        if with_object:
            return state, obj
        return {'result': state, 'process_ms': round(ms, 2)}

    def algorithm_preview(self, name):
        """跑一次 + 返回标注 JPEG（`('jpeg', bytes, meta)` 的 bytes/meta）。"""
        entry = self._algo.get(name)
        if entry is None:
            raise RuntimeError('算法模块未加载：%s'
                               % (self._algo_errors.get(name) or name))
        if entry.get('last_obj') is None:
            self.algorithm_run(name)
        frame = self.latest_frame()
        if frame is None:
            raise RuntimeError('还没有收到过图像帧（相机流未就绪？）')
        module = entry['module']
        try:
            if name == 'pickup':
                annotated = module.draw(frame, entry['last_obj'],
                                        entry['document'])
            else:
                annotated = module.draw(frame, entry['last_obj'])
        except Exception as exc:                       # noqa: BLE001
            self.get_logger().warning('算法标注失败（返回原图）：%s' % exc)
            annotated = frame
        jpeg = self._encode_jpeg(annotated)
        state = entry.get('last') or {}
        meta = {
            'feature': name,
            'enabled': bool(self._algo_enable.get(name, False)),
            'process_ms': round(float(entry.get('last_ms') or 0.0), 2),
            'detected': bool(state.get('detected')),
            'detail': str(state.get('detail') or ''),
            'image_width': int(frame.shape[1]),
            'image_height': int(frame.shape[0]),
        }
        return jpeg, meta

    def algorithm_params(self, name):
        entry = self._algo.get(name)
        if entry is None:
            raise RuntimeError('算法模块未加载：%s'
                               % (self._algo_errors.get(name) or name))
        return entry['module'].param_specs(entry['document'])

    def algorithm_set(self, name, key, value):
        """改一个参数（内存生效；越界夹取；改完重建检测器）。"""
        entry = self._algo.get(name)
        if entry is None:
            raise RuntimeError('算法模块未加载：%s'
                               % (self._algo_errors.get(name) or name))
        document, applied = entry['module'].set_param(entry['document'],
                                                      key, value)
        self._algo_rebuild(name, document)
        return {'feature': name, 'key': str(key), 'value': applied,
                'params': entry['module'].param_specs(document)}

    def _algo_rebuild(self, name, document):
        entry = self._algo[name]
        module = entry['module']
        entry['document'] = document
        if name == 'turntable':
            detector, seed_error = module.make_detector(document=document, warn=self.get_logger().warning)
            entry['detector'] = detector
            entry['seed_error'] = seed_error
        elif name == 'stacked':
            entry['detector'] = module.make_detector(
                document=document, ring_config=entry.get('ring_config'))
        else:
            module.reset_motion()
        entry['last'] = None
        entry['last_obj'] = None

    def algorithm_save(self, name):
        entry = self._algo.get(name)
        if entry is None:
            raise RuntimeError('算法模块未加载：%s'
                               % (self._algo_errors.get(name) or name))
        path = entry['module'].save_document(entry['document'])
        return {'feature': name, 'saved': str(path)}

    def algorithm_reset(self, name):
        entry = self._algo.get(name)
        if entry is None:
            raise RuntimeError('算法模块未加载：%s'
                               % (self._algo_errors.get(name) or name))
        module = entry['module']
        document = module.default_document()
        path = module.save_document(document)
        self._algo_rebuild(name, document)
        return {'feature': name, 'saved': str(path),
                'params': module.param_specs(document),
                'state': self._algo_state(name)}

    def algorithm_calibrate(self, name, frames=8):
        """叠放位标定：连续抓 N 帧找中环/上下基准线（没有实物时诚实失败）。"""
        entry = self._algo.get(name)
        if entry is None:
            raise RuntimeError('算法模块未加载：%s'
                               % (self._algo_errors.get(name) or name))
        module = entry['module']
        frames = max(1, min(int(frames or 8), 20))
        captured = []
        deadline = time.monotonic() + max(2.0, frames * 0.4)
        while len(captured) < frames and time.monotonic() < deadline:
            frame = self.latest_frame()
            if frame is not None:
                captured.append(frame)
            time.sleep(0.1)
        if not captured:
            raise RuntimeError('还没有收到过图像帧（相机流未就绪？）')
        result = module.calibrate(captured, entry.get('ring_config'))
        return result

    def pickup_set_region(self, name, x0, y0, x1, y1):
        entry = self._algo.get('pickup')
        if entry is None:
            raise RuntimeError('抓取区算法模块未加载：%s'
                               % (self._algo_errors.get('pickup') or 'pickup'))
        module = entry['module']
        document = module.set_region(entry['document'], name, x0, y0, x1, y1)
        entry['document'] = document
        module.reset_motion()
        entry['last'] = None
        entry['last_obj'] = None
        return {'feature': 'pickup', 'region': str(name),
                'calibrated': bool(document.get('calibrated')),
                'regions': document.get('regions'),
                'params': module.param_specs(document)}

    def pickup_clear_regions(self):
        entry = self._algo.get('pickup')
        if entry is None:
            raise RuntimeError('抓取区算法模块未加载：%s'
                               % (self._algo_errors.get('pickup') or 'pickup'))
        module = entry['module']
        document = module.clear_regions(entry['document'])
        entry['document'] = document
        module.reset_motion()
        entry['last'] = None
        entry['last_obj'] = None
        return {'feature': 'pickup', 'cleared': True,
                'calibrated': False, 'regions': document.get('regions')}

    def _on_set_mode(self, request, response):
        ok, active, msg = self.set_vision_mode(
            request.mode, reset_history=bool(request.reset_history)
        )
        response.success = bool(ok)
        response.active_mode = str(active)
        response.message = str(msg)
        return response

    def _stack_profile(self):
        path = str(self.get_parameter("rings_calib_path").value or "").strip()
        root, _ = os.path.splitext(path or "~/.config/r1_vision/ring_station.json")
        try:
            return load_ring_cfg(root + "_stack.json")
        except (OSError, ValueError, TypeError) as exc:
            self.get_logger().warning(f"二层标定无效，暂时仅输出像素以便重标。{exc}")
            return load_ring_cfg()

    def _reload_station(self, mode):
        if mode == "ring_station":
            try:
                self.rings_reload()
            except (OSError, ValueError, TypeError) as exc:
                self.get_logger().warning(f"一层标定无效，暂时仅输出像素以便重标。{exc}")
                self.ring_det = RingStationDetector(load_ring_cfg())
        elif mode == "ring_stacking":
            entry = self._algo.get("stacked")
            if entry is None:
                raise ValueError("码垛视觉模块不可用")
            entry["ring_config"] = self._stack_profile()
            self._algo_rebuild("stacked", entry["document"])
        elif mode == "turntable":
            if "turntable" not in self._algo:
                raise ValueError("转盘检测器不可用")
            # Reload only auxiliary files. Keep unsaved tuning edits in memory.
            self._algo_rebuild("turntable", self._algo["turntable"]["document"])

    def set_vision_mode(self, mode: str, reset_history: bool = True):
        """切换视觉工位工作模式并可选清零检测历史。"""
        with self._mode_lock:
            try:
                flags = compute_mode_flags(mode, self._default_mode_flags)
            except ValueError as exc:
                return False, self._vision_mode, str(exc)
            norm = flags['mode']
            if reset_history:
                try:
                    self._reload_station(norm)
                except (ValueError, OSError, TypeError) as exc:
                    return False, self._vision_mode, str(exc)
            try:
                self._station_qr.activate(norm == "station_qr")
            except Exception as exc:
                return False, self._vision_mode, f"扫码相机未就绪 ({exc})"
            self._vision_mode = norm
            self._raw_vision_mode = str(mode or 'default').strip().lower()
            self._run_materials = bool(flags['materials'])
            self._run_rings = bool(flags['rings'] and self.ring_det is not None)
            self._algo_enable['turntable'] = bool(flags['turntable'])
            self._algo_enable['pickup'] = bool(flags['pickup'])
            self._algo_enable['stacked'] = bool(flags['stacked'])
            self._algo_every['turntable'] = int(flags['turntable_every'])
            self._algo_every['pickup'] = int(flags['pickup_every'])
            self._algo_every['stacked'] = int(flags['stacked_every'])
            for k in self._algo_count:
                self._algo_count[k] = 0

            if reset_history:
                self.tracker._tracks.clear()
                self._last_hits = []
                if self.ring_det is not None:
                    self.ring_det.reset()
                self._ring_last = None
                self._ring_last_detected = False
                for name in ('turntable', 'stacked', 'pickup'):
                    entry = self._algo.get(name)
                    if entry is None:
                        continue
                    entry['last'] = None
                    entry['last_obj'] = None
                    if name == 'pickup':
                        entry['module'].reset_motion()
                    elif entry.get('detector') is not None and hasattr(entry['detector'], 'reset'):
                        entry['detector'].reset()

            self.get_logger().info(
                '视觉模式切换 -> %s (reset=%s, materials=%s, turntable=%s, pickup=%s, rings=%s, stacked=%s)'
                % (norm, reset_history, self._run_materials,
                   self._algo_enable['turntable'], self._algo_enable['pickup'],
                   self._run_rings, self._algo_enable['stacked']))
            return True, norm, f'vision mode set to {norm}'

    def _algo_tick(self, bgr, hits, now, stamp=None):
        """开着的算法按 every 降频跑；异常只记日志，绝不拖垮主链路。"""
        if not any(self._algo_enable.values()):
            return
        for name in ('turntable', 'stacked', 'pickup'):
            if not self._algo_enable.get(name) or name not in self._algo:
                continue
            self._algo_count[name] += 1
            if self._algo_count[name] % max(1, self._algo_every.get(name, 3)) != 0:
                continue
            try:
                # A simultaneous HTTP preview must never get stamped as a
                # newer camera exposure by reading the shared "last" cache.
                state, obj = self.algorithm_run(name, bgr, with_object=True)
                if stamp is not None:
                    if name == 'turntable' and obj is not None:
                        self.pub_turntable.publish(self._to_turntable_msg(stamp, obj))
                    elif name == 'pickup' and state is not None:
                        self.pub_pickup.publish(self._to_pickup_msg(stamp, state))
                    elif name == 'stacked' and obj is not None:
                        self.pub_rings.publish(self._stacked_to_ring_msg(stamp, obj))
            except Exception as exc:                   # noqa: BLE001
                self.get_logger().warning(
                    '%s 算法失败（不影响识别）：%s' % (name, exc),
                    throttle_duration_sec=10.0)

    # ── 三圆环：强制跑一次 / 标注预览（不依赖节点缓存是否刚好有结果）──
    def rings_run(self, frame=None):
        if self.ring_det is None:
            raise RuntimeError('三圆环检测未启用（rings_enable=false）')
        frame = self.latest_frame() if frame is None else frame
        if frame is None:
            raise RuntimeError('还没有收到过图像帧（相机流未就绪？）')
        result = self.ring_det.detect(frame)
        self._ring_last = result
        self._ring_last_detected = bool(result.detected)
        rings = getattr(result, 'rings', ()) or ()
        return {
            'detected': bool(result.detected),
            'stable': bool(getattr(result, 'stable', False)),
            'calibrated': bool(getattr(result, 'calibrated', False)),
            'confidence': round(float(getattr(result, 'confidence', 0.0) or 0.0), 3),
            'detail': str(getattr(result, 'detail', '') or ''),
            'process_ms': round(float(getattr(result, 'process_ms', 0.0) or 0.0), 2),
            'ring_count': len(rings),
        }

    def rings_reload(self, path=''):
        def gp(name, default):
            try:
                return self.get_parameter(name).value
            except Exception:                          # noqa: BLE001
                return default

        ring_path = str(path or gp('rings_calib_path', '') or '').strip()
        if not ring_path:
            default_path = os.path.expanduser(
                '~/.config/r1_vision/ring_station.json')
            ring_path = default_path if os.path.exists(default_path) else ''
        ring_cfg = load_ring_cfg(
            ring_path or None,
            overrides=dict(
                canny_low=int(gp('ring_canny_low', 60)),
                canny_high=int(gp('ring_canny_high', 160)),
                minimum_confidence=float(gp('ring_min_confidence', 0.90)),
                stable_frame_count=int(gp('ring_confirm_need', 3)),
                maximum_center_jitter_px=float(
                    gp('ring_max_jitter_px', 1.5))))
        self.ring_det = RingStationDetector(ring_cfg)
        self._ring_last = None
        self._ring_last_detected = False
        self.rings_enable = True
        self.get_logger().info(
            '圆环检测标定已重载：%s (%s)'
            % ('已标定' if ring_cfg.calibrated else '未标定',
               ring_path or 'default'))
        return {
            'reloaded': True,
            'calibrated': bool(ring_cfg.calibrated),
            'path': ring_path,
            'reference_yaw_deg': float(ring_cfg.reference_yaw_deg),
            'ring_count': len(ring_cfg.reference_centers_px),
        }

    # ── 三圆环：只读参数表（v3 形状，值来自 ROS 参数/当前生效项）──
    def rings_params(self):
        def gp(name, default):
            try:
                return self.get_parameter(name).value
            except Exception:                          # noqa: BLE001
                return default

        rows = (
            ('rings_enable', '三圆环检测开关', 'bool', bool(self.rings_enable), True,
             1, 0, '关掉后不跑三圆环，省算力；改 systemd 单元或 ros2 param set'),
            ('rings_every', '命中后每 N 帧检测一次', 'int', int(self.rings_every), 1,
             1, 30, '越大越省算力，但环更新越慢'),
            ('rings_every_missed', '未命中时每 N 帧检测一次', 'int', int(self.rings_every_missed), 4,
             1, 60, '未命中时降低重试频率'),
            ('ring_canny_low', 'Canny 低阈值', 'int', int(gp('ring_canny_low', 60)), 60,
             0, 255, '边缘检测灵敏度下限'),
            ('ring_canny_high', 'Canny 高阈值', 'int', int(gp('ring_canny_high', 160)), 160,
             1, 400, '边缘检测灵敏度上限'),
            ('ring_min_confidence', '最小置信度', 'float',
             float(gp('ring_min_confidence', 0.90)), 0.9, 0.05, 1.0, '低于此值判为未命中'),
            ('ring_confirm_need', '连续确认帧数', 'int',
             int(gp('ring_confirm_need', 3)), 3, 1, 20, '连续 N 帧一致才判稳定'),
            ('ring_max_jitter_px', '圆心抖动上限', 'float',
             float(gp('ring_max_jitter_px', 1.5)), 1.5, 0.1, 30.0, '像素，越小越严格'),
        )
        params = []
        for key, label, kind, value, default, lo, hi, note in rows:
            params.append({
                'key': key,
                'label': label,
                'group': '三圆环',
                'kind': kind,
                'value': value,
                'default': default,
                'source': 'ros',
                'shadowed': None,
                'min': lo,
                'max': hi,
                'lo': lo,
                'hi': hi,
                'note': note,
            })
        return params

    def rings_preview(self, frame=None):
        frame = self.latest_frame() if frame is None else frame
        if frame is None:
            raise RuntimeError('还没有收到过图像帧（相机流未就绪？）')
        result = getattr(self, '_ring_last', None)
        annotated = frame.copy()
        for obs in getattr(result, 'rings', ()) or ():
            center = (int(round(float(obs.center_x))),
                      int(round(float(obs.center_y))))
            radius = max(1, int(round(float(obs.diameter_px) / 2.0)))
            cv2.circle(annotated, center, radius, (0, 255, 0), 2, cv2.LINE_AA)
            cv2.circle(annotated, center, 4, (0, 0, 255), -1)
        count = len(getattr(result, 'rings', ()) or ())
        detected = bool(getattr(result, 'detected', False))
        cv2.putText(annotated, 'RINGS detected=%s count=%d' % (detected, count),
                    (16, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                    (0, 255, 0), 2, cv2.LINE_AA)
        jpeg = self._encode_jpeg(annotated)
        meta = {
            'feature': 'rings',
            'detected': detected,
            'ring_count': count,
            'process_ms': round(float(getattr(result, 'process_ms', 0.0) or 0.0), 2),
            'detail': str(getattr(result, 'detail', '') or '还没跑过圆环检测'),
            'image_width': int(frame.shape[1]),
            'image_height': int(frame.shape[0]),
        }
        return jpeg, meta

    def _on_image(self, msg):
        self._frames_in += 1
        if self._vision_mode == "station_qr":
            return
        now = time.monotonic()
        if not (self._run_materials or self._run_rings or any(self._algo_enable.values())):
            self._frames_skipped += 1
            self._fps_ema = self._last_proc_t = 0.0
            if not len(msg.data):
                self._decode_fail += 1
                self._preview_source = None
                return
            self._preview_source = _PreviewJPEG(msg.data)
            self._last_image_t = now
            return
        if self._min_interval and (now - self._last_process) < self._min_interval:
            self._frames_skipped += 1
            return
        self._last_process = now

        buf = msg.data
        if isinstance(buf, (bytes, bytearray)):
            buf = bytes(buf)
        else:                                   # 极端情况下可能拿到 array('B')
            buf = np.asarray(buf, dtype=np.uint8).tobytes()
        if not buf:
            self._decode_fail += 1
            return
        # 物料检测要颜色（灰度会丢色相）。BGR 解码 7.8ms @1280x720。
        bgr = cv2.imdecode(np.frombuffer(buf, np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            self._decode_fail += 1
            self.get_logger().warning('JPEG 解码失败（%d 字节）' % len(buf),
                                      throttle_duration_sec=5.0)
            return

        t0 = time.monotonic()
        # 留一份引用给 /api/v3/detection/preview 回放（不是拷贝：这张图在本回调里已不再被改）
        self._preview_source = bgr
        self._last_image_t = now
        # 需要「被拒候选明细」的场合：打日志、或要在画面上画出拒绝原因
        want_rows = self.verbose or (self.publish_overlay
                                     and self.overlay_rejected)
        # ── 物料识别：纯颜色分割 + 霍夫圆盘统计 ────────────────────
        if self._run_materials:
            hits, rows = self._scan_cv(bgr, want_rows)
        else:
            hits, rows = [], None
        ms = (time.monotonic() - t0) * 1000.0
        self._frames_done += 1
        # 帧率 EMA（约 20~30 帧收敛）：总览页显示「29.6 fps」用这个值。
        # 用处理间隔而不是相机时间戳：上位机关心的是「结果多久更新一次」。
        if self._last_proc_t > 0.0:
            dtp = now - self._last_proc_t
            if dtp > 0.0:
                inst = 1.0 / dtp
                self._fps_ema = (inst if self._fps_ema <= 0.0
                                 else 0.9 * self._fps_ema + 0.1 * inst)
        self._last_proc_t = now

        if self._run_materials:
            hits = self._decorate(hits, bgr.shape)
            per = self.tracker.update(hits, now)
        else:
            per = []
        # ★ 同色一帧多命中 = 假圆：六色各一件的命题下，同一个色号不可能同时有
        #   两件。实测 20s 里黄料有一帧同时解出真圆和 127px 外的假圆，假的那个
        #   因为「一对一匹配」抢不到轨迹，会被当新目标**原样发布**，把 std 从
        #   0.3px 拉到 10px（红/黄偶发的大跳全是这个）。这里按色号去重：优先
        #   保留已稳的、其次命中帧数多的，其余直接从本帧结果里剔掉。
        if len(hits) > 1:
            best = {}
            for h, (ok, cnt, age) in zip(hits, per):
                res = (1 if ok else 0, int(cnt), float(h.score))
                cur = best.get(int(h.color_id))
                if cur is None or res > cur[0]:
                    best[int(h.color_id)] = (res, id(h))
            keep = {v[1] for v in best.values()}
            if len(keep) != len(hits):
                idx = [i for i, h in enumerate(hits) if id(h) in keep]
                hits = [hits[i] for i in idx]
                per = [per[i] for i in idx]
        # tracker 把圆心换成平滑值了，方位角跟着重算（抓取区归属仍用平滑前的
        # 判定结果，免得在区域边界上来回跳）
        hgt, wid = bgr.shape[:2]
        cx0, cy0 = (self.center if self.center is not None
                    else (wid * 0.5, hgt * 0.5))
        for hit in hits:
            if self._vision_mode == 'turntable_pick':
                hit.center_x, hit.center_y = hit.raw_x, hit.raw_y
            hit.angle_deg = math.degrees(math.atan2(hit.center_y - cy0,
                                                   hit.center_x - cx0))
        for hit, (ok, cnt, age) in zip(hits, per):
            # 逐件标记：某个目标刚出现就被判不稳，不该影响别人
            hit.stable = bool(ok)
            hit.stable_frames = min(255, cnt)
            hit.age_s = float(age)
        stable_count = sum(1 for ok, _, _ in per if ok)
        stable = bool(hits) and stable_count == len(hits)
        if self._run_materials:
            self._last = (hits, stable, stable_count, ms)
        # 抓取区算法要复用这份 hits（原图像素坐标）；算法默认关，开了才跑。
        self._last_hits = hits
        try:
            self._algo_tick(bgr, hits, now, msg.header.stamp)
        except Exception:                              # noqa: BLE001
            self.get_logger().warning('可选算法调度异常（不影响识别）',
                                      throttle_duration_sec=10.0)

        # ★ rows 是 overlay 画「被拒候选」时要用的，所以 return_all 必须开；
        #   但逐候选打日志默认关（verbose_candidates），否则 10Hz×8 候选会把
        #   journald 刷爆（实测约 80 行/秒）。现场查原因用 /api/v3/detection/probe。
        if rows is not None and self.verbose:
            for r in rows:
                st = r['st']
                self.get_logger().info(
                    '  候选 (%4.0f,%4.0f) r=%4.0f ch=%5.1f h=%6.1f %-10s → %s'
                    % (r['cx'], r['cy'], r['r'], st['chroma'], st['hue'],
                       r['slug'], r['why'] or '保留'))

        # ── 三圆环：与物料共用同一张解码图，省一次 imdecode ──────────
        # 每 rings_every 个已处理帧跑一次；任何异常只记日志，绝不打断
        # 物料链路（物料是主功能，环是 P1 增量）。
        ring_res = None
        if self.ring_det is not None and self._run_rings:
            self._ring_frames += 1
            # 有环时每帧跟；没环时降频（省 9.5ms/帧的全帧 Canny）
            every = 1 if (self._ring_last_detected or self._vision_mode == "ring_station") else self.rings_every_missed
            if self._ring_frames % max(1, every) == 0:
                try:
                    ring_res = self.ring_det.detect(bgr)
                except Exception as exc:                   # noqa: BLE001
                    self.get_logger().warning(
                        '圆环检测失败：%s' % exc, throttle_duration_sec=5.0)
                if ring_res is not None:
                    self._ring_last_detected = bool(ring_res.detected)
                    self._ring_last = ring_res
                    if self.ring_publish_empty or ring_res.detected or self._vision_mode == "ring_station":
                        self.pub_rings.publish(
                            self._to_ring_msg(msg.header.stamp, ring_res))

        # 物料：publish_empty=False 时「没有物料」不发消息（老契约不变）
        if self._run_materials and (hits or self.publish_empty):
            self.pub.publish(self._to_msg(msg.header.stamp, hits, stable,
                                          stable_count, ms))
        # 叠加图元同时带物料、圆环与可选算法（转盘/抓取区/码垛）；切模式后也能持续看到算法叠加
        ring_for_ov = (
            ring_res
            if ring_res is not None
            else (self._ring_last if self._run_rings else None)
        )
        algo_active = any(self._algo_enable.values())
        if self.publish_overlay and (
            hits or ring_for_ov is not None or algo_active or self._ov_had_items
        ):
            self._publish_overlay(msg.header.stamp, hits, rows,
                                  stable_count, ms, ring_for_ov)

    # ── 结果加工 ────────────────────────────────────────────────
    def _decorate(self, hits, shape):
        """补方位角与抓取区归属，截断到 max_count。"""
        h, w = shape[:2]
        if self.center is None:
            cx0, cy0 = w * 0.5, h * 0.5
        else:
            cx0, cy0 = self.center
        out = []
        for hit in hits:
            hit.angle_deg = math.degrees(math.atan2(hit.center_y - cy0,
                                                   hit.center_x - cx0))
            hit.slot = ('turntable_top' if self._vision_mode == 'turntable_pick'
                        else self._slot_of(hit.center_x, hit.center_y))
            out.append(hit)
        out.sort(key=lambda x: -x.score)
        return out[:self.max_count]

    def _slot_of(self, x, y):
        for name, (sx, sy, sw, sh) in self.slots.items():
            if sx <= x <= sx + sw and sy <= y <= sy + sh:
                return name
        return ''

    def _to_msg(self, stamp, hits, stable, stable_count, ms):
        msg = MaterialDetection()
        msg.header.stamp = stamp
        msg.header.frame_id = 'r1/camera/%s' % self.camera
        msg.camera = self.camera
        msg.count = len(hits)
        msg.detected = bool(hits)
        msg.stable = bool(stable)
        msg.stable_count = int(stable_count)
        msg.unknown_count = 0
        msg.age_s = float(max((h.age_s for h in hits), default=0.0))
        msg.process_ms = float(ms)
        msg.error = ''
        items = []
        for hit in hits:
            m = Material()
            m.color_id = int(hit.color_id)
            m.color_name = hit.color_name
            m.center_x = float(hit.center_x)
            m.center_y = float(hit.center_y)
            m.area_px = float(hit.area_px)
            m.angle_deg = float(hit.angle_deg)
            m.slot = hit.slot
            m.color_margin = float(hit.margin)
            m.radius = float(hit.radius)
            m.chroma = float(hit.chroma)
            m.stable = bool(hit.stable)
            m.stable_frames = int(hit.stable_frames)
            m.age_s = float(hit.age_s)
            items.append(m)
        msg.materials = items
        return msg

    # ── 调试叠加 ────────────────────────────────────────────────
    def _publish_overlay(self, stamp, hits, rows, stable_count, ms,
                         ring_res=None):
        """把检测结果翻译成图元发给 r1_stream（它负责画到推流画面上）。

        ★ 为什么检测节点不自己画：
          检测在 0.4 倍图、10Hz 上跑；画面是 30fps 的原始 JPEG。让检测节点
          画就得自己 imdecode+imencode 一遍 1280x720，白烧 17ms/帧，还会因为
          「10Hz 的框 vs 30fps 的画面」出现标注滞后。这里只发几个浮点数。
        """
        ov = OverlaySet()
        ov.header.stamp = stamp
        ov.header.frame_id = 'r1/camera/%s' % self.camera
        ov.camera = self.camera
        self._ov_seq += 1
        ov.seq = int(self._ov_seq)
        items = []

        # ① 通过闸门且已确认的有效物料（1..6色）：圆 + 圆心十字 + 干净标签
        ov_hits = filter_material_overlay_hits(
            hits, min(2, int(getattr(self.tracker, 'need', 2)))
        )
        for hit in ov_hits:
            it = Overlay()
            it.header.stamp = stamp
            it.kind = Overlay.KIND_CIRCLE
            it.pts = [float(hit.center_x), float(hit.center_y)]
            it.radius = float(hit.radius)
            it.color_id = int(hit.color_id)
            it.width = 3.0
            it.ttl_s = 2.0
            it.label = '%d%s (%d,%d)' % (
                int(hit.color_id), COLOR_NAMES.get(int(hit.color_id), '?'),
                round(float(hit.center_x)), round(float(hit.center_y)),
            )
            items.append(it)

        # ② 被拒的干扰候选：默认关闭（仅调试参数 overlay_rejected=True 时绘制）
        if self.overlay_rejected and rows:
            kept_set = {(round(h.center_x), round(h.center_y)) for h in ov_hits}
            for r in rows:
                if (round(r['cx']), round(r['cy'])) in kept_set:
                    continue        # 已作为正式结果画过，别叠两层
                if not r['why']:
                    continue        # 通过的都已在 kept 里；没 why 的重复项不画
                it = Overlay()
                it.header.stamp = stamp
                it.kind = Overlay.KIND_CIRCLE
                it.pts = [float(r['cx']), float(r['cy'])]
                it.radius = float(r['r'])
                it.color_id = 0            # 中性灰
                it.width = 1.0
                it.ttl_s = 2.0
                it.label = '[x] %s' % r['why']
                items.append(it)

        # ③ 非纯物料模式下，按所选工位模式绘制三圆环/转盘/抓取区/码垛
        material_only_overlay = (
            self._vision_mode in ('default', 'material')
            or self._raw_vision_mode == 'material'
        )
        if not material_only_overlay:
            items.extend(self._ring_items(stamp, ring_res))
            items.extend(self._turntable_items(stamp))
            items.extend(self._pickup_items(stamp))
            items.extend(self._stacked_items(stamp))

        self._ov_had_items = bool(items)
        ov.items = items
        self.pub_ov.publish(ov)

    def _turntable_items(self, stamp):
        """转盘检测结果 → 图元：拟合外圆 + 盘内料心十字 + 状态文字。"""
        if not self._algo_enable.get('turntable'):
            return []
        entry = self._algo.get('turntable') or {}
        res = entry.get('last_obj')
        items = []
        if res is None:
            t = Overlay()
            t.header.stamp = stamp
            t.kind = Overlay.KIND_TEXT
            t.pts = [24.0, 34.0]
            t.color_id = 0
            t.width = 1.0
            t.ttl_s = 1.2
            t.label = '转盘检测运行中，等待拟合结果…'
            return [t]

        detected = bool(getattr(res, 'detected', False))
        stable = bool(getattr(res, 'stable', False))
        r_px = float(getattr(res, 'radius_px', 0.0) or 0.0)
        if detected and r_px > 1.0:
            c = Overlay()
            c.header.stamp = stamp
            c.kind = Overlay.KIND_CIRCLE
            c.pts = [
                float(getattr(res, 'center_x_px', 0.0) or 0.0),
                float(getattr(res, 'center_y_px', 0.0) or 0.0),
            ]
            c.radius = r_px
            c.color_id = 4 if stable else 2
            c.width = 3.0 if stable else 2.0
            c.ttl_s = 1.5
            c.label = '转盘 r=%.0f arc=%.0f° rms=%.1f' % (
                r_px,
                float(getattr(res, 'visible_arc_deg', 0.0) or 0.0),
                float(getattr(res, 'fit_rms_px', 0.0) or 0.0),
            )
            items.append(c)
            for mx, my in (getattr(res, 'material_centers_px', ()) or ()):
                m = Overlay()
                m.header.stamp = stamp
                m.kind = Overlay.KIND_CROSS
                m.pts = [float(mx), float(my)]
                m.radius = 10.0
                m.color_id = 6
                m.width = 2.0
                m.ttl_s = 1.5
                items.append(m)

        t = Overlay()
        t.header.stamp = stamp
        t.kind = Overlay.KIND_TEXT
        t.pts = [24.0, 34.0]
        t.color_id = 4 if stable else (2 if detected else 0)
        t.width = 1.0
        t.ttl_s = 1.5
        t.label = '转盘: %s' % (getattr(res, 'detail', '') or ('已锁定' if detected else '未检出'))
        items.append(t)
        return items

    def _pickup_items(self, stamp):
        """抓取区矩形（活动区 + 左/右/下三区）及当前状态文字。"""
        if not self._algo_enable.get('pickup'):
            return []
        entry = self._algo.get('pickup') or {}
        doc = entry.get('document') or {}
        regions = doc.get('regions') or {}
        state = entry.get('last') or {}
        items = []

        zone_styles = (
            ('workspace', '活动区', 6, 2.0),
            ('left', '左区(L)', 4, 2.0),
            ('right', '右区(R)', 3, 2.0),
            ('down', '下区(D)', 2, 2.0),
        )
        for key, label, color_id, width in zone_styles:
            rect = regions.get(key)
            if not isinstance(rect, dict):
                continue
            try:
                x = float(rect['x'])
                y = float(rect['y'])
                w = float(rect['width'])
                h = float(rect['height'])
            except (KeyError, TypeError, ValueError):
                continue
            if w <= 0.0 or h <= 0.0:
                continue
            it = Overlay()
            it.header.stamp = stamp
            it.kind = Overlay.KIND_RECT
            it.pts = [x, y, x + w, y, x + w, y + h, x, y + h]
            it.color_id = color_id
            it.width = width
            it.ttl_s = 1.5
            it.label = label
            items.append(it)

        slots = state.get('slot_colors') or (0, 0, 0)
        slot_names = [COLOR_NAMES.get(int(v), '空') for v in list(slots)[:3]]
        while len(slot_names) < 3:
            slot_names.append('空')
        t = Overlay()
        t.header.stamp = stamp
        t.kind = Overlay.KIND_TEXT
        t.pts = [24.0, 62.0]
        t.color_id = 4 if state.get('ready') else (2 if state.get('detected') else 0)
        t.width = 1.0
        t.ttl_s = 1.5
        t.label = '抓取区[%s] L/R/D=%s/%s/%s | %s' % (
            state.get('state', 'wait'),
            slot_names[0], slot_names[1], slot_names[2],
            state.get('detail', '') or '等待更新',
        )
        items.append(t)
        return items

    def _stacked_items(self, stamp):
        """码垛对位结果：中环圆 + 重建三心十字 + 上下基准线 + 状态文字。"""
        if not self._algo_enable.get('stacked'):
            return []
        entry = self._algo.get('stacked') or {}
        res = entry.get('last_obj')
        items = []
        if res is None:
            t = Overlay()
            t.header.stamp = stamp
            t.kind = Overlay.KIND_TEXT
            t.pts = [24.0, 90.0]
            t.color_id = 0
            t.width = 1.0
            t.ttl_s = 1.2
            t.label = '码垛对位运行中，等待结果…'
            return [t]

        detected = bool(getattr(res, 'detected', False))
        stable = bool(getattr(res, 'stable', False))
        mid = getattr(res, 'middle_center_px', None)
        mid_r = float(getattr(res, 'middle_radius_px', 0.0) or 0.0)
        if mid is not None and len(mid) >= 2 and mid_r > 1.0:
            c = Overlay()
            c.header.stamp = stamp
            c.kind = Overlay.KIND_CIRCLE
            c.pts = [float(mid[0]), float(mid[1])]
            c.radius = mid_r
            c.color_id = 4 if stable else 2
            c.width = 2.5
            c.ttl_s = 1.5
            c.label = '码垛中环 yaw=%.1f°' % float(
                getattr(res, 'station_yaw_deg', 0.0) or 0.0
            )
            items.append(c)

        for cx, cy in (getattr(res, 'centers_px', ()) or ()):
            cr = Overlay()
            cr.header.stamp = stamp
            cr.kind = Overlay.KIND_CROSS
            cr.pts = [float(cx), float(cy)]
            cr.radius = 10.0
            cr.color_id = 6
            cr.width = 2.0
            cr.ttl_s = 1.5
            items.append(cr)

        for seg in (getattr(res, 'line_segments_px', ()) or ()):
            try:
                (x0, y0), (x1, y1) = seg
            except (TypeError, ValueError):
                continue
            # KIND_POLY 需要至少 3 个点，回绕起点以画出稳定线段
            ln = Overlay()
            ln.header.stamp = stamp
            ln.kind = Overlay.KIND_POLY
            ln.pts = [float(x0), float(y0), float(x1), float(y1), float(x0), float(y0)]
            ln.color_id = 4
            ln.width = 2.0
            ln.ttl_s = 1.5
            items.append(ln)

        t = Overlay()
        t.header.stamp = stamp
        t.kind = Overlay.KIND_TEXT
        t.pts = [24.0, 90.0]
        t.color_id = 4 if stable else (2 if detected else 0)
        t.width = 1.0
        t.ttl_s = 1.5
        t.label = '码垛: %s' % (getattr(res, 'detail', '') or '等待稳定')
        items.append(t)
        return items

    # ── 三圆环 ──────────────────────────────────────────────────
    def _to_ring_msg(self, stamp, res):
        """RingResult → RingStationDetection（字段一一对应，不做加工）。"""
        msg = RingStationDetection()
        msg.header.stamp = stamp
        msg.header.frame_id = 'r1/camera/%s' % self.camera
        msg.camera = self.camera
        msg.detected = bool(res.detected)
        msg.stable = bool(res.stable)
        msg.calibrated = bool(res.calibrated)
        msg.confidence = float(res.confidence)
        msg.station_yaw_deg = float(res.station_yaw_deg)
        msg.angle_error_deg = float(res.angle_error_deg)
        msg.error_x_mm = float(res.error_x_mm)
        msg.error_y_mm = float(res.error_y_mm)
        msg.position_error_mm = float(res.position_error_mm)
        msg.affine_residual = float(res.affine_residual)
        msg.perspective_ratio = float(res.perspective_ratio)
        msg.within_tolerance = bool(res.within_tolerance)
        msg.process_ms = float(res.process_ms)
        msg.scope = res.scope or ''
        msg.detail = res.detail or ''
        rings = []
        for r in (res.rings or []):
            o = RingObs()
            o.center_x = float(r.center_x)
            o.center_y = float(r.center_y)
            o.axis_x = float(r.axis_x)
            o.axis_y = float(r.axis_y)
            o.angle_deg = float(r.angle_deg)
            o.diameter_px = float(r.diameter_px)
            o.support = int(r.support)
            o.bands = int(r.bands)
            rings.append(o)
        msg.rings = rings
        return msg

    def _to_turntable_msg(self, stamp, res):
        msg = TurntableDetection()
        msg.header.stamp = stamp
        msg.header.frame_id = 'r1/camera/%s' % self.camera
        msg.camera = self.camera
        msg.detected = bool(getattr(res, 'detected', False))
        msg.stable = bool(getattr(res, 'stable', False))
        msg.center_x_px = float(getattr(res, 'center_x_px', 0.0) or 0.0)
        msg.center_y_px = float(getattr(res, 'center_y_px', 0.0) or 0.0)
        msg.radius_px = float(getattr(res, 'radius_px', 0.0) or 0.0)
        msg.visible_arc_deg = float(getattr(res, 'visible_arc_deg', 0.0) or 0.0)
        rms = float(getattr(res, 'fit_rms_px', 0.0) or 0.0)
        msg.fit_rms_px = rms if math.isfinite(rms) else 9999.0
        msg.confidence = float(getattr(res, 'confidence', 0.0) or 0.0)
        msg.process_ms = float(getattr(res, 'processing_ms', 0.0) or 0.0)
        msg.tracking_mode = str(getattr(res, 'tracking_mode', '') or '')
        msg.detail = str(getattr(res, 'detail', '') or '')
        return msg

    def _to_pickup_msg(self, stamp, state):
        msg = PickupDetection()
        msg.header.stamp = stamp
        msg.header.frame_id = 'r1/camera/%s' % self.camera
        msg.camera = self.camera
        msg.detected = bool(state.get('detected', False))
        msg.ready = bool(state.get('ready', False))
        msg.calibrated = bool(state.get('calibrated', False))
        msg.motion_confirmed = bool(state.get('motion_confirmed', False))
        msg.state = str(state.get('state', '') or '')
        msg.material_count = min(255, max(0, int(state.get('material_count') or 0)))
        slots = list(state.get('slot_colors') or (0, 0, 0))
        while len(slots) < 3:
            slots.append(0)
        msg.slot_colors = [max(0, min(255, int(v))) for v in slots[:3]]
        msg.max_speed_px_s = float(state.get('max_speed_px_s') or 0.0)
        msg.moving_frames = min(65535, max(0, int(state.get('moving_frames') or 0)))
        msg.low_speed_frames = min(65535, max(0, int(state.get('low_speed_frames') or 0)))
        msg.process_ms = float(state.get('process_ms') or 0.0)
        msg.detail = str(state.get('detail', '') or '')
        return msg

    def _stacked_to_ring_msg(self, stamp, res):
        """Convert StackedRingDetection into the shared RingStationDetection msg."""
        msg = RingStationDetection()
        msg.header.stamp = stamp
        msg.header.frame_id = 'r1/camera/%s' % self.camera
        msg.camera = self.camera
        msg.detected = bool(getattr(res, 'detected', False))
        msg.stable = bool(getattr(res, 'stable', False))
        centers = getattr(res, 'centers_px', ()) or ()
        cfg = (self._algo.get("stacked") or {}).get("ring_config")
        msg.calibrated = bool(getattr(cfg, "calibrated", False) and len(centers) == 3)
        msg.confidence = float(getattr(res, 'confidence', 0.0) or 0.0)
        msg.station_yaw_deg = float(getattr(res, 'station_yaw_deg', 0.0) or 0.0)
        msg.angle_error_deg = float(getattr(res, 'angle_error_deg', 0.0) or 0.0)
        msg.error_x_mm = float(getattr(res, 'error_x_mm', 0.0) or 0.0)
        msg.error_y_mm = float(getattr(res, 'error_y_mm', 0.0) or 0.0)
        msg.position_error_mm = float(getattr(res, 'position_error_mm', 0.0) or 0.0)
        msg.affine_residual = 0.0
        msg.perspective_ratio = 1.0
        msg.within_tolerance = bool(getattr(res, 'within_tolerance', False))
        msg.process_ms = float(getattr(res, 'processing_ms', 0.0) or 0.0)
        msg.scope = 'stacked'
        msg.detail = str(getattr(res, 'detail', '') or '')
        mid_r = float(getattr(res, 'middle_radius_px', 0.0) or 0.0)
        rings = []
        for cx, cy in centers:
            o = RingObs()
            o.center_x = float(cx)
            o.center_y = float(cy)
            o.axis_x = mid_r * 2.0
            o.axis_y = mid_r * 2.0
            o.angle_deg = msg.station_yaw_deg
            o.diameter_px = mid_r * 2.0
            o.support = 0
            o.bands = 0
            rings.append(o)
        msg.rings = rings
        return msg

    def _ring_items(self, stamp, res):
        """环检测结果 → 图元：每靶一个椭圆多边形 + 靶心十字 + 摘要文字。

        Overlay 只有 圆/矩形/多边形/十字/文字 五种图元，没有椭圆，
        所以按 axis_x/axis_y/angle_deg 采样 32 点成多边形。
        """
        items = []
        if res is None or not res.rings:
            return items
        for r in res.rings:
            ax, ay = float(r.axis_x) * 0.5, float(r.axis_y) * 0.5
            th = math.radians(float(r.angle_deg))
            ct, st = math.cos(th), math.sin(th)
            pts = []
            n = 32
            for i in range(n):
                a = 2.0 * math.pi * i / n
                ca, sa = math.cos(a), math.sin(a)
                pts.append(float(r.center_x) + ct * ax * ca - st * ay * sa)
                pts.append(float(r.center_y) + st * ax * ca + ct * ay * sa)
            it = Overlay()
            it.header.stamp = stamp
            it.kind = Overlay.KIND_POLY
            it.pts = pts
            it.color_id = 0
            it.width = 2.0
            it.ttl_s = 1.0
            items.append(it)

            cx = Overlay()
            cx.header.stamp = stamp
            cx.kind = Overlay.KIND_CROSS
            cx.pts = [float(r.center_x), float(r.center_y)]
            cx.radius = 12.0
            cx.color_id = 0
            cx.width = 2.0
            cx.ttl_s = 1.0
            items.append(cx)

        mid = res.rings[len(res.rings) // 2]
        t = Overlay()
        t.header.stamp = stamp
        t.kind = Overlay.KIND_TEXT
        t.pts = [float(mid.center_x) - 200.0, float(mid.center_y) - 190.0]
        t.color_id = 0
        t.width = 1.0
        t.ttl_s = 1.0
        t.label = res.detail or ''
        items.append(t)
        return items

    # ── 在线调参接口（由 tune_server 调用）─────────────────────
    def _build_cfg(self, overrides):
        """从 ROS 参数 + 颜色标定 + 在线覆盖值构造 DiskCfg。

        优先级：overrides（在线改的） > 颜色标定 > ROS 参数（launch / param set）。
        这样三条路都通：
          · 现场用 HTTP 调参 → overrides；
          · 现场用「采样→学习」把物料色学准 → 颜色标定；
          · 正式部署前用 launch/param 固化成出厂默认。
        人为刚拖过的滑条压过标定结果是刻意的：标定给的是「物料的真实值」，
        而滑条是「这一秒我要试的值」，后者必须立刻生效。
        """
        gp = self.get_parameter
        calib = getattr(self, 'calib', None)
        eff = dict(calib.param_overrides()) if calib is not None else {}
        eff.update(overrides or {})

        def val(name):
            if name in eff:
                return eff[name]
            try:
                return gp(name).value
            except Exception:                              # noqa: BLE001
                return None

        def fnum(name, default):
            v = val(name)
            try:
                return float(v)
            except (TypeError, ValueError):
                return float(default)

        return DiskCfg(
            scale=fnum('scale', 0.40),
            interp=_INTERP_NAMES.get(
                str(val('interp') or 'linear_exact').lower(),
                cv2.INTER_LINEAR_EXACT),
            param2=int(fnum('param2', 22)),
            chroma_min=fnum('chroma_min', 23.5),
            chroma_black_max=fnum('chroma_black_max', 45.0),
            sat_blue_min=fnum('sat_blue_min', 130.0),
            disc_frac=fnum('disc_frac', 0.60),
            min_visible=fnum('min_visible', 0.40),
            dch_min=fnum('dch_min', 17.2),
            black_val_max=fnum('black_val_max', 90.0),
            dval_min=fnum('dval_min', 40.0),
            black_ring_min=fnum('black_ring_min', 0.20),
            ring_in=fnum('ring_in', 1.12),
            ring_out=fnum('ring_out', 1.38),
            hstd_max=fnum('hstd_max', 26.0),
            cvs_max=fnum('cvs_max', 0.45),
            cvv_max=fnum('cvv_max', 0.45),
            max_count=int(fnum('max_count', 6)),
            # 标定没做过 → None → classify_disk 走老的 if 链（默认区间）。
            hue_bands=(calib.bands if calib is not None and calib.bands else None))

    def defaults(self) -> dict:
        """出厂默认值（ROS 参数声明时的值），给调参界面做基线。"""
        out = {}
        for name in ('scale', 'param2', 'chroma_min', 'chroma_black_max',
                     'sat_blue_min', 'disc_frac', 'min_visible', 'dch_min',
                     'black_val_max', 'dval_min', 'black_ring_min',
                     'ring_in', 'ring_out', 'hstd_max', 'cvs_max', 'cvv_max',
                     'max_count'):
            try:
                out[name] = float(self.get_parameter(name).value)
            except Exception:                              # noqa: BLE001
                pass
        return out

    def apply_tuning(self, overrides, reset=False):
        """热换检测参数。

        ★ 为什么在这里重建 cfg 而不是让 tune_server 直接改 self.cfg：
          DiskCfg 有 __slots__ 且带范围钳制，逐个字段赋值会绕过钳制；
          整体重建既保校验也保一致（不会出现 ring_in>ring_out 的中间态）。

        ★ 为什么 reset 时要清空 tracker：
          改阈值后「这一帧看到什么」已经变了，旧判据下积累的 stable 计数
          继续沿用会让新参数看起来「立刻生效但计数不对」，排查时会误导。
        """
        overrides = dict(overrides or {})
        self.cfg = self._build_cfg(overrides)
        self.max_count = self.cfg.max_count
        self._tuning = dict(overrides)
        if reset:
            self.tracker.reset()
            self._last = None
        self.get_logger().info(
            '在线调参生效：%s%s' % (self.cfg,
                                  '（已重置轨迹）' if reset else ''))
        result = {'cfg': self.cfg.as_dict(),
                  'reset': bool(reset),
                  'max_count': int(self.max_count)}
        return result

    def status(self) -> dict:
        """节点健康摘要，供 /api/v3/state 显示（不含图像数据）。"""
        hits, stable, stable_count, ms = (self._last or ([], False, 0, 0.0))
        return {
            'node': self.get_name(),
            'image_topic': self.image_topic,
            'frames_in': self._frames_in,
            'frames_done': self._frames_done,
            'frames_skipped': self._frames_skipped,
            'decode_fail': self._decode_fail,
            'process_ms': round(float(ms), 2),
            'fps': round(self._fps_ema, 2),
            'last_frame_age_s': (round(time.monotonic() - self._last_image_t, 2)
                                 if self._last_image_t else 999.0),
            'count': len(hits),
            'stable_count': int(stable_count),
            'stable': bool(stable),
            # 三圆环摘要（上位机调试卡片直接显示这个，不必自己订话题）
            'rings': self._ring_status(),
            # 三个可选算法的缓存摘要（只读缓存，绝不在 status 里跑检测）
            'algorithms': self._algo_summary(),
            # 物料识别后端（纯 CV）
            'backend': {'requested': 'cv', 'used': 'cv'},
            'materials': [{'id': int(h.color_id), 'name': h.color_name,
                           'slug': h.color_slug,
                           'cx': round(h.center_x, 1),
                           'cy': round(h.center_y, 1),
                           'r': round(h.radius, 1),
                           'chroma': round(h.chroma, 1),
                           'hue': round(h.hue, 1),
                           'stable': bool(h.stable)}
                          for h in hits],
            'cfg': {k: round(v, 4) if isinstance(v, float) else v
                    for k, v in self.cfg.as_dict().items()
                    if not isinstance(v, int) or k in ('param2', 'max_count')},
        }

    def _ring_status(self) -> dict:
        """三圆环摘要。未启用/还没有结果时也要返回，方便上位机区分三种状态。"""
        if self.ring_det is None:
            return {'enabled': False}
        r = self._ring_last
        if r is None:
            return {'enabled': True, 'detected': False, 'detail': '尚无结果'}
        return {
            'enabled': True,
            'detected': bool(r.detected),
            'stable': bool(r.stable),
            'calibrated': bool(r.calibrated),
            'confidence': round(float(r.confidence), 3),
            'yaw_deg': round(float(r.station_yaw_deg), 2),
            'angle_error_deg': round(float(r.angle_error_deg), 2),
            'error_x_mm': round(float(r.error_x_mm), 2),
            'error_y_mm': round(float(r.error_y_mm), 2),
            'position_error_mm': round(float(r.position_error_mm), 2),
            'within_tolerance': bool(r.within_tolerance),
            'process_ms': round(float(r.process_ms), 2),
            'scope': r.scope,
            'detail': r.detail,
            'ring_count': len(r.rings or []),
        }

    def probe(self) -> dict:
        """拿**最近一帧**（不重新取流）跑一次全候选扫描，返回逐候选明细。

        ★ 为什么用缓存帧而不是重新订阅一帧：
          重新等一帧要走 30fps 的相机流，最坏 33ms 还要处理并发；而调参时
          人看的是「刚才那个画面」，缓存帧既快又能和屏幕上的画面严格对应。
        ★ 为什么先拿到帧拷贝：
          回调线程可能同时在改预览帧的引用，先把引用读进局部变量。
        """
        bgr = self._preview_bgr()
        if bgr is None:
            return {'ok': False,
                    'error': '还没有收到过图像帧（相机流未就绪？）',
                    'frames_in': self._frames_in}
        t0 = time.monotonic()
        hits, rows = scan(bgr, self.cfg, return_all=True)
        ms = (time.monotonic() - t0) * 1000.0
        # scan() 已在每行写 'kept'（是否进了最终结果，按对象身份而不是圆心
        # 坐标比对 —— 圆心被 canonical_disk 改过，按坐标比对会全部标成 False）
        out_rows = []
        for r in rows:
            st = r['st']
            out_rows.append({
                'cx': round(r['cx'], 1), 'cy': round(r['cy'], 1),
                'r': round(r['r'], 1),
                'kept': bool(r.get('kept', False)),
                'why': r['why'],
                'slug': r['slug'],
                'chroma': round(st['chroma'], 2),
                'hue': round(st['hue'], 2),
                'hstd': round(st['hstd'], 2),
                'sat': round(st['sat'], 2),
                'val': round(st['val'], 2),
                'cvs': round(st['cvs'], 4),
                'cvv': round(st['cvv'], 4),
                'dch': round(st.get('dch', float('nan')), 2),
                'dval': (None if r.get('dval') is None
                         else round(float(r['dval']), 2)),
                # 只读透出：黑身环比例（API v3 契约 §1.4 的 probe 明细字段）
                'black_ring': (None if r.get('black_ring') is None
                               else round(float(r['black_ring']), 3)),
            })
        return {'ok': True,
                'shape': list(bgr.shape[:2]),
                'count': len(hits),
                'kept': [{'id': int(h.color_id), 'slug': h.color_slug,
                          'cx': round(h.center_x, 1),
                          'cy': round(h.center_y, 1),
                          'r': round(h.radius, 1),
                          'chroma': round(h.chroma, 1)}
                         for h in hits],
                'candidates': out_rows,
                'process_ms': round(ms, 2),
                'cfg': self.cfg.as_dict()}

    # ── 阈值压暗预览（调参页「阈值预览」用）─────────────────────
    def preview(self, color=0, dim=0.25, max_w=960):
        """把「当前阈值把画面切成什么样」渲染成一张压暗 JPEG。

        返回 `(jpeg_bytes, meta)`。**这不是检测结果**：检测仍是
        Hough→圆盘统计→classify_disk；这里只把同一套判色规则下沉到像素，
        让人眼直接看出漏选（物料顶面有暗块）与串色（背景也亮着）。

        与 `probe()` 一样用最近一帧缓存，不重新取流：调参时人看的就是
        「刚才那个画面」，缓存帧既快又能和屏幕严格对应。
        """
        bgr = self._preview_bgr()
        if bgr is None:
            raise RuntimeError('还没有收到过图像帧（相机流未就绪？）')
        h, w = bgr.shape[:2]
        sc = min(1.0, float(max_w) / float(w))
        if sc < 1.0:
            small = cv2.resize(bgr, (max(1, int(round(w * sc))),
                                     max(1, int(round(h * sc)))),
                               interpolation=cv2.INTER_AREA)
        else:
            small = bgr.copy()

        labels = label_map(small, self.cfg)
        color = int(color)
        mask = (labels == color) if 1 <= color <= 6 else (labels != 0)
        dim = min(max(float(dim), 0.05), 1.0)
        out = small.copy()
        dark = (small.astype(np.float32) * dim).astype(np.uint8)
        out[~mask] = dark[~mask]
        # ★ 2026-10-18 第六轮：预览按类上色。原来「判成材料的像素保留原色」，
        #   遇到强反光就被误读：现场浅蓝件车身一条高光 V=235、S 低，其实已判成
        #   浅蓝（chroma 62），但看着是白块，用户以为「浅蓝不能完全识别」。
        #   现在把判成某色的像素往该色代表色混 45%，纹理仍在、色号一眼可辨。
        _CLASS_BGR = {1: (60, 60, 210), 2: (70, 200, 225), 3: (190, 110, 40),
                      4: (90, 190, 70), 5: (55, 55, 55), 6: (215, 195, 150)}
        for _cid9, _bgr9 in _CLASS_BGR.items():
            _m9 = (labels == _cid9)
            if not _m9.any():
                continue
            out[_m9] = (out[_m9].astype(np.float32) * 0.55
                        + np.asarray(_bgr9, np.float32) * 0.45).astype(np.uint8)

        # 叠加通过闸门的圆盘 + 「色号 判定名」：让像素图与圆盘结论能对照。
        # 被拒候选不画 —— 这一页要看的是阈值切分，不是 Hough 候选。
        hits, _stable, _sc, ms = (self._last or ([], False, 0, 0.0))
        for hit in hits:
            cxp = int(round(hit.center_x * sc))
            cyp = int(round(hit.center_y * sc))
            rp = max(2, int(round(hit.radius * sc)))
            cv2.circle(out, (cxp, cyp), rp, (0, 255, 0), 2)
            cv2.line(out, (cxp - 6, cyp), (cxp + 6, cyp), (0, 255, 0), 1)
            cv2.line(out, (cxp, cyp - 6), (cxp, cyp + 6), (0, 255, 0), 1)
            cv2.putText(out, '%d %s' % (int(hit.color_id), hit.color_slug),
                        (max(2, cxp - rp), max(12, cyp - rp - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2,
                        cv2.LINE_AA)

        hit_px = int(np.count_nonzero(mask))
        total = int(mask.size) or 1
        info = ('color=%s  hit=%.1f%%  chroma>=%.1f  black<%.1f  S_blue>=%.0f  '
                '%dx%d' % ('ALL' if color == 0 else '%d' % color,
                           100.0 * hit_px / total, self.cfg.chroma_min,
                           self.cfg.chroma_black_max, self.cfg.sat_blue_min,
                           w, h))
        cv2.rectangle(out, (0, 0), (out.shape[1] - 1, 26), (0, 0, 0), -1)
        cv2.putText(out, info, (8, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (255, 255, 255), 1, cv2.LINE_AA)

        ok, buf = cv2.imencode('.jpg', out,
                               [int(cv2.IMWRITE_JPEG_QUALITY), 72])
        if not ok:
            raise RuntimeError('JPEG 编码失败')
        return bytes(buf), {
            'color': color,
            'hit_pct': round(100.0 * hit_px / total, 2),
            'hits': len(hits),
            'size': [w, h],
            'preview_size': [int(out.shape[1]), int(out.shape[0])],
            'process_ms': round(float(ms), 2),
            'chroma_min': self.cfg.chroma_min,
            'chroma_black_max': self.cfg.chroma_black_max,
            'black_val_max': self.cfg.black_val_max,
            'dval_min': self.cfg.dval_min,
            'black_ring_min': self.cfg.black_ring_min,
            'sat_blue_min': self.cfg.sat_blue_min,
            'hstd_max': self.cfg.hstd_max,
            'calibrated': self.cfg.hue_lut is not None,
            'hue_bands': self.cfg.hue_bands,
        }

    # ── 颜色标定接口（由 tune_server 调用）───────────────────────
    def calib_info(self) -> dict:
        """当前标定状态 + 真正在用的阈值（给上位机「标定」页显示）。"""
        out = self.calib.summary()
        out['load'] = dict(self._calib_load)
        out['in_use'] = {
            'chroma_min': round(self.cfg.chroma_min, 2),
            'chroma_black_max': round(self.cfg.chroma_black_max, 2),
            'black_val_max': round(self.cfg.black_val_max, 2),
            'dval_min': round(self.cfg.dval_min, 2),
            'black_ring_min': round(self.cfg.black_ring_min, 3),
            'sat_blue_min': round(self.cfg.sat_blue_min, 2),
            'bands_learned': bool(self.cfg.hue_bands),
        }
        out['frames_in'] = self._frames_in
        return out

    def calib_sample(self, color, cx=None, cy=None) -> dict:
        """从**最近一帧**里取一件物料当该颜色的样例。

        ★ 为什么用缓存帧：采样时人刚把料摆好、手还在画面里，重新等一帧
          会等到手；而屏幕上的画面就是「他放好的那个瞬间」。
        ★ 为什么不需要先认得颜色：挑选规则只看几何（最大的圆、圆内外
          有对比、面包圈内 S/V 不散），颜色是**人指定**的。这样连「现在
          根本判错色的物料」也能被采进来 —— 标定的意义正是修它。
        ★ cx/cy 给了就取离该点最近的候选：四件料同时摆着时，让上位机
          点哪件采哪件，不用挪料。
        """
        try:
            cid = _color_id(color)
        except KeyError:
            return {'ok': False,
                    'error': '未知颜色 %r' % (color,),
                    'known': list(COLOR_SLUGS.values())}
        bgr = self._preview_bgr()
        if bgr is None:
            return {'ok': False,
                    'error': '还没有收到过图像帧（相机流未就绪？）',
                    'frames_in': self._frames_in}
        cfg = self.cfg
        _, rows = scan(bgr, cfg, return_all=True)
        fh, fw = bgr.shape[:2]
        chosen = pick_sample(rows, cfg, cx=cx, cy=cy,
                             prefer_cid=cid, frame=(fw, fh))
        if chosen is None:
            pool, best = sample_pool(rows, cfg)
            if pool:
                err = ('这一帧有 %d 个候选合格却没选中（不应该发生）'
                       % len(pool))
            elif rows:
                err = ('这一帧 %d 个候选都不合格：圆内外色度差最好才 %.1f，'
                       '闸门要 %.1f。把物料单独放到台面中央、避开反光和'
                       '画面边缘，再点一次「采集」。'
                       % (len(rows), best, cfg.dch_min))
            else:
                err = ('这一帧一个圆盘候选都没有。把物料单独放到台面中央、'
                       '四周留出空台面，再点一次「采集」。')
            return {'ok': False, 'error': err, 'candidates': len(rows),
                    'best_dch': round(best, 2), 'dch_min': cfg.dch_min}
        st = chosen['st']
        ring_chroma = round(float(st['chroma'] - chosen['dch']), 2)
        rec = self.calib.add_sample(cid, st, ring_chroma=ring_chroma)
        warns = []
        # ★ 这帧里没有一件「判成这个颜色」的候选时，说明操作员点错了料，
        #   或者画面中间那件确实是判错色的那件（标定要修的正是它）。
        #   两种情况都得说清楚，让人自己判断 —— 实测踩过：台面上六件料
        #   同场时「取最大圆」把蓝料的数据记到了「红」名下。
        if chosen.get('cid') != cid:
            warns.append('画面这一帧没有判成「%s」的圆盘，采到的是%s，'
                         '实测色相 %.1f°。确认画面中间那件就是%s再继续；'
                         '如果点错了料，按「撤销一次」撤回。'
                         % (COLOR_NAMES[cid],
                            COLOR_NAMES.get(chosen.get('cid'), '未判色的候选'),
                            st['hue'], COLOR_NAMES[cid]))
        if chosen['dch'] < cfg.dch_min:
            warns.append('圆内外色度差 %.1f 低于闸门 %.1f：这件料和台面对比不够，'
                         '建议换位置或补光后重采'
                         % (chosen['dch'], cfg.dch_min))
        if st['hstd'] > cfg.hstd_max:
            warns.append('色相离散 %.1f° 偏大（闸门 %.1f）：顶面可能被高光/'
                         '阴影切开，建议压一下反光' % (st['hstd'], cfg.hstd_max))
        return {'ok': True,
                'color': COLOR_SLUGS[cid], 'name': COLOR_NAMES[cid],
                'sample': rec['sample'], 'n': rec['n'], 'bg_n': rec['bg_n'],
                'cx': round(chosen['cx'], 1), 'cy': round(chosen['cy'], 1),
                'r': round(chosen['r'], 1),
                'dch': round(float(chosen['dch']), 2),
                'ring_chroma': ring_chroma,
                'judged': chosen['slug'] or 'unknown',
                'warnings': warns}

    # ── 框选学习：框住一块「本该是某颜色」的画面，把色带当场拉正 ──────
    # ── 一键全色自动标定 ────────────────────────────────────────────
    # 每色 3 条样例在色相上拉开的半宽：现场灯下逐帧色相抖动 ±1~2°，
    # 3 条完全相同的样例会被学成 ±2°（BAND_HALF_MIN），比内置还窄；
    # 拉开 ±6° 学出来的区间宽度才够稳（手动标定实测自然宽度就是 ±8°）。
    AUTO_HALF_DEG = 6.0

    def calib_auto(self, apply=0, frame=None) -> dict:
        """一键六色自动标定：六件料摆好 → 自动认色 → 采样 → 学习（可选应用）。

        ★ 为什么按「相对顺序」认色，而不是按当前判定：
          现场换灯会把整个色相环**整体旋转**，当前阈值可能把六件全判错位
          （红判成黄、黄判成绿…）。但六个颜色的**先后顺序**不变：
          红 < 黄 < 绿 < 青，青里再按饱和度分蓝/浅蓝。所以这里不看判定结果：
            1. 按几何（纹理 + 圆内外色度差）挑出六个最像物料的圆盘；
            2. 色度最低的那件当黑料（黑是消色差面，金属面朝上也只有 33，
               彩色料都在 60 以上）；
            3. 剩下五件里色相最接近的两件是青组（蓝/浅蓝几乎同色相），
               饱和度高的当蓝、低的当浅蓝；
            4. 另外三件按色相从小到大 = 红、黄、绿。
        ★ dry-run（apply=0）写的是**克隆**的 ColorCalib，现有样本与标定文件
          一个字都不动；确认后才整体替换 + 落盘 + 热生效（同 /calib/apply）。
        ★ chroma_min 不动：它取的是「背景 vs 物料」的色度分界，靠环带取样
          很容易被旁边那件料的杯身污染（实测会从 39 拉到 26）；而灯光色差
          主要影响色相，不太影响饱和度，保持现场已调好的值更安全。
        """
        bgr = None
        if frame:
            # ★ frame= 是**自测/复盘**参数：拿一张存下来的图复算认色，
            #   不用把六件料重新摆一遍。正常上位机调用不带它。
            try:
                bgr = cv2.imread(str(frame), cv2.IMREAD_COLOR)
            except Exception as exc:                       # noqa: BLE001
                return {'ok': False,
                        'error': '读存图失败：%s: %s'
                                 % (type(exc).__name__, exc)}
            if bgr is None:
                return {'ok': False,
                        'error': '读不到存图 %r（路径不对或不是图片）'
                                 % (str(frame),)}
        else:
            bgr = self._preview_bgr()
        if bgr is None:
            return {'ok': False,
                    'error': '还没有收到过图像帧（相机流未就绪？）'}
        try:
            want = int(float(apply))
        except (TypeError, ValueError):
            want = 0
        cfg = self.cfg
        kept, rows = scan(bgr, cfg, return_all=True)
        colors_before = [h.color_slug for h in kept]

        # ① 挑圆盘：**优先用当前已经认出来的那几件**（走过闸门 + 追踪器 +
        #    同色去重，是最可信的六个位置）；不够 6 件时再放宽到「标定采样
        #    的严格池」，最后才用 dch 的 45% 兜底（换灯把内外对比整体压掉）。
        #    ★ 换灯后整片色相会旋转，可能有件料因为色相落空被判成 nohue
        #      （实测绿色 hue 60 掉在黄带和绿带之间的死区），它在 kept 里
        #      缺席、但 rows 里还在，所以必须允许从 rows 补。
        def _too_close(r, base, ratio=1.15):
            # ratio: kept 阶段用 1.15（同色去重后本来就一件一个）；
            # 补齐阶段用 1.4 —— 同一件料的「轮廓解」和「顶面解」互相重叠
            # （实测蓝料两解相距 220px，1.15*(r1+r2)=218.5 刚好漏过），
            # 而真实两件料至少相距 250px 以上，1.4 不会把两件真料合掉。
            return any(math.hypot(float(r['cx']) - float(p['cx']),
                                  float(r['cy']) - float(p['cy']))
                       <= ratio * (float(r['r']) + float(p['r']))
                       for p in base)

        def _usable(r):
            return (45.0 <= float(r['r']) <= 130.0
                    and float(r['st'].get('visible', 1.0)) >= cfg.min_visible
                    and int(r['st'].get('n_px', 0)) >= 600)

        picked = []
        for r in sorted((r for r in rows if r.get('kept')),
                        key=lambda r: -float(r['st'].get('chroma') or 0.0)):
            if _usable(r) and not _too_close(r, picked):
                picked.append(r)
        if len(picked) < 6:
            pool, _best = sample_pool(rows, cfg)
            # 黑料两条路都不带「盘内 vs 盘外」的色度差（dch）：
            #   ① 金属面朝上：盘面亮，靠盘外一圈黑车身的暗像素比例（black_ring）；
            #   ② 黑面朝上：本来就已经过闸门（why 为空），盘内色度只有 6~8。
            _pid = {id(r) for r in pool}
            for r in rows:
                if str(r.get('slug')) != 'black' or id(r) in _pid:
                    continue
                ok_ring = (float(r['st'].get('black_ring') or 0.0)
                           >= cfg.black_ring_min)
                if not (ok_ring or not r.get('why')):
                    continue
                if (float(r['st'].get('cvs', 0.0)) <= cfg.cvs_max
                        and float(r['st'].get('cvv', 0.0)) <= cfg.cvv_max
                        and float(r['st'].get('hstd', 0.0)) <= cfg.hstd_max):
                    pool.append(r)
            # 严格池几乎空了（换灯把内外对比整体压掉）才放宽到 dch 的 45%：
            # 平时放宽会把影子/反光当成第七、第八件料，六件反而凑出假数。
            if len(pool) < 3:
                _pid = {id(r) for r in pool}
                for r in rows:
                    if id(r) in _pid or r.get('dch') is None:
                        continue
                    if (float(r['dch']) >= 0.45 * cfg.dch_min
                            and float(r['st'].get('cvs', 0.0)) <= cfg.cvs_max
                            and float(r['st'].get('cvv', 0.0)) <= cfg.cvv_max
                            and float(r['st'].get('hstd', 0.0)) <= cfg.hstd_max):
                        pool.append(r)
            # 补齐顺序：色度降序（顶面最纯的先），已被选中的附近解跳过
            for r in sorted(pool,
                            key=lambda r: -float(r['st'].get('chroma') or 0.0)):
                if len(picked) >= 6:
                    break
                if _usable(r) and not _too_close(r, picked, 1.40):
                    picked.append(r)
        picked = picked[:6]
        if len(picked) < 6:
            seen = sorted(colors_before)
            return {'ok': False,
                    'error': ('画面里只挑出 %d 个像物料的圆盘（要 6 个），'
                              '当前阈值只认出 %d 件%s。把六件料都摆进画面、'
                              '彼此别贴太近，避开画面边缘和强反光，再点一次。'
                              % (len(picked), len(seen),
                                 ('（' + '、'.join(seen) + '）') if seen else '')),
                    'found': len(picked), 'rows': len(rows),
                    'colors_before': colors_before}

        # ③ 认色（只看相对顺序）
        warns = []
        low = min(picked, key=lambda r: float(r['st']['chroma']))
        rest = [r for r in picked if r is not low]
        ch_low = float(low['st']['chroma'])
        ch_next = min(float(r['st']['chroma']) for r in rest)
        if ch_low >= 0.8 * ch_next:
            return {'ok': False,
                    'error': ('六件里色度最低那件 %.1f、第二低 %.1f，分不出'
                              '哪件是黑料（黑料是消色差面，色度该比彩色低'
                              '一大截）。多半是黑料没摆进画面、或挑到的某个'
                              '圆其实是影子/反光。确认六件都在画面里再说。'
                              % (ch_low, ch_next)),
                    'colors_before': colors_before}

        def _cd(a, b):
            d = abs(float(a) - float(b)) % 180.0
            return min(d, 180.0 - d)

        cyan = None
        for i in range(len(rest)):
            for j in range(i + 1, len(rest)):
                d = _cd(rest[i]['st']['hue'], rest[j]['st']['hue'])
                if cyan is None or d < cyan[0]:
                    cyan = (d, i, j)
        d_cyan, i_c, j_c = cyan
        if d_cyan > 20.0:
            return {'ok': False,
                    'error': ('五件彩色里色相最接近的两件也差 %.1f°（蓝和浅蓝'
                              '几乎同色相，应在 20° 以内）：可能有一件没被'
                              '挑到，或画面里有不是物料的圆。' % d_cyan),
                    'colors_before': colors_before}
        ca, cb = rest[i_c], rest[j_c]
        if float(ca['st']['sat']) >= float(cb['st']['sat']):
            blue, light_blue = ca, cb
        else:
            blue, light_blue = cb, ca
        sat_gap = float(blue['st']['sat']) - float(light_blue['st']['sat'])
        if sat_gap < 8.0:
            warns.append('蓝/浅蓝饱和度只差 %.0f（应差几十）：两者分界可能'
                         '不稳，应用后请用「阈值预览」看有没有串色'
                         % sat_gap)
        triad = [r for k, r in enumerate(rest) if k not in (i_c, j_c)]
        triad.sort(key=lambda r: float(r['st']['hue']))
        red, yellow, green = triad
        gap_ry = float(yellow['st']['hue']) - float(red['st']['hue'])
        if gap_ry < 8.0:
            warns.append('红和黄实测色相只差 %.1f°（<8°），可能有一件认错，'
                         '应用前请核对圆圈位置' % gap_ry)

        # ④ 采样写进克隆：dry-run 不动现有样本与标定文件
        cal = copy.deepcopy(self.calib)
        cal.clear_samples()
        picks = ((1, red), (2, yellow), (4, green),
                 (3, blue), (6, light_blue), (5, low))
        picked_info = []
        for cid, r in picks:
            st = r['st']
            ring_ch = round(float(st['chroma'])
                            - float(r.get('dch') or 0.0), 2)
            for off in (-self.AUTO_HALF_DEG, 0.0, self.AUTO_HALF_DEG):
                cal.add_sample(cid, {'hue': float(st['hue']) + off,
                                     'sat': float(st['sat']),
                                     'val': float(st['val']),
                                     'chroma': float(st['chroma']),
                                     'hstd': 0.0},
                               ring_chroma=ring_ch)
            picked_info.append({
                'color': COLOR_SLUGS[cid], 'name': COLOR_NAMES[cid],
                'cx': round(float(r['cx']), 1),
                'cy': round(float(r['cy']), 1),
                'r': round(float(r['r']), 1),
                'hue': round(float(st['hue']), 1),
                'sat': round(float(st['sat']), 1),
                'chroma': round(float(st['chroma']), 1),
                'val': round(float(st['val']), 1)})
        cal.set_base(chroma_min=cfg.chroma_min,
                     chroma_black_max=cfg.chroma_black_max,
                     sat_blue_min=cfg.sat_blue_min)
        learned = cal.learn()
        proposal = dict(learned.get('proposal') or {})
        diff = dict(learned.get('diff') or {})
        warns = list(learned.get('warnings') or []) + warns
        if not proposal:
            return {'ok': False,
                    'error': '六件都采到了，但学不出可信阈值：'
                             + '；'.join(learned.get('warnings')
                                        or ['未知原因']),
                    'picked': picked_info}
        if 'chroma_min' in proposal:
            proposal.pop('chroma_min')
            diff.pop('chroma_min', None)
            warns.append('chroma_min 保持当前 %.1f（自动标定不动它：环带里的'
                         '背景取样容易被旁边那件料污染）' % cfg.chroma_min)
        # ★ chroma_black_max 有个下限 38：黑料**金属面朝上**时盘内色度实测
        #   33~37（消色差但被金属高光抬高），低于 38 就过不了「盘内色度够低
        #   才可能是黑」那道预筛，黑身环补救直接不触发 —— 实测自动标定后
        #   chroma_black_max=31.8，黑料立刻丢检（6→5）。彩色料最低也有 54.9，
        #   38 离它们还有 17 的余量，不会把彩色料误判成黑。
        _BMIN = 38.0
        if 'chroma_black_max' in proposal:
            _bm = float(proposal['chroma_black_max'])
            if _bm < _BMIN:
                proposal['chroma_black_max'] = _BMIN
                diff['chroma_black_max'] = [float(cfg.chroma_black_max),
                                            _BMIN]
                warns.append(
                    'chroma_black_max 从学到的 %.1f 抬到 %.1f（金属面朝上的'
                    '黑料盘内色度 33~37，低于 %.1f 黑身环补救就失效）'
                    % (_bm, _BMIN, _BMIN))
        out = {'ok': True, 'apply': bool(want), 'picked': picked_info,
               'warnings': warns, 'diff': diff,
               'colors_before': colors_before, 'kept_before': len(kept)}
        if not want:
            out['applied'] = None
            # 预览「应用后会认出什么」：不碰 self.cfg，拿「当前 cfg + 提案」
            # 造一个临时 DiskCfg 重扫这一帧 —— 只预览也能看到 5 → 6 的差别。
            try:
                d = dict(cfg.as_dict())
                for _k in ('chroma_min', 'chroma_black_max', 'sat_blue_min',
                           'dch_min', 'black_val_max', 'dval_min',
                           'black_ring_min'):
                    if _k in proposal:
                        d[_k] = float(proposal[_k])
                if 'hue_bands' in proposal:
                    d['hue_bands'] = [[int(c), float(lo), float(hi)]
                                      for c, lo, hi in proposal['hue_bands']]
                kept2, _rows2 = scan(bgr, DiskCfg(**d), return_all=True)
                out['kept_after'] = len(kept2)
                out['colors_after'] = sorted(h.color_slug for h in kept2)
            except Exception as exc:                       # noqa: BLE001
                out['kept_after'] = None
                out['after_error'] = '%s: %s' % (type(exc).__name__, exc)
            out['note'] = ('只看不应用（apply=0）：样本和标定文件都没动，'
                           '确认认色对再点应用')
            return out
        self.calib = cal
        out['applied'] = self.calib_apply(proposal)
        try:
            kept2, _ = scan(bgr, self.cfg, return_all=True)
            out['kept_after'] = len(kept2)
            out['colors_after'] = [h.color_slug for h in kept2]
        except Exception as exc:                           # noqa: BLE001
            out['kept_after'] = None
            out['after_error'] = '%s: %s' % (type(exc).__name__, exc)
        return out

    def _rect_pixel_stats(self, bgr, x0, y0, x1, y1, black=False):
        """矩形内像素的色相/色度统计，公式与 disk_stats 逐行一致。

        与 disk_stats 的**唯一**差别：不看几何（没有圆、不要求圆内外对比），
        所以「霍夫根本没找到圆」的料也能采；代价是分不清台面和物料 —— 靠
        色度加权直方图取**主色相簇**来压掉背景像素。

        ★ black=True：黑料不能按「色度够高」筛像素 —— 低色度正是它的特征，
          那样筛会把框里的黑料全当噪声丢掉（实测黑料 chroma=6.5，低于
          chroma_min/2=11.8，n_all 直接不够，报「框内没有有颜色的像素」）。
          改成按「暗」筛（V ≤ black_val_max），且不做色相主簇压缩。
        """
        crop = bgr[y0:y1, x0:x1]
        if crop.size == 0:
            return None
        hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
        hpx = hsv[:, :, 0].astype(np.int32).ravel()
        s_all = hsv[:, :, 1].astype(np.float32).ravel()
        v_all = hsv[:, :, 2].astype(np.float32).ravel()
        chroma_all = s_all * v_all / 255.0
        if black:
            sel = (v_all <= max(float(self.cfg.black_val_max), 30.0)) \
                & (v_all >= 8.0)
        else:
            floor = max(8.0, self.cfg.chroma_min * 0.5)
            sel = (chroma_all >= floor) & (v_all >= 10.0)
        n_all = int(np.count_nonzero(sel))
        if n_all < 24:
            return None
        hsel = hpx[sel]
        csel = chroma_all[sel]
        ssel = s_all[sel]
        vsel = v_all[sel]
        # 主色相簇：按色度加权的直方图，5 点平滑后取峰（木质台面是宽谱，
        # 但峰值只在物料那一小块，加权后压不住物料的窄峰）
        hist = np.bincount(hsel, weights=csel, minlength=180)[:180]
        pad = np.concatenate([hist[-2:], hist, hist[:2]])
        smooth = np.convolve(pad, np.ones(5) / 5.0, mode='same')[2:182]
        peak = int(np.argmax(smooth))
        dh = np.minimum((hsel - peak) % 180, (peak - hsel) % 180)
        core = dh <= 10
        if int(np.count_nonzero(core)) < 12:
            core = np.ones(n_all, dtype=bool)
        if black:
            # 黑色没有「主色相」可言，色相加权会被噪声主导 —— 全部样本都算
            core = np.ones(n_all, dtype=bool)
        hh = hsel[core].astype(np.float64)
        # 倍角查表法（同 disk_stats）：H 的 0..179 → 0..2π
        cos2 = np.cos(hh * (np.pi / 90.0))
        sin2 = np.sin(hh * (np.pi / 90.0))
        cs = float(np.mean(cos2))
        sn = float(np.mean(sin2))
        if abs(cs) < 1e-9 and abs(sn) < 1e-9:
            hue, hstd = 0.0, 90.0
        else:
            hue = (math.atan2(sn, cs) * (90.0 / math.pi)) % 180.0
            dev = np.degrees(np.arctan2(sin2 * cs - cos2 * sn,
                                        cos2 * cs + sin2 * sn)) * 0.5
            hstd = float(np.sqrt(np.mean(dev * dev)))
        if hue > 150.0:                                # 红色落在 165..180
            hue -= 180.0
        ccore = csel[core]
        return {'hue': float(hue), 'hstd': float(hstd),
                'sat': float(np.median(ssel[core])),
                'val': float(np.median(vsel[core])),
                'chroma': float(np.median(ccore)),
                'chroma_p90': float(np.percentile(ccore, 90)),
                'n': int(np.count_nonzero(core)), 'n_all': n_all}

    def _drop_tuning(self, keys):
        """从在线调参覆盖里摘掉这些键，返回真正被摘掉的键名。

        ★ 为什么需要：_build_cfg 的优先级是「在线覆盖 > 颜色标定 > ROS 参数」。
          这是刻意为「刚拖的滑条立刻生效」设计的，但反过来会造成一个坑 ——
          标定/框选学习刚学出来的阈值如果被一个更早拖出来的覆盖值压着，
          现场看到的就是「学了没用、按钮点了没反应」。
        """
        removed = []
        for k in keys or ():
            if k in self._tuning:
                self._tuning.pop(k, None)
                removed.append(k)
        return removed

    def calib_rect(self, color, x0, y0, x1, y1, apply=1, force=0) -> dict:
        """框选学习：框住一块「本该是某颜色」的画面，把该色带拉正并当场验证。

        与 calib_sample 的分工：
          · sample 要求它**已经是个合格圆盘**（Hough + 闸门挑选），适合批量
            采六色；
          · rect 完全不管几何，只统计框内像素 —— 用来现场救急：某件料就是
            认不出来（或认成别的色），框一下它，把色带拉过去。

        ★ 必须验证：改完立刻用新阈值在同一帧上重跑 scan()，只有框附近真的
          出现了这个颜色的**合格圆盘**才算学会。否则原样退出并说清原因 ——
          「改了阈值但其实霍夫没找到圆」是最容易骗过人的假成功。
        """
        try:
            cid = _color_id(color)
        except KeyError:
            return {'ok': False, 'error': '未知颜色 %r' % (color,),
                    'known': list(COLOR_SLUGS.values())}
        bgr = self._preview_bgr()
        if bgr is None:
            return {'ok': False, 'error': '还没有收到过图像帧（相机流未就绪？）',
                    'frames_in': self._frames_in}
        fh, fw = bgr.shape[:2]
        try:
            xa = int(round(float(x0)))
            xb = int(round(float(x1)))
            ya = int(round(float(y0)))
            yb = int(round(float(y1)))
        except (TypeError, ValueError):
            return {'ok': False, 'error': '框坐标不是数字'}
        xa, xb = sorted((max(0, xa), min(fw - 1, xb)))
        ya, yb = sorted((max(0, ya), min(fh - 1, yb)))
        if xb - xa < 8 or yb - ya < 8:
            return {'ok': False, 'error': '框太小了（至少 8×8 像素）'}
        st = self._rect_pixel_stats(bgr, xa, ya, xb, yb, black=(cid == 5))
        if st is None:
            return {'ok': False, 'rect': [xa, ya, xb, yb],
                    'error': '框内几乎没有「有颜色」的像素（色度太低）。'
                             '把框对准物料顶面再来一次，或者把框画大一点。'}
        cfg = self.cfg
        stats_out = {k: (round(v, 2) if isinstance(v, float) else v)
                     for k, v in st.items()}

        # ── 先看「框里这块料现在是什么状态」────────────────────────────
        # ★ 这是「框选之后没有变化」的直接答案。用户框住一件**本来就能认出来**
        #   的料（实测最常见），旧逻辑会去把该色带的下界挪 3° 然后回「学会并
        #   落盘」—— 画面上一模一样，用户自然觉得按钮坏了。现在改成如实回报：
        #   不用学、为什么不学、以及「如果你是想让圆心更稳，那一项已经修好了」。
        #   如果框里被认成**别的颜色**，硬学会把那个颜色的色带改坏（旧逻辑真的
        #   干过：框着绿料选红，把红带的 [−14,1.5] 换成了 [61,75]，绿料从此有
        #   一半帧被认成红），所以也直接拒绝并给出正确做法。
        try:
            kept_now = scan(bgr, cfg)
        except Exception:                                 # noqa: BLE001
            kept_now = []
        pad_b = max(12.0, 0.25 * max(xb - xa, yb - ya))
        inside_hits = [h for h in kept_now
                       if (xa - pad_b) <= h.center_x <= (xb + pad_b)
                       and (ya - pad_b) <= h.center_y <= (yb + pad_b)]
        if not int(force or 0):
            same = [h for h in inside_hits if int(h.color_id) == cid]
            if same:
                h0 = same[0]
                return {'ok': True, 'no_change': True, 'applied': False,
                        'color': COLOR_SLUGS[cid], 'name': COLOR_NAMES[cid],
                        'rect': [xa, ya, xb, yb], 'stats': stats_out,
                        'kept_before': len(kept_now),
                        'kept_after': len(kept_now),
                        'verification': {
                            'found': True, 'at': [round(h0.center_x, 1),
                                                  round(h0.center_y, 1)]},
                        'reason': '不用学：框里这件料本来就能认出来（已认出 %d 件'
                                  '「%s」，离框心最近的圆盘在 (%.0f,%.0f)）'
                                  '—— 框选学习只负责「认不出来的料」，所以不会'
                                  '有任何变化，也没改任何阈值。'
                                  '圆心现在由顶面质心决定，实测单帧抖动 < 0.1px。'
                                  % (len(same), COLOR_NAMES[cid],
                                     h0.center_x, h0.center_y)}
            other = [h for h in inside_hits if int(h.color_id) != cid]
            if other:
                o = other[0]
                oname = COLOR_NAMES[int(o.color_id)]
                return {'ok': False, 'rect': [xa, ya, xb, yb],
                        'stats': stats_out,
                        'error': '框里这件料现在被认成「%s」（圆盘在 (%.0f,%.0f)），'
                                 '不是「%s」—— 框选学习只调「%s」的色带，硬改会把'
                                 '「%s」的色带一起改坏（实测过一次：被请求颜色的色带'
                                 '整块换成了对方的色相区间，之后这件料的帧一半被认成'
                                 '错色）。正确做法：①如果它确实是「%s」，去「颜色标定」'
                                 '页给「%s」采 3 个样例再点应用，会把「%s」的带收窄；'
                                 '②如果它本来就该是「%s」，那不用框选，它已经认出来了。'
                                 % (oname, o.center_x, o.center_y,
                                    COLOR_NAMES[cid], COLOR_NAMES[cid],
                                    COLOR_NAMES[cid], oname, oname, oname,
                                    oname)}
        kept_before = kept_now
        bands = [list(b) for b in self.calib.bands_or_default()]
        old_band = next((list(b) for b in bands if int(b[0]) == cid), None)
        old_black = float(cfg.chroma_black_max)
        old_sblue = float(cfg.sat_blue_min)
        new_black = None
        new_sblue = None
        new_vmax = None
        warns = []
        new_band = None

        if cid == 5:
            # ★ 黑料现在由「暗」定义，不是「色度低」：黑与黑之间没有色度差，
            #   能学的是**亮度上限** black_val_max（盘面 V 低于它才可能是黑）。
            #   色度上限仍保留（老标定文件里就是 chroma_black_max），但只
            #   在「框内色度偏高会被判成彩色」时才需要抬。
            old_vmax = float(cfg.black_val_max)
            new_vmax = None
            if float(st['val']) >= old_vmax - 1.0:
                new_vmax = float(np.clip(st['val'] + 15.0, 20.0, 160.0))
                warns.append('黑料亮度上限 %.0f → %.0f：这块料比原阈值亮，'
                             '不抬上限就永远轮不到它'
                             % (old_vmax, new_vmax))
            if float(st['chroma_p90']) >= old_black:
                new_black = float(np.clip(st['chroma_p90'] + 2.5,
                                          cfg.chroma_min + 2.0, 220.0))
                warns.append('黑料色度上限 %.1f → %.1f：更容易把暗台面/'
                             '金属也判成黑' % (old_black, new_black))
            if new_vmax is None and new_black is None:
                return {'ok': False, 'stats': st,
                        'error': '框内亮度 %.0f / 色度 %.1f 按当前阈值'
                                 '（V<%.0f 且 chroma<%.1f）本来就会判成黑料 '
                                 '—— 认不出来的原因不在阈值，多半是霍夫没找到'
                                 '这个圆，或内外亮度差不够（dval<%.0f）。'
                                 % (st['val'], st['chroma'], old_vmax,
                                    old_black, float(cfg.dval_min))}
        else:
            if cid != 6:
                # 蓝(3)/浅蓝(6) 共用同一条青色相带，只靠 S 分界区分；
                # 所以学浅蓝时**不能**动色相带，只动 sat_blue_min。
                half = float(np.clip(max(7.0, 1.45 * st['hstd']), 7.0, 30.0))
                lo, hi = st['hue'] - half, st['hue'] + half
                if old_band is not None:               # 与旧带取并集，别学窄了
                    lo2 = min(lo, old_band[1])
                    hi2 = max(hi, old_band[2])
                    if hi2 - lo2 <= 60.0:
                        lo, hi = lo2, hi2
                    else:
                        warns.append('旧色带和新采样离得太远（并集宽 %.1f），'
                                     '这次按新采样来学' % (hi2 - lo2))
                new_band = [cid, round(float(lo), 2), round(float(hi), 2)]
                bands = [b for b in bands if int(b[0]) != cid] + [new_band]
            if cid in (3, 6):
                if cid == 3 and st['sat'] < old_sblue:
                    new_sblue = float(max(30.0, st['sat'] - 5.0))
                elif cid == 6 and st['sat'] >= old_sblue:
                    new_sblue = float(min(255.0, st['sat'] + 5.0))
                if new_sblue is not None:
                    warns.append('蓝/浅蓝 S 分界 %.0f → %.0f'
                                 % (old_sblue, new_sblue))
            # 「暗一点就判黑」：框内色度低于黑料上限时，必须把它压下去，
            # 否则色带改对了也永远轮不到它（classify 先判黑再判色相）
            if st['chroma'] < old_black - 0.5:
                nb = float(max(cfg.chroma_min + 1.0, st['chroma'] - 3.0))
                if nb >= 24.0:
                    new_black = nb
                    warns.append('框内色度 %.1f 低于黑料上限 %.1f，已把上限'
                                 '压到 %.1f（这就是「暗一点就判黑」的根因）'
                                 % (st['chroma'], old_black, nb))
                else:
                    warns.append('框内色度只有 %.1f，离黑料上限 %.1f 太近，'
                                 '压下去会误伤真黑料；建议补光或换面再试'
                                 % (st['chroma'], old_black))

        # ── 用新阈值在同一帧上重跑，验证「框附近真能认出这个颜色」 ──
        d = cfg.as_dict()
        d.pop('hue_lut', None)
        if cid != 5:
            d['hue_bands'] = bands
        if new_black is not None:
            d['chroma_black_max'] = new_black
        if new_sblue is not None:
            d['sat_blue_min'] = new_sblue
        if new_vmax is not None:
            d['black_val_max'] = new_vmax
        try:
            trial = DiskCfg(**d)
        except Exception as exc:                           # noqa: BLE001
            return {'ok': False, 'stats': st, 'error': '新阈值非法：%s' % exc}
        try:
            _, rows_after = scan(bgr, trial, return_all=True)
        except Exception as exc:                           # noqa: BLE001
            return {'ok': False, 'stats': st, 'error': '验证重跑失败：%s' % exc}

        def _ok(row):
            """scan(return_all=True) 的行**没有** kept 字段。

            判定与 scan() 内部一致：why 为空 + cid 非 0 + margin>0 才算保留。
            （少了这一步，任何候选都会被当成「没认出来」。）
            """
            return (not row.get('why')
                    and bool(int(row.get('cid') or 0))
                    and float(row.get('margin') or 0.0) > 0.0)

        for r in rows_after:
            r['kept'] = _ok(r)

        cxr = (xa + xb) / 2.0
        cyr = (ya + yb) / 2.0
        pad = max(24.0, 0.35 * max(xb - xa, yb - ya))
        near = [r for r in rows_after
                if abs(float(r['cx']) - cxr) <= (xb - xa) / 2.0 + pad
                and abs(float(r['cy']) - cyr) <= (yb - ya) / 2.0 + pad]
        found = [r for r in near
                 if r.get('kept') and int(r.get('cid', 0)) == cid]

        def _rescan(extra):
            """在 trial 基础上再叠一层改动重跑，返回 (found, near, rows, keptN)。"""
            d2 = dict(d)
            d2.update(extra)
            try:
                _, rows2 = scan(bgr, DiskCfg(**d2), return_all=True)
            except Exception as exc:                # noqa: BLE001
                warns.append('复核重跑失败：%s' % exc)
                return None
            for r in rows2:
                r['kept'] = _ok(r)
            near2 = [r for r in rows2
                     if abs(float(r['cx']) - cxr) <= (xb - xa) / 2.0 + pad
                     and abs(float(r['cy']) - cyr) <= (yb - ya) / 2.0 + pad]
            f2 = [r for r in near2
                  if r.get('kept') and int(r.get('cid', 0)) == cid]
            return f2, near2, rows2, len([r for r in rows2 if r.get('kept')])

        # ── 若只因「圆内外对比」被拒：调颜色带救不了，但可以把对比闸门降一档。
        #    黑料用 dval（亮度差），其余用 dch（色度差）—— 黑与黑没有色度差。
        #    仍然要求框里真出现该色的合格圆盘，且 kept 不暴涨。
        gate_key = 'dval_min' if cid == 5 else 'dch_min'
        row_key = 'dval' if cid == 5 else 'dch'
        gate_step = 5.0 if cid == 5 else 1.0
        gate_floor = 0.0 if cid == 5 else 2.0
        gate_change = None
        if not found and int(apply or 0):
            cands = [r for r in near
                     if (r.get('why') or '').startswith(row_key + '<')
                     and r.get(row_key) is not None]
            if cands:
                inside_c = [r for r in cands
                            if xa <= float(r['cx']) <= xb
                            and ya <= float(r['cy']) <= yb]
                pick = (inside_c or cands)[0]
                cur_gate = float(getattr(cfg, gate_key))
                new_gate = max(gate_floor, float(pick[row_key]) - gate_step)
                if new_gate < cur_gate - 1e-6:
                    res = _rescan({gate_key: new_gate})
                    if res is not None:
                        f2, near2, rows2, kept2 = res
                        if f2 and kept2 <= len(kept_before) + 2:
                            found, near, rows_after = f2, near2, rows2
                            gate_change = (gate_key, cur_gate, new_gate)
                            warns.append(
                                '%s %.1f → %.1f：这件料和台面对比只差一点，'
                                '光调颜色带救不回来'
                                % ('内外亮度差' if cid == 5 else '圈内外色度差',
                                   cur_gate, new_gate))

        def _pair(key, new):
            old = float(getattr(cfg, key))
            return [old, new if new is not None else old]

        out = {
            'ok': True,
            'color': COLOR_SLUGS[cid], 'name': COLOR_NAMES[cid],
            'rect': [xa, ya, xb, yb],
            'stats': {k: (round(v, 2) if isinstance(v, float) else v)
                      for k, v in st.items()},
            'band_old': old_band, 'band_new': new_band,
            'hue_bands': bands,
            'chroma_black_max': _pair('chroma_black_max', new_black),
            'black_val_max': _pair('black_val_max', new_vmax),
            'sat_blue_min': _pair('sat_blue_min', new_sblue),
            'dch_min': (_pair('dch_min', gate_change[2])
                        if gate_change and gate_change[0] == 'dch_min'
                        else _pair('dch_min', None)),
            'dval_min': (_pair('dval_min', gate_change[2])
                         if gate_change and gate_change[0] == 'dval_min'
                         else _pair('dval_min', None)),
            'kept_before': len(kept_before),
            'kept_after': len([r for r in rows_after if r.get('kept')]),
            'verification': {
                'found': bool(found),
                'at': [round(float(found[0]['cx']), 1),
                       round(float(found[0]['cy']), 1)] if found else None,
                'near': [{'cx': round(float(r['cx']), 1),
                          'cy': round(float(r['cy']), 1),
                          'r': round(float(r['r']), 1),
                          'slug': r.get('slug') or '?',
                          'kept': bool(r.get('kept')),
                          'why': r.get('why') or ''} for r in near[:5]],
            },
            'warnings': warns,
            'applied': False,
        }
        if not found and not int(force or 0):
            if not near:
                hint = ('框附近连一个圆盘候选都没有 —— 霍夫没找到圆，'
                        '改颜色阈值帮不上；检查边缘/反光/遮挡')
            else:
                # 框**里面**的候选优先（框边上的邻居不算「这块料」）
                inside = [r for r in near
                          if xa <= float(r['cx']) <= xb
                          and ya <= float(r['cy']) <= yb]
                pool = inside or near
                other = [r for r in pool if r.get('kept')]
                if other:
                    o = other[0]
                    hint = ('框里认出来的是「%s」在 (%.0f,%.0f)，不是「%s」'
                            '—— 这块像素落在了别的色带里，把那个色带收窄，'
                            '或者重新框一块更纯的区域'
                            % (o.get('slug') or '?', float(o['cx']),
                               float(o['cy']), COLOR_NAMES[cid]))
                else:
                    worst = pool[0]
                    hint = ('最近的圆盘候选 (%.0f,%.0f) 判成 %s，被拒原因「%s」'
                            % (float(worst['cx']), float(worst['cy']),
                               worst.get('slug') or '?', worst.get('why') or '无'))
            out['reason'] = ('改完阈值后框附近仍然没有「%s」的合格圆盘：%s'
                             % (COLOR_NAMES[cid], hint))
            return out
        if not int(apply or 0):                  # apply=0：只看建议，不落盘
            out['reason'] = '只看未应用（apply=0）'
            return out

        # ── 生效：写进标定、落盘、重建 cfg（清跨帧轨迹）──────────────
        self._rect_undo = {
            'bands': ([list(b) for b in self.calib.bands]
                      if self.calib.bands else None),
            'thresholds': dict(self.calib.thresholds or {}),
            'tuning': dict(self._tuning),
            'at': time.time(),
        }
        self.calib.bands = [list(b) for b in bands]
        changed = []
        if new_black is not None:
            self.calib.thresholds['chroma_black_max'] = float(new_black)
            changed.append('chroma_black_max')
        if new_sblue is not None:
            self.calib.thresholds['sat_blue_min'] = float(new_sblue)
            changed.append('sat_blue_min')
        if new_vmax is not None:
            # 黑料亮度上限：学出来的值必须落盘，否则重启就丢
            self.calib.thresholds['black_val_max'] = float(new_vmax)
            changed.append('black_val_max')
        if gate_change is not None:
            # 下调「内外对比」闸门（黑料降 dval_min，其余降 dch_min）也必须落盘
            self.calib.thresholds[gate_change[0]] = float(gate_change[2])
            changed.append(gate_change[0])
        # ★ 优先级是「在线覆盖 > 标定」：如果这些键上还压着一个更早拖过的
        #   滑条值，刚学出来的阈值会被它盖住 —— 现场表现就是「学了没反应」。
        #   所以学会的键要把覆盖摘掉，让标定真正生效。
        dropped = self._drop_tuning(changed)
        if dropped:
            warns.append('已清掉这些键上的在线覆盖，让学到的值生效：%s'
                         % ', '.join(dropped))
            out['warnings'] = warns
        self.calib.applied_at = time.time()
        out['saved'] = self.calib.save()
        out['applied'] = True
        out['node'] = self.apply_calib()
        return out

    def calib_rect_undo(self) -> dict:
        """撤回最近一次框选学习（色带 + 两个标量阈值一起还原）。"""
        rec = getattr(self, '_rect_undo', None)
        if not rec:
            return {'ok': False, 'error': '没有可撤销的框选学习'}
        self.calib.bands = ([list(b) for b in rec['bands']]
                            if rec.get('bands') else None)
        self.calib.thresholds = dict(rec.get('thresholds') or {})
        self._tuning = dict(rec.get('tuning') or {})     # 覆盖值一并还原
        self.calib.applied_at = time.time()
        self._rect_undo = None
        return {'ok': True, 'saved': self.calib.save(),
                'node': self.apply_calib()}

    def calib_undo(self, color=None) -> dict:
        try:
            cid = _color_id(color) if color not in (None, '') else None
        except KeyError:
            return {'ok': False, 'error': '未知颜色 %r' % (color,)}
        return self.calib.undo(cid)

    def calib_clear(self) -> dict:
        return self.calib.clear_samples()

    def calib_learn(self) -> dict:
        """算 proposal（不改现状）。基线取**现在真正在跑的值**。"""
        self.calib.set_base(chroma_min=self.cfg.chroma_min,
                            chroma_black_max=self.cfg.chroma_black_max,
                            sat_blue_min=self.cfg.sat_blue_min)
        return self.calib.learn()

    def calib_apply(self, proposal=None) -> dict:
        out = self.calib.apply(proposal)
        # 同框选学习：学会的阈值不能被更早的在线调参覆盖压住，
        # 否则界面上「应用」成功了但画面毫无变化。
        self._drop_tuning(list((out.get('applied') or {}).keys()))
        out['node'] = self.apply_calib()
        return out

    def calib_reset(self) -> dict:
        out = self.calib.reset()
        # 回到出厂默认：标定与在线覆盖一起清，否则「重置了却还是老样子」。
        self._tuning = {}
        out['node'] = self.apply_calib()
        return out

    def apply_calib(self) -> dict:
        """标定变了 → 重建 cfg 并清空跨帧轨迹。

        清轨迹的理由同 apply_tuning：判色阈值一变，「这一帧看到什么」就变了，
        旧判据下攒的 stable 计数继续沿用会让新标定看起来"立刻生效但计数
        不对"，现场排查时最误导人。
        """
        self.cfg = self._build_cfg(self._tuning)
        self.max_count = self.cfg.max_count
        self.tracker.reset()
        self._last = None
        self.get_logger().info(
            '颜色标定生效：chroma_min=%.1f 黑上限=%.1f 蓝S>=%.1f 色相区间=%s'
            % (self.cfg.chroma_min, self.cfg.chroma_black_max,
               self.cfg.sat_blue_min,
               '已标定' if self.cfg.hue_bands else '默认'))
        return {'cfg': self.cfg.as_dict()}

    # ── 诊断 ────────────────────────────────────────────────────
    def _status_tick(self):
        if self._last is None:
            self.get_logger().info(
                '尚无结果：收到 %d 帧，解码失败 %d'
                % (self._frames_in, self._decode_fail))
            return
        hits, stable, stable_count, ms = self._last
        self.get_logger().info(
            '收 %d 帧 / 算 %d 帧 / 跳过 %d / 解码失败 %d ｜ n=%d %s '
            'stable=%d/%d %.1fms'
            % (self._frames_in, self._frames_done, self._frames_skipped,
               self._decode_fail, len(hits),
               ['%s%s' % (h.color_slug, '*' if h.stable else '') for h in hits],
               stable_count, len(hits), ms))


def _color_id(raw):
    """'red' / '1' / '红' / 1 → color_id。认不出来抛 KeyError。"""
    s = str(raw).strip().lower()
    for cid, slug in COLOR_SLUGS.items():
        if s == slug or s == str(cid):
            return cid
    for cid, name in COLOR_NAMES.items():
        if s == name:
            return cid
    raise KeyError(raw)


def _parse_slots(text):
    """'left:0,0,426,720;right:852,0,428,720' → {'left': (0,0,426,720), ...}"""
    out = {}
    for part in (text or '').split(';'):
        part = part.strip()
        if not part or ':' not in part:
            continue
        name, _, nums = part.partition(':')
        try:
            vals = [float(x) for x in nums.split(',')]
        except ValueError:
            continue
        if len(vals) != 4:
            continue
        out[name.strip()] = tuple(vals)
    return out


def main(argv=None):
    # ★ OpenCV 默认按 CPU 数量开 TBB 线程（本板 8 核），会跟 ROS2 执行器、
    #   camera_node、qr_node 抢核；实测把这台机器的 cv2 限制到 2 线程反而
    #   更稳（单帧 512×288 的 Hough/HSV 并行收益很小，抢核代价更大）。
    #   要改回默认：R1_CV_THREADS=0（0 表示不设置）。
    try:
        _threads = int(os.environ.get('R1_CV_THREADS', '2'))
        if _threads > 0:
            cv2.setNumThreads(_threads)
    except (TypeError, ValueError):
        pass
    rclpy.init(args=argv)
    node = None
    try:
        node = VisionNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
