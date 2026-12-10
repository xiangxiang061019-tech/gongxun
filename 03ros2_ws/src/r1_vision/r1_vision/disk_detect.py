#!/usr/bin/env python3
"""圆优先物料检测 —— Hough 给候选，圆盘统计定色，闸门拒误检。

════════════════════════════════════════════════════════════════════
一、为什么放弃「全图逐像素分类 → 每色连通域」（旧路线）
════════════════════════════════════════════════════════════════════
旧路线是 `color_model.to_label_map()` 把整幅图按 HSV 分给六个色类，再对
每个色类做形态学 + findContours + 几何筛选。在真实场景上它有两个治不好
的毛病，都是**语义错位**造成的：

  1. 「物料」是**圆柱的顶面**，而旧路线把侧壁/阴影/桌布上相似色调的像素
     一起算进同一个色类。物料互相贴靠时，两个圆柱的掩膜直接连成一大块
     → 面积/长宽比超限 → 整块被丢弃（漏检两件）。
  2. 木台面本身就是宽谱噪声源（实测 H 6-120、S 7-71、V 43-222 的 5-95
     分位跨度），任何「色相 + 饱和度」阈值都无法把它与物料分开。

实测（10 帧 × 4 件真值）旧路线 TP = 0/40 —— 连一件都稳定检不出。
试着调 `min_chroma ∈ {18,20,24} × min_area ∈ {1200,2000}` 六组参数，
TP 恒为 0：最大连通域 34600px、bbox 227x232（两件物料 + 侧壁粘连），
小碎块又够不到面积门槛。**这条路不是参数问题，是模型问题。**

════════════════════════════════════════════════════════════════════
二、现路线：Hough 找圆 → 圆盘统计 → 闸门 → 按「色度 + 色相」定色
════════════════════════════════════════════════════════════════════
候选来自 `cv2.HoughCircles`（灰度单通道，`param2=22`），每个候选只取
**0.6×R** 的圆盘做稳健统计。这个「0.6」不是拍脑袋：径向剖面实测 Hough
报的半径系统性偏大 15%（黄报 80 实际 66-70、蓝报 68 实际 70-75），乘
0.6 后统计圆盘稳稳落在顶面内部，不会吃到侧壁和背景。

圆盘里算 5 个量：
  · `chroma = S*V/255` 中位 —— **最关键**。实测真物料 26.9~128.4，
    背景（木台面 8-11、白纸盒 8.4、机械臂 7.8）全部低于 12 →
    「chroma ≥ 20」一条就能把非物料候选全挡掉。
  · `hc` 色相圆均值（倍角 atan2，正确处理红跨 0/179）；
  · `hstd` 色相偏差 RMS —— 混入异色边缘时会飙高；
  · `cvs` / `cvv`，S/V 的变异系数（标准差/均值）—— 平坦背景上几乎为 0，
    但**跨过物料边界**时会很大，用来拒「骑在边上的假圆」。

  ★ 黑色不能用「暗」判。本相机 + 本光照下黑圆柱的**顶面被灯打亮**：
    实测 V=146-153、S=47，chroma 只有 27.7。如果沿用参考工程的
    「黑 = V≤60」，真黑物料永远检不出，而桌面暗部反而全被当成黑。
    这里的判据是 **chroma 落进 23.5..45 的「低色度」带**（消色差面），
    与亮度无关。

  ★ chroma 下限 23.5 的来历（12 帧阈值扫描，不是拍脑袋）：
      黑物料 chroma 27.5..28.1（极稳，12 帧跨度仅 0.6）
      误检目标（机械臂金属反光）15.5..20.0
      chroma_min=20 → TP 48/48 但 FP 2；22 → TP 48 FP 0；28 → TP 39（黑丢了）
    取两侧几何中点 23.5：对黑留 4.0 余量、对误检留 3.5 余量。

  ★ 蓝与浅蓝的色相几乎相同（实测 Hc 105 vs 99，差 6），**只能用色度分**：
    蓝 chroma≈128、浅蓝≈68（浅蓝更「白」，S 更低）。分界取 90。

════════════════════════════════════════════════════════════════════
三、实测成绩（板端 RK3588，10 帧 × 4 件真值 = 满分 40）
════════════════════════════════════════════════════════════════════
  `scale=0.40 param2=22` → **TP 40/40、FP 0、18.6ms/帧**
  对照组：`param2=20` FP 9；`param2=18` FP 22；`scale=0.50 p2=22` FP 9。
  误检来源（白纸盒边缘、机械臂金属件）被 chroma 闸门 100% 挡下。

════════════════════════════════════════════════════════════════════
四、接口
════════════════════════════════════════════════════════════════════
  · `DiskCfg` —— 全部可调参数集中一处，节点从 ROS 参数填充；
  · `scan(bgr, cfg)` → `[DiskHit]`，按 score 降序，已做 NMS；
  · `disk_stats(hsv, cx, cy, r)` —— 单点统计，可被标定工具复用；
  · `classify_disk(st)` / `gate_disk(st)` —— 纯函数，便于单测和 A/B。

本文件只依赖 cv2 + numpy，不 import ROS、不开相机。
"""
from __future__ import annotations

import math

import cv2
import numpy as np

# 颜色常量与默认色相区间的**唯一一份定义**在 color_calib 里（那边不 import
# cv2，所以能被纯 Python 单测）。这里 import 回来并继续对外暴露，
# `from .disk_detect import COLOR_NAMES` 的老调用方不受影响。
from .color_calib import (COLOR_IDS, COLOR_NAMES, COLOR_SLUGS,  # noqa: F401
                          COLOR_UNKNOWN, DEFAULT_HUE_BANDS,
                          build_hue_lut)

# ── 默认参数（全部实测，见模块 docstring 第三节）──────────────────────
DEF_SCALE = 0.40            # 处理缩放：Hough 在 0.4 半分辨率上跑
# resize 插值。INTER_AREA 是缩小的常规选择，但在 RK3588 上实测 4.5-6.7ms，
# 是 scan 里最贵的一步；INTER_LINEAR_EXACT 只要 1.8ms 且回放结果更好
# （TP 80/80 vs 78/80，FP 都是 0）—— 0.4 倍下 2x2 区域本来也没多少
# 需要平均的像素，AREA 的抗混叠优势体现不出来。
DEF_INTERP = cv2.INTER_LINEAR_EXACT
# 是否把 S 通道也送进 Hough（取并集）。见 hough_candidates 的说明：
# 高亮度低对比的物料（黄）在灰度上会随机漏检，S 通道能稳定找到它。
DEF_USE_SAT = True
DEF_DP = 1.0               # 累加器分辨率，2.0 实测更慢更差（FP 40-53）
DEF_PARAM1 = 100           # Canny 高阈值
DEF_PARAM2 = 22            # 累加器阈值，22 是 FP 从 7 掉到 0 的拐点
DEF_HOUGH_MIN_R = 38.0     # Hough 搜索半径下限（**原始像素**）
DEF_HOUGH_MAX_R = 110.0    # 上限：实物半径 66-85，留足偏大余量
DEF_DISC_FRAC = 0.60       # 统计圆盘 = frac × R_hough
DEF_MIN_VISIBLE = 0.40     # 圆盘至少 40% 落在画面内才统计（贴边物料）

DEF_CHROMA_MIN = 23.5      # 低于此值不是**彩色**物料（黑料走 V 闸门，见下）
DEF_CHROMA_BLACK_MAX = 45.0  # 23.5..45 = 消色差面 → 黑
# 蓝/浅蓝分界：★ 必须用**饱和度**而不是色度。
#   S = (max-min)/max 是归一化量，对曝光/增益不敏感；chroma = S·V/255 会跟着
#   亮度一起塌。实测同一颗蓝物料在正常帧 S=186-187 chroma=127，而某帧整体
#   变暗时 S 仍是 179、chroma 掉到 70.8 —— 用 chroma 分界（90）会把它误判成
#   浅蓝（历史 bug）。浅蓝物料 S≈73，两者相距极远，S 分界取 130 很安全。
DEF_SAT_BLUE_MIN = 130.0   # S 高于此值 = 蓝；低于 = 浅蓝
DEF_CVS_MAX = 0.45         # S 变异系数上限
DEF_CVV_MAX = 0.45         # V 变异系数上限
DEF_HSTD_MAX = 26.0        # 色相偏差上限（度）

# 圆内外色度差（antithesis：物料是立在台面上的实体，圆外一圈必然是台面）
# 实测 75 帧 × 4 件：真物料 dch 最小 20.7；误检（木板纹理/金属反光）最大 13.8
# → 取几何中点 17.2。这条把「整块同质表面里圈出来的假圆」挡掉，是纯几何
# 闸门（不用颜色语义）能做到的最干净判据。
DEF_RING_IN = 1.12         # 外环内径 = ring_in × R
DEF_RING_OUT = 1.38        # 外环外径 = ring_out × R
DEF_DCH_MIN = 17.2         # 盘内色度 − 环外色度 的最小差

# ★ 黑料专用闸门：黑与黑之间**没有色度差**。
#   实测黑料顶面 chroma=6.5 / V=35.6，周围台面 chroma=6.3 / V=201
#   → dch≈0（用色度差永远认不出黑料），但内外**亮度差 dval=165**。
#   而六色料的盘面 V 都在 170-222、台面 V 在 146-201，所以：
#     黑料 = 盘面暗（V < black_val_max） 且 环外明显更亮（dval >= dval_min）
#   ★ 为什么必须加 V 这一维：白/灰台面 chroma 也≈0，只有亮度能把「黑料」
#     和「亮台面」分开；只靠色度下限（chroma_min）会连黑料一起挡掉
#     —— 这就是改造前黑料永远漏检的根因。
DEF_BLACK_VAL_MAX = 90.0   # 盘内 V 低于此值才可能是黑料
DEF_DVAL_MIN = 40.0        # 环外 V − 盘内 V 的最小差（黑料替代 dch 的判据）
# 黑料还有第二种摆法：**金属顶面朝上**（实物是黑身 + 机加工亮面）。这时盘内
# V≈135 > black_val_max，按「暗」判不出来，只有「盘外一圈黑身」这个签名：
# 1.0~1.2R 环带里 V<black_val_max 的像素占比实测 0.34~0.48，而托盘金属件 /
# 杯身轮廓圆只有 0.11~0.14。占比 ≥ 此值才认成黑料。
DEF_BLACK_RING_MIN = 0.20
DEF_DARK_CVV_MAX = 0.34           # 暗面黑料盘内亮度变异上限（屏蔽黑白相间麦轮）
DEF_DARK_BRIGHT_FRAC_MAX = 0.18   # 暗面黑料盘内高光/白纹(V>=135)像素占比上限
DEF_BLACK_RING_BRIGHT_MIN = 0.72  # 暗面黑料外环亮背景像素占比下限（屏蔽连车身麦轮）
DEF_DETECT_MODE = 'hsv_contour'   # 默认检测路径：'hsv_contour' | 'hough'
DEF_MIN_AREA_PX = 4500.0          # 原始像素最小面积
DEF_MAX_AREA_PX = 140000.0        # 原始像素最大面积（兼容抓起近景圆柱）
DEF_MIN_CIRCULARITY = 0.52        # 彩色轮廓最低圆度 4πA/P²（实测真料 0.64~0.89）
DEF_MIN_CIRCULARITY_BLACK = 0.60  # 黑料最低圆度（屏蔽麦轮 0.17~0.36）
DEF_MIN_SOLIDITY = 0.72           # 最低实心度 A/Hull
DEF_MAX_ASPECT_RATIO = 2.10       # 外接矩形最大长宽比
DEF_CLOSE_KERNEL_PX = 15          # 形态学闭运算核尺寸（原始像素）
DEF_OPEN_KERNEL_PX = 5            # 形态学开运算去噪核尺寸（原始像素）

# 色相区间（取圆均值后，已把 >150° 解卷绕到负半轴）。
# ★ 默认值在 color_calib.DEFAULT_HUE_BANDS 里定义（板端标定会覆盖它），
#   这里只是切出来给「未标定」的老判色路径用，别再单独改这几个数。
HUE_RED = (DEFAULT_HUE_BANDS[0][1], DEFAULT_HUE_BANDS[0][2])
HUE_YELLOW = (DEFAULT_HUE_BANDS[1][1], DEFAULT_HUE_BANDS[1][2])
HUE_GREEN = (DEFAULT_HUE_BANDS[2][1], DEFAULT_HUE_BANDS[2][2])
HUE_CYAN = (DEFAULT_HUE_BANDS[3][1], DEFAULT_HUE_BANDS[3][2])   # 蓝与浅蓝共用，再用 sat 分

# 色相倍角查表：H(0..179) → cos/sin(H×π/90)。比逐像素三角函数快 3-4 倍。
_LUT_COS = np.cos(np.arange(180, dtype=np.float32) * (np.pi / 90.0))
_LUT_SIN = np.sin(np.arange(180, dtype=np.float32) * (np.pi / 90.0))

# 圆盘掩膜缓存：(半径 → 掩膜)。半径只在这个几十个值内变化，缓存命中率极高。
# 上限 128 项，超了整体清空（比 LRU 简单，且重建代价只有几十微秒）。
_DISK_CACHE = {}
_DISK_CACHE_MAX = 128
# 环带掩膜缓存：(r0, r1) → 掩膜。键的种类与圆盘同量级。
_RING_CACHE = {}


class DiskCfg:
    """圆优先检测的全部可调参数。节点从 ROS 参数填充这个对象。"""

    __slots__ = ('scale', 'interp', 'dp', 'param1', 'param2', 'min_r', 'max_r',
                 'use_sat_channel', 'disc_frac', 'min_visible',
                 'chroma_min', 'chroma_black_max', 'sat_blue_min',
                 'black_val_max', 'dval_min', 'black_ring_min',
                 'dark_cvv_max', 'dark_bright_frac_max',
                 'black_ring_bright_min',
                 'detect_mode', 'min_area_px', 'max_area_px',
                 'min_circularity', 'min_circularity_black',
                 'min_solidity', 'max_aspect_ratio',
                 'close_kernel_px', 'open_kernel_px',
                 'cvs_max', 'cvv_max', 'hstd_max',
                 'ring_in', 'ring_out', 'dch_min',
                 'max_count', 'nms_ratio',
                 # 颜色标定产物：hue_lut 是 180 项 uint8 色相查表（None=未标定，
                 # 走老的 if 链），hue_bands 是同一份信息的可读形式，
                 # 只给界面/日志用 —— 判色绝不读它，避免表与区间两头不一致。
                 'hue_lut', 'hue_bands')

    def __init__(self, *, scale=DEF_SCALE, interp=DEF_INTERP, dp=DEF_DP,
                 param1=DEF_PARAM1, param2=DEF_PARAM2,
                 min_r=DEF_HOUGH_MIN_R, max_r=DEF_HOUGH_MAX_R,
                 use_sat_channel=DEF_USE_SAT,
                 disc_frac=DEF_DISC_FRAC, min_visible=DEF_MIN_VISIBLE,
                 chroma_min=DEF_CHROMA_MIN,
                 chroma_black_max=DEF_CHROMA_BLACK_MAX,
                 sat_blue_min=DEF_SAT_BLUE_MIN,
                 black_val_max=DEF_BLACK_VAL_MAX,
                 dval_min=DEF_DVAL_MIN,
                 black_ring_min=DEF_BLACK_RING_MIN,
                 dark_cvv_max=DEF_DARK_CVV_MAX,
                 dark_bright_frac_max=DEF_DARK_BRIGHT_FRAC_MAX,
                 black_ring_bright_min=DEF_BLACK_RING_BRIGHT_MIN,
                 detect_mode=DEF_DETECT_MODE,
                 min_area_px=DEF_MIN_AREA_PX,
                 max_area_px=DEF_MAX_AREA_PX,
                 min_circularity=DEF_MIN_CIRCULARITY,
                 min_circularity_black=DEF_MIN_CIRCULARITY_BLACK,
                 min_solidity=DEF_MIN_SOLIDITY,
                 max_aspect_ratio=DEF_MAX_ASPECT_RATIO,
                 close_kernel_px=DEF_CLOSE_KERNEL_PX,
                 open_kernel_px=DEF_OPEN_KERNEL_PX,
                 cvs_max=DEF_CVS_MAX, cvv_max=DEF_CVV_MAX,
                 hstd_max=DEF_HSTD_MAX,
                 ring_in=DEF_RING_IN, ring_out=DEF_RING_OUT,
                 dch_min=DEF_DCH_MIN, max_count=6,
                 nms_ratio=0.85, hue_bands=None):
        self.scale = float(np.clip(scale, 0.15, 1.0))
        self.interp = int(interp)
        self.dp = float(max(1.0, dp))
        self.param1 = float(max(1.0, param1))
        self.param2 = float(max(1.0, param2))
        self.min_r = float(max(4.0, min_r))
        self.max_r = float(max(self.min_r + 1.0, max_r))
        self.use_sat_channel = bool(use_sat_channel)
        self.disc_frac = float(np.clip(disc_frac, 0.2, 1.0))
        self.min_visible = float(np.clip(min_visible, 0.1, 1.0))
        self.chroma_min = float(chroma_min)
        self.chroma_black_max = float(chroma_black_max)
        self.sat_blue_min = float(sat_blue_min)
        self.black_val_max = float(np.clip(black_val_max, 10.0, 200.0))
        self.dval_min = float(np.clip(dval_min, 0.0, 200.0))
        self.black_ring_min = float(np.clip(black_ring_min, 0.0, 0.9))
        self.dark_cvv_max = float(np.clip(dark_cvv_max, 0.05, 2.0))
        self.dark_bright_frac_max = float(np.clip(dark_bright_frac_max, 0.0, 1.0))
        self.black_ring_bright_min = float(np.clip(black_ring_bright_min, 0.0, 1.0))
        mode = str(detect_mode or DEF_DETECT_MODE).strip().lower()
        self.detect_mode = mode if mode in ('hsv_contour', 'hough') else DEF_DETECT_MODE
        self.min_area_px = float(max(100.0, min_area_px))
        self.max_area_px = float(max(self.min_area_px + 100.0, max_area_px))
        self.min_circularity = float(np.clip(min_circularity, 0.05, 1.0))
        self.min_circularity_black = float(np.clip(min_circularity_black, 0.05, 1.0))
        self.min_solidity = float(np.clip(min_solidity, 0.10, 1.0))
        self.max_aspect_ratio = float(max(1.1, max_aspect_ratio))
        self.close_kernel_px = max(3, int(close_kernel_px))
        self.open_kernel_px = max(3, int(open_kernel_px))
        self.cvs_max = float(cvs_max)
        self.cvv_max = float(cvv_max)
        self.hstd_max = float(hstd_max)
        self.ring_in = float(max(1.0, ring_in))
        self.ring_out = float(max(self.ring_in + 0.02, ring_out))
        self.dch_min = float(dch_min)
        self.max_count = max(1, int(max_count))
        self.nms_ratio = float(nms_ratio)
        # bands=None 表示「没标定」：hue_lut 保持 None，classify_disk 走
        # 老的 if 链，行为与本文件历史版本逐字节等价（部署回滚安全）。
        self.hue_bands = ([[int(c), float(lo), float(hi)]
                           for c, lo, hi in hue_bands] if hue_bands else None)
        self.hue_lut = build_hue_lut(self.hue_bands) if self.hue_bands else None

    def as_dict(self):
        # ★ 跳过 hue_lut：它是 np.ndarray[180]，进不了 JSON，而且内容与
        #   hue_bands 完全等价（界面上看区间就够）。别的字段都是标量。
        out = {k: getattr(self, k) for k in self.__slots__ if k != 'hue_lut'}
        return out

    def __repr__(self):
        return ('<DiskCfg scale=%.2f p2=%.0f r=[%.0f,%.0f] frac=%.2f '
                'chroma=[%.0f,%.0f] S_blue>=%.0f dch>=%.0f>'
                % (self.scale, self.param2, self.min_r, self.max_r,
                   self.disc_frac, self.chroma_min, self.chroma_black_max,
                   self.sat_blue_min, self.dch_min))


class DiskHit:
    """一个通过闸门的圆盘候选。圆心/半径/统计量都在**原始像素**量纲。

    ★ radius 是**外缘半径**（Hough 检出的那个圆，即物料顶面轮廓），
    `disc_radius` 才是内部采样盘半径（= radius × disc_frac）。
    两者语义必须分清：物理尺寸/像素面积用 radius，颜色统计用 disc_radius。
    """

    __slots__ = ('color_id', 'center_x', 'center_y', 'radius', 'disc_radius',
                 'chroma', 'hue', 'hstd', 'sat', 'val', 'cvs', 'cvv',
                 'margin', 'score',
                 # 亚像素质心细化前的 Hough 原始圆心（调试/对比用）
                 'raw_x', 'raw_y',
                 # 下面几个由上层（vision_node）补：检测层只回答「这一帧看到什么」，
                 # 跨帧确认/方位角/抓取区都是消费方的语义。
                 'angle_deg', 'slot', 'stable', 'stable_frames', 'age_s')

    def __init__(self, color_id, center_x, center_y, radius, st):
        self.color_id = int(color_id)
        self.center_x = float(center_x)
        self.center_y = float(center_y)
        self.raw_x = float(center_x)
        self.raw_y = float(center_y)
        self.radius = float(radius)
        self.disc_radius = float(st.get('r_disc', radius))
        self.chroma = st['chroma']
        self.hue = st['hue']
        self.hstd = st['hstd']
        self.sat = st['sat']
        self.val = st['val']
        self.cvs = st['cvs']
        self.cvv = st['cvv']
        self.margin = float(st['margin'])
        self.score = float(st['score'])
        self.angle_deg = 0.0
        self.slot = ''
        self.stable = False
        self.stable_frames = 1
        self.age_s = 0.0

    @property
    def color_name(self):
        return COLOR_NAMES.get(self.color_id, '未知')

    @property
    def color_slug(self):
        return COLOR_SLUGS.get(self.color_id, 'unknown')

    @property
    def area_px(self):
        return math.pi * self.radius * self.radius

    @property
    def bbox(self):
        d = 2.0 * self.radius
        return (self.center_x - self.radius, self.center_y - self.radius, d, d)

    def as_dict(self):
        return {'color_id': self.color_id, 'color': self.color_slug,
                'cx': round(self.center_x, 1), 'cy': round(self.center_y, 1),
                'r': round(self.radius, 1),
                'chroma': round(self.chroma, 1),
                'hue': round(self.hue, 1), 'hstd': round(self.hstd, 1),
                'margin': round(self.margin, 3), 'score': round(self.score, 3)}

    def __repr__(self):
        return ('<DiskHit %s(%.0f,%.0f) r=%.0f ch=%.0f h=%.0f m=%.2f>'
                % (self.color_slug, self.center_x, self.center_y, self.radius,
                   self.chroma, self.hue, self.margin))


# ════════════════════════════════════════════════════════════════════
# 圆盘统计
# ════════════════════════════════════════════════════════════════════
def _disk_mask(r):
    """半径 r 的圆盘掩膜 (2r+1)²，带缓存。"""
    r = int(round(r))
    if r < 3:
        return None
    m = _DISK_CACHE.get(r)
    if m is not None:
        return m
    m = np.zeros((2 * r + 1, 2 * r + 1), np.uint8)
    cv2.circle(m, (r, r), r, 255, -1)
    if len(_DISK_CACHE) >= _DISK_CACHE_MAX:      # 半径种类爆炸时整体重建
        _DISK_CACHE.clear()
    _DISK_CACHE[r] = m
    return m


def disk_stats(hsv, cx, cy, r, *, min_visible=DEF_MIN_VISIBLE):
    """以 (cx,cy) 为心、r 为半径统计 HSV，返回 dict；样本不足返回 None。

    ★ 贴边不丢弃：超出画面的部分直接裁掉，只要求可见面积 ≥ min_visible。
      旧实验版遇到出界就 return None，导致贴着画面下边缘的红物料永远检不
      出（实测圆心 y=670、半径 56、画面高 720 → 越界 6px 就被弃）。比赛
      现场物料贴边很常见，这个丢法会直接丢分。
    """
    h, w = hsv.shape[:2]
    rr = int(round(r))
    mask = _disk_mask(rr)
    if mask is None:
        return None
    x0, y0 = int(round(cx)) - rr, int(round(cy)) - rr
    # 与画面求交
    vx0, vy0 = max(0, x0), max(0, y0)
    vx1, vy1 = min(w, x0 + 2 * rr + 1), min(h, y0 + 2 * rr + 1)
    if vx1 - vx0 < 5 or vy1 - vy0 < 5:
        return None
    mk = mask[vy0 - y0:vy1 - y0, vx0 - x0:vx1 - x0]
    sel = mk > 0
    n_sel = int(np.count_nonzero(sel))
    full = int(np.count_nonzero(mask))
    if full <= 0 or n_sel < full * min_visible:
        return None

    roi = hsv[vy0:vy1, vx0:vx1]
    # meanStdDev 走 C，比 numpy 对掩膜像素均值快一个量级
    mean, std = cv2.meanStdDev(roi, mask=mk)
    sat = float(mean[1][0])
    val = float(mean[2][0])
    s_std = float(std[1][0])
    v_std = float(std[2][0])

    # 色相圆均值：倍角 + 查表。红色在 0/179 之间环绕，朴素平均会得到 90。
    hsel = roi[:, :, 0][sel]
    cs = float(np.mean(_LUT_COS[hsel]))
    sn = float(np.mean(_LUT_SIN[hsel]))
    d = None                                      # 色相偏差数组，退化时保持 None
    if abs(cs) < 1e-9 and abs(sn) < 1e-9:
        hue, hstd = 0.0, 90.0
    else:
        # ang 是「相位」：H 的 0..179 被映射到 0..2π（倍角），所以折回 0..180
        # 要乘的是 90/π 而不是 degrees()（后者差 2 倍，实测踩过：黄 25 被算
        # 成 100，整张图的色相全部 ×4，任何颜色都判不出来）。
        ang = math.atan2(sn, cs)                  # [-π, π)
        hue = (ang * (90.0 / math.pi)) % 180.0
        # 偏差 RMS：把每个像素的色相相对均值的差折回 (-90, 90]
        d = (np.degrees(np.arctan2(_LUT_SIN[hsel] * cs - _LUT_COS[hsel] * sn,
                                   _LUT_COS[hsel] * cs + _LUT_SIN[hsel] * sn))
             * 0.5)
        hstd = float(np.sqrt(np.mean(d * d)))
    if hue > 150.0:                                # 红色落在 165..180
        hue -= 180.0                               # 统一到 (-30, 150] 便于判

    chroma = sat * val / 255.0
    # 「与均值一致」的两个占比（作为颜色可信度，替代旧路线的「纯度」）：
    #   agree_h    —— 色相落在均值 ±15° 内的像素占比，彩色物料应接近 1；
    #   agree_low  —— 色度低于 black_max 的像素占比，黑色物料靠这个。
    # 单次布尔运算，实测 <0.05ms。
    if d is not None:
        dh = np.abs(d)
        agree_h = float(np.count_nonzero(dh <= 15.0)) / max(1, n_sel)
    else:
        agree_h = 0.0                             # 色相完全发散 = 不具备颜色一致性
    s_sel = roi[:, :, 1][sel].astype(np.float32)
    v_sel = roi[:, :, 2][sel]
    agree_low = float(np.count_nonzero(
        s_sel * v_sel.astype(np.float32) / 255.0 < 45.0)) / max(1, n_sel)
    v_bright_frac = float(np.count_nonzero(v_sel >= 135)) / max(1, n_sel)
    return {'chroma': chroma, 'hue': hue, 'hstd': hstd,
            'sat': sat, 'val': val,
            'cvs': s_std / max(1.0, sat),
            'cvv': v_std / max(1.0, val),
            'v_bright_frac': v_bright_frac,
            'agree_h': agree_h, 'agree_low': agree_low,
            'n_px': n_sel, 'visible': n_sel / float(full)}


def _ring_mask(r0, r1):
    """半径 r0..r1 的环带掩膜 (2*r1+1)²，带缓存（同 _disk_mask 的思路）。

    用 cv2.circle 画「外实心减内实心」而不是 np.mgrid+hypot：后者每个候选
    都要生成整块 ROI 的坐标网格，实测 4.4ms/候选，是整个 scan 里最大的
    单项开销；掩膜缓存后降到 ~0.3ms/候选。
    """
    r0 = int(round(r0))
    r1 = int(round(r1))
    if r1 <= r0 or r0 < 1:
        return None
    key = (r0, r1)
    m = _RING_CACHE.get(key)
    if m is not None:
        return m
    n = 2 * r1 + 1
    m = np.zeros((n, n), np.uint8)
    cv2.circle(m, (r1, r1), r1, 255, -1)
    cv2.circle(m, (r1, r1), r0, 0, -1)
    if len(_RING_CACHE) >= _DISK_CACHE_MAX:
        _RING_CACHE.clear()
    _RING_CACHE[key] = m
    return m


def ring_stats(hsv, cx, cy, r0, r1, *, bright_v_min=90.0):
    """环形 r0..r1 的色度/亮度中位（与画面求交）。样本不足返回 None。

    用途：**圆内外对比**。物料是立在工作台上的实体，圆外一圈一定是
    台面/邻接物料，色度与圆内顶面不同；而木板纹理、金属反光这类误检
    目标，圆内外本来就是一体的同一块表面，色度几乎相同。
    ★ 中位而非均值：环带里常混进线缆/纸边/阴影的少数高饱和度像素，
      均值会被它们拉高，中位不会（实测环带 max 与 p95 差距很大）。
    ★ 在**缩略图**上算即可：实测与全分辨率的 dch 差中位 -0.06、max|d|=0.96，
      而判据余量有 6.9（真物料最小 20.7 / 误检最大 13.8），绰绰有余。
    """
    h, w = hsv.shape[:2]
    R = int(round(r1))
    mask = _ring_mask(r0, r1)
    if mask is None:
        return None
    x0, y0 = int(round(cx)) - R, int(round(cy)) - R
    vx0, vy0 = max(0, x0), max(0, y0)
    vx1, vy1 = min(w, x0 + 2 * R + 1), min(h, y0 + 2 * R + 1)
    if vx1 - vx0 < 6 or vy1 - vy0 < 6:
        return None
    mk = mask[vy0 - y0:vy1 - y0, vx0 - x0:vx1 - x0]
    sel = mk > 0
    n = int(np.count_nonzero(sel))
    if n < 40:                                    # 环带太小 = 统计不可靠
        return None
    roi = hsv[vy0:vy1, vx0:vx1]
    s = roi[:, :, 1][sel].astype(np.float32)
    v = roi[:, :, 2][sel].astype(np.float32)
    return {'chroma': float(np.median(s * v / 255.0)),
            'sat': float(np.median(s)), 'val': float(np.median(v)),
            'val_p25': float(np.percentile(v, 25)),
            'bright_frac': float(np.mean(v >= float(bright_v_min))),
            'n_px': n}


def _dark_ring_frac(hsv, cx_s, cy_s, rs, vmax):
    """盘外 1.00~1.20R 一圈里 V < vmax 的像素占比（缩略图坐标入参）。

    这是「金属顶面朝上的黑料」的签名：盘内是机加工亮面（V≈135），但顶上
    那圈黑身就在盘外，实测占比 0.34~0.48；托盘金属件 / 杯身轮廓圆只有
    0.11~0.14，所以用它当黑料的第二判据。
    """
    r0 = float(max(2.0, rs))
    r1 = r0 * 1.20
    hh, ww = hsv.shape[:2]
    x0 = max(0, int(math.floor(cx_s - r1)))
    x1 = min(ww, int(math.ceil(cx_s + r1)) + 1)
    y0 = max(0, int(math.floor(cy_s - r1)))
    y1 = min(hh, int(math.ceil(cy_s + r1)) + 1)
    if x1 - x0 < 6 or y1 - y0 < 6:
        return 0.0
    yy, xx = np.mgrid[y0:y1, x0:x1]
    dd = np.hypot(xx - float(cx_s), yy - float(cy_s))
    m = (dd >= r0) & (dd <= r1)
    if not m.any():
        return 0.0
    v = hsv[y0:y1, x0:x1, 2]
    return float((v[m] < float(vmax)).mean())


# ════════════════════════════════════════════════════════════════════
# 判定（纯函数）
# ════════════════════════════════════════════════════════════════════
def gate_disk(st, cfg):
    """闸门：返回拒绝原因字符串，空串表示通过。"""
    ch, v = st['chroma'], st['val']
    # ★ 黑料必须能过色度闸门：它的 chroma 只有 6.5，却是一件真物料。
    #   放行条件是「暗 + 低色度」——只放暗的，亮台面（V≈200）照样被挡。
    dark = (ch < cfg.chroma_black_max) and (v < cfg.black_val_max)
    if ch < cfg.chroma_min and not dark:
        if ch < cfg.chroma_black_max:
            # 消色差但不够暗：这是「黑料候选」，只是 V 没压过上限。
            # 报原因时说清楚是哪一维不够，否则现场以为是色度问题去动错滑条。
            return 'val>=%.0f' % cfg.black_val_max
        return 'chroma<%.0f' % cfg.chroma_min
    # ★ 暗面（已判为黑料候选）不走 cvs/cvv 纹理闸门：黑料是黑色阳极化
    #   + 机加工纹，chroma 方差天然大（实测黑面 V55/S10/ch2 却被
    #   s_spread 拒掉）。彩色料的 chroma 都 > chroma_min，进不了 dark
    #   分支；影子由后面的 dval（环外比盘面亮多少）和 NMS 兜住。
    if dark and st['cvv'] > cfg.dark_cvv_max:
        return 'dark_v_spread'
    if dark and st.get('v_bright_frac', 0.0) > cfg.dark_bright_frac_max:
        return 'dark_mixed'
    if not dark and st['cvs'] > cfg.cvs_max:
        return 's_spread'
    if not dark and st['cvv'] > cfg.cvv_max:
        return 'v_spread'
    if ch >= cfg.chroma_min and st['hstd'] > cfg.hstd_max:
        return 'hue_spread'
    return ''


def classify_disk(st, cfg):
    """返回 (color_id, slug, margin)。color_id=0 表示定不出色。

    margin 的语义是「离判定边界有多远」，0..1，越大越可信：
      · 黑：色度越低越可信（1 - chroma/chroma_black_max）；
      · 彩色：色相越集中越可信（1 - hstd/hstd_max）。
    上层用它做 `min_color_margin` 过滤与排序，而不是复用旧路线的
    「逐像素纯度」—— 新路线没有掩膜，纯度这个量不再存在。

    ★ 两条判色路径：
      · `cfg.hue_lut` 非空（板端做过颜色标定）→ 色相查表，O(1)，
        区间完全由标定结果决定；
      · 为空（没标定过）→ 老的 if 链，区间是 color_calib.DEFAULT_HUE_BANDS，
        与历史版本逐字节等价。走哪条由 DiskCfg 构造时决定，运行时不变。
    """
    ch = st['chroma']
    hue, hstd = st['hue'], st['hstd']
    if hue > 150.0:                      # 防御性解卷绕：调用方直接喂 165..180
        hue -= 180.0                     # 也能判对（disk_stats 已做过一次）
    if ch < cfg.chroma_min:
        # ★ 黑料分支：色度低到过不了 chroma_min，但「暗」说明它可能是黑料。
        #   白/灰台面色度也低，靠 V 分开（实测黑料 V=35.6，台面 V=201）。
        if ch < cfg.chroma_black_max and st['val'] < cfg.black_val_max:
            return 5, 'black', float(np.clip(
                1.0 - ch / max(cfg.chroma_black_max, 1e-6), 0.0, 1.0))
        return COLOR_UNKNOWN, 'bg', 0.0
    if ch < cfg.chroma_black_max:
        return 5, 'black', float(np.clip(1.0 - ch / cfg.chroma_black_max,
                                       0.0, 1.0))
    m = float(np.clip(1.0 - hstd / cfg.hstd_max, 0.0, 1.0)) if cfg.hstd_max > 0 else 1.0

    lut = cfg.hue_lut
    if lut is not None:
        # 查表：hue 已解卷绕到 (-30, 150]，取模落回 0..179（180° ≡ 0°）。
        cid = int(lut[int(round(hue)) % 180])
        if cid == 3:
            # 青段：色相上蓝与浅蓝分不开（实测 105 vs 99），只能用饱和度分。
            # 用 S 而不用 chroma：S 是归一化量，对曝光/增益不敏感；chroma
            # 会跟着整体变暗一起塌（实测同一颗蓝 chroma 127 → 70.8）。
            if st['sat'] >= cfg.sat_blue_min:
                return 3, 'blue', m
            return 6, 'light_blue', m
        if cid:
            return cid, COLOR_SLUGS[cid], m
        return COLOR_UNKNOWN, 'nohue', 0.0

    # ── 未标定：老 if 链（等价于 hue_lut = build_hue_lut(DEFAULT_HUE_BANDS)）──
    if HUE_RED[0] <= hue <= HUE_RED[1]:
        return 1, 'red', m
    if HUE_YELLOW[0] <= hue <= HUE_YELLOW[1]:
        return 2, 'yellow', m
    if HUE_GREEN[0] <= hue <= HUE_GREEN[1]:
        return 4, 'green', m
    if HUE_CYAN[0] <= hue <= HUE_CYAN[1]:
        # 蓝 vs 浅蓝看**饱和度**：蓝 S≈186、浅蓝 S≈73（实测各 16/1 帧样本
        # 完全分离）；不用 chroma，因为它随曝光漂移（同一颗蓝在暗帧只 70.8）。
        if st['sat'] >= cfg.sat_blue_min:
            return 3, 'blue', m
        return 6, 'light_blue', m
    return COLOR_UNKNOWN, 'nohue', 0.0


# ════════════════════════════════════════════════════════════════════
# 逐像素色号图（只给可视化 / 标定诊断，**不参与检测判定**）
# ════════════════════════════════════════════════════════════════════
def label_map(bgr, cfg):
    """逐像素色号图：0=无/背景，1..6=色号。**与 classify_disk 同源**。

    ★ 这不是检测路径。检测是「Hough 定圆 → 圆盘取中位数 → classify_disk」；
      本函数把**同一套判色规则**（chroma 下限、消色差黑带、色相 LUT 或老
      if 链、蓝/浅蓝按 S 分）下沉到每个像素，只为了让调参页的「压暗预览」
      能让人眼看到阈值把画面切成了什么样 —— 漏选看物料顶面是否整片亮，
      串色看背景是否也亮。

    ★ 两者**允许在边缘/反光处不一致**：圆盘结论是先把盘内像素取中位数再
      判，逐像素图没有「中位数」这一步。所以预览页会把每个圆盘的判定结果
      叠在图上对照 —— 不能只凭像素图下结论。

    返回 uint8 的 (H, W) 标签图。bgr 必须是 BGR 三通道。
    """
    if bgr is None or bgr.ndim != 3 or bgr.shape[2] != 3:
        raise ValueError('bgr 必须是 BGR 三通道图像')
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    hue_raw = hsv[:, :, 0].astype(np.int32)
    s = hsv[:, :, 1].astype(np.float32)
    v = hsv[:, :, 2].astype(np.float32)
    chroma = s * v / 255.0

    labels = np.zeros(hue_raw.shape, dtype=np.uint8)
    # ① 黑：色度低 **且** 暗（与 classify_disk 同源）。
    #   黑与白/灰台面的色度都≈0，只有 V 能把它们分开 —— 所以这一条不能用
    #   「chroma >= chroma_min」当门槛，否则黑料在预览图里也永远是背景色。
    black = (chroma < cfg.chroma_black_max) & (v < cfg.black_val_max)
    labels[black] = 5
    valid = (chroma >= cfg.chroma_min) & ~black
    colored = valid

    # ② 色相：与 classify_disk 同款解卷绕（>150° 拉到负半轴）
    hue = np.where(hue_raw > 150, hue_raw - 180, hue_raw)
    if cfg.hue_lut is not None:
        cid = cfg.hue_lut[hue % 180].astype(np.uint8)
    else:
        cid = np.zeros(hue.shape, dtype=np.uint8)
        for cid_value, band in ((1, HUE_RED), (2, HUE_YELLOW), (4, HUE_GREEN)):
            m = (cid == 0) & (hue >= band[0]) & (hue <= band[1])
            cid[m] = cid_value
        m = (cid == 0) & (hue >= HUE_CYAN[0]) & (hue <= HUE_CYAN[1])
        cid[m] = 3

    # ③ 蓝 / 浅蓝按饱和度分（同 classify_disk）
    cyan = colored & (cid == 3)
    labels[cyan & (s >= cfg.sat_blue_min)] = 3
    labels[cyan & (s < cfg.sat_blue_min)] = 6
    rest = colored & (cid > 0) & ~cyan
    labels[rest] = cid[rest]
    return labels


# ════════════════════════════════════════════════════════════════════
# 候选生成 + 主入口
# ════════════════════════════════════════════════════════════════════
def _hough_one(chan, cfg, sc, res_scale=1.0):
    """单通道跑一次 HoughCircles，返回**缩略图坐标**的 (cx, cy, r)。"""
    blur = cv2.GaussianBlur(chan, (7, 7), 1.5)
    circles = cv2.HoughCircles(
        blur, cv2.HOUGH_GRADIENT, dp=cfg.dp,
        minDist=max(8, int(40 * res_scale * sc)),
        param1=cfg.param1, param2=cfg.param2,
        minRadius=max(4, int(cfg.min_r * res_scale * sc)),
        maxRadius=max(5, int(cfg.max_r * res_scale * sc)))
    if circles is None:
        return []
    return [(float(x), float(y), float(r))
            for x, y, r in np.round(circles[0]).astype(np.float32)]


def _dedup_raw(cands, ratio=0.72):
    """缩略图坐标下的候选去重（同一圆被两个通道各检出一面）。

    ★ 2026-10-18 第三轮：**半径也要接近才算重复**。同一件料常被检出两个解
      ——「顶面圆」和「整块轮廓圆」，中心差 30~70px、半径差 10%~20%。
      旧判据只按中心距离合并，两解必然被判成重复 ⇒ 每帧只剩一个，留下哪个
      由通道顺序/投票决定 ⇒ 帧间来回切、发布值跳 45~55px。
      改成「半径差 < 10% 才算同一个圆」，两解都能活到后面的评分/NMS：
      顶面圆的盘内统计均匀（绿料实测 cvs 0.05、hstd 1.2、margin 0.95），
      轮廓圆把侧壁并进来（cvs 0.11、hstd 4.2、margin 0.83），score 自然
      由顶面圆胜出且**每帧都胜出**。
    """
    kept = []
    for c in cands:
        cx, cy, r = c
        dup = False
        for k in kept:
            if (math.hypot(cx - k[0], cy - k[1]) < ratio * (r + k[2])
                    and abs(r - k[2]) < 0.10 * max(r, k[2])):
                dup = True
                break
        if not dup:
            kept.append(c)
    return kept


def hough_candidates(gray, cfg, shape, sat=None):
    """HoughCircles 候选，返回**原始像素坐标**的 (cx, cy, r)。

    ★ 双通道：只跑灰度会漏掉「亮度接近台面」的物料 —— 实测黄料顶面
      V≈235 vs 浅木台面 V≈195，灰度对比极弱，10 帧里有 2 帧
      HoughCircles(param2=22) 直接找不到它；而 **S 通道上它 S≈84
      远高于台面 S≈22**，同一参数下稳定命中。两通道结果取并集，
      后续的圆盘统计闸门（chroma/hstd/dch）会把多余候选滤掉：
      实测并集后 TP 不减、FP 仍为 0。
    sat 为 None 时退回单通道灰度（对老调用方兼容）。
    """
    sc = cfg.scale
    orig_w = float(gray.shape[1]) / max(sc, 1e-3)
    res_scale = max(0.5, orig_w / 1280.0)
    cands = _hough_one(gray, cfg, sc, res_scale=res_scale)
    if sat is not None and cfg.use_sat_channel:
        cands += _hough_one(sat, cfg, sc, res_scale=res_scale)
        cands = _dedup_raw(cands)
    inv = 1.0 / sc
    return [(cx * inv, cy * inv, r * inv) for cx, cy, r in cands]


def _nms(hits, ratio):
    """按 score 降序做「圆重叠」抑制。不分颜色：同一个圆换个半径被检出两次
    时，两次的圆盘统计必然相同（统计是确定性的），所以去重不会丢颜色信息。
    """
    kept = []
    for h in sorted(hits, key=lambda z: -z.score):
        dup = False
        for k in kept:
            if math.hypot(h.center_x - k.center_x,
                          h.center_y - k.center_y) < ratio * (h.radius + k.radius):
                dup = True
                break
        if not dup:
            kept.append(h)
    return kept


# ════════════════════════════════════════════════════════════════════
# 圆心规范化（关键修复：同一件料被霍夫解成两个圆）
# ════════════════════════════════════════════════════════════════════
def _hue_band_of(cfg, cid):
    """取该颜色在标定表里的色相区间 (lo, hi)（原始 H 量纲，可能跨 0/180）。"""
    bands = cfg.hue_bands
    if not bands:
        return None
    want = int(cid)
    if want == 6:                       # 浅蓝与蓝共用青色相带，靠 sat 分
        want = 3
    for item in bands:
        if int(item[0]) == want:
            return (float(item[1]), float(item[2]))
    return None


def canonical_disk(hsv, sc, cx, cy, r, cid, cfg, chroma_hint):
    """把霍夫给的圆收敛到「物料顶面圆盘」的圆心与半径（最大内切圆法）。

    ★ 为什么必须做（板端实测，单件绿料）：霍夫在两个解之间来回切 ——
      顶面圆 (765,375) r≈93 与整块轮廓圆 (720,390) r≈101，中心差 48px、
      两解**从不共存**（每帧只出一个），发布圆心于是每隔 4~5 帧整段跳
      45~55px（std(x)=8.03）。两解落在同一块顶面上，只要把圆心收敛到
      「顶面」本身，圆心就唯一、且被几千像素平均掉 ⇒ 亚像素稳定。

    ★ 2026-10-18 第三轮：**连通域质心不可靠**。同色杯身/侧壁和顶面连成一片时
      质心会被条带拽偏（实测 6 件料：黄料左偏 58px、红料偏 23px、绿料偏 17px），
      而顶面阴影/纹理暗区被阈值切掉后又会变成月牙（蓝料质心顶高 30px、半径缩 24%）。
      改成**距离变换的最大内切圆**：杯身是条带、阴影是缺口，都撑不出比顶面更大的
      内切圆 ⇒ 峰值必然落在顶面中心。同帧实测（原图像素）：
      红 (456,324) r83、蓝 (472,610) r83、绿 (742,332) r86、浅蓝 (1052,670) r89、
      黄 (1036,369) r86 —— 与人工核对的顶面圆圈全部吻合（误差 <8px）；
      而连通域质心是 (474,343)r102 / (479,610)r89 / (725,353)r105 /
      (1026,652)r96 / (1000,379)r111。

    为什么用色度切顶面：绿料顶面 chroma≈61、同色侧壁 40~48、台面 6~16；
    顶面与侧壁亮度只差 5~15（V 193 vs 170~186），切不开。

    阈值取 k=0.55×盘内中位色度：0.85 会把阴影/纹理暗区切掉（蓝料被切成月牙、
    内切圆偏上 29px），0.45 又会把同色杯身整片并进来（黄料左移 30px）。

    黑料（cid=5）不适用：没有可靠色度，掩膜会把投影阴影一起吞进来，返回 None。

    参数：hsv 是缩略图 HSV（必须与 scan() 内同一张），cx/cy/r 是**原始像素**，
    chroma_hint 是该候选盘内的平均色度（st['chroma']）。
    返回 (x, y, r_eq)（原始像素）；不可靠时返回 None，调用方保留霍夫原值。
    """
    band = _hue_band_of(cfg, cid)
    if band is None:
        return None
    rs = float(r) * sc
    if rs < 4.0:
        return None
    hh, ww = hsv.shape[:2]
    csx, csy = float(cx) * sc, float(cy) * sc
    lo, hi = band
    if lo < 0.0:
        lo += 180.0
    if hi < 0.0:
        hi += 180.0
    hint = max(float(chroma_hint), 0.0)

    def _roi(half):
        """裁 ROI，返回 (x0, y0, 色相带掩膜, 色度图)（缩略图坐标）。"""
        half = int(max(4, half))
        x0 = max(0, int(math.floor(csx)) - half)
        x1 = min(ww, int(math.floor(csx)) + half + 1)
        y0 = max(0, int(math.floor(csy)) - half)
        y1 = min(hh, int(math.floor(csy)) + half + 1)
        if x1 - x0 < 8 or y1 - y0 < 8:
            return None
        roi = hsv[y0:y1, x0:x1]
        hue = roi[:, :, 0]
        ch = (roi[:, :, 1].astype(np.float32)
              * roi[:, :, 2].astype(np.float32) / 255.0)
        if lo <= hi:
            bm = (hue >= lo) & (hue <= hi)
        else:                            # 红：跨 0/180
            bm = (hue >= lo) | (hue <= hi)
        return (x0, y0, bm, ch)

    def _peak(thr_now):
        """掩膜上取最大内切圆 → (x, y, 内切半径(原始像素))。"""
        rv = _roi(int(math.ceil(rs * 1.55)) + 2)
        if rv is None:
            return None
        x0, y0, bm, ch = rv
        m = (bm & (ch >= thr_now)).astype(np.uint8)
        if int(m.sum()) < 50:
            return None
        # 纹理/高光造成的细缝先补上，否则内切圆会被一条细缝腰斩
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        dt = cv2.distanceTransform(m, cv2.DIST_L2, 5)
        dmax = float(dt.max())
        if dmax < 1.5:
            return None
        near = dt >= max(dmax - 0.75, 0.0)      # 近峰平台取质心 ⇒ 亚像素
        ny, nx = np.nonzero(near)
        if nx.size == 0:
            return None
        return ((float(nx.mean()) + x0) / sc,
                (float(ny.mean()) + y0) / sc,
                dmax / sc)

    got = _peak(max(0.55 * hint, 12.0))
    if got is None and hint > 20.0:             # 掩膜太碎：放宽一次
        got = _peak(max(0.45 * hint, 12.0))
    if got is None:
        return None
    x_c, y_c, r_eq = got
    # ★ 收紧的「只做微调」闸门（2026-10-18 第三轮，6 件料斜视场景实测）：
    #   斜视角下杯身/底沿和顶面同色，掩膜连成一片，最大内切圆会被杯身拉走
    #   （绿料实测偏 56px、黄料偏 150px）。这种时候宁可退回霍夫值，也不要把
    #   圆心挪到错的地方；只有当规范化结果和霍夫圆「本来就很接近」时才采纳，
    #   此时它起的是亚像素精修作用（顶视场景实测抖动 0.1px）。
    # ★ 2026-10-18 第六轮：闸门从 0.85~1.15 / 偏移 0.30r 收紧到 0.90~1.10 /
    #   0.16r。侧躺摆法下杯身与端盖同色且连成一片，内切圆会被车身拉走；旧闸门
    #   容许 30% 偏移，于是「有时采纳、有时退回霍夫」，发布值在两者之间来回跳
    #   （黄料实测 y std 11px、max step 28.9px）。收紧后斜视场景基本都会退回霍夫
    #   值（稳定但粗），顶视/端盖正对镜头时仍能起亚像素精修作用（实测偏移 1~3px）。
    if r_eq < 0.95 * float(r) or r_eq > 1.05 * float(r):
        return None                        # 半径对不上 ⇒ 掩膜不是这块顶面
    if math.hypot(x_c - float(cx), y_c - float(cy)) > 0.06 * float(r):
        return None                        # 圆心偏离霍夫圆太多 ⇒ 不可信
    return (x_c, y_c, r_eq)


# ════════════════════════════════════════════════════════════════════
# 亚像素圆心细化
# ════════════════════════════════════════════════════════════════════
def refine_center(bgr, cx, cy, r, cid, cfg):
    """用圆盘内「该颜色」像素的加权质心，把 Hough 圆心修到亚像素。

    为什么值得做：HoughCircles 的圆心被累加器钉在像素格上，实测同一静态场景
    相邻帧位移 p50≈5px、p95≈11px；而物料顶面是一整块纯色圆，几千个像素取
    质心后对噪声平均，抖动只剩 0.1~0.3px。

    返回 (x, y)；掩膜不可靠（面积太小 / 偏移过大）时返回 None，调用方保留
    Hough 原值 —— 宁可不动，也不要拿一个被反光、遮挡带偏的质心。
    """
    h, w = bgr.shape[:2]
    rr = float(r)
    if rr < 4.0:
        return None
    mx = rr * 1.05
    x0 = int(max(0, math.floor(cx - mx)))
    x1 = int(min(w, math.ceil(cx + mx) + 1))
    y0 = int(max(0, math.floor(cy - mx)))
    y1 = int(min(h, math.ceil(cy + mx) + 1))
    if x1 - x0 < 8 or y1 - y0 < 8:
        return None
    crop = bgr[y0:y1, x0:x1]
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    ss = hsv[:, :, 1].astype(np.float32)
    vv = hsv[:, :, 2].astype(np.float32)
    chroma = ss * vv / 255.0
    yy, xx = np.mgrid[0:crop.shape[0], 0:crop.shape[1]]
    gx = xx + x0 - float(cx)
    gy = yy + y0 - float(cy)
    # 只用顶面内部：外缘半径 0.72 倍以内，避开侧壁阴影与边缘抗锯齿
    disk = (gx * gx + gy * gy) <= (rr * 0.72) ** 2
    if cid == 5:                    # 黑料没有可靠色相，靠「色度低」选面
        mask = disk & (chroma <= cfg.chroma_black_max)
        weight = mask.astype(np.float32)
    else:
        if cfg.hue_bands:
            band_map = {int(c): (float(lo), float(hi))
                        for c, lo, hi in cfg.hue_bands}
        else:
            band_map = {1: HUE_RED, 2: HUE_YELLOW, 4: HUE_GREEN,
                        3: HUE_CYAN, 6: HUE_CYAN}
        band = band_map.get(int(cid))
        if band is None:
            return None
        lo, hi = band
        mid = (lo + hi) * 0.5
        hh = hsv[:, :, 0].astype(np.float32)
        # 色相是 180° 环形量：先折到「离区间中心最近」的那一支再判区间
        dh = (hh - mid + 90.0) % 180.0 - 90.0
        mask = disk & (np.abs(dh) <= (hi - lo) * 0.5) \
            & (chroma >= cfg.chroma_min)
        if cid in (3, 6):           # 蓝/浅蓝共用色带，再用饱和度分
            mask &= (ss >= cfg.sat_blue_min) if cid == 3 \
                else (ss < cfg.sat_blue_min)
        weight = np.where(mask, chroma, 0.0).astype(np.float32)
    if float(np.count_nonzero(mask)) < 0.25 * math.pi * (rr * 0.72) ** 2:
        return None                 # 这块面上属于该颜色的像素太少：别信
    total = float(weight.sum())
    if total <= 1e-6:
        return None
    nx = float((weight * xx).sum()) / total + x0
    ny = float((weight * yy).sum()) / total + y0
    if math.hypot(nx - cx, ny - cy) > 0.30 * rr:
        return None                 # 偏太多：多半混进了旁边的同色物体
    return nx, ny


def _odd_kernel(v):
    n = max(3, int(round(v)))
    return n if n % 2 == 1 else n + 1


def _cap_from_silhouette(contour, shape, origin):
    p = contour.reshape(-1, 2).astype(float)
    m = cv2.moments(contour)
    if m['m00'] <= 0:
        return None
    center = np.array([m['m10'], m['m01']]) / m['m00']
    d = center - origin
    if np.linalg.norm(d) < 1:
        return None
    d /= np.linalg.norm(d)
    across = np.array([-d[1], d[0]])
    u, v = (p-center) @ d, (p-center) @ across
    half_width = (v.max()-v.min()) / 2
    edge = u.max()
    if not 18 <= half_width <= 90 or np.ptp(u) < 2.18 * half_width:
        return None
    keep = u >= edge-0.83*half_width
    arc = p[keep]
    if len(arc) < 15 or np.ptp(v[keep]) < 1.55 * half_width:
        return None
    if np.any(arc.min(axis=0) <= 1) or np.any(arc.max(axis=0) >= np.array(shape[::-1])-2):
        return None
    # Radial arc points do not include the body. Constrain the circle size with
    # the transverse silhouette width to avoid a large circle on a short edge.
    local = np.column_stack((u[keep]-edge, v[keep])) / half_width
    a = np.column_stack((2*local, np.ones(len(local))))
    pfit, *_ = np.linalg.lstsq(a, (local**2).sum(axis=1), rcond=None)
    radial, transverse, offset = pfit
    r2 = radial*radial + transverse*transverse + offset
    if r2 <= 0 or not 0.67 <= math.sqrt(r2) <= 1.25 or not -1.25 <= radial <= -0.62:
        return None
    rr = math.sqrt(r2)
    err = np.linalg.norm(local-pfit[:2], axis=1)-rr
    if np.sqrt(np.mean(err*err)) > 0.065:
        return None
    xy = center + (edge+radial*half_width)*d + transverse*half_width*across
    if (np.any(xy - rr*half_width < 1)
            or np.any(xy + rr*half_width >= np.array(shape[::-1])-2)):
        return None
    return [*map(float, xy), float(rr*half_width)]


def _bright_top_face(hsv, cnt, mask, area):
    """Refine a complete colored cylinder when its top is brighter than its side.

    Leave clipped, dark, uniform and ambiguous shapes on the existing contour path.
    The returned radius is only used here to check the fitted geometry; keep the
    existing published radius/area semantics for consumers of MaterialDetection.
    """
    x, y, w, h = cv2.boundingRect(cnt)
    if x < 1 or y < 1 or x + w >= mask.shape[1] or y + h >= mask.shape[0]:
        return None
    roi = mask[y:y+h, x:x+w]
    value = hsv[y:y+h, x:x+w, 2].copy()
    region = np.zeros((h, w), dtype=np.uint8)
    cv2.drawContours(region, [cnt - np.array([x, y], dtype=cnt.dtype)],
                     -1, 255, cv2.FILLED)
    roi = cv2.bitwise_and(roi, region)
    # Ignore the 1 px transition into the background when finding the two tones.
    core = cv2.erode(roi, None)
    hist = cv2.calcHist([value], [0], core, [256], [0, 256]).ravel()
    cdf = hist.cumsum()
    if cdf[-1] < 40:
        return None
    low, high = np.searchsorted(cdf, cdf[-1] * np.array([0.23, 0.77]))
    if high - low < 16:
        return None
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    fits = []
    # Fit on a few cuts between the local tones, where an actual top face keeps
    # nearly the same center even as an attached, darker side wall drops away.
    for threshold in range(round(low + 0.55 * (high - low)), int(high)):
        if hist[threshold-2:threshold+3].sum() > 0.26 * cdf[-1]:
            continue
        top = cv2.bitwise_and(cv2.inRange(value, threshold, 255), roi)
        top = cv2.morphologyEx(top, cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(top, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        face = max(contours, key=cv2.contourArea, default=None)
        if face is None or len(face) < 12:
            continue
        face_area = cv2.contourArea(face)
        if not 0.46 * area <= face_area <= 0.82 * area:
            continue
        perimeter = cv2.arcLength(face, True)
        circularity = 4 * math.pi * face_area / max(1.0, perimeter * perimeter)
        if circularity < 0.70:
            continue
        (u, v), (wa, ha), _ = cv2.fitEllipse(face)
        if min(wa, ha) < 0.72 * max(wa, ha) or min(wa, ha) < 1.0:
            continue
        if not 0.87 <= face_area / (math.pi * wa * ha * 0.25) <= 1.12:
            continue
        fits.append((circularity, u, v))
    if len(fits) < 2:
        return None
    best, u, v = max(fits)
    if best < 0.75:
        return None
    max_center_delta = 0.10 * math.sqrt(area / math.pi)
    nearby = [(a, b) for _, a, b in fits if math.hypot(a-u, b-v) <= max_center_delta]
    if len(nearby) < 2:
        return None
    return x + float(np.median([a for a, _ in nearby])), y + float(np.median([b for _, b in nearby]))


def scan_hsv_contours(bgr, cfg=None, *, return_all=False, top_only=False):
    """HSV 颜色分割 → 形态学闭/开运算 → 面积/圆度筛选每色最大轮廓 → moments 求质心。"""
    cfg = cfg or DiskCfg()
    if bgr is None or getattr(bgr, 'size', 0) == 0:
        return ([], []) if return_all else []
    h, w = bgr.shape[:2]
    sc = cfg.scale
    inv = 1.0 / sc
    if sc < 0.999:
        small = cv2.resize(bgr, (max(1, int(round(w * sc))),
                                 max(1, int(round(h * sc)))),
                           interpolation=cfg.interp)
    else:
        small = bgr
    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    labels = label_map(small, cfg)
    kc = _odd_kernel(cfg.close_kernel_px * sc)
    ko = _odd_kernel(cfg.open_kernel_px * sc)
    k_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kc, kc))
    k_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (ko, ko))
    min_nz = max(12, int(round(cfg.min_area_px * sc * sc * 0.25)))

    rows, kept = [], []
    for cid in COLOR_IDS:
        mask = (labels == cid).astype(np.uint8) * 255
        if int(cv2.countNonZero(mask)) < min_nz:
            continue
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k_close)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k_open)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                      cv2.CHAIN_APPROX_NONE if top_only else cv2.CHAIN_APPROX_SIMPLE)
        slug = COLOR_SLUGS[cid]
        best_hit = None
        best_area = -1.0
        for cnt in contours:
            area_s = float(cv2.contourArea(cnt))
            if area_s < 9.0:
                continue
            area = area_s * inv * inv
            perim = float(cv2.arcLength(cnt, True))
            circ = (4.0 * math.pi * area_s / (perim * perim)) if perim > 1e-6 else 0.0
            hull_area = float(cv2.contourArea(cv2.convexHull(cnt)))
            solidity = area_s / max(1.0, hull_area)
            _, _, bw, bh = cv2.boundingRect(cnt)
            aspect = max(bw, bh) / max(1.0, float(min(bw, bh)))
            m = cv2.moments(cnt)
            if m['m00'] <= 1e-6:
                continue
            cx = (m['m10'] / m['m00']) * inv
            cy = (m['m01'] / m['m00']) * inv
            r = math.sqrt(area / math.pi)
            r_disc = r * cfg.disc_frac

            why = ''
            circ_req = cfg.min_circularity_black if cid == 5 else cfg.min_circularity
            if area < cfg.min_area_px or area > cfg.max_area_px:
                why = 'area'
            elif circ < circ_req:
                why = 'circ<%.2f' % circ_req
            elif solidity < cfg.min_solidity:
                why = 'solidity'
            elif aspect > cfg.max_aspect_ratio:
                why = 'aspect'

            st = disk_stats(hsv, cx * sc, cy * sc, max(4.0, r_disc * sc),
                            min_visible=min(cfg.min_visible, 0.25))
            if st is None:
                st = {'chroma': 0.0, 'hue': 0.0, 'hstd': 90.0, 'sat': 0.0, 'val': 0.0,
                      'cvs': 1.0, 'cvv': 1.0, 'v_bright_frac': 0.0,
                      'agree_h': 0.0, 'agree_low': 0.0, 'n_px': 0, 'visible': 0.0}
                if not why:
                    why = 'empty_stats'

            dch = None
            dval = None
            ring = ring_stats(hsv, cx * sc, cy * sc,
                              r * cfg.ring_in * sc, r * cfg.ring_out * sc,
                              bright_v_min=max(cfg.black_val_max, st['val'] + 30.0))
            if ring is not None:
                dch = st['chroma'] - ring['chroma']
                dval = ring['val'] - st['val']

            black_ring = None
            margin = float(np.clip(circ, 0.0, 1.0))
            if not why and cid == 5:
                metal_black = False
                if st['val'] >= cfg.black_val_max and st['sat'] < 45.0:
                    frac = _dark_ring_frac(hsv, cx * sc, cy * sc, r * 0.85 * sc, cfg.black_val_max)
                    if frac >= cfg.black_ring_min:
                        metal_black = True
                        black_ring = round(frac, 3)
                        margin = float(min(1.0, frac))
                if not metal_black:
                    if st['cvv'] > cfg.dark_cvv_max:
                        why = 'dark_v_spread'
                    elif st.get('v_bright_frac', 0.0) > cfg.dark_bright_frac_max:
                        why = 'dark_mixed'
                    elif ring is None:
                        why = 'no_ring_black'
                    elif dval < cfg.dval_min:
                        why = 'dval<%.0f' % cfg.dval_min
                    elif ring['bright_frac'] < cfg.black_ring_bright_min:
                        why = 'ring_dark'
                    elif ring.get('val_p25', 0.0) < cfg.black_val_max:
                        why = 'ring_p25_dark'
                    else:
                        margin = float(np.clip(1.0 - st['chroma'] / max(cfg.chroma_black_max, 1e-6), 0.0, 1.0))
            elif not why:
                margin = float(np.clip(1.0 - st['hstd'] / max(cfg.hstd_max, 1e-6), 0.0, 1.0)) if cfg.hstd_max > 0 else 1.0
                if st['chroma'] < cfg.chroma_min:
                    why = 'chroma<%.0f' % cfg.chroma_min

            row = {
                'cx': cx, 'cy': cy, 'r': r, 'cid': cid, 'slug': slug,
                'why': why, 'margin': margin, 'st': st, 'dch': dch,
                'dval': dval, 'black_ring': black_ring, '_hit': None,
                'area': round(area, 1), 'circularity': round(circ, 3),
                'solidity': round(solidity, 3),
            }
            rows.append(row)
            if why:
                continue
            st['margin'] = margin
            st['r_disc'] = r_disc
            st['dch'] = dch
            st['score'] = (
                0.35 * min(1.0, area / max(cfg.max_area_px * 0.65, 1.0))
                + 0.35 * min(1.0, circ)
                + 0.15 * min(1.0, solidity)
                + 0.15 * margin
            )
            hit = DiskHit(cid, cx, cy, r, st)
            hit.raw_x, hit.raw_y = float(cx), float(cy)
            row['_hit'] = hit
            if area > best_area:
                best_area = area
                best_hit = hit
                best_contour = cnt
        if best_hit is not None:
            if top_only:
                # The arm consumes only fitted, fully visible end faces in this mode.
                if cid == 5:
                    continue  # No verified end-face model for dark cylinders yet.
                face = _cap_from_silhouette(best_contour, labels.shape,
                                            np.array([labels.shape[1]*0.5, labels.shape[0]*0.5]))
                if face is None:
                    face = _bright_top_face(hsv, best_contour, mask, best_area * sc * sc)
                if face is None:
                    continue
                best_hit.center_x = best_hit.raw_x = face[0] * inv
                best_hit.center_y = best_hit.raw_y = face[1] * inv
                if len(face) == 3:
                    best_hit.radius = face[2] * inv
                best_hit.disc_radius = best_hit.radius * cfg.disc_frac
            kept.append(best_hit)

    kept.sort(key=lambda h: h.area_px, reverse=True)
    if len(kept) > cfg.max_count:
        kept = kept[:cfg.max_count]
    if return_all:
        final = {id(h) for h in kept}
        for row in rows:
            h = row.pop('_hit', None)
            row['kept'] = h is not None and id(h) in final
    return (kept, rows) if return_all else kept


def scan(bgr, cfg=None, *, return_all=False):
    """物料检测统一入口：默认 HSV 颜色分割 + 闭运算 + 面积/圆度最大轮廓 + moments 质心。"""
    cfg = cfg or DiskCfg()
    if cfg.detect_mode == 'hsv_contour':
        return scan_hsv_contours(bgr, cfg, return_all=return_all)
    return _scan_hough(bgr, cfg, return_all=return_all)


def _scan_hough(bgr, cfg=None, *, return_all=False):
    """一张 BGR 图进，通过的圆盘物料出（按 score 降序、已 NMS）。

    return_all=True 时返回 (kept, rows)，rows 是**所有候选**的判定明细，
    供调参工具打印（`why` 是拒绝原因）。生产路径用默认 False。
    """
    cfg = cfg or DiskCfg()
    if bgr is None or getattr(bgr, 'size', 0) == 0:
        return ([], []) if return_all else []
    h, w = bgr.shape[:2]
    sc = cfg.scale
    if sc < 0.999:
        small = cv2.resize(bgr, (max(1, int(round(w * sc))),
                                 max(1, int(round(h * sc)))),
                           interpolation=cfg.interp)
    else:
        small = bgr
    gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    sat = hsv[:, :, 1] if cfg.use_sat_channel else None

    rows, kept = [], []
    for (cx, cy, r) in hough_candidates(gray, cfg, small.shape, sat):
        r_disc = r * cfg.disc_frac
        st = disk_stats(hsv, cx * sc, cy * sc, r_disc * sc,
                        min_visible=cfg.min_visible)
        if st is None:
            continue
        why = gate_disk(st, cfg)
        cid, slug, margin = classify_disk(st, cfg)
        # ★ 2026-10-18 第四轮：黑料「金属顶面朝上」的摆法（实物是黑身 + 机加工
        #   亮面）。这时盘内 V≈135，闸门按「不够暗」拒成 val>=90，可它就是一件
        #   真物料 —— 用**黑身环**签名补救：盘外 1.0~1.2R 里 V<black_val_max 的
        #   像素占比黑料 0.34~0.48、托盘金属件/杯身轮廓圆 0.11~0.14。
        # ★ 第五轮（现场 16:35）：金属面朝上的黑料在另一种光照/角度下盘内
        #   色度会升到 39~45（金属高光把 S 抬起来），既进不了上面按色度判的
        #   分支（chroma >= chroma_min），还会被 cvs 纹理闸门拒成 s_spread。
        #   黑与彩色的分界本质是**饱和度**（黑料 S 16~20，彩色料 S 63~155），
        #   所以放宽成「亮盘面 + 低饱和 + 闸门原因属于这三种」。
        metal_black = False
        if (not cid
                and st['val'] >= cfg.black_val_max
                and st['sat'] < 45.0
                and st['chroma'] >= 15.0
                and (why.startswith('val>=')
                     or why in ('s_spread', 'v_spread'))):
            frac = _dark_ring_frac(hsv, cx * sc, cy * sc, r * sc,
                                   cfg.black_val_max)
            if frac >= cfg.black_ring_min:
                why = ''
                cid, slug, margin = 5, 'black', float(min(1.0, frac))
                st['black_ring'] = round(frac, 3)
                metal_black = True
        # 圆内外色度对比：把「整块同质表面里圈出来的假圆」挡掉。
        # 在缩略图上算（与全分辨率 dch 差 max 0.96，余量有 6.9）；
        # 用缩略图也省掉一次全分辨率 BGR→HSV。
        dch = None
        dval = None
        ring = ring_stats(hsv, cx * sc, cy * sc,
                          r * cfg.ring_in * sc, r * cfg.ring_out * sc,
                          bright_v_min=max(cfg.black_val_max, st['val'] + 30.0))
        if ring is not None:
            dch = st['chroma'] - ring['chroma']
            dval = ring['val'] - st['val']
            if not why:
                if cid == 5:
                    if metal_black:
                        if dval < cfg.dval_min:
                            frac = _dark_ring_frac(hsv, cx * sc, cy * sc,
                                                   r * sc, cfg.black_val_max)
                            if frac >= cfg.black_ring_min:
                                st['black_ring'] = round(frac, 3)
                            else:
                                why = 'dval<%.0f' % cfg.dval_min
                    else:
                        if dval < cfg.dval_min:
                            why = 'dval<%.0f' % cfg.dval_min
                        elif ring['bright_frac'] < cfg.black_ring_bright_min:
                            why = 'ring_dark'
                        elif ring.get('val_p25', 0.0) < cfg.black_val_max:
                            why = 'ring_p25_dark'
                elif dch < cfg.dch_min:
                    why = 'dch<%.0f' % cfg.dch_min
        elif not why:
            if cid == 5 and not metal_black:
                why = 'no_ring_black'
        row = {'cx': cx, 'cy': cy, 'r': r, 'cid': cid, 'slug': slug,
               'why': why, 'margin': margin, 'st': st, 'dch': dch,
               'dval': dval, 'black_ring': st.get('black_ring'), '_hit': None}
        rows.append(row)
        if why or not cid or margin <= 0.0:
            continue
        st['margin'] = margin
        # hough_candidates 已把圆心/半径换算回原始像素量纲；
        # 只有喂给 disk_stats 时才需要乘回缩略图坐标（hsv 是 small 那张图）。
        st['r_disc'] = r_disc                # 内部采样盘半径（原始像素）
        st['dch'] = dch                      # 盘内−环外色度差（None=环带取不到）
        # score 用于排序与 NMS。★ 2026-10-18 第二轮：原来只按「色度+margin」
        #   排序，斜视几何下杯身/侧壁也能拉出同色圆（实测红料杯身圆 cvs 甚至比
        #   顶面还低、margin 只差 0.05），NMS 会在「顶面圆」和「杯身圆」之间来回
        #   选，发布值整段跳 80px。改动后同时看四项：
        #     · 亮度 val —— 顶面朝向光源，实测比杯身亮 20~50（红 193/156、
        #       绿 191/173、蓝 181/131、黄 217/189），这是区分顶面最稳的物理量；
        #     · 圆内色度均匀度 cvs / 色相散度 hstd —— 顶面磨砂均匀，杯身有条带；
        #     · margin 仍是「和别的色相带差多远」的置信度。
        #   权重按实测两组解的差值手算校验过：五色顶面均稳胜杯身 0.07~0.22。
        st['score'] = (0.40 * min(1.0, st['val'] / 255.0)
                       + 0.20 * margin
                       + 0.25 * (1.0 - min(1.0, st['cvs'] / 0.35))
                       + 0.15 * (1.0 - min(1.0, st['hstd'] / 8.0)))
        # ★ 对外发布**外缘半径** r（物料顶面轮廓），不是内部采样盘
        # ★ 圆心先用 Hough 值，跨帧稳定性交给上层 tracker 做「中值+EMA」平滑
        #   （实测盘内质心细化对锥形料无效：0.55r 圆盘完全落在纯色顶面内部，
        #   质心恒等于 Hough 圆心，只多花 8.8ms/帧；径向边界拟合虽能把
        #   p50 从 5px 压到 0.5px，但要 13ms/帧且黄/浅蓝会被同色侧壁带偏）。
        hit = DiskHit(cid, cx, cy, r, st)
        hit.raw_x, hit.raw_y = float(cx), float(cy)
        kept.append(hit)
        row['_hit'] = hit
    # ★ 2026-10-18 第六轮：同一件料常同时出两个圆 —— 端盖圆（小）与整块轮廓圆
    #   （大）。比赛定位要的是**端盖圆心**，而 NMS 判重阈值 0.85*(r1+r2) 会把小的
    #   直接合掉：现场黑料 端盖 (610,280) r=82.5 / 轮廓 (610,330) r=100 相距 50px，
    #   发布圆心因此落在车身中部（用户截图「黑色为啥标记下面圆」）。
    #   在 NMS 之前按「同色 + 重叠」判为同一件，留小圆（端盖），大圆丢弃。
    if len(kept) > 1:
        kept.sort(key=lambda h: h.radius)
        drop = set()
        for i, a in enumerate(kept):
            if id(a) in drop:
                continue
            for b in kept[i + 1:]:
                if id(b) in drop or b.color_id != a.color_id:
                    continue
                if a.radius >= 0.92 * b.radius or a.radius < 0.70 * b.radius:
                    continue          # 太小是内部纹理环，太大不是同一件的两个解
                d = math.hypot(a.center_x - b.center_x,
                               a.center_y - b.center_y)
                if d >= 0.60 * b.radius:
                    continue
                # 端盖均匀、车身有加工纹 ⇒ 小圆至少要「不比大圆更脏」才替换，
                # 防止平顶料被霍夫的内环小圆反客为主（通用化前先只对黑料开）。
                if (a.cvs <= b.cvs + 0.05
                        and a.hstd <= b.hstd + 1.5):
                    drop.add(id(b))
        if drop:
            kept = [h for h in kept if id(h) not in drop]
    kept = _nms(kept, cfg.nms_ratio)
    # ★ 同色只留一个：六色各一件，同色多解（顶面圆 vs 整块轮廓圆）NMS 不一定
    #   能合掉（圆心相距超过 0.85*(r1+r2) 就漏网），它占掉 max_count 名额
    #   会把真解挤出去 —— 实测：黄料第二个解在 160px 外、score 0.75，
    #   名额满 6 时直接顶掉了黑料（黑料 score 0.55 排最后）。
    #   _nms 已按 score 降序，所以每种颜色保留第一个即可。
    if len(kept) > 1:
        seen_cid = set()
        uniq = []
        for h in kept:
            if h.color_id in seen_cid:
                continue
            seen_cid.add(h.color_id)
            uniq.append(h)
        kept = uniq
    if len(kept) > cfg.max_count:
        kept = kept[:cfg.max_count]
    # ★ 圆心规范化放在 NMS/限数**之后**：只给真正要发布的那几个圆算一次
    #   （每个约 0.3~0.5ms），避免十几二十个候选各算一遍把 30Hz 吃掉。
    #   作用是把霍夫圆心精修到「顶面圆盘的最大内切圆」= 亚像素稳定；
    #   canonical_disk 内部有「只做微调」闸门，斜视角下会自己退回霍夫值。
    can_of = {}
    for h in kept:
        if h.color_id == 5:
            continue
        can = canonical_disk(hsv, sc, h.center_x, h.center_y, h.radius,
                             h.color_id, cfg, h.chroma)
        if can is None:
            continue
        can_of[id(h)] = can
        h.center_x, h.center_y, r_eq = can
        h.radius = float(r_eq)
        h.disc_radius = float(r_eq) * cfg.disc_frac
    if return_all:
        final = {id(h) for h in kept}
        for row in rows:
            h = row.pop('_hit', None)
            row['kept'] = h is not None and id(h) in final
            can = can_of.get(id(h)) if h is not None else None
            if can is not None:
                row['canon'] = [round(float(can[0]), 1),
                                round(float(can[1]), 1),
                                round(float(can[2]), 1)]
    return (kept, rows) if return_all else kept


def sample_pool(rows, cfg):
    """标定采样的候选池：只过**形状/纹理**闸门，不过颜色闸门。

    返回 (pool, best_dch)。
      · cvs/cvv：盘内 S/V 散了说明圆骑在边界或反光上，这种样例会把
        色相区间拉宽，学了比不学更糟；
      · dch：圆内外色度差是「这里真有个圆盘、不是台面纹理」的唯一证据。
        ★ 必须过 dch_min，否则会把台面上的反光/阴影圈当成物料采进来 ——
          实测踩过：空桌面上采到 dch=2.8 的噪声候选，还记成了「红」。
      · 颜色闸门（chroma/sat/hstd）**故意不过**：标定的意义正是修判错色，
        连现在判成 bg 的真物料也要能采进来。
    """
    ok = []
    best = 0.0
    for r in rows or ():
        dch = r.get('dch')
        if dch is None:
            continue
        st = r.get('st') or {}
        if st.get('cvs', 0.0) > cfg.cvs_max or st.get('cvv', 0.0) > cfg.cvv_max:
            continue
        best = max(best, float(dch))
        if dch >= cfg.dch_min:
            ok.append(r)
    return ok, best


def pick_sample(rows, cfg, cx=None, cy=None, prefer_cid=None, frame=None):
    """从 `scan(..., return_all=True)` 的 rows 里挑一个「可以当标定样例」的候选。

    挑选规则见 sample_pool：只看几何/纹理，不看颜色 —— 颜色是人指定的，
    这正是颜色标定的意义：连「现在根本判错色」的物料也要能被采进来。

    优先顺序（★ 这个顺序是踩坑换来的）：
      1. 给了 cx/cy：先在同色候选里取最近的，没有再退到全部候选最近；
      2. 给了 prefer_cid：先取**当前就判成这个颜色**的候选里最大的那个；
      3. 有 frame：取离画面中心最近的；
      4. 兜底：半径最大的。

    ★ 为什么不能直接「取最大的」：台面上同时摆了多件料（现场常态），
      最大值可能是另一件颜色完全不同的料 —— 实测就是这样把蓝料的数据
      记到「红」名下，学出来的色相区间全乱。先按同色挑、再按画面中心挑，
      操作员「把要标的那件放到画面中间」这条自然习惯就能对上。
    返回 row（dict），没有合格候选返回 None。
    """
    picks, _ = sample_pool(rows, cfg)

    def same_color():
        return [r for r in picks if r.get('cid') == prefer_cid] if prefer_cid else []

    if not picks:
        return None
    if cx is not None and cy is not None:
        cand = same_color() or picks
        return min(cand, key=lambda r: (r['cx'] - cx) ** 2 + (r['cy'] - cy) ** 2)
    cand = same_color()
    if cand:
        return max(cand, key=lambda r: r['r'])
    if frame:
        fw, fh = float(frame[0]), float(frame[1])
        return min(picks,
                   key=lambda r: (r['cx'] - fw * 0.5) ** 2 + (r['cy'] - fh * 0.5) ** 2)
    return max(picks, key=lambda r: r['r'])


# ════════════════════════════════════════════════════════════════════
# 自检（合成图 + 分类规则单测，不需要相机）
#   python3 -m r1_vision.disk_detect
# ════════════════════════════════════════════════════════════════════
def _synth(w=1280, h=720, objects=(), *, bg_bgr=(70, 74, 78),
           noise=2.5, seed=7):
    """合成「浅木色台面 + 若干纯色圆盘」。返回 BGR 图。

    背景刻意做成**低饱和浅色**（模拟木台面实测 chroma 8-11），
    这样「chroma 闸门能挡住背景」这件事在自检里也被验证。
    """
    rng = np.random.default_rng(seed)
    img = np.empty((h, w, 3), np.float32)
    img[:] = np.array(bg_bgr, np.float32)
    if noise > 0:
        img += rng.normal(0.0, noise, img.shape).astype(np.float32)
    img = np.clip(img, 0, 255).astype(np.uint8)
    # HSV 规格取自板端实测顶面值（H,S,V）。★ 黑物料不要写成很暗的低色度值：
    # 实物顶面被灯打亮，实测 S=51 V=145（chroma≈29），写低了会让合成图里
    # 的「黑圆」与背景色度差不足、被 dch 闸门误拒（自检踩过）。
    specs = {1: (2, 158, 233), 2: (25, 70, 241), 3: (102, 151, 177),
             4: (65, 69, 211), 5: (0, 51, 145), 6: (99, 73, 230)}
    for cid, cx, cy, r in objects:
        hh, ss, vv = specs[cid]
        patch = np.full((2 * r, 2 * r, 3), (hh, ss, vv), np.uint8)
        bgr = cv2.cvtColor(patch, cv2.COLOR_HSV2BGR)
        ys, xs = np.ogrid[-r:r, -r:r]
        m = (xs * xs + ys * ys) <= r * r
        # 贴边的圆要裁：直接切片赋值会在画布外越界（自检踩过）
        y0, y1 = max(0, cy - r), min(h, cy + r)
        x0, x1 = max(0, cx - r), min(w, cx + r)
        if y1 <= y0 or x1 <= x0:
            continue
        mm = m[y0 - (cy - r):y1 - (cy - r), x0 - (cx - r):x1 - (cx - r)]
        bb = bgr[y0 - (cy - r):y1 - (cy - r), x0 - (cx - r):x1 - (cx - r)]
        region = img[y0:y1, x0:x1]
        region[mm] = bb[mm]
        img[y0:y1, x0:x1] = region
    return cv2.GaussianBlur(img, (5, 5), 1.2)


def _selftest():
    ok = True

    def check(name, cond, detail=''):
        nonlocal ok
        if not cond:
            ok = False
        print('%s %s%s' % ('  OK ' if cond else '  !! ', name,
                           ('  ' + detail) if detail else ''))

    print('disk_detect 自检（合成图，无需相机）')

    # ── 1) 分类规则单测：直接用板端实测的顶面统计量 ────────────────
    cfg = DiskCfg()
    cases = [
        # (sat, val, hue, hstd, 期望色号, 说明)
        (158, 233, 178.0, 1.0, 1, '红（色相解卷绕后 -2）'),
        (70, 241, 25.0, 0.8, 2, '黄'),
        (187, 174, 105.0, 0.6, 3, '蓝（S≈187 → >=130）'),
        (69, 211, 65.0, 1.0, 4, '绿'),
        (51, 145, 90.0, 3.0, 5, '黑（chroma≈29 低色度）'),
        (73, 230, 99.0, 1.0, 6, '浅蓝（S≈73 <130）'),
        (20, 180, 30.0, 5.0, 0, '背景（chroma≈14 <20）'),
        # ★ 回归：同一颗蓝物料在暗帧（V=100）时 chroma 只有 70.8，
        #   旧规则用 chroma>=90 会误判成浅蓝 —— 必须靠 S=179 判成蓝。
        (179, 100, 109.6, 0.8, 3, '暗帧里的蓝（chroma 仅 70.8）'),
    ]
    for sat, val, hue, hstd, want, note in cases:
        st = {'chroma': sat * val / 255.0, 'hue': hue, 'hstd': hstd,
              'sat': sat, 'val': val, 'cvs': 0.0, 'cvv': 0.0}
        cid, slug, m = classify_disk(st, cfg)
        check('分类 %-22s → %d %s' % (note, want, slug),
              cid == want, 'got %d (chroma=%.1f hue=%.1f)'
              % (cid, st['chroma'], hue))

    # 闸门：骑在边界上的假圆（S 与 V std 都大）必须被拒
    st_bad = {'chroma': 60.0, 'hue': 60.0, 'hstd': 8.0, 'sat': 120,
              'val': 200, 'cvs': 0.9, 'cvv': 0.1}
    check('闸门拒 S 散布大的假圆', gate_disk(st_bad, cfg) != '')

    # ── 2) 端到端：合成图 4 件 ─────────────────────────────────
    img = _synth(objects=[(1, 320, 360, 70), (2, 640, 360, 70),
                          (3, 960, 360, 70), (5, 640, 600, 70)])
    hits = scan(img, cfg)
    ids = sorted(h.color_id for h in hits)
    check('合成图四件全检出', ids == [1, 2, 3, 5], str(ids))
    if len(hits) == 4:
        errors = []
        for want_cid, wx, wy in ((1, 320, 360), (2, 640, 360),
                                 (3, 960, 360), (5, 640, 600)):
            got = [h for h in hits if h.color_id == want_cid]
            if got:
                errors.append(math.hypot(got[0].center_x - wx,
                                         got[0].center_y - wy))
        check('质心误差 <10px', errors and max(errors) < 10.0,
              'max %.1fpx' % (max(errors) if errors else -1))

    # ── 3) 贴边物料（旧实验版会漏掉的那种）──────────────────────
    #    圆心 y=690、r=70、画面高 720 → 只有 50% 可见
    img_edge = _synth(objects=[(1, 300, 690, 70)])
    hits_edge = scan(img_edge, cfg)
    check('贴下边缘仍能检出', len(hits_edge) == 1
          and hits_edge[0].color_id == 1,
          '%d 件' % len(hits_edge))

    # ── 4) 空白画面不虚报 ───────────────────────────────────────
    blank = _synth(objects=[])
    check('空白台面零检出', scan(blank, cfg) == [])

    # ── 5) 空输入不崩 ──────────────────────────────────────────
    check('空数组不崩', scan(None, cfg) == [])

    # ── 6) 标定采样挑选（★ 回归：台面上多件料时不能「取最大圆」）──
    #    左蓝半径 90（更大），右红半径 70。旧规则取最大 → 把蓝料记成红。
    row_img = _synth(objects=[(3, 300, 360, 90), (1, 940, 360, 70)])
    _, rows = scan(row_img, cfg, return_all=True)
    pick_red = pick_sample(rows, cfg, prefer_cid=1, frame=(1280, 720))
    check('prefer_cid 优先挑同色（不被更大的蓝抢走）',
          pick_red is not None and pick_red['cid'] == 1,
          'cid=%s' % (pick_red and pick_red['cid']))
    # 不确定颜色时按「离画面中心最近」挑：改摆位，让红在正中、蓝靠边
    row_img2 = _synth(objects=[(3, 150, 200, 90), (1, 640, 360, 70)])
    _, rows2 = scan(row_img2, cfg, return_all=True)
    pick_center = pick_sample(rows2, cfg, frame=(1280, 720))
    check('没指定颜色时挑离画面中心最近的那件',
          pick_center is not None and pick_center['cid'] == 1,
          'cid=%s' % (pick_center and pick_center['cid']))
    # 给了点位就按点位挑（点哪件采哪件）
    pick_pt = pick_sample(rows, cfg, cx=300, cy=360)
    check('给了 cx/cy 就按点位挑',
          pick_pt is not None and pick_pt['cid'] == 3,
          'cid=%s' % (pick_pt and pick_pt['cid']))
    # 空白画面没有候选可采
    check('空白画面 pick_sample 返回 None',
          pick_sample(scan(blank, cfg, return_all=True)[1], cfg) is None)

    print('  → %s' % ('全部通过' if ok else '有失败项'))
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(_selftest())
