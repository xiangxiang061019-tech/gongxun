#!/usr/bin/env python3
"""物料检测器 —— 一张已解码的 BGR 图进，若干「什么颜色、在哪」的结果出。

本文件只依赖 cv2 + numpy，**不 import ROS、不开相机、不碰串口**。
这样它可以被离线单测、可以在没有任何 ROS 环境时被别的脚本复用，
也让「识别算法有问题」和「ROS 集成有问题」永远是两件可分开排查的事。

════════════════════════════════════════════════════════════════════
与参考工程 cyqm_vision 的差异（都是踩过或推演过的坑）
════════════════════════════════════════════════════════════════════
1. **互斥颜色分配**（在 color_model 里）。参考工程对六色各建一个 inRange
   掩膜，blue 与 light_blue 在 H102..104 真重叠 → 一件浅蓝物料被检出两
   次 → 「3 件判成 4 件」。

2. **不做「三抓取区唯一归属」硬约束**。参考工程要求每件可见物料**必须**
   唯一进入 left/right/down 之一，否则整帧判 AMBIGUOUS 丢弃。它的场景是
   固定机位 + 已标定的三块抓取板；R1 现在场地还没搭，若照搬这条，那在
   场地就绪前每一帧都会被丢弃。本模块把归属做成**可选附加信息**：
   配了 `slots` 就填 `slot` 字段，没配就是空串，结果照样输出。

3. **不猜「哪个物料对应任务码第几位」**。参考工程的物料模式回答的是
   「左/右/下三个位置分别是什么颜色」，那是它自己的机械结构决定的。
   R1 的抓取顺序取决于任务码（第1组就是搬运顺序），需要「按方位排序」
   这种更通用的信息，所以本模块给每个物料 `angle_deg`，由上层排序。

4. **黑色漏检是物理限制，不是 bug**。黑色物料贴在深色台面上时，颜色与
   台面几乎一样，只能靠轮廓/高光救。本模块不对此做任何魔法；`unknown_count`
   会把「有轮廓但定不出色」的数量报出来，现场看到它非零就该改进打光。

════════════════════════════════════════════════════════════════════
参数量纲（全部是**原始分辨率像素**，不是缩放后的）
════════════════════════════════════════════════════════════════════
`processing_scale` 只影响内部计算精度/速度，所有对外数值（centroid、
area、bbox）都换算回原始像素。这样上层（看板、机械臂换算、标定）不必
关心本模块内部缩了多少。
"""
from __future__ import annotations

import math
import time

import cv2
import numpy as np

from .color_model import (COLOR_NAMES, COLOR_SLUGS, ColorModel,
                          COLOR_UNKNOWN)

# 参考工程 `material_pickup_detector.json` 的 detection 段（1280x720 实测
# 能稳定检出 φ40 左右的圆柱）。这里作为默认值，含义见各参数注释。
DEF_MIN_AREA_PX = 450.0        # 太小 = 反光点/噪点
DEF_MAX_AREA_PX = 26000.0      # 太大 = 台面/纸板整片
DEF_MIN_DIMENSION_PX = 18.0    # 短边下限，排除细长反光条
DEF_MAX_DIMENSION_PX = 210.0   # 长边上限
DEF_MAX_ASPECT_RATIO = 2.35    # 圆柱俯视接近圆，长宽比不该太大
DEF_MIN_SOLIDITY = 0.55        # 面积/凸包面积，排除月牙形反光
DEF_MIN_EXTENT = 0.28          # 面积/外接矩形面积
DEF_OPEN_KERNEL_PX = 5         # 形态学开：去小噪点
DEF_CLOSE_KERNEL_PX = 11       # 形态学闭：填高光造成的洞
DEF_MAX_COUNT = 3              # 一次最多几件物料（命题是 3 件）


class MaterialHit:
    """单件物料。字段与 `Material.msg` 一一对应。"""

    __slots__ = ('color_id', 'center_x', 'center_y', 'area_px',
                 'angle_deg', 'slot', 'color_margin', 'bbox_px',
                 'color_ratio', 'score')

    def __init__(self, color_id, center_x, center_y, area_px, angle_deg,
                 slot, color_margin, bbox_px, color_ratio, score):
        self.color_id = int(color_id)
        self.center_x = float(center_x)
        self.center_y = float(center_y)
        self.area_px = float(area_px)
        self.angle_deg = float(angle_deg)
        self.slot = str(slot)
        self.color_margin = float(color_margin)
        self.bbox_px = tuple(float(v) for v in bbox_px)
        self.color_ratio = float(color_ratio)
        self.score = float(score)

    @property
    def color_name(self):
        return COLOR_NAMES.get(self.color_id, '未知')

    @property
    def color_slug(self):
        return COLOR_SLUGS.get(self.color_id, 'unknown')

    def as_dict(self):
        return {'color_id': self.color_id, 'color_name': self.color_name,
                'center_x': round(self.center_x, 1),
                'center_y': round(self.center_y, 1),
                'area_px': round(self.area_px, 1),
                'angle_deg': round(self.angle_deg, 1),
                'slot': self.slot,
                'color_margin': round(self.color_margin, 3)}

    def __repr__(self):
        return ('<MaterialHit %s(%.1f,%.1f) a=%.0f ang=%.1f slot=%r>'
                % (self.color_slug, self.center_x, self.center_y,
                   self.area_px, self.angle_deg, self.slot))


class MaterialResult:
    """一帧结果。字段与 `MaterialDetection.msg` 一一对应。"""

    __slots__ = ('hits', 'count', 'detected', 'stable', 'stable_frames',
                 'unknown_count', 'age_s', 'process_ms', 'error',
                 'camera', 'stamp')

    def __init__(self, hits=None, *, detected=False, stable=False,
                 stable_frames=0, unknown_count=0, age_s=0.0,
                 process_ms=0.0, error='', camera='main', stamp=None):
        self.hits = list(hits or [])
        self.count = len(self.hits)
        self.detected = bool(detected)
        self.stable = bool(stable)
        self.stable_frames = int(stable_frames)
        self.unknown_count = int(unknown_count)
        self.age_s = float(age_s)
        self.process_ms = float(process_ms)
        self.error = str(error)
        self.camera = str(camera)
        self.stamp = stamp

    @property
    def colors(self):
        return [h.color_id for h in self.hits]

    @property
    def slots(self):
        """{slot_name: color_id}，只含已归属的物料。"""
        return {h.slot: h.color_id for h in self.hits if h.slot}

    def as_dict(self):
        return {'camera': self.camera, 'count': self.count,
                'detected': self.detected, 'stable': self.stable,
                'stable_frames': self.stable_frames,
                'unknown_count': self.unknown_count,
                'age_s': round(self.age_s, 2),
                'process_ms': round(self.process_ms, 2),
                'error': self.error,
                'materials': [h.as_dict() for h in self.hits]}

    def __repr__(self):
        return ('<MaterialResult n=%d %s stable=%s(%.1fms)%s>'
                % (self.count, [h.color_slug for h in self.hits],
                   self.stable, self.process_ms,
                   (' err=%r' % self.error) if self.error else ''))


def _odd(v):
    """形态学核必须是正奇数，且不能退化到 0。"""
    v = max(1, int(round(v)))
    return v if v % 2 == 1 else v + 1


class MaterialDetector:
    """六色物料检测。可反复调用，内部维护稳定性历史。"""

    def __init__(self, *, processing_scale=0.5, color_model=None,
                 min_area_px=DEF_MIN_AREA_PX, max_area_px=DEF_MAX_AREA_PX,
                 min_dimension_px=DEF_MIN_DIMENSION_PX,
                 max_dimension_px=DEF_MAX_DIMENSION_PX,
                 max_aspect_ratio=DEF_MAX_ASPECT_RATIO,
                 min_solidity=DEF_MIN_SOLIDITY,
                 min_extent=DEF_MIN_EXTENT,
                 open_kernel_px=DEF_OPEN_KERNEL_PX,
                 close_kernel_px=DEF_CLOSE_KERNEL_PX,
                 max_count=DEF_MAX_COUNT,
                 center_xy=None, slots=None,
                 confirm_need=3, stale_s=10.0,
                 min_color_margin=0.0):
        self.scale = float(np.clip(processing_scale, 0.1, 1.0))
        self.model = color_model or ColorModel()
        self.min_area_px = float(min_area_px)
        self.max_area_px = float(max_area_px)
        self.min_dimension_px = float(min_dimension_px)
        self.max_dimension_px = float(max_dimension_px)
        self.max_aspect_ratio = float(max_aspect_ratio)
        self.min_solidity = float(min_solidity)
        self.min_extent = float(min_extent)
        self.open_kernel_px = int(open_kernel_px)
        self.close_kernel_px = int(close_kernel_px)
        self.max_count = int(max_count)
        self.center_xy = tuple(center_xy) if center_xy else None
        # slots: {'left': (x, y, w, h), ...}，单位=原始像素
        self.slots = dict(slots or {})
        self.confirm_need = max(1, int(confirm_need))
        self.stale_s = float(stale_s)
        self.min_color_margin = float(min_color_margin)

        self._hist = []          # 最近 confirm_need 帧的签名
        self._stable_frames = 0
        self._sig_since = None   # 当前签名首次出现的时刻
        self._last = MaterialResult()

    # ── 主入口 ────────────────────────────────────────────────────
    def detect(self, bgr, timestamp=None):
        """bgr: (H,W,3) uint8 BGR（已解码）。返回 MaterialResult。"""
        t0 = time.monotonic()
        now = float(timestamp) if timestamp is not None else time.time()
        try:
            result = self._detect_impl(bgr, now)
        except Exception as exc:                       # noqa: BLE001
            # 绝不让单帧异常杀掉节点：返回带 error 的空结果，上层能区分
            # 「没东西」和「算失败」。
            result = MaterialResult(
                error='%s: %s' % (type(exc).__name__, exc),
                process_ms=(time.monotonic() - t0) * 1000.0,
                camera=self._last.camera)
        result.process_ms = (time.monotonic() - t0) * 1000.0
        self._last = result
        return result

    # ── 实现 ──────────────────────────────────────────────────────
    def _detect_impl(self, bgr, now):
        if bgr is None or getattr(bgr, 'size', 0) == 0:
            return MaterialResult(error='空图像', camera=self._last.camera)
        h, w = bgr.shape[:2]

        # 1) 缩放（INTER_AREA 抗混叠；颜色在缩略图上分类足够，且快 4 倍）
        if self.scale < 0.999:
            small = cv2.resize(bgr, (max(1, int(round(w * self.scale))),
                                     max(1, int(round(h * self.scale)))),
                               interpolation=cv2.INTER_AREA)
        else:
            small = bgr
        sh, sw = small.shape[:2]

        # 2) HSV + 互斥标签图
        hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
        label = self.model.to_label_map(hsv)
        # ★ 裕度按需算（见 _judge 里 margins_selected）：全帧 margins 要 6ms，
        #   而轮廓内只有几百到几千个像素，实测降到 0.05-0.15ms。

        # 3) 每色独立形态学 + 轮廓（标签互斥 → 不可能重复检出同一物体）
        inv = 1.0 / self.scale
        k_open = _odd(self.open_kernel_px * self.scale)
        k_close = _odd(self.close_kernel_px * self.scale)
        kernel_o = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                             (k_open, k_open))
        kernel_c = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,
                                             (k_close, k_close))

        hits = []
        unknown = 0
        for color_id in COLOR_NAMES:
            mask = (label == color_id).astype(np.uint8)
            npx = int(cv2.countNonZero(mask))
            if npx < max(9, int(30 * self.scale * self.scale)):
                continue
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel_o)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel_c)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                           cv2.CHAIN_APPROX_SIMPLE)
            for cnt in contours:
                hit = self._judge(cnt, mask, color_id, inv, now, hsv, label)
                if hit is None:
                    continue
                if hit == 'unknown':
                    unknown += 1
                    continue
                hits.append(hit)

        # 4) 同色可能仍因高光被切两半 → 合并重叠框（取并集，重算质心）
        hits = self._merge_overlaps(hits)

        # 5) 按面积降序（大的更可信），截断到 max_count
        hits.sort(key=lambda x: (-x.score, -x.area_px))
        if len(hits) > self.max_count:
            unknown += len(hits) - self.max_count
            hits = hits[: self.max_count]

        # 6) 方位角与抓取区归属
        ref = self.center_xy or (w * 0.5, h * 0.5)
        for hit in hits:
            hit.angle_deg = _angle_deg(hit.center_x, hit.center_y, ref)
            hit.slot = self._slot_of(hit.center_x, hit.center_y)

        # 7) 稳定性
        sig = _signature(hits)
        stable, n_stable = self._update_stability(sig, now)
        age = 0.0 if self._sig_since is None else (now - self._sig_since)

        return MaterialResult(
            hits, detected=bool(hits), stable=stable,
            stable_frames=n_stable, unknown_count=unknown,
            age_s=age, camera=self._last.camera)

    def _judge(self, cnt, mask, color_id, inv, now, hsv, label):
        """单轮廓判定。返回 MaterialHit / 'unknown' / None(忽略)。"""
        area_small = cv2.contourArea(cnt)
        if area_small < 4.0:
            return None
        area = area_small * inv * inv            # 换算回原始像素
        x, y, bw, bh = cv2.boundingRect(cnt)
        bw_f, bh_f = bw * inv, bh * inv
        # 几何门槛全部在原始像素量纲上判断，这样参数与标定文档一致
        if not (self.min_area_px <= area <= self.max_area_px):
            return None
        short = min(bw_f, bh_f)
        long_ = max(bw_f, bh_f)
        if short < self.min_dimension_px or long_ > self.max_dimension_px:
            return None
        if short > 0 and (long_ / short) > self.max_aspect_ratio:
            return None
        rect_area = float(bw * bh) or 1.0
        extent = area_small / rect_area
        if extent < self.min_extent:
            return None
        hull = cv2.convexHull(cnt)
        hull_area = float(cv2.contourArea(hull)) or 1.0
        solidity = area_small / hull_area
        if solidity < self.min_solidity:
            return None

        # 轮廓内该色像素的占比（「纯度」）：轮廓是形态学之后的外框，
        # 可能把周边异色像素裹进来，纯度太低说明定色不可信。
        #
        # ★ 性能关键：掩膜只按 boundingRect 建 ROI 大小，不建全帧。
        #   实测本图 72 个轮廓：全帧版 62.45ms → ROI 版 **1.67ms**（37 倍）。
        roi_mask = mask[y:y + bh, x:x + bw]
        cmask = np.zeros((bh, bw), np.uint8)
        cv2.drawContours(cmask, [cnt - (x, y)], -1, 255,
                         thickness=cv2.FILLED)
        inside = (cmask > 0)
        n_inside = int(np.count_nonzero(inside))
        if n_inside == 0:
            return None
        n_pure = int(np.count_nonzero(roi_mask & cmask))
        purity = n_pure / float(n_inside)
        if purity < 0.55:
            return 'unknown'

        # 质心用掩膜矩算（比 boundingRect 中心稳，抗遮挡）
        m = cv2.moments(cnt, binaryImage=False)
        if m['m00'] <= 1e-6:
            return None
        cx = (m['m10'] / m['m00']) * inv
        cy = (m['m01'] / m['m00']) * inv

        # 颜色裕度：轮廓内该色像素的平均裕度（0..1）。反光边缘、阴影
        # 过渡带的裕度会明显偏低，上层可据此跳过可疑帧。
        # ★ 只把 ROI 里「该色且在轮廓内」的几百个像素交给 margins_of，
        #   不做全帧布尔运算（这也是另一处 62ms 级热点）。
        if n_pure:
            sel = (roi_mask > 0) & inside
            roi_hsv = hsv[y:y + bh, x:x + bw]
            color_margin = float(self.model.margins_of(
                roi_hsv[:, :, 0][sel], roi_hsv[:, :, 1][sel],
                roi_hsv[:, :, 2][sel], label[y:y + bh, x:x + bw][sel]).mean())
        else:                                          # pragma: no cover
            color_margin = 0.0
        score = (0.5 * color_margin + 0.3 * purity
                 + 0.2 * min(1.0, solidity * extent))
        if score < self.min_color_margin:
            return 'unknown'
        return MaterialHit(
            color_id, cx, cy, area, 0.0, '', color_margin,
            ((x * inv), (y * inv), bw_f, bh_f), purity, score)

    def _merge_overlaps(self, hits):
        """同色候选框显著重叠时合并（高光把一件切成两半的常见情形）。"""
        if len(hits) < 2:
            return hits
        hits = sorted(hits, key=lambda h: -h.area_px)
        kept = []
        for hit in hits:
            merged = False
            for other in kept:
                if hit.color_id != other.color_id:
                    continue
                if _iou(hit.bbox_px, other.bbox_px) < 0.35:
                    continue
                # 合并：面积相加，质心按面积加权，bbox 取并集
                total = hit.area_px + other.area_px
                other.center_x = ((other.center_x * other.area_px
                                   + hit.center_x * hit.area_px) / total)
                other.center_y = ((other.center_y * other.area_px
                                   + hit.center_y * hit.area_px) / total)
                other.area_px = total
                other.bbox_px = _union_box(other.bbox_px, hit.bbox_px)
                other.score = max(other.score, hit.score)
                merged = True
                break
            if not merged:
                kept.append(hit)
        return kept

    def _slot_of(self, cx, cy):
        if not self.slots:
            return ''
        best, best_d = '', None
        for name, box in self.slots.items():
            x, y, w, h = box
            if x <= cx <= x + w and y <= cy <= y + h:
                d = math.hypot(cx - (x + w * 0.5), cy - (y + h * 0.5))
                if best_d is None or d < best_d:
                    best, best_d = str(name), d
        return best

    def _update_stability(self, sig, now):
        """连续 confirm_need 帧签名一致才算 stable。

        刻意不引用参考工程的「必须先转起来再停稳」逻辑：那套是给「转盘
        转动中抓拍」用的；R1 现在没有转盘，直接多帧一致更通用，也不会
        因为「进来时已经静止就永不发送」这种死角把人坑住。
        """
        if self._hist and self._hist[-1] == sig:
            self._stable_frames += 1
        else:
            self._stable_frames = 1
            self._sig_since = now
        if not sig[0]:
            # 空画面不算「稳定检出」，但也不重置时间戳以外的东西
            self._stable_frames = 0
        self._hist.append(sig)
        if len(self._hist) > self.confirm_need:
            self._hist.pop(0)
        stable = (sig[0] > 0 and self._stable_frames >= self.confirm_need)
        return stable, min(self._stable_frames, 255)


def label_is(mask, inside):
    """轮廓内标签命中像素布尔图（mask 为该色的二值图）。"""
    return (mask > 0) & inside


def _signature(hits):
    """用于判断「连续几帧结果是否一致」。

    颜色 + 量化后的位置（40px 格）：物料静止时质心抖动几个像素不该被
    当成画面变化；而换了一件物料（颜色不同或位置移动 >40px）必须变。
    """
    key = []
    for h in sorted(hits, key=lambda x: (x.color_id, x.center_x)):
        key.append((int(h.color_id), int(round(h.center_x / 40.0)),
                    int(round(h.center_y / 40.0))))
    return (len(hits), tuple(key))


def _angle_deg(cx, cy, ref):
    """图像坐标系方位角：右=0°，下=90°（顺时针为正），范围 [0,360)。"""
    dx = cx - ref[0]
    dy = cy - ref[1]
    if abs(dx) < 1e-9 and abs(dy) < 1e-9:
        return 0.0
    return float(math.degrees(math.atan2(dy, dx)) % 360.0)


def _iou(a, b):
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    x1, y1 = max(ax, bx), max(ay, by)
    x2, y2 = min(ax + aw, bx + bw), min(ay + ah, by + bh)
    if x2 <= x1 or y2 <= y1:
        return 0.0
    inter = (x2 - x1) * (y2 - y1)
    union = aw * ah + bw * bh - inter
    return float(inter / union) if union > 0 else 0.0


def _union_box(a, b):
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    x1, y1 = min(ax, bx), min(ay, by)
    x2, y2 = max(ax + aw, bx + bw), max(ay + ah, by + bh)
    return (x1, y1, x2 - x1, y2 - y1)


# ════════════════════════════════════════════════════════════════════
# 自检：合成图，不需要相机/场地。在板端跑（需要 cv2）：
#   python3 -m r1_vision.det_material
# ════════════════════════════════════════════════════════════════════
def _synth_scene(w=1280, h=720, objects=(), *, bg_bgr=(35, 38, 42),
                 noise=3.0, seed=1):
    """合成一张「深色台面 + 若干净色圆盘」的图。

    objects: [(color_id, cx, cy, radius_px), ...]
    用 color_model 的 HSV→BGR 反变换生成，保证颜色与分类器自洽，
    这样测试失败一定是**检测链路**的问题，不是配色对不上。
    """
    from .color_model import _hsv_to_bgr
    rng = np.random.default_rng(seed)
    img = np.empty((h, w, 3), np.float32)
    img[:] = np.array(bg_bgr, np.float32)
    if noise > 0:
        img += rng.normal(0.0, noise, img.shape).astype(np.float32)
    img = np.clip(img, 0, 255).astype(np.uint8)
    hsv_specs = {1: (2, 220, 200), 2: (30, 230, 230), 3: (120, 220, 200),
                 4: (60, 200, 170), 5: (0, 25, 28), 6: (99, 150, 235)}
    for color_id, cx, cy, r in objects:
        hh, ss, vv = hsv_specs[color_id]
        patch = np.zeros((2 * r, 2 * r, 3), np.uint8)
        patch[:] = (hh, ss, vv)
        bgr = _hsv_to_bgr(patch)
        cv2.circle(img, (int(cx), int(cy)), int(r), (-1, -1, -1), -1)
        # 用椭圆掩膜贴上去（抗锯齿靠叠加实现）
        ys, xs = np.ogrid[-r:r, -r:r]
        m = (xs * xs + ys * ys) <= r * r
        y0, y1 = cy - r, cy + r
        x0, x1 = cx - r, cx + r
        region = img[y0:y1, x0:x1]
        region[m] = bgr[m]
        img[y0:y1, x0:x1] = region
    # 轻微高斯模糊，模拟镜头
    img = cv2.GaussianBlur(img, (5, 5), 1.2)
    return img


def _selftest():
    ok = True

    def check(name, cond, detail=''):
        nonlocal ok
        if not cond:
            ok = False
        print('%s %s%s' % ('  OK ' if cond else '  !! ', name,
                           ('  ' + detail) if detail else ''))

    print('det_material 自检（合成图，无需相机）')

    # 1) 三件不同颜色、互不重叠
    det = MaterialDetector(processing_scale=1.0)
    img = _synth_scene(objects=[(1, 300, 300, 55), (4, 640, 300, 55),
                                (3, 980, 300, 55)])
    r = det.detect(img)
    check('三件全检出', r.count == 3, 'got %d %s' % (r.count, r.colors))
    check('颜色正确', sorted(r.colors) == [1, 3, 4], str(r.colors))
    check('无 error', r.error == '', r.error)
    if r.count == 3:
        d = {h.color_id: h for h in r.hits}
        check('质心误差 <4px',
              all(abs(d[c].center_x - x) < 4 and abs(d[c].center_y - 300) < 4
                  for c, x in ((1, 300), (4, 640), (3, 980))),
              ', '.join('%.1f,%.1f' % (d[c].center_x, d[c].center_y)
                        for c in (1, 4, 3)))
        check('面积接近 πr²',
              all(abs(d[c].area_px - math.pi * 55 * 55) < 0.35 * math.pi * 55 * 55
                  for c in (1, 4, 3)),
              ', '.join('%.0f' % d[c].area_px for c in (1, 4, 3)))

    # 2) 方位角：右0 下90 左180 上270
    #    ★ 这里必须放开 max_count：默认 3 会把第 4 件按面积截断掉，
    #      那样「上=270 缺失」看起来像方位角算错，其实是截断（自检踩过）。
    det2 = MaterialDetector(processing_scale=1.0, center_xy=(640, 360),
                            max_count=4)
    img2 = _synth_scene(objects=[(1, 1040, 360, 45), (2, 640, 640, 45),
                                 (3, 240, 360, 45), (4, 640, 90, 45)])
    r2 = det2.detect(img2)
    ang = {h.color_id: round(h.angle_deg) for h in r2.hits}
    check('方位角 右=0 下=90 左=180 上=270',
          ang.get(1) == 0 and ang.get(2) == 90
          and ang.get(3) == 180 and ang.get(4) == 270, str(ang))

    # 3) 太多候选按面积截断到 max_count
    det3 = MaterialDetector(processing_scale=1.0, max_count=3)
    img3 = _synth_scene(objects=[(1, 200, 200, 60), (2, 500, 200, 60),
                                 (3, 800, 200, 60), (4, 1100, 200, 60)])
    r3 = det3.detect(img3)
    check('截断到 max_count', r3.count == 3 and r3.unknown_count >= 1,
          'count=%d unknown=%d' % (r3.count, r3.unknown_count))

    # 4) 太小的噪点被忽略
    det4 = MaterialDetector(processing_scale=1.0)
    img4 = _synth_scene(objects=[(1, 640, 360, 8)])
    r4 = det4.detect(img4)
    check('小噪点不报物料', r4.count == 0, 'count=%d' % r4.count)

    # 5) 空白画面
    r5 = det4.detect(_synth_scene(objects=()))
    check('空画面 detected=False', r5.count == 0 and not r5.detected
          and r5.error == '')

    # 6) 稳定性：连投 confirm_need 帧才 stable
    det6 = MaterialDetector(processing_scale=1.0, confirm_need=3)
    img6 = _synth_scene(objects=[(1, 640, 360, 55)])
    seq = [det6.detect(img6) for _ in range(4)]
    check('第2帧未 stable', not seq[1].stable)
    check('第3帧 stable', seq[2].stable and seq[2].stable_frames >= 3,
          'frames=%d' % seq[2].stable_frames)
    img6b = _synth_scene(objects=[(2, 640, 360, 55)])
    s_after = det6.detect(img6b)
    check('换色后回到未 stable', not s_after.stable)

    # 7) 抓取区归属
    det7 = MaterialDetector(processing_scale=1.0,
                            slots={'left': (0, 0, 426, 720),
                                   'middle': (426, 0, 426, 720),
                                   'right': (852, 0, 428, 720)})
    img7 = _synth_scene(objects=[(1, 200, 360, 50), (2, 640, 360, 50),
                                 (3, 1080, 360, 50)])
    r7 = det7.detect(img7)
    got = {h.color_id: h.slot for h in r7.hits}
    check('抓取区归属', got == {1: 'left', 2: 'middle', 3: 'right'}, str(got))

    # 8) 坏输入不抛异常
    r8 = det4.detect(None)
    check('None 输入不崩', r8.count == 0 and r8.error != '', r8.error)
    r9 = det4.detect(np.zeros((0, 0, 3), np.uint8))
    check('空数组不崩', r9.count == 0 and r9.error != '', r9.error)

    # 9) 缩放一致性：scale=0.5 与 1.0 的质心差异应很小
    det_a = MaterialDetector(processing_scale=1.0)
    det_b = MaterialDetector(processing_scale=0.5)
    ra = det_a.detect(img)
    rb = det_b.detect(img)
    check('0.5 缩放检出数一致', ra.count == rb.count == 3,
          '%d vs %d' % (ra.count, rb.count))
    if ra.count == rb.count == 3:
        da = {h.color_id: h for h in ra.hits}
        db = {h.color_id: h for h in rb.hits}
        worst = max(math.hypot(da[c].center_x - db[c].center_x,
                               da[c].center_y - db[c].center_y)
                    for c in da)
        check('0.5 缩放质心偏差 <6px', worst < 6.0, '%.2fpx' % worst)

    print('  → %s' % ('全部通过' if ok else '有失败项'))
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(_selftest())
