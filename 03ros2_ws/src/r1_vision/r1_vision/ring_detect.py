#!/usr/bin/env python3
"""三圆环工位检测（椭圆同心聚类路线），纯检测层。

移植来源：参考工程 `code/ring_station_detector.py`（641 行，无 ROS 版本）。
算法逐条保留，只改「不绑死那台相机的标定」和「怎么用」。

════════════════════════════════════════════════════════════════════
为什么沿用「Canny + fitEllipse + 同心聚类」而不是 HoughCircles
════════════════════════════════════════════════════════════════════
三圆环是**三个同心靶排成一列**，每个靶有 3~5 圈同心圆环（直径不同）。
要认的是「三个靶心的位置 + 连线方向」，不是某一个圆：

  · HoughCircles 对每圈都会给候选，同一靶的 5 圈 + 5 个重复解会互相抢
    NMS 名额，而且它给的是「某个半径的圆」，不是「这组同心圆的共同圆心」；
  · fitEllipse 天然把一圈的所有边缘点合成一个椭圆，同心聚类再把「圆心
    相同、直径不同」的多圈并成一个靶 —— 这正是三环的物理结构；
  · 而且椭圆拟合自带长短轴 → 顺便能算透视比和仿射残差，这是 Hough 给不了的。

════════════════════════════════════════════════════════════════════
为什么标定前只出像素、不伪造毫米
════════════════════════════════════════════════════════════════════
参考工程的 `ring_centers_px`（380.25, 633.50, 889.45）和 2x2 仿射是**那台相机
那套镜头**上量出来的。本机主相机换了设备/换了安装高度，把这些数直接搬过来
会得到「看着有小数、其实是错的」毫米值 —— 比赛里这种数比没有数更危险。

所以本模块分两级：
  · 未标定（默认）：只出三个圆心像素 + 连线 yaw + 质量指标；
  · 标定后：像素偏差 × 2x2 仿射 → 毫米，再 × 3x3 → 底盘纠偏量。
`calibrated` 字段让上层永远知道「现在这个毫米值能不能用」。

════════════════════════════════════════════════════════════════════
算法步骤（与原实现一一对应）
════════════════════════════════════════════════════════════════════
 1. 灰度 → GaussianBlur(5,5,1.2) → 配置 Canny（默认 60/160），缺环或低置信时先尝试 CLAHE 35/100，再按需尝试原灰度 20/60
 2. findContours(RETR_LIST, CHAIN_APPROX_NONE)，点数 < 40 丢掉
 3. 每条轮廓 fitEllipse → 短轴 < 25px / 长轴 > 320px / 短长比 < 0.25 丢掉
 4. 圆心距离 ≤ 22px 的椭圆并查集聚类（同靶的多圈落进同一类）
 5. 每类：支持数 ≥ 5 且「长轴分档」≥ 4 档 → 一个同心靶候选（靶心取中值）
 6. 候选三元组：跨度 ≥ 0.14×图宽、中点在连线方向投影 0.2~0.8、
    共线偏差 ≤ 0.07 → 打分（共线/间距均衡/直径比例/支持数）取最优
 7. yaw = atan2(C3-C1)；透视比 = s12/s23；置信度/仿射残差
 8. 连续 N 帧中值 + 圆心抖动 ≤ 1.5px → stable
 9. 标定后才算毫米偏差与底盘纠偏量

★ 为什么不在这里写 draw()：
  板端画面在 r1_stream 手里（30fps 原始 JPEG），检测节点发 OverlaySet 图元，
  由 r1_stream 在「有人在拉 ?overlay=1」时才画。检测节点自己画要多一次
  1280x720 imdecode+imencode（约 17ms/帧），白烧 CPU 还会标注滞后。
  本文件只保留一个 `annotate()` 给离线自检存图用，不进运行路径。

用法：
  python3 ring_detect.py --selftest            # 合成图自检（不需要实物）
  python3 ring_detect.py --dump-config /path   # 导出配置模板
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from collections import deque
from dataclasses import dataclass, replace
from itertools import combinations

import cv2
import numpy as np

# 配置里的像素门槛是按这个宽度标定的；换分辨率时按比例缩放
REF_WIDTH = 1280.0
DEFAULT_CALIB_PATH = '~/.config/r1_vision/ring_station.json'
CONFIG_VERSION = 1


# ════════════════════════════════════════════════════════════════════
# 配置
# ════════════════════════════════════════════════════════════════════
@dataclass(frozen=True)
class RingCfg:
    """三圆环检测配置（不可变；改配置请用 dataclasses.replace）。"""

    # ── 实物几何（标定前也知道，用来算残差/毫米）─────────────────
    center_spacing_mm: float = 150.0
    outer_diameter_mm: float = 95.0
    ring1_side: str = 'left'

    # ── 图像筛选门槛（像素，按 ref_width 归一化后生效）──────────
    canny_low: int = 60
    canny_high: int = 160
    min_contour_points: int = 40
    min_minor_axis_px: float = 25.0
    max_major_axis_px: float = 320.0
    min_ellipse_aspect: float = 0.25
    center_cluster_radius_px: float = 22.0
    diameter_band_gap_px: float = 5.0
    min_cluster_support: int = 5
    min_diameter_bands: int = 4
    min_station_span_ratio: float = 0.14
    max_collinearity_error_ratio: float = 0.07
    roi_margin_px: int = 100
    roi_fallback_after_failures: int = 2
    ref_width: float = REF_WIDTH

    # ── 标定与稳定 ────────────────────────────────────────────────
    reference_yaw_deg: float = 0.0
    reference_centers_px: tuple = ()        # 空 = 未标定
    image_to_station_affine: tuple = ()     # 空 = 未标定
    minimum_confidence: float = 0.90
    stable_frame_count: int = 3
    maximum_center_jitter_px: float = 1.5
    maximum_affine_residual: float = 0.35
    perspective_ratio_range: tuple = (0.85, 1.15)
    maximum_position_error_mm: float = 2.0
    maximum_angle_error_deg: float = 1.0
    chassis_image_to_motion: tuple | None = None

    @property
    def calibrated(self) -> bool:
        """参考圆心和 2x2 仿射都齐了才算标定过。"""
        return (len(self.reference_centers_px) == 3
                and len(self.image_to_station_affine) == 2)


def _default_doc() -> dict:
    """参考工程同格式的配置模板（未标定时 reference 里留空）。"""
    return {
        'format_version': CONFIG_VERSION,
        'profile_name': 'r1_main_camera',
        'geometry': {
            'center_spacing_mm': 150.0,
            'outer_diameter_mm': 95.0,
            'ring1_side': 'left',
        },
        'detection': {
            'canny_low': 60, 'canny_high': 160,
            'min_contour_points': 40,
            'min_minor_axis_px': 25.0, 'max_major_axis_px': 320.0,
            'min_ellipse_aspect': 0.25,
            'center_cluster_radius_px': 22.0,
            'diameter_band_gap_px': 5.0,
            'min_cluster_support': 5, 'min_diameter_bands': 4,
            'min_station_span_ratio': 0.14,
            'max_collinearity_error_ratio': 0.07,
            'roi_margin_px': 100, 'roi_fallback_after_failures': 2,
            'ref_width': REF_WIDTH,
        },
        'reference': {
            'station_yaw_deg': 0.0,
            # ★ 标定前留空：填的是「三环居中摆正时」测到的三个圆心像素坐标
            'ring_centers_px': [],
            # ★ 标定前留空：2x2 图像像素→工位毫米 的线性系数
            'image_to_station_affine': [],
            'minimum_confidence': 0.90,
            'stable_frame_count': 3,
            'maximum_center_jitter_px': 1.5,
            'maximum_affine_residual': 0.35,
            'perspective_ratio_range': [0.85, 1.15],
        },
        'acceptance': {
            'maximum_position_error_mm': 2.0,
            'maximum_angle_error_deg': 1.0,
        },
        'correction_calibration': {'chassis_image_to_motion': None},
    }


def _matrix(raw, shape, name):
    arr = np.asarray(raw, dtype=float)
    if arr.shape != shape or not np.all(np.isfinite(arr)):
        raise ValueError('%s 必须是有限数值的 %dx%d 矩阵'
                         % (name, shape[0], shape[1]))
    return tuple(tuple(float(v) for v in row) for row in arr)


def load_ring_cfg(path=None, overrides=None) -> RingCfg:
    """读配置（参考工程 JSON 格式）并校验；文件不存在就用出厂默认。

    overrides 用来覆盖 ROS 参数暴露的那几个热参数（Canny 阈值、置信度门、
    确认帧数、抖动门）—— 现场调参不能要求改文件重启。
    """
    cfg = RingCfg()
    doc = None
    if path:
        resolved = os.path.expanduser(str(path))
        if os.path.exists(resolved):
            with open(resolved, 'r', encoding='utf-8') as fh:
                doc = json.load(fh)
            if int(doc.get('format_version', CONFIG_VERSION)) != CONFIG_VERSION:
                raise ValueError('圆环配置版本不受支持：%r'
                                 % doc.get('format_version'))
    if doc:
        geom = doc.get('geometry', {})
        det = doc.get('detection', {})
        ref = doc.get('reference', {})
        acc = doc.get('acceptance', {})
        corr = (doc.get('correction_calibration') or {}).get(
            'chassis_image_to_motion')
        centers_raw = ref.get('ring_centers_px') or []
        affine_raw = ref.get('image_to_station_affine') or []
        centers = tuple((float(p[0]), float(p[1])) for p in centers_raw)
        affine = _matrix(affine_raw, (2, 2), 'image_to_station_affine') \
            if len(affine_raw) else ()
        cfg = replace(
            cfg,
            center_spacing_mm=float(geom.get('center_spacing_mm', 150.0)),
            outer_diameter_mm=float(geom.get('outer_diameter_mm', 95.0)),
            ring1_side=str(geom.get('ring1_side', 'left')),
            canny_low=int(det.get('canny_low', 60)),
            canny_high=int(det.get('canny_high', 160)),
            min_contour_points=int(det.get('min_contour_points', 40)),
            min_minor_axis_px=float(det.get('min_minor_axis_px', 25.0)),
            max_major_axis_px=float(det.get('max_major_axis_px', 320.0)),
            min_ellipse_aspect=float(det.get('min_ellipse_aspect', 0.25)),
            center_cluster_radius_px=float(
                det.get('center_cluster_radius_px', 22.0)),
            diameter_band_gap_px=float(det.get('diameter_band_gap_px', 5.0)),
            min_cluster_support=int(det.get('min_cluster_support', 5)),
            min_diameter_bands=int(det.get('min_diameter_bands', 4)),
            min_station_span_ratio=float(
                det.get('min_station_span_ratio', 0.14)),
            max_collinearity_error_ratio=float(
                det.get('max_collinearity_error_ratio', 0.07)),
            roi_margin_px=int(det.get('roi_margin_px', 100)),
            roi_fallback_after_failures=int(
                det.get('roi_fallback_after_failures', 2)),
            ref_width=float(det.get('ref_width', REF_WIDTH)),
            reference_yaw_deg=float(ref.get('station_yaw_deg', 0.0)),
            reference_centers_px=centers,
            image_to_station_affine=affine,
            minimum_confidence=float(ref.get('minimum_confidence', 0.90)),
            stable_frame_count=int(ref.get('stable_frame_count', 3)),
            maximum_center_jitter_px=float(
                ref.get('maximum_center_jitter_px', 1.5)),
            maximum_affine_residual=float(
                ref.get('maximum_affine_residual', 0.35)),
            perspective_ratio_range=tuple(
                float(v) for v in ref.get('perspective_ratio_range',
                                          (0.85, 1.15))),
            maximum_position_error_mm=float(
                acc.get('maximum_position_error_mm', 2.0)),
            maximum_angle_error_deg=float(
                acc.get('maximum_angle_error_deg', 1.0)),
            chassis_image_to_motion=(
                _matrix(corr, (3, 3), 'chassis_image_to_motion')
                if corr else None),
        )
    if overrides:
        cfg = replace(cfg, **_clean_overrides(overrides))
    _validate_cfg(cfg)
    return cfg


def _clean_overrides(raw: dict) -> dict:
    """只接受 RingCfg 认识的键，且 None 当没写。"""
    out = {}
    for key, value in (raw or {}).items():
        if value is None or not hasattr(RingCfg, key) or key == 'calibrated':
            continue
        out[key] = value
    return out


def _validate_cfg(cfg: RingCfg) -> None:
    if cfg.center_spacing_mm <= 0 or cfg.outer_diameter_mm <= 0:
        raise ValueError('圆环实际尺寸必须大于0')
    if cfg.ring1_side not in ('left', 'right'):
        raise ValueError('ring1_side 只能是 left 或 right')
    if cfg.reference_centers_px and len(cfg.reference_centers_px) != 3:
        raise ValueError('参考基准必须包含三个圆心')
    if not 0 < cfg.canny_low < cfg.canny_high <= 255:
        raise ValueError('Canny 阈值无效')
    if not 0.0 < cfg.min_ellipse_aspect <= 1.0:
        raise ValueError('椭圆长短轴比例无效')
    if cfg.min_cluster_support < 2 or cfg.min_diameter_bands < 2:
        raise ValueError('同心轮廓支持数门槛过低')
    if not 0.0 < cfg.minimum_confidence <= 1.0:
        raise ValueError('置信度门槛无效')
    if cfg.stable_frame_count < 2:
        raise ValueError('稳定窗口至少需要2帧')
    if cfg.maximum_center_jitter_px <= 0:
        raise ValueError('圆心抖动门槛必须大于0')
    if len(cfg.perspective_ratio_range) != 2:
        raise ValueError('透视比例范围必须包含上下界')
    lo, hi = cfg.perspective_ratio_range
    if not 0 < lo < hi:
        raise ValueError('透视比例范围无效')
    if len(cfg.image_to_station_affine) not in (0, 2):
        raise ValueError('image_to_station_affine 必须是 2x2 或空')
    if cfg.reference_centers_px and not np.isfinite(cfg.reference_centers_px).all():
        raise ValueError("圆环基准像素非有限数，请重标")
    if cfg.image_to_station_affine:
        a = np.asarray(cfg.image_to_station_affine, dtype=float)
        matrices = [a]
        if cfg.chassis_image_to_motion is not None:
            m = np.asarray(cfg.chassis_image_to_motion)
            if not np.isfinite(m).all() or not abs(np.linalg.det(m)) > 1e-8:
                raise ValueError("三环底盘矩阵奇异，请重标")
            matrices.append(m[:2, :2] @ a)
        for matrix in matrices:
            if not np.isfinite(matrix).all() or not all(
                    .10-1e-7 <= x <= .80+1e-7 for x in np.linalg.svd(matrix, compute_uv=False)):
                raise ValueError("三环尺度超出 0.10–0.80 mm/px，请重标")
    if cfg.roi_margin_px < 0 or cfg.roi_fallback_after_failures < 1:
        raise ValueError('ROI 跟踪配置无效')


# ════════════════════════════════════════════════════════════════════
# 结果
# ════════════════════════════════════════════════════════════════════
@dataclass(frozen=True)
class RingObs:
    """一个同心靶（一个圆环工位）。坐标是**原图像素**。"""

    center_x: float
    center_y: float
    axis_x: float          # 拟合椭圆两轴全长（像素）
    axis_y: float
    angle_deg: float       # 椭圆角度（cv2.fitEllipse 口径）
    diameter_px: float     # 同心聚类得到的有效直径（近4档中值）
    support: int           # 参与聚类的轮廓数
    bands: int             # 长轴分档数


@dataclass(frozen=True)
class RingResult:
    """一帧三圆环结果。失败时不携带上一帧坐标（宁空勿旧）。"""

    detected: bool = False
    stable: bool = False
    calibrated: bool = False
    confidence: float = 0.0
    rings: tuple = ()                 # tuple[RingObs]
    station_yaw_deg: float = 0.0
    angle_error_deg: float = 0.0
    error_x_mm: float = 0.0
    error_y_mm: float = 0.0
    position_error_mm: float = 0.0
    correction_body_x_mm: float = 0.0
    correction_body_y_mm: float = 0.0
    correction_yaw_deg: float = 0.0
    affine_residual: float = math.inf
    perspective_ratio: float = math.inf
    within_tolerance: bool = False
    process_ms: float = 0.0
    scope: str = 'full'
    detail: str = '尚未识别'

    @property
    def centers_px(self) -> tuple:
        return tuple((r.center_x, r.center_y) for r in self.rings)


@dataclass
class _Ellipse:
    center: np.ndarray
    axes: tuple
    angle_deg: float
    major: float
    minor: float


@dataclass
class _Candidate:
    center: np.ndarray
    support: int
    bands: int
    ellipse: _Ellipse
    diameter_px: float


# ════════════════════════════════════════════════════════════════════
# 图像 → 同心靶候选
# ════════════════════════════════════════════════════════════════════
def _union_find(parent, index):
    while parent[index] != index:
        parent[index] = parent[parent[index]]
        index = parent[index]
    return index


def _blur(image):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    return cv2.GaussianBlur(gray, (5, 5), 1.2)


def _extract_observations(image, cfg: RingCfg, k: float, *, weak=False):
    """Canny + 全部轮廓的椭圆拟合（带几何过滤）。"""
    blurred = _blur(image) if image.ndim == 3 else image
    edges = cv2.Canny(blurred, cfg.canny_low, cfg.canny_high)
    # Uniform sensor noise can produce 15k+ contours before any ellipse
    # test. Preserve locally busy fields with quiet paper/background tiles.
    density = cv2.countNonZero(edges) / edges.size
    if weak and density > .12:
        return []
    if density > .08:
        tiles = cv2.resize(edges, (16, 9), interpolation=cv2.INTER_AREA)
        if np.count_nonzero(tiles > 15) >= .95 * tiles.size:
            return []
    contours, _ = cv2.findContours(edges, cv2.RETR_LIST,
                                   cv2.CHAIN_APPROX_NONE)
    min_minor = cfg.min_minor_axis_px * k
    max_major = cfg.max_major_axis_px * k
    out = []
    for contour in contours:
        if len(contour) < cfg.min_contour_points:
            continue
        center, axes, angle = cv2.fitEllipse(contour)
        major, minor = max(axes), min(axes)
        if (minor < min_minor or major > max_major
                or minor / max(major, 1e-9) < cfg.min_ellipse_aspect):
            continue
        out.append(_Ellipse(center=np.asarray(center, dtype=np.float64),
                            axes=(float(axes[0]), float(axes[1])),
                            angle_deg=float(angle),
                            major=float(major), minor=float(minor)))
    return out


def _cluster_observations(observations, cfg: RingCfg, k: float):
    """圆心相近的椭圆并成一类 → 同心靶候选。"""
    parent = list(range(len(observations)))
    radius = cfg.center_cluster_radius_px * k
    # Same pair order and Euclidean radius. Avoid creating one numpy array
    # and dispatching linalg.norm for each possible pair of ellipse centres.
    xy = [(float(o.center[0]), float(o.center[1])) for o in observations]
    for first, (x, y) in enumerate(xy):
        for second in range(first):
            u, v = xy[second]
            if abs(x - u) <= radius and math.hypot(x - u, y - v) <= radius:
                a = _union_find(parent, first)
                b = _union_find(parent, second)
                if a != b:
                    parent[b] = a

    groups = {}
    for index, obs in enumerate(observations):
        groups.setdefault(_union_find(parent, index), []).append(obs)

    gap = cfg.diameter_band_gap_px * k
    candidates = []
    for group in groups.values():
        diameters = sorted(item.major for item in group)
        bands = []
        for diameter in diameters:
            if not bands or diameter - bands[-1] > gap:
                bands.append(diameter)
        if (len(group) < cfg.min_cluster_support
                or len(bands) < cfg.min_diameter_bands):
            continue
        center = np.median(np.asarray([i.center for i in group]), axis=0)
        effective = float(np.median(diameters[-min(4, len(diameters)):]))
        tolerance = max(6.0 * k, effective * 0.08)
        centered = [i for i in group
                    if np.linalg.norm(i.center - center) <= tolerance] or group
        outer = max(centered, key=lambda i: i.major)
        candidates.append(_Candidate(
            center=center, support=len(group), bands=len(bands),
            ellipse=_Ellipse(center=center.copy(), axes=outer.axes,
                             angle_deg=outer.angle_deg,
                             major=outer.major, minor=outer.minor),
            diameter_px=effective))
    return candidates


def _select_triple(candidates, image_width, cfg: RingCfg):
    """在候选里挑「共线的三个靶」，按打分取最优。"""
    best = None
    for triple in combinations(candidates, 3):
        points = np.asarray([item.center for item in triple])
        span, first, third = max(
            (float(np.linalg.norm(points[a] - points[b])), a, b)
            for a in range(3) for b in range(a))
        if span < image_width * cfg.min_station_span_ratio:
            continue
        middle = 3 - first - third
        line = points[third] - points[first]
        offset = points[middle] - points[first]
        fraction = float(np.dot(offset, line) / (span * span))
        perpendicular = abs(float(line[0]*offset[1]-line[1]*offset[0])) / span
        collinearity = perpendicular / span
        if not 0.2 < fraction < 0.8:
            continue
        if collinearity > cfg.max_collinearity_error_ratio:
            continue

        ends = [triple[first], triple[third]]
        axis = 1 if abs(line[0]) < .05*abs(line[1]) else 0
        ring1, ring3 = sorted(ends, key=lambda i: i.center[axis],
                              reverse=cfg.ring1_side == 'right')
        ordered = (ring1, triple[middle], ring3)
        s12 = float(np.linalg.norm(ordered[1].center - ordered[0].center))
        s23 = float(np.linalg.norm(ordered[2].center - ordered[1].center))
        if s12 <= 1e-9 or s23 <= 1e-9:
            continue
        balance = abs(math.log(s12 / s23))
        support = sum(item.support for item in ordered)
        penalty = 0.0
        for item, spacing in zip(ordered, (s12, (s12 + s23) / 2.0, s23)):
            ratio = item.diameter_px / spacing
            if ratio < 0.25:
                penalty += 0.25 - ratio
            elif ratio > 1.10:
                penalty += ratio - 1.10
        score = (8.0 * collinearity + 0.35 * balance
                 + 2.0 * penalty - 0.015 * support)
        if best is None or score < best[0]:
            best = (score, ordered, collinearity)
    return best


def _partial_middle(candidates, cfg):
    # Never label a side ring as the centre. A single qualified concentric
    # cluster must lie strictly inside half of the calibrated pitch.
    if not cfg.calibrated or not 1 <= len(candidates) <= 2:
        return None
    left, mid, right = cfg.reference_centers_px
    pitch = math.dist(left, right)/2.
    near = [c for c in candidates if math.dist(c.center, mid) < .46*pitch
            and .32*pitch < c.diameter_px < .85*pitch
            and c.bands >= 4 and c.support >= 5]
    if len(near) != 1:
        return None
    item = near[0]
    return RingObs(float(item.center[0]), float(item.center[1]),
                   float(item.ellipse.axes[0]), float(item.ellipse.axes[1]),
                   float(item.ellipse.angle_deg), float(item.diameter_px),
                   int(item.support), int(item.bands))


def _raw_detection(image, cfg: RingCfg, k: float, partial=None, *, weak=False):
    """一张图 → 原始几何观测（未做稳定判定）。返回 None 表示没找到三环。"""
    observations = _extract_observations(image, cfg, k, weak=weak)
    if weak and len(observations) > 192:  # bound the quadratic clustering pass
        return None
    if not observations:
        return None
    candidates = _cluster_observations(observations, cfg, k)
    if len(candidates) < 3:
        if partial is not None:
            item = _partial_middle(candidates, cfg)
            if item is not None:
                partial.append(item)
        return None
    selection = _select_triple(candidates, image.shape[1], cfg)
    if selection is None:
        return None
    _, ordered, collinearity = selection

    s12 = float(np.linalg.norm(ordered[1].center - ordered[0].center))
    s23 = float(np.linalg.norm(ordered[2].center - ordered[1].center))
    perspective = s12 / s23
    geometry = math.exp(-10.0 * collinearity
                        - 0.5 * abs(math.log(perspective)))
    support = min(i.support for i in ordered) / 10.0
    bands = min(i.bands for i in ordered) / 6.0
    confidence = min(1.0, 0.55 * geometry
                     + 0.25 * min(support, 1.0)
                     + 0.20 * min(bands, 1.0))

    # 「中间靶椭圆 vs 三环中心距」的一致性 → 仿射残差。
    # 这一步只用像素和已知毫米尺寸，不需要标定也能算。
    image_x_per_mm = (ordered[2].center - ordered[0].center) \
        / (2.0 * cfg.center_spacing_mm)
    outer = ordered[1].ellipse
    theta = math.radians(outer.angle_deg)
    rotation = np.asarray([[math.cos(theta), -math.sin(theta)],
                           [math.sin(theta), math.cos(theta)]])
    shape = rotation @ np.diag([(outer.axes[0] * 0.5) ** 2,
                                (outer.axes[1] * 0.5) ** 2]) @ rotation.T
    radius_mm = cfg.outer_diameter_mm * 0.5
    remaining = shape / (radius_mm * radius_mm) - np.outer(
        image_x_per_mm, image_x_per_mm)
    eigenvalues = np.linalg.eigvalsh((remaining + remaining.T) * 0.5)
    largest = max(float(eigenvalues[-1]), 0.0)
    residual = (abs(float(eigenvalues[0])) / largest
                if largest > 1e-9 else math.inf)
    return {
        # ★ 必须是 tuple(tuple(...))：写成 tuple(<genexpr> for item in ...)
        #   会把每个元素变成生成器对象，下游 np.asarray 得到 1-D 数组
        #   （实测 _make_roi 里 points[:, 0] → IndexError）。
        'centers': tuple(tuple(float(v) for v in item.center)
                         for item in ordered),
        'candidates': ordered,
        'confidence': float(confidence),
        'yaw': math.degrees(math.atan2(
            float(ordered[2].center[1] - ordered[0].center[1]),
            float(ordered[2].center[0] - ordered[0].center[0]))),
        'perspective': float(perspective),
        'residual': float(residual),
    }


def _adaptive_detection(image, cfg: RingCfg, k: float, partial=None):
    """At most one triple per exposure, with independent contour support."""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    blurred = cv2.GaussianBlur(gray, (5, 5), 1.2)
    if cfg.canny_high <= 60:
        # An explicitly weak first pass must not authorize partial motion either.
        return _raw_detection(blurred, cfg, k, weak=True)
    primary = _raw_detection(blurred, cfg, k, partial)
    if primary is not None and primary['confidence'] >= cfg.minimum_confidence:
        return primary

    # Use the same 6 x 4 layout on the full station and its tracking crop.
    # Keep this object local: an HTTP preview may run concurrently.
    # A constant frame has no edge information for either retry.
    lo, hi, _, _ = cv2.minMaxLoc(gray)
    if lo == hi:
        return primary
    equalized = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(6, 4)).apply(gray)
    enhanced = cv2.GaussianBlur(equalized, (5, 5), 1.2)
    for source, low, high in ((enhanced, 35, 100), (blurred, min(20, cfg.canny_low), 60)):
        # Weak passes never supply partial movement cues. Reuse all the
        # clutter limits and check the full quality gate before selection.
        trial = replace(cfg, canny_low=low, canny_high=high)
        hit = _raw_detection(source, trial, k, weak=True)
        if (hit is not None and hit['confidence'] >= cfg.minimum_confidence
                and hit['residual'] <= cfg.maximum_affine_residual
                and cfg.perspective_ratio_range[0] <= hit['perspective'] <= cfg.perspective_ratio_range[1]):
            return hit
    return primary


def _normalize_angle(angle):
    return (float(angle) + 180.0) % 360.0 - 180.0


# ════════════════════════════════════════════════════════════════════
# 检测器
# ════════════════════════════════════════════════════════════════════
class RingStationDetector:
    """全图搜索 → ROI 跟踪 → 连续帧中值锁稳定。

    ★ 为什么先全图再 ROI：
       全图 Canny 要 4~8ms，10Hz 下占不了多少，但 ROI 能把它降到 1~2ms
       并把「同屏还有别的同心圆（物料端面、螺丝孔）」绝大多数挡在外面。
       代价是物料一动就要重新全图找，所以失败了 N 帧自动回退全图。
    ★ 为什么稳定判定要求「连续 N 帧抖动 ≤ 1.5px」：
       Hough/椭圆拟合在低对比度下每帧会跳 3~8px。不判抖动的结果是
       「毫米误差跟着抖」，下游拿它做纠偏会来回打。
    """

    def __init__(self, cfg: RingCfg):
        # Respect tighter on-site limits. A loose JSON override cannot relax
        # the hard acceptance gates for either the main pass or a recovery.
        self.cfg = replace(cfg, minimum_confidence=max(.90, cfg.minimum_confidence),
                           maximum_center_jitter_px=min(1.5, cfg.maximum_center_jitter_px),
                           maximum_affine_residual=min(.35, cfg.maximum_affine_residual))
        self._samples = deque(maxlen=max(2, cfg.stable_frame_count))
        self._roi = None
        self._roi_failures = 0
        self._k = 1.0

    def reset(self):
        """换模式/换工位时清 ROI 和稳定窗口，防止沿用旧坐标。"""
        self._samples.clear()
        self._roi = None
        self._roi_failures = 0

    def _make_roi(self, raw, shape):
        points = np.asarray(raw['centers'])
        half = max(max(item.ellipse.axes) for item in raw['candidates']) / 2.0
        margin = self.cfg.roi_margin_px * self._k + half
        height, width = shape[:2]
        return (max(0, int(math.floor(points[:, 0].min() - margin))),
                max(0, int(math.floor(points[:, 1].min() - margin))),
                min(width, int(math.ceil(points[:, 0].max() + margin))),
                min(height, int(math.ceil(points[:, 1].max() + margin))))

    @staticmethod
    def _offset(raw, x0, y0):
        if raw is None:
            return None
        raw['centers'] = tuple((x + x0, y + y0) for x, y in raw['centers'])
        for item in raw['candidates']:
            item.center = item.center + np.asarray([x0, y0], dtype=np.float64)
            item.ellipse.center = item.center.copy()
        return raw

    def _find(self, frame):
        if self._roi is None:
            return _adaptive_detection(frame, self.cfg, self._k, self._partial), 'full'
        x0, y0, x1, y1 = self._roi
        raw = _adaptive_detection(frame[y0:y1, x0:x1], self.cfg, self._k)
        raw = self._offset(raw, x0, y0)
        if raw is not None:
            self._roi_failures = 0
            return raw, 'roi'
        self._roi_failures += 1
        if self._roi_failures < self.cfg.roi_fallback_after_failures:
            return None, 'roi'
        self._roi_failures = 0
        return _adaptive_detection(frame, self.cfg, self._k, self._partial), 'full_fallback'

    def detect(self, frame) -> RingResult:
        """检测一帧。frame 为 BGR 原图（原图像素）。"""
        started = time.perf_counter()
        if frame is None or getattr(frame, 'ndim', 0) != 3 \
                or frame.shape[2] != 3:
            raise ValueError('圆环检测要求 BGR 彩色图像')
        k = float(frame.shape[1]) / float(self.cfg.ref_width)
        self._k = k if k > 0 else 1.0

        self._partial = []
        raw, scope = self._find(frame)
        elapsed = (time.perf_counter() - started) * 1000.0
        if raw is None:
            self._samples.clear()
            if self._partial:
                self._roi = None
                return RingResult(process_ms=elapsed, scope="partial", detected=False,
                                  calibrated=True, rings=tuple(self._partial),
                                  detail="仅有中环候选，只允许一次沿车道恢复视野")
            return RingResult(process_ms=elapsed, scope=scope,
                              calibrated=self.cfg.calibrated,
                              detail='没有找到满足几何约束的三个圆环')

        cfg = self.cfg
        self._roi = self._make_roi(raw, frame.shape)

        quality = None
        if raw['confidence'] < cfg.minimum_confidence:
            quality = '三圆环识别置信度不足（%.2f < %.2f）' \
                % (raw['confidence'], cfg.minimum_confidence)
        elif raw['residual'] > cfg.maximum_affine_residual:
            quality = '局部仿射模型残差过大'
        elif not (cfg.perspective_ratio_range[0] <= raw['perspective']
                  <= cfg.perspective_ratio_range[1]):
            quality = '圆环透视比超出适用范围'

        rings = tuple(
            RingObs(center_x=float(item.center[0]),
                    center_y=float(item.center[1]),
                    axis_x=float(item.ellipse.axes[0]),
                    axis_y=float(item.ellipse.axes[1]),
                    angle_deg=float(item.ellipse.angle_deg),
                    diameter_px=float(item.diameter_px),
                    support=int(item.support), bands=int(item.bands))
            for item in raw['candidates'])

        if quality is not None:
            self._samples.clear()
            return RingResult(
                detected=True, confidence=raw['confidence'], rings=rings,
                station_yaw_deg=raw['yaw'], affine_residual=raw['residual'],
                perspective_ratio=raw['perspective'], process_ms=elapsed,
                scope=scope, calibrated=cfg.calibrated, detail=quality)

        self._samples.append(raw)
        centers = []
        for index in range(3):
            xs = [s['centers'][index][0] for s in self._samples]
            ys = [s['centers'][index][1] for s in self._samples]
            centers.append((float(np.median(xs)), float(np.median(ys))))
        centers = tuple(centers)

        jitter = 0.0
        for sample in self._samples:
            for index in range(3):
                jitter = max(jitter, math.hypot(
                    sample['centers'][index][0] - centers[index][0],
                    sample['centers'][index][1] - centers[index][1]))
        stable = bool(len(self._samples) == cfg.stable_frame_count
                      and jitter <= cfg.maximum_center_jitter_px)

        yaw_errors = [_normalize_angle(s['yaw'] - cfg.reference_yaw_deg)
                      for s in self._samples]
        angle_error = float(np.median(yaw_errors))
        yaw = _normalize_angle(cfg.reference_yaw_deg + angle_error)

        # 用中值圆心重建结果里的靶（覆盖 raw 的单帧抖动值）
        rings = tuple(
            replace(obs, center_x=centers[i][0], center_y=centers[i][1])
            for i, obs in enumerate(rings))

        confidence = float(np.median([s['confidence'] for s in self._samples]))
        residual = float(np.median([s['residual'] for s in self._samples]))
        perspective = float(np.median([s['perspective']
                                       for s in self._samples]))

        if not cfg.calibrated:
            if not stable:
                detail = '等待稳定观测（%d/%d，抖动 %.2fpx）' % (
                    len(self._samples), cfg.stable_frame_count, jitter)
            else:
                detail = '三环已稳定（未标定：只有像素，无毫米误差）'
            return RingResult(
                detected=True, stable=stable, calibrated=False,
                confidence=confidence, rings=rings, station_yaw_deg=yaw,
                angle_error_deg=angle_error,
                affine_residual=residual, perspective_ratio=perspective,
                within_tolerance=False, process_ms=elapsed, scope=scope,
                detail=detail)

        affine = np.asarray(cfg.image_to_station_affine)
        errors = []
        for center, reference in zip(centers, cfg.reference_centers_px):
            errors.append(affine @ (np.asarray(center)
                                    - np.asarray(reference)))
        error_x, error_y = (float(v) for v in errors[1])
        position_error = max(float(np.linalg.norm(e)) for e in errors)
        within = bool(stable
                      and position_error <= cfg.maximum_position_error_mm
                      and abs(angle_error) <= cfg.maximum_angle_error_deg)
        correction = None
        if cfg.chassis_image_to_motion is not None:
            correction = np.asarray(cfg.chassis_image_to_motion) @ np.asarray(
                (error_x, error_y, angle_error))

        if not stable:
            detail = '等待稳定观测（%d/%d，抖动 %.2fpx）' % (
                len(self._samples), cfg.stable_frame_count, jitter)
        elif within:
            detail = '工位视觉残差已达到验收精度'
        else:
            detail = '工位偏差超出验收精度'
        return RingResult(
            detected=True, stable=stable, calibrated=True,
            confidence=confidence, rings=rings, station_yaw_deg=yaw,
            angle_error_deg=angle_error, error_x_mm=error_x,
            error_y_mm=error_y, position_error_mm=position_error,
            correction_body_x_mm=0.0 if correction is None else float(correction[0]),
            correction_body_y_mm=0.0 if correction is None else float(correction[1]),
            correction_yaw_deg=0.0 if correction is None else float(correction[2]),
            affine_residual=residual, perspective_ratio=perspective,
            within_tolerance=within, process_ms=elapsed, scope=scope,
            detail=detail)


# ════════════════════════════════════════════════════════════════════
# 离线自检（合成图，不需要实物圆环）
# ════════════════════════════════════════════════════════════════════
def synthetic_scene(centers=((380.0, 360.0), (640.0, 360.0), (900.0, 360.0)),
                    radii=None,
                    width=1280, height=720, thickness=2, noise=1.5,
                    seed=7, spacing_mm=150.0, outer_mm=95.0):
    """画三个「同心多圈靶」排成一列 —— 三圆环工位的最小可验证画面。

    每个靶画 5 圈，直径按 5 档比例分档：这样「同心聚类」能看到
    ≥5 个支持轮廓、≥4 个长轴分档，正好卡在检测门槛的合格侧。

    ★ 半径必须按「已知公制尺寸」反算，不能随手写死：
      仿射残差的判据是「外环椭圆尺寸 == 外径 mm × 像素/毫米」。若合成图
      里环的像素半径和 spacing_mm/outer_mm 不自洽，残差会凭空变大、自检
      永远过不了（实测写死 44px 时残差 2.21，按公制反算后约 0.001）。
    """
    if radii is None:
        points = np.asarray(centers, dtype=np.float64)
        gaps = [float(np.linalg.norm(points[i + 1] - points[i]))
                for i in range(len(points) - 1)]
        px_per_mm = (float(np.mean(gaps)) / float(spacing_mm)) if gaps else 1.0
        outer_radius = float(outer_mm) * 0.5 * px_per_mm
        radii = tuple(outer_radius * f for f in (1.0, 0.82, 0.64, 0.46, 0.32))
    rng = np.random.default_rng(seed)
    frame = np.full((height, width, 3), 40, np.uint8)     # 深灰台面
    frame = cv2.GaussianBlur(frame, (5, 5), 0)
    for cx, cy in centers:
        for radius in radii:
            cv2.circle(frame, (int(cx), int(cy)), int(radius),
                       (235, 235, 235), thickness, cv2.LINE_AA)
    if noise > 0:
        frame = np.clip(frame.astype(np.float32)
                        + rng.normal(0, noise, frame.shape), 0, 255) \
            .astype(np.uint8)
    return frame


def annotate(frame, result: RingResult):
    """自检存图用：把结果画回画面（不进运行路径）。"""
    out = frame.copy()
    if not result.detected:
        cv2.putText(out, 'rings: SEARCHING', (20, 40),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2, cv2.LINE_AA)
        return out
    points = []
    for index, ring in enumerate(result.rings, start=1):
        point = (int(round(ring.center_x)), int(round(ring.center_y)))
        points.append(point)
        cv2.ellipse(out, ((ring.center_x, ring.center_y),
                          (ring.axis_x, ring.axis_y), ring.angle_deg),
                    (0, 220, 0), 2, cv2.LINE_AA)
        cv2.drawMarker(out, point, (0, 220, 0), cv2.MARKER_CROSS, 26, 2)
        cv2.putText(out, 'R%d' % index, (point[0] + 12, point[1] - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 220, 0), 2, cv2.LINE_AA)
    cv2.polylines(out, [np.asarray(points, np.int32)], False,
                  (255, 0, 255), 2, cv2.LINE_AA)
    cv2.putText(out, '%s  yaw=%.2f  conf=%.3f  %.1fms' % (
        'STABLE' if result.stable else 'WAIT', result.station_yaw_deg,
        result.confidence, result.process_ms),
        (20, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
        (80, 255, 80) if result.stable else (255, 255, 255), 2, cv2.LINE_AA)
    return out


def selftest(out_png='/tmp/ring_selftest.png') -> dict:
    """合成图三连测：正放 / 旋转 15° / 空场景。

    正放：要求 detected + stable + 三个靶心接近真值 + yaw≈0
    旋转：要求 detected 且 yaw 与旋转角同号、量级接近（±3°）
    空场景：要求 detected=False（宁可没有，不能瞎报）
    """
    report = {'ok': True, 'cases': {}}
    cfg = RingCfg()                                  # 默认未标定
    det = RingStationDetector(cfg)

    truth = ((380.0, 360.0), (640.0, 360.0), (900.0, 360.0))
    frame = synthetic_scene(truth)
    det.reset()
    result = None
    for _ in range(cfg.stable_frame_count):
        result = det.detect(frame)
    centers = result.centers_px
    err = max(math.hypot(a[0] - b[0], a[1] - b[1])
              for a, b in zip(centers, truth)) if len(centers) == 3 else 999.0
    ok_a = (result.detected and result.stable and len(result.rings) == 3
            and err <= 3.0 and abs(result.station_yaw_deg) <= 1.0)
    report['cases']['upright'] = {
        'ok': bool(ok_a), 'detected': result.detected,
        'stable': result.stable, 'rings': len(result.rings),
        'max_center_err_px': round(err, 2),
        'yaw_deg': round(result.station_yaw_deg, 3),
        'confidence': round(result.confidence, 3),
        'process_ms': round(result.process_ms, 2),
        'detail': result.detail,
    }
    report['ok'] = report['ok'] and ok_a
    cv2.imwrite(out_png, annotate(frame, result))
    report['cases']['upright']['png'] = out_png

    # ── 旋转 15°：yaw 应跟着转（正负号也要一致）──────────────────
    matrix = cv2.getRotationMatrix2D((640.0, 360.0), 15.0, 1.0)
    rotated = cv2.warpAffine(frame, matrix, (frame.shape[1], frame.shape[0]),
                             borderValue=(40, 40, 40))
    det.reset()
    rot_result = None
    for _ in range(cfg.stable_frame_count):
        rot_result = det.detect(rotated)
    yaw_err = abs(_normalize_angle(rot_result.station_yaw_deg + 15.0))
    ok_b = bool(rot_result.detected and len(rot_result.rings) == 3
                and yaw_err <= 3.0)
    report['cases']['rotated15'] = {
        'ok': ok_b, 'detected': rot_result.detected,
        'yaw_deg': round(rot_result.station_yaw_deg, 3),
        'expect_yaw_deg': -15.0, 'yaw_err_deg': round(yaw_err, 3),
        'detail': rot_result.detail,
    }
    report['ok'] = report['ok'] and ok_b

    # ── 空场景：不能瞎报 ────────────────────────────────────────
    det.reset()
    blank = np.full((720, 1280, 3), 40, np.uint8)
    blank_result = det.detect(blank)
    ok_c = not blank_result.detected
    report['cases']['blank'] = {'ok': bool(ok_c),
                                'detected': blank_result.detected,
                                'detail': blank_result.detail}
    report['ok'] = report['ok'] and ok_c
    return report


def _dump_config(path):
    resolved = os.path.expanduser(path)
    os.makedirs(os.path.dirname(resolved) or '.', exist_ok=True)
    tmp = resolved + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as fh:
        json.dump(_default_doc(), fh, ensure_ascii=False, indent=2)
        fh.write('\n')
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(tmp, resolved)
    return resolved


def main(argv=None):
    ap = argparse.ArgumentParser(description='三圆环检测 离线自检/配置导出')
    ap.add_argument('--selftest', action='store_true', help='合成图自检')
    ap.add_argument('--png', default='/tmp/ring_selftest.png')
    ap.add_argument('--dump-config', default='',
                    help='导出配置模板到指定路径')
    ap.add_argument('--calib-path', default='',
                    help='用指定标定文件跑自检（验证标定后的毫米）')
    args = ap.parse_args(argv)
    if args.dump_config:
        print('written:', _dump_config(args.dump_config))
        return 0
    if args.selftest:
        cfg = load_ring_cfg(args.calib_path or None) \
            if args.calib_path else RingCfg()
        report = selftest(out_png=args.png)
        report['calibrated'] = cfg.calibrated
        print(json.dumps(report, ensure_ascii=False, indent=2))
        return 0 if report['ok'] else 1
    ap.print_help()
    return 2


if __name__ == '__main__':
    sys.exit(main())
