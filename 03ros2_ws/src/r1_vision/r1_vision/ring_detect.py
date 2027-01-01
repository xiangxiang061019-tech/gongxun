"""GCCAR-STK-01-A3S station detector. No ROS or camera access.

A half-size FRST or an independently validated ellipse supplies seeds only.
Both cold detection and tracking measure signed edges on the original image,
solve a weighted four-parameter similarity in the level camera and return
native sensor coordinates. A clipped pair is guidance only, never a pose.
Re-loadable version 1 profiles keep their native reference pixels and affine.
"""

from __future__ import annotations

import json
import math
import os
import sys
import time
from collections import deque
from dataclasses import dataclass, field, replace
from itertools import combinations

import cv2
import numpy as np

if __name__ == "__main__" and not __package__:
    from pathlib import Path

    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    __package__ = "r1_vision"

# 配置里的像素门槛是按这个宽度标定的；换分辨率时按比例缩放
REF_WIDTH = 1280.0
DEFAULT_CALIB_PATH = "~/.config/r1_vision/ring_station.json"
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
    ring1_side: str = "left"
    body_reference_uv: tuple = ()
    direct: bool = False
    predicted_span_px: float = 0.0
    feature_plane: object | None = None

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
    mask_bottom_ratio: float = 0.0  # 0 disables, 0.86 masks rows at y >= 0.86*h

    # ── 标定与稳定 ────────────────────────────────────────────────
    reference_yaw_deg: float = 0.0
    reference_centers_px: tuple = ()  # 空 = 未标定
    image_to_station_affine: tuple = ()  # 空 = 未标定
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
        return len(self.reference_centers_px) == 3 and len(self.image_to_station_affine) == 2


def _default_doc() -> dict:
    """参考工程同格式的配置模板（未标定时 reference 里留空）。"""
    return {
        "format_version": CONFIG_VERSION,
        "profile_name": "r1_main_camera",
        "geometry": {
            "center_spacing_mm": 150.0,
            "outer_diameter_mm": 95.0,
            "ring1_side": "left",
        },
        "detection": {
            "canny_low": 60,
            "canny_high": 160,
            "min_contour_points": 40,
            "min_minor_axis_px": 25.0,
            "max_major_axis_px": 320.0,
            "min_ellipse_aspect": 0.25,
            "center_cluster_radius_px": 22.0,
            "diameter_band_gap_px": 5.0,
            "min_cluster_support": 5,
            "min_diameter_bands": 4,
            "min_station_span_ratio": 0.14,
            "max_collinearity_error_ratio": 0.07,
            "roi_margin_px": 100,
            "roi_fallback_after_failures": 2,
            "ref_width": REF_WIDTH,
            "mask_bottom_ratio": 0.0,
        },
        "reference": {
            "station_yaw_deg": 0.0,
            # ★ 标定前留空：填的是「三环居中摆正时」测到的三个圆心像素坐标
            "ring_centers_px": [],
            # ★ 标定前留空：2x2 图像像素→工位毫米 的线性系数
            "image_to_station_affine": [],
            "minimum_confidence": 0.90,
            "stable_frame_count": 3,
            "maximum_center_jitter_px": 1.5,
            "maximum_affine_residual": 0.35,
            "perspective_ratio_range": [0.85, 1.15],
        },
        "acceptance": {
            "maximum_position_error_mm": 2.0,
            "maximum_angle_error_deg": 1.0,
        },
        "correction_calibration": {"chassis_image_to_motion": None},
    }


def _matrix(raw, shape, name):
    arr = np.asarray(raw, dtype=float)
    if arr.shape != shape or not np.all(np.isfinite(arr)):
        raise ValueError("%s 必须是有限数值的 %dx%d 矩阵" % (name, shape[0], shape[1]))
    return tuple(tuple(float(v) for v in row) for row in arr)


def direct_axes(cfg, ext, plane=None):
    """The physical R1->R3 vector is the negative longitudinal body axis."""
    if not ext or not ext.get("rot_2x2"):
        return replace(cfg, direct=True, feature_plane=plane)
    a, b = ext["rot_2x2"][0]
    if not np.isfinite([a, b]).all() or abs(np.hypot(a, b) - 1.0) > 1.0e-4:
        raise ValueError("车体参考方向无效")
    ppm = plane.focal / (plane.depth - plane.effective) if plane is not None else float(ext["ppm"])
    return replace(
        cfg,
        direct=True,
        ring1_side="left",
        body_reference_uv=(-float(a), -float(b)),
        predicted_span_px=300.0 * ppm,
        feature_plane=plane,
    )


def ring_profile_path(path=None) -> str:
    """Resolve the same default on the vision and mission processes.

    An explicit tuning path takes precedence. No implicit load inside
    load_ring_cfg() so the no-file fallback is always a fresh RingCfg.
    """
    path = str(path or "").strip()
    if not path:
        home = os.environ.get("R1_CONFIG_HOME")
        path = os.path.join(home, "r1_vision", "ring_station.json") if home else DEFAULT_CALIB_PATH
    return os.path.expanduser(path)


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
            with open(resolved, "r", encoding="utf-8") as fh:
                doc = json.load(fh)
            if int(doc.get("format_version", CONFIG_VERSION)) != CONFIG_VERSION:
                raise ValueError("圆环配置版本不受支持：%r" % doc.get("format_version"))
    if doc:
        geom = doc.get("geometry", {})
        det = doc.get("detection", {})
        ref = doc.get("reference", {})
        acc = doc.get("acceptance", {})
        corr = (doc.get("correction_calibration") or {}).get("chassis_image_to_motion")
        centers_raw = ref.get("ring_centers_px") or []
        affine_raw = ref.get("image_to_station_affine") or []
        centers = tuple((float(p[0]), float(p[1])) for p in centers_raw)
        affine = _matrix(affine_raw, (2, 2), "image_to_station_affine") if len(affine_raw) else ()
        cfg = replace(
            cfg,
            center_spacing_mm=float(geom.get("center_spacing_mm", 150.0)),
            outer_diameter_mm=float(geom.get("outer_diameter_mm", 95.0)),
            ring1_side=str(geom.get("ring1_side", "left")),
            canny_low=int(det.get("canny_low", 60)),
            canny_high=int(det.get("canny_high", 160)),
            min_contour_points=int(det.get("min_contour_points", 40)),
            min_minor_axis_px=float(det.get("min_minor_axis_px", 25.0)),
            max_major_axis_px=float(det.get("max_major_axis_px", 320.0)),
            min_ellipse_aspect=float(det.get("min_ellipse_aspect", 0.25)),
            center_cluster_radius_px=float(det.get("center_cluster_radius_px", 22.0)),
            diameter_band_gap_px=float(det.get("diameter_band_gap_px", 5.0)),
            min_cluster_support=int(det.get("min_cluster_support", 5)),
            min_diameter_bands=int(det.get("min_diameter_bands", 4)),
            min_station_span_ratio=float(det.get("min_station_span_ratio", 0.14)),
            max_collinearity_error_ratio=float(det.get("max_collinearity_error_ratio", 0.07)),
            roi_margin_px=int(det.get("roi_margin_px", 100)),
            roi_fallback_after_failures=int(det.get("roi_fallback_after_failures", 2)),
            ref_width=float(det.get("ref_width", REF_WIDTH)),
            mask_bottom_ratio=float(det.get("mask_bottom_ratio", 0.0)),
            reference_yaw_deg=float(ref.get("station_yaw_deg", 0.0)),
            reference_centers_px=centers,
            image_to_station_affine=affine,
            minimum_confidence=float(ref.get("minimum_confidence", 0.90)),
            stable_frame_count=int(ref.get("stable_frame_count", 3)),
            maximum_center_jitter_px=float(ref.get("maximum_center_jitter_px", 1.5)),
            maximum_affine_residual=float(ref.get("maximum_affine_residual", 0.35)),
            perspective_ratio_range=tuple(
                float(v) for v in ref.get("perspective_ratio_range", (0.85, 1.15))
            ),
            maximum_position_error_mm=float(acc.get("maximum_position_error_mm", 2.0)),
            maximum_angle_error_deg=float(acc.get("maximum_angle_error_deg", 1.0)),
            chassis_image_to_motion=(
                _matrix(corr, (3, 3), "chassis_image_to_motion") if corr else None
            ),
        )
    if overrides:
        cfg = replace(cfg, **_clean_overrides(overrides))
    _validate_cfg(cfg)
    return cfg


def _clean_overrides(raw: dict) -> dict:
    """只接受 RingCfg 认识的键，且 None 当没写。"""
    out = {}
    for key, value in (raw or {}).items():
        if value is None or not hasattr(RingCfg, key) or key == "calibrated":
            continue
        out[key] = value
    return out


def _validate_cfg(cfg: RingCfg) -> None:
    if (
        not all(
            map(
                math.isfinite,
                (
                    cfg.center_spacing_mm,
                    cfg.outer_diameter_mm,
                    cfg.predicted_span_px,
                    cfg.ref_width,
                ),
            )
        )
        or cfg.predicted_span_px < 0.0
    ):
        raise ValueError("圆环几何和预测跨度须为有限有效值")
    if cfg.center_spacing_mm <= 0 or cfg.outer_diameter_mm <= 0:
        raise ValueError("圆环实际尺寸必须大于0")
    if not 0.0 <= cfg.mask_bottom_ratio < 1.0 or not cfg.ref_width > 0.0:
        raise ValueError("底盘遮罩起点须为 0（禁用）或 0 到 1 之间的比例")
    if len(cfg.body_reference_uv) and (
        len(cfg.body_reference_uv) != 2
        or not np.isfinite(cfg.body_reference_uv).all()
        or math.hypot(*cfg.body_reference_uv) < 1.0e-6
    ):
        raise ValueError("车体方向向量无效")
    if cfg.ring1_side not in ("left", "right"):
        raise ValueError("ring1_side 只能是 left 或 right")
    if cfg.reference_centers_px and len(cfg.reference_centers_px) != 3:
        raise ValueError("参考基准必须包含三个圆心")
    if not 0 < cfg.canny_low < cfg.canny_high <= 255:
        raise ValueError("Canny 阈值无效")
    if not 0.0 < cfg.min_ellipse_aspect <= 1.0:
        raise ValueError("椭圆长短轴比例无效")
    if cfg.min_cluster_support < 2 or cfg.min_diameter_bands < 2:
        raise ValueError("同心轮廓支持数门槛过低")
    if not 0.0 < cfg.minimum_confidence <= 1.0:
        raise ValueError("置信度门槛无效")
    if cfg.stable_frame_count < 2:
        raise ValueError("稳定窗口至少需要2帧")
    if cfg.maximum_center_jitter_px <= 0:
        raise ValueError("圆心抖动门槛必须大于0")
    if len(cfg.perspective_ratio_range) != 2:
        raise ValueError("透视比例范围必须包含上下界")
    lo, hi = cfg.perspective_ratio_range
    if not 0 < lo < hi:
        raise ValueError("透视比例范围无效")
    if len(cfg.image_to_station_affine) not in (0, 2):
        raise ValueError("image_to_station_affine 必须是 2x2 或空")
    if cfg.reference_centers_px and (
        np.shape(cfg.reference_centers_px) != (3, 2)
        or not np.isfinite(cfg.reference_centers_px).all()
        or math.dist(cfg.reference_centers_px[0], cfg.reference_centers_px[2]) <= 1.0e-6
    ):
        raise ValueError("圆环基准像素无效，请重标")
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
                0.10 - 1e-7 <= x <= 0.80 + 1e-7 for x in np.linalg.svd(matrix, compute_uv=False)
            ):
                raise ValueError("三环尺度超出 0.10–0.80 mm/px，请重标")
    if cfg.roi_margin_px < 0 or cfg.roi_fallback_after_failures < 1:
        raise ValueError("ROI 跟踪配置无效")


# ════════════════════════════════════════════════════════════════════
# 结果
# ════════════════════════════════════════════════════════════════════
@dataclass(frozen=True)
class RingObs:
    """一个同心靶（一个圆环工位）。坐标是**原图像素**。"""

    center_x: float
    center_y: float
    axis_x: float  # 拟合椭圆两轴全长（像素）
    axis_y: float
    angle_deg: float  # 椭圆角度（cv2.fitEllipse 口径）
    diameter_px: float  # 同心聚类得到的有效直径（近4档中值）
    support: int  # 参与聚类的轮廓数
    bands: int  # 独立有效墨线数
    refined_ok: bool = False
    refine_rms_px: float = math.inf
    angular_coverage: float = 0.0
    ring_band_count: int = 0
    solid_bands: int = 0
    dashed_bands: int = 0
    coarse_method: str = ""
    # Measured stroke-centre diameters in level pixels. Zero means missing.
    outer_dashed_diameter_px: float = 0.0
    solid5_diameter_px: float = 0.0


@dataclass(frozen=True)
class RingResult:
    """一帧三圆环结果。失败时不携带上一帧坐标（宁空勿旧）。"""

    detected: bool = False
    stable: bool = False
    calibrated: bool = False
    confidence: float = 0.0
    rings: tuple = ()  # tuple[RingObs]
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
    scope: str = "full"
    detail: str = "尚未识别"
    refined_ok: bool = False
    refine_rms_px: float = math.inf
    angular_coverage: float = 0.0
    ring_band_count: int = 0
    solid_bands: int = 0
    dashed_bands: int = 0
    coarse_method: str = ""
    # Measured stroke-centre diameters in level pixels. Zero means missing.
    outer_dashed_diameter_px: float = 0.0
    solid5_diameter_px: float = 0.0
    rigid_residual_px: float = math.inf
    pitch_px: float = 0.0
    u_mid: float = 0.0
    v_mid: float = 0.0
    level_centers: tuple = ()
    exposure_centers_px: tuple = ()  # instantaneous native grid before temporal smoothing
    guidance_px: tuple = ()
    middle_index: int = -1
    missing_ring: int = 0
    reacquired: bool = False
    failure: str = ""
    _lens: object = field(default=None, repr=False, compare=False)

    @property
    def solved_centers_px(self) -> tuple:
        """R1, R2, R3 in native pixels. Keep the observation list measured-only."""
        if self.scope == "occlusion" and self.detected and len(self.level_centers) == 3:
            native = self._lens.native(np.asarray(self.level_centers, dtype=float))
            return tuple(tuple(map(float, point)) for point in native)
        return self.centers_px

    @property
    def recovery_cue(self):
        """Only the measured middle crosses the legacy one-point ROS bridge."""
        if (
            self.scope == "partial_pair"
            and not self.detected
            and not self.stable
            and len(self.rings) == 2
            and self.middle_index in (0, 1)
            and self.missing_ring == (1 if self.middle_index == 0 else 3)
            and all(r.refined_ok for r in self.rings)
        ):
            return self.rings[self.middle_index]
        return None

    @property
    def centers_px(self) -> tuple:
        return tuple((r.center_x, r.center_y) for r in self.rings)


def ring_metrics(result):
    """JSON diagnostics for both individual observations and the station."""
    item = {}
    for name in (
        "refined_ok",
        "refine_rms_px",
        "angular_coverage",
        "ring_band_count",
        "solid_bands",
        "dashed_bands",
        "coarse_method",
        "outer_dashed_diameter_px",
        "solid5_diameter_px",
        "rigid_residual_px",
        "pitch_px",
        "guidance_px",
        "middle_index",
        "missing_ring",
        "reacquired",
        "failure",
    ):
        if hasattr(result, name):
            value = getattr(result, name)
            if isinstance(value, float):
                value = round(value, 5) if math.isfinite(value) else None
            item[name] = value
    return item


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
    ellipse: _Ellipse | None
    diameter_px: float
    chart_radius_px: float = 0.0


# ════════════════════════════════════════════════════════════════════
# 图像 → 同心靶候选
# ════════════════════════════════════════════════════════════════════
def _components(xy, radius):
    """Transitive radius clusters. Propagate component ids in NumPy, including chains."""
    labels = np.arange(len(xy))
    if len(xy) < 2:
        return labels
    diff = xy[:, None] - xy[None]
    near = np.einsum("ijk,ijk->ij", diff, diff) <= radius**2
    first, second = np.nonzero(np.tril(near, -1))
    while first.size:
        u, v = labels[first], labels[second]
        roots = labels.copy()
        np.minimum.at(roots, np.maximum(u, v), np.minimum(u, v))
        labels = roots[roots[labels]]
        separate = labels[first] != labels[second]
        first, second = first[separate], second[separate]
    return labels


def _blur(image):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    return cv2.GaussianBlur(gray, (5, 5), 1.2)


def _ellipse_seed(contour):
    """A filled ellipse has principal area moments a²/4 and b²/4.

    Keep the sampled least-squares ellipse for open arcs and broken edges.
    Only complete, near-elliptic contours can take the moment shortcut. The
    result seeds the native image pass, which uses independent radial samples.
    """
    moments = cv2.moments(contour)
    area = moments["m00"]
    if area > 110.0:
        xx, yy, xy = (moments[k] / area for k in ("mu20", "mu02", "mu11"))
        trace = xx + yy
        gap = math.hypot(xx - yy, 2 * xy)
        if (
            gap < trace
            and abs(area - 2.0 * math.pi * math.sqrt((trace - gap) * (trace + gap))) < 0.004 * area
        ):
            theta = 0.5 * math.degrees(math.atan2(2 * xy, xx - yy))
            axes = math.sqrt(8.0 * (trace - gap)), math.sqrt(8.0 * (trace + gap))
            return (moments["m10"] / area, moments["m01"] / area), axes, theta + 90.0
    stride = max(1, len(contour) // 56)
    seed = contour if stride == 1 else np.ascontiguousarray(contour[::stride])
    return cv2.fitEllipse(seed)


def _extract_observations(image, cfg: RingCfg, k: float):
    """Rank closed contours by shape and area *before* fitting any ellipses."""
    edges = cv2.Canny(image, cfg.canny_low, cfg.canny_high)
    contours, _ = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    lower, upper = cfg.min_minor_axis_px * k, cfg.max_major_axis_px * k
    ranked = []
    for contour in contours:
        if len(contour) < max(5, cfg.min_contour_points):
            continue
        _, _, w, h = cv2.boundingRect(contour)
        if min(w, h) < 0.8 * lower or max(w, h) > 1.15 * upper:
            continue
        area = cv2.contourArea(contour)
        length = cv2.arcLength(contour, True)
        circularity = 4.0 * math.pi * area / max(1.0, length * length)
        if circularity < 0.22:
            # Canny traces a broken arc out and back. Its enclosed area may
            # be almost zero even with 300 degrees of good ink. Rank that
            # arc by its hull, with a penalty compared to a closed stroke.
            if length < 2.0 * max(w, h) or min(w, h) < 0.58 * max(w, h):
                continue
            hull = cv2.convexHull(contour)
            area = cv2.contourArea(hull)
            length = cv2.arcLength(hull, True)
            circularity = 0.66 * 4.0 * math.pi * area / max(1.0, length * length)
            if circularity < 0.47:
                continue
        if not 0.28 * lower**2 < area < upper**2:
            continue
        closure = min(1.0, area / (math.pi * 0.25 * w * h))
        score = circularity * closure * math.sqrt(area)
        ranked.append((score, contour))
    ranked.sort(key=lambda item: -item[0])
    out = []
    for _, contour in ranked[:256]:
        center, axes, angle = _ellipse_seed(contour)
        major, minor = max(axes), min(axes)
        if lower <= minor <= major <= upper and minor >= major * cfg.min_ellipse_aspect:
            out.append(
                _Ellipse(
                    np.asarray(center, dtype=float),
                    tuple(map(float, axes)),
                    float(angle),
                    float(major),
                    float(minor),
                )
            )
    return out


def _cluster_observations(observations, cfg: RingCfg, k: float):
    """圆心相近的椭圆并成一类 → 同心靶候选。"""
    xy = np.asarray([o.center for o in observations], float).reshape(-1, 2)
    labels = _components(xy, cfg.center_cluster_radius_px * k)
    groups = {}
    for label, obs in zip(labels, observations):
        groups.setdefault(label, []).append(obs)

    gap = cfg.diameter_band_gap_px * k
    candidates = []
    for group in groups.values():
        diameters = sorted(item.major for item in group)
        bands = []
        for diameter in diameters:
            if not bands or diameter - bands[-1] > gap:
                bands.append(diameter)
        # A three-band seed still requires signed multi-band energy proof.
        if len(group) < min(3, cfg.min_cluster_support) or len(bands) < min(
            3, cfg.min_diameter_bands
        ):
            continue
        center = np.median(np.asarray([i.center for i in group]), axis=0)
        effective = float(np.median(diameters[-min(4, len(diameters)) :]))
        tolerance = max(6.0 * k, effective * 0.08)
        centered = [i for i in group if math.dist(i.center, center) <= tolerance] or group
        outer = max(centered, key=lambda i: i.major)
        candidates.append(
            _Candidate(
                center=center,
                support=len(group),
                bands=len(bands),
                ellipse=_Ellipse(
                    center=center.copy(),
                    axes=outer.axes,
                    angle_deg=outer.angle_deg,
                    major=outer.major,
                    minor=outer.minor,
                ),
                diameter_px=effective,
            )
        )
    return candidates


def _select_triple(candidates, image_width, cfg: RingCfg):
    """在候选里挑「共线的三个靶」，按打分取最优。"""
    # Bound C(n,3) in busy images. Such dense ambiguity must not command a move.
    if len(candidates) > 16:
        return None
    best = None
    for triple in combinations(candidates, 3):
        points = np.asarray([item.center for item in triple])
        span, first, third = max(
            (float(np.linalg.norm(points[a] - points[b])), a, b) for a in range(3) for b in range(a)
        )
        if span < image_width * cfg.min_station_span_ratio:
            continue
        middle = 3 - first - third
        line = points[third] - points[first]
        offset = points[middle] - points[first]
        fraction = float(np.dot(offset, line) / (span * span))
        perpendicular = abs(float(line[0] * offset[1] - line[1] * offset[0])) / span
        collinearity = perpendicular / span
        if not 0.2 < fraction < 0.8:
            continue
        if collinearity > cfg.max_collinearity_error_ratio:
            continue

        ends = [triple[first], triple[third]]
        # A signed body axis, then the saved directed reference, never a near-90° x test.
        axis = cfg.body_reference_uv
        if not len(axis) and cfg.reference_centers_px:
            axis = np.subtract(cfg.reference_centers_px[2], cfg.reference_centers_px[0])
            if cfg.ring1_side == "right":
                axis = -axis
        if len(axis) == 0:
            axis = (1.0, 0.0) if abs(line[0]) >= abs(line[1]) else (0.0, 1.0)
        ring1, ring3 = sorted(
            ends,
            key=lambda item: float(np.dot(item.center, axis)),
            reverse=cfg.ring1_side == "right",
        )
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
        score = 8.0 * collinearity + 0.35 * balance + 2.0 * penalty - 0.015 * support
        if best is None or score < best[0]:
            best = (score, ordered, collinearity)
    return best


def _normalize_angle(angle):
    return (float(angle) + 180.0) % 360.0 - 180.0


def rigid_station(centers, weights):
    """Weighted four-DoF fit of c_i = mid + i * [dx,dy], i in {-1,0,1}.

    The polar representation of the two fitted slopes gives yaw and 150 mm
    pitch. Test all independent observations, including low-weight ones.
    """
    xy = np.asarray(centers, dtype=np.float64)
    w = np.asarray(weights, dtype=np.float64)
    if (
        xy.shape != (3, 2)
        or w.shape != (3,)
        or not np.isfinite(xy).all()
        or not np.isfinite(w).all()
        or min(w) <= 0.0
    ):
        raise ValueError("invalid station observations")
    total, slope, square = w.sum(), w[2] - w[0], w[2] + w[0]
    determinant = total * square - slope * slope
    if determinant < 1.0e-12:
        raise ValueError("degenerate station")
    a, b = w @ xy, w[2] * xy[2] - w[0] * xy[0]
    mid = (square * a - slope * b) / determinant
    step = (total * b - slope * a) / determinant
    model = np.array([mid - step, mid, mid + step])
    delta = xy - model
    residual = float(np.sqrt(np.max(np.einsum("ij,ij->i", delta, delta))))
    return model, math.hypot(*step), math.degrees(math.atan2(step[1], step[0])), residual


def _unclipped(level, radius, lens, shape):
    """Require the complete physical rim, including the software mask."""
    from .radial import rays

    border = lens.native(np.asarray(level)[:, None, :] + radius * rays(48))
    h, w = shape[:2]
    return ((border.min(axis=1) > 1.0) & (border.max(axis=1) < (w - 2.0, h - 2.0))).all(axis=1)


def _empty_slot(frame, lens, center, radius, seeds):
    """Require an unobstructed, blank alternative before suggesting a recovery."""
    from .radial import rays

    if any(math.dist(seed.center, center) < radius for seed in seeds):
        return False
    # A missed detection is not evidence of empty paper. Check concentric
    # strokes, shadow edges and coloured objects in the actual native image.
    radial = np.linspace(0.0, radius, 64)[:, None, None]
    uv = np.rint(lens.native(center + radial * rays(72))).astype(int)
    h, w = frame.shape[:2]
    if (uv < 0).any() or (uv >= (w, h)).any():
        return False
    sample = frame[uv[:, :, 1], uv[:, :, 0]].astype(np.float32)
    if sample.ndim == 3:
        if np.percentile(np.ptp(sample, axis=2), 90) > 50:
            return False
        sample = sample.mean(axis=2)
    return np.median(sample) > 35 and np.percentile(np.ptp(sample, axis=0), 75) < 55


def _outer(fit):
    if fit.legacy:
        return max(fit.diameters)
    return fit.dashed6 or fit.solid5 * (95.0 / 85.0)


def _diameter_error(fits, expected):
    """On the level plane, estimate the outer scale and test the two strokes.

    A missing dashed line remains missing. The independent solid-5 scale is
    converted with the drawing's 85:95 ratio only for the consistency test.
    """
    e = max(abs(_outer(fit) / expected - 1.0) for fit in fits)
    for hit in fits:
        if hit.solid5 and hit.dashed6:
            e = max(e, abs((hit.solid5 / hit.dashed6) * (95.0 / 85.0) - 1.0))
    return e


def _observations(fits, level, native, lens, method):
    # Estimate native ellipse axes from projected opposite diameters without
    # ever moving a centre to the midpoint of a perspective ellipse.
    r = np.array([_outer(row) * 0.5 for row in fits])
    if lens.enabled:
        points = level[:, None, :] + r[:, None, None] * _CARDINAL
        uv = lens.native(points)
        u, v = uv[:, 0] - uv[:, 2], uv[:, 1] - uv[:, 3]
        xx, yy = u[:, 0] ** 2 + v[:, 0] ** 2, u[:, 1] ** 2 + v[:, 1] ** 2
        xy2 = 2 * (u[:, 0] * u[:, 1] + v[:, 0] * v[:, 1])
        gap = np.hypot(xx - yy, xy2)
        major, minor = (
            np.sqrt(0.5 * (xx + yy + gap)),
            np.sqrt(np.maximum(0.0, 0.5 * (xx + yy - gap))),
        )
        angle = np.degrees(0.5 * np.arctan2(xy2, xx - yy))
    else:
        major = minor = 2.0 * r
        angle = np.zeros(len(fits))
    observations = []
    for i, fit in enumerate(fits):
        count = fit.solid_bands + fit.dashed_bands
        observations.append(
            RingObs(
                float(native[i, 0]),
                float(native[i, 1]),
                float(major[i]),
                float(minor[i]),
                float(angle[i]),
                math.sqrt(major[i] * minor[i]),
                fit.support,
                count,
                refined_ok=True,
                refine_rms_px=fit.rms,
                angular_coverage=fit.coverage,
                ring_band_count=count,
                solid_bands=fit.solid_bands,
                dashed_bands=fit.dashed_bands,
                coarse_method=method,
                outer_dashed_diameter_px=fit.dashed6,
                solid5_diameter_px=fit.solid5,
            )
        )
    return tuple(observations)


_CARDINAL = np.array([[1.0, 0.0], [0.0, 1.0], [-1.0, 0.0], [0.0, -1.0]])


def _metrics(fits):
    return dict(
        refine_rms_px=max(r.rms for r in fits),
        angular_coverage=min(r.coverage for r in fits),
        solid_bands=min(r.solid_bands for r in fits),
        dashed_bands=min(r.dashed_bands for r in fits),
        ring_band_count=min(r.solid_bands + r.dashed_bands for r in fits),
        solid5_diameter_px=fits[1].solid5,
        outer_dashed_diameter_px=fits[1].dashed6,
    )


class _Rejected(ValueError):
    def __init__(self, reason, **fields):
        super().__init__(reason)
        self.fields = fields


class RingStationDetector:
    """Track first. Reacquire on the same frame. Never promote a seed."""

    def __init__(self, cfg: RingCfg, *, optics=None):
        _validate_cfg(cfg)
        self.optics = optics
        self.cfg = replace(
            cfg,
            minimum_confidence=max(0.90, cfg.minimum_confidence),
            maximum_center_jitter_px=min(1.5, cfg.maximum_center_jitter_px),
            maximum_affine_residual=min(0.35, cfg.maximum_affine_residual),
        )
        self._samples = deque(maxlen=cfg.stable_frame_count + 1)
        self.reset()

    def reset(self):
        self._samples.clear()
        self._track = None
        self._view = self._lens = self._anchor = None
        self.search_ms = 0.0
        self.refined_count = 0
        self.coarse_ms = 0.0

    def _scale(self, lens):
        cfg = self.cfg
        axis = cfg.body_reference_uv
        span = cfg.predicted_span_px
        if cfg.reference_centers_px and (not len(axis) or not span):
            ref = lens.points(cfg.reference_centers_px)
            if not len(axis):
                # Saved points are already in physical slot order. Undo the
                # optional side flip once, before the common sorting step.
                axis = tuple(ref[0] - ref[2] if cfg.ring1_side == "right" else ref[2] - ref[0])
            if not span:
                span = math.dist(ref[2], ref[0])
        return axis, span * 0.5

    def _seeds(self, gray, lens, method):
        from . import ring_frst

        cfg = self.cfg
        h, w = gray.shape
        _, pitch = self._scale(lens)
        if pitch:
            r = pitch * cfg.outer_diameter_mm / (4.0 * cfg.center_spacing_mm)
            # Jacobian-adjusted normals vote in level pixels.
            low = high = r
        else:
            low, high = 0.032 * w, 0.09 * w
        if method == "frst":
            start = time.perf_counter()
            hits = ring_frst.search(gray, low, high, lens=lens)
            self.coarse_ms = (time.perf_counter() - start) * 1000.0
        else:
            k = w / cfg.ref_width
            # Local contrast recovery is strictly a coarse operation.
            blur = cv2.GaussianBlur(gray, (3, 3), 0.66)
            obs = _extract_observations(blur, cfg, k)
            groups = _cluster_observations(obs, cfg, k)
            lo, hi = cv2.minMaxLoc(gray)[:2]
            if len(groups) < 3 and hi > lo:
                enhanced = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(6, 4)).apply(gray)
                weak = replace(
                    cfg, canny_low=min(30, cfg.canny_low), canny_high=min(80, cfg.canny_high)
                )
                for sigma in (0.66, 1.0):
                    alternative = _cluster_observations(
                        _extract_observations(cv2.GaussianBlur(enhanced, (3, 3), sigma), weak, k),
                        weak,
                        k,
                    )
                    if len(alternative) >= 3:
                        groups = alternative
                        break
            groups.sort(key=lambda item: (item.bands, item.support), reverse=True)
            groups = groups[:16]
            # The outer continuous contour is solid 5. Its 0.91 scale is
            # a seed only. Signed edge fitting measures the two strokes.
            if len(groups) < 2:
                return []
            hits = ring_frst.validate(
                gray,
                [x.center for x in groups],
                max(3, int(0.50 * low)),
                int(1.12 * high + 0.5),
                lens=lens,
            )
        if len(hits) < 2:
            return []
        native = np.array([(hit.x, hit.y) for hit in hits]) * 2.0 + 0.5
        points = lens.points(native)
        charts = {}
        if method == "ellipse" and not (cfg.direct or cfg.calibrated or lens.enabled):
            # Uncalibrated five-solid charts can have a non-metric pitch.
            # Both sides of the outer ink are present as paired contours.
            # Half-image diameter equals native radius. Keep the FRST energy
            # check and do not substitute an individual contour for a fit.
            charts = {
                tuple(g.center): g.diameter_px for g in groups if g.bands >= 5 and g.support >= 15
            }
        return [
            _Candidate(
                pt,
                hit.support,
                int(hit.energy // 24),
                None,
                4.0 * hit.radius,
                charts.get((hit.x, hit.y), 0.0),
            )
            for pt, hit in zip(points, hits)
        ]

    def _temporal(self, model, rms):
        """A one-frame excursion cannot authorise locking or drag the pose."""
        cfg = self.cfg
        n = cfg.stable_frame_count
        self._samples.append((model, 1.0 / (0.001 + rms * rms)))
        if len(self._samples) < n:
            return model, False
        data = np.array([row[0] for row in self._samples])
        anchor = np.median(data, axis=0)
        e = data - anchor
        good = np.flatnonzero(
            (np.einsum("ijk,ijk->ij", e, e) <= cfg.maximum_center_jitter_px**2).all(axis=1)
        )
        if len(good) < n or good[-1] != len(data) - 1:
            return model, False
        good = good[-n:]
        weights = np.array([self._samples[i][1] for i in good])
        xy = data[good]
        avg = np.einsum("i,ijk->jk", weights, xy) / weights.sum()
        delta = xy - avg
        if np.max(np.einsum("ijk,ijk->ij", delta, delta)) > cfg.maximum_center_jitter_px**2:
            return model, False
        return avg, True

    def _complete(self, frame, lens, seeds, radius, method, *, legacy_only=False):
        from .radial import refine_many

        cfg = self.cfg
        fits = refine_many(frame, seeds, radius, lens=lens)
        if len(fits) != 3 or len({q.legacy for q in fits}) != 1:
            raise ValueError("incomplete or mixed targets")
        if legacy_only:
            # A chart has three continuous outer strokes with roughly equal
            # spacing. Never reinterpret a failed dashed print as a chart.
            for row in fits:
                if not row.legacy or row.coverage < 0.80 or len(row.diameters) != 3:
                    raise ValueError("not a continuous-tone chart")
                a, b, c = row.diameters
                if not (
                    0.60 <= a / c <= 0.68
                    and 0.78 <= b / c <= 0.86
                    and abs(b - 0.5 * (a + c)) < 0.025 * c
                ):
                    raise ValueError("nonuniform chart spacing")
        individual = np.array([row.level for row in fits])
        weights = [row.coverage / (row.rms**2 + 0.001) for row in fits]
        model, pitch, yaw, rigid = rigid_station(individual, weights)
        info = _metrics(fits)
        if not (info["refine_rms_px"] <= 0.55 and info["angular_coverage"] >= 0.28):
            raise _Rejected("径向精修残差或角度覆盖率超限", **info)
        if not (rigid <= 1.5 and pitch > 1.0):
            raise _Rejected("三环独立中心偏离刚体 %.3f px" % rigid, rigid_residual_px=rigid, **info)
        diameter = pitch * cfg.outer_diameter_mm / cfg.center_spacing_mm
        if not _unclipped(individual, 0.5 * diameter * (1.0 + 1.6 / 95.0), lens, frame.shape).all():
            raise ValueError("外环超出完整视野")
        perspective = math.dist(individual[1], individual[0]) / math.dist(
            individual[1], individual[2]
        )
        affine = max(_diameter_error(fits, diameter), rigid / pitch)
        rms = info["refine_rms_px"]
        confidence = max(
            0.0,
            1.0
            - (
                0.32 * affine
                + 0.14 * abs(math.log(perspective))
                + 0.015 * rigid
                + 0.04 * (1.0 - info["angular_coverage"])
                + 0.07 * rms
            ),
        )
        if (
            affine > cfg.maximum_affine_residual
            or confidence < cfg.minimum_confidence
            or not cfg.perspective_ratio_range[0] <= perspective <= cfg.perspective_ratio_range[1]
        ):
            raise _Rejected(
                "调平面几何或精度不满足要求",
                affine_residual=affine,
                perspective_ratio=perspective,
                rigid_residual_px=rigid,
                **info,
            )

        track_radius = 0.5 * diameter
        if fits[0].legacy:
            track_radius = 0.5 * float(np.median([max(row.diameters) for row in fits]))
        self._anchor = model
        self._track = (model, track_radius)
        instant = tuple(map(tuple, lens.native(model).tolist()))
        level, stable = self._temporal(model, rms)
        native = lens.native(level)
        step = level[2] - level[0]
        yaw = math.degrees(math.atan2(step[1], step[0]))
        pitch = math.hypot(*step) / 2.0
        angle_error = _normalize_angle(yaw - cfg.reference_yaw_deg)
        error_x = error_y = position_error = 0.0
        correction = (0.0, 0.0, 0.0)
        within = False
        if cfg.calibrated:
            # Legacy profile affine maps *native* reference offsets to mm.
            errors = (native - cfg.reference_centers_px) @ np.asarray(cfg.image_to_station_affine).T
            error_x, error_y = map(float, errors[1])
            position_error = float(np.linalg.norm(errors, axis=1).max())
            within = bool(
                stable
                and position_error <= cfg.maximum_position_error_mm
                and abs(angle_error) <= cfg.maximum_angle_error_deg
            )
            if cfg.chassis_image_to_motion is not None:
                correction = np.asarray(cfg.chassis_image_to_motion) @ (
                    error_x,
                    error_y,
                    angle_error,
                )
        if not stable:
            detail = "等待稳定观测"
        elif not cfg.calibrated:
            detail = "三环稳定，输出原图中心"
        else:
            detail = "工位视觉残差已达标" if within else "工位偏差超出验收精度"
        rings = _observations(fits, level, native, lens, method)
        self.refined_count = 3
        return RingResult(
            detected=True,
            stable=stable,
            calibrated=cfg.calibrated,
            confidence=confidence,
            rings=rings,
            station_yaw_deg=yaw,
            angle_error_deg=angle_error,
            error_x_mm=error_x,
            error_y_mm=error_y,
            position_error_mm=position_error,
            correction_body_x_mm=float(correction[0]),
            correction_body_y_mm=float(correction[1]),
            correction_yaw_deg=float(correction[2]),
            affine_residual=affine,
            perspective_ratio=perspective,
            within_tolerance=within,
            scope="roi" if method == "track" else "full",
            refined_ok=True,
            rigid_residual_px=rigid,
            pitch_px=pitch,
            u_mid=float(level[1, 0]),
            v_mid=float(level[1, 1]),
            level_centers=tuple(map(tuple, level.tolist())),
            exposure_centers_px=instant,
            coarse_method=method,
            detail="%s · %s · RMS %.3f px" % (detail, method, rms),
            **info,
        )

    def _pair(self, frame, lens, seeds, method):
        """Solve a partially hidden row; never count a predicted centre as measured."""
        from .radial import refine_many

        cfg = self.cfg
        axis, prior = self._scale(lens)
        if len(seeds) < 2 or not len(axis):
            return None
        axis = np.array(axis, float) / math.hypot(*axis)
        if cfg.ring1_side == "right":
            axis = -axis
        reference = self._anchor
        if reference is None and len(cfg.reference_centers_px) == 3:
            reference = lens.points(cfg.reference_centers_px)
        if reference is not None:
            prior = math.dist(reference[0], reference[2]) / 2
        h, w = frame.shape[:2]
        optical = lens.points([(w - 1) / 2, (self._size[1] - 1) / 2])
        solutions = []
        for a, b in combinations(seeds, 2):
            p, q = a.center, b.center
            if (q - p) @ axis < 0:
                p, q = q, p
            span = math.dist(p, q)
            if span < w * cfg.min_station_span_ratio / 2 or (q - p) @ axis < span * 0.93:
                continue
            for steps in (1, 2):
                pitch = span / steps
                if prior and not 0.84 <= pitch / prior <= 1.16:
                    continue
                radius = pitch * cfg.outer_diameter_mm / (2 * cfg.center_spacing_mm)
                if not all(1.08 * radius < r.diameter_px < 2.70 * radius for r in (a, b)):
                    continue
                if not _unclipped([p, q], radius * 1.017, lens, frame.shape).all():
                    continue
                try:
                    fits = refine_many(
                        frame, [p, q], radius, lens=lens, rays_count=672, separations=steps
                    )
                except (ValueError, np.linalg.LinAlgError):
                    continue
                p1, q1 = [r.level for r in fits]
                step = (q1 - p1) / steps
                pitch = math.hypot(*step)
                diameter = pitch * cfg.outer_diameter_mm / cfg.center_spacing_mm
                if (
                    any(f.legacy or f.rms > 0.38 or f.coverage < 0.46 for f in fits)
                    or _diameter_error(fits, diameter) > 0.075
                    or step @ axis < 0.94 * pitch
                    or (prior and not 0.88 <= pitch / prior <= 1.12)
                ):
                    continue
                hypotheses = []
                for first in range(3 - steps):
                    model = p1 + np.arange(-first, 3 - first)[:, None] * step
                    missing = next(i for i in range(3) if i not in (first, first + steps))
                    vis = _unclipped(model, diameter * 0.5085, lens, frame.shape)
                    cost = 0.0
                    if reference is not None:
                        cost = float(np.linalg.norm(model - reference, axis=1).mean()) / pitch
                    hypotheses.append((cost, missing, model, first, steps, fits, vis))
                if steps == 2:
                    # Endpoints 300 mm apart identify R2 without a reference.
                    solutions.append((*hypotheses[0], True))
                    continue
                inside = [row for row in hypotheses if row[6][row[1]]]
                outside = [row for row in hypotheses if not row[6][row[1]]]
                guide_ok = len(outside) == len(inside) == 1 and _empty_slot(
                    frame, lens, inside[0][2][inside[0][1]], diameter * 0.5085, seeds
                )
                if reference is None:
                    # Neither proximity to the optical axis nor clipping makes
                    # adjacent rings a position fix. At most report a visual cue.
                    if guide_ok:
                        solutions.append((*outside[0], True))
                    continue
                # Keep the runner-up even when it alone exceeds the cutoff.
                # A clipped assignment without a unique cue cannot be guidance.
                solutions.extend((*row, True) for row in inside)
                solutions.extend((*row, guide_ok) for row in outside)
        if not solutions:
            return None
        choices = sorted(solutions, key=lambda q: q[0])
        cost, missing, model, first, steps, fits, vis, allowed = choices[0]
        if not allowed or not cost < 0.45:
            return None
        for item in choices[1:]:
            different = item[1] != missing or np.max(np.abs(item[2] - model)) > 1.5
            if different and item[0] - cost < 0.25:
                return None
        obs = np.array([row.level for row in fits])
        rings = _observations(fits, obs, lens.native(obs), lens, method)
        info = _metrics(fits)
        step = model[1] - model[0]
        yaw = math.degrees(math.atan2(step[1], step[0]))
        self.refined_count = 2
        mid = -1 if missing == 1 else 1 - first
        if not vis[missing]:
            if mid < 0:
                return None
            # Pixel displacement of the measured middle towards the image centre.
            guide = lens.native(optical) - lens.native(obs[mid])
            return RingResult(
                scope="partial_pair",
                rings=rings,
                calibrated=cfg.calibrated,
                coarse_method=method,
                middle_index=mid,
                missing_ring=missing + 1,
                guidance_px=tuple(map(float, guide)),
                detail="外侧环出界，仅供恢复视野",
                **info,
            )
        level, stable = self._temporal(model, info["refine_rms_px"])
        self._anchor = level
        return RingResult(
            scope="occlusion",
            exposure_centers_px=tuple(map(tuple, lens.native(model).tolist())),
            _lens=lens,
            detected=True,
            refined_ok=True,
            stable=stable,
            confidence=0.91,
            calibrated=cfg.calibrated,
            rings=rings,
            coarse_method=method,
            missing_ring=missing + 1,
            middle_index=mid,
            pitch_px=math.hypot(*step),
            station_yaw_deg=yaw,
            u_mid=float(level[1, 0]),
            v_mid=float(level[1, 1]),
            level_centers=tuple(map(tuple, level.tolist())),
            detail=f"实测两环，R{missing + 1} 由间距推算",
            **info,
        )

    def _acquire(self, frame, lens, tracking_failure):
        from . import ring_frst

        cfg = self.cfg
        start = time.perf_counter()
        gray = ring_frst.thumbnail(frame, frame.shape[0])
        axis, _ = self._scale(lens)
        ordering = replace(cfg, body_reference_uv=tuple(axis)) if len(axis) else cfg
        failures = [tracking_failure] if tracking_failure else []
        measured = {}
        last_method = "frst"
        for method in ("frst", "ellipse"):
            seeds = self._seeds(gray, lens, method)
            if method == "frst":
                self.search_ms = (time.perf_counter() - start) * 1000.0
            if len(seeds) < 2:
                failures.append("%s 候选 %d" % (method, len(seeds)))
                continue
            last_method = method
            selected = _select_triple(seeds, frame.shape[1], ordering)
            if selected:
                _, ordered, _ = selected
                points = np.array([item.center for item in ordered])
                radius = (
                    math.dist(points[0], points[2])
                    * cfg.outer_diameter_mm
                    / (4.0 * cfg.center_spacing_mm)
                )
                try:
                    return self._complete(frame, lens, points, radius, method)
                except (ValueError, np.linalg.LinAlgError) as exc:
                    failures.append(method + " " + str(exc))
                    if isinstance(exc, _Rejected):
                        measured = exc.fields
                    elif method == "ellipse" and all(item.chart_radius_px for item in ordered):
                        radii = [item.chart_radius_px for item in ordered]
                        measured_r = float(np.median(radii))
                        if (
                            0.78 * radius < measured_r < 0.925 * radius
                            and max(radii) < min(radii) * 1.04
                        ):
                            try:
                                return self._complete(
                                    frame, lens, points, measured_r, method, legacy_only=True
                                )
                            except (ValueError, np.linalg.LinAlgError) as err:
                                failures.append("chart " + str(err))
            try:
                pair = self._pair(frame, lens, seeds, method)
            except (ValueError, np.linalg.LinAlgError) as exc:
                failures.append(method + " pair " + str(exc))
                pair = None
            if pair is not None:
                return pair
            if not selected:
                failures.append("%s 的 %d 个候选未形成合格三靶或唯一出界对" % (method, len(seeds)))
        failure = " / ".join(failures) or "候选不满足三环排列"
        return RingResult(
            calibrated=cfg.calibrated,
            coarse_method=last_method,
            failure=failure,
            detail="未见完整三环，" + failure,
            **measured,
        )

    def detect(self, frame) -> RingResult:
        from .optics_undistort import current

        start = time.perf_counter()
        if (
            frame is None
            or getattr(frame, "ndim", 0) != 3
            or frame.shape[2] != 3
            or frame.dtype != np.uint8
            or min(frame.shape[:2]) < 32
        ):
            self.reset()
            raise ValueError("圆环检测要求 uint8 BGR 原始帧")
        self._size = frame.shape[1::-1]
        # Cache a scaled lens by the source calibration, not by the temporary
        # Optics instance returned by for_size for a different resolution.
        try:
            base = current() if self.optics is None else self.optics
        except (ValueError, OSError):
            self.reset()
            raise
        bottom = int(frame.shape[0] * (self.cfg.mask_bottom_ratio or 1.0))
        if bottom < 32:
            self.reset()
            raise ValueError("底部遮罩未留出足够视野")
        # A camera/reference change invalidates both seeds and accumulated poses.
        view = (self._size, bottom, base)
        if view != self._view:
            self.reset()
            self._lens = base.for_size(self._size)
            self._view = view
        lens = self._lens
        self.refined_count = 0
        self.coarse_ms = 0.0
        self.search_ms = 0.0
        live = frame[:bottom]
        hit = None
        failure = ""
        if self._track is not None:
            seeds, radius = self._track
            try:
                hit = self._complete(live, lens, seeds, radius, "track")
            except (ValueError, np.linalg.LinAlgError) as exc:
                failure = "track " + str(exc)
                self._track = None
        if hit is None:
            hit = self._acquire(live, lens, failure)
        if not hit.detected:
            self._anchor = None
            self._samples.clear()
            self._track = None
        return replace(
            hit,
            process_ms=(time.perf_counter() - start) * 1000.0,
            reacquired=bool(failure and hit.detected),
            failure=hit.failure or failure,
        )


# ════════════════════════════════════════════════════════════════════
# 离线自检（合成图，不需要实物圆环）
# ════════════════════════════════════════════════════════════════════
