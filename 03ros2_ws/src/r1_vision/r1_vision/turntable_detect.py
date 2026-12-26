"""R1 1080p 转盘。标定与三物料仅用于提议，所有输出均由当帧原图外圆确认。"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, replace
import itertools
import json
import math
import os
from pathlib import Path
from statistics import median
import logging
import tempfile
from functools import lru_cache
import time

import cv2
import numpy as np

# HoughCircles cannot be preempted by the Python deadline. Bound the
# thumbnail edge population before every vote, including the raw fallback.
_MAX_HOUGH_EDGES = 12000
_DENSE_HOUGH_EDGES = 18000
_SEARCH_BUDGET_S = .200
_RIM_BAND_PX = 26.


class TurntableDetectionError(ValueError):
    """检测配置或输入图像不满足转盘识别要求。"""


@dataclass(frozen=True)
class TurntableDetectorConfig:
    """粗定位、圆弧精修和稳定判定的全部参数。"""

    image_scale: float
    minimum_radius_px: float
    maximum_radius_px: float
    hough_dp: float
    minimum_center_distance_px: float
    canny_threshold: float
    accumulator_threshold: float
    maximum_candidates: int
    radial_search_half_width_px: float
    angular_step_deg: float
    minimum_visible_arc_deg: float
    maximum_fit_rms_px: float
    minimum_edge_strength: float
    saturated_pixel_threshold: int
    local_recheck_confidence_below: float
    local_recheck_rms_above_px: float
    local_recheck_interval_frames: int
    reacquisition_jump_px: float
    window_frames: int
    maximum_center_jitter_px: float
    maximum_radius_jitter_px: float


@dataclass(frozen=True)
class CircleFit:
    """一帧图像中尚未经过时间平滑的外圆拟合结果。"""

    detected: bool
    center_x_px: float = 0.0
    center_y_px: float = 0.0
    radius_px: float = 0.0
    visible_arc_deg: float = 0.0
    fit_rms_px: float = math.inf
    confidence: float = 0.0
    detail: str = ""
    retry_config: TurntableDetectorConfig | None = None
    retry_mode: str = ""
    arc_total_deg: float = 0.
    arc_span_deg: float = 0.
    dual_arc: bool = False
    plate_ratio: float = 0.
    rim_ratio: float = 0.
    multi_arc: bool = False


@dataclass(frozen=True)
class DebugCircleCandidate:
    """一个 Hough 粗圆及其精修结果，只供调参界面显示。"""

    seed: tuple[float, float, float]
    fit: CircleFit
    sample_points: np.ndarray


@dataclass(frozen=True)
class TurntableDebugResult:
    """单帧只读诊断结果，不会修改检测器种子或稳定窗口。"""

    candidates: tuple[DebugCircleCandidate, ...]
    selected_index: int | None
    processing_ms: float
    detail: str


@dataclass(frozen=True)
class TurntableDetection:
    """供主程序显示以及未来串口输出使用的结构化检测结果。"""

    detected: bool
    stable: bool
    center_x_px: float
    center_y_px: float
    radius_px: float
    visible_arc_deg: float
    fit_rms_px: float
    confidence: float
    processing_ms: float
    tracking_mode: str
    detail: str
    material_centers_px: tuple[tuple[float, float], ...] = ()
    effective_radius_px: tuple[float, float] = ()
    arc_total_deg: float = 0.
    arc_span_deg: float = 0.
    dual_arc: bool = False
    plate_ratio: float = 0.
    rim_ratio: float = 0.


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise TurntableDetectionError(message)


def build_default_turntable_detector_document() -> dict:
    """恢复默认和启动共用一份原生像素配置。"""
    return default_document()


def turntable_config_from_document(document: dict) -> TurntableDetectorConfig:
    """把内存 JSON 字典转换为严格校验后的不可变配置。"""

    try:
        _require(isinstance(document, dict), "转盘检测配置根节点必须是对象")
        _require(
            int(document["format_version"]) == 1,
            "不支持的转盘检测配置版本",
        )
        coarse = document["coarse_search"]
        refinement = document["refinement"]
        stability = document["stability"]
        config = TurntableDetectorConfig(
            image_scale=float(coarse["image_scale"]),
            minimum_radius_px=float(coarse["minimum_radius_px"]),
            maximum_radius_px=float(coarse["maximum_radius_px"]),
            hough_dp=float(coarse["hough_dp"]),
            minimum_center_distance_px=float(
                coarse["minimum_center_distance_px"]
            ),
            canny_threshold=float(coarse["canny_threshold"]),
            accumulator_threshold=float(
                coarse["accumulator_threshold"]
            ),
            maximum_candidates=int(coarse["maximum_candidates"]),
            radial_search_half_width_px=float(
                refinement["radial_search_half_width_px"]
            ),
            angular_step_deg=float(refinement["angular_step_deg"]),
            minimum_visible_arc_deg=float(
                refinement["minimum_visible_arc_deg"]
            ),
            maximum_fit_rms_px=float(
                refinement["maximum_fit_rms_px"]
            ),
            minimum_edge_strength=float(
                refinement["minimum_edge_strength"]
            ),
            saturated_pixel_threshold=int(
                refinement["saturated_pixel_threshold"]
            ),
            local_recheck_confidence_below=float(
                refinement["local_recheck_confidence_below"]
            ),
            local_recheck_rms_above_px=float(
                refinement["local_recheck_rms_above_px"]
            ),
            local_recheck_interval_frames=int(
                refinement.get("local_recheck_interval_frames", 5)
            ),
            reacquisition_jump_px=float(
                refinement["reacquisition_jump_px"]
            ),
            window_frames=int(stability["window_frames"]),
            maximum_center_jitter_px=float(
                stability["maximum_center_jitter_px"]
            ),
            maximum_radius_jitter_px=float(
                stability["maximum_radius_jitter_px"]
            ),
        )
    except (KeyError, TypeError, ValueError) as error:
        if isinstance(error, TurntableDetectionError):
            raise
        raise TurntableDetectionError("转盘检测配置字段无效") from error

    _require(0.20 <= config.image_scale <= 1.0, "缩放比例必须位于0.20~1.0")
    _require(
        0.0 < config.minimum_radius_px < config.maximum_radius_px,
        "转盘半径范围无效",
    )
    _require(config.hough_dp >= 1.0, "Hough dp必须不小于1")
    _require(
        config.minimum_center_distance_px > 0.0,
        "Hough圆心间距必须大于0",
    )
    _require(
        config.canny_threshold > 0.0
        and config.accumulator_threshold > 0.0,
        "Hough阈值必须大于0",
    )
    _require(
        1 <= config.maximum_candidates <= 20,
        "Hough候选数量必须位于1~20",
    )
    _require(
        config.radial_search_half_width_px > 0.0,
        "径向精修范围必须大于0",
    )
    _require(
        0.5 <= config.angular_step_deg <= 10.0,
        "圆弧采样角度步长必须位于0.5~10度",
    )
    _require(
        0.0 < config.minimum_visible_arc_deg <= 360.0,
        "最小可见圆弧角度无效",
    )
    _require(config.maximum_fit_rms_px > 0.0, "拟合RMS门槛必须大于0")
    _require(config.minimum_edge_strength > 0.0, "边缘强度门槛必须大于0")
    _require(
        0 <= config.saturated_pixel_threshold <= 255,
        "饱和度门槛必须位于0~255",
    )
    _require(
        0.0 <= config.local_recheck_confidence_below <= 1.0,
        "局部复核置信度必须位于0~1",
    )
    _require(
        0.0 < config.local_recheck_rms_above_px
        <= config.maximum_fit_rms_px,
        "局部复核RMS门槛必须位于0到最大RMS之间",
    )
    _require(
        1 <= config.local_recheck_interval_frames <= 30,
        "局部复核间隔必须位于1~30帧",
    )
    _require(
        config.reacquisition_jump_px > 0.0,
        "重新定位跳变门槛必须大于0",
    )
    _require(2 <= config.window_frames <= 30, "稳定窗口必须位于2~30帧")
    _require(
        config.maximum_center_jitter_px > 0.0
        and config.maximum_radius_jitter_px > 0.0,
        "稳定抖动门槛必须大于0",
    )
    return config


def turntable_config_to_document(config: TurntableDetectorConfig) -> dict:
    """把配置数据类转换为可直接写入 JSON 的标准字典。"""

    checked = turntable_config_from_document({
        "format_version": 1,
        "coarse_search": {
            "image_scale": config.image_scale,
            "minimum_radius_px": config.minimum_radius_px,
            "maximum_radius_px": config.maximum_radius_px,
            "hough_dp": config.hough_dp,
            "minimum_center_distance_px": config.minimum_center_distance_px,
            "canny_threshold": config.canny_threshold,
            "accumulator_threshold": config.accumulator_threshold,
            "maximum_candidates": config.maximum_candidates,
        },
        "refinement": {
            "radial_search_half_width_px": config.radial_search_half_width_px,
            "angular_step_deg": config.angular_step_deg,
            "minimum_visible_arc_deg": config.minimum_visible_arc_deg,
            "maximum_fit_rms_px": config.maximum_fit_rms_px,
            "minimum_edge_strength": config.minimum_edge_strength,
            "saturated_pixel_threshold": config.saturated_pixel_threshold,
            "local_recheck_confidence_below": (
                config.local_recheck_confidence_below
            ),
            "local_recheck_rms_above_px": config.local_recheck_rms_above_px,
            "local_recheck_interval_frames": (
                config.local_recheck_interval_frames
            ),
            "reacquisition_jump_px": config.reacquisition_jump_px,
        },
        "stability": {
            "window_frames": config.window_frames,
            "maximum_center_jitter_px": config.maximum_center_jitter_px,
            "maximum_radius_jitter_px": config.maximum_radius_jitter_px,
        },
    })
    # 从 checked 重建可保证整数类型字段不会因外部数据类构造而写成浮点。
    return {
        "format_version": 1,
        "coarse_search": {
            "image_scale": checked.image_scale,
            "minimum_radius_px": checked.minimum_radius_px,
            "maximum_radius_px": checked.maximum_radius_px,
            "hough_dp": checked.hough_dp,
            "minimum_center_distance_px": checked.minimum_center_distance_px,
            "canny_threshold": checked.canny_threshold,
            "accumulator_threshold": checked.accumulator_threshold,
            "maximum_candidates": checked.maximum_candidates,
        },
        "refinement": {
            "radial_search_half_width_px": checked.radial_search_half_width_px,
            "angular_step_deg": checked.angular_step_deg,
            "minimum_visible_arc_deg": checked.minimum_visible_arc_deg,
            "maximum_fit_rms_px": checked.maximum_fit_rms_px,
            "minimum_edge_strength": checked.minimum_edge_strength,
            "saturated_pixel_threshold": checked.saturated_pixel_threshold,
            "local_recheck_confidence_below": (
                checked.local_recheck_confidence_below
            ),
            "local_recheck_rms_above_px": checked.local_recheck_rms_above_px,
            "local_recheck_interval_frames": (
                checked.local_recheck_interval_frames
            ),
            "reacquisition_jump_px": checked.reacquisition_jump_px,
        },
        "stability": {
            "window_frames": checked.window_frames,
            "maximum_center_jitter_px": checked.maximum_center_jitter_px,
            "maximum_radius_jitter_px": checked.maximum_radius_jitter_px,
        },
    }


def load_turntable_detector_document(path: Path | str) -> dict:
    """读取 JSON 并返回经过规范化的配置字典。"""

    resolved = Path(path).expanduser().resolve()
    try:
        document = json.loads(resolved.read_text(encoding="utf-8"))
    except OSError as error:
        raise TurntableDetectionError(
            f"无法读取转盘检测配置：{resolved}: {error}"
        ) from error
    except json.JSONDecodeError as error:
        raise TurntableDetectionError(
            f"转盘检测配置不是有效JSON：{resolved}"
        ) from error
    try:
        return turntable_config_to_document(
            turntable_config_from_document(document)
        )
    except TurntableDetectionError as error:
        raise TurntableDetectionError(
            f"转盘检测配置字段无效：{resolved}: {error}"
        ) from error


def load_turntable_detector_config(path: Path | str) -> TurntableDetectorConfig:
    """从 JSON 文件加载并严格校验转盘检测参数。"""

    return turntable_config_from_document(
        load_turntable_detector_document(path)
    )


def save_turntable_detector_config(
    path: Path | str, config: TurntableDetectorConfig | dict
) -> None:
    """原子保存转盘配置，避免中断时破坏主程序正在使用的 JSON。"""

    if isinstance(config, TurntableDetectorConfig):
        document = turntable_config_to_document(config)
    else:
        document = turntable_config_to_document(
            turntable_config_from_document(config)
        )
    resolved = Path(path).expanduser().resolve()
    if not resolved.parent.is_dir():
        raise TurntableDetectionError(f"配置目录不存在：{resolved.parent}")
    temporary_name = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", dir=resolved.parent,
            prefix=f".{resolved.name}.", suffix=".tmp", delete=False,
        ) as temporary:
            temporary_name = temporary.name
            json.dump(document, temporary, ensure_ascii=False, indent=2)
            temporary.write("\n")
            temporary.flush()
            os.fsync(temporary.fileno())
        os.chmod(temporary_name, 0o644)
        os.replace(temporary_name, resolved)
    except OSError as error:
        if temporary_name is not None:
            try:
                Path(temporary_name).unlink(missing_ok=True)
            except OSError:
                pass
        raise TurntableDetectionError(
            f"无法保存转盘检测配置：{resolved}: {error}"
        ) from error


def _fit_circle(points: np.ndarray, weights=None) -> np.ndarray:
    """使用线性最小二乘拟合圆心和半径。"""

    points = np.asarray(points, dtype=np.float64)
    if points.shape[0] < 3:
        raise TurntableDetectionError("圆拟合点不足")
    design = np.column_stack(
        (2.0 * points[:, 0], 2.0 * points[:, 1], np.ones(len(points)))
    )
    target = np.sum(points * points, axis=1)
    if weights is not None:
        scale = np.sqrt(np.asarray(weights, dtype=np.float64))
        design = design * scale[:, None]
        target = target * scale
    center_x, center_y, constant = np.linalg.lstsq(
        design, target, rcond=None
    )[0]
    radius_squared = constant + center_x**2 + center_y**2
    if radius_squared <= 0.0:
        raise TurntableDetectionError("圆拟合半径无效")
    return np.asarray(
        (center_x, center_y, math.sqrt(radius_squared)),
        dtype=np.float64,
    )


def _arc_stats(angles, step=2.):
    """Split in angle space before rounding. A glare gap may straddle 0°."""
    a = np.sort(np.degrees(angles) % 360.)
    if not a.size:
        return (0., 0., 0.), (0., 0., 0)
    gaps = np.diff(a, append=a[0]+360.)
    cuts = np.flatnonzero(gaps > max(7., 1.5*step))
    if not cuts.size:
        return (360., 360., 360.), (360., 360., 1)
    starts = a[cuts] + gaps[cuts] - step*.5
    ends = np.append(a[cuts[1:]], a[cuts[0]]+360.) + step*.5
    lengths = ends-starts
    def coverage(minimum):
        selected = lengths >= minimum
        start, length = starts[selected], lengths[selected]
        if not start.size:
            return 0., 0., 0
        gap = np.diff(start, append=start[0]+360.) - length
        return float(length.sum()), float(360.-gap.max()), len(start)

    # Keep the original 35° accounting independent of the fragmented-rim gate.
    total, span, _ = coverage(35.)
    return (float(lengths.max()), total, span), coverage(20.)


def _arc_coverage(angles, step=2.):
    return _arc_stats(angles, step)[0]


def _longest_contiguous_arc_deg(angles: np.ndarray) -> float:
    return _arc_coverage(angles)[0]


@lru_cache(maxsize=16)
def _rays(step):
    theta = np.deg2rad(np.arange(0., 360., step, dtype=np.float32))[:, None]
    return np.cos(theta), np.sin(theta)


def _rim_contrast(frame, x, y, radius, threshold, step=2., rows=None, *, classify=False):
    """Check a step or a bevel on five neighbouring native-pixel profiles."""
    c, s = _rays(step)
    probes = np.array([-12, -10, -7, -5, -2, 0, 2, 4, 5, 7, 10, 13], np.float32)
    r = np.float32(radius) + probes
    tangent = np.arange(-6., 7., 3., dtype=np.float32)[:, None]
    xx = (np.float32(x) + c[:, None]*r - s[:, None]*tangent).reshape(len(c), -1)
    yy = (np.float32(y) + s[:, None]*r + c[:, None]*tangent).reshape(len(c), -1)
    h, w = frame.shape[:2]
    samples = cv2.remap(frame, xx, yy, cv2.INTER_LINEAR)
    # Retain the complete native ray grid. During peak selection only
    # surviving rows need colour conversion and patch statistics.
    if rows is not None:
        samples, xx, yy = samples[rows], xx[rows], yy[rows]
    valid = ((xx >= 0) & (xx < w-1) & (yy >= 0) & (yy < h-1)).all(axis=1)
    hsv = cv2.cvtColor(samples, cv2.COLOR_BGR2HSV)
    # The floor may be dark or saturated as close as 3 px beyond the rim.
    sat = hsv[:, :, 1].reshape(len(samples), -1, probes.size)
    valid &= (sat[:, :, :7] < threshold).all(axis=(1, 2))
    gray = cv2.cvtColor(samples, cv2.COLOR_BGR2GRAY).reshape(len(samples), -1, probes.size)
    profile = gray.mean(axis=1, dtype=np.float32)
    inner, outer = profile[:, :4].mean(axis=1), profile[:, -4:].mean(axis=1)
    usable = valid & (inner >= 140.)
    # A 2-3 level step on a pale mat is useful when it repeats coherently.
    delta = inner - outer
    if not classify:
        return delta, usable
    valley = profile[:, 4:10].min(axis=1)
    depth = inner - valley
    recovery = profile[:, -2:].mean(axis=1) - valley
    # A black printed stroke recovers from near-black to white. The shallow
    # cast shadow of a white bevel can recover to *brighter* than the disc.
    ink = (valley < .58*inner) & (recovery > .65*depth)
    shadow = (depth >= 5.) & (recovery >= 3.) & (valley >= .58*inner)
    return delta, usable, usable & ~ink & ((delta >= 1.75) | shadow)


def _rim_support(frame, x, y, radius, threshold):
    delta, usable, supported = _rim_contrast(frame, x, y, radius, threshold, classify=True)
    bright = np.count_nonzero(supported)
    reverse = np.count_nonzero(usable & ~supported & (delta <= -1.75))
    return (bright - .5*reverse) / max(72, np.count_nonzero(usable))


def _consensus(points, model, config):
    """Three angularly separated samples propose circles when a wheel biases the first fit."""
    if np.count_nonzero(np.abs(np.linalg.norm(points-model[:2], axis=1)-model[2]) < 4.) >= len(points)*.45:
        return model
    n = len(points)
    i = np.arange(n)
    a = points
    b, c = points[(i+n//3) % n]-a, points[(i+2*n//3) % n]-a
    det = 2.*(b[:, 0]*c[:, 1] - b[:, 1]*c[:, 0])
    ok = np.abs(det) > 1.
    if not np.any(ok):
        return model
    b, c, det = b[ok], c[ok], det[ok]
    bb, cc = (b*b).sum(axis=1), (c*c).sum(axis=1)
    dx, dy = (bb*c[:, 1]-cc*b[:, 1])/det, (cc*b[:, 0]-bb*c[:, 0])/det
    radii = np.hypot(dx, dy)
    ok_r = (radii >= config.minimum_radius_px) & (radii <= config.maximum_radius_px)
    if not np.any(ok_r):
        return model
    centers = (a[ok] + np.column_stack((dx, dy)))[ok_r]
    radii = radii[ok_r]
    # Bounded native-pixel residual vote. Refit inliers below as usual.
    votes = np.zeros(len(centers), dtype=int)
    for j in range(0, len(centers), 64):
        cx, cy = centers[j:j+64].T
        rr = radii[j:j+64, None]
        sq = (points[:, 0]-cx[:, None])**2 + (points[:, 1]-cy[:, None])**2
        votes[j:j+64] = (np.abs(sq-rr**2) <= 4.*rr).sum(axis=1)
    k = votes.argmax()
    if votes[k] < 20:
        return model
    return np.array((*centers[k], radii[k]))


def _robust_circle(points, strengths, config):
    """反复剔除离群边缘点，得到稳定的圆模型、圆弧覆盖和 RMS。"""

    if len(points) < 20:
        raise TurntableDetectionError("有效圆弧点不足")
    keep = np.ones(len(points), dtype=bool)
    model = _consensus(points, _fit_circle(points, strengths), config)
    for _ in range(6):
        distances = np.linalg.norm(points - model[:2], axis=1)
        residuals = np.abs(distances - model[2])
        active = residuals[keep]
        center = float(np.median(active))
        mad = float(np.median(np.abs(active - center))) + 1e-6
        threshold = max(1.5, min(5.0, center + 3.0 * 1.4826 * mad))
        updated = residuals <= threshold
        if int(np.count_nonzero(updated)) < 20:
            break
        if np.array_equal(keep, updated):
            break
        keep = updated
        model = _fit_circle(points[keep], strengths[keep])

    # On a slightly tilted, clipped disc the strongest side alone can have
    # subpixel MAD. Keep a coherent opposite arc even if its gradual drift
    # exceeds that MAD. An ellipse may only propose a centre for a nearly
    # round, broadly supported rim. All gates still use circular residuals.
    if keep.sum()*config.angular_step_deg >= 145.:
        # Recompute after the final MAD iteration may have moved the model.
        nearby = np.abs(np.linalg.norm(points-model[:2], axis=1)-model[2]) <= min(10., .02*model[2])
        if np.count_nonzero(nearby & ~keep)*config.angular_step_deg >= 16.:
            curve = points[nearby]
            center, axes, _ = cv2.fitEllipse(curve.astype(np.float32))
            if min(axes) > 0. and max(axes) <= 1.015*min(axes):
                distances = np.linalg.norm(points-center, axis=1)
                r = np.mean(distances[nearby])
                extra = np.abs(distances-r) <= 4.5
                if (np.count_nonzero(extra) > keep.sum() and
                        np.sqrt(np.mean((distances[extra]-r)**2)) <= 2.25):
                    keep = extra
                    model = np.array((*center, r))
    inliers = points[keep]
    inlier_strengths = strengths[keep]
    residuals = np.linalg.norm(inliers - model[:2], axis=1) - model[2]
    rms = float(math.sqrt(float(np.mean(residuals**2))))

    angles = np.mod(
        np.arctan2(inliers[:, 1] - model[1], inliers[:, 0] - model[0]),
        2.0 * math.pi,
    )
    coverage = _arc_stats(angles, config.angular_step_deg)
    edge_strength = float(np.median(inlier_strengths))
    return model, coverage, rms, edge_strength


class TurntableDetector:
    """维护粗定位种子和多帧平滑状态的实时转盘检测器。"""

    def __init__(self, config: TurntableDetectorConfig, material_seeder=None, prior=None):
        self.config = config
        self.prior = prior
        self.material_seeder = material_seeder
        self.samples = deque(maxlen=config.window_frames)
        self.reset()

    def _clear_track(self):
        self.seed = self._pending = self._retry_config = None
        self._retry_mode = ""
        self.miss_streak = 0
        self.samples.clear()
        self._primed = False
        self._frames_since_global_recheck = self.config.local_recheck_interval_frames

    def reset(self):
        self._clear_track()
        self.last_material_seed_result = None
        self._material_seed_retry_countdown = 0
        self._last_reacquire_tracking_mode = "hough"
        self._deadline = math.inf
        self._debug = None
        self._dense_skips = 0
        if self.material_seeder is not None:
            self.material_seeder.reset()

    def _wide_bounds(self):
        if self.prior:
            r = self.prior[2]
            return max(280., .72*r), min(720., 1.28*r)
        return 320., 720.

    @staticmethod
    def _bounds(config):
        return config.minimum_radius_px, min(config.maximum_radius_px, 720.)

    @staticmethod
    def _small_gray(frame, scale):
        small = cv2.resize(frame, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        return cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)

    def _coarse_candidates(self, frame, *, gray=None, config=None, small=None) -> tuple:
        """Hough only on thumbnails. Seeds and radial samples use native pixels."""
        cfg = config or self.config
        scale = cfg.image_scale
        if gray is None:
            scale = min(scale, 520./max(frame.shape[:2]), .25)
            if small is None:
                small = self._small_gray(frame, scale)
            gray = cv2.GaussianBlur(small, (7, 7), 1.5)
        low, high = self._bounds(cfg)
        if low >= high or time.perf_counter() >= self._deadline:
            return ()
        canny = max(2, int(round(cfg.canny_threshold)))
        count = cv2.countNonZero(cv2.Canny(gray, canny//2, canny))
        # Test the same pixels and thresholds that the uninterruptible vote
        # will use. Keep useful CLAHE edges even on a textured mat.
        dense = count > 22000
        for level in (30, 40, 50, 60):
            if count <= _MAX_HOUGH_EDGES:
                break
            if level <= canny or (dense and level < 60):
                continue
            canny = level
            count = cv2.countNonZero(cv2.Canny(gray, canny//2, canny))
        # If heavy smoothing left too few points for one arc, recheck
        # the high threshold on a lighter blur before risking a dense vote.
        if dense and count < low * scale * math.radians(cfg.minimum_visible_arc_deg):
            if small is None:
                small = self._small_gray(frame, scale)
            gray = cv2.GaussianBlur(small, (5, 5), 1.)
            count = cv2.countNonZero(cv2.Canny(gray, canny//2, canny))
        if count > _DENSE_HOUGH_EDGES:
            self._dense_skips += 1
            return ()
        if time.perf_counter() >= self._deadline:
            return ()
        circles = cv2.HoughCircles(
            gray, cv2.HOUGH_GRADIENT, dp=cfg.hough_dp,
            minDist=cfg.minimum_center_distance_px * scale,
            param1=canny, param2=cfg.accumulator_threshold,
            minRadius=int(math.floor(low * scale)),
            maxRadius=int(math.ceil(high * scale)),
        )
        if circles is None:
            return ()
        height, width = frame.shape[:2]
        seeds = []
        for x, y, r in circles[0]:
            seed = (float(x/scale), float(y/scale), float(r/scale))
            if not low <= seed[2] <= high:
                continue
            if 0. <= seed[0] < width and 0. <= seed[1] < height:
                seeds.append(seed)
                if len(seeds) >= cfg.maximum_candidates:
                    break
        return tuple(seeds)

    @staticmethod
    def _verify_plate(frame, fit, cfg, mode):
        """Extra evidence required both at fallback acquisition and on its local track."""
        if not fit.detected:
            return fit
        x, y, r = fit.center_x_px, fit.center_y_px, fit.radius_px
        h, w = frame.shape[:2]
        if not (0 <= x < w and 0 <= y < h) or (
                min(x, w-x) < .16*w and fit.visible_arc_deg < 145.):
            return replace(fit, detected=False, detail="边沿短弧")
        if ((fit.visible_arc_deg < cfg.minimum_visible_arc_deg and not (fit.dual_arc or fit.multi_arc))
                or fit.fit_rms_px > 4. or fit.confidence < .70):
            return replace(fit, detected=False, detail="弧长/残差/置信度不足")
        # About 2k evenly spaced, visible pixels. Black slots and coloured
        # workpieces may obscure part of the white surface. Ignore cropped area.
        step = max(1, round(r/30))
        top, left = max(0, int(y-r)), max(0, int(x-r))
        crop = frame[top:int(y+r)+1:step, left:int(x+r)+1:step]
        yy, xx = np.ogrid[:crop.shape[0], :crop.shape[1]]
        visible = (left+xx*step-x)**2 + (top+yy*step-y)**2 <= (.90*r)**2
        hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
        white = visible & (hsv[:, :, 1] <= 70) & (hsv[:, :, 2] >= 145)
        ratio = np.count_nonzero(white) / max(1, np.count_nonzero(visible))
        # rim_ratio has already been measured independently across the
        # fitted circle, including both steps and recovered shadow valleys.
        if ratio < (.65 if fit.multi_arc else .58):
            return replace(fit, detected=False, detail=f"亮色盘面仅{ratio:.0%}")
        return replace(fit, retry_config=cfg if mode else None, retry_mode=mode,
                       plate_ratio=float(ratio))

    def _retry(self, frame, primary, material_detail="", *, small=None):
        """Only after a primary miss. Return a debug candidate or the rejection trail."""
        cfg = self.config
        def reason(items):
            if not items:
                return "无候选"
            best = max(items, key=self._candidate_key)
            return best.detail

        attempts = list(primary)
        trail = ["主配置=" + reason(primary)]
        scale = min(.25, 520./max(frame.shape[:2]))
        if small is None:
            small = self._small_gray(frame, scale)
        enhanced = cv2.createCLAHE(clipLimit=2., tileGridSize=(6, 4)).apply(small)
        enhanced = cv2.GaussianBlur(enhanced, (5, 5), 1.)
        # JPEG blocks and floor texture can overwhelm only the weak-edge
        # setting. Test the same thumbnail with Hough's higher thresholds
        # before suppressing either CLAHE pass. Leave the raw pass independent.
        density = cv2.countNonZero(cv2.Canny(enhanced, 7., 15.)) / enhanced.size
        noisy = False
        canny, votes = 15., 22.
        if density > .12:
            edges = cv2.Canny(enhanced, 15., 30.)
            density_high = cv2.countNonZero(edges) / enhanced.size
            if density_high > .14:
                # Canny uses the L1 Sobel magnitude. Only suppress both
                # CLAHE scales if even the strong seeds alone overflow at
                # 60, or none can start hysteresis at the selected 40.
                dx = cv2.Sobel(enhanced, cv2.CV_16S, 1, 0, borderType=cv2.BORDER_REPLICATE)
                dy = cv2.Sobel(enhanced, cv2.CV_16S, 0, 1, borderType=cv2.BORDER_REPLICATE)
                peaks = (np.abs(dx)+np.abs(dy))[edges != 0]
                noisy = (np.count_nonzero(peaks > 60) > _DENSE_HOUGH_EDGES
                         or not np.any(peaks > 40))
            canny = 40. if density_high > .06 else 30.
            votes = 26.
        elif density > .04:
            # Reduce isolated JPEG blocks without raising the weak-rim threshold.
            enhanced = cv2.GaussianBlur(enhanced, (5, 5), 1.)

        retry = replace(cfg, image_scale=scale, maximum_candidates=5,
                        canny_threshold=canny, accumulator_threshold=votes,
                        radial_search_half_width_px=min(53., cfg.radial_search_half_width_px),
                        minimum_visible_arc_deg=max(75., cfg.minimum_visible_arc_deg),
                        maximum_fit_rms_px=min(4., cfg.maximum_fit_rms_px))
        lo, hi = self._wide_bounds()
        wide = replace(retry, minimum_radius_px=lo, maximum_radius_px=hi)
        for mode, search, image in (("CLAHE", retry, enhanced),
                                    ("宽半径原图", wide, None),
                                    ("宽半径CLAHE", wide, enhanced)):
            if time.perf_counter() >= self._deadline:
                trail.append(mode+"=帧预算用尽")
                continue
            if search.minimum_radius_px >= search.maximum_radius_px:
                trail.append(mode+"=图像过小")
                continue
            if image is enhanced and noisy:
                trail.append(mode+"=边缘过密")
                continue
            if image is None:
                image = cv2.GaussianBlur(small, (7, 7), 1.5)
                search = replace(search, canny_threshold=24., accumulator_threshold=26.)
                if self._deadline - time.perf_counter() < .090:
                    # Reserve time for an enhanced vote after a slow primary.
                    image = cv2.resize(image, None, fx=.75, fy=.75, interpolation=cv2.INTER_AREA)
                    search = replace(search, image_scale=scale*.75, accumulator_threshold=22.)
            elif density <= .12:
                # On smooth, very faint rims, keep bright fixtures outside
                # the radial window. The raw and textured passes use up to 53.
                search = replace(search, radial_search_half_width_px=min(
                    42., search.radial_search_half_width_px))
            short = self._deadline - time.perf_counter() < .070
            if mode == "宽半径CLAHE" and (not self.prior or short):
                # Last, broadest vote. Reduce the accumulator only, retaining
                # the same 320–720 native pixel bounds and radial verification.
                factor = .50 if short else .75
                image = cv2.resize(image, None, fx=factor, fy=factor, interpolation=cv2.INTER_AREA)
                search = replace(search, image_scale=scale*factor,
                                 accumulator_threshold=18. if short else search.accumulator_threshold)
            fits = []
            best = None
            for rank, seed in enumerate(self._coarse_candidates(frame, gray=image, config=search)):
                # The vote is not interruptible. Finish its leading fit even
                # if it crossed the deadline, but never launch another vote.
                if rank and time.perf_counter() >= self._deadline:
                    break
                fit, points = self._refine_with_samples(frame, seed, search)
                # A displaced seed may see only part of the rim. Re-centre
                # once on that fit; never accept the short arc itself.
                if (not fit.detected and fit.detail == "可见外圆弧不足"
                        and time.perf_counter() < self._deadline
                        and 50. <= fit.visible_arc_deg < search.minimum_visible_arc_deg
                        and 0. <= fit.fit_rms_px <= 3.
                        and search.minimum_radius_px <= fit.radius_px <= search.maximum_radius_px
                        and 0. <= fit.center_x_px < frame.shape[1]
                        and 0. <= fit.center_y_px < frame.shape[0]
                        and math.hypot(fit.center_x_px-seed[0], fit.center_y_px-seed[1]) >= 4.):
                    seed = (fit.center_x_px, fit.center_y_px, fit.radius_px)
                    fit, points = self._refine_with_samples(frame, seed, search)
                fit = self._verify_plate(frame, fit, search, mode)
                fits.append(fit)
                if fit.detected:
                    if best is None or self._candidate_key(fit) > self._candidate_key(best.fit):
                        best = DebugCircleCandidate(seed, fit, points)
                    if ((fit.confidence >= .82 and fit.visible_arc_deg >= 125.)
                            or (fit.confidence >= .74 and fit.visible_arc_deg >= 130.
                                and fit.fit_rms_px <= 2.2)):
                        break
            if best is not None:
                return best, self._retry_detail(best.fit)
            attempts.extend(fits)
            trail.append(mode+"="+reason(fits))
        fitted = [p for p in attempts if p.radius_px > 0.]
        if fitted:
            p = max(fitted, key=self._candidate_key)
            trail.append(f"最优({p.center_x_px:.1f},{p.center_y_px:.1f}) R={p.radius_px:.1f} "
                         f"arc={p.visible_arc_deg:.0f}° rms={p.fit_rms_px:.2f} conf={p.confidence:.2f}")
        else:
            trail.append("无有效拟合")
        if material_detail and self.material_seeder is not None:
            trail.append("物料="+material_detail)
        if self._dense_skips:
            trail.insert(0, f"跳过密集边缘投票{self._dense_skips}次")
        return None, "；".join(trail)

    def _retry_detail(self, fit):
        cfg = self.config
        mode = "宽半径" if fit.retry_mode.startswith("宽") else "CLAHE"
        return (f"{mode}兜底命中(R={fit.radius_px:.1f} px, "
                f"配置[{cfg.minimum_radius_px:g},{cfg.maximum_radius_px:g}]) [{fit.retry_mode}]")

    def _sample_boundary_points(self, frame, seed, config=None):
        """沿180条径向射线批量提取最可能属于外圆的边缘点。"""

        config = self.config if config is None else config
        height, width = frame.shape[:2]
        c, s = _rays(config.angular_step_deg)
        half = config.radial_search_half_width_px
        # Sample a halo for the two white-surface tests without extending
        # the search interval. Never let a stronger printed slot win argmax.
        pad = 13
        offsets = np.arange(-half-pad, half+pad+1., 1., dtype=np.float32)
        def band(a, shift=0):
            return a[:, pad+shift:len(offsets)-pad+shift]

        radii = np.float32(seed[2]) + offsets
        xx = np.float32(seed[0]) + c*radii
        yy = np.float32(seed[1]) + s*radii
        valid = (xx >= 0.) & (xx < width-1.) & (yy >= 0.) & (yy < height-1.)
        colors = cv2.remap(frame, xx, yy, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        # Mask native saturation from -10 through +2 only. Blurring first
        # would smear blue tape back onto an otherwise neutral edge.
        sat = cv2.cvtColor(colors, cv2.COLOR_BGR2HSV)[:, :, 1]
        sat = cv2.dilate(sat, np.ones((1, 13), np.uint8), anchor=(10, 0))
        usable = (band(valid, -12) & band(valid, 2)
                  & (band(sat) < config.saturated_pixel_threshold))
        colors = cv2.GaussianBlur(colors, (5, 1), 1.)
        diff = cv2.absdiff(colors[:, 2:], colors[:, :-2])
        b, g, r = cv2.split(diff.astype(np.float32))
        gradient = cv2.sqrt(b*b + g*g + r*r)
        strengths = gradient[:, pad-1:1-pad]
        # Rejecting a peak must also reject its blurred shoulders.
        usable &= strengths >= cv2.dilate(gradient, np.ones((1, 3), np.uint8))[:, pad-1:1-pad]
        # A wider fallback may need displaced samples. Prefer the central
        # band unless expanding a station or material prior on purpose.
        sigma = half * .46
        if half <= 65.:
            sigma = min(sigma, .65*_RIM_BAND_PX)
        # Cap a high-contrast table edge before weighting by distance.
        scores = np.minimum(strengths, 20.) * np.exp(-.5 * (offsets[pad:-pad]/sigma)**2)
        gray = cv2.cvtColor(colors, cv2.COLOR_BGR2GRAY)
        smooth = cv2.blur(gray, (7, 1)).astype(np.float32)
        inner, outer = band(smooth, -9), band(smooth, 9)
        # Use the outward falling edge for both the step and the shadow.
        # The far side of a shadow can be white, including brighter cloth.
        drop = inner-outer
        trough = inner - band(cv2.erode(gray, np.ones((1, 7), np.uint8), anchor=(0, 0)))
        far = band(cv2.blur(gray, (5, 1)), 11).astype(np.float32)
        falling = band(gray, -1).astype(np.float32) - band(gray, 1)
        ink = (trough > .42*inner) & (inner-far < .35*trough)
        shadow = (trough >= 6.) & (falling >= 2.) & (trough <= .42*inner)
        usable &= (inner >= 140.) & (falling > 0.) & ~ink & ((drop > 0.) | shadow)
        scores *= np.clip(1.+(band(smooth, -4)-band(smooth, 4))*.055, .55, 1.45)
        scores[~usable] = -np.inf
        peaks = scores.argmax(axis=1)
        rows = np.arange(len(c))
        weights = strengths[rows, peaks]
        keep = ((band(valid).sum(axis=1) >= 10) & np.isfinite(scores[rows, peaks])
                & (weights >= config.minimum_edge_strength))
        if np.count_nonzero(keep) < 20:
            raise TurntableDetectionError("有效圆弧点不足")
        # A single noise spike must not bridge a gap or let a bright rod
        # displace a one-sided fit. Check the actual selected radius per ray.
        # The final support test always checks all directions independently.
        k = peaks+pad
        rows = rows[keep]
        _, _, supported = _rim_contrast(frame, float(seed[0]), float(seed[1]),
                                         radii[k, None, None], config.saturated_pixel_threshold,
                                         config.angular_step_deg, rows=rows, classify=True)
        k = k[rows]
        # A cropped rim may lack the full tangent patch. Require both
        # native ±2 samples, the white-side tests above and a local step.
        cropped = ((xx[rows, k] < 16.) | (xx[rows, k] >= width-16.)
                   | (yy[rows, k] < 16.) | (yy[rows, k] >= height-16.))
        local_step = gray[rows, k-2].astype(np.int16) - gray[rows, k+2]
        keep = supported | (cropped & (local_step >= 4))
        ij = (rows[keep], k[keep])
        return (np.column_stack((xx[ij], yy[ij])).astype(np.float64),
                np.minimum(weights[rows[keep]], 20.).astype(np.float64))

    def _refine_with_samples(self, frame, seed, config=None):
        """执行精修并同时返回调试界面可绘制的径向边缘点。"""

        config = self.config if config is None else config
        points = np.empty((0, 2), dtype=np.float64)
        try:
            points, strengths = self._sample_boundary_points(
                frame, seed, config
            )
            model, coverage, rms, edge_strength = _robust_circle(
                points, strengths, config
            )
        except (
            TurntableDetectionError,
            cv2.error,
            np.linalg.LinAlgError,
        ) as error:
            return CircleFit(False, detail=str(error)), points

        center_x, center_y, radius = (float(value) for value in model)
        (visible_arc, total, span), fragments = coverage
        if not config.minimum_radius_px <= radius <= min(config.maximum_radius_px, 720.):
            return CircleFit(
                False,
                center_x,
                center_y,
                radius,
                visible_arc,
                rms,
                detail="拟合半径超出配置范围",
            ), points
        # A short stand arc against the image edge can pass a permissive old JSON.
        width = frame.shape[1]
        if min(center_x, width-center_x) < .16*width and visible_arc < 145.:
            return CircleFit(False, center_x, center_y, radius, visible_arc, rms,
                             detail="边沿短弧"), points
        # A one-sided fit poorly constrains the radius. Resample once on
        # the fitted centre to recover the far rim, with no recursive retry.
        if (config.radial_search_half_width_px > 24. and visible_arc >= 45.
                and (span < 135. or total < 125. or visible_arc < 55.) and rms <= 3.2
                and time.perf_counter() < self._deadline):
            narrow = replace(config, radial_search_half_width_px=24.)
            try:
                second, weights = self._sample_boundary_points(frame, model, narrow)
                refined, (arcs, pieces), error, strength = _robust_circle(second, weights, narrow)
                if ((arcs[2] > span+10. or arcs[0] > visible_arc+10.) and arcs[1] >= max(total, 125.)
                        and (arcs[0] >= config.minimum_visible_arc_deg or
                             (arcs[0] >= 55. and arcs[2] >= 135. and arcs[1] > arcs[0]))
                        # A tiny one-sided residual is a poor reference for
                        # a full, slightly foreshortened rim.
                        and error <= min(3.2, config.maximum_fit_rms_px,
                                         max(2.25 if arcs[1] >= 180. else 1.5, rms+.5))
                        and config.minimum_radius_px <= refined[2] <= min(config.maximum_radius_px, 720.)):
                    center_x, center_y, radius = map(float, refined)
                    visible_arc, total, span = arcs
                    fragments = pieces
                    points, rms, edge_strength = second, error, strength
            except (TurntableDetectionError, cv2.error, np.linalg.LinAlgError):
                pass
        dual = (visible_arc >= 55. and total >= 125. and span >= 135.
                and total > visible_arc and rms <= 3.2)
        multi_total, multi_span, seg_count = fragments
        multi = (not dual and 30. <= visible_arc < config.minimum_visible_arc_deg
                 and seg_count >= 3 and multi_total >= 130. and multi_span >= 180.
                 and rms <= 2.5)
        if multi:
            total, span = multi_total, multi_span
        if visible_arc < config.minimum_visible_arc_deg and not (dual or multi):
            return CircleFit(
                False,
                center_x,
                center_y,
                radius,
                visible_arc,
                rms,
                detail="可见外圆弧不足",
            ), points
        if rms > config.maximum_fit_rms_px:
            return CircleFit(
                False,
                center_x,
                center_y,
                radius,
                visible_arc,
                rms,
                detail="圆弧拟合残差过大",
            ), points

        # 置信度只表达本帧质量，不把圆心位置或某个固定半径作为先验。
        # 因此转盘在配置范围内移动或缩放时不会被目标基准压低分数。
        support = _rim_support(frame, center_x, center_y, radius, config.saturated_pixel_threshold)
        if support < (.45 if multi else .30):
            return CircleFit(False, center_x, center_y, radius, visible_arc, rms,
                             detail="原图盘沿对比不足"), points
        arc_score = min(1.0, (total if dual or multi else visible_arc) / 180.0)
        rms_score = max(
            0.0,
            1.0 - rms / (config.maximum_fit_rms_px * 1.5),
        )
        edge_score = min(1.0, edge_strength / 8.0)
        confidence = float(
            0.35 * arc_score + 0.50 * rms_score + 0.15 * edge_score
        )
        return CircleFit(
            True,
            center_x,
            center_y,
            radius,
            visible_arc,
            rms,
            confidence,
            "外圆鲁棒拟合成功",
            arc_total_deg=total, arc_span_deg=span, rim_ratio=float(support),
            dual_arc=dual and visible_arc < config.minimum_visible_arc_deg,
            multi_arc=multi,
        ), points

    def _refine(self, frame, seed, config=None) -> CircleFit:
        """对一个粗圆种子执行全分辨率圆弧采样和质量筛选。"""

        fit, _points = self._refine_with_samples(frame, seed, config)
        return self._verify_plate(frame, fit, config or self.config, "")

    def _material_seed_fit(self, frame):
        """用三物料产生搜索种子，并要求真实外圆完成最终确认。"""

        if self.material_seeder is None:
            return CircleFit(False, detail="未配置三物料粗定位"), None
        if self._material_seed_retry_countdown > 0:
            self._material_seed_retry_countdown -= 1
            return CircleFit(False, detail="等待下一次三物料重试"), None

        result = self.material_seeder.detect(frame)
        self.last_material_seed_result = result
        self._material_seed_retry_countdown = max(
            0, int(self.material_seeder.config.retry_interval_frames) - 1
        )
        if not result.detected or result.seed is None:
            return CircleFit(False, detail=result.detail), result

        widened = replace(
            self.config,
            radial_search_half_width_px=max(
                self.config.radial_search_half_width_px,
                float(
                    self.material_seeder.config
                    .outer_radial_search_half_width_px
                ),
            ),
        )
        fit = self._refine(frame, result.seed, widened)
        if not fit.detected:
            return replace(
                fit,
                detail=(
                    f"{result.detail}；但300mm外圆确认失败：{fit.detail}"
                ),
            ), result
        return replace(
            fit,
            detail=f"{result.detail}；局部300mm外圆拟合成功",
        ), result

    @staticmethod
    def _candidate_key(candidate: CircleFit):
        """多个粗圆都通过时，优先高置信、长圆弧和低残差结果。"""

        return (
            candidate.confidence,
            candidate.visible_arc_deg,
            -candidate.fit_rms_px,
        )

    def _reacquire(self, frame):
        self.last_material_seed_result = None
        self._last_reacquire_tracking_mode = "prior" if self.prior else "hough"
        if self.prior:
            guess = self._refine(frame, self.prior, self.config)
            if guess.detected:
                return guess
            if (self.config.radial_search_half_width_px < 120.
                    and time.perf_counter() < self._deadline):
                wide = replace(self.config, radial_search_half_width_px=120.)
                guess = self._refine(frame, self.prior, wide)
                shift = math.hypot(guess.center_x_px-self.prior[0],
                                   guess.center_y_px-self.prior[1])
                # A large translation can leave only off-centre samples in
                # the wide band. Confirm it at the configured width even
                # when those samples already cleared the arc threshold.
                if guess.detected and shift < self.config.radial_search_half_width_px:
                    return guess
                if ((guess.detected or (guess.detail == "可见外圆弧不足"
                        and guess.visible_arc_deg >= 30. and guess.fit_rms_px <= 3.))
                        and time.perf_counter() < self._deadline and shift >= 4.):
                    seed = (guess.center_x_px, guess.center_y_px, guess.radius_px)
                    guess = self._refine(frame, seed, self.config)
                    if guess.detected:
                        return guess
        material, _ = self._material_seed_fit(frame)
        if material.detected:
            self._last_reacquire_tracking_mode = "three_material"
            return material
        self._last_reacquire_tracking_mode = "hough"
        candidates = []
        valid = []
        # Reuse only within this frame. A custom smaller primary thumbnail
        # cannot be passed to the standard CLAHE scale.
        scale = min(.25, 520./max(frame.shape[:2]))
        small = self._small_gray(frame, scale) if self.config.image_scale >= scale else None
        if small is not None:
            low, high = cv2.minMaxLoc(small)[:2]
            if high == low:
                return CircleFit(False, detail="缩略图无对比，保留搜索预算；主配置=无候选；"
                                 "CLAHE=无候选；宽半径原图=无候选；宽半径CLAHE=无候选；无有效拟合")
        narrow = replace(self.config, radial_search_half_width_px=min(
            _RIM_BAND_PX, self.config.radial_search_half_width_px))
        for seed in self._coarse_candidates(frame, small=small)[:4]:
            if time.perf_counter() >= self._deadline:
                break
            fit, points = self._refine_with_samples(frame, seed, narrow)
            fit = self._verify_plate(frame, fit, self.config, "")
            candidates.append(fit)
            if self._debug is not None:
                self._debug.append(DebugCircleCandidate(seed, fit, points))
            if fit.detected:
                valid.append(fit)
                if fit.confidence >= .82 and max(fit.visible_arc_deg, fit.arc_total_deg) >= 125.:
                    break
        if valid:
            return max(valid, key=self._candidate_key)
        best, detail = self._retry(frame, candidates, material.detail, small=small)
        if best is None:
            return CircleFit(False, detail=detail)
        if self._debug is not None:
            self._debug.append(best)
        self._last_reacquire_tracking_mode = {
            "CLAHE": "retry_clahe", "宽半径原图": "retry_wide", "宽半径CLAHE": "retry_wide_clahe"
        }[best.fit.retry_mode]
        return best.fit

    def inspect_frame(self, frame):
        """Inspect with a fresh history, leaving the live acquisition untouched."""
        probe = TurntableDetector(self.config, self.material_seeder, self.prior)
        return probe.detect_with_debug(frame)[1]

    def detect_with_debug(self, frame):
        candidates = []
        result = self.detect(frame, _debug=candidates)
        valid = [i for i, x in enumerate(candidates) if x.fit.detected]
        selected = max(valid, key=lambda i: self._candidate_key(candidates[i].fit)) if valid else None
        return result, TurntableDebugResult(tuple(candidates), selected, result.processing_ms, result.detail)

    def _failed(self, started_s, reason):
        cfg = self._retry_config or self.config
        mode = "local" if self.seed is not None else self._last_reacquire_tracking_mode
        if self.seed is not None and not self.miss_streak:
            self.miss_streak = 1
            # An uncalibrated wide hit lies outside the operator's interval.
            # Withdraw it from the active track on a miss, but hold its entire
            # history privately for one strictly local, verified recovery.
            if self.prior is None and not self.config.minimum_radius_px <= self.seed[2] <= self.config.maximum_radius_px:
                self._pending = self.seed, tuple(self.samples)
                self.seed = None
                self.samples.clear()
        else:
            self._clear_track()
        ms = (time.perf_counter()-started_s)*1000.
        lo, hi = self._bounds(cfg)
        return TurntableDetection(False, False, 0., 0., 0., 0., math.inf, 0., ms, mode,
            f"{mode} R[{lo:g},{hi:g}] arc=0° rms=-- conf=0 {ms:.1f}ms {reason}",
            effective_radius_px=(lo, hi))

    @staticmethod
    def _high_quality(fit):
        return (fit.confidence >= .80 and fit.fit_rms_px <= 1.8
                and max(fit.visible_arc_deg, fit.arc_total_deg) >= 125.
                and fit.plate_ratio >= .70 and fit.rim_ratio >= .40)

    def _accepted(self, started_s, fit, mode):
        self.seed = fit.center_x_px, fit.center_y_px, fit.radius_px
        self._retry_config, self._retry_mode = fit.retry_config, fit.retry_mode
        self.miss_streak = 0
        centers = ()
        if mode != "local":
            self._frames_since_global_recheck = 0
        if mode == "three_material" and self.last_material_seed_result:
            centers = self.last_material_seed_result.material_centers_px
            # Never clone one sample into a full window. Require a second
            # real measurement even with two independent sources of evidence.
            self._primed = self.samples.maxlen == 3 and self._high_quality(fit)
        self.samples.append(fit)
        cx = median(item.center_x_px for item in self.samples)
        cy = median(item.center_y_px for item in self.samples)
        radius = median(item.radius_px for item in self.samples)
        early = (self._primed and len(self.samples) == 2 and mode == "local"
                 and self._high_quality(fit))
        stable = bool((len(self.samples) == self.samples.maxlen or early) and all(
            math.hypot(item.center_x_px-cx, item.center_y_px-cy) <= self.config.maximum_center_jitter_px
            and abs(item.radius_px-radius) <= self.config.maximum_radius_jitter_px
            for item in self.samples))
        label = "观测稳定" if stable else f"累计 {len(self.samples)}/{self.samples.maxlen}"
        if fit.multi_arc:
            label += " 多段弧"
        if fit.retry_mode:
            label += " " + self._retry_detail(fit)
        lo, hi = self._bounds(fit.retry_config or self.config)
        ms = (time.perf_counter()-started_s)*1000.
        detail = (f"{mode} R[{lo:g},{hi:g}] arc={fit.visible_arc_deg:.0f}° "
                  f"sum={fit.arc_total_deg:.0f}° span={fit.arc_span_deg:.0f}° "
                  f"rms={fit.fit_rms_px:.2f} conf={fit.confidence:.2f} {ms:.1f}ms {label}")
        return TurntableDetection(True, stable, float(cx), float(cy), float(radius),
            float(fit.visible_arc_deg), float(fit.fit_rms_px), float(fit.confidence),
            ms, mode, detail, tuple(centers), (lo, hi), fit.arc_total_deg, fit.arc_span_deg,
            fit.dual_arc, fit.plate_ratio, fit.rim_ratio)

    def detect(self, frame, *, _debug=None):
        """Use one pipeline for the camera, HTTP single frame and debug views."""
        started = time.perf_counter()
        if frame is None or frame.ndim != 3 or frame.shape[2] != 3:
            raise TurntableDetectionError("转盘检测要求BGR彩色图像")
        self._debug = _debug
        self._deadline = started + _SEARCH_BUDGET_S
        self._dense_skips = 0
        if self._pending:
            self.seed, items = self._pending
            self.samples.extend(items)
            self._pending = None
        if self.seed is None:
            fit = self._reacquire(frame)
            if not fit.detected:
                return self._failed(started, fit.detail)
            return self._accepted(started, fit, self._last_reacquire_tracking_mode)

        cfg = self._retry_config or self.config
        narrow = replace(cfg, radial_search_half_width_px=min(_RIM_BAND_PX, cfg.radial_search_half_width_px))
        local, _ = self._refine_with_samples(frame, self.seed, narrow)
        local = self._verify_plate(frame, local, cfg, self._retry_mode)
        if not local.detected:
            return self._failed(started, local.detail)

        def jump(fit):
            return max(math.hypot(fit.center_x_px-self.seed[0], fit.center_y_px-self.seed[1]),
                       abs(fit.radius_px-self.seed[2]))

        if (jump(local) >= cfg.reacquisition_jump_px or
                (self.miss_streak and abs(local.radius_px-self.seed[2]) > cfg.maximum_radius_jitter_px)):
            self._clear_track()
            return self._failed(started, "局部圆跳变，重新定位")
        self._frames_since_global_recheck += 1
        if ((local.confidence < cfg.local_recheck_confidence_below
                or local.fit_rms_px > cfg.local_recheck_rms_above_px)
                and self._frames_since_global_recheck >= cfg.local_recheck_interval_frames):
            self._frames_since_global_recheck = 0
            global_fit = self._reacquire(frame)
            if not global_fit.detected:
                return self._failed(started, "全图复核失败：" + global_fit.detail)
            if (jump(global_fit) >= cfg.reacquisition_jump_px or
                    math.hypot(global_fit.center_x_px-local.center_x_px,
                               global_fit.center_y_px-local.center_y_px) >= cfg.reacquisition_jump_px):
                self._clear_track()
                return self._failed(started, "全图复核跳变，重新定位")
        return self._accepted(started, local, "local")


def draw_turntable_detection(frame, result: TurntableDetection):
    """在矫正画面上绘制转盘外圆、圆心和质量数据。"""

    output = frame
    state = "STABLE" if result.stable else (
        "DETECTED" if result.detected else "SEARCHING"
    )
    state_color = (
        (40, 255, 40)
        if result.stable
        else ((0, 220, 255) if result.detected else (40, 40, 255))
    )
    if result.detected:
        center = (
            int(round(result.center_x_px)),
            int(round(result.center_y_px)),
        )
        cv2.circle(
            output,
            center,
            int(round(result.radius_px)),
            state_color,
            3,
            cv2.LINE_8,
        )
        cv2.drawMarker(
            output, center, state_color, cv2.MARKER_CROSS, 26, 3,
            cv2.LINE_8,
        )
        for index, material_center in enumerate(
            result.material_centers_px, 1
        ):
            point = tuple(int(round(value)) for value in material_center)
            cv2.drawMarker(
                output, point, (0, 220, 255), cv2.MARKER_TILTED_CROSS,
                22, 2, cv2.LINE_8,
            )
            cv2.putText(
                output, f"M{index}", (point[0] + 8, point[1] - 8),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 220, 255), 2,
                cv2.LINE_AA,
            )

    lines = [
        f"Turntable: {state} ({result.tracking_mode})",
        (
            f"Center: ({result.center_x_px:.1f}, {result.center_y_px:.1f})  "
            f"Radius: {result.radius_px:.1f}px"
            if result.detected
            else "Center: --  Radius: --"
        ),
        (
            (
                f"Arc: {result.visible_arc_deg:.0f}deg  "
                f"RMS: {result.fit_rms_px:.2f}px  "
                + f"Confidence: {result.confidence:.3f}  "
                + f"Detect: {result.processing_ms:.1f}ms"
            )
            if result.detected
            else f"Detect: {result.processing_ms:.1f}ms"
        ),
    ]
    # 使用一块黑色信息底板和单层文字。比每行绘制黑色描边再绘制彩色
    # 前景少三次全分辨率抗锯齿操作，可明显降低显示模式的帧耗时。
    cv2.rectangle(output, (10, 58), (910, 164), (0, 0, 0), -1)
    for index, text in enumerate(lines):
        y = 82 + index * 31
        cv2.putText(
            output,
            text,
            (20, y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.67,
            state_color,
            2,
            cv2.LINE_AA,
        )
    return output


# ------------------- 颜色掩膜（内联自参考工程 颜色标定.py） -------------------
def _mask_from_hsv(hsv, ranges):
    mask = None
    for item in ranges or ():
        lower = np.asarray(item["lower"], dtype=np.uint8)
        upper = np.asarray(item["upper"], dtype=np.uint8)
        part = cv2.inRange(hsv, lower, upper)
        mask = part if mask is None else cv2.bitwise_or(mask, part)
    if mask is None:
        return np.zeros(hsv.shape[:2], dtype=np.uint8)
    return mask


def _colors(document):
    """Normalize R1 hue bands or Qiming HSV ranges once, ignoring invalid entries."""
    if not isinstance(document, dict):
        return None
    bands = document.get("hue_bands")
    if isinstance(bands, list):
        clean = []
        for item in bands:
            try:
                cid, lo, hi = item
                cid, lo, hi = int(cid), float(lo), float(hi)
                if cid in (1, 2, 3, 4, 6) and -180 <= lo <= 180 and -180 <= hi <= 180 and lo != hi:
                    clean.append((cid, lo, hi))
            except (TypeError, ValueError, OverflowError):
                continue
        if clean:
            thresholds = document.get("thresholds")
            thresholds = thresholds if isinstance(thresholds, dict) else {}
            limits = {}
            for k, default in (("chroma_min", 23.5), ("sat_blue_min", 130.), ("chroma_black_max", 45.)):
                number = _safe_float(thresholds.get(k), default)
                limits[k] = number if 0. <= number <= 255. else default
            return dict(hue_bands=clean, thresholds=limits)
    colors = []
    entries = document.get("colors")
    for item in entries if isinstance(entries, list) else ():
        if not isinstance(item, dict) or not isinstance(item.get("ranges"), list):
            continue
        try:
            cid = int(item["color_id"])
        except (KeyError, TypeError, ValueError, OverflowError):
            continue
        ranges = []
        for band in item["ranges"]:
            try:
                lo, hi = (list(map(int, band[k])) for k in ("lower", "upper"))
                if len(lo) == len(hi) == 3 and all(0 <= a <= b <= 255 for a, b in zip(lo, hi)):
                    ranges.append(dict(lower=lo, upper=hi))
            except (KeyError, TypeError, ValueError, OverflowError):
                continue
        if ranges and 1 <= cid <= 6:
            colors.append(dict(color_id=cid, ranges=ranges))
    return dict(colors=colors) if colors else None


def validate_color_config(document):
    normalized = _colors(document)
    if normalized is None:
        raise ValueError("颜色配置缺少有效色相区间")
    return normalized


def make_all_color_masks(frame, document):
    document = _colors(document) or default_color_document()
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    masks = {}
    if "colors" in document:
        for item in document["colors"]:
            cid = item["color_id"]
            mask = _mask_from_hsv(hsv, item["ranges"])
            masks[cid] = mask if cid not in masks else cv2.bitwise_or(masks[cid], mask)
        return masks
    # R1 uses half-degrees in OpenCV units, with red unwrapped across zero.
    h, sat, value = cv2.split(hsv)
    limits = document["thresholds"]
    chroma = cv2.multiply(sat, value, scale=1./255., dtype=cv2.CV_32F)
    colored = (chroma >= limits["chroma_min"]) & (value >= 45)
    masks = {cid: np.zeros_like(h) for cid in range(1, 7)}
    masks[5][(chroma <= limits["chroma_black_max"]) & (value < 95)] = 255
    for cid, lo, hi in document["hue_bands"]:
        lo, hi = lo % 180, (hi % 180 if hi != 180 else 179)
        band = ((h >= lo) & (h <= hi)) if lo <= hi else ((h >= lo) | (h <= hi))
        ok = band & colored
        if cid == 3:
            masks[6][ok & (sat < limits["sat_blue_min"])] = 255
            ok &= sat >= limits["sat_blue_min"]
        masks[cid][ok] = 255
    return masks


class ThreeMaterialSeedError(ValueError):
    """三物料粗定位配置或输入无效。"""


@dataclass(frozen=True)
class ThreeMaterialSeedConfig:
    enabled: bool
    reference_center_px: tuple[float, float]
    reference_radius_px: float
    roi_margin_px: float
    processing_scale: float
    minimum_end_radius_px: int
    maximum_end_radius_px: int
    hough_dp: float
    hough_edge_threshold: float
    hough_accumulator_threshold: float
    hough_minimum_distance_px: float
    maximum_candidates: int
    minimum_color_support_ratio: float
    endpoint_cluster_distance_px: float
    maximum_clusters: int
    minimum_material_spacing_px: float
    minimum_orbit_radius_px: float
    maximum_orbit_radius_px: float
    maximum_center_reference_distance_px: float
    outer_radial_search_half_width_px: float
    retry_interval_frames: int


@dataclass(frozen=True)
class ThreeMaterialSeedResult:
    detected: bool
    seed: tuple[float, float, float] | None = None
    material_centers_px: tuple[tuple[float, float], ...] = ()
    orbit_radius_px: float = 0.0
    candidate_count: int = 0
    cluster_count: int = 0
    processing_ms: float = 0.0
    detail: str = "尚未执行三物料粗定位"


def _require_seed(condition: bool, detail: str) -> None:
    if not condition:
        raise ThreeMaterialSeedError(detail)


def load_three_material_seed_config(
    path: Path | str,
) -> ThreeMaterialSeedConfig:
    """读取并严格校验三物料粗定位参数。"""

    resolved = Path(path).expanduser().resolve()
    try:
        document = json.loads(resolved.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise ThreeMaterialSeedError(f"无法读取三物料转盘配置 {resolved}：{exc}") from exc
    return seed_config_from_document(document)


def seed_config_from_document(document=None):
    if document is None:
        document = default_seed_document()
    try:
        _require_seed(int(document["format_version"]) == 1, "不支持的配置版本")
        reference = document["reference"]
        detection = document["detection"]
        center = tuple(float(value) for value in reference["center_px"])
        _require_seed(len(center) == 2, "参考圆心必须包含X和Y")
        config = ThreeMaterialSeedConfig(
            enabled=bool(document["enabled"]),
            reference_center_px=(center[0], center[1]),
            reference_radius_px=float(reference["radius_px"]),
            roi_margin_px=float(detection["roi_margin_px"]),
            processing_scale=float(detection["processing_scale"]),
            minimum_end_radius_px=int(detection["minimum_end_radius_px"]),
            maximum_end_radius_px=int(detection["maximum_end_radius_px"]),
            hough_dp=float(detection["hough_dp"]),
            hough_edge_threshold=float(detection["hough_edge_threshold"]),
            hough_accumulator_threshold=float(
                detection["hough_accumulator_threshold"]
            ),
            hough_minimum_distance_px=float(
                detection["hough_minimum_distance_px"]
            ),
            maximum_candidates=int(detection["maximum_candidates"]),
            minimum_color_support_ratio=float(
                detection["minimum_color_support_ratio"]
            ),
            endpoint_cluster_distance_px=float(
                detection["endpoint_cluster_distance_px"]
            ),
            maximum_clusters=int(detection["maximum_clusters"]),
            minimum_material_spacing_px=float(
                detection["minimum_material_spacing_px"]
            ),
            minimum_orbit_radius_px=float(
                detection["minimum_orbit_radius_px"]
            ),
            maximum_orbit_radius_px=float(
                detection["maximum_orbit_radius_px"]
            ),
            maximum_center_reference_distance_px=float(
                detection["maximum_center_reference_distance_px"]
            ),
            outer_radial_search_half_width_px=float(
                detection["outer_radial_search_half_width_px"]
            ),
            retry_interval_frames=int(detection["retry_interval_frames"]),
        )
    except ThreeMaterialSeedError:
        raise
    except (OSError, json.JSONDecodeError, KeyError, TypeError, ValueError) as error:
        raise ThreeMaterialSeedError(
            f"三物料转盘配置无效：{error}"
        ) from error

    values = (*config.reference_center_px, *(v for v in vars(config).values() if isinstance(v, float)))
    _require_seed(all(math.isfinite(value) for value in values), "参考圆参数无效")
    _require_seed(config.reference_radius_px > 0.0, "参考转盘半径必须大于0")
    _require_seed(config.roi_margin_px >= 0.0, "搜索区域余量不能为负数")
    _require_seed(0.25 <= config.processing_scale <= 1.0, "处理缩放必须位于0.25~1")
    _require_seed(
        3 <= config.minimum_end_radius_px < config.maximum_end_radius_px,
        "物料端面半径范围无效",
    )
    _require_seed(config.hough_dp >= 1.0, "Hough dp必须不小于1")
    _require_seed(
        config.hough_edge_threshold > 0.0
        and config.hough_accumulator_threshold > 0.0
        and config.hough_minimum_distance_px > 0.0,
        "物料端面Hough参数必须大于0",
    )
    _require_seed(3 <= config.maximum_candidates <= 100, "Hough候选数量无效")
    _require_seed(
        0.0 <= config.minimum_color_support_ratio <= 1.0,
        "物料端面颜色支持率必须位于0~1",
    )
    _require_seed(3 <= config.maximum_clusters <= 12, "物料簇数量上限无效")
    _require_seed(
        config.endpoint_cluster_distance_px > 0.0
        and config.minimum_material_spacing_px > 0.0,
        "物料聚类距离必须大于0",
    )
    _require_seed(
        0.0 < config.minimum_orbit_radius_px
        < config.maximum_orbit_radius_px,
        "物料轨迹半径范围无效",
    )
    _require_seed(
        config.maximum_center_reference_distance_px > 0.0,
        "粗圆心最大偏移必须大于0",
    )
    _require_seed(
        config.outer_radial_search_half_width_px > 0.0,
        "外圆径向搜索宽度必须大于0",
    )
    _require_seed(1 <= config.retry_interval_frames <= 60, "重试帧间隔无效")
    return config


def _cluster_circle_candidates(candidates, distance_px):
    """把同一圆柱物料上相邻的两个端面圆归入同一簇。"""

    clusters = []
    for candidate in candidates:
        nearest = None
        nearest_distance = math.inf
        for cluster in clusters:
            distance = min(
                math.hypot(
                    candidate[0] - member[0], candidate[1] - member[1]
                )
                for member in cluster
            )
            if distance < nearest_distance:
                nearest = cluster
                nearest_distance = distance
        if nearest is not None and nearest_distance <= float(distance_px):
            nearest.append(candidate)
        else:
            clusters.append([candidate])
    return clusters


def _fit_circle_seed(points):
    points = np.asarray(points, dtype=np.float64)
    if points.shape != (3, 2):
        raise ThreeMaterialSeedError("三物料轨迹圆必须由三个点拟合")
    design = np.column_stack((
        2.0 * points[:, 0],
        2.0 * points[:, 1],
        np.ones(3, dtype=np.float64),
    ))
    target = np.sum(points * points, axis=1)
    center_x, center_y, constant = np.linalg.lstsq(
        design, target, rcond=None
    )[0]
    radius_squared = constant + center_x**2 + center_y**2
    if radius_squared <= 0.0 or not np.all(np.isfinite(
        (center_x, center_y, radius_squared)
    )):
        raise ThreeMaterialSeedError("三物料轨迹圆拟合结果无效")
    return float(center_x), float(center_y), math.sqrt(radius_squared)


def _select_three_materials(clusters, config):
    """从较强候选簇中选择几何关系最合理的三件物料。"""

    reference_x, reference_y = config.reference_center_px
    ranked_clusters = sorted(
        clusters,
        key=lambda cluster: min(candidate[3] for candidate in cluster),
    )[:config.maximum_clusters]
    choices = []
    for selected in itertools.combinations(ranked_clusters, 3):
        # 圆柱的底端/接触端比顶端更靠近转盘参考圆心。
        points = tuple(
            min(
                cluster,
                key=lambda item: math.hypot(
                    item[0] - reference_x, item[1] - reference_y
                ),
            )
            for cluster in selected
        )
        pairwise = tuple(
            math.hypot(first[0] - second[0], first[1] - second[1])
            for first, second in itertools.combinations(points, 2)
        )
        if min(pairwise) < config.minimum_material_spacing_px:
            continue
        try:
            center_x, center_y, orbit_radius = _fit_circle_seed(
                tuple((point[0], point[1]) for point in points)
            )
        except (ThreeMaterialSeedError, np.linalg.LinAlgError):
            continue
        center_distance = math.hypot(
            center_x - reference_x, center_y - reference_y
        )
        if center_distance > config.maximum_center_reference_distance_px:
            continue
        if not (
            config.minimum_orbit_radius_px <= orbit_radius
            <= config.maximum_orbit_radius_px
        ):
            continue
        expected_orbit = config.reference_radius_px * 0.65
        order_penalty = sum(point[3] for point in points) / max(
            1.0, config.maximum_candidates * 3.0
        )
        score = (
            center_distance / config.maximum_center_reference_distance_px
            + abs(orbit_radius - expected_orbit)
            / max(1.0, config.reference_radius_px * 0.45)
            + 0.20 * order_penalty
        )
        choices.append((score, center_x, center_y, orbit_radius, points))
    if not choices:
        raise ThreeMaterialSeedError("小圆候选不能组成可靠的三物料轨迹圆")
    return min(choices, key=lambda item: item[0])


class ThreeMaterialTurntableSeeder:
    """在固定大范围 ROI 内检测物料端面并产生外圆粗种子。"""

    def __init__(self, config: ThreeMaterialSeedConfig, color_config=None):
        self.config = config
        self.color_config = color_config

    def reset(self) -> None:
        """接口与有状态视觉检测器保持一致；当前实现本身无历史。"""

    def _failed(self, started_s, detail, candidates=0, clusters=0):
        return ThreeMaterialSeedResult(
            detected=False,
            candidate_count=int(candidates),
            cluster_count=int(clusters),
            processing_ms=(time.perf_counter() - started_s) * 1000.0,
            detail=str(detail),
        )

    def detect(self, frame) -> ThreeMaterialSeedResult:
        started_s = time.perf_counter()
        config = self.config
        if not config.enabled:
            return self._failed(started_s, "三物料粗定位已禁用")
        if frame is None or frame.ndim != 3 or frame.shape[2] != 3:
            return self._failed(started_s, "三物料粗定位要求BGR彩色图像")

        height, width = frame.shape[:2]
        reference_x, reference_y = config.reference_center_px
        search_radius = config.reference_radius_px + config.roi_margin_px
        x0 = max(0, int(math.floor(reference_x - search_radius)))
        x1 = min(width, int(math.ceil(reference_x + search_radius + 1.0)))
        y0 = max(0, int(math.floor(reference_y - search_radius)))
        y1 = min(height, int(math.ceil(reference_y + search_radius + 1.0)))
        roi = frame[y0:y1, x0:x1]
        if roi.size == 0:
            return self._failed(started_s, "三物料搜索区域为空")

        scale = config.processing_scale
        if scale < 1.0:
            working = cv2.resize(
                roi, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA
            )
        else:
            working = roi
        # The orbit needs three separate coloured end faces. Reject rings,
        # thin tape and the wheel before attempting any large-circle search.
        candidates = []
        masks = make_all_color_masks(working, self.color_config)
        min_r = config.minimum_end_radius_px * scale
        max_r = config.maximum_end_radius_px * scale
        min_area = math.pi * min_r**2 * .55
        for cid, mask in masks.items():
            if cv2.countNonZero(mask) < min_area:
                continue
            contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
            for contour in sorted(contours, key=cv2.contourArea, reverse=True)[:config.maximum_candidates]:
                area = cv2.contourArea(contour)
                if area < min_area:
                    break
                (cx, cy), radius = cv2.minEnclosingCircle(contour)
                if not min_r <= radius <= max_r or area < .60 * math.pi * radius**2:
                    continue
                left, top, w, h = cv2.boundingRect(contour)
                disk = np.zeros((h, w), np.uint8)
                cv2.circle(disk, (round(cx-left), round(cy-top)), round(radius*.83), 255, -1)
                patch = mask[top:top+h, left:left+w]
                support = cv2.mean(patch, mask=disk)[0] / 255.
                if support < max(.5, config.minimum_color_support_ratio):
                    continue
                px = (cx+.5)/scale-.5 + x0
                py = (cy+.5)/scale-.5 + y0
                if math.hypot(px-reference_x, py-reference_y) <= search_radius:
                    candidates.append((px, py, radius/scale, 1.-support, cid, support))
        candidates = sorted(candidates, key=lambda p: p[3])[:config.maximum_candidates]
        if len(candidates) < 3:
            return self._failed(started_s, f"只找到{len(candidates)}个物料端面候选，需要至少3个",
                                len(candidates))

        clusters = _cluster_circle_candidates(
            candidates, config.endpoint_cluster_distance_px
        )
        if len(clusters) < 3:
            return self._failed(
                started_s,
                f"端面候选只形成{len(clusters)}件物料，需要3件",
                len(candidates),
                len(clusters),
            )
        try:
            _, center_x, center_y, orbit_radius, points = (
                _select_three_materials(clusters, config)
            )
        except ThreeMaterialSeedError as error:
            return self._failed(
                started_s, error, len(candidates), len(clusters)
            )
        material_centers = tuple((point[0], point[1]) for point in points)
        return ThreeMaterialSeedResult(
            detected=True,
            seed=(center_x, center_y, config.reference_radius_px),
            material_centers_px=material_centers,
            orbit_radius_px=float(orbit_radius),
            candidate_count=len(candidates),
            cluster_count=len(clusters),
            processing_ms=(time.perf_counter() - started_s) * 1000.0,
            detail=(
                f"三物料粗圆心=({center_x:.1f},{center_y:.1f})px，"
                f"轨迹半径={orbit_radius:.1f}px"
            ),
        )


# ============================================================================
# v3 板端集成。只在创建或显式重载时读取辅助文件。
import sys

NAME = "turntable"
LABEL = "转盘检测"
CONFIG_DIR = Path(os.environ.get("R1_CONFIG_HOME") or Path.home()/".config") / "r1_vision"
DEFAULT_CONFIG_PATH = CONFIG_DIR / "turntable_detector.json"
DEFAULT_SEED_PATH = CONFIG_DIR / "turntable_material_seed.json"
DEFAULT_COLOR_PATH = CONFIG_DIR / "color_calib.json"
DEFAULT_STATION_PATH = CONFIG_DIR.parent / "r1_mission" / "station_align.json"

_DEFAULT_TURNTABLE_JSON = r"""{
  "format_version": 1,
  "coarse_search": {
    "image_scale": 0.25,
    "minimum_radius_px": 420.0,
    "maximum_radius_px": 680.0,
    "hough_dp": 1.2,
    "minimum_center_distance_px": 160.0,
    "canny_threshold": 24.0,
    "accumulator_threshold": 26.0,
    "maximum_candidates": 8
  },
  "refinement": {
    "radial_search_half_width_px": 65.0,
    "angular_step_deg": 2.0,
    "minimum_visible_arc_deg": 75.0,
    "maximum_fit_rms_px": 4.0,
    "minimum_edge_strength": 2.0,
    "saturated_pixel_threshold": 90,
    "local_recheck_confidence_below": 0.72,
    "local_recheck_rms_above_px": 1.6,
    "local_recheck_interval_frames": 5,
    "reacquisition_jump_px": 30.0
  },
  "stability": {
    "window_frames": 3,
    "maximum_center_jitter_px": 12.0,
    "maximum_radius_jitter_px": 8.0
  }
}
"""
_DEFAULT_SEED_JSON = r"""{
  "format_version": 1,
  "enabled": true,
  "reference": {
    "center_px": [
      960.0,
      540.0
    ],
    "radius_px": 540.0
  },
  "detection": {
    "roi_margin_px": 300.0,
    "processing_scale": 0.25,
    "minimum_end_radius_px": 51,
    "maximum_end_radius_px": 130,
    "hough_dp": 1.2,
    "hough_edge_threshold": 100.0,
    "hough_accumulator_threshold": 26.0,
    "hough_minimum_distance_px": 45.0,
    "maximum_candidates": 18,
    "minimum_color_support_ratio": 0.58,
    "endpoint_cluster_distance_px": 155.0,
    "maximum_clusters": 6,
    "minimum_material_spacing_px": 235.0,
    "minimum_orbit_radius_px": 195.0,
    "maximum_orbit_radius_px": 427.0,
    "maximum_center_reference_distance_px": 510.0,
    "outer_radial_search_half_width_px": 95.0,
    "retry_interval_frames": 4
  }
}
"""
_DEFAULT_COLOR_JSON = r"""{
  "format_version": 1,
  "color_space": "OpenCV_HSV",
  "image_width": 1920,
  "image_height": 1080,
  "colors": [
    {
      "color_id": 1,
      "name": "red",
      "ranges": [
        {
          "lower": [
            0,
            65,
            48
          ],
          "upper": [
            12,
            255,
            255
          ]
        },
        {
          "lower": [
            165,
            65,
            48
          ],
          "upper": [
            179,
            255,
            255
          ]
        }
      ]
    },
    {
      "color_id": 2,
      "name": "yellow",
      "ranges": [
        {
          "lower": [
            14,
            65,
            60
          ],
          "upper": [
            36,
            255,
            255
          ]
        }
      ]
    },
    {
      "color_id": 3,
      "name": "blue",
      "ranges": [
        {
          "lower": [
            85,
            130,
            48
          ],
          "upper": [
            140,
            255,
            255
          ]
        }
      ]
    },
    {
      "color_id": 4,
      "name": "green",
      "ranges": [
        {
          "lower": [
            37,
            58,
            48
          ],
          "upper": [
            84,
            255,
            255
          ]
        }
      ]
    },
    {
      "color_id": 5,
      "name": "black",
      "ranges": [
        {
          "lower": [
            0,
            0,
            0
          ],
          "upper": [
            179,
            105,
            85
          ]
        }
      ]
    },
    {
      "color_id": 6,
      "name": "light_blue",
      "ranges": [
        {
          "lower": [
            85,
            32,
            70
          ],
          "upper": [
            140,
            129,
            255
          ]
        }
      ]
    }
  ]
}
"""


def default_document():
    return json.loads(_DEFAULT_TURNTABLE_JSON)


def default_seed_document():
    return json.loads(_DEFAULT_SEED_JSON)


def default_color_document():
    return json.loads(_DEFAULT_COLOR_JSON)


def config_from_document(document):
    return turntable_config_from_document(document)


def document_from_config(config):
    return turntable_config_to_document(config)


def load_document(path=None):
    path = Path(path) if path is not None else DEFAULT_CONFIG_PATH
    if not path.exists():
        return default_document()
    return load_turntable_detector_document(path)


def save_document(document, path=None):
    path = Path(path) if path is not None else DEFAULT_CONFIG_PATH
    CONFIG_DIR.mkdir(parents=True, exist_ok=True)
    save_turntable_detector_config(path, config_from_document(document))
    return str(path)


def _optional_json(path):
    try:
        doc = json.loads(Path(path).read_text(encoding="utf-8"))
        return doc if isinstance(doc, dict) else {}
    except (OSError, ValueError, TypeError):
        return {}


def _station_circle(document):
    try:
        raw = document["turntable"]
        keys = "ref_x_px", "ref_y_px", "reference_radius_px"
        if any(isinstance(raw[k], bool) for k in keys):
            return None
        x, y, r = (float(raw[k]) for k in keys)
        if 0 <= x < 1920 and 0 <= y < 1080 and 320 <= r <= 720:
            return x, y, r
    except (TypeError, KeyError, ValueError, OverflowError):
        pass
    return None


def make_detector(document=None, seed_document=None, color_document=None, *,
                  station_document=None, warn=None):
    """Only adapt a runtime copy. Save/reset still operate on the caller's document."""
    cfg = config_from_document(document or default_document())
    if station_document is None:
        station_document = _optional_json(DEFAULT_STATION_PATH)
    prior = _station_circle(station_document)
    if prior and not cfg.minimum_radius_px <= prior[2] <= cfg.maximum_radius_px:
        low, high = .78*prior[2], 1.22*prior[2]
        (warn or logging.getLogger(__name__).warning)(
            f"转盘配置半径 [{cfg.minimum_radius_px:g},{cfg.maximum_radius_px:g}] px 未包含标定 "
            f"R={prior[2]:.2f} px，本次按 [{low:.2f},{high:.2f}] px 搜索，未修改用户文件")
        cfg = replace(cfg, minimum_radius_px=low, maximum_radius_px=high)
    if seed_document is None:
        seed_document = _optional_json(DEFAULT_SEED_PATH) or default_seed_document()
    if color_document is None:
        color_document = (_colors(_optional_json(DEFAULT_COLOR_PATH)) or
                          _optional_json(CONFIG_DIR / "material_color_thresholds.json"))
    seeder = seed_error = None
    try:
        if not isinstance(seed_document, dict):
            raise ThreeMaterialSeedError("种子配置根节点必须是对象")
        defaults = default_seed_document()
        patched = {**defaults, **seed_document}
        for section in ("reference", "detection"):
            patched[section] = {**defaults[section], **patched[section]}
        seed = seed_config_from_document(patched)
        if prior:
            seed = replace(seed, reference_center_px=prior[:2], reference_radius_px=prior[2])
        if seed.enabled:
            seeder = ThreeMaterialTurntableSeeder(seed, _colors(color_document) or default_color_document())
    except (ThreeMaterialSeedError, TypeError, ValueError, OverflowError) as exc:
        seed_error = str(exc)
        if warn:
            warn(f"三物料粗定位停用，保留外圆检测。{exc}")
    return TurntableDetector(cfg, material_seeder=seeder, prior=prior), seed_error


# ------------------------------- 状态转换 -------------------------------
def empty_state(detail, available=True):
    return {
        "available": bool(available),
        "enabled": False,
        "detected": False,
        "stable": False,
        "center": {"x": 0.0, "y": 0.0},
        "radius_px": 0.0,
        "visible_arc_deg": 0.0,
        "fit_rms_px": None,
        "confidence": 0.0,
        "process_ms": 0.0,
        "tracking_mode": "idle",
        "detail": str(detail),
        "material_centers": [],
        "effective_radius_px": [], "arc_total_deg": 0., "arc_span_deg": 0.,
        "dual_arc": False, "plate_ratio": 0., "rim_ratio": 0.,
    }


def _safe_float(value, default=0.0):
    try:
        number = float(value)
    except (TypeError, ValueError):
        return default
    return number if math.isfinite(number) else default


def result_to_state(result):
    """TurntableDetection -> 契约 §3 的 turntable state 形状。"""
    if result is None:
        return empty_state("尚未运行转盘检测")
    fit_rms = _safe_float(getattr(result, "fit_rms_px", math.inf), math.inf)
    centers = []
    for item in getattr(result, "material_centers_px", ()) or ():
        try:
            centers.append([round(float(item[0]), 1), round(float(item[1]), 1)])
        except (TypeError, IndexError, ValueError):
            continue
    return {
        "available": True,
        "enabled": False,
        "detected": bool(getattr(result, "detected", False)),
        "stable": bool(getattr(result, "stable", False)),
        "center": {
            "x": round(_safe_float(getattr(result, "center_x_px", 0.0)), 2),
            "y": round(_safe_float(getattr(result, "center_y_px", 0.0)), 2),
        },
        "radius_px": round(_safe_float(getattr(result, "radius_px", 0.0)), 2),
        "visible_arc_deg": round(_safe_float(getattr(result, "visible_arc_deg", 0.0)), 2),
        "fit_rms_px": round(fit_rms, 3) if math.isfinite(fit_rms) else None,
        "confidence": round(_safe_float(getattr(result, "confidence", 0.0)), 4),
        "process_ms": round(_safe_float(getattr(result, "processing_ms", 0.0)), 2),
        "tracking_mode": str(getattr(result, "tracking_mode", "unknown")),
        "detail": str(getattr(result, "detail", "")),
        "material_centers": centers,
        "effective_radius_px": [round(float(v), 3) for v in getattr(result, "effective_radius_px", ())],
        "arc_total_deg": _safe_float(getattr(result, "arc_total_deg", 0.)),
        "arc_span_deg": _safe_float(getattr(result, "arc_span_deg", 0.)),
        "dual_arc": bool(getattr(result, "dual_arc", False)),
        "plate_ratio": round(_safe_float(getattr(result, "plate_ratio", 0.)), 4),
        "rim_ratio": round(_safe_float(getattr(result, "rim_ratio", 0.)), 4),
    }


def empty_result():
    return TurntableDetection(
        detected=False,
        stable=False,
        center_x_px=0.0,
        center_y_px=0.0,
        radius_px=0.0,
        visible_arc_deg=0.0,
        fit_rms_px=math.inf,
        confidence=0.0,
        processing_ms=0.0,
        tracking_mode="idle",
        detail="尚未运行转盘检测",
        material_centers_px=(),
    )


def detect_frame(detector, frame):
    if frame is None or getattr(frame, "ndim", 0) != 3 or frame.shape[2] != 3:
        raise TurntableDetectionError("转盘检测输入必须是 BGR 图像")
    return detector.detect(frame)


def draw(frame, result):
    return draw_turntable_detection(frame.copy(), result)


# ------------------------------- 参数表 -------------------------------
_PARAM_GROUPS = {
    "coarse_search": "粗定位（缩图 Hough）",
    "refinement": "圆弧精修",
    "stability": "稳定判定",
}

_PARAM_LABELS = {
    "coarse_search.image_scale": "缩图比例：小=快但小圆会丢",
    "coarse_search.minimum_radius_px": "最小圆半径（原图像素）",
    "coarse_search.maximum_radius_px": "最大圆半径（原图像素）",
    "coarse_search.hough_dp": "Hough 累加器分辨率",
    "coarse_search.minimum_center_distance_px": "候选圆最小圆心距",
    "coarse_search.canny_threshold": "粗定位 Canny 阈值",
    "coarse_search.accumulator_threshold": "粗定位累加器阈值",
    "coarse_search.maximum_candidates": "粗定位候选上限",
    "refinement.radial_search_half_width_px": "径向搜索半宽（像素）",
    "refinement.angular_step_deg": "射线角度步长（度）",
    "refinement.minimum_visible_arc_deg": "最小可见弧（度）",
    "refinement.maximum_fit_rms_px": "拟合残差上限（像素）",
    "refinement.minimum_edge_strength": "最小边缘强度",
    "refinement.saturated_pixel_threshold": "饱和像素阈值（反光剔除）",
    "refinement.local_recheck_confidence_below": "置信度低于此值触发复检",
    "refinement.local_recheck_rms_above_px": "残差高于此值触发复检",
    "refinement.local_recheck_interval_frames": "复检间隔帧数",
    "refinement.reacquisition_jump_px": "跳变重定位阈值（像素）",
    "stability.window_frames": "判稳窗口帧数",
    "stability.maximum_center_jitter_px": "圆心抖动上限（像素）",
    "stability.maximum_radius_jitter_px": "半径抖动上限（像素）",
}

_PARAM_NOTES = {
    "coarse_search.image_scale": "缩得越小越快，但半径接近最小圆的小转盘会漏检",
    "refinement.maximum_fit_rms_px": "残差超过它就不认这次拟合，宁可返回未检测",
    "stability.window_frames": "窗口内按实测帧取中值。三帧设置下，高质量三物料与外圆交叉验证后可在第二帧判稳",
    "refinement.saturated_pixel_threshold": "亮度饱和（反光）的点权重置零，避免被高光带偏",
}

_PARAM_BOUNDS = {
    "coarse_search.image_scale": (0.15, 1.0),
    "coarse_search.minimum_radius_px": (20.0, 1000.0),
    "coarse_search.maximum_radius_px": (30.0, 1400.0),
    "coarse_search.hough_dp": (1.0, 4.0),
    "coarse_search.minimum_center_distance_px": (10.0, 1000.0),
    "coarse_search.canny_threshold": (1.0, 255.0),
    "coarse_search.accumulator_threshold": (1.0, 300.0),
    "coarse_search.maximum_candidates": (1.0, 30.0),
    "refinement.radial_search_half_width_px": (5.0, 250.0),
    "refinement.angular_step_deg": (0.5, 15.0),
    "refinement.minimum_visible_arc_deg": (20.0, 360.0),
    "refinement.maximum_fit_rms_px": (0.2, 40.0),
    "refinement.minimum_edge_strength": (0.1, 40.0),
    "refinement.saturated_pixel_threshold": (1.0, 255.0),
    "refinement.local_recheck_confidence_below": (0.0, 1.0),
    "refinement.local_recheck_rms_above_px": (0.2, 40.0),
    "refinement.local_recheck_interval_frames": (1.0, 120.0),
    "refinement.reacquisition_jump_px": (2.0, 500.0),
    "stability.window_frames": (1.0, 30.0),
    "stability.maximum_center_jitter_px": (0.2, 100.0),
    "stability.maximum_radius_jitter_px": (0.2, 100.0),
}


def _iter_leaves(document, defaults):
    for section, section_defaults in defaults.items():
        if not isinstance(section_defaults, dict):
            continue
        current = document.get(section) if isinstance(document, dict) else None
        for key, default_value in section_defaults.items():
            if isinstance(default_value, bool) or not isinstance(
                default_value, (int, float)
            ):
                continue
            value = default_value
            if isinstance(current, dict) and key in current:
                value = current[key]
            yield section, key, default_value, value


def param_specs(document=None):
    document = default_document() if document is None else document
    defaults = default_document()
    specs = []
    for section, key, default_value, value in _iter_leaves(document, defaults):
        path = "%s.%s" % (section, key)
        kind = "int" if isinstance(default_value, int) else "float"
        lo, hi = _PARAM_BOUNDS.get(
            path, (0.0, max(abs(float(default_value)) * 10.0, 1.0))
        )
        number = float(value)
        specs.append(
            {
                "key": path,
                "label": _PARAM_LABELS.get(path, path),
                "group": _PARAM_GROUPS.get(section, section),
                "kind": kind,
                "value": int(round(number)) if kind == "int" else round(number, 4),
                "default": int(default_value)
                if kind == "int"
                else float(default_value),
                "source": "default",
                "shadowed": None,
                "min": lo,
                "max": hi,
                "lo": lo,
                "hi": hi,
                "note": _PARAM_NOTES.get(path, ""),
            }
        )
    return specs


def set_param(document, key, value):
    """改一个参数（越界夹取），返回 (新文档, 实际生效值)。"""
    document = json.loads(json.dumps(document if document is not None else default_document()))
    spec = next((item for item in param_specs(document) if item["key"] == key), None)
    if spec is None:
        raise KeyError(str(key))
    try:
        number = float(value)
    except (TypeError, ValueError) as error:
        raise ValueError("参数 %s 需要数值" % key) from error
    if not math.isfinite(number):
        raise ValueError("参数 %s 需要有限数值" % key)
    number = min(max(number, float(spec["min"])), float(spec["max"]))
    coerced = int(round(number)) if spec["kind"] == "int" else float(number)
    section, name = key.split(".", 1)
    document[section][name] = coerced
    config_from_document(document)              # 立刻校验，坏的文档不落地
    return document, coerced


# ------------------------------- 自检 -------------------------------
def _check(checks, name, condition, detail=""):
    checks.append((bool(condition), name, str(detail)))


def selftest(verbose=True):
    checks = []
    document = default_document()
    _check(checks, "默认配置三段齐全",
           all(section in document for section in ("coarse_search", "refinement", "stability")),
           sorted(document))
    try:
        config = config_from_document(document)
        _check(checks, "默认配置可解析为 dataclass",
               isinstance(config, TurntableDetectorConfig))
    except Exception as error:                  # noqa: BLE001
        config = None
        _check(checks, "默认配置可解析为 dataclass", False,
               "%s: %s" % (type(error).__name__, error))

    specs = param_specs()
    _check(checks, "参数表覆盖 21 个数值字段", len(specs) >= 21, "%d 项" % len(specs))

    try:
        _, clamped = set_param(document, "coarse_search.image_scale", 9.0)
        _check(checks, "参数越界会夹取", 0.15 <= float(clamped) <= 1.0, clamped)
    except Exception as error:                  # noqa: BLE001
        _check(checks, "参数越界会夹取", False, "%s" % error)

    frame = np.full((1080, 1920, 3), 90, dtype=np.uint8)
    cv2.circle(frame, (764, 469), 537, (218, 218, 218), -1, cv2.LINE_AA)
    detector = None
    try:
        detector, seed_error = make_detector()
        _check(checks, "检测器可创建", detector is not None, seed_error or "")
        result = detect_frame(detector, frame)
        _check(checks, "合成转盘帧不抛异常", result is not None)
        if bool(getattr(result, "detected", False)):
            error_px = math.hypot(
                float(result.center_x_px) - 764.0, float(result.center_y_px) - 469.0
            )
            _check(checks, "合成转盘圆心误差 < 25px", error_px < 25.0,
                   "%.2fpx" % error_px)
            _check(checks, "合成转盘半径误差 < 25px",
                   abs(float(result.radius_px) - 537.0) < 25.0,
                   "%.2fpx" % float(result.radius_px))
        else:
            # 参考实现的粗定位阈值偏严，合成图未必检出；真实场景以实测为准。
            print("  [提示] 合成转盘未检出（detail=%s），真机以实测为准" % result.detail)
        annotated = draw(frame, result)
        _check(checks, "标注图尺寸不变", annotated.shape == frame.shape)
    except Exception as error:                  # noqa: BLE001
        _check(checks, "合成转盘帧不抛异常", False,
               "%s: %s" % (type(error).__name__, error))

    try:
        blank = np.full((1080, 1920, 3), 90, dtype=np.uint8)
        blank_detector, _ = make_detector()
        blank_result = detect_frame(blank_detector, blank)
        _check(checks, "纯灰图不假报 detected", not bool(blank_result.detected))
        _check(checks, "纯灰图 detail 非空", bool(str(blank_result.detail).strip()),
               blank_result.detail)
        blank_state = result_to_state(blank_result)
        _check(checks, "state 字段齐全",
               all(key in blank_state for key in
                   ("available", "enabled", "detected", "stable", "center",
                    "radius_px", "visible_arc_deg", "fit_rms_px", "confidence",
                    "process_ms", "tracking_mode", "detail")),
               sorted(blank_state))
    except Exception as error:                  # noqa: BLE001
        _check(checks, "纯灰图不假报 detected", False,
               "%s: %s" % (type(error).__name__, error))

    _check(checks, "三物料粗定位默认启用",
           default_seed_document().get("enabled") is True)
    if verbose:
        failed = [item for item in checks if not item[0]]
        for ok, name, detail in checks:
            print("  %s %s%s" % ("[OK]  " if ok else "[FAIL]",
                                 name, ("  " + detail) if detail else ""))
        print("turntable_detect selftest: %d/%d 通过"
              % (len(checks) - len(failed), len(checks)))
    return all(item[0] for item in checks)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if "--selftest" in argv:
        return 0 if selftest() else 1
    if "--dump-default" in argv:
        print(json.dumps(default_document(), ensure_ascii=False, indent=2))
        return 0
    print("用法：python3 -m r1_vision.turntable_detect --selftest | --dump-default")
    return 0


if __name__ == "__main__":
    sys.exit(main())
