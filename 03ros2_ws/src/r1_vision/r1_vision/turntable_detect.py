"""多分辨率原生像素 转盘。标定与三物料仅用于提议，所有输出均由当帧原图外圆确认。"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, replace
import math
from statistics import median
from functools import lru_cache
import time

import cv2
import numpy as np

# HoughCircles cannot be preempted by the Python deadline. Bound the
# thumbnail edge population before every vote, including the raw fallback.
_MAX_HOUGH_EDGES = 12000
_DENSE_HOUGH_EDGES = 18000
_SEARCH_BUDGET_S = 0.200
_RIM_BAND_PX = 26.0


@lru_cache(maxsize=1)
def prepare():
    """Initialize OpenCV and the radial solver once, before accepting work.

    No camera sample, detection result or tracker state is cached here.
    The only cached value is startup time. All live votes remain independent.
    """
    started = time.perf_counter()
    from .radial import rays, circle

    test = np.full((360, 640, 3), 187, np.uint8)
    cv2.circle(test, (320, 180), 154, (224, 224, 224), -1, cv2.LINE_AA)
    _floor(test)
    gray = cv2.cvtColor(cv2.resize(test, (320, 180), interpolation=cv2.INTER_LINEAR), cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (5, 5), 1.0)
    cv2.Canny(gray, 17, 34)
    cv2.HoughCircles(gray, cv2.HOUGH_GRADIENT, 1.2, 5, param1=34, param2=21, minRadius=70, maxRadius=114)
    circle(rays(180) * 154.0)
    return (time.perf_counter() - started) * 1000.0


class TurntableDetectionError(ValueError):
    """检测配置或输入图像不满足转盘识别要求。"""


from .optics_undistort import current
from .color_lab import white_gains


def _wb_lut(frame):
    gains = white_gains(frame)
    if np.max(np.abs(gains - 1.0)) < 0.005:
        return None
    return (
        np.clip(np.arange(256)[:, None] * gains + 0.5, 0, 255)
        .astype(np.uint8)
        .reshape(1, 256, 3)
    )


def _sat(image, wb_lut=None):
    if wb_lut is not None:
        image = cv2.LUT(image, wb_lut)
    b, g, r = cv2.split(image)
    hi = cv2.max(cv2.max(b, g), r)
    lo = cv2.min(cv2.min(b, g), r)
    return cv2.divide(hi - lo, np.maximum(hi, 1), scale=255)


def _floor(frame, wb_lut=None):
    # Sparse frame-relative metering, insensitive to a few blown highlights.
    view = frame[:: max(1, frame.shape[0] // 52), :: max(1, frame.shape[1] // 84)]
    grey = cv2.cvtColor(view, cv2.COLOR_BGR2GRAY)
    neutral = grey[_sat(view, _wb_lut(frame) if wb_lut is None else wb_lut) < 77]
    white = np.percentile(neutral if neutral.size > 190 else grey, 82)
    return max(12.0, float(white) * 0.64)


@dataclass(frozen=True)
class TurntableDetectorConfig:
    image_scale: float = 0.25
    minimum_radius_px: float = 420.0
    maximum_radius_px: float = 680.0
    hough_dp: float = 1.2
    minimum_center_distance_px: float = 160.0
    canny_threshold: float = 24.0
    accumulator_threshold: float = 26.0
    maximum_candidates: int = 8
    radial_search_half_width_px: float = 65.0
    angular_step_deg: float = 2.0
    minimum_visible_arc_deg: float = 75.0
    maximum_fit_rms_px: float = 4.0
    minimum_edge_strength: float = 2.0
    saturated_pixel_threshold: int = 90
    reacquisition_jump_px: float = 30.0
    window_frames: int = 3
    maximum_center_jitter_px: float = 12.0
    maximum_radius_jitter_px: float = 8.0

    def native(self, k):
        keys = (
            "minimum_radius_px",
            "maximum_radius_px",
            "minimum_center_distance_px",
            "radial_search_half_width_px",
            "reacquisition_jump_px",
            "maximum_center_jitter_px",
            "maximum_radius_jitter_px",
        )
        return replace(
            self,
            **{key: getattr(self, key) * k for key in keys},
            image_scale=min(1.0, self.image_scale / k),
        )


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
    arc_total_deg: float = 0.0
    arc_span_deg: float = 0.0
    dual_arc: bool = False
    plate_ratio: float = 0.0
    rim_ratio: float = 0.0
    multi_arc: bool = False


@dataclass(frozen=True)
class DebugCircleCandidate:
    """一个 Hough 粗圆及其精修结果，只供调参界面显示。"""

    seed: tuple[float, float, float]
    fit: CircleFit
    sample_points: np.ndarray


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
    arc_total_deg: float = 0.0
    arc_span_deg: float = 0.0
    dual_arc: bool = False
    plate_ratio: float = 0.0
    rim_ratio: float = 0.0


def _fit_circle(points: np.ndarray, weights=None) -> np.ndarray:
    """使用线性最小二乘拟合圆心和半径。"""

    points = np.asarray(points, dtype=np.float64)
    if points.shape[0] < 3:
        raise TurntableDetectionError("圆拟合点不足")
    design = np.column_stack((2.0 * points[:, 0], 2.0 * points[:, 1], np.ones(len(points))))
    target = np.sum(points * points, axis=1)
    if weights is not None:
        scale = np.sqrt(np.asarray(weights, dtype=np.float64))
        design = design * scale[:, None]
        target = target * scale
    center_x, center_y, constant = np.linalg.lstsq(design, target, rcond=None)[0]
    radius_squared = constant + center_x**2 + center_y**2
    if radius_squared <= 0.0:
        raise TurntableDetectionError("圆拟合半径无效")
    return np.asarray(
        (center_x, center_y, math.sqrt(radius_squared)),
        dtype=np.float64,
    )


def _arc_stats(angles, step=2.0):
    """Split in angle space before rounding. A glare gap may straddle 0°."""
    a = np.sort(np.degrees(angles) % 360.0)
    if not a.size:
        return (0.0, 0.0, 0.0), (0.0, 0.0, 0)
    gaps = np.diff(a, append=a[0] + 360.0)
    cuts = np.flatnonzero(gaps > max(7.0, 1.5 * step))
    if not cuts.size:
        return (360.0, 360.0, 360.0), (360.0, 360.0, 1)
    starts = a[cuts] + gaps[cuts] - step * 0.5
    ends = np.append(a[cuts[1:]], a[cuts[0]] + 360.0) + step * 0.5
    lengths = ends - starts

    def coverage(minimum):
        selected = lengths >= minimum
        start, length = starts[selected], lengths[selected]
        if not start.size:
            return 0.0, 0.0, 0
        gap = np.diff(start, append=start[0] + 360.0) - length
        return float(length.sum()), float(360.0 - gap.max()), len(start)

    # Keep the original 35° accounting independent of the fragmented-rim gate.
    total, span, _ = coverage(35.0)
    return (float(lengths.max()), total, span), coverage(20.0)


def _arc_coverage(angles, step=2.0):
    return _arc_stats(angles, step)[0]


def _longest_contiguous_arc_deg(angles: np.ndarray) -> float:
    return _arc_coverage(angles)[0]


@lru_cache(maxsize=16)
def _rays(step):
    theta = np.deg2rad(np.arange(0.0, 360.0, step, dtype=np.float32))[:, None]
    return np.cos(theta), np.sin(theta)


def _rim_contrast(frame, x, y, radius, threshold, step=2.0, rows=None, *, classify=False, wb_lut=None):
    """Check a step or a bevel on five neighbouring native-pixel profiles."""
    c, s = _rays(step)
    probes = np.array([-12, -10, -7, -5, -2, 0, 2, 4, 5, 7, 10, 13], np.float32)
    r = np.float32(radius) + probes
    tangent = np.arange(-6.0, 7.0, 3.0, dtype=np.float32)[:, None]
    xx = (np.float32(x) + c[:, None] * r - s[:, None] * tangent).reshape(len(c), -1)
    yy = (np.float32(y) + s[:, None] * r + c[:, None] * tangent).reshape(len(c), -1)
    h, w = frame.shape[:2]
    samples = cv2.remap(frame, xx, yy, cv2.INTER_LINEAR)
    # Retain the complete native ray grid. During peak selection only
    # surviving rows need colour conversion and patch statistics.
    if rows is not None:
        samples, xx, yy = samples[rows], xx[rows], yy[rows]
    valid = ((xx >= 0) & (xx < w - 1) & (yy >= 0) & (yy < h - 1)).all(axis=1)
    # The floor may be dark or saturated as close as 3 px beyond the rim.
    sat = _sat(samples, wb_lut).reshape(len(samples), -1, probes.size)
    valid &= (sat[:, :, :7] < threshold).all(axis=(1, 2))
    gray = cv2.cvtColor(samples, cv2.COLOR_BGR2GRAY).reshape(len(samples), -1, probes.size)
    profile = gray.mean(axis=1, dtype=np.float32)
    inner, outer = profile[:, :4].mean(axis=1), profile[:, -4:].mean(axis=1)
    usable = valid & (inner >= _floor(frame, wb_lut))
    # A 2-3 level step on a pale mat is useful when it repeats coherently.
    delta = inner - outer
    if not classify:
        return delta, usable
    valley = profile[:, 4:10].min(axis=1)
    depth = inner - valley
    recovery = profile[:, -2:].mean(axis=1) - valley
    # A black printed stroke recovers from near-black to white. The shallow
    # cast shadow of a white bevel can recover to *brighter* than the disc.
    ink = (valley < 0.58 * inner) & (recovery > 0.65 * depth)
    shadow = (depth >= 5.0) & (recovery >= 3.0) & (valley >= 0.58 * inner)
    return delta, usable, usable & ~ink & ((delta >= 1.75) | shadow)


def _rim_support(frame, x, y, radius, threshold, wb_lut=None):
    delta, usable, supported = _rim_contrast(
        frame, x, y, radius, threshold, classify=True, wb_lut=wb_lut
    )
    bright = np.count_nonzero(supported)
    reverse = np.count_nonzero(usable & ~supported & (delta <= -1.75))
    return (bright - 0.5 * reverse) / max(72, np.count_nonzero(usable))


def _consensus(points, model, config):
    """Three angularly separated samples propose circles when a wheel biases the first fit."""
    if (
        np.count_nonzero(np.abs(np.linalg.norm(points - model[:2], axis=1) - model[2]) < 4.0)
        >= len(points) * 0.45
    ):
        return model
    n = len(points)
    i = np.arange(n)
    a = points
    b, c = points[(i + n // 3) % n] - a, points[(i + 2 * n // 3) % n] - a
    det = 2.0 * (b[:, 0] * c[:, 1] - b[:, 1] * c[:, 0])
    ok = np.abs(det) > 1.0
    if not np.any(ok):
        return model
    b, c, det = b[ok], c[ok], det[ok]
    bb, cc = (b * b).sum(axis=1), (c * c).sum(axis=1)
    dx, dy = (bb * c[:, 1] - cc * b[:, 1]) / det, (cc * b[:, 0] - bb * c[:, 0]) / det
    radii = np.hypot(dx, dy)
    ok_r = (radii >= config.minimum_radius_px) & (radii <= config.maximum_radius_px)
    if not np.any(ok_r):
        return model
    centers = (a[ok] + np.column_stack((dx, dy)))[ok_r]
    radii = radii[ok_r]
    # Bounded native-pixel residual vote. Refit inliers below as usual.
    votes = np.zeros(len(centers), dtype=int)
    for j in range(0, len(centers), 64):
        cx, cy = centers[j : j + 64].T
        rr = radii[j : j + 64, None]
        sq = (points[:, 0] - cx[:, None]) ** 2 + (points[:, 1] - cy[:, None]) ** 2
        votes[j : j + 64] = (np.abs(sq - rr**2) <= 4.0 * rr).sum(axis=1)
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
    if keep.sum() * config.angular_step_deg >= 145.0:
        # Recompute after the final MAD iteration may have moved the model.
        nearby = np.abs(np.linalg.norm(points - model[:2], axis=1) - model[2]) <= min(
            10.0, 0.02 * model[2]
        )
        if np.count_nonzero(nearby & ~keep) * config.angular_step_deg >= 16.0:
            curve = points[nearby]
            center, axes, _ = cv2.fitEllipse(curve.astype(np.float32))
            if min(axes) > 0.0 and max(axes) <= 1.015 * min(axes):
                distances = np.linalg.norm(points - center, axis=1)
                r = np.mean(distances[nearby])
                extra = np.abs(distances - r) <= 4.5
                if (
                    np.count_nonzero(extra) > keep.sum()
                    and np.sqrt(np.mean((distances[extra] - r) ** 2)) <= 2.25
                ):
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

    def __init__(self, config=None, prior=None, *, optics=None):
        prepare()
        self.reference = config or TurntableDetectorConfig()
        self.prior_ref = prior
        self.prior = None
        self.optics = optics
        self.config = self.reference
        self.samples = deque(maxlen=self.config.window_frames)
        self.size = None
        self._wb_lut = None
        self.reset()

    def _bind(self, frame):
        size = frame.shape[1::-1]
        if size == self.size:
            return
        if size not in ((1920, 1080), (1280, 720)):
            raise ValueError("转盘要求原生 1080p 或 720p")
        self.reset()
        self.k = size[0] / 1920.0
        self.config = self.reference.native(self.k)
        self.lens = self.optics.for_size(size) if self.optics is not None else current(size)
        if self.prior_ref is not None:
            x, y, r = self.prior_ref
            self.prior = ((x + 0.5) * self.k - 0.5, (y + 0.5) * self.k - 0.5, r * self.k)
        self.size = size

    def _clear_track(self):
        self.seed = self._pending = self._retry_config = self._level_seed = None
        self._retry_mode = ""
        self.miss_streak = 0
        self.samples.clear()

    def reset(self):
        self._clear_track()
        self._last_reacquire_tracking_mode = "hough"
        self._deadline = math.inf
        self._dense_skips = 0

    def _wide_bounds(self):
        if self.prior:
            r = self.prior[2]
            return max(280.0 * self.k, 0.72 * r), min(720.0 * self.k, 1.28 * r)
        return 320.0 * self.k, 720.0 * self.k

    def _bounds(self, config):
        return config.minimum_radius_px, min(config.maximum_radius_px, 720.0 * self.k)

    @staticmethod
    def _small_gray(frame, scale):
        small = cv2.resize(frame, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        return cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)

    def _coarse_candidates(
        self, frame, *, gray=None, config=None, small=None, pad_top: int = 0
    ) -> tuple:
        """Hough only on thumbnails. Seeds and radial samples use native pixels."""
        cfg = config or self.config
        scale = cfg.image_scale
        if gray is None:
            scale = min(scale, 520.0 / max(frame.shape[:2]), 0.25 / self.k)
            if small is None:
                small = self._small_gray(frame, scale)
            gray = cv2.GaussianBlur(small, (7, 7), 1.5)
        low, high = self._bounds(cfg)
        if low >= high or time.perf_counter() >= self._deadline:
            return ()
        canny = max(2, int(round(cfg.canny_threshold)))
        count = cv2.countNonZero(cv2.Canny(gray, canny // 2, canny))
        # Test the same pixels and thresholds that the uninterruptible vote
        # will use. Keep useful CLAHE edges even on a textured mat.
        dense = count > 22000
        for level in (30, 40, 50, 60):
            if count <= _MAX_HOUGH_EDGES:
                break
            if level <= canny or (dense and level < 60):
                continue
            canny = level
            count = cv2.countNonZero(cv2.Canny(gray, canny // 2, canny))
        # If heavy smoothing left too few points for one arc, recheck
        # the high threshold on a lighter blur before risking a dense vote.
        if dense and count < low * scale * math.radians(cfg.minimum_visible_arc_deg):
            if small is None:
                small = self._small_gray(frame, scale)
            gray = cv2.GaussianBlur(small, (5, 5), 1.0)
            count = cv2.countNonZero(cv2.Canny(gray, canny // 2, canny))
        if count > _DENSE_HOUGH_EDGES:
            self._dense_skips += 1
            return ()
        if time.perf_counter() >= self._deadline:
            return ()
        vote_img = (
            cv2.copyMakeBorder(gray, pad_top, 0, 0, 0, cv2.BORDER_REPLICATE)
            if pad_top > 0
            else gray
        )
        circles = cv2.HoughCircles(
            vote_img,
            cv2.HOUGH_GRADIENT,
            dp=cfg.hough_dp,
            minDist=cfg.minimum_center_distance_px * scale,
            param1=canny,
            param2=cfg.accumulator_threshold,
            minRadius=int(math.floor(low * scale)),
            maxRadius=int(math.ceil(high * scale)),
        )
        if circles is None:
            return ()
        height, width = frame.shape[:2]
        seeds = []
        for x, y, r in circles[0]:
            seed = (float(x / scale), float((y - pad_top) / scale), float(r / scale))
            if not low <= seed[2] <= high:
                continue
            y_min = -0.55 * seed[2] if pad_top > 0 else 0.0
            if 0.0 <= seed[0] < width and y_min <= seed[1] < height:
                seeds.append(seed)
                if len(seeds) >= cfg.maximum_candidates:
                    break
        return tuple(seeds)

    @staticmethod
    def _verify_plate(frame, fit, cfg, mode, *, floor=None, wb_lut=None):
        """Extra evidence required both at fallback acquisition and on its local track."""
        if not fit.detected:
            return fit
        x, y, r = fit.center_x_px, fit.center_y_px, fit.radius_px
        h, w = frame.shape[:2]
        if (
            not (0 <= x < w and -0.55 * r <= y < h)
            or (y < 0 and fit.visible_arc_deg < 95.0)
            or (min(x, w - x) < 0.16 * w and fit.visible_arc_deg < 145.0)
        ):
            return replace(fit, detected=False, detail="边沿短弧")
        if (
            (fit.visible_arc_deg < cfg.minimum_visible_arc_deg and not (fit.dual_arc or fit.multi_arc))
            or fit.fit_rms_px > 4.0
            or fit.confidence < 0.70
        ):
            return replace(fit, detected=False, detail="弧长/残差/置信度不足")
        # About 2k evenly spaced, visible pixels. Black slots and coloured
        # workpieces may obscure part of the white surface. Ignore cropped area.
        step = max(1, round(r / 30))
        top, left = max(0, int(y - r)), max(0, int(x - r))
        crop = frame[top : int(y + r) + 1 : step, left : int(x + r) + 1 : step]
        yy, xx = np.ogrid[: crop.shape[0], : crop.shape[1]]
        visible = (left + xx * step - x) ** 2 + (top + yy * step - y) ** 2 <= (0.90 * r) ** 2
        wb = _wb_lut(frame) if wb_lut is None else wb_lut
        if floor is None:
            floor = _floor(frame, wb)
        white = visible & (_sat(crop, wb) <= 70) & (np.max(crop, axis=2) >= floor)
        ratio = np.count_nonzero(white) / max(1, np.count_nonzero(visible))
        # rim_ratio has already been measured independently across the
        # fitted circle, including both steps and recovered shadow valleys.
        if ratio < (0.65 if fit.multi_arc else 0.58):
            return replace(fit, detected=False, detail=f"亮色盘面仅{ratio:.0%}")
        return replace(
            fit, retry_config=cfg if mode else None, retry_mode=mode, plate_ratio=float(ratio)
        )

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
        scale = min(0.25 / self.k, 520.0 / max(frame.shape[:2]))
        if small is None:
            small = self._small_gray(frame, scale)
        enhanced = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(6, 4)).apply(small)
        enhanced = cv2.GaussianBlur(enhanced, (5, 5), 1.0)
        # JPEG blocks and floor texture can overwhelm only the weak-edge
        # setting. Test the same thumbnail with Hough's higher thresholds
        # before suppressing either CLAHE pass. Leave the raw pass independent.
        density = cv2.countNonZero(cv2.Canny(enhanced, 7.0, 15.0)) / enhanced.size
        noisy = False
        canny, votes = 15.0, 22.0
        if density > 0.12:
            edges = cv2.Canny(enhanced, 15.0, 30.0)
            density_high = cv2.countNonZero(edges) / enhanced.size
            if density_high > 0.14:
                # Canny uses the L1 Sobel magnitude. Only suppress both
                # CLAHE scales if even the strong seeds alone overflow at
                # 60, or none can start hysteresis at the selected 40.
                dx = cv2.Sobel(enhanced, cv2.CV_16S, 1, 0, borderType=cv2.BORDER_REPLICATE)
                dy = cv2.Sobel(enhanced, cv2.CV_16S, 0, 1, borderType=cv2.BORDER_REPLICATE)
                peaks = (np.abs(dx) + np.abs(dy))[edges != 0]
                noisy = np.count_nonzero(peaks > 60) > _DENSE_HOUGH_EDGES or not np.any(peaks > 40)
            canny = 40.0 if density_high > 0.06 else 30.0
            votes = 26.0
        elif density > 0.04:
            # Reduce isolated JPEG blocks without raising the weak-rim threshold.
            enhanced = cv2.GaussianBlur(enhanced, (5, 5), 1.0)

        retry = replace(
            cfg,
            image_scale=scale,
            maximum_candidates=5,
            canny_threshold=canny,
            accumulator_threshold=votes,
            radial_search_half_width_px=min(53.0, cfg.radial_search_half_width_px),
            minimum_visible_arc_deg=max(75.0, cfg.minimum_visible_arc_deg),
            maximum_fit_rms_px=min(4.0, cfg.maximum_fit_rms_px),
        )
        lo, hi = self._wide_bounds()
        wide = replace(retry, minimum_radius_px=lo, maximum_radius_px=hi)
        for mode, search, image in (
            ("CLAHE", retry, enhanced),
            ("宽半径原图", wide, None),
            ("宽半径CLAHE", wide, enhanced),
        ):
            if time.perf_counter() >= self._deadline:
                trail.append(mode + "=帧预算用尽")
                continue
            if search.minimum_radius_px >= search.maximum_radius_px:
                trail.append(mode + "=图像过小")
                continue
            if image is enhanced and noisy:
                trail.append(mode + "=边缘过密")
                continue
            if image is None:
                image = cv2.GaussianBlur(small, (7, 7), 1.5)
                search = replace(search, canny_threshold=24.0, accumulator_threshold=26.0)
                if self._deadline - time.perf_counter() < 0.090:
                    # Reserve time for an enhanced vote after a slow primary.
                    image = cv2.resize(image, None, fx=0.75, fy=0.75, interpolation=cv2.INTER_AREA)
                    search = replace(search, image_scale=scale * 0.75, accumulator_threshold=22.0)
            elif density <= 0.12:
                # On smooth, very faint rims, keep bright fixtures outside
                # the radial window. The raw and textured passes use up to 53.
                search = replace(
                    search, radial_search_half_width_px=min(42.0, search.radial_search_half_width_px)
                )
            short = self._deadline - time.perf_counter() < 0.070
            if mode == "宽半径CLAHE" and (not self.prior or short):
                # Last, broadest vote. Reduce the accumulator only, retaining
                # the same 320–720 native pixel bounds and radial verification.
                factor = 0.50 if short else 0.75
                image = cv2.resize(image, None, fx=factor, fy=factor, interpolation=cv2.INTER_AREA)
                search = replace(
                    search,
                    image_scale=scale * factor,
                    accumulator_threshold=18.0 if short else search.accumulator_threshold,
                )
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
                if (
                    not fit.detected
                    and fit.detail == "可见外圆弧不足"
                    and time.perf_counter() < self._deadline
                    and 50.0 <= fit.visible_arc_deg < search.minimum_visible_arc_deg
                    and 0.0 <= fit.fit_rms_px <= 3.0
                    and search.minimum_radius_px <= fit.radius_px <= search.maximum_radius_px
                    and 0.0 <= fit.center_x_px < frame.shape[1]
                    and -0.55 * fit.radius_px <= fit.center_y_px < frame.shape[0]
                    and math.hypot(fit.center_x_px - seed[0], fit.center_y_px - seed[1]) >= 4.0
                ):
                    seed = (fit.center_x_px, fit.center_y_px, fit.radius_px)
                    fit, points = self._refine_with_samples(frame, seed, search)
                fit = self._verify_plate(frame, fit, search, mode)
                fits.append(fit)
                if fit.detected:
                    if best is None or self._candidate_key(fit) > self._candidate_key(best.fit):
                        best = DebugCircleCandidate(seed, fit, points)
                    if (fit.confidence >= 0.82 and fit.visible_arc_deg >= 125.0) or (
                        fit.confidence >= 0.74 and fit.visible_arc_deg >= 130.0 and fit.fit_rms_px <= 2.2
                    ):
                        break
            if best is not None:
                return best, self._retry_detail(best.fit)
            attempts.extend(fits)
            trail.append(mode + "=" + reason(fits))
        fitted = [p for p in attempts if p.radius_px > 0.0]
        if fitted:
            p = max(fitted, key=self._candidate_key)
            trail.append(
                f"最优({p.center_x_px:.1f},{p.center_y_px:.1f}) R={p.radius_px:.1f} "
                f"arc={p.visible_arc_deg:.0f}° rms={p.fit_rms_px:.2f} conf={p.confidence:.2f}"
            )
        else:
            trail.append("无有效拟合")
        if self._dense_skips:
            trail.insert(0, f"跳过密集边缘投票{self._dense_skips}次")
        return None, "；".join(trail)

    def _retry_detail(self, fit):
        cfg = self.config
        mode = "宽半径" if fit.retry_mode.startswith("宽") else "CLAHE"
        return (
            f"{mode}兜底命中(R={fit.radius_px:.1f} px, "
            f"配置[{cfg.minimum_radius_px:g},{cfg.maximum_radius_px:g}]) [{fit.retry_mode}]"
        )

    def _sample_boundary_points(self, frame, seed, config=None):
        """沿180条径向射线批量提取最可能属于外圆的边缘点。"""

        config = self.config if config is None else config
        height, width = frame.shape[:2]
        c, s = _rays(config.angular_step_deg)
        half = config.radial_search_half_width_px
        # Sample a halo for the two white-surface tests without extending
        # the search interval. Never let a stronger printed slot win argmax.
        pad = 13
        offsets = np.arange(-half - pad, half + pad + 1.0, 1.0, dtype=np.float32)

        def band(a, shift=0):
            return a[:, pad + shift : len(offsets) - pad + shift]

        radii = np.float32(seed[2]) + offsets
        xx = np.float32(seed[0]) + c * radii
        yy = np.float32(seed[1]) + s * radii
        valid = (xx >= 0.0) & (xx < width - 1.0) & (yy >= 0.0) & (yy < height - 1.0)
        colors = cv2.remap(frame, xx, yy, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        # Mask native saturation from -10 through +2 only. Blurring first
        # would smear blue tape back onto an otherwise neutral edge.
        sat = _sat(colors, self._wb_lut)
        sat = cv2.dilate(sat, np.ones((1, 13), np.uint8), anchor=(10, 0))
        usable = band(valid, -12) & band(valid, 2) & (band(sat) < config.saturated_pixel_threshold)
        colors = cv2.GaussianBlur(colors, (5, 1), 1.0)
        diff = cv2.absdiff(colors[:, 2:], colors[:, :-2])
        b, g, r = cv2.split(diff.astype(np.float32))
        gradient = cv2.sqrt(b * b + g * g + r * r)
        strengths = gradient[:, pad - 1 : 1 - pad]
        # Rejecting a peak must also reject its blurred shoulders.
        usable &= strengths >= cv2.dilate(gradient, np.ones((1, 3), np.uint8))[:, pad - 1 : 1 - pad]
        # A wider fallback may need displaced samples. Prefer the central
        # band unless expanding a station or material prior on purpose.
        sigma = half * 0.46
        if half <= 65.0:
            sigma = min(sigma, 0.65 * _RIM_BAND_PX)
        # Cap a high-contrast table edge before weighting by distance.
        scores = np.minimum(strengths, 20.0) * np.exp(-0.5 * (offsets[pad:-pad] / sigma) ** 2)
        gray = cv2.cvtColor(colors, cv2.COLOR_BGR2GRAY)
        smooth = cv2.blur(gray, (7, 1)).astype(np.float32)
        inner, outer = band(smooth, -9), band(smooth, 9)
        # Use the outward falling edge for both the step and the shadow.
        # The far side of a shadow can be white, including brighter cloth.
        drop = inner - outer
        trough = inner - band(cv2.erode(gray, np.ones((1, 7), np.uint8), anchor=(0, 0)))
        far = band(cv2.blur(gray, (5, 1)), 11).astype(np.float32)
        falling = band(gray, -1).astype(np.float32) - band(gray, 1)
        ink = (trough > 0.42 * inner) & (inner - far < 0.35 * trough)
        shadow = (trough >= 6.0) & (falling >= 2.0) & (trough <= 0.42 * inner)
        usable &= (inner >= _floor(frame, self._wb_lut)) & (falling > 0.0) & ~ink & ((drop > 0.0) | shadow)
        scores *= np.clip(1.0 + (band(smooth, -4) - band(smooth, 4)) * 0.055, 0.55, 1.45)
        scores[~usable] = -np.inf
        peaks = scores.argmax(axis=1)
        rows = np.arange(len(c))
        weights = strengths[rows, peaks]
        keep = (
            (band(valid).sum(axis=1) >= 10)
            & np.isfinite(scores[rows, peaks])
            & (weights >= config.minimum_edge_strength)
        )
        if np.count_nonzero(keep) < 20:
            raise TurntableDetectionError("有效圆弧点不足")
        # A single noise spike must not bridge a gap or let a bright rod
        # displace a one-sided fit. Check the actual selected radius per ray.
        # The final support test always checks all directions independently.
        k = peaks + pad
        rows = rows[keep]
        _, _, supported = _rim_contrast(
            frame,
            float(seed[0]),
            float(seed[1]),
            radii[k, None, None],
            config.saturated_pixel_threshold,
            config.angular_step_deg,
            rows=rows,
            classify=True,
            wb_lut=self._wb_lut,
        )
        k = k[rows]
        # A cropped rim may lack the full tangent patch. Require both
        # native ±2 samples, the white-side tests above and a local step.
        cropped = (
            (xx[rows, k] < 16.0)
            | (xx[rows, k] >= width - 16.0)
            | (yy[rows, k] < 16.0)
            | (yy[rows, k] >= height - 16.0)
        )
        local_step = gray[rows, k - 2].astype(np.int16) - gray[rows, k + 2]
        keep = supported | (cropped & (local_step >= 4))
        ij = (rows[keep], k[keep])
        return (
            np.column_stack((xx[ij], yy[ij])).astype(np.float64),
            np.minimum(weights[rows[keep]], 20.0).astype(np.float64),
        )

    def _refine_with_samples(self, frame, seed, config=None):
        """执行精修并同时返回调试界面可绘制的径向边缘点。"""

        config = self.config if config is None else config
        points = np.empty((0, 2), dtype=np.float64)
        try:
            points, strengths = self._sample_boundary_points(frame, seed, config)
            model, coverage, rms, edge_strength = _robust_circle(points, strengths, config)
        except (
            TurntableDetectionError,
            cv2.error,
            np.linalg.LinAlgError,
        ) as error:
            return CircleFit(False, detail=str(error)), points

        center_x, center_y, radius = (float(value) for value in model)
        (visible_arc, total, span), fragments = coverage
        if not config.minimum_radius_px <= radius <= min(config.maximum_radius_px, 720.0 * self.k):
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
        if min(center_x, width - center_x) < 0.16 * width and visible_arc < 145.0:
            return CircleFit(
                False, center_x, center_y, radius, visible_arc, rms, detail="边沿短弧"
            ), points
        # A one-sided fit poorly constrains the radius. Resample once on
        # the fitted centre to recover the far rim, with no recursive retry.
        if (
            config.radial_search_half_width_px > 24.0
            and visible_arc >= 45.0
            and (span < 135.0 or total < 125.0 or visible_arc < 55.0)
            and rms <= 3.2
            and time.perf_counter() < self._deadline
        ):
            narrow = replace(config, radial_search_half_width_px=24.0)
            try:
                second, weights = self._sample_boundary_points(frame, model, narrow)
                refined, (arcs, pieces), error, strength = _robust_circle(second, weights, narrow)
                if (
                    (arcs[2] > span + 10.0 or arcs[0] > visible_arc + 10.0)
                    and arcs[1] >= max(total, 125.0)
                    and (
                        arcs[0] >= config.minimum_visible_arc_deg
                        or (arcs[0] >= 55.0 and arcs[2] >= 135.0 and arcs[1] > arcs[0])
                    )
                    # A tiny one-sided residual is a poor reference for
                    # a full, slightly foreshortened rim.
                    and error
                    <= min(
                        3.2, config.maximum_fit_rms_px, max(2.25 if arcs[1] >= 180.0 else 1.5, rms + 0.5)
                    )
                    and config.minimum_radius_px
                    <= refined[2]
                    <= min(config.maximum_radius_px, 720.0 * self.k)
                ):
                    center_x, center_y, radius = map(float, refined)
                    visible_arc, total, span = arcs
                    fragments = pieces
                    points, rms, edge_strength = second, error, strength
            except (TurntableDetectionError, cv2.error, np.linalg.LinAlgError):
                pass
        dual = (
            visible_arc >= 55.0
            and total >= 125.0
            and span >= 135.0
            and total > visible_arc
            and rms <= 3.2
        )
        multi_total, multi_span, seg_count = fragments
        multi = (
            not dual
            and 30.0 <= visible_arc < config.minimum_visible_arc_deg
            and seg_count >= 3
            and multi_total >= 130.0
            and multi_span >= 180.0
            and rms <= 2.5
        )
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
        support = _rim_support(
            frame, center_x, center_y, radius, config.saturated_pixel_threshold, self._wb_lut
        )
        if support < (0.45 if multi else 0.30):
            return CircleFit(
                False, center_x, center_y, radius, visible_arc, rms, detail="原图盘沿对比不足"
            ), points
        arc_score = min(1.0, (total if dual or multi else visible_arc) / 180.0)
        rms_score = max(
            0.0,
            1.0 - rms / (config.maximum_fit_rms_px * 1.5),
        )
        edge_score = min(1.0, edge_strength / 8.0)
        confidence = float(0.35 * arc_score + 0.50 * rms_score + 0.15 * edge_score)
        return CircleFit(
            True,
            center_x,
            center_y,
            radius,
            visible_arc,
            rms,
            confidence,
            "外圆鲁棒拟合成功",
            arc_total_deg=total,
            arc_span_deg=span,
            rim_ratio=float(support),
            dual_arc=dual and visible_arc < config.minimum_visible_arc_deg,
            multi_arc=multi,
        ), points

    def _refine(self, frame, seed, config=None) -> CircleFit:
        """对一个粗圆种子执行全分辨率圆弧采样和质量筛选。"""

        fit, _points = self._refine_with_samples(frame, seed, config)
        return self._verify_plate(frame, fit, config or self.config, "")

    @staticmethod
    def _candidate_key(candidate: CircleFit):
        """多个粗圆都通过时，优先高置信、长圆弧和低残差结果。"""

        return (
            candidate.confidence,
            candidate.visible_arc_deg,
            -candidate.fit_rms_px,
        )

    def _thumbnail_lock(self, frame, gain=1.0, *, floor=None):
        """Vote on a 320 px thumbnail. Validate both candidates at native size."""
        cfg = self.config
        scale = min((1.0 / 6.0) / self.k, 330.0 / max(frame.shape[:2]))
        if cfg.image_scale < scale or cfg.minimum_radius_px * scale < 28:
            return None
        tiny = cv2.resize(frame, None, fx=scale, fy=scale, interpolation=cv2.INTER_LINEAR)
        if gain != 1.0:
            tiny = cv2.convertScaleAbs(tiny, alpha=gain)
        small = cv2.cvtColor(tiny, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(small, (5, 5), 1.0)
        # Dark rims can produce adjacent inner and outer peaks. Suppress
        # duplicates only within four thumbnail pixels, then test two.
        vote = replace(
            cfg,
            image_scale=scale,
            minimum_center_distance_px=min(25.0 * self.k, cfg.minimum_center_distance_px),
            canny_threshold=34.0,
            accumulator_threshold=21.0,
        )
        seeds = self._coarse_candidates(frame, gray=gray, config=vote, small=small)
        # A vote is indivisible. Finish its bounded pair of native checks even
        # if Hough returned late. Never start another vote after the deadline.
        for seed in seeds[:2]:
            hit = self._check_proposal(frame, seed, "thumbnail", gain, floor=floor)
            if hit is not None:
                return hit
        return None

    def _check_proposal(self, frame, seed, mode, gain=1.0, *, floor=None):
        cfg = self.config
        success = False
        try:
            first = self._narrow(frame, cfg, proposal=seed, gain=gain, floor=floor)
            if not first.detected:
                return None
            refined = (first.center_x_px, first.center_y_px, first.radius_px)
            fit = self._narrow(frame, cfg, proposal=refined, gain=gain, floor=floor)
            if (
                not fit.detected
                or fit.arc_total_deg < 140.0
                or fit.confidence < 0.82
                or fit.fit_rms_px > min(2.5, cfg.maximum_fit_rms_px)
                or math.hypot(refined[0] - fit.center_x_px, refined[1] - fit.center_y_px) > 8.0
                or abs(refined[2] - fit.radius_px) > 6.0
            ):
                return None
            checked = self._verify_plate(frame, fit, cfg, "", floor=floor)
            if not checked.detected or checked.plate_ratio < 0.75:
                return None
            self._last_reacquire_tracking_mode = mode
            success = True
            return checked
        finally:
            # A failed proposal must never bias the existing recovery passes.
            if not success:
                self._level_seed = None

    def _reacquire(self, frame, gain, floor):
        self._last_reacquire_tracking_mode = "prior" if self.prior else "hough"
        # Normally only the thumbnail and two 180-ray strips need the gain.
        # Leave the shared native frame untouched for Lab and the watchdog.
        if self.prior:
            checked = self._check_proposal(frame, self.prior, "prior", gain, floor=floor)
            if checked is not None:
                return checked
        else:
            early = self._thumbnail_lock(frame, gain, floor=floor)
            if early is not None:
                return early
        if time.perf_counter() >= self._deadline:
            return CircleFit(False, detail="本帧搜索预算用尽，无已核验圆")
        if gain != 1.0:
            frame = cv2.convertScaleAbs(frame, alpha=gain)
        if self.prior:
            guess = self._refine(frame, self.prior, self.config)
            if guess.detected:
                return guess
            if (
                self.config.radial_search_half_width_px < 120.0 * self.k
                and time.perf_counter() < self._deadline
            ):
                wide = replace(self.config, radial_search_half_width_px=120.0 * self.k)
                guess = self._refine(frame, self.prior, wide)
                shift = math.hypot(guess.center_x_px - self.prior[0], guess.center_y_px - self.prior[1])
                # A large translation can leave only off-centre samples in
                # the wide band. Confirm it at the configured width even
                # when those samples already cleared the arc threshold.
                if guess.detected and shift < self.config.radial_search_half_width_px:
                    return guess
                if (
                    (
                        guess.detected
                        or (
                            guess.detail == "可见外圆弧不足"
                            and guess.visible_arc_deg >= 30.0
                            and guess.fit_rms_px <= 3.0
                        )
                    )
                    and time.perf_counter() < self._deadline
                    and shift >= 4.0
                ):
                    seed = (guess.center_x_px, guess.center_y_px, guess.radius_px)
                    guess = self._refine(frame, seed, self.config)
                    if guess.detected:
                        return guess
            early = self._thumbnail_lock(frame)
            if early is not None:
                return early

        # A material fit is accepted only after direct rim verification.
        if self.material_prior is not None:
            hit = self._check_proposal(frame, self.material_prior, "three_material")
            if hit is not None:
                return hit
        self._last_reacquire_tracking_mode = "hough"
        candidates = []
        valid = []
        # Reuse only within this frame. A custom smaller primary thumbnail
        # cannot be passed to the standard CLAHE scale.
        scale = min(0.25 / self.k, 520.0 / max(frame.shape[:2]))
        small = self._small_gray(frame, scale) if self.config.image_scale >= scale else None
        if small is not None:
            low, high = cv2.minMaxLoc(small)[:2]
            if high == low:
                return CircleFit(
                    False,
                    detail="缩略图无对比，保留搜索预算；主配置=无候选；"
                    "CLAHE=无候选；宽半径原图=无候选；宽半径CLAHE=无候选；无有效拟合",
                )
        narrow = replace(
            self.config,
            radial_search_half_width_px=min(
                _RIM_BAND_PX * self.k, self.config.radial_search_half_width_px
            ),
        )
        for seed in self._coarse_candidates(frame, small=small)[:4]:
            if time.perf_counter() >= self._deadline:
                break
            fit, points = self._refine_with_samples(frame, seed, narrow)
            fit = self._verify_plate(frame, fit, self.config, "")
            candidates.append(fit)
            if fit.detected:
                valid.append(fit)
                if fit.confidence >= 0.82 and max(fit.visible_arc_deg, fit.arc_total_deg) >= 125.0:
                    break
        if valid:
            return max(valid, key=self._candidate_key)
        # When the robot stops slightly far from the turntable, its rim center
        # lies above the top edge (y < 0). Standard HoughCircles cannot emit
        # negative centers, so run one top-padded thumbnail vote before retry.
        if time.perf_counter() < self._deadline:
            _, hi = self._bounds(self.config)
            pad_scale = min(self.config.image_scale, 520.0 / max(frame.shape[:2]), 0.25 / self.k)
            pad_top = int(round(0.55 * hi * pad_scale))
            if pad_top > 0:
                padded_cfg = replace(
                    self.config,
                    accumulator_threshold=min(22.0, self.config.accumulator_threshold),
                )
                for seed in self._coarse_candidates(
                    frame, config=padded_cfg, small=small, pad_top=pad_top
                )[:4]:
                    if time.perf_counter() >= self._deadline:
                        break
                    fit, points = self._refine_with_samples(frame, seed, self.config)
                    fit = self._verify_plate(frame, fit, self.config, "")
                    candidates.append(fit)
                    if fit.detected:
                        valid.append(fit)
                        if (
                            fit.confidence >= 0.80
                            and max(fit.visible_arc_deg, fit.arc_total_deg) >= 115.0
                        ):
                            break
                if valid:
                    return max(valid, key=self._candidate_key)
        best, detail = self._retry(frame, candidates, "", small=small)
        if best is None:
            return CircleFit(False, detail=detail)
        self._last_reacquire_tracking_mode = {
            "CLAHE": "retry_clahe",
            "宽半径原图": "retry_wide",
            "宽半径CLAHE": "retry_wide_clahe",
        }[best.fit.retry_mode]
        return best.fit

    def _failed(self, started_s, reason):
        cfg = self._retry_config or self.config
        mode = "local" if self.seed is not None else self._last_reacquire_tracking_mode
        if self.seed is not None and not self.miss_streak:
            self.miss_streak = 1
            # An uncalibrated wide hit lies outside the operator's interval.
            # Withdraw it from the active track on a miss, but hold its entire
            # history privately for one strictly local, verified recovery.
            if (
                self.prior is None
                and not self.config.minimum_radius_px <= self.seed[2] <= self.config.maximum_radius_px
            ):
                self._pending = self.seed, tuple(self.samples)
                self.seed = None
                self.samples.clear()
        else:
            self._clear_track()
        ms = (time.perf_counter() - started_s) * 1000.0
        lo, hi = self._bounds(cfg)
        return TurntableDetection(
            False,
            False,
            0.0,
            0.0,
            0.0,
            0.0,
            math.inf,
            0.0,
            ms,
            mode,
            f"{mode} R[{lo:g},{hi:g}] arc=0° rms=-- conf=0 {ms:.1f}ms {reason}",
            effective_radius_px=(lo, hi),
        )

    def _accepted(self, started_s, fit, mode):
        self.seed = fit.center_x_px, fit.center_y_px, fit.radius_px
        self._retry_config, self._retry_mode = fit.retry_config, fit.retry_mode
        self.miss_streak = 0
        centers = ()
        self.samples.append(fit)
        cx = median(item.center_x_px for item in self.samples)
        cy = median(item.center_y_px for item in self.samples)
        radius = median(item.radius_px for item in self.samples)
        stable = bool(
            len(self.samples) == self.samples.maxlen
            and all(
                math.hypot(item.center_x_px - cx, item.center_y_px - cy)
                <= self.config.maximum_center_jitter_px
                and abs(item.radius_px - radius) <= self.config.maximum_radius_jitter_px
                for item in self.samples
            )
        )
        label = "观测稳定" if stable else f"累计 {len(self.samples)}/{self.samples.maxlen}"
        if fit.multi_arc:
            label += " 多段弧"
        if fit.retry_mode:
            label += " " + self._retry_detail(fit)
        lo, hi = self._bounds(fit.retry_config or self.config)
        ms = (time.perf_counter() - started_s) * 1000.0
        detail = (
            f"{mode} R[{lo:g},{hi:g}] arc={fit.visible_arc_deg:.0f}° "
            f"sum={fit.arc_total_deg:.0f}° span={fit.arc_span_deg:.0f}° "
            f"rms={fit.fit_rms_px:.2f} conf={fit.confidence:.2f} {ms:.1f}ms {label}"
        )
        return TurntableDetection(
            True,
            stable,
            float(cx),
            float(cy),
            float(radius),
            float(fit.visible_arc_deg),
            float(fit.fit_rms_px),
            float(fit.confidence),
            ms,
            mode,
            detail,
            tuple(centers),
            (lo, hi),
            fit.arc_total_deg,
            fit.arc_span_deg,
            fit.dual_arc,
            fit.plate_ratio,
            fit.rim_ratio,
        )

    def _narrow(self, frame, cfg, *, proposal=None, gain=1.0, floor=None):
        """Track inside ±20 px. A cold lens projection may need a wider first seed."""
        from .radial import rays, circle, peak_subpixel

        lens = self.lens
        x, y, r = self.seed if proposal is None else proposal
        dirs = rays(180)
        if lens.enabled and self._level_seed is None:
            c, rad = circle(lens.points([x, y] + r * dirs))
        elif lens.enabled:
            c, rad = self._level_seed
        else:
            c, rad = np.array([x, y]), r
        extent = (
            max(20, min(48, round(cfg.radial_search_half_width_px)))
            if proposal is not None and lens.enabled and self._level_seed is None
            else 20
        )
        rr = rad + np.arange(-extent, extent + 1.0)
        uv = lens.native(c + rr[None, :, None] * dirs[:, None]).astype(np.float32)
        a = cv2.remap(frame, uv, None, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        if gain != 1.0:
            a = cv2.convertScaleAbs(a, alpha=gain)
        gray = cv2.cvtColor(a, cv2.COLOR_BGR2GRAY)
        profile = cv2.GaussianBlur(gray, (3, 1), 0.75).astype(np.float32)
        strength = profile[:, :-2] - profile[:, 2:]
        peak = strength[:, 1:-1].argmax(axis=1) + 1
        q, mag = peak_subpixel(strength, peak)
        angle = np.arange(len(peak))
        inner = profile[angle, np.maximum(0, peak - 5)]
        bottom = profile[angle, np.minimum(2 * extent, peak + 3)]
        after = profile[angle, np.minimum(2 * extent, peak + 8)]
        sat = _sat(a, self._wb_lut)[angle, np.maximum(0, peak - 4)]
        inside = (uv[angle, peak, 0] > 2) & (uv[angle, peak, 0] < frame.shape[1] - 3)
        inside &= (uv[angle, peak, 1] > 2) & (uv[angle, peak, 1] < frame.shape[0] - 3)
        if floor is None:
            floor = _floor(frame, self._wb_lut)
        plate = (inner >= floor * gain) & (sat < cfg.saturated_pixel_threshold)
        # Reject black printed rings, retain shallow bevel/shadow valleys.
        ink = (bottom < 0.58 * inner) & ((after - bottom) > 0.65 * (inner - bottom))
        keep = inside & plate & ~ink & (mag >= max(1.75, cfg.minimum_edge_strength))
        plate_ratio = float((plate & inside).sum()) / max(1, int(inside.sum()))
        if keep.sum() < 36 or plate_ratio < 0.58:
            return CircleFit(False, detail="窄环边界不足")
        points = c + dirs * (rad + q[:, None] + 1.0 - extent)
        try:
            model, radius = circle(points[keep], np.minimum(90.0, mag[keep]))
            err = np.linalg.norm(points - model, axis=1) - radius
            keep &= abs(err) <= max(1.5, min(4.0, cfg.maximum_fit_rms_px))
            if keep.sum() < 36:
                return CircleFit(False, detail="窄环内点不足")
            model, radius = circle(points[keep], np.minimum(90.0, mag[keep]))
        except (np.linalg.LinAlgError, ValueError):
            return CircleFit(False, detail="窄环退化")
        error = np.linalg.norm(points[keep] - model, axis=1) - radius
        rms = float(np.sqrt(np.mean(error**2)))
        (arc, total, span), (multi, extent, count) = _arc_stats(np.arctan2(dirs[keep, 1], dirs[keep, 0]))
        dual = total >= 115.0 and span >= 155.0
        separate = count >= 3 and multi >= 140.0 and extent >= 210.0
        frac = float(keep.sum()) / max(1, int(inside.sum()))
        quality = min(
            1.0, 0.55 + 0.25 * min(1.0, total / 140.0) + 0.2 * min(1.0, frac / 0.6) - 0.035 * rms
        )
        center = lens.native(model)
        native_r = (
            radius
            if not lens.enabled
            else float(np.median(np.linalg.norm(lens.native(model + dirs * radius) - center, axis=1)))
        )
        if (
            not cfg.minimum_radius_px <= native_r <= cfg.maximum_radius_px
            or rms > cfg.maximum_fit_rms_px
            or quality < 0.70
            or (arc < cfg.minimum_visible_arc_deg and not (dual or separate))
            or not (
                0 <= center[0] < frame.shape[1]
                and -0.55 * native_r <= center[1] < frame.shape[0]
            )
            or (center[1] < 0 and arc < 95.0)
            or (min(center[0], frame.shape[1] - center[0]) < 0.16 * frame.shape[1] and arc < 145.0)
        ):
            return CircleFit(False, detail="窄环半径、残差或覆盖不足")
        self._level_seed = model, radius
        return CircleFit(
            True,
            float(center[0]),
            float(center[1]),
            float(native_r),
            arc,
            rms,
            quality,
            "窄环",
            self._retry_config,
            self._retry_mode,
            total,
            span,
            dual,
            plate_ratio,
            frac,
            separate,
        )

    def detect(self, frame, *, material_prior=None):
        """Use one pipeline for the camera, HTTP single frame and debug views."""
        started = time.perf_counter()
        if frame is None or frame.ndim != 3 or frame.shape[2] != 3:
            raise TurntableDetectionError("转盘检测要求BGR彩色图像")
        self._bind(frame)
        self._wb_lut = _wb_lut(frame)
        # Keep the native raster and the original BGR stream for Lab. Only
        # the rim pipeline rescales photometric contrast in short exposure.
        floor = _floor(frame, self._wb_lut)
        gain = min(6.0, 136.0 / floor) if floor < 93.0 else 1.0
        self.material_prior = material_prior
        self._deadline = started + _SEARCH_BUDGET_S
        self._dense_skips = 0
        if self._pending:
            self.seed, items = self._pending
            self.samples.extend(items)
            self._pending = None
        if self.seed is None:
            fit = self._reacquire(frame, gain, floor)
            if not fit.detected:
                return self._failed(started, fit.detail)
            return self._accepted(started, fit, self._last_reacquire_tracking_mode)

        cfg = self._retry_config or self.config
        local = self._narrow(frame, cfg, gain=gain, floor=floor)
        if not local.detected:
            return self._failed(started, local.detail)

        def jump(fit):
            return max(
                math.hypot(fit.center_x_px - self.seed[0], fit.center_y_px - self.seed[1]),
                abs(fit.radius_px - self.seed[2]),
            )

        if jump(local) >= cfg.reacquisition_jump_px or (
            self.miss_streak and abs(local.radius_px - self.seed[2]) > cfg.maximum_radius_jitter_px
        ):
            self._clear_track()
            return self._failed(started, "局部圆跳变，重新定位")
        return self._accepted(started, local, "local")
