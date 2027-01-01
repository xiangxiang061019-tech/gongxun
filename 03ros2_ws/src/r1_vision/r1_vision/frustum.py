"""Projected 30/50 mm frustum, with native Ø30 face measurement and legacy fallback.

Normals at the image-side tangencies support the farther (top) or nearer
(base) circle. Both centres lie on a ray through the levelled principal point.
"""

import ctypes
import numpy as np
from . import cap_kernel
import cv2

from dataclasses import dataclass
import math


def support_to_feature(center, principal, effective, distance):
    """Ray of the disk axis on the measured colour plane, in level pixels.

    The rim is on the rotating support. Orbit points lie h_eff nearer the
    camera. Their common centre therefore does not coincide with the rim
    centre except on the optical axis.
    """
    if not (0.0 < effective <= 120.0 and 80.0 <= distance <= 900.0):
        raise ValueError("invalid turntable feature plane")
    return principal + (center - principal) * (1.0 + effective / distance)


@dataclass(frozen=True)
class FeaturePlane:
    """Measured height of the visual feature above the support plane, in mm."""

    effective: float
    focal: float
    depth: float
    principal: tuple
    top: float

    @classmethod
    def from_scan(cls, scan, *, top=60.0, pedestal=0.0, view_delta=0.0):
        if not scan or scan.get("h_eff_mm") is None:
            return None
        h = float(scan["h_eff_mm"])
        height = float(scan["H_cam_mm"])
        f = height * float(scan["ppm"])
        center = (float(scan["cx"]), float(scan["cy"]))
        depth = height + view_delta - pedestal
        if (
            not all(map(math.isfinite, (*center, h, depth, top, f)))
            or not 0.0 < h <= top <= 120.0
            or not 80.0 <= depth - h <= 900.0
            or f <= 0
        ):
            raise ValueError("实测质心或特征平面无效")
        return cls(h, f, depth, center, top)

    @classmethod
    def from_workcell(cls, doc, *, disk=False):
        scan = doc.get("hand_eye_scan") or {}
        if scan.get("h_eff_mm") is None:
            return None
        ground = float(doc.get("ground_layer1_z", 0.0))
        fallback = (doc.get("height_model") or {}).get("material_height_mm", 60.0)
        top = (
            float(doc["ground_layer2_z"]) - ground if "ground_layer2_z" in doc else float(fallback)
        )
        view_delta = pedestal = 0.0
        if disk:
            ref = float(scan["view_pose"]["z"])
            view_delta = float((doc.get("turntable_view") or {}).get("z", ref)) - ref
            pickup = (doc.get("below_grab") or {}).get("grab_z_mm", ground)
            pedestal = float(doc.get("turntable_grab_z", pickup)) - ground
        else:
            stack_z = (doc.get("place_view") or {}).get("stack_z")
            if stack_z not in (None, ""):
                view_delta = float(stack_z) - float(scan["view_pose"]["z"])
        return cls.from_scan(scan, top=top, pedestal=pedestal, view_delta=view_delta)

    def from_base(self, xy, radius, *, r_bottom=25.0):
        # Radius is measured in level, full-resolution pixels. It tracks
        # actual wrist Z without waiting for a separate encoder timebase.
        depth = r_bottom * self.focal / radius
        if not 65.0 < depth - self.effective < 1000.0:
            raise ValueError("底缘比例无法反投影到实测平面")
        return np.asarray(xy) * (depth / (depth - self.effective))

    def round_face(self, lens, center, radius, scale):
        """A complete base can fully hide the distal rim near the optical axis."""
        xy = lens.points((np.asarray(center) + 0.5) / scale - 0.5)
        c = np.asarray(self.principal)
        # Disambiguate the full 50 mm body from an isolated 30 mm face.
        if radius / scale >= 0.89 * 25.0 * self.focal / self.depth:
            xy = c + self.from_base(xy - c, radius / scale)
        return (lens.native(xy) + 0.5) * scale - 0.5


_T = np.arange(72) * np.pi / 36
_U = np.stack((np.cos(_T), np.sin(_T)), axis=-1)


_BAND = np.arange(-6.0, 6.01, 0.5)
_ROWS = np.arange(len(_U))


def _fit(A, b):
    """Small 3/4-column systems. Avoid setting up a threaded LAPACK call."""
    if len(b) >= A.shape[1]:
        ok, x = cv2.solve(A, b.reshape(-1, 1), flags=cv2.DECOMP_SVD)
        if ok:
            return x[:, 0]
    return np.linalg.lstsq(A, b, rcond=None)[0]


def _edge_fit(bgr, lens, c, seed, ratio, rho, *, base_only=False):
    """Refine both rims on the *native* colour gradient.

    Each external tangent touches either the base or the distal rim.  Sample
    only small strips across those contact points.  A four-parameter fit
    keeps both centres on the same optical ray and the radius ratio physical,
    without assuming the material height or the camera's current Z.
    """
    far = (_U @ seed[:2] + seed[2] * rho) * ratio
    near = _U @ seed[:2] + seed[2]
    top = far > near
    rad = np.where(top, rho, 1.0)
    mag = np.where(top, ratio, 1.0)
    contact = seed[:2] + _U * (seed[2] * rad[:, None])
    level = c + contact * mag[:, None]
    ends = lens.native(np.stack((level - 6.0 * _U, level + 6.0 * _U)))
    uv = ends[0, :, None] + (ends[1] - ends[0])[:, None] * ((_BAND + 6.0) / 12.0)[:, None]
    pix = cv2.remap(
        bgr, uv.astype("f"), None, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE
    ).astype("f")
    # Use a two-pixel baseline to smooth JPEG quantization and weak reflections.
    if pix.ndim == 2:
        pix = pix[..., None]
    grad = pix[:, 4:] - pix[:, :-4]
    strength = np.sqrt(np.einsum("ijk,ijk->ij", grad, grad))
    k = strength[:, 1:-1].argmax(axis=1) + 1
    left, peak, right = (strength[_ROWS, k + j] for j in (-1, 0, 1))
    delta = np.clip(0.5 * (right - left) / np.maximum(2.0 * peak - left - right, 1.0e-5), -0.5, 0.5)
    offset = _BAND[k + 2] + 0.5 * delta
    ok = (
        (peak > 24.0)
        & (peak >= left)
        & (peak >= right)
        & (abs(offset) < 4.9)
        & (abs(far - near) > 1.8)
    )
    if base_only:
        ok &= ~top
        if np.count_nonzero(ok) < 36:
            return None
    elif np.count_nonzero(ok & top) < 8 or np.count_nonzero(ok & ~top) < 18:
        return None
    # Linearized support function. Weight steep, repeatable transitions first,
    # then reject spurious edges with a bounded residual influence.
    J = np.column_stack((_U * mag[:, None], rad * mag, np.where(top, far / ratio, 0.0)))
    if base_only:
        J = J[:, :3]
    weight = ok * np.minimum(1.0, peak / 80.0)
    for _ in range(2):
        step = _fit(J * weight[:, None], offset * weight)
        res = abs(offset - J @ step)
        weight = ok * np.minimum(1.0, 0.45 / np.maximum(res, 1.0e-5))
    if base_only:
        step = np.append(step, 0.0)
    if (
        max(abs(step[:3])) > 4.5
        or abs(step[3]) > 0.05
        or not 1.015 < ratio + step[3] < 1.62
        or np.count_nonzero(ok & (res < 0.9)) < 0.75 * ok.sum()
    ):
        return None
    return seed + step[:3], ratio + step[3]


def fit_frustum(
    contour,
    shape,
    lens,
    scale=1.0,
    *,
    r_top=15.0,
    r_bottom=25.0,
    plane=None,
    centroid=False,
    bgr=None,
    require_solid=False,
    with_base=False,
):
    if with_base and (not centroid or plane is not None or bgr is None):
        raise ValueError("首放底面测量需要未指定平面的原始图像")
    p = np.asarray(contour).reshape(-1, 2)
    if len(p) < 18 or min(p.min(axis=0)) < 1 or np.any(p.max(axis=0) >= np.array(shape[::-1]) - 2):
        return None
    xy = lens.points((p + 0.5) / scale - 0.5)
    c = (
        np.array([lens.c.real, lens.c.imag])
        if lens.enabled
        else np.array(shape[::-1]) / (2.0 * scale)
    )
    if plane is not None:
        c = np.asarray(plane.principal)
    hull = cv2.convexHull(xy.astype(np.float32)).reshape(-1, 2)
    # Support distance adds half a quantization cell at most.
    h = ((hull - c) @ _U.T).max(axis=0) + 0.35 / scale
    q = xy.mean(axis=0) - c
    radial = np.linalg.norm(q)
    if radial < 3.0 / scale:
        if not (centroid and plane is not None and bgr is not None and not require_solid):
            return None
        # On-axis verification after parallax measurement. Use the entire
        # base and retain the same support, depth and native edge checks.
        toward = np.zeros(len(_U))
        near = np.ones(len(_U), dtype=bool)
    else:
        toward = _U @ (q / radial)
        near = toward < -0.1
    A = np.column_stack((_U, np.ones(len(_U))))
    bottom = _fit(A[near], h[near])
    if bottom[2] < 6.0 / scale:
        return None
    # Linearizing the tangent support leaves one unknown perspective ratio.
    # p_top = c + ratio * (p_base-c), r_top_px = ratio * 15/25 * r_base_px.
    for _ in range(3):
        base = A @ bottom
        prior = base + (r_top / r_bottom - 1.0) * bottom[2]
        far = (h - base > max(0.055 * bottom[2], 1.0 / scale)) & (prior > 0.0) & (toward > 0.16)
        if far.sum() < 9:
            # The complete base hides the top close to the optical axis.
            # A whole-blob ellipse drifts outwards when just a shallow cap
            # protrudes. Refit the visible base using the native gradient,
            # independently of the segmentation scale and current wrist Z.
            if not require_solid and plane is not None and bgr is not None:
                depth = r_bottom * plane.focal / bottom[2]
                if depth > plane.top + 60.0 and 0.8 * plane.depth < depth < 1.5 * plane.depth:
                    ratio = depth / (depth - plane.top)
                    pred = np.maximum(base, prior * ratio)
                    if (
                        1.015 < ratio < 1.62
                        and np.max(pred - base) < 0.28 * bottom[2]
                        and np.sqrt(np.mean((pred - h) ** 2)) < max(1.3 / scale, 0.05 * bottom[2])
                    ):
                        fit = _edge_fit(
                            bgr, lens, c, bottom, ratio, r_top / r_bottom, base_only=True
                        )
                        if fit is not None:
                            rim = fit[0]
                            xy = plane.from_base(rim[:2], rim[2], r_bottom=r_bottom)
                            center = (lens.native(c + xy) + 0.5) * scale - 0.5
                            return float(center[0]), float(center[1]), float(rim[2] * scale)
            return None
        ratio = float(np.median(h[far] / prior[far]))
        if not 1.015 < ratio < 1.62:
            return None
        top = ratio * prior
        gates = top > base
        system = A.copy()
        system[gates] *= ratio
        system[gates, 2] *= r_top / r_bottom
        good = abs(h - np.maximum(top, base)) < max(0.15 * bottom[2], 2.0 / scale)
        if good.sum() < 0.8 * len(h):
            return None
        bottom = _fit(system[good], h[good])
    if np.sqrt(np.mean((system @ bottom - h) ** 2)) > max(1.2 / scale, 0.06 * bottom[2]):
        return None
    # Fit the visible distal arc with a radius observation from the near side.
    radius = bottom[2] * ratio * r_top / r_bottom
    cap = np.vstack((A[far], [0.0, 0.0, np.sqrt(far.sum())]))
    rhs = np.r_[h[far], radius * np.sqrt(far.sum())]
    u, v, r = _fit(cap, rhs)
    if not 0.9 * radius < r < 1.1 * radius:
        return None
    xy = np.array([u, v])
    if bgr is not None and (plane is not None or centroid):
        refined = _edge_fit(bgr, lens, c, bottom, ratio, r_top / r_bottom)
        if refined is not None:
            bottom, ratio = refined
    if require_solid:
        # A slanted, tall body can be narrower than the nominal 1:2 ellipse
        # cut. Admit it only with independently measured near AND far rims
        # that agree with the current support distance and taught layer Z.
        if plane is None or bgr is None or refined is None or plane.top >= plane.depth:
            return None
        expected_radius = r_bottom * plane.focal / plane.depth
        expected_ratio = plane.depth / (plane.depth - plane.top)
        if (
            abs(bottom[2] - expected_radius) > 0.08 * expected_radius
            or abs(ratio - expected_ratio) > 0.035 * expected_ratio
        ):
            return None
    if plane is not None:
        if not 65.0 < r_bottom * plane.focal / bottom[2] - plane.effective < 1000.0:
            return None
        # Publish exactly the same physical plane used by the mission.
        xy = plane.from_base(bottom[:2], bottom[2], r_bottom=r_bottom)
        r = bottom[2]
    elif centroid:
        # Calibrate with the geometric centroid of the reconstructed solid.
        # Recover its ray by homogeneous interpolation of the two faces.
        # The scale and physical height remain unknown until the second Z.
        fraction = (r_bottom**2 + 2 * r_bottom * r_top + 3 * r_top**2) / (
            4 * (r_bottom**2 + r_bottom * r_top + r_top**2)
        )
        xy = bottom[:2] / (1.0 - fraction * (1.0 - 1.0 / ratio))
        r = bottom[2]
    center = (lens.native(c + xy) + 0.5) * scale - 0.5
    result = float(center[0]), float(center[1]), float(r * scale)
    if with_base:
        # Keep an ambiguous second silhouette visible to the uniqueness check,
        # even when the gradient cannot resolve both of its physical rims.
        if refined is None:
            return (*result, None)
        base = (lens.native(c + bottom[:2]) + 0.5) * scale - 0.5
        return (*result, (float(base[0]), float(base[1])))
    return result


# Calibrated cap metrology. Coarse support and measurement use different
# pixels. The solid contour supplies a seed only, never any fit observations.
_ANGLES = np.arange(48) * math.pi / 24.0
_DIR = np.column_stack((np.cos(_ANGLES), np.sin(_ANGLES)))
_RAY = np.arange(48)
_FRACTION = np.linspace(0.75, 1.25, 41)
_STRIP = _DIR[:, None, :] * _FRACTION[None, :, None]
# Only on loss of angular support, interleave another 48-ray fan half a
# ray interval away. The fit kernel still uses its original coordinates.
# Row vectors in that basis map back to the level plane by this rotation.
_C, _S = math.cos(math.pi / 48.0), math.sin(math.pi / 48.0)
_INTERLEAVE = np.array([[_C, _S], [-_S, _C]])
_OFFSET_STRIP = _STRIP @ _INTERLEAVE
_BINS = np.arange(35) - 17.0
_NORMAL = np.roll(_DIR, -12, axis=0)
_DIR_PTR = _DIR.ctypes.data
_Result = ctypes.c_double * 4
_fast_fit = cap_kernel.load()


@dataclass(frozen=True)
class TopCircle:
    native: tuple  # physical top axis on the sensor
    feature: tuple  # same axis on the taught parallax plane (sensor)
    radius: float  # levelled pixels
    inliers: int
    rms: float


def _cap_fit(pix, radius):
    if (
        _fast_fit is None
        or pix.shape != (48, 41, 3)
        or pix.dtype != np.uint8
        or not pix.flags.c_contiguous
    ):
        return _python_fit(pix, radius)
    result = _Result()
    n = _fast_fit(pix.ctypes.data, _DIR_PTR, radius, result)
    if n:
        return (result[0], result[1]), result[2], n, result[3]
    return None


def _python_fit(pix, radius):
    """Vectorized implementation for independent comparison and pure wheels."""
    pix = pix.astype("f")
    grad = pix[:, 4:] - pix[:, :-4]
    amp = np.sqrt(np.einsum("ijk,ijk->ij", grad, grad))
    # One strong edge must not outweigh many weaker top/side transitions.
    peaks = (amp[:, 1:-1] >= amp[:, :-2]) & (amp[:, 1:-1] > amp[:, 2:])
    score = np.where(peaks & (amp[:, 1:-1] >= 8.0), np.minimum(amp[:, 1:-1], 20.0), 0.0)
    k = (score / (1.0 + (_BINS / 13.0) ** 2)).argmax(axis=1)
    valid = score[_RAY, k] > 0.0
    if np.count_nonzero(valid) < 27:
        return None
    # Each orthogonal ray pair gives a centre hypothesis in radial bins.
    # Select the largest consensus, then re-associate peaks. A bright stripe
    # may be stronger than the true rim but cannot move all of the rays.
    shift = _BINS[k]
    hyps = _DIR * shift[:, None] + _NORMAL * np.roll(shift, -12)[:, None]
    distance = np.abs(hyps @ _DIR.T - shift)
    best = hyps[(np.maximum(0.0, 3.0 - distance) @ valid.astype(float)).argmax()]
    target = _DIR @ best
    k = (score / (1.0 + ((_BINS - target[:, None]) / 3.0) ** 2)).argmax(axis=1) + 1
    l, p, r = (amp[_RAY, k + i] for i in (-1, 0, 1))
    delta = np.clip(0.5 * (r - l) / np.maximum(2.0 * p - l - r, 1.0e-6), -0.5, 0.5)
    offset = radius * ((k - 18.0 + delta) / 80.0)
    points = _DIR * (radius + offset[:, None])
    sc = min(2.0, max(1.0, radius / 40.0))
    xy = best * (radius / 80.0)
    rad = radius
    J = np.ones((48, 3))
    for j, base_band in enumerate((1.0, 0.5, 0.32, 0.20)):
        band = base_band * sc
        dist = points - xy
        rho = np.sqrt(np.einsum("ij,ij->i", dist, dist))
        err = rho - rad
        J[:, :2] = dist / rho[:, None]
        # Weighted normal equations use sqrt(w). Remove gross outliers
        # after convergence, including the flared base and bright stripes.
        weight = valid * np.sqrt(np.minimum(1.0, band / np.maximum(abs(err), 1.0e-6)))
        if j >= 2:
            weight[abs(err) > 5.0 * band] = 0.0
        step = _fit(J * weight[:, None], err * weight)
        xy += step[:2]
        rad += step[2]
    dist = points - xy
    err = np.sqrt(np.einsum("ij,ij->i", dist, dist)) - rad
    keep = valid & (abs(err) < 0.72 * sc)
    n = int(keep.sum())
    if (
        n < 27
        or np.hypot(*(keep @ _DIR)) > 0.45 * n
        or abs(rad - radius) > 0.07 * radius
        or xy @ xy > (0.24 * radius) ** 2
    ):
        return None
    rms = float(np.sqrt(err[keep] @ err[keep] / n))
    if rms * math.sqrt(2.0 / n) > 0.11 * sc:
        return None
    return xy, rad, n, rms


def _soft_cap_fit(pix0, pix1, radius):
    """96-ray fallback for beveled/chamfered 3D-printed top rims (strict radius & symmetry)."""
    dirs = np.vstack((_DIR, _DIR @ _INTERLEAVE))
    norms = np.vstack((_NORMAL, _NORMAL @ _INTERLEAVE))
    pix = np.vstack((pix0, pix1)).astype("f")
    grad = pix[:, 4:] - pix[:, :-4]
    amp = np.sqrt(np.einsum("ijk,ijk->ij", grad, grad))
    peaks = (amp[:, 1:-1] >= amp[:, :-2]) & (amp[:, 1:-1] > amp[:, 2:])
    score = np.where(peaks & (amp[:, 1:-1] >= 8.0), np.minimum(amp[:, 1:-1], 20.0), 0.0)
    ray = np.arange(96)
    k = (score / (1.0 + (_BINS / 13.0) ** 2)).argmax(axis=1)
    valid = score[ray, k] > 0.0
    if np.count_nonzero(valid) < 54:
        return None
    shift = _BINS[k]
    partner = np.r_[np.roll(shift[:48], -12), np.roll(shift[48:], -12)]
    hyps = dirs * shift[:, None] + norms * partner[:, None]
    distance = np.abs(hyps @ dirs.T - shift)
    best = hyps[(np.maximum(0.0, 3.0 - distance) @ valid.astype(float)).argmax()]
    target = dirs @ best
    k = (score / (1.0 + ((_BINS - target[:, None]) / 3.0) ** 2)).argmax(axis=1) + 1
    l, p, r = (amp[ray, k + i] for i in (-1, 0, 1))
    delta = np.clip(0.5 * (r - l) / np.maximum(2.0 * p - l - r, 1.0e-6), -0.5, 0.5)
    offset = radius * ((k - 18.0 + delta) / 80.0)
    points = dirs * (radius + offset[:, None])
    sc = min(2.0, max(1.0, radius / 40.0))
    xy = best * (radius / 80.0)
    rad = radius
    J = np.ones((96, 3))
    for j, base_band in enumerate((1.2, 0.7, 0.45, 0.30)):
        band = base_band * sc
        dist = points - xy
        rho = np.sqrt(np.einsum("ij,ij->i", dist, dist))
        if rho.min() < 1.0:
            return None
        err = rho - rad
        J[:, :2] = dist / rho[:, None]
        weight = valid * np.sqrt(np.minimum(1.0, band / np.maximum(abs(err), 1.0e-6)))
        if j >= 2:
            weight[abs(err) > 4.5 * band] = 0.0
        step = _fit(J * weight[:, None], err * weight)
        xy += step[:2]
        rad += step[2]
    dist = points - xy
    err = np.sqrt(np.einsum("ij,ij->i", dist, dist)) - rad
    keep = valid & (abs(err) < 1.10 * sc)
    n = int(keep.sum())
    if (
        n < 48
        or np.hypot(*(keep @ dirs)) > 0.38 * n
        or abs(rad - radius) > 0.05 * radius
        or xy @ xy > (0.20 * radius) ** 2
    ):
        return None
    rms = float(np.sqrt(err[keep] @ err[keep] / n))
    if rms * math.sqrt(2.0 / n) > 0.14 * sc:
        return None
    return xy, rad, n // 2, rms


def refine_top(frame, lens, plane, seed):
    """Measure the Ø30 face on original pixels from a levelled coarse seed.

    Project each 0.75..1.25 R radial strip through the forward lens map.
    Fit orthogonal distances in level pixels. Suppress narrow specular edges
    with a Huber loss and require support around the circumference.
    """
    if plane is None or not 65.0 < plane.depth - plane.top < 1000.0:
        return None
    radius = 15.0 * plane.focal / (plane.depth - plane.top)
    if not 10.0 <= radius <= 260.0:
        return None
    seed = np.asarray(seed, np.float64)
    uv = lens.native(seed + radius * _STRIP).astype(np.float32)
    h, w = frame.shape[:2]
    if uv.min() < 1 or uv[:, :, 0].max() >= w - 2 or uv[:, :, 1].max() >= h - 2:
        return None
    pix = cv2.remap(frame, uv, None, cv2.INTER_LINEAR)
    result = _cap_fit(pix, radius)
    if result is None:
        # Small differences in subpixel resampling can put the first fan
        # on a compression boundary or a specular stripe. Sample original
        # pixels once more at the same centre, depth and radial bounds.
        uv = lens.native(seed + radius * _OFFSET_STRIP).astype(np.float32)
        if uv.min() < 1 or uv[:, :, 0].max() >= w - 2 or uv[:, :, 1].max() >= h - 2:
            return None
        pix2 = cv2.remap(frame, uv, None, cv2.INTER_LINEAR)
        result = _cap_fit(pix2, radius)
        if result is not None and result[2] >= 32:
            offset, rad, n, rms = result
            xy = np.asarray(offset) @ _INTERLEAVE
        else:
            soft = _soft_cap_fit(pix, pix2, radius)
            if soft is None:
                return None
            xy, rad, n, rms = soft
    else:
        xy, rad, n, rms = result
    return _project_cap(lens, plane, seed, xy, rad, n, rms)


def _project_cap(lens, plane, seed, xy, rad, n, rms):
    top = seed + xy
    center = np.asarray(plane.principal)
    effective = center + (top - center) * (
        (plane.depth - plane.top) / (plane.depth - plane.effective)
    )
    native, feature = lens.native([top, effective])
    return TopCircle(tuple(map(float, native)), tuple(map(float, feature)), float(rad), n, rms)


# A compressed, low-contrast face can lose different arcs to quantisation
# on both ordinary 48-ray grids. Only a pair of consistent measurements
# on the two remaining quarter phases can recover a dark material.
def _probe_fan(angle):
    c, s = math.cos(angle), math.sin(angle)
    turn = np.array([[c, s], [-s, c]])
    return turn, _STRIP @ turn


_DARK_FANS = tuple(_probe_fan(k * math.pi / 96.0) for k in (1, 3))


def _dark_pair(frame, lens, plane, seed):
    """Use only real edges. Never infer a centre from the slot or its neighbours."""
    depth = plane.depth - plane.top
    if not 65.0 < depth < 1000.0:
        return None
    radius = 15.0 * plane.focal / depth
    if not 10.0 <= radius <= 260.0:
        return None
    h, w = frame.shape[:2]
    u, v = np.rint(lens.native(seed)).astype(int)
    if not (0 <= u < w and 0 <= v < h) or max(frame[v, u]) > 80:
        return None
    candidates = []
    for turn, strip in _DARK_FANS:
        uv = lens.native(seed + radius * strip).astype(np.float32)
        if uv.min() < 1 or uv[:, :, 0].max() >= w - 2 or uv[:, :, 1].max() >= h - 2:
            return None
        result = _cap_fit(cv2.remap(frame, uv, None, cv2.INTER_LINEAR), radius)
        if result is None:
            return None
        offset, rad, n, rms = result
        candidates.append((np.asarray(offset) @ turn, rad, n, rms))
    (a, ra, na, _), (b, rb, nb, _) = candidates
    if max(na, nb) < 32 or na + nb < 60:
        return None
    if np.linalg.norm(a - b) > 0.40 or abs(ra - rb) > 0.45:
        return None
    # Keep one genuine support count. The two fits share pixels and the
    # second fit is a veto, not a reason to shrink the reported uncertainty.
    best = max(candidates, key=lambda item: (item[2], -item[3]))
    return _project_cap(lens, plane, seed, *best)


_BLACK_DIR = np.stack((_DIR, _DIR @ _INTERLEAVE), axis=1).reshape(96, 2)
_BLACK_SAMPLE = np.arange(-15.0, 16.0)


def black_cap(frame, lens, plane, cap):
    """Refit a dark top on a recentered 96-ray fan when a bright arc is present.

    The ordinary 48-ray Huber estimator tolerates sparse glints but cannot
    distinguish a coherent bright *arc* close to the rim from a displaced
    edge. Mask its angular support before a second geometric IRLS fit.
    """
    center = np.asarray(lens.points(cap.native), dtype=float)
    radius = cap.radius
    step = min(0.85, max(0.35, radius / 90.0))
    strips = center + _BLACK_DIR[:, None, :] * (radius + step * _BLACK_SAMPLE[:, None])
    uv = lens.native(strips).astype("f")
    if (
        uv.min() < 1
        or uv[:, :, 0].max() >= frame.shape[1] - 2
        or uv[:, :, 1].max() >= frame.shape[0] - 2
    ):
        return None
    samples = cv2.remap(frame, uv, None, cv2.INTER_LINEAR).astype("f")
    luminance = samples.mean(axis=-1)
    interior = float(np.median(luminance[:, :6]))
    # A true glint returns to the dark flank outside the rim. A step
    # onto a white sheet behind a tilted frustum stays bright.
    peak_light = luminance[:, 8:23].max(axis=1)
    high = (peak_light > max(80.0, interior + 47.0)) & (
        peak_light - luminance[:, -3:].mean(axis=1) > 38.0
    )
    high &= luminance[:, -3:].mean(axis=1) < interior + 32.0
    end = np.logical_and.reduce([np.roll(high, k) for k in range(6)])
    if not end.any():
        return cap
    # Mask the connected arc and its one-ray neighbours. Isolated stripes
    # are handled by the robust weights, preserving angular support.
    excluded = np.logical_or.reduce([np.roll(end, k) for k in range(-6, 2)])
    # Differentiate at subpixel spacing on both sides of the physical edge.
    contrast = samples[:, 4:] - samples[:, :-4]
    amp = np.linalg.norm(contrast, axis=-1).astype(float)
    peak = (amp[:, 1:-1] >= amp[:, :-2]) & (amp[:, 1:-1] > amp[:, 2:])
    rank = np.where(
        peak, np.minimum(amp[:, 1:-1], 38.0) / (1.0 + (step * _BLACK_SAMPLE[3:-3] / 2.2) ** 2), 0.0
    )
    i = np.arange(len(rank))
    k = rank.argmax(axis=1) + 1
    good = (~excluded) & (rank[i, k - 1] > 4.5)
    if good.sum() < 54:
        return None
    l, p, r = (amp[i, k + d] for d in (-1, 0, 1))
    u = np.clip(0.5 * (r - l) / np.maximum(2 * p - l - r, 1.0e-6), -0.5, 0.5)
    points = _BLACK_DIR * (radius + step * (k - 13 + u))[:, None]
    x = np.zeros(2)
    rad = radius
    J = np.ones((96, 3))
    ideal = 15.0 * plane.focal / (plane.depth - plane.top)
    sc = min(2.0, max(1.0, ideal / 40.0))
    for base_band in (0.9, 0.45, 0.28, 0.18, 0.12):
        band = base_band * sc
        diff = points - x
        dist = np.linalg.norm(diff, axis=1)
        if dist.min() < 1.0:
            return None
        err = dist - rad
        J[:, :2] = diff / dist[:, None]
        # Huber influence with a noise floor, followed by hard rejection of
        # incompatible radial modes. Use square roots in the QR solve.
        scale = 1.4826 * np.median(abs(err[good] - np.median(err[good])))
        cutoff = max(band, min(0.32 * sc, 1.35 * scale))
        weights = good * np.minimum(1.0, cutoff / np.maximum(abs(err), 1.0e-7))
        weights[abs(err) > max(0.72 * sc, 4.0 * cutoff)] = 0.0
        weight = np.sqrt(weights)
        if np.count_nonzero(weight) < 54:
            return None
        change = _fit(J * weight[:, None], err * weight)
        x += change[:2]
        rad += change[2]
    error = np.linalg.norm(points - x, axis=1) - rad
    support = good & (abs(error) < 0.72 * sc)
    count = int(support.sum())
    if (
        count < 54
        or np.linalg.norm(support @ _BLACK_DIR) > 0.45 * count
        or abs(rad - ideal) > 0.07 * ideal
        or np.linalg.norm(x) > 1.75 * sc
    ):
        return None
    rms = float(np.sqrt(np.mean(error[support] ** 2)))
    if not rms * math.sqrt(2.0 / count) <= 0.11 * sc:
        return None
    top = center + x
    origin = np.asarray(plane.principal)
    feature = origin + (top - origin) * (
        (plane.depth - plane.top) / (plane.depth - plane.effective)
    )
    native, effective = lens.native([top, feature])
    return TopCircle(
        tuple(map(float, native)), tuple(map(float, effective)), float(rad), count, rms
    )


def _cap_seeds(contour, lens, scale, plane):
    """Yield up to 3 geometrically grounded top-cap seeds (all independently verified by cap_fit)."""
    xy = lens.points((contour.reshape(-1, 2) + 0.5) / scale - 0.5)
    hull = cv2.convexHull(xy.astype("f")).reshape(-1, 2)
    center = np.asarray(plane.principal)
    height = ((hull - center) @ _DIR.T).max(axis=0) + 0.45 / scale
    g = plane.depth / (plane.depth - plane.top)
    unit = plane.focal / plane.depth
    r_top = 15.0 * unit * g
    r_base = 25.0 * unit
    seeds = []

    def add(pt):
        if pt is None or not np.isfinite(pt).all():
            return
        for s in seeds:
            if np.linalg.norm(pt - s) < 6.0:
                return
        seeds.append(pt)

    # 1. Analytical frustum support envelope (best when full silhouette is clean).
    support = np.minimum(height - 25.0 * unit, height / g - 15.0 * unit)
    b = _fit(_DIR, support)
    for _ in range(3):
        error = abs(_DIR @ b - support)
        weight = np.minimum(1.0, 1.6 / np.maximum(0.1, error))
        b = _fit(_DIR * weight[:, None], support * weight)
    if np.count_nonzero(abs(_DIR @ b - support) < 4.0 / scale) >= 26:
        add(center + g * b)

    # 2. Free-radius circle fit centroid (handles near-axis or top-only blobs).
    A3 = np.column_stack((_DIR, np.ones(len(_DIR))))
    sol = _fit(A3, height)
    for _ in range(2):
        e3 = abs(A3 @ sol - height)
        w3 = np.minimum(1.0, (2.0 / scale) / np.maximum(0.1, e3))
        sol = _fit(A3 * w3[:, None], height * w3)
    c_blob, r_blob = sol[:2], float(sol[2])
    if (
        0.60 * r_top <= r_blob <= 1.35 * r_base
        and np.count_nonzero(abs(A3 @ sol - height) < 4.5 / scale) >= 26
    ):
        add(center + c_blob)
        if r_blob > 1.15 * r_top:
            alpha = min(1.0, max(0.0, (r_blob - r_top) / max(1.0, r_base - r_top)))
            add(center + (1.0 + alpha * (g - 1.0)) * c_blob)

    # 3. Far radial tip inset by r_top (handles slanted off-axis frustums with base shadow).
    rel = hull - center
    mean_v = rel.mean(axis=0)
    dist_m = float(np.linalg.norm(mean_v))
    if dist_m > 30.0:
        u = mean_v / dist_m
        proj = rel @ u
        h_far = float(proj.max()) + 0.45 / scale
        far_pts = rel[proj > h_far - 1.2 * r_top]
        lat = np.array([-u[1], u[0]])
        lat_off = float(np.median(far_pts @ lat)) if len(far_pts) >= 3 else 0.0
        add(center + (h_far - r_top) * u + lat_off * lat)

    return seeds


def _cap_seed(contour, lens, scale, plane):
    """Backward-compatible single seed accessor."""
    seeds = _cap_seeds(contour, lens, scale, plane)
    return seeds[0] if seeds else None


_DARK_SIL_BAND = np.arange(-8.0, 8.01, 0.5)


def _dark_frustum_cap(frame, cnt, labels, lens, scale, plane):
    """Native outer-silhouette frustum fit for matte black pucks directly under hover.

    When the camera looks nearly straight down on a black puck at hover, >200 deg
    of the inner Ø30 top rim sits black-on-black (<8 RGB delta), causing cap-only
    fits to drop frames. The outer black-vs-white frustum boundary retains >150 RGB
    contrast all around and uniquely determines the 3D frustum axis via the known
    calibrated plane (r_base, r_top, magnification g).
    """
    if plane is None or not 65.0 < plane.depth - plane.top < 1000.0:
        return None
    r_base = 25.0 * plane.focal / plane.depth
    r_top = 15.0 * plane.focal / (plane.depth - plane.top)
    if not (10.0 <= r_top <= 260.0 and r_base > r_top * 0.8):
        return None
    area = cv2.contourArea(cnt)
    hull_small = cv2.convexHull(cnt)
    hull_area = cv2.contourArea(hull_small)
    if hull_area <= 1.0 or area / hull_area < 0.52:
        return None
    area_full = area / (scale * scale)
    base_area = math.pi * r_base * r_base
    # Overhead LED glare can clip a black puck's top/flank into a C-shaped
    # crescent inside labels==5; the 360-deg native silhouette fit below still
    # strictly enforces exact frustum radius, 360-deg symmetry, and subpixel RMS.
    if not (0.20 * base_area <= area_full <= 1.65 * base_area):
        return None
    x, y, a, b_h = cv2.boundingRect(cnt)
    roi_mask = np.zeros((b_h, a), np.uint8)
    cv2.drawContours(roi_mask, [cnt - [x, y]], -1, 1, -1)
    cnt_ids = labels[y : y + b_h, x : x + a][roi_mask > 0]
    if float(np.count_nonzero(cnt_ids == 5)) < 0.42 * max(1, cnt_ids.size):
        return None

    xy = lens.points((cnt.reshape(-1, 2) + 0.5) / scale - 0.5)
    hull = cv2.convexHull(xy.astype("f")).reshape(-1, 2)
    principal = np.asarray(plane.principal, dtype=np.float64)
    g = plane.depth / (plane.depth - plane.top)
    h_sup = ((hull - principal) @ _U.T).max(axis=0) + 0.35 / scale
    support = np.minimum(h_sup - r_base, h_sup / g - r_top)
    b = _fit(_U, support)
    for _ in range(2):
        err = np.abs(_U @ b - support)
        wt = np.minimum(1.0, 2.0 / np.maximum(0.1, err))
        b = _fit(_U * wt[:, None], support * wt)
    if not np.isfinite(b).all():
        return None

    fh, fw = frame.shape[:2]
    rows = _ROWS
    keep = None
    res = None
    dr = 0.0
    inlier_cut = max(1.6, 0.022 * r_base)
    for outer_it in range(5):
        rb = r_base + dr
        rt = r_top + dr * (r_top / r_base)
        top_proj = _U @ (g * b) + rt
        base_proj = _U @ b + rb
        is_top = top_proj > base_proj
        contact = principal + np.where(
            is_top[:, None],
            g * b + rt * _U,
            b + rb * _U,
        )
        pts = contact[:, None, :] + _U[:, None, :] * _DARK_SIL_BAND[None, :, None]
        uv = lens.native(pts).astype(np.float32)
        in_bounds = (
            (uv[..., 0].min(axis=1) >= 1.0)
            & (uv[..., 0].max(axis=1) < fw - 2.0)
            & (uv[..., 1].min(axis=1) >= 1.0)
            & (uv[..., 1].max(axis=1) < fh - 2.0)
        )
        if np.count_nonzero(in_bounds) < 40:
            return None
        uv_safe = np.empty_like(uv)
        uv_safe[..., 0] = np.clip(uv[..., 0], 1.0, fw - 2.0)
        uv_safe[..., 1] = np.clip(uv[..., 1], 1.0, fh - 2.0)
        pix = cv2.remap(frame, uv_safe, None, cv2.INTER_LINEAR).astype(np.float32)
        lum = 0.114 * pix[..., 0] + 0.587 * pix[..., 1] + 0.299 * pix[..., 2]
        inner = lum[:, :6].mean(axis=1)
        outer = lum[:, -6:].mean(axis=1)
        grad = lum[:, 4:] - lum[:, :-4]
        k = grad[:, 1:-1].argmax(axis=1) + 1
        left = grad[rows, k - 1]
        peak = grad[rows, k]
        right = grad[rows, k + 1]
        delta = np.clip(
            0.5 * (right - left) / np.maximum(2.0 * peak - left - right, 1.0e-5),
            -0.5,
            0.5,
        )
        offset = _DARK_SIL_BAND[k + 2] + 0.5 * delta
        ok = (
            in_bounds
            & (inner < 95.0)
            & (outer - inner > 25.0)
            & (peak > 12.0)
            & (peak >= left)
            & (peak >= right)
            & (np.abs(offset) < 6.8)
            & (np.abs(top_proj - base_proj) > 1.8)
        )
        min_ok = 10 if outer_it == 0 else 40
        if np.count_nonzero(ok) < min_ok:
            return None
        J = np.column_stack(
            (np.where(is_top[:, None], g * _U, _U), np.where(is_top, r_top / r_base, 1.0))
        )
        weight = ok.astype(np.float64)
        step = np.zeros(3, dtype=np.float64)
        for cut in (1.4, 0.7):
            step = _fit(J * weight[:, None], offset * weight)
            res = np.abs(offset - J @ step)
            weight = ok * np.sqrt(np.minimum(1.0, cut / np.maximum(res, 1.0e-5)))
            weight[res > 4.0 * cut] = 0.0
        max_step = 0.45 * r_base if outer_it == 0 else 10.0
        if not np.isfinite(step).all() or math.hypot(step[0], step[1]) > max_step:
            return None
        b = b + step[:2]
        dr = dr + float(step[2])
        if abs(dr) > 0.09 * r_base:
            return None
        keep = ok & (res < inlier_cut)
        if outer_it >= 1 and math.hypot(step[0], step[1]) < 0.30 and abs(step[2]) < 0.30:
            break
    count = int(keep.sum())
    if count < 40 or math.hypot(*(keep @ _U)) > 0.45 * count:
        return None
    rms = float(np.sqrt(np.mean(res[keep] ** 2)))
    if rms > 0.85 * inlier_cut:
        return None
    rt_final = r_top + dr * (r_top / r_base)
    top_pt = principal + g * b
    u_top, v_top = lens.native(top_pt)
    margin = 1.05 * rt_final
    if not (margin <= u_top < fw - margin and margin <= v_top < fh - margin):
        return None
    return _project_cap(lens, plane, principal, g * b, rt_final, count, rms)


def measured_tops(frame, labels, lens, scale, plane, *, rim=None, small=None):
    """Yield class, cap and silhouette area for independently verified solids."""
    if plane is None or plane.depth - plane.top <= 65.0:
        return
    r0 = 15.0 * plane.focal * scale / (plane.depth - plane.top)
    if r0 < 4:
        return
    # Open BEFORE closing. Otherwise the nearby 53/58 mm ink strokes
    # merge with the body and can even engulf an entire row of targets.
    # Cap the opening kernel so large 1080p hover caps (r0 ~ 43 px) are
    # not eroded below the area gate when oblique flanks are shaded.
    size = min(11, max(3, 2 * round(0.16 * r0) + 1))
    # Separable RECT kernels are ~5x faster than ELLIPSE on RK3588 (~9 ms vs 46 ms
    # across per-class masks) and are only used for coarse contour seeding.
    op = cv2.getStructuringElement(cv2.MORPH_RECT, (size, size))
    cl = cv2.getStructuringElement(cv2.MORPH_RECT, (size + 2, size + 2))
    any_fg = cv2.compare(labels, 0, cv2.CMP_GT)
    if small is None:
        small = cv2.resize(frame, (labels.shape[1], labels.shape[0]))
    # Clipped specular highlights have no recoverable chroma. Prevent
    # warm white clipping from joining a pale object to the printed mat.
    # If a quantized white gain has flooded the frame, remove the
    # bright background from the coarse seed but retain the raw LAB vote.
    floor = 155 if cv2.countNonZero(any_fg) > 0.40 * any_fg.size else 191
    glare = cv2.inRange(small, (floor,) * 3, (255, 255, 255))
    h, w = labels.shape
    min_px = max(25, int(1.15 * r0 * r0))
    class_counts = np.bincount(labels.ravel(), minlength=7)
    # Extract contours per colour class so a stray shadow or adjacent object
    # of another class can never swallow a target puck's contour.
    # For Black (c5), use a smaller 5x5 open kernel + include adjacent dark-grey
    # unlabeled pixels (gray < 105) so bright overhead ceiling glare on the flat
    # top face cannot erode the ~11 px black flank ring below the area threshold.
    # When the turntable rim is known, mask out background clutter outside the disk
    # before morphology so a bottom puck can never merge with chassis wheels/wires.
    op_dark = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
    gray_small = None
    rim_mask = rim_inner = None
    if rim is not None:
        ru, rv, rr = rim
        rc = (round(ru * scale), round(rv * scale))
        rim_mask = np.zeros((h, w), np.uint8)
        cv2.circle(rim_mask, rc, max(1, round(1.14 * rr * scale)), 255, -1)
        rim_inner = np.zeros((h, w), np.uint8)
        cv2.circle(rim_inner, rc, max(1, round(0.99 * rr * scale)), 255, -1)
    contours = []
    for target_cid in range(1, 7):
        if int(class_counts[target_cid]) < min_px:
            continue
        cmask = cv2.compare(labels, target_cid, cv2.CMP_EQ)
        if target_cid == 5:
            if gray_small is None:
                gray_small = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
            dark_glare = cv2.bitwise_and(
                cv2.compare(labels, 0, cv2.CMP_EQ),
                cv2.compare(gray_small, 105, cv2.CMP_LT),
            )
            if rim_inner is not None:
                dark_glare = cv2.bitwise_and(dark_glare, rim_inner)
            cmask = cv2.bitwise_or(cmask, dark_glare)
            if rim_mask is not None:
                cmask = cv2.bitwise_and(cmask, rim_mask)
            cmask = cv2.subtract(cmask, glare)
            cmask = cv2.morphologyEx(cmask, cv2.MORPH_OPEN, op_dark)
            cmask = cv2.morphologyEx(cmask, cv2.MORPH_CLOSE, cl)
        else:
            if rim_mask is not None:
                cmask = cv2.bitwise_and(cmask, rim_mask)
            cmask = cv2.subtract(cmask, glare)
            cmask = cv2.morphologyEx(cmask, cv2.MORPH_OPEN, op)
            cmask = cv2.morphologyEx(cmask, cv2.MORPH_CLOSE, cl)
        for c in cv2.findContours(cmask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
            contours.append((target_cid, c))
    emitted = []
    dedup_r2 = (0.45 * r0 / scale) ** 2
    for target_cid, cnt in contours:
        x, y, a, b = cv2.boundingRect(cnt)
        if (
            min(x, y) < 2
            or x + a >= w - 1
            or y + b >= h - 1
            or min(a, b) < 1.25 * r0
            or max(a, b) > 7.5 * r0
            or len(cnt) < 9
        ):
            continue
        area = cv2.contourArea(cnt)
        if area < 1.35 * r0 * r0 or area > 0.93 * a * b:
            continue
        if rim is not None:
            u, v, r = rim
            d = (cnt.reshape(-1, 2) + 0.5) / scale - 0.5 - [u, v]
            if (d * d).sum(axis=1).max() >= (1.16 * r - 2.0 / scale) ** 2:
                continue
        cap = None
        dark = False
        if target_cid == 5:
            # On coaxial/hover matte black pucks, the 360-deg outer black-vs-white
            # frustum silhouette is subpixel-stable (~0.6 px) whereas low-contrast
            # inner black-on-black cap fits jitter ±12 px from frame to frame.
            cap = _dark_frustum_cap(frame, cnt, labels, lens, scale, plane)
            dark = cap is not None
        if cap is None:
            for seed in _cap_seeds(cnt, lens, scale, plane):
                cap = refine_top(frame, lens, plane, seed)
                dark = cap is None
                if dark:
                    cap = _dark_pair(frame, lens, plane, seed)
                if cap is not None:
                    break
        if cap is None:
            continue
        # Require solid, unfilled evidence throughout the actual top. This
        # rejects ink rings and striped wheels even after morphology.
        level = lens.points(cap.native)
        probes = lens.native(
            level + _DIR[:, None, :] * (cap.radius * np.arange(0.1, 0.96, 0.1))[:, None]
        )
        q = ((probes + 0.5) * scale).astype(int)
        ids = labels[q[..., 1], q[..., 0]]
        counts = np.bincount(ids.ravel(), minlength=7)
        cid = 1 + int(counts[1:].argmax())
        if counts[cid] < 0.72 * ids.size or np.count_nonzero(ids[:, -3:-1] == cid) < 60:
            # Overhead ceiling glare on a flat black cap raises L* to ~45-55 while the
            # conical body stays jet black (class 5). Confirm uniform achromatic grey
            # top + solid black frustum contour; ink rings and wheels fail std/L gates.
            roi_mask = np.zeros((b, a), np.uint8)
            cv2.drawContours(roi_mask, [cnt - [x, y]], -1, 1, -1)
            cnt_ids = labels[y : y + b, x : x + a][roi_mask > 0]
            min_c5 = 0.42 if dark else 0.55
            if float(np.count_nonzero(cnt_ids == 5)) < min_c5 * max(1, cnt_ids.size):
                continue
            from .color_lab import white_balance, _lab

            wb_small = white_balance(small)
            top_lab = _lab(wb_small[q[..., 1], q[..., 0]].reshape(-1, 3))
            top_L = top_lab[:, 0]
            top_C = np.hypot(top_lab[:, 1], top_lab[:, 2])
            max_L = 66.0 if dark else 58.0
            max_C = 16.0 if dark else 13.5
            max_std = 16.0 if dark else 11.0
            if (
                float(np.percentile(top_L, 90)) > max_L
                or float(np.median(top_C)) > max_C
                or float(np.std(top_L)) > max_std
            ):
                continue
            cid = 5
        if dark and cid != 5:
            continue
        nx, ny = cap.native
        if any((nx - ox) ** 2 + (ny - oy) ** 2 < dedup_r2 for ox, oy in emitted):
            continue
        emitted.append((nx, ny))
        yield cid, cap, area / (scale * scale)
