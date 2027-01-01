"""Subpixel gradient edges and concentric least squares in level coordinates."""

from dataclasses import dataclass
from functools import lru_cache
import math
import numpy as np
import cv2

from .optics_undistort import IDENTITY


@lru_cache(maxsize=10)
def rays(count):
    a = (np.arange(count) + 0.31) * (2.0 * np.pi / count)
    return np.column_stack((np.cos(a), np.sin(a)))


def circle(points, weights=None):
    """Geometric Gauss-Newton circle with explicit rejection of degenerate arcs."""
    p = np.asarray(points, np.float64).reshape(-1, 2)
    if len(p) < 6 or not np.isfinite(p).all():
        raise ValueError("not enough circle observations")
    c = p.mean(axis=0)
    xy = p - c
    a = np.column_stack((2 * xy, np.ones(len(xy))))
    b = np.einsum("ij,ij->i", xy, xy)
    w = np.sqrt(np.asarray(weights)) if weights is not None else np.ones(len(p))
    ans, _, rank, _ = np.linalg.lstsq(a * w[:, None], b * w, rcond=None)
    if rank != 3:
        raise ValueError("degenerate circle")
    c += ans[:2]
    radius = np.sqrt(max(0.0, ans[2] + ans[:2] @ ans[:2]))
    for _ in range(3):
        xy = p - c
        d = np.hypot(xy[:, 0], xy[:, 1])
        e = d - radius
        a[:, :2] = xy / np.maximum(1e-8, d[:, None])
        robust = w * np.minimum(1.0, 1.0 / np.maximum(0.01, abs(e)))
        delta = np.linalg.lstsq(a * robust[:, None], e * robust, rcond=None)[0]
        c += delta[:2]
        radius += delta[2]
        if np.max(abs(delta)) < 1e-5:
            break
    return c, float(radius)


def gradients(frame, origin, radii, dirs, lens=IDENTITY):
    """Bilinear samples, no whole-frame undistortion. One row per directed ray."""
    pt = np.asarray(origin) + dirs[:, None, :] * radii[None, :, None]
    uv = lens.native(pt).astype(np.float32)
    pix = cv2.remap(frame, uv, None, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    if pix.ndim == 3:
        pix = cv2.cvtColor(pix, cv2.COLOR_BGR2GRAY)
    pix = cv2.GaussianBlur(pix, (3, 1), 0.6).astype(np.float32)
    grad = pix[:, 2:] - pix[:, :-2]
    valid = (
        (uv[:, 1:-1, 0] >= 2.0)
        & (uv[:, 1:-1, 0] < frame.shape[1] - 2.0)
        & (uv[:, 1:-1, 1] >= 2.0)
        & (uv[:, 1:-1, 1] < frame.shape[0] - 2.0)
    )
    grad[~valid] = 0.0
    return grad


def peak_subpixel(strength, index):
    """Parabola through the extremum and its two adjacent gradient samples."""
    q = np.arange(len(strength)).reshape((-1,) + (1,) * (index.ndim - 1))
    left, mid, right = (strength[q, index + i] for i in (-1, 0, 1))
    d = np.clip(0.5 * (right - left) / np.maximum(1.0e-6, 2 * mid - left - right), -0.5, 0.5)
    return index + d, mid


# GCCAR-STK-01-A3S specifies stroke centre lines, *not* the black bounding
# boxes. The actual vector paths have diameters 53,58,65,75,85,95 mm.


@dataclass(frozen=True)
class RingFit:
    level: np.ndarray
    rms: float
    coverage: float
    solid_bands: int
    dashed_bands: int
    solid5: float
    dashed6: float
    diameters: tuple
    first_pass: np.ndarray
    support: int
    # A five-solid legacy board has no dashed measurements at all.
    legacy: bool = False


@dataclass(frozen=True)
class _Sampling:
    dirs: np.ndarray
    nodes: np.ndarray
    basis: np.ndarray
    count: int
    step: float


@lru_cache(maxsize=32)
def _sampling(count, intervals):
    theta = (np.arange(count) + 0.31) * (2.0 * np.pi / count)
    # Break synchronism with equally spaced dashes. Opposite rays stay paired.
    theta += 0.18 * (2.0 * np.pi / count) * np.sin(theta * 14)
    dirs = np.column_stack((np.cos(theta), np.sin(theta)))
    radii = np.linspace(0.54, 1.05, intervals + 1)
    # Cubic interpolation of the *projection*, never of image intensities.
    # This avoids allocating a full undistortion image or N OpenCV Jacobians.
    t = np.cos((np.arange(4) + 0.5) * math.pi / 4.0) * 0.255 + 0.795
    basis = np.vander(radii, 4) @ np.linalg.inv(np.vander(t))
    return _Sampling(
        dirs,
        dirs[:, None, :] * t[None, :, None],
        np.ascontiguousarray(basis, np.float32),
        intervals + 1,
        0.51 / intervals,
    )


def _polar(frame, centers, radius, lens, sampling, *, raw=False):
    """Two independent signed channels on native pixel rays, including tilt."""
    m = sampling
    control = centers[:, None, None, :] + radius * m.nodes
    uv = lens.native(control)
    grids = m.basis @ uv.reshape(-1, 4, 2).astype(np.float32)
    # Every sample is in the requested annulus. Invalid samples never cause
    # a synthetic black edge along the frame boundary or bottom exclusion.
    lines = cv2.remap(frame, grids, None, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    if frame.ndim == 3:
        lines = cv2.cvtColor(lines, cv2.COLOR_BGR2GRAY)
    signed = cv2.Sobel(lines, cv2.CV_16S, 1, 0, ksize=1)
    signed = signed.reshape(len(centers), len(m.dirs), -1)
    pair = np.maximum(-signed, 0), np.maximum(signed, 0)
    return (*pair, lines.reshape(signed.shape)) if raw else pair


def _parabola(left, mid, right):
    return np.clip(0.5 * (right - left) / np.maximum(1.0, 2 * mid - left - right), -0.5, 0.5)


def _offset(dirs, values, weights, *, cut, rounds):
    """Huber IRLS for e_ij = dx cos(t_i) + dy sin(t_i) + dr_j.

    Each row in values belongs to one measured polarity of one band. Eliminate
    its free intercept (radius) before solving the common 2x2 normal system.
    """
    ux, uy = dirs.T
    w = weights
    for n in range(rounds):
        tot = np.maximum(w.sum(axis=-1), 1.0e-8)
        mx, my, mu = (w @ ux) / tot, (w @ uy) / tot, (w * values).sum(axis=-1) / tot
        wx, wy = w * (ux - mx[..., None]), w * (uy - my[..., None])
        aa = (wx @ ux).sum(axis=-1)
        ab = (wx @ uy).sum(axis=-1)
        bb = (wy @ uy).sum(axis=-1)
        a = (wx * values).sum(axis=(-2, -1))
        b = (wy * values).sum(axis=(-2, -1))
        det = aa * bb - ab * ab
        if np.any(det <= 1.0e-7):
            raise ValueError("angular support is singular")
        dx, dy = (bb * a - ab * b) / det, (aa * b - ab * a) / det
        radii = mu - mx * dx[..., None] - my * dy[..., None]
        pred = dx[..., None] * ux + dy[..., None] * uy
        residual = values - radii[..., None] - pred[..., None, :]
        if n + 1 < rounds:
            w = weights * np.minimum(1.0, cut / np.maximum(0.001, abs(residual)))
    rms = np.sqrt((w * residual**2).sum(axis=(-2, -1)) / w.sum(axis=(-2, -1)))
    return np.stack((dx, dy), axis=-1), radii, rms


@lru_cache(maxsize=20)
def _offset_grid(count, reach):
    # A bounded 2-D consensus grid. For opposite rays the signed change of
    # radius is reversed, cancelling unknown line width and common scale.
    xy = np.mgrid[-reach : reach + 1 : 2, -reach : reach + 1 : 2].reshape(2, -1).T
    xy = xy[np.einsum("ij,ij->i", xy, xy) <= reach * reach]
    dirs = _sampling(count, 64).dirs
    dr = np.rint(xy @ dirs.T).astype(np.int32)
    return dr


@lru_cache(maxsize=32)
def _edge_models(intervals):
    """Pixel offsets into same-polarity channels of strong continuous lines."""
    models = []
    dm = 0.51 / intervals
    # Do not assume a constant radial pitch. Include a tolerance for the
    # 86-88 mm centreline variant, but never compare this stroke to 95 mm.
    for diameters, sign in (
        ((53.0, 65.0, 85.0), 1.0),
        ((53.0, 65.0, 88.0), 1.0),
        ((53.0, 67.0, 87.0), 1.0),
        ((53.0, 70.0, 87.0), 1.0),
        ((61.0, 78.0, 95.0), 1.0),
        ((61.0, 78.0, 95.0), -1.0),
    ):
        for ratio in (1.0, 0.974, 1.026):
            lines = np.array(diameters) * ratio
            positions = np.r_[lines - sign * 1.6, lines + sign * 1.6]
            models.append(np.rint((positions / 95.0 - 0.54) / dm).astype(np.int32))
    return np.array(models)


def _wide(gneg, gpos, radius, m):
    """Consensus from *individual* extrema over a wide capture range.

    Match each ray independently to the signed continuous strokes. A
    displacement candidate makes opposite shifts on opposite rays. Vote
    on this 2-D displacement before pooling observations across directions.
    """
    step = m.step * radius
    reach = min(26, int(math.ceil(15.0 / step)))
    dr = _offset_grid(len(m.dirs), reach)
    span = reach * 2 + 5
    slides = np.arange(-reach - 2, reach + 3)
    offsets = dr + reach + 2 + np.arange(len(m.dirs)) * span
    # Exclude weak local maxima, smooth *after* selecting individual peaks.
    data = np.vstack((gneg, gpos))
    peak = (data[:, 1:-1] >= data[:, :-2]) & (data[:, 1:-1] > data[:, 2:])
    peaks = np.zeros_like(data, np.float32)
    peaks[:, 1:-1] = np.where(peak, data[:, 1:-1], 0.0)
    peaks = cv2.GaussianBlur(peaks, (7, 1), 1.32).reshape(2, -1, m.count)
    model = _edge_models(m.count - 1)
    score = np.zeros((len(model), len(m.dirs), span), np.float32)
    for part in range(6):
        index = model[:, part, None] + slides
        weights = peaks[part // 3][:, np.clip(index, 0, m.count - 1)]
        score += (weights * ((index > 0) & (index < m.count - 1))).transpose(1, 0, 2)
    # Directions are estimated on a 2-pixel grid. Only the strongest
    # physically distinct models need subsequent subpixel phase refinement.
    best = None
    for row in score:
        merit = row.ravel()[offsets].sum(axis=1)
        pick = merit.argmax()
        if best is None or merit[pick] > best[0]:
            best = merit[pick], dr[pick], row
    _, predicted, row = best
    centre = predicted + reach + 2
    rays = np.arange(len(m.dirs))
    idx = row[rays[:, None], centre[:, None] + np.arange(-1, 2)].argmax(axis=-1) + centre - 1
    mag = row[rays, idx]
    frac = _parabola(row[rays, idx - 1], mag, row[rays, idx + 1])
    weight = np.where(mag > max(6.0, 0.25 * float(mag.max())), 1.0, 0.0)
    delta, _, _ = _offset(
        m.dirs, ((idx + frac - reach - 2) * step)[None], weight[None], cut=0.75, rounds=3
    )
    return delta


def _initial(gneg, gpos, radius, m):
    """Fit real, high-coverage third-stroke extrema before profile averaging."""
    step = radius * m.step
    lo = max(2, round((0.609 - 0.54) / m.step))
    hi = min(m.count - 2, round((0.738 - 0.54) / m.step))
    # Inner white -> black edge. An entire ray falling into a gap has
    # zero weight. Separate polarities cannot cancel or swap signs.
    idx = gneg[:, :, lo:hi].argmax(axis=2) + lo
    flat = idx + np.arange(idx.size).reshape(idx.shape) * m.count
    data = gneg.ravel()
    a, b, c = data[flat - 1], data[flat], data[flat + 1]
    ok = (b > np.maximum(10, b.max(axis=1, keepdims=True) * 0.21)) & (a <= b) & (b >= c)
    valid = ok.sum(axis=1) >= 0.75 * len(m.dirs)
    out = np.zeros((len(gpos), 2))
    if valid.any():
        obs = (idx + _parabola(a, b, c)) * step
        delta, _, rms = _offset(
            m.dirs, obs[valid, None], ok[valid, None].astype(float), cut=1.0, rounds=3
        )
        out[valid] = delta
        valid[valid] = rms < 0.47
    for i in np.flatnonzero(~valid):
        out[i] = _wide(gneg[i], gpos[i], radius, m)
    if np.max(abs(out)) > 16.0 or not np.isfinite(out).all():
        raise ValueError("coarse seed beyond radial capture range")
    return out


def _templates(gneg, gpos, m):
    """Locate signed peaks after correction. Pair two sides of one stroke."""
    profiles = np.stack((gneg.mean(axis=1), gpos.mean(axis=1)), axis=1)
    peak = (profiles > np.roll(profiles, 1, axis=2)) & (profiles >= np.roll(profiles, -1, axis=2))
    cutoff = np.maximum(6.0, profiles.max(axis=(1, 2)) * 0.15)
    evidence = np.where(peak & (profiles >= cutoff[:, None, None]), profiles, 0.0)
    items = []
    for i, channels in enumerate(evidence):
        # R3 and R5 have unbroken ink even when a 50 mm base covers R1.
        cad = (
            channels[0, round(0.30 / m.step) : round(0.393 / m.step)].max(initial=0) > 0
            and channels[1, round(0.34 / m.step) : round(0.425 / m.step)].max(initial=0) > 0
        )
        if cad:
            # The original PDF is not uniformly pitched. On other prints,
            # classify the middle solid stroke by its strongest negative
            # transition. This only assigns windows. Both edges, their
            # width and the diameter are measured anew from this frame.
            lo, hi = round(0.105 / m.step), round(0.200 / m.step)
            inner = (lo + int(channels[0, lo:hi].argmax())) * m.step + 0.54
            if inner > 66.8 / 95.0:
                centres = (53.0, 61.4, 69.8, 78.2, 86.6, 95.0)
            elif inner > 64.5 / 95.0:
                centres = (53.0, 60.0, 67.0, 77.0, 87.0, 95.0)
            else:
                centres = (53.0, 58.0, 65.0, 75.0, 85.0, 95.0)
            polarity = (0, 1)
        else:
            centres = (61.0, 78.0, 95.0)
            # The outermost edge distinguishes negative-film test charts.
            sign = int(np.argmax(channels[:, round(0.461 / m.step) :].argmax(axis=1)))
            polarity = (1 - sign, sign)
        # Identify edges by the measured position in each polarity channel.
        # One channel rarely sees the 53 mm inner transition right at the
        # 0.54 limit. Its opposite edge can still contribute independently.
        values = []
        for band, diam in enumerate(centres):
            for side, channel in enumerate(polarity):
                mid = ((diam + (-1.6 if side == 0 else 1.6)) / 95.0 - 0.54) / m.step
                half = (0.025 if cad and band < 2 else (0.043 if cad else 0.069)) / m.step
                lo = max(1, math.ceil(mid - half))
                hi = min(m.count - 1, math.floor(mid + half) + 1)
                if hi <= lo:
                    continue
                p = int(channels[channel, lo:hi].argmax()) + lo
                if channels[channel, p]:
                    values.append((band, side, channel, p))
        if len(values) < 4:
            raise ValueError("missing concentric edge pairs")
        items.append((cad, values))
    return items


def _joint(gneg, gpos, lines, m, radius):
    """Narrow, polarity-locked pass on the re-centred native image."""
    templates = _templates(gneg, gpos, m)
    count, angles, n = gneg.shape
    packed = np.zeros((count, 12, 4), int)
    for i, (_, rows) in enumerate(templates):
        packed[i, : len(rows)] = rows
    band, side, chan, k = packed.transpose(2, 0, 1)
    data = np.stack((gneg, gpos), axis=1).ravel()
    base = (np.arange(count)[:, None] * 2 + chan) * angles * n + k
    index = base[:, :, None] + np.arange(angles) * n
    mid = data[index]
    l, r = data[index - 1], data[index + 1]
    ix = (r > mid).astype(np.int32) - (l > mid).astype(np.int32)
    p = index + ix
    a, b, c = data[p - 1], data[p], data[p + 1]
    amp = np.maximum(10, b.max(axis=2, keepdims=True) * 0.20)
    use = (k[:, :, None] > 0) & (b > amp) & (b >= a) & (b >= c)
    loc = ((k[:, :, None] + ix + _parabola(a, b, c)) * m.step + 0.54) * radius
    coverage = use.mean(axis=2)
    quadrants = (use.reshape(count, 12, 4, -1).sum(axis=3) >= 2).sum(axis=2)
    cad = np.array([x[0] for x in templates])
    dash = ((band % 2) == 1) & cad[:, None]
    keep = (coverage >= np.where(dash, 0.28, 0.55)) & (quadrants >= 3)
    if np.any(keep.sum(axis=1) < 4):
        raise ValueError("insufficient signed angular coverage")
    quality = coverage * np.where(dash, 0.45, 1.0)
    # At the fixed inner cut the one-sided derivative on the first inner
    # edge is censored. Its outer partner remains a full-weight constraint.
    quality[(band == 0) & (side == 0) & (k <= 2)] *= 0.08
    weights = (quality * keep)[:, :, None] * use
    # Specular light lifts the ink floor even before saturation. Reject its
    # sector across *all* strokes to remove signed gradient bias under glare.
    for i, (physical, rows) in enumerate(templates):
        if not physical:
            continue
        peaks = {}
        for j, (index, which, _, _) in enumerate(rows):
            if not index % 2 and keep[i, j]:
                peaks.setdefault(index, {})[which] = k[i, j]
        ink = [
            lines[i, :, max(0, p[0] - 1) : p[1] + 2].min(axis=1)
            for p in peaks.values()
            if len(p) == 2 and p[1] > p[0]
        ]
        if len(ink) < 2:
            continue
        floor = np.stack(ink).astype(np.float32)
        rise = (floor - np.median(floor, axis=1, keepdims=True)).max(axis=0)
        clean = rise < max(13.0, 0.115 * float(np.median(lines[i].max(axis=1))))
        if clean.mean() < 0.55:
            raise ValueError("inadequate unsaturated sectors")
        guarded = weights[i] * clean
        # Retain a band only when sufficiently sampled after the mask.
        enough = (guarded > 0).sum(axis=1) >= angles * 0.13
        keep[i] &= enough
        weights[i] = guarded * enough[:, None]
    delta, sizes, rms = _offset(m.dirs, loc, weights, cut=0.22, rounds=3)
    if np.any(rms > 0.55) or np.any(abs(delta) > 1.7):
        raise ValueError("inconsistent subpixel bands")
    out = []
    for i, (physical, rows) in enumerate(templates):
        observed = {}
        for j, (index, which, _, _) in enumerate(rows):
            if keep[i, j]:
                observed.setdefault(index, {})[which] = float(sizes[i, j])
        full, broken = 0, 0
        sizes_px = []
        d5, d6 = 0.0, 0.0
        for number, pair in sorted(observed.items()):
            if len(pair) == 2:
                width = pair[1] - pair[0]
                if not 0.010 * radius < width < max(0.065 * radius, 5.5):
                    raise ValueError("inconsistent stroke thickness")
                diameter = pair[0] + pair[1]
            elif number == 0 and physical:
                # Inner edge clipped by the search boundary or the object.
                # Do not manufacture an unobserved diameter.
                diameter = 0.0
            else:
                continue
            if physical and number % 2:
                broken += 1
            else:
                full += 1
            if physical and number == 4:
                d5 = diameter
            if physical and number == 5:
                d6 = diameter
            if diameter:
                sizes_px.append(diameter)
        if full < 2 or (physical and not d5) or (not physical and full < 3):
            raise ValueError("too few distinct complete rings")
        out.append(
            (
                delta[i],
                float(rms[i]),
                float(coverage[i, keep[i]].mean()),
                full,
                broken,
                d5,
                d6,
                tuple(sizes_px),
                int((weights[i] > 0).sum()),
                not physical,
            )
        )
    return out


def refine_many(frame, seeds, radius, *, lens=IDENTITY, rays_count=144, separations=None):
    """Fit one or three targets simultaneously, in distortion-free level px."""
    centers = np.asarray(seeds, np.float64).reshape(-1, 2)
    if (
        not 60 <= rays_count <= 768
        or rays_count % 4
        or not 12.0 <= radius <= 600.0
        or not len(centers)
        or not np.isfinite(centers).all()
    ):
        raise ValueError("invalid radial search")
    radius = float(radius)
    m = _sampling(min(rays_count, 72), max(48, round(radius * 0.51 / 0.81)))
    first = centers + _initial(*_polar(frame, centers, radius, lens, m), radius, m)
    # Pitch is measured from the independently aligned centres before the
    # final pass. Eligibility windows never substitute for measured radii.
    if len(centers) in (2, 3):
        observed_radius = (
            math.dist(first[0], first[-1]) * 47.5 / (150.0 * (separations or len(centers) - 1))
        )
        if abs(observed_radius - radius) < 0.075 * radius:
            radius = observed_radius
    m = _sampling(rays_count, max(48, round(radius * 0.51 / 0.81)))
    rows = _joint(*_polar(frame, first, radius, lens, m, raw=True), m, radius)
    return tuple(RingFit(p + v[0], *v[1:8], p, v[8], v[9]) for p, v in zip(first, rows))


def concentric(frame, seed, radius, *, lens=IDENTITY, rays_count=72):
    """Backward compatible single-centre API. Return measured centreline radii."""
    (hit,) = refine_many(frame, [seed], radius, lens=lens, rays_count=max(60, 4 * (rays_count // 4)))
    return hit.level, np.asarray(hit.diameters) * 0.5, hit.rms


def refine_ring(frame, ellipse, lens):
    """An ellipse on solid number five seeds the outer dashed measurement."""
    theta = math.radians(ellipse.angle_deg)
    c, s = math.cos(theta), math.sin(theta)
    points = ellipse.center + (rays(24) * np.asarray(ellipse.axes) * 0.5) @ np.array([[c, s], [-s, c]])
    center, solid_radius = circle(lens.points(points))
    (hit,) = refine_many(frame, [center], solid_radius / 0.91, lens=lens)
    return lens.native(hit.level), hit.rms
