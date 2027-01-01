"""Half-resolution concentric gradient votes for GCCAR-STK-01-A3S.

All coordinates here refer to the 1:2 area sample. Only the accumulator is
binned. Every vote starts on a measured Scharr gradient. No quarter-size
source, object detector, glyph classifier or hard contour-count cut-off.
"""

from __future__ import annotations

from functools import lru_cache
from typing import NamedTuple

import cv2
import numpy as np


class Seed(NamedTuple):
    x: float
    y: float
    radius: float
    energy: float
    support: int


def thumbnail(frame, bottom):
    """Crop before filtering. A 2x2 area sample keeps the half-pixel phase."""
    h, w = bottom & -2, frame.shape[1] & -2
    if min(w, h) < 32:
        raise ValueError("empty ring ROI")
    half = cv2.resize(frame[:h, :w], (w // 2, h // 2), interpolation=cv2.INTER_LINEAR)
    return cv2.cvtColor(half, cv2.COLOR_BGR2GRAY)


@lru_cache(maxsize=32)
def _directions(lo, hi):
    theta = (np.arange(24) + 0.27) * (2.0 * np.pi / 24)
    r = np.arange(max(2.0, lo - 2.0), hi + 4.0, 1.0)
    return np.ascontiguousarray(
        np.column_stack((np.cos(theta), np.sin(theta)))[:, None, :] * r[None, :, None], dtype=np.float32
    ), r


def validate(gray, centres, lo, hi, *, lens=None):
    """At least three distinct outward transitions across three quadrants.

    A straight edge or an isolated fastener cannot provide this evidence.
    Test each ray independently, allowing the outer dashed arcs to disappear.
    """
    if not len(centres):
        return []
    dirs, r = _directions(lo, hi)
    if lens is not None and lens.enabled:
        # With only three solid rings left, losing the innermost transition
        # rejects an otherwise valid target. Project the level-scale interval
        # into the half image instead of applying it as a native pixel radius.
        points = lens.points(np.asarray(centres) * 2.0 + 0.5)
        samples = lens.native(points[:, None, None, :] + dirs[None] * 2.0)
        maps = ((samples - 0.5) * 0.5).astype(np.float32)
    else:
        maps = dirs[None] + np.asarray(centres, np.float32)[:, None, None, :]
    lines = cv2.remap(
        gray, maps.reshape(-1, len(r), 2), None, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE
    ).reshape(maps.shape[:-1])
    g = np.subtract(lines[:, :, 2:], lines[:, :, :-2], dtype=np.int16)
    # Local contrast from the *same* ray. Never let white glare in one
    # quadrant set the threshold on the shadowed side of a different target.
    amp = abs(g)
    threshold = np.maximum(8, amp.max(axis=2, keepdims=True) // 4)
    pk = (
        (amp[:, :, 1:-1] > amp[:, :, :-2])
        & (amp[:, :, 1:-1] >= amp[:, :, 2:])
        & (amp[:, :, 1:-1] >= threshold)
    )
    strong = np.maximum((pk & (g[:, :, 1:-1] > 0)).sum(axis=2), (pk & (g[:, :, 1:-1] < 0)).sum(axis=2))
    votes = strong >= 3
    valid = (votes.sum(axis=1) >= 10) & ((votes.reshape(-1, 4, 6).sum(axis=2) >= 2).sum(axis=1) >= 3)
    out = []
    for i in np.flatnonzero(valid):
        # A robust percentile of the last peak. The precision pass obtains
        # scale independently from the level-space centre pitch.
        last = len(r) - 3 - np.argmax(pk[i, :, ::-1], axis=1)
        radius = np.partition(r[last[votes[i]]], int(0.6 * votes[i].sum()))[int(0.6 * votes[i].sum())]
        x, y = centres[i]
        out.append(
            Seed(
                float(x),
                float(y),
                float(radius),
                float(np.minimum(strong[i], 6).sum()),
                int(votes[i].sum()),
            )
        )
    return sorted(out, key=lambda s: -s.energy)


@lru_cache(maxsize=4)
def _level_grid(lens, w, h):
    """Sparse inverse-Brown lattice at 32 native-pixel intervals.

    This is a LUT for *voter coordinates*, not a decimated image. A gradient
    is a covector. Transport by the inverse transpose of the native-to-level
    Jacobian, omitting its scalar determinant since normals are normalized.
    """
    y, x = np.mgrid[-1 : h // 16 + 3, -1 : w // 16 + 3]
    uv = np.stack((x, y), axis=2) * 32.0 + 0.5
    level = (lens.points(uv) - 0.5) * 0.5
    dy, dx = np.gradient(level, 16.0, axis=(0, 1))
    transform = np.stack([dy[:, :, 1], -dx[:, :, 1], -dy[:, :, 0], dx[:, :, 0]], axis=2)
    # Coordinates outside this halo cannot contribute to a complete target.
    if not np.isfinite(level).all() or np.max(abs(level)) > max(w, h) * 4.0:
        raise ValueError("invalid edge rays in ring calibration")
    return level[1:-1, 1:-1].astype(np.float32), transform[1:-1, 1:-1].astype(np.float32)


def _level_normals(lens, w, h, pts, dx, dy):
    points, jac = _level_grid(lens, w, h)
    grid = pts.astype(np.float32).reshape(-1, 1, 2) * (1.0 / 16.0)
    pos = cv2.remap(points, grid, None, cv2.INTER_LINEAR).reshape(-1, 2)
    a, b, c, d = cv2.remap(jac, grid, None, cv2.INTER_LINEAR).reshape(-1, 4).T
    return pos, a * dx + b * dy, c * dx + d * dy


def search(gray, low_radius, high_radius, *, lens=None):
    """Bidirectional FRST in [0.50,1.12] of the physical outer radius.

    Bound the number of edge normals uniformly in scan order, never by a
    prefix. This keeps lower-frame clutter from starving the upper targets.
    """
    h, w = gray.shape
    lo, hi = max(3.0, 0.50 * low_radius), min(min(w, h) * 0.5, 1.12 * high_radius)
    if hi - lo < 4:
        return []
    gx = cv2.Scharr(gray, cv2.CV_16S, 1, 0)
    gy = cv2.Scharr(gray, cv2.CV_16S, 0, 1)
    # Cheap L1 prescreening followed by exact Euclidean normalization.
    mag = cv2.addWeighted(
        cv2.convertScaleAbs(gx, alpha=1.0 / 16), 0.75, cv2.convertScaleAbs(gy, alpha=1.0 / 16), 0.75, 0.0
    )
    # Local texture and glare cannot suppress gradients in other tiles.
    limits = np.empty_like(mag)
    for row in range(3):
        for col in range(4):
            ys = slice(h * row // 3, h * (row + 1) // 3)
            xs = slice(w * col // 4, w * (col + 1) // 4)
            tile = mag[ys, xs][::4, ::4].ravel()
            k = int(0.93 * len(tile))
            limits[ys, xs] = min(90, max(8, int(0.48 * np.partition(tile, k)[k])))
    limit = limits
    from . import frst_bins

    pts = frst_bins.samples(mag, limit)
    if pts is not None and not len(pts):
        return []
    if pts is None:
        xy = cv2.findNonZero(cv2.compare(mag, limit, cv2.CMP_GT))
        if xy is None or len(xy) < 80:
            return []
        pts = xy.reshape(-1, 2)[:: max(1, (len(xy) + 3599) // 3600)]
    x, y = pts.T
    dx, dy = gx[y, x].astype(np.float32), gy[y, x].astype(np.float32)
    level = lens is not None and lens.enabled
    if level:
        pts, dx, dy = _level_normals(lens, w, h, pts, dx, dy)
    norm = np.maximum(cv2.magnitude(dx, dy).ravel(), 1.0e-5)
    dx /= norm
    dy /= norm
    # One accumulator cell spans 3 half-image pixels. The padded halo
    # ensures out-of-frame votes cannot wrap across rows.
    bins = 3
    pad = int(hi // bins) + 3
    extra = int(hi // bins) if level else 0
    bw, bh = w // bins + 2 * (pad + extra) + 1, h // bins + 2 * (pad + extra) + 1
    rr = np.linspace(lo, hi, max(4, 1 + int((hi - lo) / 4.0)), dtype=np.float32)
    rr = np.concatenate((rr, -rr))[:, None] / bins
    pos = pts.astype(np.float32).T / bins + (pad + extra + 0.5)
    if level:
        inside = (pos[0] >= pad) & (pos[0] < bw - pad) & (pos[1] >= pad) & (pos[1] < bh - pad)
        pos, dx, dy = pos[:, inside], dx[inside], dy[inside]
    accum = frst_bins.votes(pos, dx, dy, rr, bw, bh)
    if accum is None:
        xx = (pos[0] + rr * dx).astype(np.int32)
        yy = (pos[1] + rr * dy).astype(np.int32)
        flat = (yy * bw + xx).ravel()
        accum = np.bincount(flat, minlength=bw * bh).reshape(bh, bw)
    blurred = cv2.GaussianBlur(accum[pad:-pad, pad:-pad].astype(np.float32), (5, 5), 1.12)
    peaks = cv2.dilate(blurred, _NMS)
    hits = cv2.findNonZero(
        (
            cv2.compare(blurred, peaks, cv2.CMP_EQ)
            & cv2.compare(blurred, max(2.0, float(blurred.max()) * 0.21), cv2.CMP_GE)
        )
    )
    if hits is None:
        return []
    p = hits.reshape(-1, 2)
    top = p[np.argsort(-blurred[p[:, 1], p[:, 0]])[:10]]
    # The NMS cell spans several native pixels. Interpolate its peak on
    # each axis to avoid handing the radial pass a quantised starting point.
    ix = top[:, 0].clip(1, blurred.shape[1] - 2)
    iy = top[:, 1].clip(1, blurred.shape[0] - 2)
    z = blurred[iy, ix]

    def peak(a, b):
        return np.clip(0.5 * (b - a) / np.maximum(2.0 * z - a - b, 1.0e-6), -0.5, 0.5)

    sub = np.column_stack(
        (peak(blurred[iy, ix - 1], blurred[iy, ix + 1]), peak(blurred[iy - 1, ix], blurred[iy + 1, ix]))
    )
    seed = (top.astype(np.float32) + sub - extra) * bins
    if level:
        seed = (lens.native(seed * 2.0 + 0.5) - 0.5) * 0.5

    return validate(gray, seed, int(lo), int(hi + 0.5), lens=lens)


_NMS = np.ones((11, 11), np.uint8)
