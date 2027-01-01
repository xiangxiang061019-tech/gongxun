"""Independent camera for the GCCAR-STK-01-A3S regression.

The texture is Poppler's actual 406.4 dpi rendering, trimmed at the four
cut lines. Pixel (0,0) is centred at (1/32,1/32) mm, measured from the cut.
The renderer uses its own inverse Brown map, no detector projection functions.
"""

from __future__ import annotations

from functools import lru_cache
from hashlib import sha256
from pathlib import Path
from typing import NamedTuple
import math

import cv2
import numpy as np

from r1_vision.optics_undistort import Optics


CAD = Path(__file__).parent / "fixtures/cad/GCCAR-STK-01-A3S"
ORIGINAL = "9b233ea0c48d8374bdaff5771f2ef7d65db16f800055b86fca5bd79d74f35b43"
RASTER = "8e774dae66996fb42bd9aa59fc7bb28279b7f5f12d89fa4442e6c8c707886018"
SIZE = 1920, 1080
FX, FY, CX, CY = 970.0, 961.0, 949.3, 527.2
K = np.array([[FX, 0.0, CX], [0.0, FY, CY], [0.0, 0.0, 1.0]])
DIST = [-0.22, 0.06, 0.0, 0.0, 0.0]
INK_CENTRES = (26.5, 29.0, 32.5, 37.5, 42.5, 47.5)


class Scene(NamedTuple):
    bgr: np.ndarray
    lens: Optics
    native: np.ndarray
    level: np.ndarray
    yaw: float
    ppm: float


@lru_cache(1)
def paper():
    assert sha256(CAD.with_suffix(".pdf").read_bytes()).hexdigest() == ORIGINAL
    buf = CAD.with_suffix(".png").read_bytes()
    assert sha256(buf).hexdigest() == RASTER
    data = cv2.imdecode(np.frombuffer(buf, np.uint8), cv2.IMREAD_GRAYSCALE)
    assert data.shape == (2400, 6400)
    data.setflags(write=False)
    return data


def project(points, tilt):
    """Physical level coords in px, arbitrary leading dimensions."""
    a = math.radians(tilt)
    c, s = math.cos(a), math.sin(a)
    x, y = (np.asarray(points) - [CX, CY]).T / FX
    den = s * y + c
    u, v = x / den, (c * y - s) / den
    r2 = u * u + v * v
    k = 1.0 - 0.22 * r2 + 0.06 * r2 * r2
    return np.column_stack((FX * k * u + CX, FY * k * v + CY))


@lru_cache(3)
def camera(tilt):
    a = math.radians(tilt)
    c, s = math.cos(a), math.sin(a)
    lens = Optics(K, DIST, R=[[1.0, 0.0, 0.0], [0.0, c, s], [0.0, -s, c]], size=SIZE)
    v, u = np.ogrid[:1080, :1920]
    u, v = (u - CX) / FX, (v - CY) / FY
    r2 = u * u + v * v
    q = r2.copy()
    for _ in range(7):
        k = 1.0 - 0.22 * q + 0.06 * q * q
        q -= (q * k * k - r2) / (k * (k + q * (-0.44 + 0.24 * q)))
    k = 1.0 - 0.22 * q + 0.06 * q * q
    x = (CX + FX * u / (c * k - s * v)).astype(np.float32)
    y = (CY + FX * (c * v + s * k) / (c * k - s * v)).astype(np.float32)
    return lens, x, y


@lru_cache(1)
def mat():
    image = np.full((1080, 1920, 3), (200, 207, 211), np.uint8)
    cv2.putText(
        image,
        "GCCAR  K-318  PROCESSING   /   STORAGE  2026     08:46",
        (47, 103),
        cv2.FONT_HERSHEY_COMPLEX,
        1.86,
        (37, 35, 46),
        5,
        cv2.LINE_AA,
    )
    cv2.line(image, (34, 155), (1788, 132), (190, 70, 4), 24, cv2.LINE_AA)
    # Visible wire looms, two mecanum wheels, isolated screw heads and
    # 720 individual high contrast features. Do not pre-mask the input.
    for x in (190, 1710):
        cv2.ellipse(image, (x, 1103), (187, 229), 18, 0, 360, (32, 31, 30), -1, cv2.LINE_AA)
        for i in range(10):
            cv2.line(
                image, (x - 145 + 33 * i, 931), (x - 90 + 33 * i, 1032), (118, 112, 109), 14, cv2.LINE_AA
            )
    for j in range(6):
        cv2.ellipse(
            image,
            (940 + 32 * j, 1122),
            (240 + 42 * j, 210 + 5 * j),
            -6,
            180,
            342,
            (13 + 30 * j, 28, 170 - 16 * j),
            6,
            cv2.LINE_AA,
        )
    for row in range(8):
        for col in range(90):
            pos = (21 * col + 13, 939 + 18 * row)
            cv2.circle(image, pos, 7, (13, 16, 19), -1)
            cv2.circle(image, pos, 5, (229, 225, 213), -1)
    return image


def scene(
    seed=0,
    *,
    yaw=0.0,
    ppm=2.68,
    tilt=3.0,
    origin=(956.47, 557.13),
    digits=0.0,
    material=(),
    shadow=True,
    glint=True,
    diameter5=85.0,
    displacement=(0.0, 0.0),
    texture=True,
    supersample=3,
    noise=1.25,
):
    """Render 400 x 150 mm with text, wire and wheel edges in native pixels.

    digits=0 retains the as-printed inverted 3/2/1. Other angles rotate only
    the ink inside the blank areas. diameter5 changes only the fifth stroke,
    for sensitivity tests. The ground truth is projected independently.
    """
    lens, x, y = camera(tilt)
    rng = np.random.default_rng(seed)
    a = math.radians(yaw)
    c, s = math.cos(a), math.sin(a)
    mid = np.asarray(origin)
    level = mid + np.outer([-150.0, 0.0, 150.0], [c, s]) * ppm
    level[1] += displacement
    native = project(level, tilt)
    image = mat().copy() if texture else np.full_like(mat(), 205)
    area = (abs(c) * 200 + abs(s) * 75) * ppm + 10, (abs(s) * 200 + abs(c) * 75) * ppm + 10
    valid = (abs(x - mid[0]) < area[0]) & (abs(y - mid[1]) < area[1])
    u0, v0, w, h = cv2.boundingRect(valid.view(np.uint8))
    assert w > 0 and h > 0
    crop = np.s_[v0 : v0 + h, u0 : u0 + w]
    # Area samples are centred symmetrically around the pixel centre.
    dims = w * supersample, h * supersample
    lx, ly = (cv2.resize(p[crop], dims, interpolation=cv2.INTER_LINEAR) for p in (x, y))
    dx, dy = lx - np.float32(mid[0]), ly - np.float32(mid[1])
    u = 3200.0 - 0.5 + dx * (16 * c / ppm) + dy * (16 * s / ppm)
    v = 1200.0 - 0.5 - dx * (16 * s / ppm) + dy * (16 * c / ppm)
    if digits or diameter5 != 85.0 or material or displacement != (0.0, 0.0):
        for i, xc in enumerate((799.5, 3199.5, 5599.5)):
            r0, s0 = np.float32(xc), np.float32(1199.5)
            region = cv2.boundingRect((abs(u - r0) < 800.0).view(np.uint8))
            left, top, dw, dh = region
            if not dw or not dh:
                continue
            sl = np.s_[top : top + dh, left : left + dw]
            uu, vv = u[sl], v[sl]
            if i == 1 and displacement != (0.0, 0.0):
                near = abs(uu - r0) < 800.0
                uu[near] -= (c * displacement[0] + s * displacement[1]) * 16 / ppm
                vv[near] -= (c * displacement[1] - s * displacement[0]) * 16 / ppm
            du, dv = uu - r0, vv - s0
            radius = cv2.magnitude(du, dv)
            if digits:
                angle = math.radians(digits)
                sel = radius < 24.0 * 16
                uu[sel] = r0 + math.cos(angle) * du[sel] + math.sin(angle) * dv[sel]
                vv[sel] = s0 - math.sin(angle) * du[sel] + math.cos(angle) * dv[sel]
            if diameter5 != 85.0:
                assert 86.0 <= diameter5 <= 88.0
                rad = radius / 16.0
                # Render a different manufacturing variant without altering
                # the other five centreline radii or the ink width.
                sel = (rad > 39.5) & (rad < 45.6)
                scale = (rad[sel] - (diameter5 - 85.0) / 2.0) / rad[sel]
                uu[sel] = r0 + du[sel] * scale
                vv[sel] = s0 + dv[sel] * scale
    white = cv2.remap(paper(), u, v, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=191)
    for index in material:
        ux, vy = level[index]
        disk = (lx - ux) ** 2 + (ly - vy) ** 2
        white[disk < (25.0 * ppm) ** 2] = 30
        white[disk < (15.0 * ppm) ** 2] = 113
    pix = cv2.resize(white, (w, h), interpolation=cv2.INTER_AREA)
    pix = cv2.GaussianBlur(pix, (5, 5), 0.78).astype(np.float32)
    pix *= 0.84
    pix += 18.0
    yy, xx = np.ogrid[v0 : v0 + h, u0 : u0 + w]
    if shadow:
        edge = xx + yy * 0.71 - native[seed % 3, 0] - 0.71 * native[seed % 3, 1]
        pix *= 1.0 - 0.35 * np.clip(0.5 + edge / 48.0, 0.0, 1.0).astype(np.float32)
    if glint:
        p, q = native[(seed + 1) % 3]
        peak = ((xx - p - ppm * 32.0 + 0.27 * (yy - q)) / (ppm * 11.0)) ** 2 + (
            (yy - q + ppm * 5.0) / (ppm * 23.0)
        ) ** 2
        pix += (255.0 - pix) * np.clip(1.43 - 0.93 * peak, 0.0, 1.0).astype(np.float32)
    if noise:
        pix += rng.normal(0.0, noise, pix.shape).astype(np.float32)
    patch = np.clip(np.rint(pix), 0, 255).astype(np.uint8)
    visible = (
        (u[::supersample, ::supersample] > -1.0)
        & (u[::supersample, ::supersample] < 6400.0)
        & (v[::supersample, ::supersample] > -1.0)
        & (v[::supersample, ::supersample] < 2400.0)
    )
    target = image[crop]
    cv2.copyTo(cv2.cvtColor(patch, cv2.COLOR_GRAY2BGR), visible.view(np.uint8), target)
    return Scene(image, lens, native, level, yaw, ppm)


def variations(n=48):
    rng = np.random.default_rng(931622)
    for i in range(n):
        yaw = [-15.0, 15.0, 0.0, -7.5, 8.0, 12.5][i % 6] if i < 12 else float(rng.uniform(-15.0, 15.0))
        digits = (0.0, 180.0, 71.7, -24.1, 0.0, float(rng.uniform(-180.0, 180.0)))[i % 6]
        yield dict(
            seed=i,
            yaw=yaw,
            digits=digits,
            ppm=float(rng.uniform(2.24, 3.12)),
            origin=(float(rng.uniform(832.0, 1070.0)), float(rng.uniform(493.0, 608.0))),
            tilt=(0.0, -3.0, 3.0, 3.0, 3.0)[i % 5],
            material=((), (1,), (0, 2), (2,), (), ())[i % 6],
            diameter5=85.0 if i < 36 else 86.0 + (i % 3),
            noise=1.0 + (i % 5) * 0.5,
        )
