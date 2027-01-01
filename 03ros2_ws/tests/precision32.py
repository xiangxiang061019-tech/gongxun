"""Frozen V3.1 optical reference plus deterministic measurements in native pixels."""

import csv
import hashlib
import importlib.util
import math
from pathlib import Path
import sys
import cv2
import numpy as np
from r1_mission.stations import fused_centers, FourExposures
from r1_vision.frustum import FeaturePlane, refine_top, black_cap
from r1_vision.optics_undistort import Optics
from types import SimpleNamespace as NS

ROOT = Path(__file__).resolve().parents[1]
_xy = np.mgrid[:736, :736].astype(np.float32)[::-1] / 4.0 - 0.375


def old_fitter():
    src = ROOT / "integration/RK3588-V3.1/frustum.py"
    assert (
        hashlib.sha256(src.read_bytes()).hexdigest()
        == "e6ae7dc7de03130a6593dfcc4b1d3349f8d5e77657230f08d86248816c498586"
    )
    peer = ROOT / "03ros2_ws/src/r1_vision/r1_vision/cap_fit.c"
    assert (
        hashlib.sha256(peer.read_bytes()).hexdigest()
        == "a032edac15969f06a13011193d2876cbdac1489688e80e79ce7ec9aa1650bc53"
    )
    spec = importlib.util.spec_from_file_location("r1_vision.v31_frustum", src)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod.refine_top


def glint_image(index, width, offset, *, radius=48.0, jpeg=True):
    """Antialiased projected dark cap with one specular arc on its side."""
    rng = np.random.default_rng(625911 + index)
    theta = math.radians(index * 137.5)
    center = 91.0 + rng.uniform(-1.0, 1.0, size=2)
    x, y = _xy
    dx = x - center[0]
    dy = y - center[1]
    d = np.hypot(dx, dy) - radius
    arc = dx * math.cos(theta) + dy * math.sin(theta) >= (radius + d) * math.cos(
        math.radians(width * 0.5)
    )
    value = np.where(d <= 0.0, 38.0, 18.0)
    value = np.where(arc & (d > offset) & (d < offset + 3.0), 234.0, value)
    blur = cv2.GaussianBlur(
        cv2.resize(value, (184, 184), interpolation=cv2.INTER_AREA), (7, 7), 0.75
    )
    frame = np.clip(
        np.rint(blur[:, :, None] + rng.normal(0.0, 0.85, (*blur.shape, 3))), 0, 255
    ).astype("B")
    if jpeg:
        frame = cv2.imdecode(cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 96])[1], 1)
    return frame, center, center + rng.uniform(-2.2, 2.2, size=2)


def glare(folder):
    old = old_fitter()
    plane = FeaturePlane(48.0, 960.0, 360.0, (91.0, 91.0), 60.0)
    lens = Optics()
    rows = []
    for width in (50.0, 72.0, 92.0):
        for offset in (0.3, 1.0, 2.0, 3.0):
            for i in range(24):
                frame, truth, seed = glint_image(i, width, offset)
                before = old(frame, lens, plane, seed)
                cap = refine_top(frame, lens, plane, seed)
                assert cap and before
                robust = black_cap(frame, lens, plane, cap)
                assert robust and robust is not cap
                rows.append(
                    dict(
                        width_deg=width,
                        offset_px=offset,
                        seed=i,
                        v31_px=math.dist(truth, before.native),
                        v32_px=math.dist(truth, robust.native),
                        inliers=robust.inliers,
                    )
                )
    with (folder / "black_arc.csv").open("w", encoding="utf-8", newline="") as fp:
        out = csv.DictWriter(fp, list(rows[0]))
        out.writeheader()
        out.writerows(rows)

    def stats(key):
        a = np.array([r[key] for r in rows])
        return dict(mean=float(a.mean()), p95=float(np.percentile(a, 95)), maximum=float(a.max()))

    a, b = stats("v31_px"), stats("v32_px")
    assert b["mean"] < 0.4 * a["mean"] and b["p95"] < 0.5 * a["p95"]
    return dict(
        cases=len(rows),
        before_px=a,
        after_px=b,
        improved=sum(r["v32_px"] < r["v31_px"] for r in rows),
    )


def fusion(folder):
    rng = np.random.default_rng(20261230)
    truth = np.array([[164.2, 544.25], [961.1, 541.9], [1758.0, 539.55]])
    rms = np.array([[0.09, 0.12, 0.19], [0.24, 0.11, 0.08], [0.14, 0.28, 0.09], [0.10, 0.10, 0.26]])
    errors = []
    for i in range(1024):
        noise = rng.uniform(-0.45, 0.45, (4, 3, 2)) * rms[:, :, None]
        xy = truth + noise
        clean, check = fused_centers(xy, rms)
        assert check["inliers"] == 4
        corrupted = i % 4
        angle = math.radians(i * 137.5)
        xy[corrupted, (i // 4) % 3] += 3.0 * np.array([math.cos(angle), math.sin(angle)])
        got, check = fused_centers(xy, rms)
        assert check["rejected"] == [corrupted]
        too = np.linalg.norm(got - truth, axis=-1).max()
        errors.append((np.mean(noise**2), np.mean((clean - truth) ** 2), too))
    with (folder / "fusion.csv").open("w", encoding="utf-8", newline="") as fp:
        out = csv.writer(fp)
        out.writerow(
            (
                "sample",
                "frame",
                "circle",
                "injected_px",
                "single_mse",
                "clean_fused_mse",
                "outlier_max_px",
            )
        )
        out.writerows((i, i % 4, (i // 4) % 3, 3.0, *v) for i, v in enumerate(errors))
    before, after = np.sqrt(np.mean(np.asarray(errors)[:, :2], axis=0))
    worst = max(r[-1] for r in errors)
    assert worst < 0.15 and before / after > 2.0
    for shifts in ((-0.4, -0.4, 0.4, 0.4), (-0.36, -0.36, 0.36, 0.36), (0, 0, float("nan"), 1)):
        try:
            fused_centers(truth + np.asarray(shifts)[:, None, None] * np.array([1.0, 0.0]), rms)
        except ValueError:
            pass
        else:
            raise AssertionError("excessive jitter or invalid exposure accepted")
    burst = FourExposures()
    # Long gap (>220 ms) and key changes must reset; +2 seq step (FrameRing
    # concurrent Web preview / >33 ms frame) inside 220 ms must still converge.
    for seq, ns, key, expect in [
        (1, 33_333_333, 0, False),
        (2, 66_666_666, 0, False),
        (3, 99_999_999, 0, False),
        (12, 400_000_000, 0, False),
        (13, 433_333_333, 1, False),
        (15, 499_999_999, 1, False),
        (17, 566_666_666, 1, False),
        (18, 599_999_999, 1, True),
    ]:
        pts, why = burst.push(NS(seq=seq, exposure_ns=ns), truth, rms[0], key)
        assert (pts is not None) == expect
    return dict(
        trials=len(errors),
        injected_px=3.0,
        worst_px=float(worst),
        single_rms_px=float(before),
        fused_rms_px=float(after),
        gain=float(before / after),
        discontinuities_rejected=True,
    )


def paper_burst():
    """The borrowed BGR storage is recycled immediately, as on FrameRing."""
    from unittest.mock import patch
    from r1_mission import stations

    def detect(image, *args, **kwargs):
        n = int(image[0, 0, 0])
        x = 3.0 if n == outlier else 0.0
        return dict(
            centers=((1.0 + x, 0.0), (151.0, 0.0), (301.0, 0.0)),
            colors=(1, 5, 6),
            yaw=0.0,
            confidence=1.0,
            top_circles=[NS(rms=0.15, radius=30.0)] * 3,
        )

    def feed(cam, check, callback, **options):
        for i in range(1, 5):
            image = np.full((2, 2, 3), i, dtype="uint8")
            result, _ = callback(NS(seq=i, bgr=image, exposure_ns=33333333 * i))
            image.fill(77)
            assert bool(result) == (i == 4)
        return result

    def read(bgr):
        n = int(bgr[0, 0, 0])
        log.append(n)
        assert n in (3, 4) and n != outlier
        if n in visible:
            return ((0.0, 0.0), (150.0, 0.0), (300.0, 0.0))

    outcomes = []
    with patch.object(stations, "top_triplet", detect), patch.object(stations, "frame_after", feed):
        for outlier, visible, expected in (
            (4, {3, 4}, [3]),
            (3, {3, 4}, [4]),
            (0, {3}, [4, 3]),
            (4, {4}, [3]),
            (0, set(), [4, 3]),
            (3, {3}, [4]),
        ):
            log = []
            stats = {}
            _, _, paper = stations.observe_tops(
                None, None, None, NS(lens=None), lambda *args: None, paper=read, diagnostics=stats
            )
            valid = expected[-1] in visible
            assert log == expected and bool(paper) == stats["ground_prior"] == valid
            assert stats["prior_index"] == (expected[-1] - 1 if valid else None)
            assert stats["rejected"] == ([outlier - 1] if outlier else [])
            outcomes.append(
                dict(
                    outlier=outlier, visible=sorted(visible), used=stats["prior_index"], tested=log
                )
            )
    # A translated, yawed revisit must use its own body frame.
    ext = NS(body=lambda p: p)
    measured = ((1.0, 2.0), (151.0, 2.0), (301.0, 2.0))
    base = stations.world_centers(ext, NS(x=0.0, y=0.010, yaw=0.0), measured)
    shifted = stations.world_centers(
        ext, NS(x=0.001, y=0.012, yaw=math.pi / 2), ((0.0, 0.0), (0.0, -149.0), (0.0, -300.0))
    )
    assert np.allclose(stations.report_centers(shifted, base), (0.0, 1.0, 0.0))
    assert stations.report_centers(shifted, base, 2)[1] is None
    return dict(cases=outcomes, occluded_not_measured=True, shift_checked=True)


def run(folder):
    return dict(fusion=fusion(folder), glare=glare(folder), paper=paper_burst())
