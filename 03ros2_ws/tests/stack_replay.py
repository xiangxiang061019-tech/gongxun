"""Independent supersampled cone and actual A3 ink, on the 93 holdout chain."""

from __future__ import annotations
import math
from unittest.mock import patch

import cv2
import numpy as np

import cad_camera as cad
import stack_geometry as mc


def background(index, points, dz, balance):
    x, y = np.asarray(points).T
    ppm = cad.FX / (mc.H + dz)
    case = cad.scene(
        index,
        origin=(cad.CX - x[1] * ppm, cad.CY + (y[1] + 210.0) * ppm),
        yaw=math.degrees(math.atan2(y[2] - y[0], x[0] - x[2])),
        ppm=ppm,
        digits=(index * 23) % 360,
        tilt=3.0,
        supersample=3,
    )
    return cv2.transform(case.bgr, np.diag(balance))


def cone(frame, point, color, dz, top_mm, index, glint=True):
    """Project both rims and side generators. No detector routines or lens LUTs."""
    base = mc.render(point + 25.0 * mc.RAYS, 0.0, dz)
    top = mc.render(point + 15.0 * mc.RAYS, top_mm, dz)
    hull = cv2.convexHull(np.vstack((base, top)).astype("f"))
    x, y, w, h = cv2.boundingRect(hull)
    x, y, w, h = x - 6, y - 6, w + 12, h + 12
    roi = frame[y : y + h, x : x + w]
    assert roi.shape == (h, w, 3)
    ss = 5
    image = cv2.resize(roi, (ss * w, ss * h), interpolation=cv2.INTER_LINEAR)

    def sub(poly):
        return np.rint((poly - (x, y) + 0.5) * ss - 0.5).astype("i")

    # Flanks are shaded, with a few narrow near-white stripes following
    # the sidewall (fixed azimuth, top and bottom in different planes).
    face = np.asarray(color)
    flank = face * (0.58 + 0.08 * (index % 3))
    cv2.fillConvexPoly(image, sub(hull), tuple(flank))
    azimuth = np.arange(6) * 60 + index * 37
    for a in azimuth:
        i, j = (a - 2) % 360, (a + 2) % 360
        cv2.fillConvexPoly(
            image, sub(np.array([base[i], base[j], top[j], top[i]])), (230.0, 232.0, 238.0)
        )
    cv2.fillConvexPoly(image, sub(top), tuple(face))
    if glint:
        p = sub(mc.render(point, top_mm, dz) + [9.0, -7.0])
        cv2.ellipse(image, tuple(p), (8 * ss, 5 * ss), 22.0, 0.0, 360.0, (247.0, 243.0, 242.0), -1)
    down = cv2.resize(image, (w, h), interpolation=cv2.INTER_AREA)
    blur = cv2.GaussianBlur(down, (5, 5), 0.84)
    noise = np.random.default_rng(index + 8031).normal(0.0, 1.10, blur.shape)
    roi[:] = np.clip(np.rint(blur + noise), 0, 255).astype("B")
    return mc.render(point, top_mm, dz)


def run(n=200, *, capture=None, start=0, course=None):
    """Keep the parent noise stream, mechanical errors, shift and calibration.

    The second photograph contains the first three ACTUAL landings, while
    the paper stays in its physical ground position. Only the image generator
    and the scoring taps are patched. No known positions enter the estimators.
    """
    rows = []
    rng = np.random.default_rng(93261226)
    paper, top, errors, verified = [], [], [], []
    current = 0

    def draw(frame, point, height, color, radii, dz=0.0):
        assert dz == height == 0.0
        paper.append(np.array(point))
        if len(paper) == 3:
            frame[:] = background(current, paper, 0.0, frame[0, 0].astype(float) / 206.0)

    def draw_solid(frame, point, color, dz, glint=False, top_mm=60.0):
        if not top:
            frame[:] = background(current, paper, dz, frame[0, 0].astype(float) / 206.0)
        top.append(cone(frame, point, color, dz, top_mm, 3 * current + len(top), glint))

    measure = mc.top_triplet
    detect = mc.measure_materials

    def observe(frame, profile, **kwargs):
        result = measure(frame, profile, require_top=True, **kwargs)
        if capture:
            capture(current, frame, profile, kwargs["optics"], result, top)
        assert result and len(result["top_circles"]) == 3, (current, kwargs["diagnostics"])
        errors.extend(math.dist(cap.native, truth) for cap, truth in zip(result["top_circles"], top))
        return result

    def disks(*args, **kwargs):
        hits = detect(*args, **kwargs)
        for i, hit in enumerate(sorted(hits, key=lambda item: item.center_x)):
            assert hit.top_circle is not None, (current, i, hit, hits)
            verified.append(math.dist(hit.top_circle.native, top[i]))
        return hits

    with (
        patch.object(mc, "draw", draw),
        patch.object(mc, "draw_solid", draw_solid),
        patch.object(mc, "top_triplet", observe),
        patch.object(mc, "measure_materials", disks),
    ):
        for current in range(start, start + n):
            paper.clear()
            top.clear()
            errors.clear()
            verified.clear()
            row = mc.holdout(current, rng, course=course)
            for name, values in (("top", errors), ("disk", verified)):
                assert len(values) == 3
                row.update({name + str(i + 1): v for i, v in enumerate(values)})
            row.pop("ring_ms")
            rows.append(row)
    stats = dict(
        cases=len(rows),
        assisted=sum(r["shifts"] for r in rows),
        max_ring_px=max(r["ring_px"] for r in rows),
        max_correction_mm=max(r["correction_mm"] for r in rows),
        paper_confirmed=sum(r["paper"] for r in rows),
    )
    for name in ("ring", "stack", "abs", "top", "disk"):
        values = np.array([[row[name + str(i)] for i in (1, 2, 3)] for row in rows])
        stats[name] = dict(p99=float(np.percentile(values, 99)), maximum=float(values.max()))
    return rows, stats


def qualify(folder, n=200):
    from pathlib import Path
    from vision_checks import save_csv

    root = Path(folder)
    root.mkdir(exist_ok=True, parents=True)

    def capture(i, frame, profile, lens, result, truth):
        if i not in (0, 25, 99, 199) or result is None:
            return
        image = frame.copy()
        for item, cid in zip(result["top_circles"], result["colors"]):
            xy = tuple(round(float(v)) for v in item.native)
            cv2.circle(image, xy, round(float(item.radius)), (39, 241, 232), 2, cv2.LINE_AA)
            cv2.drawMarker(image, xy, (0, 0, 239), cv2.MARKER_CROSS, 24, 2, cv2.LINE_AA)
            cv2.putText(
                image,
                str(cid),
                (xy[0] - 17, xy[1] - 72),
                cv2.FONT_HERSHEY_DUPLEX,
                1.1,
                (16, 23, 29),
                2,
                cv2.LINE_AA,
            )
        (root / f"stack-{i:03d}.jpg").write_bytes(cv2.imencode(".jpg", image)[1].tobytes())

    rows, stats = run(n, capture=capture)
    save_csv(root / "stack.csv", rows)
    stats["centers"] = 3 * len(rows)
    if n == 200:
        assert stats["abs"]["p99"] <= 1.50 and stats["abs"]["maximum"] <= 1.95, stats
    return stats
