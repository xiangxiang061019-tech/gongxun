"""Capture utilities shared by the console calibration workflows."""

from __future__ import annotations
import os
from pathlib import Path
import tempfile
import cv2
import numpy as np
from .color_lab import classifier, calibration_path, calib_auto, _calibration_lock, _cached
from .frustum import fit_frustum


def one_centroid(bgr, cid, lens, expected_radius, *, plane=None, with_base=False):
    """First release uses parallax. Later releases may use its measured plane."""
    labels = classifier().labels(bgr)
    items = []
    for color in [cid] if cid else range(1, 7):
        binary = np.asarray(labels == color, dtype="uint8") * 255
        contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        for contour in contours:
            if not 1.6 * expected_radius**2 < cv2.contourArea(contour) < 9.5 * expected_radius**2:
                continue
            # Follow the same material boundary at both Z positions. Adjacent
            # ink can dominate the BGR gradient at only one of the heights.
            source = cv2.GaussianBlur(binary, (3, 3), 0.65) if with_base else bgr
            hit = fit_frustum(
                contour, labels.shape, lens, centroid=True, bgr=source, plane=plane, with_base=with_base
            )
            if hit is None and plane is not None:
                # Adjacent black ink can be steeper than the material edge.
                # Re-measure support on the class boundary, retaining all
                # shape, native resolution, depth and angular support gates.
                vote = cv2.GaussianBlur(binary, (3, 3), 0.65)
                hit = fit_frustum(contour, labels.shape, lens, centroid=True, bgr=vote, plane=plane)
            if hit is not None and 0.79 * expected_radius < hit[2] < 1.21 * expected_radius:
                if with_base and hit[3] is None:
                    return None
                items.append((color, hit[:2] + hit[3] if with_base else hit[:2]))
    return items[0] if len(items) == 1 else None


def six_card(bgr, rect, path=None):
    """Six equal horizontal swatches inside the marked rectangle, left to right 1–6."""
    x, y, w, h = map(int, rect)
    if min(x, y) < 0 or w < 120 or h < 20 or x + w > bgr.shape[1] or y + h > bgr.shape[0]:
        raise ValueError("框选从红至白的六色卡，保留每格的中心")
    dest = calibration_path(path)
    dest.parent.mkdir(parents=True, exist_ok=True)
    with _calibration_lock:
        fd, name = tempfile.mkstemp(prefix=".six-", dir=dest.parent)
        tmp = Path(name)
        try:
            with os.fdopen(fd, "wb") as f:
                f.write(dest.read_bytes() if dest.exists() else b"{}")
            rows = []
            for i in range(6):
                p = x + (i + 0.5) * w / 6, y + 0.5 * h
                rows.append(calib_auto(bgr, i + 1, p, 0.78 * min(h, w / 6), tmp))
            final = classifier(tmp)
            if [int(final.classify(r["median_bgr"])[0]) for r in rows] != list(range(1, 7)):
                raise ValueError("存在混色，请重新框选六色卡")
            os.replace(tmp, dest)
            _cached.cache_clear()
            classifier(dest)
            return rows
        finally:
            tmp.unlink(missing_ok=True)
