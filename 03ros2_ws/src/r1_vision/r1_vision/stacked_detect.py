"""Use three real cap measurements and optional printed reference lines."""

from statistics import median
import math
import numpy as np
import cv2

from .stacked_tops import top_triplet


def reference_lines(frame, centers):
    grey = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    width = math.dist(centers[0], centers[2])
    if width < 120:
        raise ValueError("三环跨度不足")
    edges = cv2.Canny(grey, 44, 128)
    lines = cv2.HoughLinesP(edges, 1, np.pi / 720, 55, minLineLength=width * 0.35, maxLineGap=16)
    results = {"top_angle_deg": [], "bottom_angle_deg": []}
    u, v = centers[1]
    if lines is not None:
        for x1, y1, x2, y2 in np.asarray(lines).reshape(-1, 4):
            if abs((x1 + x2) / 2 - u) > 0.52 * width:
                continue
            d = ((y1 + y2) / 2 - v) / width
            angle = (math.degrees(math.atan2(y2 - y1, x2 - x1)) + 90) % 180 - 90
            if 0.07 <= abs(d) <= 0.36 and abs(angle) <= 20:
                results["top_angle_deg" if d < 0 else "bottom_angle_deg"].append(angle)
    return {key: median(items) if items else None for key, items in results.items()}


def calibrate(frames, ring_config, *, optics=None):
    observations = []
    for frame in frames:
        result = top_triplet(frame, ring_config, optics=optics, require_top=True)
        if not result:
            continue
        lines = reference_lines(frame, result["centers"])
        top = lines.get("top_angle_deg")
        bottom = lines.get("bottom_angle_deg")
        if top is not None and bottom is not None and abs(top - bottom) <= 4.0:
            observations.append((result["centers"], top, bottom))
    if len(observations) < 3:
        raise ValueError("二层需要至少三帧完整顶圆与上下基准线")
    return dict(
        centers=np.median([r[0] for r in observations], axis=0).tolist(),
        top_angle_deg=float(median(r[1] for r in observations)),
        bottom_angle_deg=float(median(r[2] for r in observations)),
        frames=len(observations),
    )
