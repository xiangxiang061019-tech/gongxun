"""Detect three same-scale solid top faces or full frustums at a stacking station."""

from itertools import combinations
import math

import cv2
import numpy as np
from .color_lab import classifier, fill_glints, support
from .optics_undistort import current
from .frustum import fit_frustum, measured_tops, black_cap


def _solid(mask, material, ellipse, box, source=None):
    """Use the fitted ellipse, not its bounding box. Test raw pixels before closing too."""
    (u, v), (a, b), angle = ellipse
    x, y, w, h = box
    yy, xx = np.ogrid[y : y + h, x : x + w]
    dx, dy = xx - u, yy - v
    co, si = math.cos(math.radians(angle)), math.sin(math.radians(angle))
    rho = ((dx * co + dy * si) * 2 / a) ** 2 + ((dy * co - dx * si) * 2 / b) ** 2
    core = rho <= 0.72**2
    if source is not None:
        # Closing must not turn a striped wheel or an ink ring into a
        # complete face. Count support BEFORE any hole filling.
        inside = rho <= 0.96**2
        if np.count_nonzero(source[y : y + h, x : x + w][inside]) < 0.72 * inside.sum():
            return False
    raw = material[y : y + h, x : x + w] > 0
    if not core.any() or np.count_nonzero(raw & core) < 0.78 * core.sum():
        return False
    if np.count_nonzero(mask[y : y + h, x : x + w][core]) < 0.82 * core.sum():
        return False
    # An enclosing ink ring may contain a smaller solid object. Require
    # support inside the outline as well as at the centre of the face.
    rim = (rho > 0.72**2) & (rho <= 0.94**2)
    return np.count_nonzero(raw & rim) >= 0.55 * rim.sum()


def _masks(frame, *, evidence=False):
    labels = classifier().labels(frame)
    black = fill_glints(cv2.compare(labels, 5, cv2.CMP_EQ))
    color = cv2.bitwise_and(cv2.compare(labels, 0, cv2.CMP_NE), cv2.bitwise_not(black))
    if cv2.countNonZero(color) > 0.40 * color.size:
        # A flooded floor is not a cap. Retain independent black evidence.
        color.fill(0)
    if evidence:
        return color, black, labels
    return color, black


def solid_centers(frame, centers):
    """A calibrated arc/line reconstruction alone cannot prove material is present."""
    if len(centers) != 3:
        return False
    radius = max(5, round(0.055 * math.dist(centers[0], centers[2]) / 2))
    h, w = frame.shape[:2]
    yy, xx = np.ogrid[-radius : radius + 1, -radius : radius + 1]
    core = yy**2 + xx**2 <= radius**2
    # Apply the flood test to the whole frame: a valid pale cap can
    # occupy 100% of its small centre ROI.
    color, black = _masks(frame)
    for u, v in centers:
        x, y = round(u), round(v)
        if x < radius or y < radius or x + radius >= w or y + radius >= h:
            return False
        roi = np.s_[y - radius : y + radius + 1, x - radius : x + radius + 1]
        if np.count_nonzero((color[roi] | black[roi])[core]) < 0.78 * core.sum():
            return False
    return True


def _face_sets(frame, report, scale=1.0, lens=None, plane=None, native=None, require_top=False):
    height, width = frame.shape[:2]
    if lens is None:
        lens = current((width, height))
    color, black, source = _masks(frame, evidence=True)
    if plane is not None and native is not None:
        caps = []
        for cid, cap, area in measured_tops(native, source, lens, scale, plane, small=frame):
            if cid == 5:
                robust = black_cap(native, lens, plane, cap)
                if robust is not None:
                    report["black_irls"] = robust is not cap
                    cap = robust
            caps.append((cid, cap, area))
        if caps:
            report.update(pass_index=0, top_count=len(caps))
            report["_tops"] = {cap.feature: (cid, cap) for cid, cap, area in caps}
            yield tuple((*cap.feature, 2.0 * cap.radius) for _, cap, _ in caps)
            report.pop("_tops", None)
    if require_top:
        return
    material = color | black
    box_all = support(material, 8)
    if box_all is None:
        return
    mask = material.copy()
    mask[box_all] = cv2.morphologyEx(material[box_all], cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    gray = blurred = None
    candidates = []
    for pass_index in range(4):
        report["pass_index"] = pass_index
        if pass_index == 0:
            # The 53 mm ring can sit within one pixel of the 50 mm base.
            # Remove slender ink before combining black and coloured bodies.
            k5 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
            k7 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
            smooth = cv2.morphologyEx(color[box_all], cv2.MORPH_CLOSE, k5)
            smooth = cv2.morphologyEx(smooth, cv2.MORPH_OPEN, k5)
            binary = smooth | cv2.morphologyEx(black[box_all], cv2.MORPH_OPEN, k7)
        elif pass_index == 1:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            blurred = cv2.GaussianBlur(gray, (5, 5), 1.0)
            binary = cv2.Canny(blurred, 38, 112)
        elif pass_index == 2:
            binary = cv2.Canny(blurred, 20, 60)
        else:
            # Last resort for relief with almost no contrast. Never use the
            # enhanced intensities to determine whether an object is solid.
            enhanced = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(6, 4)).apply(gray)
            binary = cv2.Canny(cv2.GaussianBlur(enhanced, (5, 5), 1.0), 12, 32)
        if pass_index and cv2.countNonZero(binary) > 0.12 * binary.size:
            report["reason"] = "边缘过密"
            return
        offset = (0, 0) if pass_index else (box_all[1].start, box_all[0].start)
        contours, _ = cv2.findContours(binary, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE, offset=offset)
        for contour in contours:
            if len(contour) < 32:
                continue
            x, y, w, h = box = cv2.boundingRect(contour)
            elongated = min(w / h, h / w) < 0.48
            if min(w, h) < 14 or max(w, h) > 450 * scale or (elongated and plane is None):
                continue
            if x < 2 or y < 2 or x + w >= width - 1 or y + h >= height - 1:
                continue
            area = cv2.contourArea(contour)
            # Stair steps inflate the perimeter of a thresholded silhouette.
            # Limit concavity separately before using the hull perimeter.
            hull = cv2.convexHull(contour)
            hull_area = cv2.contourArea(hull)
            if hull_area <= 0.0 or area < 0.85 * hull_area:
                continue
            hull_peri = cv2.arcLength(hull, True)
            if 4.0 * math.pi * hull_area < 0.65 * hull_peri**2:
                continue
            ellipse = cv2.fitEllipse(contour)
            (u, v), (minor, major), _ = ellipse
            # Height stretches the projected silhouette radially. Its
            # tangential width separates a 50 mm body from a 30 mm cap.
            d = min(minor, major)
            elongated |= d < 0.50 * max(minor, major)
            if d <= 0.0 or (elongated and plane is None):
                continue
            if not 0.85 <= area / (math.pi * 0.25 * minor * major) <= 1.08:
                continue
            if not _solid(mask, material, ellipse, box, source):
                continue
            cap = fit_frustum(
                contour,
                frame.shape[:2],
                lens,
                scale,
                plane=plane,
                bgr=native,
                require_solid=elongated,
            )
            if elongated and cap is None:
                continue
            if cap is not None:
                u, v, r = cap
                d = 2 * r
            elif lens.enabled:
                level = lens.points((contour.reshape(-1, 2) + 0.5) / scale - 0.5)
                (cu, cv), axes, _ = cv2.fitEllipse(level.astype(np.float32))
                d = min(axes) * scale
                u, v = (lens.native([cu, cv]) + 0.5) * scale - 0.5
            if cap is None and plane is not None:
                u, v = plane.round_face(lens, (u, v), d * 0.5, scale)
            u, v, d = (
                (float(u) + 0.5) / scale - 0.5,
                (float(v) + 0.5) / scale - 0.5,
                float(d) / scale,
            )
            if any(
                math.hypot(u - a, v - b) < 0.08 * d and abs(d - d0) < 0.12 * d
                for a, b, d0 in candidates
            ):
                continue
            candidates.append((u, v, d))
            if len(candidates) > 32:
                report["reason"] = "候选过密"
                return
        # Try complete silhouettes before Canny can add a nearby ink
        # contour. Keep accumulating only if this pass has no valid triple.
        yield tuple(candidates)


def _choices(faces, config, report, width=1920, lens=None, *, direct=None):
    ref = getattr(config, "reference_centers_px", ())
    direct = (
        (getattr(config, "direct", False) or getattr(config, "camera_ops_mode", "") == "direct")
        if direct is None
        else direct
    )
    calibrated = bool(getattr(config, "calibrated", False)) and not direct
    lower, upper = 375.0 * width / 1920.0, 3000.0 * width / 1920.0
    if direct:
        span0 = float(getattr(config, "predicted_span_px", 0.0))
        if span0 > 0:
            # Without a measured feature height keep the entire physical
            # perspective interval accepted by the L92 geometry validator.
            high = 1.65 if getattr(config, "feature_plane", None) is not None else 1.90
            lower, upper = max(lower, 0.58 * span0), min(upper, high * span0)
    native = faces
    if lens and lens.enabled:
        centers = lens.points([p[:2] for p in faces])
        faces = [(*xy, p[2]) for xy, p in zip(centers, faces)]
    choices = []
    passed_size = passed_line = False
    for group in combinations(range(len(faces)), 3):
        triple = [faces[i] for i in group]
        span, a, b = max(
            (math.dist(triple[i][:2], triple[j][:2]), i, j) for i, j in ((0, 1), (1, 2), (0, 2))
        )
        if not lower <= span <= upper:
            continue
        first, mid, last = triple[a], triple[3 - a - b], triple[b]
        dx, dy = last[0] - first[0], last[1] - first[1]
        spacing = span / 2.0
        ratio = [p[2] / spacing for p in triple]
        spread = max(ratio) / min(ratio)
        if min(ratio) < 0.135 or max(ratio) > 0.43 or spread > 1.28:
            continue
        passed_size = True
        relative_mid = math.hypot(mid[0] - first[0] - dx / 2, mid[1] - first[1] - dy / 2) / spacing
        cross = abs((mid[0] - first[0]) * dy - (mid[1] - first[1]) * dx) / (span * span)
        imbalance = abs(math.dist(first[:2], mid[:2]) - math.dist(last[:2], mid[:2])) / span
        if cross >= 0.06 or imbalance >= 0.08:
            continue
        passed_line = True
        if calibrated:
            u, v = ref[2][0] - ref[0][0], ref[2][1] - ref[0][1]
            if not 0.88 <= span / math.hypot(u, v) <= 1.12:
                continue
            if abs(dx * v - dy * u) > 0.26 * span * math.hypot(u, v):
                continue
            flip = dx * u + dy * v < 0.0
        else:
            axis = getattr(config, "body_reference_uv", ())
            if not axis:
                axis = (1.0, 0.0) if abs(dx) >= abs(dy) else (0.0, 1.0)
            flip = dx * axis[0] + dy * axis[1] < 0.0
        if flip:
            first, last = last, first
        indices = (b, 3 - a - b, a) if flip else (a, 3 - a - b, b)
        pts = tuple(native[group[i]][:2] for i in indices)
        yaw = math.degrees(math.atan2(last[1] - first[1], last[0] - first[0]))
        mean = sum(ratio) / 3.0
        loss = relative_mid + 0.12 * (spread - 1.0) + 0.35 * min(abs(mean - 0.2), abs(mean - 1 / 3))
        choices.append((loss, pts, yaw, mid[2] / 2.0))
    if not choices:
        report["reason"] = (
            "候选不足三件"
            if len(faces) < 3
            else "尺寸比例或尺度不一致"
            if not passed_size
            else "未共线等距"
            if not passed_line
            else "间距或方向与标定不符"
        )
    return choices


def _same_objects(a, b):
    # Deduplicate only spatially corresponding triplets. The smaller caps
    # can be offset by perspective, but must lie inside their own bodies.
    ra, rb = a[3], b[3]
    tolerance = 4.0
    if min(ra, rb) < 0.82 * max(ra, rb):
        tolerance = max(tolerance, 0.50 * max(ra, rb))
    return all(math.dist(p, q) <= tolerance for p, q in zip(a[1], b[1]))


def top_triplet(frame, config, *, diagnostics=None, direct=None, optics=None, require_top=False):
    """Require a unique consistent triple. Endpoints determine yaw, #2 gives XY."""
    report = diagnostics if diagnostics is not None else {}
    report.update(count=0, reason="未见实心轮廓")
    h, w = frame.shape[:2]
    lens = current((w, h)) if optics is None else optics.for_size((w, h))
    scale = min(1.0, 960.0 / w)
    small = (
        cv2.resize(frame, (960, round(h * scale)), interpolation=cv2.INTER_LINEAR)
        if scale < 1.0
        else frame
    )
    for faces in _face_sets(
        small, report, scale, lens, getattr(config, "feature_plane", None), frame, require_top
    ):
        if require_top and "_tops" not in report:
            report["reason"] = "缺少完整 Ø30 顶圆"
            return None
        distinct = []
        for u, v, d in sorted(faces, key=lambda p: -p[2]):
            if all(math.hypot(u - x, v - y) > 0.27 * diam for x, y, diam in distinct):
                distinct.append((u, v, d))
        report["count"] = len(distinct)
        if len(distinct) < 3:
            report["reason"] = "实心物料不足三件"
            continue
        choices = sorted(_choices(faces, config, report, w, lens, direct=direct))
        if choices:
            break
    else:
        return None
    winner = choices[0]
    for other in choices[1:]:
        if other[0] - choices[0][0] >= 0.045:
            break
        if not _same_objects(choices[0], other):
            report["reason"] = "存在多组不同位置的候选"
            return None
        # When both scales explain the same positions equally well, prefer
        # complete silhouettes. They remain visible if cap contrast vanishes.
        if winner[3] < 0.82 * other[3]:
            winner = other
    loss, pts, yaw, radius = winner
    report["reason"] = ""
    caps = report.pop("_tops", {})
    measured = tuple(caps[pt][1] for pt in pts) if caps else ()
    colors = tuple(int(caps[pt][0]) for pt in pts) if caps else ()
    return dict(
        source="tops",
        top_circles=measured,
        colors=colors,
        centers=pts,
        middle=pts[1],
        radius=radius,
        yaw=yaw,
        confidence=max(0.9, 1.0 - loss),
        circle_support=1.0,
        line_quality=1.0,
        segments=(),
        top_angle=None,
        bottom_angle=None,
    )


def contact_tops(frame, plane, stamp_ns, *, optics=None):
    """Independent physical Ø30 faces, even if only one lower cap remains."""
    h, w = frame.shape[:2]
    if plane is None or (w, h) != (1920, 1080):
        raise ValueError("二层复测要求 1080p 原图与双高度实测标定")
    lens = current((w, h)) if optics is None else optics.for_size((w, h))
    small = cv2.resize(frame, (960, 540), interpolation=cv2.INTER_LINEAR)
    raw_caps = measured_tops(frame, classifier().labels(small), lens, 0.5, plane, small=small)
    caps = []
    for cid, cap, area in raw_caps:
        if cid == 5:
            robust = black_cap(frame, lens, plane, cap)
            if robust is not None:
                cap = robust
        caps.append((cid, cap, area))
    return dict(
        stamp_ns=int(stamp_ns),
        size=(w, h),
        tops=[
            dict(
                color=int(cid),
                native=cap.native,
                feature=cap.feature,
                radius=cap.radius,
                inliers=cap.inliers,
                rms=cap.rms,
            )
            for cid, cap, _ in caps
        ],
    )
