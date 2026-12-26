"""Detect three same-scale solid top faces or full frustums at a stacking station."""
from itertools import combinations
import math

import cv2
import numpy as np


def _solid(mask, material, ellipse, box):
    """Use the fitted ellipse, not its bounding box. Test raw pixels before closing too."""
    (u, v), (a, b), angle = ellipse
    x, y, w, h = box
    yy, xx = np.ogrid[y:y+h, x:x+w]
    dx, dy = xx-u, yy-v
    co, si = math.cos(math.radians(angle)), math.sin(math.radians(angle))
    rho = ((dx*co+dy*si)*2/a)**2 + ((dy*co-dx*si)*2/b)**2
    core = rho <= .72**2
    raw = material[y:y+h, x:x+w] > 0
    if not core.any() or np.count_nonzero(raw & core) < .78*core.sum():
        return False
    if np.count_nonzero(mask[y:y+h, x:x+w][core]) < .82*core.sum():
        return False
    # An enclosing ink ring may contain a smaller solid object. Require
    # support inside the outline as well as at the centre of the face.
    rim = (rho > .72**2) & (rho <= .94**2)
    return np.count_nonzero(raw & rim) >= .55*rim.sum()


def _masks(frame):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    chroma = cv2.inRange(hsv, (0, 42, 48), (179, 255, 255))
    pale = cv2.inRange(hsv, (88, 25, 105), (126, 255, 255))
    # Cold white balance can tint the entire mat. Discard only this
    # low-saturation cue, retaining saturated objects and black material.
    if cv2.countNonZero(pale) > .15 * pale.size:
        pale.fill(0)
    black = cv2.inRange(hsv, (0, 0, 0), (179, 255, 80))
    return chroma | pale, black


def solid_centers(frame, centers):
    """A calibrated arc/line reconstruction alone cannot prove material is present."""
    if len(centers) != 3:
        return False
    radius = max(5, round(.055 * math.dist(centers[0], centers[2]) / 2))
    h, w = frame.shape[:2]
    yy, xx = np.ogrid[-radius:radius+1, -radius:radius+1]
    core = yy**2+xx**2 <= radius**2
    # Apply the flood test to the whole frame: a valid pale cap can
    # occupy 100% of its small centre ROI.
    color, black = _masks(frame)
    for u, v in centers:
        x, y = round(u), round(v)
        if x < radius or y < radius or x+radius >= w or y+radius >= h:
            return False
        roi = np.s_[y-radius:y+radius+1, x-radius:x+radius+1]
        if np.count_nonzero((color[roi] | black[roi])[core]) < .78*core.sum():
            return False
    return True


def _face_sets(frame, report):
    height, width = frame.shape[:2]
    color, black = _masks(frame)
    material = color | black
    mask = cv2.morphologyEx(material, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    if not cv2.countNonZero(mask):
        return
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    blurred = cv2.GaussianBlur(gray, (5, 5), 1.)
    candidates = []
    for pass_index in range(4):
        if pass_index == 0:
            # The 53 mm ring can sit within one pixel of the 50 mm base.
            # Remove slender ink before combining black and coloured bodies.
            k5 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
            k7 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
            smooth = cv2.morphologyEx(color, cv2.MORPH_CLOSE, k5)
            smooth = cv2.morphologyEx(smooth, cv2.MORPH_OPEN, k5)
            binary = smooth | cv2.morphologyEx(black, cv2.MORPH_OPEN, k7)
        elif pass_index == 1:
            binary = cv2.Canny(blurred, 38, 112)
        elif pass_index == 2:
            binary = cv2.Canny(blurred, 20, 60)
        else:
            # Last resort for relief with almost no contrast. Never use the
            # enhanced intensities to determine whether an object is solid.
            enhanced = cv2.createCLAHE(clipLimit=2., tileGridSize=(6, 4)).apply(gray)
            binary = cv2.Canny(cv2.GaussianBlur(enhanced, (5, 5), 1.), 12, 32)
        if pass_index and cv2.countNonZero(binary) > .12 * binary.size:
            report["reason"] = "边缘过密"
            return
        contours, _ = cv2.findContours(binary, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
        for contour in contours:
            if len(contour) < 45:
                continue
            x, y, w, h = box = cv2.boundingRect(contour)
            if min(w, h) < 20 or max(w, h) > 450 or min(w/h, h/w) < .48:
                continue
            if x < 2 or y < 2 or x+w >= width-1 or y+h >= height-1:
                continue
            area = cv2.contourArea(contour)
            # Stair steps inflate the perimeter of a thresholded silhouette.
            # Limit concavity separately before using the hull perimeter.
            hull = cv2.convexHull(contour)
            hull_area = cv2.contourArea(hull)
            if hull_area <= 0. or area < .85*hull_area:
                continue
            hull_peri = cv2.arcLength(hull, True)
            if 4.*math.pi*hull_area < .65*hull_peri**2:
                continue
            ellipse = cv2.fitEllipse(contour)
            (u, v), (minor, major), _ = ellipse
            # Height stretches the projected silhouette radially. Its
            # tangential width separates a 50 mm body from a 30 mm cap.
            d = min(minor, major)
            if d <= 0. or d < .50*max(minor, major):
                continue
            if not .85 <= area/(math.pi*.25*minor*major) <= 1.08:
                continue
            if any(math.hypot(u-a, v-b) < .08*d and abs(d-d0) < .12*d
                   for a, b, d0 in candidates):
                continue
            if not _solid(mask, material, ellipse, box):
                continue
            candidates.append((float(u), float(v), float(d)))
            if len(candidates) > 32:
                report["reason"] = "候选过密"
                return
        # Try complete silhouettes before Canny can add a nearby ink
        # contour. Keep accumulating only if this pass has no valid triple.
        yield tuple(candidates)


def _choices(faces, config, report):
    ref = getattr(config, "reference_centers_px", ())
    calibrated = bool(getattr(config, "calibrated", False))
    choices = []
    passed_size = passed_line = False
    for triple in combinations(faces, 3):
        span, a, b = max((math.dist(triple[i][:2], triple[j][:2]), i, j)
                         for i, j in ((0, 1), (1, 2), (0, 2)))
        if not 375. <= span <= 3000.:
            continue
        first, mid, last = triple[a], triple[3-a-b], triple[b]
        dx, dy = last[0]-first[0], last[1]-first[1]
        spacing = span/2.
        ratio = [p[2]/spacing for p in triple]
        spread = max(ratio)/min(ratio)
        if min(ratio) < .135 or max(ratio) > .43 or spread > 1.28:
            continue
        passed_size = True
        relative_mid = math.hypot(mid[0]-first[0]-dx/2, mid[1]-first[1]-dy/2)/spacing
        if relative_mid > .080:
            continue
        passed_line = True
        if calibrated:
            u, v = ref[2][0]-ref[0][0], ref[2][1]-ref[0][1]
            if not .88 <= span/math.hypot(u, v) <= 1.12:
                continue
            if abs(dx*v-dy*u) > .26*span*math.hypot(u, v):
                continue
            flip = dx*u+dy*v < 0.
        else:
            flip = (dx if abs(dx) > abs(dy) else dy) < 0.
        if flip:
            first, last = last, first
        pts = (first[:2], mid[:2], last[:2])
        yaw = math.degrees(math.atan2(last[1]-first[1], last[0]-first[0]))
        mean = sum(ratio)/3.
        loss = relative_mid + .12*(spread-1.) + .35*min(abs(mean-.2), abs(mean-1/3))
        choices.append((loss, pts, yaw, mid[2]/2.))
    if not choices:
        report["reason"] = ("候选不足三件" if len(faces) < 3 else
                            "尺寸比例或尺度不一致" if not passed_size else
                            "未共线等距" if not passed_line else "间距或方向与标定不符")
    return choices


def _same_objects(a, b):
    # Deduplicate only spatially corresponding triplets. The smaller caps
    # can be offset by perspective, but must lie inside their own bodies.
    ra, rb = a[3], b[3]
    tolerance = 4.
    if min(ra, rb) < .82*max(ra, rb):
        tolerance = max(tolerance, .50*max(ra, rb))
    return all(math.dist(p, q) <= tolerance for p, q in zip(a[1], b[1]))


def top_triplet(frame, config, *, diagnostics=None):
    """Require a unique consistent triple. Endpoints determine yaw, #2 gives XY."""
    report = diagnostics if diagnostics is not None else {}
    report.update(count=0, reason="未见实心轮廓")
    for faces in _face_sets(frame, report):
        distinct = []
        for u, v, d in sorted(faces, key=lambda p: -p[2]):
            if all(math.hypot(u-x, v-y) > .27*diam for x, y, diam in distinct):
                distinct.append((u, v, d))
        report["count"] = len(distinct)
        if len(distinct) < 3:
            report["reason"] = "实心物料不足三件"
            continue
        choices = sorted(_choices(faces, config, report))
        if choices:
            break
    else:
        return None
    winner = choices[0]
    for other in choices[1:]:
        if other[0]-choices[0][0] >= .045:
            break
        if not _same_objects(choices[0], other):
            report["reason"] = "存在多组不同位置的候选"
            return None
        # When both scales explain the same positions equally well, prefer
        # complete silhouettes. They remain visible if cap contrast vanishes.
        if winner[3] < .82*other[3]:
            winner = other
    loss, pts, yaw, radius = winner
    report["reason"] = ""
    return dict(source="tops", centers=pts, middle=pts[1], radius=radius, yaw=yaw,
                confidence=max(.9, 1.-loss), circle_support=1., line_quality=1.,
                segments=(), top_angle=None, bottom_angle=None)
