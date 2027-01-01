"""Three-ring reachability in the aligned OPS frame. No motor commands here."""

from __future__ import annotations


import math
from .geometry import in_body, MotionError, body_target, displacement, safe_target
from .camera_ops_extrinsic import active
from .station_calibration import FIXED, dot
from .workcell_config import checked, number
from .workcell_geometry import ring_observation

MAX_SHIFT_MM = 200.0
X_PAD_MM = 2.0
R_PAD_DEG = 2.0
EPS = 1.0e-8


class RingUnreachable(ValueError):
    """A valid observation outside the checked direct and straight-shift workspace."""


def check_envelope(nominal, pose):
    x, y, yaw = displacement(nominal, pose)
    if not (abs(x) <= 220.0 + EPS and abs(y) <= 170.0 + EPS and abs(yaw) <= 12.0 + EPS):
        raise MotionError("三环工位超出前后 ±220 mm、横向 ±170 mm 或偏航 ±12° 包络")


def check_shift(aligned, pose):
    shift, side, yaw = displacement(aligned, pose)
    if not (abs(shift) <= MAX_SHIFT_MM + EPS and abs(side) <= 22.0 + EPS and abs(yaw) <= 5.0 + EPS):
        raise MotionError(f"直行补行程 OPS 偏移异常 X={shift:+.2f} Y={side:+.2f} mm yaw={yaw:+.3f}°")
    return shift, side, yaw


def _difference(a, b):
    return a[0] - b[0], a[1] - b[1]


def _sum(a, b):
    return a[0] + b[0], a[1] + b[1]


def trim_for(poses, idx):
    row = getattr(poses, "ring_trim", {}).get(str(idx), {})
    delta = number(row.get("dx_mm", 0.0), "X 微调"), number(row.get("dr_deg", 0.0), "R 微调")
    if abs(delta[0]) > 5 or abs(delta[1]) > 3:
        raise ValueError("环位微调超限")
    return delta


def _projection(poses, stage, idx, nominal, uv):
    ext = active(poses)
    if not ext or stage not in FIXED:
        raise MotionError("需要本工位有效相机外参")
    return ext.body(uv), ext.inverse_px


def transformed_uv(poses, stage, idx, nominal, uv, delta):
    """p' = p + inv(B)[R(-yaw)(q-t)-q]. Always start at the aligned exposure."""
    q, inv = _projection(poses, stage, idx, nominal, uv)
    dx, dy, yaw = delta
    moved = in_body(q[0] - dx, q[1] - dy, math.radians(yaw))
    ext = active(poses)
    if ext and ext.optics:
        return ext.pixel(moved)
    return _sum(uv, dot(inv, _difference(moved, q)))


def _real_roots(coefficients, lo=-1.0, hi=1.0):
    """Real polynomial roots bracketed by derivative roots, including tangencies."""
    coeff = list(coefficients)
    scale = max(map(abs, coeff))
    if scale == 0.0:
        return []
    coeff = [x / scale for x in coeff]
    while len(coeff) > 1 and abs(coeff[-1]) < 1.0e-14:
        coeff.pop()
    if len(coeff) < 2:
        return []
    if len(coeff) == 2:
        root = -coeff[0] / coeff[1]
        return [root] if lo <= root <= hi else []

    def value(x):
        result = 0.0
        for c in reversed(coeff):
            result = result * x + c
        return result

    cuts = [lo, *_real_roots([i * c for i, c in enumerate(coeff) if i], lo, hi), hi]
    roots = [t for t in cuts if abs(value(t)) < 1.0e-11]
    for a, b in zip(cuts, cuts[1:]):
        fa = value(a)
        if fa * value(b) >= 0:
            continue
        for _ in range(58):
            mid = (a + b) / 2.0
            if value(mid) * fa > 0:
                a = mid
            else:
                b = mid
        roots.append((a + b) / 2.0)
    return sorted(set(roots))


def _radial_boundaries(model, uv, slope, bounds, lo, hi):
    # Along the measured pixel line, undistortion is cubic. Intersect that
    # cubic with the radial circles and sector rays in the ideal image.
    center, half = (lo + hi) * 0.5, (hi - lo) * 0.5
    c = complex(model.cx, model.cy)
    a = complex(*uv) + complex(*slope) * center - c
    b = complex(*slope) * half
    k = model.k1_radial * 1.0e-6
    d0, d1, d2 = 1.0 + k * abs(a) ** 2, 2.0 * k * (a * b.conjugate()).real, k * abs(b) ** 2
    curve = [c - complex(model.u_O, model.v_O) + a * d0, a * d1 + b * d0, a * d2 + b * d1, b * d2]
    norm = [0.0] * 7
    for i, v in enumerate(curve):
        for j, w in enumerate(curve):
            norm[i + j] += (v * w.conjugate()).real
    candidates = {lo, hi, 0.0}

    def add(poly):
        candidates.update(center + half * t for t in _real_roots(poly))

    add([i * v for i, v in enumerate(norm) if i])
    for x in bounds[:2]:
        add([norm[0] - ((model.L0_mm + x) * model.ppm) ** 2, *norm[1:]])
    for angle in (*bounds[2:], -90.0):
        theta = model.theta0_rad + model.s_r * math.radians(angle)
        add([(v * complex(math.cos(theta), -math.sin(theta))).imag for v in curve])
    return sorted(candidates, key=lambda t: (abs(t), t))


def _boundaries(model, uv, slope, bounds, lo, hi):
    """Exact intersections of an affine pixel line with a polar annular sector.

    Feasibility can change only at a circle, an angle ray, the inverse's
    wrap seam or a travel endpoint. No raster step or monotonic-X assumption.
    """
    if getattr(model, "k1_radial", 0.0):
        return _radial_boundaries(model, uv, slope, bounds, lo, hi)
    x0, x1, r0, r1 = bounds
    u, v = uv[0] - model.u_O, uv[1] - model.v_O
    a, b = slope
    d = a * a + b * b
    mid = -(u * a + v * b) / d
    near_sq = (u * b - v * a) ** 2 / d
    points = {lo, hi, 0.0, mid}
    for x in (x0, x1):
        radius = (model.L0_mm + x) * model.ppm
        span_sq = (radius * radius - near_sq) / d
        if span_sq >= -EPS:
            span = math.sqrt(max(0.0, span_sq))
            points.update((mid - span, mid + span))
    for r in (r0, r1, -90.0):
        theta = model.theta0_rad + model.s_r * math.radians(r)
        c, s = math.cos(theta), math.sin(theta)
        denom = a * s - b * c
        if abs(denom) > 1.0e-12:
            cross = (v * c - u * s) / denom
            points.add(cross)
            # HandEye.inverse wraps at -90/270. Only one side of that
            # discontinuity may belong to the admissible angular interval.
            if r == -90.0:
                points.update((cross - 1.0e-7, cross + 1.0e-7))
    return sorted(
        {max(lo, min(hi, p)) for p in points if lo - EPS <= p <= hi + EPS},
        key=lambda step: (abs(step), step),
    )


def direct_bounds(poses):
    x, r = poses.limits["x"], poses.limits["r"]
    margin = number(getattr(poses, "assist_margin_mm", 2.0), "assist_margin_mm")
    if not 0.0 <= margin < x["max_limit"] - x["min_limit"]:
        raise ValueError("直放余量 assist_margin_mm 无效")
    return x["min_limit"], x["max_limit"] - margin, r["min_limit"], r["max_limit"]


def _boundary_value(value, low, high):
    # Cancel floating-point roundoff at an analytic intersection only.
    for endpoint in (low, high):
        if abs(value - endpoint) <= 1.0e-10:
            return endpoint
    return value


class RingTarget:
    """One immutable aligned observation, reused across place and pickup."""

    def __init__(self, poses, idx, stacked=False, pixels=(), *, ground_plane=False):
        self.poses, self.idx, self.stacked = poses, idx, stacked
        self.model, self.uv, self.z, self.source = ring_observation(
            poses, idx, stacked, pixels, ground_plane=ground_plane
        )
        self.dx, self.dr = trim_for(poses, idx)
        self.image_origin = None
        self.direct = direct_bounds(poses)
        xmin, xmax, rmin, rmax = self.direct
        self.inner = xmin + X_PAD_MM, xmax - X_PAD_MM, rmin + R_PAD_DEG, rmax - R_PAD_DEG

    def _hit(self, uv, step, total, *, inner=False):
        x, r = self.model.inverse(*uv)
        x, r = x + self.dx, r + self.dr
        xmin, xmax, rmin, rmax = self.inner if inner else self.direct
        x = _boundary_value(x, xmin, xmax)
        r = _boundary_value(r, rmin, rmax)
        if not (xmin <= x <= xmax and rmin <= r <= rmax):
            return None
        checked("x", x, self.poses.limits)
        checked("r", r, self.poses.limits)
        return dict(
            x=x,
            r=r,
            z=self.z,
            source=self.source,
            step_mm=step,
            shift_target_mm=total,
            reach="assist" if step else "direct",
        )

    def direct_hit(self):
        return self._hit(self.uv, 0.0, 0.0)

    def plan(self, stage, field, nominal, aligned, actual, *, measured_only=False, settling=False):
        if stage not in FIXED or (stage == "STORAGE_2") != self.stacked:
            raise ValueError("环位层高与工位不一致")
        check_envelope(nominal, actual)
        delta = check_shift(aligned, actual)
        shift, _, yaw = delta
        # Re-observation resets the image anchor, never the cumulative ±200 mm budget.
        image_origin = aligned if self.image_origin is None else self.image_origin
        delta = displacement(image_origin, actual)
        uv = (
            transformed_uv(self.poses, stage, self.idx, nominal, self.uv, delta)
            if any(delta)
            else self.uv
        )
        hit = self._hit(uv, 0.0, shift, inner=measured_only or settling)
        if hit:
            return hit
        if measured_only:
            raise MotionError(f"{self.idx} 号环停稳后实测解未进入补行程安全区间，禁止抓放")
        if settling and self._hit(uv, 0.0, shift) is None:
            raise MotionError(f"{self.idx} 号环停稳后实测解超出直放区间，禁止抓放")
        if field is None:
            raise ValueError("缺少工位地图，禁止直行补行程")
        checked("x", 2.0, self.poses.limits)
        _, inv = _projection(self.poses, stage, self.idx, nominal, self.uv)
        slope = dot(inv, (-1.0, 0.0))
        # Move along the CURRENT heading. Total displacement is bounded in
        # the original aligned axes, even after a small measured yaw drift.
        cos_yaw = math.cos(math.radians(yaw))
        lo, hi = (-MAX_SHIFT_MM - shift) / cos_yaw, (MAX_SHIFT_MM - shift) / cos_yaw
        blocked = None
        xmin, xmax, rmin, rmax = self.inner
        comfort_max_x = xmax - 10.0
        regions = [(xmin, xmax, rmin, rmax)]
        if not settling and getattr(self.poses, "ring_comfort", True):
            if max(rmin, 30.0) < rmax:
                regions.insert(0, (xmin, xmax, max(rmin, 30.0), rmax))
                if comfort_max_x > xmin:
                    regions.insert(0, (xmin, comfort_max_x, max(rmin, 30.0), rmax))
        candidates = set()
        ext = active(self.poses)
        # In calibrated coordinates an exact boundary hit can consume the
        # whole landing tolerance. Prefer an interior solution on the first
        # move, retaining both the hard bounds and every measured-stop gate.
        if not settling and ext and ext.optics and getattr(self.poses, "ring_comfort", True):
            interior = []
            for a, b, c, d in regions:
                if a + 1.5 < b and c + 0.4 < d:
                    interior.append((a + 0.75, b - 0.75, c + 0.20, d - 0.20))
                interior.append((a, b, c, d))
            regions = interior
        ray_uv = tuple(map(float, ext.lens.points(uv))) if ext and ext.optics else uv
        for x0, x1, r0, r1 in regions:
            bounds = (x0 - self.dx, x1 - self.dx, r0 - self.dr, r1 - self.dr)
            candidates.update(_boundaries(self.model, ray_uv, slope, bounds, lo, hi))
        best = None
        for step in sorted(candidates, key=lambda s: (abs(s), s)):
            if abs(step) < EPS:
                continue
            target = body_target(actual, forward_mm=step, left_mm=0.0, yaw_deg=0.0)
            planned = displacement(aligned, target)
            projected = transformed_uv(
                self.poses, stage, self.idx, nominal, self.uv, displacement(image_origin, target)
            )
            hit = self._hit(projected, step, planned[0], inner=True)
            if hit is None:
                continue
            try:
                check_envelope(nominal, target)
                check_shift(aligned, target)
                safe_target(field, actual, target, exact=True)
            except MotionError as exc:
                blocked = exc
                continue
            rank = next(
                i
                for i, (a, b, c, d) in enumerate(regions)
                if a - EPS <= hit["x"] <= b + EPS and c - EPS <= hit["r"] <= d + EPS
            )
            if rank == 0:
                return hit
            if best is None or rank < best[0]:
                best = rank, hit
        if best:
            return best[1]
        why = str(blocked) if blocked else "X/R 无安全解"
        raise RingUnreachable(f"{stage} {self.idx} 号环在 ±200 mm 直行范围内不可达，{why}")
