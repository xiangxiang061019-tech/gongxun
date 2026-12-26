"""Three-ring reachability in the aligned OPS frame. No motor commands here."""
from __future__ import annotations

from functools import lru_cache
import json
import math

from .drive_plan import Pose, in_body
from .camera_ops_extrinsic import active, map_pixels, principal_point
from .field_layout import dynamic_field, load_layout, locations, template, validate_layout
from .station_calibration import FIXED, dot, mapping_from, pixel_motion, view_pose
from .station_nudge import MotionError, body_target, displacement, safe_target
from .workcell_config import checked, number
from .workcell_geometry import ring_observation

MAX_SHIFT_MM = 200.
X_PAD_MM = 2.
R_PAD_DEG = 2.
EPS = 1.e-8


class RingUnreachable(ValueError):
    """A valid observation outside the checked direct and straight-shift workspace."""


def check_envelope(nominal, pose):
    x, y, yaw = displacement(nominal, pose)
    if not (abs(x) <= 220.+EPS and abs(y) <= 170.+EPS and abs(yaw) <= 12.+EPS):
        raise MotionError("三环工位超出前后 ±220 mm、横向 ±170 mm 或偏航 ±12° 包络")


def check_shift(aligned, pose):
    shift, side, yaw = displacement(aligned, pose)
    if not (abs(shift) <= MAX_SHIFT_MM+EPS and abs(side) <= 5. and abs(yaw) <= 1.):
        raise MotionError(f"直行补行程 OPS 偏移异常 X={shift:+.2f} Y={side:+.2f} mm yaw={yaw:+.3f}°")
    return shift, side, yaw


def _inverse(matrix):
    (a, b), (c, d) = matrix
    det = a*d-b*c
    if abs(det) < 1.e-10:
        raise ValueError("底盘映射不可逆，请重标工位")
    return ((d/det, -b/det), (-c/det, a/det))


def _difference(a, b):
    return a[0]-b[0], a[1]-b[1]


def _sum(a, b):
    return a[0]+b[0], a[1]+b[1]


def _field_point(stage, index, nominal):
    if stage not in FIXED:
        raise ValueError("仅三环工位允许直行补行程")
    station = stage.rsplit("_", 1)[0].lower()
    x, y = template()["stations"][station]["rings"][index-1]
    return displacement(nominal, Pose(.001*x, .001*y, nominal.yaw))[:2]


def _projection(poses, stage, idx, nominal, uv):
    ext = active(poses)
    if ext:
        if stage not in FIXED:
            raise ValueError("仅三环工位允许直行补行程")
        # Includes the real OPS origin, independently of the arm's R pivot.
        return ext.body(uv), ext.inverse_px
    # M maps the observed error to the CORRECTION, -measured chassis motion.
    # Thus B=M[:2,:2] A is body mm per pixel of a *stationary object*.
    # ring_observation already transfers stack differentials to ground pixels.
    mapping = mapping_from(poses.visual_docs["rings"], "rings", view_pose(poses, "rings"))
    b = pixel_motion(mapping.affine, mapping.matrix)
    pts = mapping.centres
    baseline = dot(b, _difference(pts[0], pts[2]))
    expected = _difference(_field_point(stage, 1, nominal), _field_point(stage, 3, nominal))
    if sum(v*w for v, w in zip(baseline, expected)) <= 0. or abs(baseline[1]) >= abs(baseline[0]):
        raise ValueError("三环底盘映射方向与场地图不符，请核对环号和微动标定")
    # The OPS origin need not coincide with the arm's R pivot. Anchor a
    # calibrated reference at its physical ring, including measured image error.
    q = _sum(_field_point(stage, idx, nominal), dot(b, _difference(uv, pts[idx-1])))
    return q, _inverse(b)


def transformed_uv(poses, stage, idx, nominal, uv, delta):
    """p' = p + inv(B)[R(-yaw)(q-t)-q]. Always start at the aligned exposure."""
    q, inv = _projection(poses, stage, idx, nominal, uv)
    dx, dy, yaw = delta
    moved = in_body(q[0]-dx, q[1]-dy, math.radians(yaw))
    return _sum(uv, dot(inv, _difference(moved, q)))


def _boundaries(model, uv, slope, bounds, lo, hi):
    """Exact intersections of an affine pixel line with a polar annular sector.

    Feasibility can change only at a circle, an angle ray, the inverse's
    wrap seam or a travel endpoint. No raster step or monotonic-X assumption.
    """
    x0, x1, r0, r1 = bounds
    u, v = uv[0]-model.u_O, uv[1]-model.v_O
    a, b = slope
    d = a*a + b*b
    mid = -(u*a+v*b)/d
    near_sq = (u*b-v*a)**2/d
    points = {lo, hi, 0.}
    for x in (x0, x1):
        radius = (model.L0_mm+x)*model.ppm
        span_sq = (radius*radius-near_sq)/d
        if span_sq >= -EPS:
            span = math.sqrt(max(0., span_sq))
            points.update((mid-span, mid+span))
    for r in (r0, r1, -90.):
        theta = model.theta0_rad + model.s_r*math.radians(r)
        c, s = math.cos(theta), math.sin(theta)
        denom = a*s-b*c
        if abs(denom) > 1.e-12:
            cross = (v*c-u*s)/denom
            points.add(cross)
            # HandEye.inverse wraps at -90/270. Only one side of that
            # discontinuity may belong to the admissible angular interval.
            if r == -90.:
                points.update((cross-1.e-7, cross+1.e-7))
    return sorted({max(lo, min(hi, p)) for p in points if lo-EPS <= p <= hi+EPS},
                  key=lambda step: (abs(step), step))


def direct_bounds(poses):
    x, r = poses.limits["x"], poses.limits["r"]
    margin = number(getattr(poses, "assist_margin_mm", 2.), "assist_margin_mm")
    if not 0. <= margin < x["max_limit"]-x["min_limit"]:
        raise ValueError("直放余量 assist_margin_mm 无效")
    return x["min_limit"], x["max_limit"]-margin, r["min_limit"], r["max_limit"]


def _boundary_value(value, low, high):
    # Cancel floating-point roundoff at an analytic intersection only.
    for endpoint in (low, high):
        if abs(value-endpoint) <= 1.e-10:
            return endpoint
    return value


class RingTarget:
    """One immutable aligned observation, reused across place and pickup."""

    def __init__(self, poses, idx, stacked=False, pixels=(), *, ground_plane=False):
        self.poses, self.idx, self.stacked = poses, idx, stacked
        self.model, self.uv, self.z, self.source = ring_observation(
            poses, idx, stacked, pixels, ground_plane=ground_plane)
        self.direct = direct_bounds(poses)
        xmin, xmax, rmin, rmax = self.direct
        self.inner = xmin+X_PAD_MM, xmax-X_PAD_MM, rmin+R_PAD_DEG, rmax-R_PAD_DEG

    def _hit(self, uv, step, total, *, inner=False):
        x, r = self.model.inverse(*uv)
        xmin, xmax, rmin, rmax = self.inner if inner else self.direct
        x = _boundary_value(x, xmin, xmax)
        r = _boundary_value(r, rmin, rmax)
        if not (xmin <= x <= xmax and rmin <= r <= rmax):
            return None
        checked("x", x, self.poses.limits)
        checked("r", r, self.poses.limits)
        return dict(x=x, r=r, z=self.z, source=self.source, step_mm=step,
                    shift_target_mm=total, reach="assist" if step else "direct")

    def direct_hit(self):
        return self._hit(self.uv, 0., 0.)

    def plan(self, stage, field, nominal, aligned, actual, *, measured_only=False, settling=False):
        if stage not in FIXED or (stage == "STORAGE_2") != self.stacked:
            raise ValueError("环位层高与工位不一致")
        check_envelope(nominal, actual)
        delta = check_shift(aligned, actual)
        shift, _, yaw = delta
        uv = (transformed_uv(self.poses, stage, self.idx, nominal, self.uv, delta)
              if any(delta) else self.uv)
        hit = self._hit(uv, 0., shift, inner=measured_only or settling)
        if hit:
            return hit
        if measured_only:
            raise MotionError(f"{self.idx} 号环停稳后实测解未进入补行程安全区间，禁止抓放")
        if settling and self._hit(uv, 0., shift) is None:
            raise MotionError(f"{self.idx} 号环停稳后实测解超出直放区间，禁止抓放")
        if field is None:
            raise ValueError("缺少工位地图，禁止直行补行程")
        checked("x", 0., self.poses.limits)
        _, inv = _projection(self.poses, stage, self.idx, nominal, self.uv)
        slope = dot(inv, (-1., 0.))
        # Move along the CURRENT heading. Total displacement is bounded in
        # the original aligned axes, even after a small measured yaw drift.
        cos_yaw = math.cos(math.radians(yaw))
        lo, hi = (-MAX_SHIFT_MM-shift)/cos_yaw, (MAX_SHIFT_MM-shift)/cos_yaw
        blocked = None
        for step in _boundaries(self.model, uv, slope, self.inner, lo, hi):
            if abs(step) < EPS:
                continue
            target = body_target(actual, forward_mm=step, left_mm=0., yaw_deg=0.)
            planned = displacement(aligned, target)
            projected = transformed_uv(self.poses, stage, self.idx, nominal, self.uv, planned)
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
            return hit
        why = str(blocked) if blocked else "X/R 无安全解"
        raise RingUnreachable(f"{stage} {self.idx} 号环在 ±200 mm 直行范围内不可达，{why}")


@lru_cache(maxsize=2)
def _preview_field(layout_json, alpha=0.):
    return dynamic_field(json.loads(layout_json), ops_mount_yaw_deg=alpha)


def _ring_field(layout):
    from .ops_settings import load_ops_calibration
    return _preview_field(json.dumps(layout, sort_keys=True), load_ops_calibration().ops_mount_yaw_deg)


def nominal_ring(poses, stage, nominal, idx):
    ext = active(poses)
    if not ext:
        raise ValueError("未启用相机-OPS 外参")
    stacked = stage == "STORAGE_2"
    if stacked:
        principal_point(ext, poses.hand_eye_scan)
    ring = RingTarget(poses, idx, stacked, map_pixels(ext, stage, nominal), ground_plane=True)
    ring.source = "地图预估"
    return ring


def preview_ring(poses, idx, stacked=False, pixels=(), *, layout=None):
    if active(poses) and not pixels:
        layout = validate_layout(layout if layout is not None else load_layout())
        field = _ring_field(layout)
        docks = locations(layout)
        plans = {}
        for stage in (("STORAGE_2",) if stacked else ("ROUGH_1", "STORAGE_1")):
            key = stage.rsplit("_", 1)[0]
            nominal = docks[key]
            ring = nominal_ring(poses, stage, nominal, idx)
            plans[key] = ring.plan(stage, field, nominal, nominal, nominal)
        hit = next(iter(plans.values())).copy()
        hit["station_steps"] = {name: plan["step_mm"] for name, plan in plans.items()}
        if any(hit["station_steps"].values()):
            hit["reach"] = "assist"
        return hit
    ring = RingTarget(poses, idx, stacked, pixels)
    direct = ring.direct_hit()
    if direct:
        return direct
    layout = validate_layout(layout if layout is not None else load_layout())
    field = _ring_field(layout)
    docks = locations(layout)
    plans = {}
    for stage in (("STORAGE_2",) if stacked else ("ROUGH_1", "STORAGE_1")):
        nominal = docks[stage.rsplit("_", 1)[0]]
        plans[stage] = ring.plan(stage, field, nominal, nominal, nominal)
    hit = next(iter(plans.values())).copy()
    hit["station_steps"] = {name.rsplit("_", 1)[0]: plan["step_mm"] for name, plan in plans.items()}
    return hit
