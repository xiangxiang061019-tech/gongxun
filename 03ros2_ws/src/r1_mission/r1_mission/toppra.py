"""Path-velocity decomposition for the V6 timed Hermite transport.

Lengths, velocities and accelerations below are SI. Geometry is in mm up to
the arc integration. No actuator polarity or board-specific coordinate patch.
"""

from __future__ import annotations

import ctypes as C
from dataclasses import dataclass, replace
from concurrent.futures import ThreadPoolExecutor
import math
import numpy as np

from .spline import (
    STAGES,
    CBF_EN,
    ZONE_DEPART,
    ZONE_RETURN,
    ROLLING_EXIT,
    stops,
    Curve,
    certify,
    proposals,
    fly_curves,
    FLY,
)

ARM = 0.2246
SLIDE = 1.45
PER_RPM = math.tau * 0.0375 / 60.0
WHEEL_V, WHEEL_A = 280 * PER_RPM, 540 * PER_RPM
ROWS = np.array([[1, -SLIDE, -ARM], [1, SLIDE, ARM], [1, -SLIDE, ARM], [1, SLIDE, -ARM]])
JERK_TIME = 0.085


@dataclass(frozen=True)
class Profile:
    curve: Curve
    length: float
    v_init: float
    v_peak: float
    v_final: float
    a_max: float
    d_left_cmm: int
    d_right_cmm: int
    cbf_margin_cmm: int
    cbf_gamma_x100: int
    seconds: float
    clearance_mm: float

    def payload(self):
        c = self.curve
        flags = c.flags | (ROLLING_EXIT if self.v_final > 0 else 0)
        return (
            flags,
            c.a[0] * 0.001,
            c.a[1] * 0.001,
            c.yaw,
            c.ta[0] * 0.001,
            c.ta[1] * 0.001,
            c.b[0] * 0.001,
            c.b[1] * 0.001,
            c.yaw + c.sweep,
            c.tb[0] * 0.001,
            c.tb[1] * 0.001,
            c.sweep,
            self.length,
            self.v_init,
            self.v_peak,
            self.v_final,
            self.a_max,
            c.ta_yaw,
            c.tb_yaw,
            self.d_left_cmm,
            self.d_right_cmm,
            self.cbf_margin_cmm,
            self.cbf_gamma_x100,
        )


@dataclass(frozen=True)
class Leg:
    stage: str
    segments: tuple[Profile, ...]
    optimum_s: float
    scale: float
    flags: int = 1
    audit: tuple = ()

    @property
    def seconds(self):
        return sum(p.seconds for p in self.segments)


def jets(c, u):
    """Analytic d(body wheel displacement)/ds and its arc derivative."""
    u = np.asarray(u)
    d = np.subtract(c.b, c.a) * 0.001
    ta, tb = np.asarray(c.ta) * 0.001, np.asarray(c.tb) * 0.001
    b = 3 * d - 2 * ta - tb
    e = ta + tb - 2 * d
    t = u[:, None]
    p = ta + t * (2 * b + 3 * t * e)
    pp = 2 * b + 6 * t * e
    rate = np.hypot(*p.T)
    if min(rate) < 1.0e-5:
        raise ValueError("退化样条")
    y2 = 3 * c.sweep - 2 * c.ta_yaw - c.tb_yaw
    y3 = c.ta_yaw + c.tb_yaw - 2 * c.sweep
    yaw = c.yaw + u * (c.ta_yaw + u * (y2 + u * y3))
    dyaw = c.ta_yaw + u * (2 * y2 + 3 * u * y3)
    h = dyaw / rate
    dh = (2 * y2 + 6 * u * y3 - dyaw * (p * pp).sum(1) / rate**2) / rate**2
    psi = np.arctan2(p[:, 1], p[:, 0]) - yaw
    k = (p[:, 0] * pp[:, 1] - p[:, 1] * pp[:, 0]) / rate**3
    x, y = np.cos(psi), np.sin(psi)
    g = np.column_stack((x, y, h)) @ ROWS.T
    dg = np.column_stack((-y * (k - h), x * (k - h), dh)) @ ROWS.T
    return rate, g, dg, k, h


def transition(dv, a):
    return dv / a + JERK_TIME if dv >= a * JERK_TIME else 2 * math.sqrt(max(0, dv) * JERK_TIME / a)


def travel(v, w, a):
    return (w + v) * 0.5 * transition(abs(w - v), a)


def duration(length, vi, vp, vf, a):
    lo = max(vi, vf)

    def need(v):
        return travel(v, vi, a) + travel(v, vf, a)

    if lo > vp + 1.0e-10 or need(lo) > length + 1.0e-7:
        raise ValueError("七段速度剖面无法接续")
    if need(vp) > length:
        for _ in range(35):
            mid = 0.5 * (lo + vp)
            if need(mid) > length:
                vp = mid
            else:
                lo = mid
        vp = lo
    return transition(vp - vi, a) + transition(vp - vf, a) + max(0, length - need(vp)) / vp


def _reach(lib, ds, g, dg, acc, v2):
    ds, g, dg, acc, v2 = (np.ascontiguousarray(v, dtype=np.float64) for v in (ds, g, dg, acc, v2))
    n = len(ds)
    if not (len(v2) == n + 1 and len(acc) == n and g.shape == dg.shape == (n, 8)):
        raise ValueError("invalid TOPP dimensions")
    ctrl = np.empty(n + 1)
    x = np.empty(n + 1)
    f = lib.reach
    error = f(
        n,
        *(v.ctypes.data for v in (ds, g, dg, acc, v2)),
        WHEEL_A * 0.984,
        ctrl.ctypes.data,
        x.ctypes.data,
    )
    if error:
        raise ValueError(f"不可控速度区间 {error}")
    return np.sqrt(x)


@dataclass
class Span:
    c: Curve
    ds: np.ndarray
    g: np.ndarray
    dg: np.ndarray
    cap: np.ndarray
    acc: float
    limit: float
    left: int
    right: int
    margin: int
    gap: float

    @property
    def length(self):
        return float(self.ds.sum())


def _wire_jet(c, end):
    """Evaluate the actual binary32 Hermite derivatives at a serialization knot.

    Loss of precision in a short segment matters twice after division by
    ds/du. Keep additional room for fused multiply-add differences on target.
    """
    f = np.float32
    a, b, ta, tb = (np.asarray([c.a, c.b, c.ta, c.tb], dtype=float) * 0.001).astype("f")
    ta, tb = np.r_[ta, f(c.ta_yaw)], np.r_[tb, f(c.tb_yaw)]
    delta = np.r_[b - a, f(c.sweep)]
    p = delta * f(3) - ta * f(2) - tb
    q = ta + tb - delta * f(2)
    d = ta + (p * f(2) + q * f(3)) if end else ta
    dd = p * f(2) + q * f(6) if end else p * f(2)
    speed = np.sqrt(d[0] ** 2 + d[1] ** 2).astype("f")
    if speed < f(0.00001):
        raise ValueError("序列化后样条退化")
    tangent = d * (f(1) / speed)
    curvature = (dd - tangent * (tangent[:2] * dd[:2]).sum()) * (f(1) / (speed * speed))
    return tangent, curvature


def _wire_continuous(c, d):
    t, k = _wire_jet(c, True)
    u, h = _wire_jet(d, False)
    return np.linalg.norm(t - u) < 0.00006 and np.linalg.norm(k - h) < 0.00065


def _wire_joins(curves):
    """First failed join (1-based), or zero. Vectorize the float32 wire law.

    The subtraction of the two rounded endpoints must be performed *after*
    rounding to float32. The yaw sweep is transmitted as a separate field.
    The scalar _wire_jet above remains the reference for an isolated pair.
    """
    if len(curves) < 2:
        return 0
    q = np.asarray([c.vector() for c in curves], dtype=np.float64)
    xy = (q[:, :8] * 0.001).astype("f")
    d = np.empty((3, len(q), 3), dtype="f")
    d[0, :, :2] = xy[:, 2:4] - xy[:, :2]
    d[1, :, :2], d[2, :, :2] = xy[:, 4:6], xy[:, 6:8]
    d[:, :, 2] = q[:, 9:12].T
    delta, ta, tb = d
    p = delta * 3.0 - ta * 2.0 - tb
    cube = ta + tb - delta * 2.0
    v = np.concatenate((ta[1:], (ta + (p * 2.0 + cube * 3.0))[:-1]))
    a = np.concatenate((p[1:] * 2.0, (p * 2.0 + cube * 6.0)[:-1]))
    rate = np.sqrt(v[:, 0] * v[:, 0] + v[:, 1] * v[:, 1])
    if not np.all(rate >= 1.0e-5):
        raise ValueError("序列化后样条退化")
    unit = v * (np.float32(1.0) / rate)[:, None]
    normal = (a - unit * (unit[:, :2] * a[:, :2]).sum(1)[:, None]) / (rate * rate)[:, None]
    n = len(curves) - 1
    ok = (np.linalg.norm(unit[:n] - unit[n:], axis=1) < 0.00006) & (
        np.linalg.norm(normal[:n] - normal[n:], axis=1) < 0.00065
    )
    return 0 if ok.all() else int(np.argmin(ok)) + 1


def _reserve(c):
    # The tracking controller has a finite delay. Require an additional
    # 3.5 mm on open spans. At the vertical wall the stationary body has
    # only 10 mm of lateral clearance. Keep the end-wall reserve there
    # and keep the original 5 mm limit on the protected berth spans.
    if c.flags & (ZONE_DEPART | ZONE_RETURN):
        return 5.0
    if c.aperture and c.ceiling <= 0.13:
        return 9.7
    if min(c.a[1], c.b[1]) < 475 and max(abs(c.a[0] - 1200), abs(c.b[0] - 1200)) > 980.0:
        return 9.7
    return 11.5


def _span(field, c, scale):
    certify(field, c, _reserve(c))
    return _mesh(field, c, scale)


def _mesh(field, c, scale):
    n = 64
    ds = np.empty(n)
    g, dg = np.empty((2, n + 1, 4))
    cap = np.empty(n + 1)
    summary = np.zeros(14 + 16 * 6)
    mesh = field.native.r1_mesh
    D = C.c_double
    rc = mesh(
        *field.args,
        (D * 12)(*c.vector()),
        scale,
        n,
        *(a.ctypes.data for a in (ds, g, dg, cap, summary)),
    )
    if rc < 0:
        raise ValueError(f"样条或走廊无效 {rc} {c.a}")
    if rc:
        return None
    limit = min(float(summary[2]), c.ceiling * scale)
    summary[2] = limit
    np.minimum(cap, limit, out=cap)
    p = Span(
        c, ds, g, dg, cap, float(summary[1]), limit, *map(int, summary[8:11]), float(summary[7])
    )
    p.mesh = summary
    return p


def _envelope(lib, spans):
    ds = np.concatenate([p.ds for p in spans])
    g, dg = (
        np.concatenate([np.column_stack((q[:-1], q[1:])) for q in series])
        for series in ([p.g for p in spans], [p.dg for p in spans])
    )
    a = np.concatenate([np.full(len(p.ds), p.acc) for p in spans])
    cap = np.concatenate([p.cap[:-1] for p in spans] + [[0.0]])
    ends = np.cumsum([0] + [len(p.ds) for p in spans])
    cap[0] = 0
    j = _wire_joins([s.c for s in spans])
    if j:
        raise ValueError(f"第 {j} 个结点量化后无法滚动接续")
    for j, (p, q) in enumerate(zip(spans, spans[1:]), 1):
        cap[ends[j]] = min(p.limit, q.limit)
    v = _reach(lib, ds, g, dg, a, cap**2)
    if np.min(v[:-1] + v[1:]) <= 0:
        raise ValueError("不可达的连续零速度")
    return v, ends, float(np.sum(2 * ds / (v[1:] + v[:-1])))


def _project(lib, spans, v, ends):
    table = np.ascontiguousarray([p.mesh for p in spans])
    nodes = np.ascontiguousarray(v[ends])
    result = np.empty((len(spans), 5))
    nodes[0] = nodes[-1] = 0.0
    fit = lib.r1_project
    rc = fit(len(spans), table.ctypes.data, nodes.ctypes.data, result.ctypes.data)
    if rc:
        raise ValueError(f"速度包络无法滚动接续 {rc}")
    profiles = []
    for p, (vi, vp, vf, a, seconds) in zip(spans, result.tolist()):
        profiles.append(
            Profile(p.c, p.length, vi, vp, vf, a, p.left, p.right, p.margin, 3000, seconds, p.gap)
        )
    return tuple(profiles)


def _pinch_limit(p):
    """Limit velocity in a slit with constraints on *both* sides.

    A pair of narrow, almost parallel walls can permit a high speed in
    the curvature envelope, but the residual yaw and lateral lag move an
    outer vertex closer to the opposite wall. Use the span maximum of
    the projected half-width as in the firmware corridor. A one-sided
    approach, a scan or a gap of 15 mm or more is unaffected.
    """
    wider = 0.01 * max(p.left, p.right) - p.mesh[11]
    t = min(1.0, max(0.0, (p.gap - 11.5) / 3.5, (wider - 18.0) / 8.0))
    return 0.235 + 0.765 * t * t * (3.0 - 2.0 * t)


def _slew_reserve(lib, spans, profiles):
    """Leave wheel slew authority when a corner approaches a moving wall.

    The controller may keep the CBF and absolute wheel boxes by dropping
    nominal wheel slew constraints. Anticipate that demand in the retimer.
    These are empirical screens, not changes to any barrier or proof.
    """
    changed = False
    for p, s in zip(spans, profiles):
        speed = min(s.v_peak, p.limit)
        k, h = p.mesh[13], p.mesh[5]  # 1/m, rad/m
        room = 0.01 * (min(p.left, p.right) - p.margin)
        reserve = room - p.mesh[11]  # mm after the static corner support
        if (
            p.c.scan
            or (k < 1.30 and h < 2.50)
            or reserve >= (13.0 if h > 5.0 and k > 3.1 else 7.6)
            or speed <= 0.024
        ):
            continue
        vector = (C.c_double * 12)(*p.c.vector())
        ahead = room - lib.r1_support_ahead(vector, s.v_peak)
        if h > 5.0 and k > 3.1 and ahead < 4.0 and p.length < 0.09:
            cap = 0.80 / h
        elif reserve < 1.5 and k >= 3.1 and ahead < 1.5:
            # Rapidly rotating normal leaves under 1.5 mm for delay.
            cap = 0.25 / k
        elif h >= 2.5 and (
            (reserve < 4.2 and ahead < 1.0)
            or (reserve < 2.1 and h > 3.5 and p.length > 0.12)
            or (reserve < 6.0 and k > 3.1 and p.length < 0.13 and ahead < 2.5)
        ):
            cap = 0.68 / h
        elif k >= 2.0 and (
            (reserve < 4.25 and ahead < 0.08 and p.length > 0.025)
            or (reserve < 2.10 and p.length > 0.20 and h < 0.50 * k)
        ):
            cap = 0.56 / k
        elif (
            k > 1.35
            and 0.025 <= p.length <= 0.30
            and reserve < 5.2
            and h > 0.60
            and (p.length >= 0.09 or ahead < 2.2)
            and (
                h > 1.9
                or ahead < 2.2
                or (p.length < 0.18 and ahead < (4.2 if h > 0.60 * k else 3.6))
            )
        ):
            cap = math.sqrt((0.11 if p.length < 0.09 else 0.30) / k)
        elif k >= 1.30 and p.length < 0.13 and h >= 2.0 and p.gap < 13.0:
            cap = math.sqrt(0.32 / k)
        else:
            continue
        if cap >= speed:
            continue
        # The extra allowance is bounded even when the 24-segment limit
        # prevents isolating the turn. Maintain a nonzero joining speed.
        stretch = min(1.50, 0.50 + 9 * p.length)
        floor = max(0.024, p.length / (p.length / speed + stretch))
        p.limit = p.mesh[2] = max(cap, floor)
        np.minimum(p.cap, p.limit, out=p.cap)
        changed = True
    return changed


def _corner_envelope(lib, spans, profiles):
    """Anticipate high corner approach rates even on a clear centreline.

    This is a second, bounded-cost pass for cells where curvature
    rotates a Frenet wall quickly.  It leaves all geometric margins, the
    firmware CBF and the exposure lane untouched.  Cap the extra time from
    the projected-corner correction at 2 s per constant-speed cell. Ramps are solved again.
    """
    changed = False
    for p, s in zip(spans, profiles):
        if p.c.scan or s.v_peak <= 0.027:
            continue
        slit = _pinch_limit(p)
        if slit < 1.0 and slit < p.limit:
            p.limit = p.mesh[2] = slit
            np.minimum(p.cap, p.limit, out=p.cap)
            changed = True
        room = 0.01 * (min(p.left, p.right) - p.margin)
        if room - p.mesh[11] > 8.0:
            continue
        vector = (C.c_double * 12)(*p.c.vector())
        cap = lib.r1_barrier_limit(vector, s.v_peak, room, 0.11, 0.64)
        # A late change in normal can consume the remaining lateral
        # reserve before the next 100 Hz sample. Limit centripetal
        # acceleration in short turns with little room for lag. The values
        # below are empirical screening thresholds. The swept proof and
        # CBF stay in effect even if these estimates are optimistic.
        # reserve, projected in mm. mesh[13] in 1/m, mesh[5] in rad/m.
        # The 0.10 and 0.32 limits are in m/s^2, 0.70 is in rad/s.
        reserve = room - p.mesh[11]
        curvature = p.mesh[13]
        if reserve < 6.0 and p.length <= 0.28:
            projected = room - lib.r1_support_ahead(vector, s.v_peak)
            # Tight normal rotation, or substantial yaw in the same interval.
            coupled = curvature > 1.3 and p.mesh[5] > 1.75 and reserve < 2.0
            if (curvature > 3.1 or coupled) and (
                reserve < 2.8 or (projected < 1.8 and p.length >= 0.04)
            ):
                cap = min(cap, math.sqrt(0.1 / curvature))
            elif projected < 1.6 and reserve < 2.0 and p.mesh[5] > 1.75:
                # A shallow bend can still rotate a corner quickly.
                cap = min(cap, 0.70 / p.mesh[5])
            elif (
                curvature > 1.3
                and p.mesh[5] > 0.50
                and p.length <= 0.17
                and projected < 3.5
                and reserve < 4.6
            ):
                cap = min(cap, math.sqrt(0.32 / curvature))
        if cap >= s.v_peak:
            continue
        stretch = min(2.0, 0.45 + 4 * p.length)
        floor = max(0.027, p.length / (p.length / s.v_peak + stretch))
        p.limit = p.mesh[2] = min(p.limit, max(cap, floor))
        np.minimum(p.cap, p.limit, out=p.cap)
        changed = True
    # On a long detour a low selected speed can leave more than a second
    # at near constant velocity before a hard stop. Limit braking slew on
    # the final cell so drift feedback can settle inside the fast dock band.
    last = spans[-1]
    chord = math.dist(spans[0].c.a, last.c.b) * 0.001
    decel = last.acc
    if (
        last.length > 0.09
        and sum(p.length for p in spans) > max(2.40, 1.6 * chord)
        and not any(p.c.scan for p in spans)
    ):
        decel = min(decel, 0.50)
    # Long rolling curves with a residual terminal heading slope also
    # produce angular acceleration h*a when v falls to zero. Reserve
    # feedback authority for a heading disturbance during that ramp.
    h = abs(last.c.tb_yaw) * 1000.0 / math.hypot(*last.c.tb)
    if last.length > 0.075 and h > 0.50:
        decel = min(decel, 0.45, 0.36 / h)
    elif last.length > 0.060 and h > 0.25:
        # Even a moderate angular slope can combine with a steep final
        # ramp at low operator speed. Leave angular acceleration and
        # braking headroom for a delayed heading update.
        decel = min(decel, 0.75, 0.32 / h)
    if decel < last.acc:
        last.acc = last.mesh[1] = decel
        changed = True
    return changed


def _refit(curves):
    """Refit the knot roundoff with clamped cubic corrections.

    This is relevant to short CBF cells. Rounding just the endpoints on a
    20 mm span amplifies a 0.1 micrometre displacement by 1/L². Integrate
    the yaw-sweep errors separately, as on the V6.2 MCU. Solve a tridiagonal
    system for the compensating tangents in the original knot parameter.
    """
    n = len(curves)
    dt = [1.0]
    for p, q in zip(curves, curves[1:]):
        dt.append(dt[-1] * math.hypot(*q.ta) / math.hypot(*p.tb))
    scale = np.array(dt)
    wire = [c.wire() for c in curves]
    err = np.zeros((n + 1, 3))
    err[0, :2] = np.subtract(wire[0].a, curves[0].a)
    for i, (w, c) in enumerate(zip(wire, curves), 1):
        err[i, :2] = np.subtract(w.b, c.b)
        err[i, 2] = err[i - 1, 2] + w.sweep - c.sweep
    coeff = np.eye(n + 1)
    rhs = np.zeros_like(err)
    slopes = np.diff(err, axis=0) / scale[:, None]
    for i in range(1, n):
        if (curves[i - 1].flags | curves[i].flags) & (ZONE_DEPART | ZONE_RETURN):
            continue
        left, right = scale[i - 1 : i + 1]
        coeff[i, i - 1 : i + 2] = right, 2 * (left + right), left
        rhs[i] = 3.0 * (right * slopes[i - 1] + left * slopes[i])
    deriv = np.linalg.solve(coeff, rhs)
    result = []
    for i, (c, w) in enumerate(zip(curves, wire)):
        l, r = deriv[i : i + 2] * scale[i]
        if max(abs(l).max(), abs(r).max()) > 0.005:
            raise ValueError("轨迹量化误差过大")
        result.append(
            replace(
                c,
                a=w.a,
                b=w.b,
                sweep=w.sweep,
                ta=tuple(map(float, np.add(c.ta, l[:2]))),
                tb=tuple(map(float, np.add(c.tb, r[:2]))),
                ta_yaw=float(c.ta_yaw + l[2]),
                tb_yaw=float(c.tb_yaw + r[2]),
            )
        )
    return result


def _compact(field, c, scale, budget):
    """Retile one unchanged cubic on a 1/64 parameter lattice.

    Bisection normally minimizes CPU work. On a long detour it can consume
    the SEG budget on almost identical adjacent cells. Search for a longer
    certified cut instead. A failed trial never substitutes for a proof.
    """
    left = 0
    pieces = []
    while left < 64 and len(pieces) < budget:
        lo, hi = left, 64
        best = None
        while hi > lo:
            mid = hi if best is None and hi == 64 else (lo + hi + 1) // 2
            piece = _span(field, c.span(left / 64, mid / 64), scale)
            if piece is None:
                hi = mid - 1
            else:
                lo, best = mid, piece
        if best is None:
            return []
        pieces.append(best)
        left = lo
    return pieces if left == 64 else []


def _reallocate(field, curves, groups, scale, flat):
    """Recover one wire slot from a conservatively bisected long bypass.

    Only combine adjacent children of a single source polynomial. Their
    parameter widths are encoded by Curve.h. A proposed union must pass a
    new continuous proof, corridor construction and binary32 join tests.
    Try to spend the recovered slot immediately on the worst corner.
    """
    if len(flat) != 24 or any(c.departure or c.scan for c in curves):
        return flat

    def score(p):
        room = 0.01 * (min(p.left, p.right) - p.margin)
        if room - p.mesh[11] > 6.0:
            return 8.0
        return room - field.native.r1_support_ahead((C.c_double * 12)(*p.c.vector()), p.limit)

    scores = [score(p) for p in flat]
    hot = min(
        (
            i
            for i, p in enumerate(flat)
            if p.length >= 0.025 and not p.c.flags & (ZONE_DEPART | ZONE_RETURN)
        ),
        key=scores.__getitem__,
        default=None,
    )
    if hot is None or scores[hot] > -0.45:
        return flat
    candidates = []
    base = 0
    for parent, parts in zip(curves, groups):
        first = 0.0
        if len(parts) >= 3 and not parent.flags & (ZONE_DEPART | ZONE_RETURN):
            for j, (p, q) in enumerate(zip(parts, parts[1:]), base):
                last = min(1.0, first + (p.c.h + q.c.h) / parent.h)
                if j != hot and j + 1 != hot and last > first and min(scores[j : j + 2]) > -0.1:
                    candidates.append((min(scores[j : j + 2]), j, parent, first, last))
                first += p.c.h / parent.h
        base += len(parts)
    best = 0.75
    selected = None
    for _, j, c, a, b in sorted(candidates, reverse=True)[:12]:
        try:
            combined = _span(field, c.span(a, b), scale)
        except ValueError:
            continue
        if combined is None or combined.length <= 0.009:
            continue
        support = score(combined)
        if support <= best:
            continue
        if j > 0 and not _wire_continuous(flat[j - 1].c, combined.c):
            continue
        if j + 2 < len(flat) and not _wire_continuous(combined.c, flat[j + 2].c):
            continue
        selected = flat[:j] + [combined] + flat[j + 2 :]
        best = support
    if selected is None:
        return flat
    trial = _trim_sharp_cells(field, selected, scale)
    return trial if len(trial) == 24 and not any(q is flat[hot] for q in trial) else flat


def _reserve_cells(field, spans, scale):
    """Use spare SEG slots on bends with little support headroom.

    Split the same curves, never increase a side or decrease the clearance
    requirement. Discard a trial if its new wire junction is unrepresentable
    or if the support estimate does not improve. Limit work per preview.
    """
    attempts = min(5, 24 - len(spans))
    if attempts <= 0:
        return spans

    def eligible(p):
        # Keep at least 15 mm per daughter in the optional refinement.
        # Never change the timing grid for the departure or berth guard.
        return (
            not p.c.scan
            and not p.c.flags & (ZONE_DEPART | ZONE_RETURN)
            and p.c.h >= 30.0
            and p.length >= 0.030
        )

    def score(p):
        # A small daughter cannot be split again, but its actual dynamic
        # reserve must still exceed the parent's before the split is kept.
        free = 0.01 * (min(p.left, p.right) - p.margin)
        high = field.native.r1_support_ahead((C.c_double * 12)(*p.c.vector()), p.limit)
        return free - max(high, p.mesh[11])

    work = list(spans)
    scores = [
        score(p)
        if eligible(p) and 0.01 * (min(p.left, p.right) - p.margin) - p.mesh[11] < 5.0
        else math.inf
        for p in work
    ]
    for _ in range(attempts):
        v = min(scores)
        if v >= 1.15:
            break
        j = scores.index(v)
        scores[j] = math.inf
        c = work[j].c
        try:
            a = _span(field, c.span(0, 0.5), scale)
            b = _span(field, c.span(0.5, 1), scale)
        except ValueError:
            continue
        if (
            a is None
            or b is None
            or min(a.length, b.length) < 0.015
            or not _wire_continuous(a.c, b.c)
        ):
            continue
        if j > 0 and not _wire_continuous(work[j - 1].c, a.c):
            continue
        if j + 1 < len(work) and not _wire_continuous(b.c, work[j + 1].c):
            continue
        fresh = score(a), score(b)
        if min(fresh) > v + 0.12:
            scores[j : j + 1] = [v if eligible(p) else math.inf for v, p in zip(fresh, (a, b))]
            work[j : j + 1] = a, b
    return work


def _trim_sharp_cells(field, spans, scale):
    """Spend remaining slots on asymmetric cuts of tight corners.

    Compare both child tubes against the same projected corner model.
    Geometry, minimum margin, berth and exposure spans stay unchanged.
    At most seven refinement attempts, each with a finite candidate set.
    """
    if len(spans) >= 24:
        return spans

    def score(p):
        free = 0.01 * (min(p.left, p.right) - p.margin)
        if free - p.mesh[11] > 6.0:
            return math.inf
        high = field.native.r1_support_ahead((C.c_double * 12)(*p.c.vector()), p.limit)
        return free - max(high, p.mesh[11])

    def can(p):
        return not p.c.scan and not p.c.flags & (ZONE_DEPART | ZONE_RETURN) and p.length >= 0.025

    work = list(spans)

    # A long shallow turn can have its narrowest wall at the middle
    # and its largest corner projection near one endpoint. A clear
    # centreline does not rule this out. A non-central cut can restore
    # headroom even if bisection did not help. Keep block order intact.
    def priority(p, val=None):
        if not can(p):
            return math.inf
        if val is None:
            val = score(p)
        if val >= 0.12 and (p.length < 0.32 or p.mesh[13] < 1.30 or p.mesh[5] > 0.50 * p.mesh[13]):
            return math.inf
        return val

    scores = [priority(p) for p in work]
    cutoff = 1.30
    for _ in range(min(7, 25 - len(work))):
        if len(work) >= 24 or min(scores) >= cutoff:
            break
        j = scores.index(min(scores))
        c = work[j].c
        value = scores[j]
        scores[j] = math.inf
        best = value + 0.13
        trial = None
        for split in (0.375, 0.625, 0.25, 0.75, 0.5, 0.125, 0.875, 0.0625, 0.9375, 0.4375, 0.5625):
            try:
                a = _span(field, c.span(0, split), scale)
                b = _span(field, c.span(split, 1), scale)
            except ValueError:
                continue
            if a is None or b is None or min(a.length, b.length) < 0.012:
                continue
            s, t = score(a), score(b)
            if min(s, t) <= best:
                continue
            if not _wire_continuous(a.c, b.c):
                continue
            if j > 0 and not _wire_continuous(work[j - 1].c, a.c):
                continue
            if j + 1 < len(work) and not _wire_continuous(b.c, work[j + 1].c):
                continue
            best = min(s, t)
            trial = a, b, s, t
            if best > (6.0 if value >= 0.12 else 1.3):
                break
        if trial:
            a, b, s, t = trial
            work[j : j + 1] = [a, b]
            scores[j : j + 1] = [priority(a, s), priority(b, t)]
    return work


def _trim_departure_seam(field, parent, first, last, speed, scale):
    """Move one internal knot, leaving the full cubic and its end jets intact.

    The first normal of a bend can close faster than the corridor opens.
    Estimate corner motion at the guard speed, allowing 10 mm/s on the
    adjacent accelerating cell. A change must improve the poorer side.
    Actual limits and certificates are recomputed for both new spans.
    """

    def score(p):
        free = 0.01 * (min(p.left, p.right) - p.margin)
        v = min(p.c.ceiling, speed + 0.010)
        high = field.native.r1_support_ahead((C.c_double * 12)(*p.c.vector()), v)
        return free - max(high, p.mesh[11])

    if last.c.ceiling > speed or first.c.ceiling > speed or first.length < 0.008 or parent.h > 55.0:
        return first, last
    initial = score(first)
    if initial >= 0.1 or initial >= score(last):
        return first, last
    cut = 31.0 / 64.0
    try:
        a = _span(field, replace(parent.span(0.0, cut), ceiling=first.c.ceiling), scale)
        b = _span(field, replace(parent.span(cut, 1.0), ceiling=last.c.ceiling), scale)
    except ValueError:
        return first, last
    if a and b and min(score(a), score(b)) > initial + 0.15:
        return a, b
    return first, last


def _split_departure(field, spans, guard, scale):
    """Where the guard ends, keep its original endpoint and split only upstream."""
    if len(spans) >= 24 or not guard:
        return spans
    _, speed, until = guard
    for i, p in enumerate(spans[:-1]):
        if not (p.c.ceiling <= speed and p.c.a[1] < until <= p.c.b[1] and p.length >= 0.008):
            continue
        free = 0.01 * (min(p.left, p.right) - p.margin)
        high = field.native.r1_support_ahead((C.c_double * 12)(*p.c.vector()), p.c.ceiling)
        if free - high < 0.15:
            try:
                a = _span(field, p.c.span(0, 0.5), scale)
                b = _span(field, p.c.span(0.5, 1.0), scale)
            except ValueError:
                continue
            if a and b:
                return spans[:i] + [a, b] + spans[i + 1 :]
    return spans


def schedule(field, curves, scale, stage, *, stats=()):
    if not 0.5 <= scale <= 1.0 or isinstance(scale, bool):
        raise ValueError("速度比例范围为 0.50 至 1.00")
    if not 1 <= len(curves) <= 24:
        raise ValueError("本腿超出下位机 24 段缓存")
    # Catch a blocked late bend before meshing earlier spans. Prove the
    # whole sweep for each input curve in both coordinate formats. A
    # subdivision or refit is a new wire curve and needs its own proof.
    for c in curves:
        certify(field, c, _reserve(c))
    guard = curves[0].departure

    def divide(c, depth):
        cells = adapt(c.span(0, 0.5), depth + 1) + adapt(c.span(0.5, 1), depth + 1)
        if guard and len(cells) == 2 and c.a[1] < guard[2]:
            cells = list(_trim_departure_seam(field, c, *cells, guard[1], scale))
        return cells

    def adapt(c, depth=0):
        p = _span(field, c, scale) if depth else _mesh(field, c, scale)
        if p is not None:
            if guard and c.a[1] < 270.0:
                # The body support along the normal can grow before the
                # lateral gap opens. Split the whole-field certified tube
                # more finely there. Never enlarge a reported side.
                reserve, velocity, until = guard
                free = 0.01 * (min(p.left, p.right) - p.margin) - p.mesh[11]
                if free < reserve and depth < 5 and c.h >= 5.9:
                    return divide(c, depth)
                if c.a[1] < until:
                    p.c = replace(c, ceiling=min(velocity, c.ceiling))
                    p.limit = p.mesh[2] = min(p.limit, velocity * scale)
                    np.minimum(p.cap, p.limit, out=p.cap)
            return [p]
        if depth >= 6 or c.h < 4.0:
            raise ValueError(f"无法构造左右走廊 {c.a}")
        return divide(c, depth)

    groups = [adapt(c) for c in curves]
    count = sum(map(len, groups))
    if not guard and 24 < count <= 38:
        for i in sorted(range(len(groups)), key=lambda j: -len(groups[j])):
            if count <= 24 or len(groups[i]) < 3:
                break
            candidate = _compact(field, curves[i], scale, len(groups[i]) - 1)
            if candidate:
                count += len(candidate) - len(groups[i])
                groups[i] = candidate
    spans = [p for group in groups for p in group]
    if len(spans) > 24:
        raise ValueError("走廊分割超过单腿 24 段")
    spans = _reallocate(field, curves, groups, scale, spans)
    spans = _reserve_cells(field, spans, scale)
    spans = _trim_sharp_cells(field, spans, scale)
    spans = _split_departure(field, spans, guard, scale)
    final = spans[-1]
    h_end = abs(final.c.tb_yaw) * 1000.0 / math.hypot(*final.c.tb)
    if final.length > 0.075 and h_end > 0.50:
        # A long terminal arc with a residual yaw rate is sensitive to
        # transport lag. Limit the final braking phase while preserving C2.
        brake = 0.17 if final.length < 0.20 else 0.21
        final.c = replace(final.c, ceiling=min(final.c.ceiling, brake))
        final.limit = final.mesh[2] = min(final.limit, brake * scale)
        np.minimum(final.cap, final.limit, out=final.cap)
    # A bypass which goes round a second island accumulates heading
    # drift before the stop. Reserve a slower final braking interval on
    # long multi-turn detours without limiting the clear main straight.
    chord = math.dist(spans[0].c.a, final.c.b) * 0.001
    if sum(p.length for p in spans) > max(2.4, 1.6 * chord) and final.length > 0.09:
        brake = 0.48
        final.c = replace(final.c, ceiling=min(final.c.ceiling, brake))
        final.limit = final.mesh[2] = min(final.limit, brake * scale)
        np.minimum(final.cap, final.limit, out=final.cap)
    if stage == STAGES[-1]:
        # A dense set of short cells in the last wheelbase indicates a
        # sharp lateral manoeuvre. Reserve time to settle side slip before
        # entering the 10 mm wall margin, including the final vertical span.
        throat = [p for p in spans if math.dist(p.c.b, spans[-1].c.b) < 160.0]
        sharp = len(throat) >= 4 and max(p.mesh[13] for p in throat) > 3.0
        # A long wall-parallel finish can arrive only a fraction of a
        # millimetre short of the nominal 300 mm boundary after rounding.
        # Include the 10 mm side reserve in this test.
        parallel = any(p.c.b[1] >= 290.0 and abs(p.c.b[0] - spans[-1].c.b[0]) < 1.0 for p in spans)
        # A short upright guard leaves little distance for wall-normal
        # tracking errors to decay. Start limiting in the preceding bend.
        short_guard = final.length < 0.060 and bool(final.c.flags & 4)
        if sharp or parallel or short_guard:
            limit = 0.18 if sharp or parallel else 0.40
            if short_guard and not sharp and not parallel:
                throat = [p for p in spans if p.gap < 22.0 and math.dist(p.c.b, final.c.b) < 320.0]
            if parallel:
                throat = [p for p in spans if math.dist(p.c.b, spans[-1].c.b) < 205.0]
            for p in throat:
                p.c = replace(p.c, ceiling=min(p.c.ceiling, limit))
                p.limit = p.mesh[2] = min(p.limit, limit * scale)
                np.minimum(p.cap, p.limit, out=p.cap)
    try:
        v, ends, opt = _envelope(field.native, spans)
    except ValueError as initial:
        # The correction modifies the actual Hermite curve. Recompute the
        # whole sweep, tube, mesh, join tests and reachable envelope.
        fixed = _refit([p.c for p in spans])
        spans = [_span(field, c, scale) for c in fixed]
        if any(s is None for s in spans):
            raise ValueError("量化后安全走廊不足") from initial
        v, ends, opt = _envelope(field.native, spans)
    segments = _project(field.native, spans, v, ends)
    corner = _corner_envelope(field.native, spans, segments)
    if _slew_reserve(field.native, spans, segments) or corner:
        v, ends, opt = _envelope(field.native, spans)
        segments = _project(field.native, spans, v, ends)
    # A finite time law can still be practically stationary at a cusp.
    # Reject the whole candidate and let solve() try another topology.
    # Use the same rolling bound as the V6.2 join witness on the wire.
    if any(p.v_final <= 0.010 for p in segments[:-1]):
        raise ValueError("内部接点速度不足，需重新搜索走廊")
    return Leg(stage, segments, opt, scale, 1, stats)


def _clamp_heading(parts, d, e):
    """Cancel the final yaw jets over three equal parameter intervals.

    The truncated-power correction has zero value and first two derivatives
    on entry. Its three coefficients solve for (0, d, e) on exit, with
    d and e expressed in the parameter of the *whole* correction.
    Translational support and boundary yaw remain unchanged.
    """
    taps = (e / 6.0 - 1.5 * d, 6.0 * d - 0.75 * e, 1.5 * e - 7.5 * d)
    result = []
    for j, q in enumerate(parts):

        def delta(i):
            return sum(taps[k] * max(i - k, 0) ** 3 for k in range(3)) / 27.0

        def slope(i):
            return sum(taps[k] * max(i - k, 0) ** 2 for k in range(3)) / 9.0

        result.append(
            replace(
                q,
                yaw=q.yaw + delta(j),
                sweep=q.sweep + delta(j + 1) - delta(j),
                ta_yaw=q.ta_yaw + slope(j),
                tb_yaw=q.tb_yaw + slope(j + 1),
            )
        )
    return result


def ease_end(curve, width=1.0):
    """Taper only an end interval. Every new output cell needs a fresh proof."""
    prefix = [curve.span(0.0, 1.0 - width)] if width < 1.0 else []
    parts = [curve.span(1.0 - width * (3 - j) / 3.0, 1.0 - width * (2 - j) / 3.0) for j in range(3)]
    d = -width * curve.tb_yaw
    e = -width * width * curve.derivatives(1.0)[1][2]
    return prefix + _clamp_heading(parts, d, e)


def _clamp_fly_exit(curves):
    # The cardinal exit has consecutive unit parameter intervals. A steep
    # last jet can leave the tracker turning at FAST_DOCK. A flyby often
    # uses all 24 frames, so re-use the last three knots after the window.
    tail = curves[-1]
    if (
        len(curves) < 4
        or any(c.scan for c in curves[-3:])
        or abs(tail.tb_yaw) * 1000.0 <= 0.36 * math.hypot(*tail.tb)
    ):
        return None
    d = -3.0 * tail.tb_yaw
    e = -9.0 * tail.derivatives(1.0)[1][2]
    return [*curves[:-3], *_clamp_heading(curves[-3:], d, e)]


def rate_projection(curves):
    """Project a solved straight crossing onto a nonuniform yaw-rate mesh.

    Keep the L-BFGS result as both source and fallback. Two independent
    degree-two clamped B-splines for d(yaw)/ds are integrated analytically.
    A broad middle cell avoids restarting the jerk ramp in the fastest
    part of the rotation. The short cell next to the straight lets the
    wheels accelerate after yaw has flattened. The width ratios and sample
    abscissae are dimensionless search parameters for this projection.
    """
    if len(curves) != 13:
        return
    pitch = curves[0].h
    if not 36.0 <= pitch <= 52.0 or any(
        c.a[1] != c.b[1]
        or c.ta != c.tb
        or c.ta[1] != 0.0
        or c.ta[0] >= 0.0
        or abs(c.ta[0] + c.h) > 1.0e-5
        or (j != 6 and abs(c.h - pitch) > 1.0e-5)
        for j, c in enumerate(curves)
    ):
        return
    if curves[6].h < 1.5 * pitch or any(
        abs(x) > 1.0e-6
        for x in (curves[6].yaw, curves[6].ta_yaw, curves[6].sweep, curves[6].tb_yaw)
    ):
        return

    def reverse(c):
        delta = (-c.h, 0.0)
        return Curve(
            c.b, c.a, delta, delta, c.h, c.yaw + c.sweep, -c.sweep, c.flags, -c.tb_yaw, -c.ta_yaw
        )

    def half(source, start, heading, direction):
        def rate(i, u):
            return abs(source[i].derivatives(u if direction < 0 else 1.0 - u)[0][2])

        x, y = start
        middle = rate(2, 0.56)
        b = [rate(0, 0.0), middle, middle, rate(2, 0.60), rate(4, 0.16), 0.0, 0.0]
        if min(b[:5]) < 1.0e-6 or max(b[:5]) > 3.0 * min(b[:5]):
            return
        widths = [pitch * x / 128 for x in (140, 251, 50, 226, 39)]
        # Incoming and outgoing Bernstein controls meet at their
        # width-weighted mean. This gives a continuous first derivative
        # of the rate, including the zero-rate / zero-slope join.
        values = (
            [b[0]]
            + [
                (l * b[j + 2] + r * b[j + 1]) / (l + r)
                for j, (l, r) in enumerate(zip(widths, widths[1:]))
            ]
            + [0.0]
        )
        areas = [w * (values[j] + b[j + 1] + values[j + 1]) / 3.0 for j, w in enumerate(widths)]
        k = -heading / sum(areas)
        pieces = []
        for i, width in enumerate(widths):
            delta = width * direction
            sweep = k * areas[i]
            pieces.append(
                Curve(
                    (x, y),
                    (x + delta, y),
                    (delta, 0.0),
                    (delta, 0.0),
                    width,
                    heading,
                    sweep,
                    source[0].flags,
                    k * values[i] * width,
                    k * values[i + 1] * width,
                )
            )
            x += delta
            heading += sweep
        return pieces

    first, last = curves[0], curves[-1]
    left = half(curves[:6], first.a, first.yaw, -1.0)
    right = half(curves[:6:-1], last.b, last.yaw + last.sweep, 1.0)
    if left and right and left[-1].b[0] - right[-1].b[0] > 50.0:
        from .spline import straight

        return [*left, straight(left[-1].b, right[-1].b), *(reverse(c) for c in reversed(right))]


def _recenter(field, curves, scale, stage, stats):
    """Use lateral freedom on a long aisle before trading away speed.

    The angular optimizers on the two aprons have no free lateral variable
    on a merged constant-heading straight. If the straight can just clear
    an offset obstacle, introduce a small independent translation net. Its
    three collinear end controls on BOTH sides preserve zero endpoint
    slope and curvature. Require a larger certified clearance throughout
    this replacement, and recompute the binary32 profiles from scratch.
    """
    if len(curves) % 2 == 0:
        return
    j = len(curves) // 2
    c = curves[j]
    if (
        c.h < 600.0
        or c.a[1] != c.b[1]
        or c.a[0] <= c.b[0]
        or c.ta != c.tb
        or c.ta[1] != 0.0
        or max(abs(c.yaw), abs(c.sweep), abs(c.ta_yaw), abs(c.tb_yaw)) > 1.0e-7
        or c.aperture
        or c.scan
        or c.departure
        or c.flags & (ZONE_DEPART | ZONE_RETURN)
        or field.visible(c.a, c.b, 0.0, 20.0)
    ):
        return
    from .spline import optimize, cardinal

    x, y = c.a
    for intervals in (6, 8):
        d = (c.b[0] - x) / intervals
        knots = range(-1, intervals + 2)
        pts = [(x + k * d, y, 0.0) for k in knots]
        free = [(0, int(2 <= k <= intervals - 2), 0) for k in knots]
        try:
            net, extra = optimize(
                field, pts, free, iterations=40, gap=25.0, couple=0.005, obstacle_weight=12.0
            )
            middle = cardinal(net)[1:-1]
            for part in middle:
                certify(field, part, 19.0)
            return schedule(
                field,
                [*curves[:j], *middle, *curves[j + 1 :]],
                scale,
                stage,
                stats=tuple(a + b for a, b in zip(stats, extra)),
            )
        except ValueError:
            continue

    # A true slit has no lateral degree of freedom left. A single
    # straight SEG would apply the narrowest wall to the entire aisle,
    # including the moving turn just before the mouth. Give the run-in
    # and run-out separate tubes. Re-run the proof for all three new
    # wire cells and leave a lag allowance on the constrained centre.
    p = _span(field, c, scale)
    if p is None:
        return
    room = 0.01 * min(p.left, p.right) - p.mesh[11]
    u = min(1.0, max(0.0, (min(room, p.gap) - 13.5) / 6.0))
    cap = 0.48 + 0.49 * u * u * (3.0 - 2 * u)
    first, middle, last = (c.span(a, b) for a, b in ((0.0, 0.125), (0.125, 0.875), (0.875, 1.0)))
    middle = replace(middle, ceiling=min(middle.ceiling, cap / scale))
    return schedule(
        field, [*curves[:j], first, middle, last, *curves[j + 1 :]], scale, stage, stats=stats
    )


def solve(field, a, b, stage, scale):
    reason = "无法建立连通的安全走廊"
    for curves, stats in proposals(field, a, b, stage):
        try:
            leg = schedule(field, curves, scale, stage, stats=stats)
        except ValueError as exc:
            reason = str(exc)
            continue
        if stage.startswith("ROUGH"):
            candidate = rate_projection(curves)
            try:
                shifted = _recenter(field, candidate or curves, scale, stage, stats)
            except ValueError as exc:
                reason = str(exc)
                continue
            if shifted is not None:
                return shifted
            if candidate:
                try:
                    other = schedule(field, candidate, scale, stage, stats=stats)
                    if (
                        other.seconds + 1.0e-4 < leg.seconds
                        and min(p.clearance_mm for p in other.segments) >= 14.0
                    ):
                        return other
                except ValueError:
                    pass
        tail = curves[-1]
        h = abs(tail.tb_yaw) * 1000.0 / math.hypot(*tail.tb)
        if h > 0.36 and tail.h > 60.0 and len(curves) <= 21:
            # At a portal a global yaw clamp may be infeasible. Taper
            # only the final part of a verified curve. Retry shorter
            # tapers before falling back to the original timed path.
            for width in (0.70, 0.45):
                try:
                    return schedule(
                        field, [*curves[:-1], *ease_end(tail, width)], scale, stage, stats=stats
                    )
                except ValueError:
                    continue
        return leg
    raise ValueError(f"{stage} {reason}")


def _approach_cubic(group, left, right, stretch):
    """Reallocate three spans while fixing both exterior SE(2) arc-length jets.

    Use a free spatial parameter in mm. Its first derivative has unit XY norm
    at either boundary. The acceleration is piecewise linear. Two unknown
    interior accelerations per component satisfy the terminal position and
    velocity constraints. Their common values enforce internal C2 continuity.
    """

    def jet(c, u):
        v, a = map(np.asarray, c.derivatives(u))
        speed = math.hypot(*v[:2])
        if speed < 0.01:
            raise ValueError("过渡段切向退化")
        t = v / speed
        return np.asarray(c.at(u)), t, (a - np.dot(t[:2], a[:2]) * t) / speed**2

    if len(group) != 3 or any(
        p.curve.flags != CBF_EN
        or p.curve.departure
        or p.curve.scan
        or p.curve.aperture
        or p.length < 0.013
        or p.curve.ceiling < 0.28
        for p in group
    ):
        raise ValueError("保留受保护过渡段")
    a, va, ka = jet(group[0].curve, 0)
    b, vb, kb = jet(group[-1].curve, 1)
    # Resolved neighboring angles may already have binary32 rounding.
    # Use the accumulated sweep only to select the turn of the exact endpoint.
    turn = round((a[2] + sum(p.curve.sweep for p in group) - b[2]) / math.tau)
    b[2] += turn * math.tau
    lengths = np.array([p.length * 1000.0 for p in group])
    widths = lengths * (left, 1.0, right)
    widths *= lengths.sum() / widths.sum() * stretch
    if min(widths) < 12.0:
        raise ValueError("重分配后过渡段过短")
    total = widths.sum()
    v = np.zeros(4)
    m = np.zeros(4)
    # Integral of each hat function, and its first moment from the endpoint.
    for j, w in enumerate(widths):
        distance = total - sum(widths[:j])
        v[j : j + 2] += w / 2.0
        m[j] += w * 0.5 * (distance - w / 3.0)
        m[j + 1] += w * 0.5 * (distance - 2.0 * w / 3.0)
    dx = b - a - total * va - m[0] * ka - m[3] * kb
    dv = vb - va - v[0] * ka - v[3] * kb
    det = m[1] * v[2] - m[2] * v[1]
    accel = ka, (v[2] * dx - m[2] * dv) / det, (m[1] * dv - v[1] * dx) / det, kb

    def xy(p):
        return tuple(map(float, p[:2]))

    out = []
    for j, w in enumerate(widths):
        k0, k1 = accel[j : j + 2]
        end = a + w * va + w * w * (2 * k0 + k1) / 6
        end_v = va + w * (k0 + k1) / 2
        if j == 2:
            if np.max(np.abs(end - b)) > 1e-7 or np.max(np.abs(end_v - vb)) > 1e-9:
                raise ValueError("过渡段积分残差")
            end, end_v = b, vb
        out.append(
            replace(
                group[j].curve,
                a=xy(a),
                b=xy(end),
                ta=xy(va * w),
                tb=xy(end_v * w),
                h=float(w),
                yaw=float(a[2]),
                sweep=float(end[2] - a[2]),
                ta_yaw=float(va[2] * w),
                tb_yaw=float(end_v[2] * w),
            )
        )
        a, va = end, end_v
    return out


def _approach_trial(field, leg, scale, stats):
    """One bounded warm start per approach. Rebuild all envelopes and certificates."""
    seq = leg.segments
    idx = next(i for i, s in enumerate(seq) if s.curve.scan)
    curves = [p.curve for p in seq]
    # A speed-capped settling cell benefits from less length. Otherwise
    # shift room from the bend to the deceleration on the long straight.
    capped = curves[idx - 1].ceiling < 0.5
    edits = ((6, 2 / 3, 1.5, 1.05), (3, 1.25, 0.2, 0.95)) if capped else ((3, 0.5, 1.65, 0.98),)
    for offset, left, right, stretch in edits:
        start = idx - offset
        if start < 1:
            raise ValueError("保留原通道")
        group = seq[start : start + 3]
        updated = _approach_cubic(group, left, right, stretch)
        margin = min(14.0, *(s.clearance_mm for s in group))
        for c in updated:
            certify(field, c, max(_reserve(c), margin - 0.01))
        curves[start : start + 3] = updated
    candidate = schedule(field, curves, scale, FLY, stats=stats)
    if candidate.seconds >= leg.seconds - 0.005:
        raise ValueError("保留更快的原通道")
    return candidate


def flyby(field, zone, scale):
    error = "无安全的低速扫码窗口"
    for alternate in (False, True):
        try:
            curves, stats = fly_curves(field, zone, alternate=alternate)
            alternative = _clamp_fly_exit(curves)
            if alternative:
                try:
                    leg = schedule(field, alternative, scale, FLY, stats=stats)
                except ValueError:
                    leg = schedule(field, curves, scale, FLY, stats=stats)
            else:
                leg = schedule(field, curves, scale, FLY, stats=stats)
            options = [leg]
            if not alternate:
                try:
                    options.insert(0, _approach_trial(field, leg, scale, stats))
                except ValueError:
                    pass
            for attempt in options:
                index = next(i for i, p in enumerate(attempt.segments) if p.curve.scan)
                scan = attempt.segments[index]
                axis = stops(field.layout, zone)[1][0]
                sign = 1 if zone == 2 else -1
                if (
                    any(
                        sign * (q[0] - axis) >= 0
                        for p in attempt.segments[:index]
                        for q in p.curve.wire().controls()
                    )
                    or sign * (scan.curve.b[0] - axis) < 45.0
                ):
                    error = "扫码中心不在首个低速通过区间"
                    continue
                if (
                    abs(scan.length - 0.30) < 0.00001
                    and min(scan.v_init, scan.v_final) >= 0.25 * scale
                    and scan.v_peak <= 0.30 * scale
                ):
                    return attempt
        except ValueError as exc:
            error = str(exc)
    raise ValueError(f"{FLY} {error}")


def solve_routes(field, zone, scale, *, include_fly):
    """Solve unique directed pairs once, including the optional scan lane.

    A route can have two visits to the same directed pair. Each solve has
    private scratch buffers. Dispatch longer detours first and overlap the
    optional branch with the stops. Only a flyby geometry rejection may
    downgrade to the independently certified stop route.
    """
    points = stops(field.layout, zone)
    pairs = {}
    with ThreadPoolExecutor(
        max_workers=4 if include_fly else 3, thread_name_prefix="route"
    ) as workers:
        for i in (7, 2, 1, 0, 4, 3):
            a, b = points[i : i + 2]
            pairs[a, b] = workers.submit(solve, field, a, b, STAGES[i], scale)
            if i == 1 and include_fly:
                lane = workers.submit(flyby, field, zone, scale)
        legs = tuple(
            replace(pairs[a, b].result(), stage=stage)
            for a, b, stage in zip(points, points[1:], STAGES)
        )
        if not include_fly:
            return legs, None, "已关闭飞越扫码"
        try:
            return legs, lane.result(), ""
        except ValueError as exc:
            return legs, None, str(exc)


def plan(field, zone=1, scale=1.0):
    return solve_routes(field, zone, scale, include_fly=False)[0]
