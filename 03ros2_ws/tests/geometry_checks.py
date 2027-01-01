"""Independent polygon, differential and timed wheel audits of actual payloads."""

from __future__ import annotations

from functools import lru_cache
import csv
import itertools
import math
from pathlib import Path
import time
import numpy as np
import cv2

from r1_mission import spline as sp
from r1_mission import toppra as timing
from r1_mission.drive import running_safe, guard
from r1_mission.field_sdf import FieldSDF
from r1_mission.field_layout import default_layout, revision, save_layout, load_layout
from r1_mission.transform import Transform
from r1_base.protocol import pack, Frame
from drive_replay import track, rig, execute, encode, SCALES

CORNERS = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]], float)


def reference(field, x, y, theta):
    c, s = math.cos(theta), math.sin(theta)
    body = (CORNERS * [145, 140]) @ np.array([[c, s], [-s, c]])
    pts = body + [x, y]
    score = min(pts.min(), 2400.0 - pts.max())
    for name, (l, b, r, t), radius in field.solids:
        center = np.array([0.5 * (l + r) - x, 0.5 * (t + b) - y])
        if radius:
            hull = body
        else:
            hull = (body[:, None, :] + CORNERS * [(r - l) * 0.5, (t - b) * 0.5]).reshape(-1, 2)
        q = cv2.convexHull((hull - center).astype("f"))
        score = min(score, -cv2.pointPolygonTest(q, (0.0, 0.0), True) - radius)
    return score


def sdf(samples=2000, folder=None):
    d = default_layout()
    d["obstacles"] = [
        dict(id="disk", shape="circle", x_mm=1202, y_mm=884, diameter_mm=62),
        dict(id="plate", shape="rect", x_mm=1516, y_mm=2044, width_mm=60, height_mm=113),
    ]
    f = FieldSDF(d)
    gen = np.random.default_rng(207720)
    high = grad = 0.0
    rays = 0
    poses = gen.uniform([0.0, 0.0, -math.pi], [2400.0, 2400.0, math.pi], (samples, 3))
    inc = np.diag([1e-4, 1e-4, 1e-6])
    for pt in poses:
        hit = f.sample(*pt)
        error = abs(hit.distance - reference(f, *pt))
        high = max(high, error)
        estimate = [
            (f.sample(*(pt + delta)).distance - f.sample(*(pt - delta)).distance)
            / (2 * abs(delta).max())
            for delta in inc
        ]
        grad = max(grad, float(abs(estimate - np.array(hit[1:4])).max()))
        if hit.distance > 0:
            direction = gen.normal(size=2)
            direction /= np.linalg.norm(direction)
            t = f.clear(*pt, *direction)
            edge = f.sample(*(pt[:2] + t * direction), pt[2])
            assert abs(edge.distance) < 1e-5 and t >= hit.distance - 1e-6, (
                pt,
                direction,
                t,
                hit,
                edge,
            )
            rays += 1
    assert high < 0.00015 and grad < 0.0001 and rays > 10, (high, grad, rays)
    base = FieldSDF(default_layout())
    assert base.sample(750, 1200, 0).distance == 60.0
    assert abs(base.sample(750, 1200, math.pi / 2).distance - 55) < 1e-6
    assert base.sample(750, 1200, math.pi / 4).distance < 0
    assert base.sample(1200, 580, math.pi / 2).distance == 60.0
    assert base.sample(150, 150, math.pi / 2).distance == 5.0
    assert running_safe(base, (150.0, 150.0, math.pi / 2)) == 5.0
    try:
        running_safe(base, (750, 1200, math.pi / 4))
    except RuntimeError:
        pass
    else:
        raise AssertionError("missed diagonal intrusion")
    for field, value in (
        ("ops_age_ms", 201),
        ("wheel_fault_mask", 1),
        ("z_fault", 33),
        ("safety_fault_code", 1),
    ):
        state = Frame("ROBOT_STATE", 1, pack("ROBOT_STATE", **{field: value})).fields()
        try:
            guard(state)
        except RuntimeError:
            pass
        else:
            raise AssertionError(field)
    guard(Frame("ROBOT_STATE", 1, pack("ROBOT_STATE", ops_age_ms=200)).fields())
    times = []
    rows = poses.tolist() * 4
    for pt in rows:
        tic = time.perf_counter_ns()
        f.sample(*pt)
        times.append((time.perf_counter_ns() - tic) / 1_000_000)
    if folder is not None:
        with (Path(folder) / "sdf-timing.csv").open("w", newline="") as f:
            out = csv.writer(f)
            out.writerow(("sample", "x_mm", "y_mm", "yaw_rad", "wall_ns"))
            out.writerows(
                (j, *pose, round(ms * 1e6)) for j, (pose, ms) in enumerate(zip(rows, times))
            )
    return dict(
        calls=len(times),
        over_100us=sum(v >= 0.1 for v in times),
        poses=len(poses),
        rays=rays,
        polygon_error_mm=float(high),
        gradient_error=grad,
        median_ms=float(np.median(times)),
        p99_ms=float(np.percentile(times, 99)),
        max_ms=max(times),
        negative=5,
    )


def scurve(p):
    # Replay time directly. Do not use the planner's feasibility samples.
    vi, vp, vf, a = map(float, np.asarray([p.v_init, p.v_peak, p.v_final, p.a_max], dtype="f"))
    jerk = a / 0.085

    def ramps(dv):
        t = min(0.085, math.sqrt(max(0.0, dv / jerk)))
        return t, max(0.0, dv / a - t)

    up, ha = ramps(vp - vi)
    dn, hb = ramps(vp - vf)
    rest = (p.length - (vp + vi) * (up + 0.5 * ha) - (vp + vf) * (dn + 0.5 * hb)) / vp
    assert rest >= -0.00005, (p, rest)
    dt = (up, ha, up, max(0.0, rest), dn, hb, dn)
    rates, acc, steps = [], [], []
    x, v, s = 0.0, vi, 0.0
    for h, j in zip(dt, (jerk, 0.0, -jerk, 0.0, -jerk, 0.0, jerk)):
        ts = np.linspace(0.0, h, 2 + math.ceil(h * 2500))
        xx = x + ts * (v + ts * (0.5 * s + j * ts / 6))
        vv = v + ts * (s + 0.5 * j * ts)
        aa = s + j * ts
        steps.append(xx)
        rates.append(vv)
        acc.append(aa)
        x, v, s = xx[-1], vv[-1], aa[-1]
    assert abs(sum(dt) - p.seconds) < 0.001 and abs(x - p.length) < 1.0e-5 and abs(v - vf) < 1.0e-6
    return map(np.concatenate, (steps, rates, acc))


@lru_cache(2048)
def rim(p):
    # Frenet derivatives from independently evaluated power-basis polynomials.
    c = p.curve
    t0, t1, d = np.asarray([c.ta, c.tb, sp.vec(c.a, c.b)], float) * 0.001
    b = 3 * d - 2 * t0 - t1
    k = t0 + t1 - 2 * d

    def ds(u):
        q = u[:, None]
        return t0 + q * (2 * b + 3 * q * k)

    grid = np.linspace(0, 1, 4097)
    norm = np.linalg.norm(ds(grid), axis=1)
    arc = np.r_[0.0, np.cumsum(0.5 * (norm[1:] + norm[:-1]) / 4096)]
    assert abs(arc[-1] - p.length) < 1.0e-6
    x, speed, acc = scurve(p)
    u = np.interp(x, arc, grid)
    tangent = ds(u)
    rate = np.linalg.norm(tangent, axis=1)
    curv = 2 * b + 6 * k * u[:, None]
    udot = speed / rate
    uddot = (acc - udot**2 * np.sum(tangent * curv, axis=1) / rate) / rate
    # Blend endpoint angles and their *nonzero* endpoint derivatives.
    v = 1 - u
    yaw = c.yaw + c.sweep * u * u * (1 + 2 * v) + c.ta_yaw * u * v * v - c.tb_yaw * u * u * v
    first = 6 * c.sweep * u * v + c.ta_yaw * v * (1 - 3 * u) + c.tb_yaw * u * (3 * u - 2)
    second = 6 * c.sweep * (1 - 2 * u) + (6 * u - 4) * c.ta_yaw + (6 * u - 2) * c.tb_yaw
    wz = first * udot
    alpha = first * uddot + second * udot**2
    trans = tangent * udot[:, None]
    dv = curv * udot[:, None] ** 2 + tangent * uddot[:, None]
    rot = np.exp(-1j * yaw)
    velocity = (trans[:, 0] + 1j * trans[:, 1]) * rot
    accel = (dv[:, 0] + 1j * dv[:, 1]) * rot - 1j * wz * velocity
    spd = np.abs(velocity.real) + 1.45 * np.abs(velocity.imag) + 0.2246 * np.abs(wz)
    derivative = np.abs(accel.real) + 1.45 * np.abs(accel.imag) + 0.2246 * np.abs(alpha)
    return float(spd.max() / timing.PER_RPM), float(derivative.max() / timing.PER_RPM), len(x)


def corridors(f, p):
    c = p.curve
    sp.certify(f, c)
    for u in np.linspace(0.0, 1.0, 1025):
        x, y, yaw = c.at(float(u))
        hit = f.sample(x, y, yaw)
        minimum = 5.0 if c.flags & (sp.ZONE_DEPART | sp.ZONE_RETURN) else 8.0
        assert hit.distance >= minimum, (u, hit, c)
        if sp.in_channel(x, y):
            # A rolling turn can overlap the mouth. Check the actual
            # projected corners. An axis-aligned centreline still has 60 mm.
            if (
                y == 1200.0
                and abs(math.sin(yaw)) < 1.0e-9
                and 696 <= x <= 854
                and len(f.solids) == 8
            ):
                assert abs(hit.distance - 60.0) < 1.0e-5
        dx, dy, _ = c.derivatives(float(u))[0]
        th = math.atan2(dy, dx)
        left, right = f.corridor(x, y, yaw, th)
        assert p.d_left_cmm <= left * 100 + 1.0e-5 and p.d_right_cmm <= right * 100 + 1.0e-5, (
            c,
            u,
            left,
            right,
        )
        body = 145 * abs(math.sin(th - yaw)) + 140 * abs(math.cos(th - yaw))
        assert 100 * body + p.cbf_margin_cmm <= min(p.d_left_cmm, p.d_right_cmm)
    assert p.cbf_margin_cmm > 0 and 0 < p.cbf_gamma_x100 <= 3000


def wheels(folder, scales=SCALES):
    checked = set()
    rows = []
    for layout, z, scale in itertools.product(("default", "layer92"), (1, 2), scales):
        f, route = track(layout, z, scale)
        assert len(route) == 8 and route[0].segments[0].curve.flags & sp.ZONE_DEPART
        assert route[-1].segments[-1].curve.flags & sp.ZONE_RETURN
        for leg in route:
            assert leg.flags == 1 and all(p.v_final > 0 for p in leg.segments[:-1])
            assert leg.optimum_s <= leg.seconds + 0.001
            prev = None
            for j, p in enumerate(leg.segments):
                key = (layout, p.curve, p.d_left_cmm, p.d_right_cmm)
                if key not in checked:
                    corridors(f, p)
                    checked.add(key)
                rpm, derivative, n = rim(p)
                assert rpm <= 280 * scale + 0.001 and derivative <= 540.0, (p, rpm, derivative)
                if prev:
                    assert abs(prev.v_final - p.v_init) < 1e-9
                    assert math.dist(prev.curve.b, p.curve.a) < 1e-5
                    assert abs(sp.wrap(prev.curve.at(1)[2] - p.curve.yaw)) < 1.0e-6
                    if p.v_init > 0:
                        assert timing._wire_continuous(prev.curve, p.curve)
                prev = p
                rows.append(
                    (
                        layout,
                        z,
                        scale,
                        leg.stage,
                        j,
                        p.seconds,
                        p.d_left_cmm,
                        p.d_right_cmm,
                        p.cbf_margin_cmm,
                        p.cbf_gamma_x100,
                        rpm,
                        derivative,
                        n,
                    )
                )
    with (folder / "wheels.csv").open("w", newline="") as fp:
        wr = csv.writer(fp)
        wr.writerow(
            "layout zone scale leg seg seconds left_cmm right_cmm margin_cmm gamma_x100 rpm rpmps samples".split()
        )
        wr.writerows(rows)
    return dict(
        segments=len(rows),
        cross_mm_per_side=60.0,
        corridor_sweeps=len(checked),
        wheel_instants=sum(x[-1] for x in rows),
        peak_rpm=max(x[-3] for x in rows),
        peak_rpm_s=max(x[-2] for x in rows),
    )


def revised_layout(folder):
    dev = rig()
    scenarios = (
        ("circle", 1200, 1200, 70),
        ("rect", 750, 1200, 60),
        ("circle", 320, 1710, 50),
        ("rect", 1710, 370, 32),
        ("circle", 810, 215, 40),
    )
    rows = []
    for form, x, y, width in scenarios:
        d = default_layout()
        d["obstacles"] = [
            dict(
                shape=form,
                x_mm=x,
                y_mm=y,
                id="fixture",
                diameter_mm=width,
                width_mm=width,
                height_mm=width,
            )
        ]
        path = folder / "fields" / f"{form}-{x}.json"
        save_layout(d, path)
        f = FieldSDF(load_layout(path))
        assert revision(d) == revision(f.layout)
        route = timing.plan(f, 1, 1.0)
        tf = Transform.at_start(sp.stops(d, 1)[0], 2.46)
        link = f, *encode(route, tf)
        for lag, eff, drift in ((20, 96, 35), (50, 94, -35), (65, 93, 35), (65, 93, -35)):
            rc, res, _ = execute(dev, link, lag, eff, drift)
            assert not rc and min(res[:, 1]) > 0 and min(res[:, 12]) > 0, (d, lag, rc, res)
            rows.append(
                dict(
                    form=form,
                    x=x,
                    y=y,
                    lag=lag,
                    eff=eff,
                    drift=drift,
                    seconds=round(float(res[:, 0].sum()), 4),
                    segments=sum(len(leg.segments) for leg in route),
                    gap_mm=float(min(res[:, 1])),
                )
            )
    d = default_layout()
    d["obstacles"] = [dict(shape="circle", id="closed", x_mm=1200, y_mm=370, diameter_mm=30)]
    try:
        timing.plan(FieldSDF(d), 1, 1.0)
    except ValueError:
        pass
    else:
        raise AssertionError("obstacle at required stop accepted")
    d["obstacles"][0]["enabled"] = False
    assert FieldSDF(d).sample(1200, 370, 0.0).distance > 0
    with (folder / "obstacles.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    return dict(
        layouts=len(scenarios),
        circuits=len(rows),
        min_gap_mm=min(row["gap_mm"] for row in rows),
        longest_s=max(row["seconds"] for row in rows),
        blocked_stop=True,
        disabled_obstacle=True,
    )


def run(folder):
    root = Path(folder)
    root.mkdir(exist_ok=True, parents=True)
    return dict(sdf=sdf(folder=root), wheel=wheels(root), obstacles=revised_layout(root))
