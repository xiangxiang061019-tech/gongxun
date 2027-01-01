"""Measured planning time and replay with the pinned V6.2 C sources.

A seed is never changed in response to a solver result. The second sample
contains a provably enclosed berth, retained as an explicit negative test.
"""

from __future__ import annotations

import csv
import ctypes as C
import itertools
import json
import math
from pathlib import Path
import random
import time
import numpy as np
from r1_mission import spline as sp, toppra as tp
from r1_mission.field_sdf import FieldSDF
from r1_mission.field_layout import default_layout
from r1_mission.transform import Transform
from drive_replay import execute, encode, rig

SEEDS = (358832, 514032)


def dataset(seed=358832, n=60):
    d = default_layout()
    base = FieldSDF(d)
    marks = set(sum([sp.stops(d, z) for z in [1, 2]], []))
    fixed = [v for _, v, k in base.solids]
    rng = random.Random(seed)
    for i in range(n):
        obs = []
        while len(obs) < 1 + i % 3:
            x = rng.randint(80, 2320)
            y = rng.randint(80, 2320)
            if any(a - 60 < x < c + 60 and b - 60 < y < e + 60 for a, b, c, e in fixed):
                continue
            if any(math.hypot(x - u, y - v) < 320 for u, v, _ in marks):
                continue
            if any(math.hypot(x - v["x_mm"], y - v["y_mm"]) < 180 for v in obs):
                continue
            obs.append(
                dict(
                    id=f"ref{len(obs) + 1}",
                    shape=rng.choice(("rect", "circle")),
                    x_mm=x,
                    y_mm=y,
                    width_mm=rng.randint(20, 68),
                    height_mm=rng.randint(18, 76),
                    diameter_mm=rng.randint(24, 78),
                )
            )
        yield FieldSDF(dict(d, obstacles=obs)), 1 + (i % 2)


def gradient():
    """Probe the reverse-mode gradient at smooth points with active hinges."""
    base = default_layout()
    base["obstacles"] = [dict(id="disk", x_mm=719, y_mm=1127, shape="circle", diameter_mm=49)]
    f = FieldSDF(base)
    fn = f.native.r1_gradient_test
    P, D, I = C.c_void_p, C.c_double, C.c_int
    fn.argtypes = [P, I, D, I, P, P, P, P]
    fn.restype = I
    rng = np.random.default_rng(411)
    weights = np.array([*sp.BEND_WEIGHTS, 1.3, 0.0, 1.0, 0.61], dtype=float)
    errors = []
    active = 0
    for i in range(24):
        origin = np.array(
            [
                [0.31, 1.20, -0.35],
                [0.32, 1.48, -0.35],
                [0.318, 1.84, -0.4],
                [0.41, 1.98, -0.53],
                [0.64, 2.095, -0.65],
                [0.899, 2.091, -0.70],
                [1.2, 2.09, -0.70],
            ],
            dtype=float,
        )
        if i % 2:
            origin = np.array(
                [
                    [0.375, 1.205, -0.25],
                    [0.52, 1.196, -0.125],
                    [0.73, 1.320, -0.04],
                    [0.924, 1.22, 0.01],
                    [1.121, 1.205, 0.09],
                ],
                dtype=float,
            )
        origin += rng.uniform(-0.006, 0.006, origin.shape)
        v = origin + rng.uniform(-0.002, 0.002, origin.shape)

        def obj(vec):
            out = np.empty(2 + vec.size)
            assert fn(
                *f.args,
                len(v),
                origin.ctypes.data,
                vec.ctypes.data,
                weights.ctypes.data,
                out.ctypes.data,
            )
            return out

        weights[8] = 0.4 if i % 4 >= 2 else 0.0
        result = obj(v)
        active += result[-1] > 0.0
        eps = 2.0e-8
        for j in range(v.size):
            case = v.copy()
            case.flat[j] += eps
            plus = obj(case)[0]
            case.flat[j] -= 2.0 * eps
            fd = (plus - obj(case)[0]) / (2 * eps)
            errors.append(abs(fd - result[j + 1]) / (1 + abs(fd)))
    assert active >= 20 and max(errors) < 0.00006, (active, max(errors))
    return dict(
        control_partials=len(errors), hinges=int(active), max_normalized_error=float(max(errors))
    )


def check_jets():
    rng = np.random.default_rng(338)
    errors = []
    for _ in range(72):
        t = rng.uniform(-1.5, 1.5, 4)
        c = sp.Curve(
            (235.0, 340.0),
            (552.0, 420.0),
            (260.0, 121.0),
            (338.0, -75.0),
            330.0,
            t[0],
            t[1],
            sp.CBF_EN,
            t[2],
            t[3],
        )
        u = np.linspace(0.001, 0.999, 77)
        eps = 1.0e-6
        rate, g, dg, k, h = tp.jets(c, u)
        for j in [0, 20, 50, 76]:
            d, e = c.derivatives(u[j])
            v = math.hypot(*d[:2]) * 0.001
            assert abs(v - rate[j]) < 1.0e-10 and abs(h[j] - d[2] / v) < 1.0e-9
            assert abs(k[j] - (d[0] * e[1] - d[1] * e[0]) * 1.0e-6 / v**3) < 1.0e-9
        fd = (tp.jets(c, u + eps)[1] - tp.jets(c, u - eps)[1]) / (2 * eps * rate[:, None])
        errors.extend(np.abs(dg - fd).ravel())
    assert max(errors) < 1.0e-6, max(errors)
    return dict(wheel_derivatives=len(errors), max_error=float(max(errors)))


def check_joins():
    """Probe the batched binary32 check, plus a no-extra-slots fly exit."""
    from dataclasses import replace

    rng = random.Random(652433)
    measured = refused = steep = 0
    worst = 0.0
    for n in range(4, 25):
        # Deliberately non-uniform chord lengths, with equal *parameter*
        # intervals as used by the cardinal solver.
        points = [
            (
                370.0 + 118.0 * i + rng.uniform(-7.0, 7.0),
                240.0 + rng.uniform(-34.0, 34.0),
                0.12 * i + rng.uniform(-0.02, 0.02),
            )
            for i in range(n + 1)
        ]
        original = sp.cardinal(points)
        original[0] = replace(original[0], scan=True)
        result = tp._clamp_fly_exit(original)
        assert result and len(result) == n and result[:-3] == original[:-3]
        assert tp._clamp_fly_exit(result) is None
        blocked = [*original[:-1], replace(original[-1], scan=True)]
        assert tp._clamp_fly_exit(blocked) is None
        for a, b in zip(original, result):
            assert (a.a, a.b, a.ta, a.tb) == (b.a, b.b, b.ta, b.tb)
        p, q = result[-1].derivatives(1.0)
        assert max(abs(p[2]), abs(q[2])) < 1.0e-10
        assert math.dist(original[-1].at(1.0), result[-1].at(1.0)) < 1.0e-10
        for a, b in zip(result, result[1:]):
            for x, y in zip((a.at(1.0), *a.derivatives(1.0)), (b.at(0.0), *b.derivatives(0.0))):
                worst = max(worst, math.dist(x, y))
        steep += 1
        for chain in (original, result):
            assert not tp._wire_joins(chain)
            for i, c in enumerate(chain):
                if not i:
                    continue
                assert tp._wire_continuous(chain[i - 1], c)
                # Independent first-jet and second-jet defects. Both must
                # be caught on the first boundary, even with valid suffixes.
                for field in ("ta_yaw", "sweep"):
                    broken = replace(c, **{field: getattr(c, field) + 0.003})
                    assert not tp._wire_continuous(chain[i - 1], broken)
                    assert tp._wire_joins([*chain[:i], broken, *chain[i + 1 :]]) == i
                    refused += 1
                measured += 1
    assert worst < 1.0e-8 and measured == 546 and refused == 1092
    return dict(accepted=measured, refused=refused, tapers=steep, worst=worst)


def check_approach():
    """Independent endpoint jets, shared-parameter C2 seams and protected knots."""
    from dataclasses import replace

    def jet(c, u, arc):
        v, a = map(np.array, c.derivatives(u))
        norm = math.dist((0, 0), v[:2])
        if arc:
            along = sum(x * y for x, y in zip(v[:2], a[:2])) / norm**2
            return np.r_[c.at(u), v / norm, (a - along * v) / norm**2]
        return np.r_[c.at(u), v / c.h, a / c.h**2]

    field = FieldSDF(default_layout())
    errors = []
    refused = 0
    saves = []
    for zone in (1, 2):
        curve, stats = sp.fly_curves(field, zone)
        seed = tp.schedule(field, tp._clamp_fly_exit(curve) or curve, 1.0, sp.FLY, stats=stats)
        improved = tp._approach_trial(field, seed, 1.0, stats)
        saves.append(seed.seconds - improved.seconds)
        index = next(i for i, t in enumerate(seed.segments) if t.curve.scan)
        assert improved.segments[index].curve == seed.segments[index].curve
        for offset in (3,) if zone == 1 else (3, 6):
            j = index - offset
            group = seed.segments[j : j + 3]
            changed = [s.curve for s in improved.segments[j : j + 3]]
            for n in (0, 1):
                k = -n
                errors.append(math.dist(jet(group[k].curve, n, True), jet(changed[k], n, True)))
            for a, b in zip(changed, changed[1:]):
                errors.append(math.dist(jet(a, 1, False), jet(b, 0, False)))
                assert tp._wire_continuous(a, b)
            before = group[0]
            for c in (
                replace(before.curve, scan=True),
                replace(before.curve, aperture=True),
                replace(before.curve, flags=sp.ZONE_DEPART),
                replace(before.curve, departure=(1, 2, 3)),
            ):
                try:
                    tp._approach_cubic((replace(before, curve=c), *group[1:]), 1.0, 1.0, 1.0)
                except ValueError:
                    refused += 1
    assert refused == 12 and max(errors) < 1e-8 and min(saves) > 0.005
    return dict(errors=len(errors), worst=max(errors), refused=refused, gain_s=saves)


def check_taper():
    """Compare support to explicit corners and restore global u after a split."""
    rng = np.random.default_rng(358854)
    field = FieldSDF(default_layout())
    seam = shape = support = speed_error = 0.0
    trials = interior = 0
    count = 0
    wire = 0
    for _ in range(32):
        yaw, turn, l, r = rng.uniform(-0.75, 0.75, 4)
        c = sp.Curve(
            (500.0, 290.0),
            (1500.0, 310.0),
            (1024.0, -16.0),
            (949.0, 49.0),
            1000.0,
            yaw,
            turn,
            sp.CBF_EN,
            l,
            r,
        )
        speed = float(rng.uniform(0.20, 0.87))
        native = field.native.r1_support_ahead((C.c_double * 12)(*c.vector()), speed)
        high = 0.0
        corners = []
        for j in range(33):
            _, _, heading = c.at(j / 32.0)
            (dx, dy, dth), (ux, uy, _) = c.derivatives(j / 32.0)
            d = math.hypot(dx, dy)
            beta = math.atan2(dy, dx) - heading
            k = 1000.0 * (dx * uy - dy * ux) / d**3
            for curve in (k, 0.0) if j in (0, 32) else (k,):
                rate = speed * (curve - 1000.0 * dth / d)
                for x, y in itertools.product((-145.0, 145.0), (-140.0, 140.0)):
                    pos = y * math.cos(beta) - x * math.sin(beta)
                    dot = -rate * (x * math.cos(beta) + y * math.sin(beta))
                    high = max(high, pos + dot / 30.0)
                    corners.append((pos, dot / (30.0 * speed)))
        support = max(support, abs(native - high))
        # Independent oracle: bisection on all projected corners vs the
        # direct affine intersection.  Check active and inactive thresholds.
        samples = np.array(corners)
        pos = samples[:, 0]
        slope = samples[:, 1]
        for factor in (1.0, 16.0):
            # Also check a short cell of identical angle and tangent
            # profile. Position scales down, spatial rate scales up.
            shape_vec = (*[x / factor for x in c.vector()[:8]], *c.vector()[8:])
            derivative = slope * factor
            demand = float(np.max(pos + speed * derivative))
            for room in (demand + 0.75, demand - 0.30, demand - 1.0, max(pos) + 0.35):
                got = field.native.r1_barrier_limit(
                    (C.c_double * 12)(*shape_vec), speed, room, 0.26, 0.64
                )
                if demand <= room + 0.26:
                    expect = speed
                elif max(pos) >= room - 0.64:
                    # No feasible prefix containing zero, even when a
                    # receding corner admits an isolated faster interval.
                    expect = 0.0
                else:
                    lo, hi = 0.0, speed
                    for _ in range(45):
                        x = 0.5 * (lo + hi)
                        if np.max(pos + x * derivative) <= room - 0.64:
                            lo = x
                        else:
                            hi = x
                    expect = lo
                speed_error = max(speed_error, abs(got - expect))
                interior += int(0 < got < speed)
                trials += 1
        for w in (1.0, 0.70, 0.45):
            cells = tp.ease_end(c, w)
            last = None
            a = 0.0
            for q in cells:
                width = q.h / c.h
                assert sp.certify(field, q) >= 8.0

                def global_jet(u):
                    t, e = q.derivatives(u)
                    return np.r_[q.at(u), np.array(t) / width, np.array(e) / width**2]

                before = global_jet(0.0)
                if last is None:
                    d, e = c.derivatives(0.0)
                    expect = np.r_[c.at(0.0), d, e]
                else:
                    expect = last
                seam = max(seam, float(np.max(np.abs(before - expect))))
                for u in (0.0, 0.21, 0.57, 0.99, 1.0):
                    shape = max(shape, math.dist(q.at(u)[:2], c.at(a + u * width)[:2]))
                a += width
                last = global_jet(1.0)
            seam = max(
                seam, math.dist(last[:3], c.at(1.0)), abs(float(last[5])), abs(float(last[8]))
            )
            assert abs(a - 1.0) < 1.0e-12
            for q, v in zip(cells, cells[1:]):
                assert tp._wire_continuous(q, v)
                wire += 1
            count += 1
    assert seam < 1.0e-8 and shape < 1.0e-8 and support < 1.0e-8
    assert trials == 256 and interior > 15 and speed_error < 1.0e-8, (interior, speed_error)
    return dict(
        cases=count,
        wire_joins=wire,
        max_jet_error=seam,
        max_shift_mm=shape,
        support_error_mm=float(support),
        corner_cases=trials,
        interior=interior,
        limit_error_mps=float(speed_error),
    )


def enclosed(field, zone):
    # The boundary of [0,655] x [0,810] separates the start and QR dock.
    # A rectangle carries an inscribed disk of radius 140 in every yaw.
    # Test the actual random obstacles, including their declared shapes.
    a, b = sp.stops(field.layout, zone)[:2]
    assert a[0] < 655 and a[1] < 810 and b[0] > 655
    assert field.solids[0][1] == [550, 550, 1000, 1000]
    _, west, r1 = field.solids[8]
    _, south, r2 = field.solids[9]
    assert not (r1 or r2) and west[1] < 810 < west[3] and south[0] < 655 < south[2]
    gaps = [west[0], 550.0 - west[2], south[1], 550.0 - south[3]]
    assert max(gaps) < 2 * (140 + 5)
    return dict(escape_widths_mm=gaps, minimum_width_mm=290.0)


def replay(lib, f, z, legs, lag, eff, dr, mount=2.46, trace=False):
    tf = Transform.at_start(sp.stops(f.layout, z)[0], mount)
    rc, m, v = execute(lib, (f, *encode(legs, tf)), lag, eff, dr, want_trace=trace)
    extra = np.zeros((len(legs), 5))
    lib.replay_witness.argtypes = [C.c_void_p, C.c_int]
    lib.replay_witness.restype = None
    lib.replay_witness(extra.ctypes.data, len(legs))
    assert rc == 0 and np.all(m[:, 7] == 4) and not m[:, [8, 9, 13]].any(), (
        z,
        lag,
        eff,
        dr,
        rc,
        m.tolist(),
    )
    assert np.min(m[:, 1]) >= 5.0 - 1.0e-8 and np.min(extra[:, 0]) >= 8.0 - 1.0e-8, (
        m[:, 1],
        extra[:, 0],
        z,
        lag,
        eff,
        dr,
    )
    for k, l in enumerate(legs):
        assert (
            l.flags == 1
            and len(l.segments) - 1 == extra[k, 2]
            and all(s.v_final > 0.0 for s in l.segments[:-1])
        )
        if l.stage.startswith("ROUGH"):
            assert extra[k, 1] > 0.01, (l.stage, extra[k])
    return m, extra, v


def save(folder, name, rows):
    with (folder / name).open("w", encoding="utf-8", newline="") as out:
        wr = csv.DictWriter(out, fieldnames=list(rows[0]))
        wr.writeheader()
        wr.writerows(rows)


def save_compressed(path, fields, rows):
    """Keep --only motion32 independent of the vision and JPEG kernels."""
    import gzip
    import io

    with path.open("wb") as raw:
        with gzip.GzipFile(filename="", fileobj=raw, mode="wb", mtime=0) as compressed:
            with io.TextIOWrapper(compressed, encoding="utf-8", newline="") as text:
                writer = csv.writer(text)
                writer.writerow(fields.split())
                writer.writerows(rows)


def route_hashes(field, zone, legs, fly):
    """Fingerprint every byte replayed at each of the three mount angles."""
    import hashlib

    modes = {"stop": legs}
    if fly:
        modes["fly"] = (fly, *legs[2:])
    origin = sp.stops(field.layout, zone)[0]
    return {
        name: hashlib.sha256(
            b"".join(
                encode(route, Transform.at_start(origin, angle))[0] for angle in (0.0, 2.46, 2.50)
            )
        ).hexdigest()
        for name, route in modes.items()
    }


def random_layouts(lib, folder):
    raw = []
    rows = []
    blocked = []
    plans = []
    layers = []
    changed = 0
    nominal = {z: tp.plan(FieldSDF(default_layout()), z, 1.0) for z in (1, 2)}
    for seed in SEEDS:
        for i, (g, z) in enumerate(dataset(seed, 60)):
            raw.append(dict(seed=seed, index=i, zone=z, layout=g.layout))
            bad = seed == 514032 and i == 59
            begin = time.perf_counter_ns()
            try:
                p = tp.plan(g, z, 1.0)
            except ValueError as exc:
                raw[-1]["plan_ms"] = (time.perf_counter_ns() - begin) * 1.0e-6
                assert bad, (seed, i, z, str(exc))
                blocked.append(dict(seed=seed, index=i, reason=str(exc), **enclosed(g, z)))
                continue
            assert not bad
            elapsed = (time.perf_counter_ns() - begin) * 1.0e-6
            raw[-1]["plan_ms"] = elapsed
            try:
                fly = tp.flyby(g, z, 1.0)
            except ValueError:
                fly = None
            raw[-1]["wire_sha256"] = route_hashes(g, z, p, fly)
            plans.append(elapsed)
            if seed == SEEDS[0]:
                layers.append(elapsed)
            moved = any(l.segments != k.segments for l, k in zip(p, nominal[z]))
            changed += moved
            for l in p:
                for s in l.segments:
                    sp.certify(g, s.curve)
            for lag, eff, dr in ((20, 93, 35), (65, 93, -35), (65, 93, 35)):
                m, x, _ = replay(lib, g, z, p, lag, eff, dr)
                rows.append(
                    dict(
                        seed=seed,
                        index=i,
                        zone=z,
                        objects=len(g.layout["obstacles"]),
                        plan_ms=round(elapsed, 4),
                        changed=int(moved),
                        lag_ms=lag,
                        eff_pct=eff,
                        drift_mrad_s=dr,
                        seconds=round(float(m[:, 0].sum()), 4),
                        gap_mm=float(m[:, 1].min()),
                        outside_zone_mm=float(x[:, 0].min()),
                        joins=int(x[:, 2].sum()),
                        min_join_mps=float(x[:, 1].min()),
                        cbf_ticks=int(m[:, 4].sum()),
                        relaxed_ticks=int(m[:, 5].sum()),
                        max_segments=max(len(l.segments) for l in p),
                    )
                )
    assert len(plans) == 119 and len(blocked) == 1 and len(rows) == 357 and changed > 30
    (folder / "layouts.json").write_text(
        json.dumps(raw, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    save(folder, "obstacles.csv", rows)
    return dict(
        seeds=SEEDS,
        requested=len(raw),
        first_set=len(layers),
        feasible=len(plans),
        blocked=blocked,
        rerouted_or_retimed=changed,
        drives=len(rows),
        collisions=0,
        stops_in_rough=0,
        min_gap_mm=min(r["gap_mm"] for r in rows),
        outside_zone_mm=min(r["outside_zone_mm"] for r in rows),
        cbf_ticks=sum(r["cbf_ticks"] for r in rows),
        relaxed_ticks=sum(r["relaxed_ticks"] for r in rows),
        first_max_ms=max(layers),
        plan_median_ms=float(np.median(plans)),
        plan_p95_ms=float(np.percentile(plans, 95)),
        plan_all_max_ms=max(s["plan_ms"] for s in raw),
        plan_max_ms=max(plans),
        lt200ms=sum(t < 200.0 for t in plans),
    )


def exposure(leg, floor, max_ms, key):
    """Use absolute entry/exit planes and every intersected 5 ms floor increment."""
    (camera,) = (s for s in leg.segments if s.curve.scan)
    c = camera.curve
    # Restore the field's integer-mm planes. Require both wire endpoints
    # within one binary32 rounding unit of the specified 300 mm corridor.
    origin = np.rint(c.a)
    finish = np.rint(c.b)
    assert math.dist(c.wire().a, origin) < 0.00012 and math.dist(c.wire().b, finish) < 0.00012
    direction = (finish - origin) / 300.0
    assert abs(np.linalg.norm(direction) - 1.0) < 1e-10
    points = floor[: round(max_ms / 5)]
    assert np.isfinite(points).all() and np.all(np.diff(points[:, 0]) == 5)
    x = (points[:, 1:3] - origin) @ direction
    i = int(np.flatnonzero(x >= 0.0)[0]) - 1
    j = int(np.flatnonzero(x >= 300.0)[0])
    assert i >= 0 and j > i + 1 and np.all(np.diff(x[i : j + 1]) > 0.0)
    sample = points[i : j + 1]
    speeds = np.linalg.norm(np.diff(sample[:, 1:3], axis=0), axis=1) / 5.0
    start, end = np.interp([0.0, 300.0], x[i : j + 1], sample[:, 0])
    duration = (end - start) * 0.001
    assert speeds.min() >= 0.25 and speeds.max() <= 0.30 and 1.0 <= duration <= 1.2, (
        key,
        speeds.min(),
        speeds.max(),
        duration,
    )
    out = dict(
        trial=key,
        x_mm=origin[0],
        y_mm=origin[1],
        ux=direction[0],
        uy=direction[1],
        speed_limit_mps=c.ceiling,
        v_min_mps=float(speeds.min()),
        v_max_mps=float(speeds.max()),
        start_ms=float(start),
        end_ms=float(end),
        duration_s=float(duration),
        yaw_deg=math.degrees(float(np.max(np.abs(sample[:, 3])))),
        lateral_mm=float(np.max(np.abs((sample[:, 1:3] - origin) @ [-direction[1], direction[0]]))),
        intervals=len(speeds),
    )
    return out, [(key, int(ms), x, y, yaw) for ms, x, y, yaw in sample]


def benchmark(lib, folder):
    lib.replay_observe.argtypes = [C.c_void_p, C.c_uint]
    lib.replay_observe.restype = None
    windows = []
    floor_samples = []
    summary = {}
    rows = []
    for z in [1, 2]:
        field = FieldSDF(default_layout())
        begin = time.perf_counter_ns()
        p = tp.plan(field, z)
        cost = (time.perf_counter_ns() - begin) * 1.0e-6
        fly = tp.flyby(field, z, 1.0)
        both = (time.perf_counter_ns() - begin) * 1.0e-6
        for mode, legs in (("stop", p), ("fly", (fly, *p[2:]))):
            best = {}
            cases = []
            for lag, eff, dr, angle in itertools.product(
                (20, 30, 40, 50, 60, 65), (93, 94, 95, 96), (-35, 0, 35), (0.0, 2.46, 2.50)
            ):
                typical = (lag, eff, dr, angle) == (40, 94, 0, 2.46)
                if mode == "fly":
                    poses = np.full((8000, 4), np.nan)
                    lib.replay_observe(poses.ctypes.data, len(poses))
                try:
                    m, x, trace = replay(lib, field, z, legs, lag, eff, dr, angle, typical)
                finally:
                    lib.replay_observe(None, 0)
                if mode == "fly":
                    record, points = exposure(fly, poses, m[0, 0] * 1000, len(windows))
                    windows.append(
                        dict(
                            zone=z,
                            lag_ms=lag,
                            eff_pct=eff,
                            drift_mrad_s=dr,
                            mount_deg=angle,
                            **record,
                        )
                    )
                    floor_samples.extend(points)
                public_min = float(min(x[:, 0]))
                c = dict(
                    zone=z,
                    mode=mode,
                    lag_ms=lag,
                    eff_pct=eff,
                    drift_mrad_s=dr,
                    mount_deg=angle,
                    seconds=round(float(m[:, 0].sum()), 4),
                    min_gap_mm=float(min(m[:, 1])),
                    outside_zone_mm=public_min,
                    cbf_ticks=int(sum(m[:, 4])),
                    relaxed_ticks=int(sum(m[:, 5])),
                    min_join_mps=float(min(x[:, 1])),
                    max_stretch=float(max(x[:, 3])),
                    peak_mps=float(max(x[:, 4])),
                    max_xy_mm=float(max(m[:, 2])),
                    max_yaw_deg=float(max(m[:, 3])),
                )
                for k, leg in enumerate(legs):
                    c[leg.stage] = round(float(m[k, 0]), 4)
                cases.append(c)
                rows.append(c)
                if typical:
                    best = dict(c)
                    best.update(
                        seconds_per_leg={
                            l.stage: round(float(m[k, 0]), 4) for k, l in enumerate(legs)
                        },
                        cbf_by_leg={l.stage: int(m[k, 4]) for k, l in enumerate(legs)},
                        apex_mps={},
                    )
                    np.savetxt(
                        folder / f"trace-{mode}-{z}.csv",
                        trace,
                        delimiter=",",
                        fmt="%.9g",
                        header="leg,ms,seg,x_mm,y_mm,yaw_rad,cte_mm,cbf_h_mm,cbf,elapsed_s,gap_mm",
                        comments="",
                    )
                    for k, leg in enumerate(legs):
                        if leg.stage.startswith(("RAW", "STORAGE")):
                            u = np.linspace(0, 1, 65)
                            curvature = [np.abs(tp.jets(s.curve, u)[3]) for s in leg.segments]
                            j, h = np.unravel_index(np.argmax(curvature), np.shape(curvature))
                            point = leg.segments[j].curve.at(u[h])
                            samples = trace[trace[:, 0] == k]
                            idx = np.argmin(
                                np.hypot(samples[:, 3] - point[0], samples[:, 4] - point[1])
                            )
                            assert 0 < idx < len(samples) - 1
                            best["apex_mps"][leg.stage] = (
                                math.dist(samples[idx + 1, 3:5], samples[idx - 1, 3:5]) / 20.0
                            )
            assert len(cases) == 216 and best
            summary[f"{mode}{z}"] = dict(
                cases=len(cases),
                plan_ms=cost,
                both_ms=both,
                reference=best,
                median_s=float(np.median([r["seconds"] for r in cases])),
                peak_s=max(r["seconds"] for r in cases),
                collisions=0,
                stops_in_rough=0,
                min_gap_mm=min(r["min_gap_mm"] for r in cases),
                min_outside_mm=min(r["outside_zone_mm"] for r in cases),
                cbf_ticks=sum(r["cbf_ticks"] for r in cases),
                max_stretch=max(r["max_stretch"] for r in cases),
            )
            if mode == "fly":
                subset = [w for w in windows if w["zone"] == z]
                assert len(subset) == 216
                summary[f"fly{z}"]["exposure"] = dict(
                    cases=len(subset),
                    intervals=sum(w["intervals"] for w in subset),
                    floor_ms=5,
                    v_min_mps=min(w["v_min_mps"] for w in subset),
                    v_max_mps=max(w["v_max_mps"] for w in subset),
                    duration_min_s=min(w["duration_s"] for w in subset),
                    duration_max_s=max(w["duration_s"] for w in subset),
                    max_yaw_deg=max(w["yaw_deg"] for w in subset),
                    max_lateral_mm=max(w["lateral_mm"] for w in subset),
                )
    save(folder, "exposure.csv", windows)
    save_compressed(folder / "scan-floor.csv.gz", "trial ms x_mm y_mm yaw_rad", floor_samples)
    for mode in ("fly", "stop"):
        save(folder, mode + ".csv", [r for r in rows if r["mode"] == mode])
    return summary


def rate_cases(lib, folder):
    """Sweep all integer console percentages and compare to the unprojected solve."""
    field = FieldSDF(default_layout())
    a, b = sp.stops(field.layout, 1)[2:4]
    rough, stats = next(sp.proposals(field, a, b, "ROUGH_1"))
    alternative = tp.rate_projection(rough)
    assert alternative and len(alternative) < len(rough)
    seam = 0.0
    for left, right in zip(alternative, alternative[1:]):

        def jet(c, u):
            d, e = c.derivatives(u)
            return np.r_[c.at(u), np.array(d) / c.h, np.array(e) / c.h**2]

        seam = max(seam, float(np.max(np.abs(jet(left, 1.0) - jet(right, 0.0)))))
        assert tp._wire_continuous(left, right)
    assert seam < 1.0e-8 and tp.rate_projection(alternative) is None
    rows = []
    launches = []
    for pct in range(50, 101):
        scale = pct / 100
        ordinary = tp.schedule(field, rough, scale, "ROUGH_1", stats=stats)
        for z in [1, 2]:
            stops = tp.plan(field, z, scale)
            chosen = stops[2]
            assert stops[5].segments == chosen.segments
            assert chosen.seconds <= ordinary.seconds + 1.0e-6
            fly = tp.flyby(field, z, scale)
            for mode, legs in (("stop", stops), ("fly", (fly, *stops[2:]))):
                # The full Cartesian product on each departure checks the
                # 100 Hz phasing at the narrowest wall. Keep every result.
                origin = sp.stops(field.layout, z)[0]
                wires = {
                    angle: (field, *encode([legs[0]], Transform.at_start(origin, angle)))
                    for angle in (0.0, 2.46, 2.50)
                }
                for lag, eff, dr, angle in itertools.product(
                    (20, 30, 40, 50, 60, 65), (93, 94, 95, 96), (-35, 0, 35), (0.0, 2.46, 2.50)
                ):
                    rc, q, _ = execute(lib, wires[angle], lag, eff, dr)
                    w = np.zeros((1, 5))
                    lib.replay_witness.argtypes = [C.c_void_p, C.c_int]
                    lib.replay_witness.restype = None
                    lib.replay_witness(w.ctypes.data, 1)
                    assert rc == 0 and q[0, 7] == 4 and not q[0, [8, 9, 13]].any()
                    assert q[0, 1] >= 5.0 - 1.0e-8 and w[0, 0] >= 8.0 - 1.0e-8 and w[0, 1] > 0.0
                    launches.append(
                        (
                            pct,
                            z,
                            mode,
                            lag,
                            eff,
                            dr,
                            angle,
                            round(q[0, 0], 4),
                            q[0, 1],
                            w[0, 0],
                            w[0, 1],
                            int(q[0, 4]),
                            int(q[0, 5]),
                            q[0, 2],
                            q[0, 3],
                        )
                    )
                for lag, eff, dr, angle in ((20, 93, 35, 0.0), (65, 96, -35, 2.50)):
                    m, x, _ = replay(lib, field, z, legs, lag, eff, dr, angle)
                    i = 1 if mode == "fly" else 2
                    rows.append(
                        dict(
                            zone=z,
                            scale_pct=pct,
                            mode=mode,
                            lag_ms=lag,
                            segments=len(chosen.segments),
                            ordinary_s=ordinary.seconds,
                            chosen_s=chosen.seconds,
                            measured_s=m[i, 0],
                            second_s=m[i + 3, 0],
                            gap_mm=min(m[:, 1]),
                            outside_mm=min(x[:, 0]),
                            join_mps=min(x[:, 1]),
                            cbf_ticks=int(sum(m[:, 4])),
                            relaxed=int(sum(m[:, 5])),
                            max_xy_mm=max(m[:, 2]),
                            max_yaw_deg=max(m[:, 3]),
                        )
                    )
    save(folder, "percent.csv", rows)
    save_compressed(
        folder / "launch_percent.csv.gz",
        "scale_pct zone mode lag_ms eff_pct drift_mrad_s mount_deg seconds gap_mm outside_mm "
        "join_mps cbf relaxed xy_mm yaw_deg",
        launches,
    )
    return dict(
        launches=len(launches),
        launch_cbf=sum(q[11] for q in launches),
        launch_relaxed=sum(q[12] for q in launches),
        launch_gap_mm=min(q[8] for q in launches),
        launch_outside_mm=min(q[9] for q in launches),
        cases=len(rows),
        seam_error=seam,
        projected=sum(r["segments"] == 11 for r in rows),
        gain_s=ordinary.seconds - chosen.seconds,
        cbf=sum(r["cbf_ticks"] for r in rows),
        gap_mm=min(r["gap_mm"] for r in rows),
        outside_mm=min(r["outside_mm"] for r in rows),
        max_xy_mm=max(r["max_xy_mm"] for r in rows),
        max_yaw_deg=max(r["max_yaw_deg"] for r in rows),
    )


def run(folder):
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    lib = rig()
    return dict(
        gradients=gradient(),
        jets=check_jets(),
        taper=check_taper(),
        joins=check_joins(),
        approach=check_approach(),
        benchmark=benchmark(lib, folder),
        layouts=random_layouts(lib, folder),
        percent=rate_cases(lib, folder),
    )
