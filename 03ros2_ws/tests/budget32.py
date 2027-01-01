"""Independent time accounting for the frozen reference geometry.

This diagnostic cannot certify a global minimum for a different path, a
different set of poses or a different firmware. Read p->length and the
projected inlet limits back from the V6.2 C parser, then relax the chain.
There are no virtual time credits in the actual competition benchmark.
"""

from __future__ import annotations

import csv
import ctypes as C
from math import degrees, atan2, sqrt
from itertools import product

import numpy as np
from drive_replay import encode, rig
from r1_mission.field_layout import default_layout
from r1_mission.field_sdf import FieldSDF
from r1_mission.spline import stops, FLY
from r1_mission.toppra import plan, flyby
from r1_mission.transform import Transform

TAU = 0.085


def ramp(w, a, tau=TAU):
    return w / a + tau if w >= tau * a else 2 * sqrt(tau * w / a)


def displacement(p, u, a, tau):
    """Minimum transition distance from any speed in [0,u] up to p.

    For fixed p, 0.5*(p+x)*ramp(p-x) is concave in x, including at the
    triangular/trapezoidal join. Its minimum on [0,u] is at one end.
    """
    if p <= u:
        return 0.0
    return 0.5 * min(p * ramp(p, a, tau), (p + u) * ramp(p - u, a, tau))


def reachable(d, cap, a, tau, *bounds):
    def possible(p):
        return sum(displacement(p, u, a, tau) for u in bounds) <= d + 4.0e-6

    if possible(cap):
        return cap
    lo, hi = 0.0, cap
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        if possible(mid):
            lo = mid
        else:
            hi = mid
    return hi


def fastest(d, cap, a, vi, vf, tau):
    # For a given peak p, replacing each end velocity with its permitted
    # upper bound only reduces the lost distance during acceleration. This
    # relaxes compatibility between the two transitions. N(p)/p is minimized
    # where p*N'(p)-N(p) changes sign, since N(p) is convex and positive.
    def objective(p):
        numerator, derivative = d, 0.0
        for u in (vi, vf):
            w = max(p - u, 0.0)
            t = ramp(w, a, tau)
            numerator += 0.5 * w * t
            derivative += 0.5 * (t + (w / a if w >= a * tau else 0.5 * t))
        return numerator / p, derivative * p - numerator

    lo, hi = 0.0, reachable(d, cap, a, tau, vi, vf)
    if objective(hi)[1] <= 0.0:
        return objective(hi)[0]
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        if objective(mid)[1] > 0.0:
            hi = mid
        else:
            lo = mid
    return objective(hi)[0]


def relax(lines, tau):
    # Float tolerance is one-sided throughout, toward a faster completion.
    p = [(d, v + 2e-6, a + 2e-6) for d, v, a, *_ in lines]
    junction = [0.0, *(min(l[1], r[1]) for l, r in zip(p, p[1:])), 0.0]
    for i, (d, v, a) in enumerate(p):
        junction[i + 1] = reachable(d, junction[i + 1], a, tau, junction[i])
    for i in reversed(range(len(p))):
        d, v, a = p[i]
        junction[i] = reachable(d, junction[i], a, tau, junction[i + 1])
    return [fastest(d, v, a, vi, vf, tau) for (d, v, a), vi, vf in zip(p, junction, junction[1:])]


def inspect(lib, leg, tf):
    wire, _ = encode([leg], tf)
    table = np.zeros((24, 11), dtype=np.float64)
    count = lib.segment_budget(wire, len(wire), table.ctypes.data, len(table))
    assert count == len(leg.segments)
    rows = table[:count].tolist()
    for profile, row in zip(leg.segments, rows):
        d, v, a, b, h, k, total, stretch, vi, vf, peak = row
        assert d > 0 and v > 0 and b >= 0.9999 and stretch >= 1.0
        assert abs(profile.length - d) < 0.00015 and max(vi, vf) <= v + 1.0e-6
        if profile.curve.scan:
            assert leg.stage == FLY
            row[1] = min(v, 0.30)
    plain, shaped = relax(rows, 0.0), relax(rows, TAU)
    for row, t, u in zip(rows, plain, shaped):
        assert 0 < t <= u + 1e-5 and u <= row[6] + 1e-5, (leg.stage, row, t, u)
        row.extend([t, u])
    return rows


def rotations(lib):
    # Each batch has 3 raw→tray, 3 tray→rough, 3 rough→tray and 3
    # tray→storage LOADED strokes. Count these only. No credit for empty
    # return, Z lift, transfer, servo gates, ACKs or station inspection.
    trials = []
    for offset in (-150.0, 0.0, 150.0):
        ring = round(90.0 + degrees(atan2(offset, 200.0)), 2)
        extension = 70.0 if offset else 20.0
        for direction, start, end, x, n in (
            ("tray_to_ring", 198.0, ring, 20.0, 4),
            ("ring_to_tray", ring, 198.0, extension, 2),
        ):
            trials.append((direction, start, end, x, n))
    trials.append(("raw_to_tray", 90.0, 198.0, 20.0, 6))
    result = []
    for direction, start, end, x, n in trials:
        for held in (1, 0):
            a = np.zeros(6, dtype=np.float64)
            assert lib.rotation_budget(start, end, x, held, a.ctypes.data) == 1
            base, full, taps, amax, vmax, hz = a.tolist()
            assert 0 < base < full and taps == 2 + held
            assert vmax <= (420.0 if held else 520.0) and amax <= (850.0 if held else 1200.0)
            result.append(
                dict(
                    direction=direction,
                    start_deg=start,
                    end_deg=end,
                    x_mm=x,
                    load=held,
                    count=n if held else 0,
                    base_s=base,
                    shaped_s=full,
                    taps=int(taps),
                    accel=amax,
                    velocity=vmax,
                    hz=hz,
                )
            )
    return result


def storage_bound(leg):
    """Bound a monotone outer bypass under a continuous lateral limit.

    The body contains a 140 mm disc. Enlarging it by only 8 mm relaxes
    the true collision constraints. Set s=(x+y-2400)/sqrt(2) along the
    diagonal and d=(y-x-1300)/sqrt(2) pointing away from the obstacle at
    (550,1850). This argument is specific to the outer side of that corner.
    A curve d(s) has signed curvature d/ds[d'/sqrt(1+d'^2)]. At s=0 one
    of the two branches, followed away from zero, has slope >= 0. If its
    curvature magnitude stays below 1/R, then along that branch
        d(u) >= d(0) - R + sqrt(R^2-u^2)        for u<R.
    The two shoulders impose the SAME limit from either side. Use the
    weaker bound if R <= reach. For larger R invert the circular drop.
    No statements about other homotopies or tracking error.
    """
    from r1_mission.field_layout import template

    model = template()
    assert [550, 1400, 1000, 1850] in model["no_drive"]
    stations = model["stations"]
    assert stations["rough"]["rect"] == [0, 910, 150, 1490]
    assert stations["storage"]["rect"] == [910, 2250, 1490, 2400]
    # Convex hull derivative sign on the exact transmitted wire.
    diffs = []
    for p in leg.segments:
        controls = p.curve.wire().controls()
        diffs.extend(b[0] + b[1] - a[0] - a[1] for a, b in zip(controls, controls[1:]))
    assert min(diffs) > 0.0

    def root(f):
        for p in leg.segments:
            c = p.curve.wire()
            if f(*c.a) <= 0 <= f(*c.b):
                lo, hi = 0.0, 1.0
                for _ in range(50):
                    mid = (lo + hi) * 0.5
                    if f(*c.at(mid)[:2]) > 0:
                        hi = mid
                    else:
                        lo = mid
                x, y = c.at((lo + hi) * 0.5)[:2]
                return (x + y - 2400.0) / sqrt(2), (y - x - 1300.0) / sqrt(2)
        raise ValueError("missing shoulder")

    left = root(lambda x, y: y - 1490.0)
    right = root(lambda x, y: x - 910.0)
    center = root(lambda x, y: x + y - 2400.0)
    pad = 148.0
    reach = (2400.0 - 1490.0 - 150.0 - pad) / sqrt(2)
    height = (1490.0 - 150.0 - pad - 1300.0) / sqrt(2)
    assert -reach - 1.0e-6 <= left[0] < 0.0 < right[0] <= reach + 1.0e-6
    assert max(left[1], right[1]) <= height + 1.0e-6 and center[1] >= pad
    delta = pad - height
    assert 0 < delta < reach
    radius = (reach**2 + delta**2) / (2 * delta)
    return dict(
        geometry="monotone projected outer storage bypass",
        disc_mm=pad,
        lateral_mps2=0.65,
        half_span_mm=reach,
        drop_mm=delta,
        min_radius_upper_mm=radius,
        peak_curvature_speed_upper_mps=sqrt(0.00065 * radius),
        target_radius_mm=1000 * 0.60**2 / 0.65,
        measured_wire_sd_mm=[left, center, right],
        min_control_step_mm=min(diffs),
    )


def run(folder):
    lib = rig()
    lib.segment_budget.argtypes = [C.c_char_p, C.c_int, C.c_void_p, C.c_int]
    lib.rotation_budget.argtypes = [C.c_double] * 3 + [C.c_int, C.c_void_p]
    rotation = rotations(lib)
    with (folder / "rotations.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rotation[0])
        writer.writeheader()
        writer.writerows(rotation)
    data = {}
    bound = None
    with (folder / "segments.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            "case leg index length cap acc bound h k prepared stretch vi vf peak ideal jerk".split()
        )
        for dock, zone in product((2080, 2135), (1, 2)):
            layout = default_layout()
            layout["docks"]["raw_x_mm"] = dock
            field = FieldSDF(layout)
            basic = plan(field, zone)
            if dock == 2080 and zone == 1:
                bound = storage_bound(basic[3])
            tf = Transform.at_start(stops(layout, zone)[0], 2.46)
            for mode, legs in (("stop", basic), ("fly", (flyby(field, zone, 1.0), *basic[2:]))):
                case = f"{dock}_{zone}_{mode}"
                summary = {}
                for leg in legs:
                    rows = inspect(lib, leg, tf)
                    for i, row in enumerate(rows):
                        writer.writerow([case, leg.stage, i, *row])
                    summary[leg.stage] = dict(
                        ideal=sum(q[11] for q in rows),
                        jerk=sum(q[12] for q in rows),
                        prepared=sum(q[6] for q in rows),
                        stretched=sum(q[6] * q[7] for q in rows),
                        length_m=sum(q[0] for q in rows),
                    )
                total = {
                    key: sum(line[key] for line in summary.values())
                    for key in summary[legs[0].stage]
                }
                assert total["ideal"] <= total["jerk"] <= total["prepared"] <= total["stretched"]
                data[case] = dict(legs=summary, **total)
    assert sum(r["count"] for r in rotation) == 24
    return dict(
        model="fixed wire geometry, optimistic retiming only, no claim of global optimality",
        cases=data,
        outer_bend=bound,
        loaded_moves=24,
        loaded_r_base_s=sum(r["base_s"] * r["count"] for r in rotation),
        loaded_r_shaped_s=sum(r["shaped_s"] * r["count"] for r in rotation),
        loaded_r_tail_s=sum((r["shaped_s"] - r["base_s"]) * r["count"] for r in rotation),
    )
