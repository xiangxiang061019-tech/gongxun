"""Fixed additional obstacle sets and expanded timing corners."""

import itertools
import json
import math
from pathlib import Path
import time

import numpy as np
from motion32 import dataset, replay, rig, save, sp, route_hashes
from r1_mission.route import preview

SEEDS = (20261229, 321296)
# Expanded fixed subset from development stress, without excluding these
# samples from the normal distributions. A fourth seed is evaluated in full.
CHALLENGE = {
    514032: [11, 23],
    20261229: [41, 80, 101, 265],
    321296: [52, 70, 71, 146, 194, 196, 229, 254, 293, 308],
    6202419: [41],
}
CORNERS = ((65, 93, 35, 0.0), (65, 93, -35, 2.50), (20, 95, 35, 2.46), (20, 96, -35, 2.46))


def sub(a, b):
    if a[1] < b[0]:
        return a[1], b[0]
    if b[1] < a[0]:
        return a[0], b[1]
    m = 0.5 * (max(a[0], b[0]) + min(a[1], b[1]))
    return m, m


def inside(a, b, q):
    # Half-open +X ray. Ignore segments parallel to it.
    if (a[1] > q[1]) == (b[1] > q[1]):
        return False
    return q[0] < a[0] + (b[0] - a[0]) * (q[1] - a[1]) / (b[1] - a[1])


def cuts(g, start, end):
    """Odd ray crossing on a loop formed from intersecting inflated solids.

    All centrelines are forbidden since a 140 mm disk fits the body
    at every yaw. The 5 mm pad is the smallest admissible anywhere.
    Distances use exact rectangle corners or circle centres. Subtract
    circle radii only for the joining edges, which are shortest segments.
    """
    pad = 5.0
    polys = []
    for name, (x0, y0, x1, y1), radius in list(g.solids) + [
        ("left", (0, 0, 0, 2400), 0),
        ("right", (2400, 0, 2400, 2400), 0),
        ("south", (0, 0, 2400, 0), 0),
        ("north", (0, 2400, 2400, 2400), 0),
    ]:
        c = (0.5 * (x0 + x1), 0.5 * (y0 + y1))
        box = [(x0, x1), (y0, y1)] if not radius else [(v, v) for v in c]
        polys.append((name, c, box, radius))
    edges = [[] for _ in polys]
    for i, (l, c, A, ra) in enumerate(polys):
        for j, (k, d, B, rb) in enumerate(polys[:i]):
            a, b = zip(*(sub(u, v) for u, v in zip(A, B)))
            threshold = pad
            gap = math.dist(a, b) - ra - rb
            if gap >= 280.0 + 2 * threshold:
                continue
            pp = [c, a, b, d]
            cross = sum(inside(x, y, w) for x, y in zip(pp, pp[1:]) for w in (start, end)) % 2
            detail = (l, k, round(gap, 4), threshold)
            edges[i].append((j, cross, detail))
            edges[j].append((i, cross, detail))
    seen = {}

    def explore(i, code, way):
        if i in seen:
            if code != seen[i][0]:
                return (seen[i][1], way)
            return
        seen[i] = (code, way)
        for j, cross, q in edges[i]:
            r = explore(j, cross ^ code, way + [q])
            if r:
                return r

    for i in range(len(edges)):
        if i in seen:
            continue
        r = explore(i, 0, [])
        if r:
            x, y = r
            while x and y and x[0] == y[0]:
                x, y = x[1:], y[1:]
            return x + y[::-1]


def run(folder):
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    lib = rig()
    layouts = []
    rows = []
    blocked = []
    faults = []
    deep = 0
    for seed, n in ((514032, 24), (20261229, 360), (321296, 360), (6202419, 60)):
        for i, (g, z) in enumerate(dataset(seed, n)):
            critical = i in CHALLENGE.get(seed, ())
            if seed == 514032 and not critical:
                continue
            st = sp.stops(g.layout, z)
            key = dict(seed=seed, index=i, zone=z)
            cut = cuts(g, *st[:2])
            info = dict(
                **key, obstacles=g.layout["obstacles"], recheck=seed == 514032, expanded=critical
            )
            layouts.append(info)
            start = time.perf_counter_ns()
            try:
                route = preview(g.layout, z)
            except ValueError as exc:
                info.update(preview_ms=(time.perf_counter_ns() - start) * 1e-6, reason=str(exc))
                if cut:
                    blocked.append(dict(**key, edges=cut))
                else:
                    faults.append(dict(**key, error=str(exc)))
                continue
            assert not cut, (key, cut)
            cost = (time.perf_counter_ns() - start) * 1e-6
            info.update(preview_ms=cost, flyby=bool(route.flyby))
            info["wire_sha256"] = route_hashes(g, z, route.legs, route.flyby)
            modes = [("stop", route.legs)]
            if route.flyby:
                modes.append(("fly_window", (route.flyby,)))
            for mode, legs in modes:
                for leg in legs:
                    for part in leg.segments:
                        sp.certify(g, part.curve)
                full = critical and mode == "stop"
                if full:
                    deep += 1
                conditions = (
                    itertools.product(
                        (20, 30, 40, 50, 60, 65), (93, 94, 95, 96), (-35, 0, 35), (0.0, 2.46, 2.50)
                    )
                    if full
                    else CORNERS
                )
                for lag, eff, dr, angle in conditions:
                    params = dict(
                        **key, mode=mode, lag_ms=lag, eff_pct=eff, drift_mrad_s=dr, mount_deg=angle
                    )
                    try:
                        m, x, _ = replay(lib, g, z, legs, lag, eff, dr, angle)
                    except AssertionError as exc:
                        faults.append(dict(**params, error=str(exc)))
                        break
                    rows.append(
                        dict(
                            **params,
                            ms=round(cost, 5),
                            seconds=round(float(m[:, 0].sum()), 4),
                            min_gap_mm=float(m[:, 1].min()),
                            outside_zone_mm=float(x[:, 0].min()),
                            min_join_mps=float(x[:, 1].min()),
                            cbf_ticks=int(sum(m[:, 4])),
                            relaxed_ticks=int(sum(m[:, 5])),
                            xy_mm=float(m[:, 2].max()),
                            yaw_deg=float(m[:, 3].max()),
                            max_segments=max(len(l.segments) for l in legs),
                        )
                    )
            if (i + 1) % 60 == 0:
                print(seed, i + 1, "completed", len(rows), "errors", len(faults), flush=True)
    for name, value in (("layouts", layouts), ("blocked", blocked), ("faults", faults)):
        (folder / f"{name}.json").write_text(
            json.dumps(value, ensure_ascii=False, indent=2), encoding="utf-8"
        )
    save(folder, "stress.csv", rows)
    assert not faults, (len(faults), str(faults[:2])[:240])
    assert deep == sum(map(len, CHALLENGE.values()))
    costs = [item["preview_ms"] for item in layouts if not item["recheck"]]
    eligible = [item for item in layouts if not item["recheck"] and "reason" not in item]
    assert len(eligible) + len(blocked) == len(costs) == 780
    return dict(
        layouts=len(costs),
        feasible=len(eligible),
        independent_blocked=blocked,
        additional_seed=sum(i["seed"] == 6202419 for i in eligible),
        expanded=deep,
        conditions_per_expanded=216,
        circuits=sum(r["mode"] == "stop" for r in rows),
        fly_windows=sum(r["mode"] == "fly_window" for r in rows),
        certified_fly_layouts=sum(i["flyby"] for i in eligible),
        collisions=0,
        stops_in_rough=0,
        min_gap_mm=min(q["min_gap_mm"] for q in rows),
        outside_zone_mm=min(q["outside_zone_mm"] for q in rows),
        cbf_ticks=sum(q["cbf_ticks"] for q in rows),
        relaxed_ticks=sum(q["relaxed_ticks"] for q in rows),
        peak_xy_mm=max(q["xy_mm"] for q in rows),
        peak_yaw_deg=max(q["yaw_deg"] for q in rows),
        preview_median_ms=float(np.median(costs)),
        preview_p95_ms=float(np.percentile(costs, 95)),
        preview_all_max_ms=max(s["preview_ms"] for s in layouts),
        preview_max_ms=float(max(costs)),
        lt200ms=sum(t < 200.0 for t in costs),
        lt150ms=sum(t < 150.0 for t in costs),
    )
