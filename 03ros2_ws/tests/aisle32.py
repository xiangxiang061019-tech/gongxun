"""Replay a mirrored doorway failure and its geometric neighbourhood.

Each trial starts at launch. Carry the C plant through every leg and
check both transits, including the approach, the exit and the dock. A
standalone replay initialized on the entry tangent can miss this fault.
"""

from __future__ import annotations

import csv
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import gzip
import io
import json
import math
import multiprocessing as mp
from pathlib import Path
from rate_cases import GRID, FIELDS
from layout_rates import FACTORS

PREVIOUS = Path(__file__).with_name("aisle_failure.json")
GAPS = (
    14.5,
    15.0,
    16.5,
    13.5,
    15.5,
    14.0,
    16.0,
    17.0,
    18.0,
    19.0,
    19.5,
    20.0,
    21.0,
    22.0,
    24.0,
    13.25,
    12.5,
)
POSITIONS = (1307, 1080, 1200, 1140, 1260, 1325, 1075)
SEED = 5142032  # family identifier, independent of the random layout generators
SAMPLE = (100, 96, 80, 65, 50)


def fixtures():
    failure = json.loads(PREVIOUS.read_bytes())
    assert failure["c_result"] and failure["sweep_bound_mm"] < 0
    assert failure["minimum_sample"][-1] < 0 and not failure["hardware"]
    i = 0
    for gap in GAPS:
        for kind in range(6):
            for x in POSITIONS:
                offset = (0, 0, 42, -21, 0, 0)[kind]
                width = (23, 46, 78, 100, 23, 46)[kind]
                height = (59, 46, 36, 64, 59, 46)[kind]
                shape = "circle" if kind in (1, 5) else "rect"
                y = 1200 - 140 - gap - height / 2
                template = failure["obstacles"][-1]
                upper = dict(
                    template,
                    shape=shape,
                    x_mm=float(x),
                    y_mm=float(y if kind != 5 else 2400 - y),
                    diameter_mm=float(height if shape == "circle" else 47),
                    width_mm=float(width),
                    height_mm=float(height),
                )
                lower = dict(
                    upper, id="ref1", label="ref1", x_mm=float(x + offset), y_mm=float(2400 - y)
                )
                if kind >= 4:
                    lower = failure["original_first_obstacle"]
                obstacles = [lower, failure["obstacles"][1], upper]
                if not i:
                    assert obstacles == failure["obstacles"]
                for zone in (2, 1):
                    yield i, zone, gap, kind, x, obstacles
                    i += 1


def manifest():
    for i, zone, gap, kind, x, obstacles in fixtures():
        for pct in range(100, 49, -1) if i == 0 else SAMPLE:
            yield i, zone, pct, gap, kind, x, obstacles


def edge(z, pct, gap, kind, x):
    # Both sides close to the first transit after a nonzero yaw. Include
    # every factor at full speed, even when the eight corner cases passed.
    return z == 2 and pct == 100 and kind < 4 and x in (1307, 1325) and 13.25 <= gap <= 18.0


def run_one(case):
    from grid32 import worker
    from r1_mission.field_layout import default_layout

    i, z, pct, gap, kind, x, obstacles = case
    layout = default_layout()
    layout["obstacles"] = obstacles
    conditions = GRID if not i or edge(z, pct, gap, kind, x) else FACTORS
    key, rows, issues, wire = worker((SEED, i, layout, z), pct / 100.0, conditions)
    assert not issues, (key, pct, issues[:1])
    assert list(wire) == ["stop", "fly"] and len(rows) == len(conditions) * 2, (key, pct)
    return dict(index=i, zone=z, percent=pct, gap=gap, family=kind, x=x, wire=wire), rows


def replay_fault():
    from r1_mission.field_layout import default_layout
    from grid32 import device, preview, FieldSDF, sp, encode, execute, Transform
    from motion32 import route_hashes
    import numpy as np

    previous = json.loads(PREVIOUS.read_bytes())
    layout = default_layout()
    layout["obstacles"] = previous["obstacles"]
    z = previous["zone"]
    g = FieldSDF(layout)
    origin = sp.stops(layout, z)
    plan = preview(layout, z, 1.0)
    angle = previous["mount_deg"]
    data = (g, *encode(plan.legs, Transform.at_start(origin[0], angle)))
    rc, m, trace = execute(
        device(),
        data,
        previous["lag_ms"],
        previous["eff_pct"],
        previous["drift_mrad_s"],
        want_trace=True,
    )
    assert rc == 0 and np.all(m[:, 7] == 4)
    xx = trace[trace[:, 0] == 2]
    worst = xx[xx[:, 10].argmin()]
    return dict(
        wire=route_hashes(g, z, plan.legs, plan.flyby),
        c_result=rc,
        minimum_sample=worst.tolist(),
        nearby_samples=xx[abs(xx[:, 1] - worst[1]) <= 50].tolist(),
        cells=[
            dict(
                length_m=s.length,
                gap_mm=s.clearance_mm,
                peak_mps=s.v_peak,
                left_cmm=int(s.d_left_cmm),
                right_cmm=int(s.d_right_cmm),
                margin_cmm=int(s.cbf_margin_cmm),
            )
            for s in plan.legs[2].segments
        ],
        cbf_ticks=int(m[2, 4]),
        relaxed_ticks=int(m[2, 5]),
        sweep_bound_mm=float(m[2, 1]),
    )


def review(folder):
    folder = Path(folder)
    path = folder / "aisle.csv.gz"
    info = folder / "aisle.json"
    detail = json.loads(info.read_bytes())
    failure = json.loads(PREVIOUS.read_bytes())
    after = detail["after"]
    assert after["c_result"] == 0 and after["sweep_bound_mm"] >= 8.0
    assert after["wire"] == detail["cases"][0]["wire"] and after["wire"] != failure["wire_sha256"]
    assert after["minimum_sample"][-1] >= after["sweep_bound_mm"] - 1.0e-5
    assert after["minimum_sample"] in after["nearby_samples"]
    assert 1 <= len(after["cells"]) <= 24 and all(
        s["gap_mm"] >= 8 and s["peak_mps"] > 0 for s in after["cells"]
    )
    count = exact = active = relaxed = n = 0
    lo = [math.inf] * 3
    hi = [0.0, 0.0]
    edge_min = narrow = math.inf
    edges = 0
    at_failure = None
    with gzip.open(path, "rt", encoding="ascii", newline="") as stream:
        table = csv.reader(stream)
        assert next(table) == FIELDS
        for n, (spec, rec) in enumerate(zip(manifest(), detail["cases"], strict=True), 1):
            i, z, pct, gap, kind, x, _ = spec
            assert (
                tuple(rec[k] for k in ("index", "zone", "percent", "gap", "family", "x"))
                == spec[:6]
            )
            assert list(rec["wire"]) == ["stop", "fly"]
            for mode, h in rec["wire"].items():
                assert len(bytes.fromhex(h)) == 32
                dense = edge(z, pct, gap, kind, x)
                for condition in GRID if not i or dense else FACTORS:
                    row = next(table)
                    assert len(row) == len(FIELDS) and list(map(int, row[:4])) == [pct, SEED, i, z]
                    assert row[4] == mode and tuple(map(float, row[5:9])) == condition
                    values = tuple(map(float, row[9:]))
                    seconds, margin, outside, join, cbf, lim, xy, yaw = values
                    assert all(map(math.isfinite, values)) and seconds > 0
                    assert margin >= 5.0 - 1.0e-8 and outside >= 8.0 and join > 0.01
                    assert 0 <= xy <= 3.0 and 0 <= yaw <= 0.25
                    assert cbf.is_integer() and lim.is_integer() and 0 <= lim <= cbf
                    if dense:
                        edges += 1
                        edge_min = min(edge_min, outside)
                    if i == 0:
                        exact += 1
                        narrow = min(narrow, outside)
                        if pct == 100 and mode == "stop" and condition == (65, 93, 35, 0.0):
                            at_failure = outside
                    count += 1
                    active += int(cbf)
                    relaxed += int(lim)
                    lo = list(map(min, lo, [margin, outside, join]))
                    hi = list(map(max, hi, [xy, yaw]))
        assert next(table, None) is None
    assert edges == 80 * 2 * 216
    assert n == 51 + 1427 * 5 and exact == 51 * 2 * 216
    assert count == exact + 1427 * 5 * 2 * 8 + 79 * 2 * (216 - 8)
    assert at_failure >= 8.0 and at_failure <= after["sweep_bound_mm"] + 1.0e-5
    return dict(
        previous_sha256=sha256(PREVIOUS.read_bytes()).hexdigest(),
        table_sha256=sha256(path.read_bytes()).hexdigest(),
        maps_sha256=sha256(info.read_bytes()).hexdigest(),
        variants=714,
        layout_zones=1428,
        rate_pairs=n,
        full_routes=count,
        original_layout_routes=exact,
        edge_routes=edges,
        edge_outside_mm=edge_min,
        original_layout_outside_mm=narrow,
        previous_rough_mm=failure["sweep_bound_mm"],
        corrected_rough_mm=after["sweep_bound_mm"],
        same_condition_outside_mm=at_failure,
        min_gap_mm=lo[0],
        outside_mm=lo[1],
        min_join_mps=lo[2],
        peak_xy_mm=hi[0],
        peak_yaw_deg=hi[1],
        cbf_ticks=active,
        relaxed_ticks=relaxed,
        failures=0,
        collisions=0,
    )


def run(folder, workers=4):
    folder = Path(folder)
    cases = []
    after = replay_fault()
    with (
        ProcessPoolExecutor(workers, mp_context=mp.get_context("spawn")) as pool,
        gzip.GzipFile(
            filename=str(folder / "aisle.csv.gz"), mode="wb", mtime=0, compresslevel=5
        ) as raw,
        io.TextIOWrapper(raw, encoding="ascii", newline="") as file,
    ):
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(FIELDS)
        for rec, rows in pool.map(run_one, manifest()):
            cases.append(rec)
            writer.writerows((rec["percent"], *r) for r in rows)
            if len(cases) % 300 == 0:
                print("aisle", len(cases), "/7186", flush=True)
    (folder / "aisle.json").write_text(
        json.dumps(dict(after=after, cases=cases), allow_nan=False) + "\n", "utf8"
    )
    return review(folder)
