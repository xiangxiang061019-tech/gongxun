"""Launch through a shallow channel or the opposite side of the obstruction.

Enumerate the complete grid including both zones. Do not retry with the
obstacle removed or choose a different seed. Replay the historical wire
only in the C simulator, never on a serial interface.
"""

from __future__ import annotations

import base64
import csv
import gzip
import io
import itertools
import json
import math
import multiprocessing as mp
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
from pathlib import Path
from layout_rates import FACTORS
from rate_cases import GRID, FIELDS

SEED = 429320
OLD = Path(__file__).with_name("berth_failure.json")
HARD = (1, 350, 338, 24, "rect")


def dense(key):
    # Both sides of the field. 350 mm offset, either shape, twelve
    # lower-edge heights and a 72 mm obstacle exercise short guards.
    return key[1] == 350 and key[3] == 72


def manifest():
    for index, key in enumerate(
        itertools.product(
            (1, 2), range(350, 626, 25), range(310, 355, 4), (24, 48, 72), ("rect", "circle")
        )
    ):
        for pct in (100, 77, 50):
            yield index, key, pct


def obstacle(key):
    z, u, v, d, shape = key
    return dict(
        id="ref1",
        label="ref1",
        shape=shape,
        enabled=True,
        x_mm=2400 - u if z == 1 else u,
        y_mm=v + d / 2,
        diameter_mm=d,
        width_mm=d,
        height_mm=d,
    )


def run_one(trial):
    from grid32 import worker
    from r1_mission.field_layout import default_layout

    index, key, pct = trial
    z = key[0]
    layout = default_layout()
    layout["obstacles"] = [obstacle(key)]
    conditions = GRID if key == HARD or dense(key) else FACTORS
    label, rows, issues, wire = worker((SEED, index, layout, z), pct / 100.0, conditions)
    assert not issues and wire and "stop" in wire, (label, key, pct, issues[:1])
    assert len(rows) == len(conditions) * len(wire), (label, key, pct)
    return dict(index=index, key=key, percent=pct, wire=wire), rows


def replay_fault():
    import numpy as np
    from grid32 import device, preview, FieldSDF, sp, encode, execute, Transform
    from r1_mission.field_layout import default_layout

    fixture = json.loads(OLD.read_bytes())
    layout = default_layout()
    layout["obstacles"] = [obstacle(HARD)]
    assert fixture["obstacles"] == layout["obstacles"] and fixture["zone"] == 1
    field = FieldSDF(layout)
    old = base64.b64decode(fixture["wire_b64"], validate=True)
    assert sha256(old).hexdigest() == fixture["wire_sha256"]
    lib = device()
    rc, m, _ = execute(lib, (field, old, np.asarray([len(old)], dtype=np.int32)), 65, 93, 35)
    assert rc == fixture["rc"] == 50 and m[0, 0] == fixture["elapsed_s"] == 35.02
    assert m[0, 7] == 6 and m[0, 8] == 2
    tf = Transform.at_start(sp.stops(layout, 1)[0], 0.0)
    corrections = []
    for pct in (100, 77, 50):
        leg = preview(layout, 1, pct / 100.0).legs[0]
        for s in leg.segments:
            sp.certify(field, s.curve)
        wire, sizes = encode([leg], tf)
        after, y, _ = execute(lib, (field, wire, sizes), 65, 93, 35)
        witness = np.zeros((1, 5))
        lib.replay_witness(witness.ctypes.data, 1)
        assert not after and y[0, 7] == 4 and witness[0, 2] == len(leg.segments) - 1
        corrections.append(
            dict(
                percent=pct,
                wire=sha256(wire).hexdigest(),
                plan_s=leg.seconds,
                elapsed_s=y[0, 0],
                outside_mm=witness[0, 0],
                min_join_mps=witness[0, 1],
                xy_mm=y[0, 2],
                yaw_deg=y[0, 3],
                cbf=int(y[0, 4]),
                relaxed=int(y[0, 5]),
                c_result=after,
            )
        )
    return dict(timeout=rc, elapsed_s=m[0, 0], replacements=corrections)


def seam_case(percent):
    """The very short upright exit can sag below rolling speed under plant lag."""
    import numpy as np
    from grid32 import device, preview, sp, encode, execute, Transform
    from motion32 import dataset

    case = json.loads(OLD.read_bytes())["exit"]
    seed, i, z = case["seed"], case["index"], case["zone"]
    assert (seed, i, z) == (0xAA825D0C, 119, 2)
    field, zone = list(dataset(seed, i + 1))[i]
    assert zone == z and field.layout["obstacles"] == case["obstacles"]
    lib = device()
    angle_set = (0.0, 2.46, 2.50)
    if percent:
        leg = preview(field.layout, z, percent / 100.0).legs[0]
        for s in leg.segments:
            sp.certify(field, s.curve)
        plans = {
            a: encode([leg], Transform.at_start(sp.stops(field.layout, z)[0], a))[0]
            for a in angle_set
        }
    else:
        plans = {
            a: base64.b64decode(case["wires"][str(a)]["data"], validate=True) for a in angle_set
        }
        assert all(
            sha256(blob).hexdigest() == case["wires"][str(a)]["sha256"] for a, blob in plans.items()
        )
    data = []
    for lag, eff, dr, angle in GRID:
        plan = plans[angle]
        rc, y, _ = execute(
            lib, (field, plan, np.asarray([len(plan)], dtype=np.int32)), lag, eff, dr
        )
        w = np.zeros((1, 5))
        lib.replay_witness(w.ctypes.data, 1)
        assert not rc and y[0, 7] == 4 and not y[0, [8, 9, 13]].any()
        if percent:
            assert w[0, 2] == len(leg.segments) - 1 and w[0, 1] > 0.01
        data.append(
            [
                *map(float, (y[0, 0], y[0, 1], w[0, 0], w[0, 1], y[0, 2], y[0, 3])),
                int(y[0, 4]),
                int(y[0, 5]),
            ]
        )
    return dict(percent=percent, digest=sha256(b"".join(plans.values())).hexdigest(), values=data)


def summarize_seam(rows):
    case = json.loads(OLD.read_bytes())["exit"]
    assert (case["seed"], case["index"], case["zone"]) == (0xAA825D0C, 119, 2)
    hashes = []
    for angle in (0.0, 2.46, 2.50):
        item = case["wires"][str(angle)]
        raw = base64.b64decode(item["data"], validate=True)
        assert sha256(raw).hexdigest() == item["sha256"]
        hashes.append(raw)
    old = sha256(b"".join(hashes)).hexdigest()
    a = []
    b = []
    cbf = relax = 0
    for p, r in zip((0, *range(100, 49, -1)), rows, strict=True):
        assert r["percent"] == p and len(bytes.fromhex(r["digest"])) == 32
        assert (r["digest"] == old) == (p == 0)
        for cond, v in zip(GRID, r["values"], strict=True):
            elapsed, gap, outside, join, xy, yaw, c, l = v
            assert (
                all(map(math.isfinite, v))
                and 0 < elapsed < 35
                and gap >= 5.0 - 1.0e-8
                and outside >= 8.0
            )
            assert 0 <= xy <= 3.0 and 0 <= yaw <= 0.25 and 0 <= l <= c
            if p:
                cbf += c
                relax += l
                assert join > 0.01
                b.append(join)
            else:
                a.append(join)
    assert len(b) == 51 * 216 and sum(x <= 0.01 for x in a) == case["count"] == 36
    assert math.isclose(min(a), case["minimum"], abs_tol=1.0e-6)
    return dict(
        previous_join_mps=min(a),
        previous_below_or_equal=case["count"],
        first_legs=len(b),
        minimum_mps=min(b),
        nominal_minimum_mps=min(b[:216]),
        cbf_ticks=cbf,
        relaxed_ticks=relax,
    )


def review(folder):
    folder = Path(folder)
    fixture = json.loads(OLD.read_bytes())
    assert fixture["obstacles"] == [obstacle(HARD)] and fixture["zone"] == 1
    assert (
        sha256(base64.b64decode(fixture["wire_b64"], validate=True)).hexdigest()
        == fixture["wire_sha256"]
    )
    assert (
        fixture["plan_s"] > 70 and fixture["peak_cell_s"] > 60 and fixture["min_join_mps"] < 0.010
    )
    report = json.loads((folder / "berth.json").read_bytes())
    fault = report["fault"]
    assert (
        fault["timeout"] == fixture["rc"] == 50
        and fault["elapsed_s"] == fixture["elapsed_s"] == 35.02
    )
    for pct, r in zip((100, 77, 50), fault["replacements"], strict=True):
        assert r["percent"] == pct and r["c_result"] == 0 and r["min_join_mps"] > 0.01
        assert r["outside_mm"] >= 8 and 0 <= r["xy_mm"] <= 3 and 0 <= r["yaw_deg"] <= 0.25
        assert 0 < r["elapsed_s"] < 18 and 0 < r["plan_s"] < 18 and r["cbf"] >= r["relaxed"] >= 0
        assert len(bytes.fromhex(r["wire"])) == 32 and r["wire"] != fixture["wire_sha256"]
    count = active = relaxed = exact = fly = pairs = near = 0
    near_gap = math.inf
    lo = [math.inf] * 3
    hi = [0.0, 0.0]
    with gzip.open(folder / "berth.csv.gz", "rt", encoding="ascii", newline="") as stream:
        table = csv.reader(stream)
        assert next(table) == FIELDS
        for trial, rec in zip(manifest(), report["cases"], strict=True):
            i, key, pct = trial
            assert (rec["index"], tuple(rec["key"]), rec["percent"]) == trial
            assert list(rec["wire"]) in (["stop"], ["stop", "fly"])
            pairs += 1
            for mode, h in rec["wire"].items():
                assert len(bytes.fromhex(h)) == 32
                for condition in GRID if key == HARD or dense(key) else FACTORS:
                    row = next(table)
                    assert len(row) == len(FIELDS) and list(map(int, row[:4])) == [
                        pct,
                        SEED,
                        i,
                        key[0],
                    ]
                    assert row[4] == mode and tuple(map(float, row[5:9])) == condition
                    values = tuple(map(float, row[9:]))
                    seconds, margin, outside, join, cbf, lim, xy, yaw = values
                    assert all(map(math.isfinite, values)) and seconds > 0
                    assert margin >= 5.0 - 1.0e-8 and outside >= 8.0 and join > 0.01
                    assert 0 <= xy <= 3.0 and 0 <= yaw <= 0.25
                    assert cbf.is_integer() and lim.is_integer() and 0 <= lim <= cbf
                    count += 1
                    if mode == "fly":
                        fly += 1
                    elif key == HARD:
                        exact += 1
                    elif dense(key):
                        near += 1
                        near_gap = min(near_gap, outside)
                    active += int(cbf)
                    relaxed += int(lim)
                    lo = list(map(min, lo, [margin, outside, join]))
                    hi = list(map(max, hi, [xy, yaw]))
        assert next(table, None) is None
    assert pairs == 1728 * 3 and exact == 3 * 216 and near == 48 * 3 * 216
    assert count == exact + near + 1679 * 3 * 8 + fly
    return dict(
        layouts=1728,
        rate_pairs=pairs,
        full_routes=count,
        fly_runs=fly,
        exact_runs=exact,
        dense_runs=near,
        dense_gap_mm=near_gap,
        exit=summarize_seam(report["exit"]),
        previous_plan_s=fixture["plan_s"],
        corrected_s=fault["replacements"][0]["elapsed_s"],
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
    fault = replay_fault()
    with (
        ProcessPoolExecutor(workers, mp_context=mp.get_context("spawn")) as pool,
        gzip.GzipFile(
            filename=str(folder / "berth.csv.gz"), mode="wb", mtime=0, compresslevel=5
        ) as raw,
        io.TextIOWrapper(raw, encoding="ascii", newline="") as file,
    ):
        exits = list(pool.map(seam_case, (0, *range(100, 49, -1))))
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(FIELDS)
        for rec, rows in pool.map(run_one, manifest(), chunksize=3):
            cases.append(rec)
            writer.writerows((rec["percent"], *r) for r in rows)
            if len(cases) % 432 == 0:
                print("berth", len(cases), "/5184", flush=True)
    (folder / "berth.json").write_text(
        json.dumps(dict(fault=fault, cases=cases, exit=exits), allow_nan=False) + "\n", "utf8"
    )
    return review(folder)
