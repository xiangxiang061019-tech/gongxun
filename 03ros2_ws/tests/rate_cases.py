"""Preserve original layout and speed counterexamples separately from the random trials.

Replay precisely those (seed, map, percentage) pairs using all 216 C plant
conditions. No comparison below is satisfied by refusing a feasible path.
"""

from __future__ import annotations

import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
from itertools import product
import json
import math
import multiprocessing as mp
from pathlib import Path
import sys
import gzip

ROOT = Path(__file__).resolve().parents[1]
FROZEN = Path(__file__).with_name("rate_failures.json")
INTERMEDIATE = FROZEN.with_name("intermediate_rates.json")
GRID = tuple(product((20, 30, 40, 50, 60, 65), (93, 94, 95, 96), (-35, 0, 35), (0.0, 2.46, 2.50)))
FIELDS = "percent seed index zone mode lag_ms eff_pct drift_mrad_s mount_deg seconds gap_mm outside_mm join_mps cbf relaxed xy_mm yaw_deg".split()


def manifest():
    previous = json.loads(FROZEN.read_bytes())
    assert previous["hardware"] is False
    assert previous["events"] == dict(heading=29, refused=10, clearance=2)
    intermediate = json.loads(INTERMEDIATE.read_bytes())
    assert intermediate["hardware"] is False
    assert intermediate["pairs"] == 1140 * 51 and intermediate["events"] == dict(heading=2)
    assert len(previous["cases"]) == 28 and len(intermediate["cases"]) == 1
    assert sum(len(c["events"]) for c in previous["cases"]) == 41
    assert len(intermediate["cases"][0]["events"]) == 2
    result = []
    for q in previous["cases"] + intermediate["cases"]:
        key = q["seed"], q["index"], q["zone"], q["percent"]
        assert key[2] == 1 + key[1] % 2
        for event in q["events"]:
            assert tuple(event["key"][:3]) == key[:3]
            if q["cause"] == "refused":
                assert event["reason"]
            elif q["cause"] == "heading":
                assert event["values"][-1] > 0.25
            else:
                assert q["cause"] == "clearance" and event["values"][2] < 8.0
        result.append(key)
    assert len(result) == len(set(result)) == 29 and len(set(k[:2] for k in result)) == 19
    assert result[-1] == (20261229, 26, 1, 53)
    return result


def requests():
    from motion32 import dataset

    orders = manifest()
    maps = {}
    for seed in sorted(set(k[0] for k in orders)):
        indices = {k[1] for k in orders if k[0] == seed}
        for i, (g, z) in enumerate(dataset(seed, 1 + max(indices))):
            if i in indices:
                maps[seed, i, z] = g.layout
    for s, i, z, p in orders:
        yield s, i, maps[s, i, z], z, p


def check_one(job):
    from grid32 import worker, NAMES, FACTORS

    s, i, layout, z, p = job
    assert tuple(FACTORS) == GRID and NAMES == FIELDS[1:]
    k, rows, issues, digests = worker((s, i, layout, z), p / 100.0)
    assert not issues, (k, p, len(issues), issues[:1])
    assert "stop" in digests and len(rows) == len(GRID) * len(digests)
    return dict(
        seed=s, index=i, zone=z, percent=p, wire=digests, obstacles=layout["obstacles"]
    ), rows


def review(folder):
    folder = Path(folder)
    path = folder / "replay.csv.gz"
    info = folder / "replay.json"
    cases = json.loads(info.read_bytes())
    keys = manifest()
    assert len(cases) == len(keys)
    count = fly = active = relaxed = 0
    low = [math.inf] * 3
    high = [0.0] * 2
    with gzip.open(path, "rt", encoding="ascii", newline="") as stream:
        table = csv.reader(stream)
        assert next(table) == FIELDS
        for (s, i, z, p), rec in zip(keys, cases):
            assert [rec[k] for k in ("seed", "index", "zone", "percent")] == [s, i, z, p]
            assert len(rec["obstacles"]) == 1 + i % 3 and list(rec["wire"]) in (
                ["stop"],
                ["stop", "fly"],
            )
            for mode, h in rec["wire"].items():
                assert len(bytes.fromhex(h)) == 32
                fly += int(mode == "fly")
                for condition in GRID:
                    row = next(table)
                    assert len(row) == len(FIELDS)
                    assert list(map(int, row[:4])) == [p, s, i, z] and row[4] == mode
                    assert tuple(map(float, row[5:9])) == condition
                    values = tuple(map(float, row[9:]))
                    seconds, gap, outside, join, cbf, lim, xy, yaw = values
                    assert all(map(math.isfinite, values)) and seconds > 0
                    assert (
                        gap >= 5.0 - 1.0e-8
                        and outside >= 8.0
                        and join > 0.01
                        and 0 <= xy <= 3.0
                        and 0 <= yaw <= 0.25
                    )
                    assert cbf.is_integer() and lim.is_integer() and cbf >= 0 and lim >= 0
                    low = list(map(min, low, [gap, outside, join]))
                    high = list(map(max, high, [xy, yaw]))
                    active += int(cbf)
                    relaxed += int(lim)
                    count += 1
        assert next(table, None) is None
    assert count == (len(keys) + fly) * len(GRID)
    return dict(
        fixture_sha256=sha256(FROZEN.read_bytes()).hexdigest(),
        intermediate_sha256=sha256(INTERMEDIATE.read_bytes()).hexdigest(),
        table_sha256=sha256(path.read_bytes()).hexdigest(),
        maps_sha256=sha256(info.read_bytes()).hexdigest(),
        layouts=len({key[:2] for key in keys}),
        pairs=len(keys),
        conditions=len(GRID),
        fly=fly,
        full_routes=count,
        collisions=0,
        failures=0,
        min_gap_mm=low[0],
        outside_mm=low[1],
        min_join_mps=low[2],
        peak_xy_mm=high[0],
        peak_yaw_deg=high[1],
        cbf_ticks=active,
        relaxed_ticks=relaxed,
    )


def run(folder, workers=4):
    import io

    records = []
    with (
        ProcessPoolExecutor(workers, mp_context=mp.get_context("spawn")) as pool,
        gzip.GzipFile(
            filename=str(folder / "replay.csv.gz"), mode="wb", mtime=0, compresslevel=5
        ) as raw,
        io.TextIOWrapper(raw, encoding="ascii", newline="") as file,
    ):
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(FIELDS)
        for record, rows in pool.map(check_one, requests()):
            writer.writerows((record["percent"], *r) for r in rows)
            records.append(record)
            if len(records) % 7 == 0:
                print("rate counterexamples", len(records), "/29", flush=True)
    (folder / "replay.json").write_text(
        json.dumps(records, indent=2, allow_nan=False) + "\n", "utf8"
    )
    return review(folder)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--output", type=Path)
    a = parser.parse_args()
    if not __debug__:
        parser.error("Enable assertions")
    if not a.output:
        folder = ROOT / "validation/grid32"
        assert review(folder) == json.loads((folder / "result.json").read_bytes())["regression"]
        print("PASS 29 corrected obstacle and speed counterexamples")
        return
    work = a.output.resolve()
    if work.is_relative_to(ROOT) or work.exists():
        parser.error("Use a new folder outside the package")
    sys.path.insert(0, str(ROOT / "deploy"))
    import qualify
    from native import compile_to

    work.mkdir(parents=True)
    qualify.paths(work)
    compile_to(work / "lib", ("field", "rig"))
    result = dict(
        source_sha256=qualify.source_hash(),
        harness_sha256=qualify.harness_hash(),
        hardware=False,
        regression=run(work, a.workers),
    )
    (work / "result.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", "utf8")
    print("PASS", result["regression"]["full_routes"], "closed loop replays")


if __name__ == "__main__":
    main()
