"""Cross the seeded obstacle layouts with every nominal C-plant corner.

The first stop-and-scan route and, when available, the continuous fly-by
route both include the final return. No time spent in the grip events.
"""

import csv
import ctypes as C
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import gzip
import hashlib
from itertools import product
import json
import multiprocessing as mp
from pathlib import Path
import numpy as np
from motion32 import dataset, sp, FieldSDF, Transform
from extra32 import preview, cuts
from drive_replay import execute, encode, rig

SETS = ((358832, 60), (514032, 60), (20261229, 360), (321296, 360), (6202419, 60))
FACTORS = list(product((20, 30, 40, 50, 60, 65), (93, 94, 95, 96), (-35, 0, 35), (0.0, 2.46, 2.50)))
NAMES = "seed index zone mode lag_ms eff_pct drift_mrad_s mount_deg seconds gap_mm outside_mm join_mps cbf relaxed xy_mm yaw_deg".split()


@lru_cache(None)
def device():
    lib = rig()
    lib.replay_witness.argtypes = [C.c_void_p, C.c_int]
    lib.replay_witness.restype = None
    return lib


def layouts():
    for seed, n in SETS:
        for i, (g, z) in enumerate(dataset(seed, n)):
            yield seed, i, g.layout, z


def worker(job, scale=1.0, conditions=None):
    seed, i, layout, z = job
    g = FieldSDF(layout)
    origin = sp.stops(layout, z)
    key = (seed, i, z)
    lib = device()
    failures = []
    rows = []
    try:
        path = preview(layout, z, scale)
    except ValueError as exc:
        if cuts(g, *origin[:2]):
            return key, rows, failures, {}
        return key, rows, [dict(key=key, reason=str(exc))], {}
    modes = [("stop", path.legs)]
    if path.flyby:
        modes.append(("fly", (path.flyby, *path.legs[2:])))
    digests = {}
    for mode, legs in modes:
        for leg in legs:
            for part in leg.segments:
                sp.certify(g, part.curve)
        plans = {
            angle: (g, *encode(legs, Transform.at_start(origin[0], angle)))
            for angle in (0.0, 2.46, 2.50)
        }
        digests[mode] = hashlib.sha256(b"".join(v[1] for v in plans.values())).hexdigest()
        joins = np.array([len(l.segments) - 1 for l in legs])
        for lag, eff, dr, angle in FACTORS if conditions is None else conditions:
            rc, m, _ = execute(lib, plans[angle], lag, eff, dr)
            witness = np.zeros((len(legs), 5))
            lib.replay_witness(witness.ctypes.data, len(legs))
            case = (*key, mode, lag, eff, dr, angle)
            values = (
                round(float(m[:, 0].sum()), 5),
                float(m[:, 1].min()),
                float(witness[:, 0].min()),
                float(witness[:, 1].min()),
                int(m[:, 4].sum()),
                int(m[:, 5].sum()),
                float(m[:, 2].max()),
                float(m[:, 3].max()),
            )
            if (
                rc
                or not np.all(m[:, 7] == 4)
                or m[:, [8, 9, 13]].any()
                or not np.all(witness[:, 2] == joins)
                or not np.isfinite(values).all()
                or values[1] < 5.0 - 1.0e-8
                or values[2] < 8.0
                or values[3] <= 0.01
                or values[6] > 3.0
                or values[7] > 0.25
            ):
                failures.append(
                    dict(
                        key=case,
                        rc=rc,
                        values=values,
                        gap=m[:, 1].tolist(),
                        outside=witness[:, 0].tolist(),
                        joins=witness[:, 1].tolist(),
                        xy=m[:, 2].tolist(),
                        yaw=m[:, 3].tolist(),
                    )
                )
            rows.append((*case, *values))
    return key, rows, failures, digests


def run(folder, workers=4):
    import io

    folder = Path(folder)
    folder.mkdir(exist_ok=True, parents=True)
    records = []
    blocked = []
    faults = []
    stop = fly = 0
    count = 0
    lo = [float("inf")] * 8
    hi = [0.0] * 8
    ticks = relaxed = 0
    with (
        ProcessPoolExecutor(workers, mp_context=mp.get_context("spawn")) as pool,
        gzip.GzipFile(
            filename=str(folder / "circuits.csv.gz"), mode="wb", mtime=0, compresslevel=5
        ) as raw,
        io.TextIOWrapper(raw, encoding="ascii", newline="") as text,
    ):
        writer = csv.writer(text, lineterminator="\n")
        writer.writerow(NAMES)
        for k, rows, issues, digests in pool.map(worker, layouts()):
            before = len(faults)
            faults.extend(issues)
            if not rows and not issues:
                blocked.append(k[:2])
            records.append(
                dict(
                    seed=k[0],
                    index=k[1],
                    zone=k[2],
                    wire_sha256=digests,
                    count=len(rows),
                    errors=len(faults) - before,
                )
            )
            if issues:
                print("grid32 failure", k, len(issues), str(issues[0])[:230], flush=True)
            count += len(rows)
            stop += int("stop" in digests)
            fly += int("fly" in digests)
            writer.writerows(rows)
            for row in rows:
                ticks += row[12]
                relaxed += row[13]
                for col, v in enumerate(row[8:]):
                    lo[col] = min(lo[col], v)
                    hi[col] = max(hi[col], v)
            if len(records) % 50 == 0:
                print(
                    "grid32", len(records), "/900", count, "runs", len(faults), "errors", flush=True
                )
    for name, obj in (("coverage", records), ("failures", faults)):
        (folder / f"{name}.json").write_text(
            json.dumps(obj, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
        )
    assert not faults, (len(faults), faults[:1])
    assert len(records) == 900 and stop == 897 and len(blocked) == 3
    assert count == (stop + fly) * len(FACTORS)
    import rate_cases
    import aisle32
    import berth32

    return dict(
        regression=rate_cases.run(folder, workers),
        aisle=aisle32.run(folder, workers),
        berth=berth32.run(folder, workers),
        layouts=len(records),
        blocked=blocked,
        conditions=len(FACTORS),
        stop=stop,
        fly=fly,
        full_routes=count,
        collisions=0,
        failures=0,
        min_gap_mm=lo[1],
        outside_mm=lo[2],
        min_join_mps=lo[3],
        peak_xy_mm=hi[6],
        peak_yaw_deg=hi[7],
        min_seconds=lo[0],
        max_seconds=hi[0],
        cbf_ticks=ticks,
        relaxed_ticks=relaxed,
    )
