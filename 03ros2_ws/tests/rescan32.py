"""Verify glare, brake and recovery on every feasible combined route.

Re-use the default moving JPEG experiment under the actual obstacle model.
Store the original full-circuit wire digest, the restarted leg and exposure
ledger. review() works without a compiler or third-party imports.
"""

from __future__ import annotations

import gzip
import json
import math
import multiprocessing as mp
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
from pathlib import Path
import layout_rates

CASES = ((65, 10, 0), (60, 10, 80), (20, 1, 0))


def one(job):
    from extra32 import cuts
    from fly32 import probe
    from grid32 import preview, FieldSDF, sp, encode, Transform

    seed, index, layout, z, _ = job
    g = FieldSDF(layout)
    origin = sp.stops(layout, z)
    entry = dict(seed=seed, index=index, zone=z, wire={}, trials=[])
    try:
        route = preview(layout, z, 1.0)
    except ValueError:
        if not cuts(g, *origin[:2]):
            raise
        return entry

    def digest(legs):
        payload = b"".join(
            encode(legs, Transform.at_start(origin[0], a))[0] for a in (0.0, 2.46, 2.50)
        )
        return sha256(payload).hexdigest()

    entry["wire"]["stop"] = digest(route.legs)
    if route.flyby:
        entry["wire"]["fly"] = digest([route.flyby, *route.legs[2:]])
        for lag, phase, blank in CASES:
            ledger = []
            row = probe(z, lag, phase, "late", blank, route=route, ledger=ledger)
            entry["trials"].append([row, *ledger])
    return entry


def check_exposures(row, images):
    # seq, exposure_ns, retry, clear, x_mm, y_mm, yaw_rad, closed, latch.
    assert len(images) == row["clear"] + row["obscured"] >= 3
    assert sum(image[3] for image in images) == row["clear"] >= 2
    assert sum(image[8] for image in images) == sum(image[7] for image in images) == 1
    assert images[-1][8] == 1 and images[-1][1] == row["latched_ns"]
    assert images[-1][1] > images[-2][1]
    assert all(f[2] == f[3] == 1 and not f[7] for f in images[-2:])
    assert images[0][2] == 0 and images[0][1] > 0
    for i, x in enumerate(images):
        assert len(x) == 9 and x[0] == i + 1 and all(map(math.isfinite, x))
        assert set([x[2], x[3], x[7], x[8]]) <= {0, 1}
        if i:
            prev = images[i - 1]
            assert x[1] > prev[1] or (x[1] == prev[1] and x[7])
            assert x[2] - prev[2] == prev[7]
    assert all(x[2] or not x[8] for x in images)


def review(folder, *, compare=None):
    total = blocked = stop = fly = images = recovered = adjusted = 0
    blanked = 0
    times = []
    positions = []
    gaps = []
    outside = []
    errors = []
    brakes = []
    with gzip.open(Path(folder) / "recovery.jsonl.gz", "rt", encoding="ascii") as fp:
        for expected, line in zip(layout_rates.manifest(), fp, strict=True):
            seed, index, z, _ = expected
            rec = json.loads(line)
            assert tuple(rec[k] for k in ("seed", "index", "zone")) == (seed, index, z)
            total += 1
            if compare is not None:
                assert rec["wire"] == compare[seed, index, z]
            assert list(rec["wire"]) in ([], ["stop"], ["stop", "fly"])
            for h in rec["wire"].values():
                assert len(bytes.fromhex(h)) == 32
            if not rec["wire"]:
                blocked += 1
            else:
                stop += 1
            if "fly" not in rec["wire"]:
                assert rec["trials"] == []
                continue
            fly += 1
            for (lag, phase, blank), (row, exposures) in zip(CASES, rec["trials"], strict=True):
                assert tuple(
                    row[k] for k in ("zone", "lag_ms", "phase_ms", "blank_ms", "mode")
                ) == (z, lag, phase, blank, "late")
                check_exposures(row, exposures)
                assert 400 <= row["wake_mm"] <= 450 and row["lead_ms"] > 700
                assert row["retry"] > 0 and row["starts"] == 2 and row["continued"] == 1
                assert 100 <= row["stop_ms"] <= 240 and row["view"] == "outside"
                assert len(bytes.fromhex(row["resumed_wire"])) == 32
                stop_xy = (row["stopped_x_mm"], row["stopped_y_mm"])
                d = math.dist(stop_xy, (row["abort_x_mm"], row["abort_y_mm"]))
                e = math.dist(stop_xy, (row["qr_x_mm"], row["qr_y_mm"]))
                assert d > 0 and math.isclose(d, row["brake_displacement_mm"], abs_tol=1e-8)
                assert math.isclose(e, row["initial_error_mm"], abs_tol=1e-8)
                assert row["nudges"] == int(e > 55) and 0 <= row["after_nudge_mm"] <= 55
                assert (
                    0 <= row["raw_error_mm"] < 4
                    and row["min_gap_mm"] >= 5.0 - 1e-8
                    and row["outside_mm"] >= 8.0
                )
                assert 0 <= row["max_x_mm"] <= 5.0 and row["min_z_mm"] >= 75
                times.append(row["stop_ms"])
                brakes.append(d)
                positions.append(e)
                gaps.append(row["min_gap_mm"])
                outside.append(row["outside_mm"])
                errors.append(row["raw_error_mm"])
                images += len(exposures)
                recovered += 1
                adjusted += row["nudges"]
                blanked += bool(blank)
    assert total == 1140 and blocked == 3 and stop == 1137 and fly == blanked > 0
    assert recovered == 3 * fly and 0 < adjusted <= recovered
    return dict(
        layouts=total,
        blocked=blocked,
        stop_only=stop - fly,
        fly=fly,
        late=recovered,
        images=images,
        delayed=blanked,
        adjusted=adjusted,
        stop_ms=[min(times), max(times)],
        displacement_mm=[min(brakes), max(brakes)],
        peak_error_mm=max(positions),
        max_raw_mm=max(errors),
        min_gap_mm=min(gaps),
        outside_mm=min(outside),
    )


def run(folder, workers=4):
    path = Path(folder) / "recovery.jsonl.gz"
    with (
        ProcessPoolExecutor(workers, mp_context=mp.get_context("spawn")) as pool,
        gzip.GzipFile(filename=str(path), mode="wb", mtime=0, compresslevel=5) as raw,
    ):
        for i, row in enumerate(pool.map(one, layout_rates.maps(), chunksize=2), 1):
            raw.write((json.dumps(row, allow_nan=False) + "\n").encode("ascii"))
            if i % 120 == 0 or i == 1140:
                print("glare", i, "/1140", flush=True)
    return review(folder)
