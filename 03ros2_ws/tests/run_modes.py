"""Pair full competitions across QR policies using only archived sources.

The simulation and its clock are those of tests/world32.py. The optional
stationary stop, a clear moving code, and a glare/recovery run are matched
on code, zone, wheel response and index phase *at first RAW arrival*.
A fourth column deliberately permutes phase assignments to expose
sensitivity to the original ordering of the task codes.
"""

from __future__ import annotations

import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from hashlib import sha256
import json
from itertools import permutations
import math
import multiprocessing as mp
import os
from pathlib import Path
from statistics import median, mean
import sys
from unittest.mock import patch


ROOT = Path(__file__).resolve().parents[1]
HERE = ROOT / "validation/comparison"
MODES = ("fly", "stop", "glare", "shuffle")
KEYS = "drive axes wait grip overlap other total".split()


def permutation(i):
    # For any fixed first batch, the 36 second batches still see every
    # phase. For each fixed second batch, the first batches now do too.
    a, b = divmod(i, 36)
    return 36 * (35 - a) + (b + a + 18) % 36


def codes():
    c = ["".join(p) for p in permutations("156")]
    r = ["".join(p) for p in permutations("123")]
    return {f"{i}+{j}+{k}+{l}" for i in c for j in r for k in c for l in r}


def one(job):
    import cv2
    from r1_mission.settings import Settings, Paths
    from r1_mission.spline import FLY
    import world32
    import fly32

    cv2.setNumThreads(1)
    i, code, key, path = job
    seed = permutation(i) if key == "shuffle" else i
    fallback = key == "glare"
    enabled = key != "stop"

    class PanelCompetition(world32.Continuous):
        def bind(self, link):
            self.cfg.flyby_qr = enabled
            self.mode = "late" if fallback else "early"
            super().bind(link)
            self.qr = fly32.ImageLane(self, self.mode, None)

    cfg = Settings(Paths(path))
    with (
        patch.object(world32, "Continuous", PanelCompetition),
        patch.object(fly32, "CODE", code),
    ):
        table, result = world32.run_one(code, seed, cfg, 2080)
    world32.verify_contents(table, code)
    w = table.w
    data = table.metrics
    link = w.link
    qr = w.qr
    assert (w.path[0] == FLY) == enabled
    assert qr.engine.code.latched and len([t for t, c in qr.published if c.latched]) == 1
    assert qr.published[-1][1].text == code
    assert 400.0 <= qr.approach <= 450.0
    assert (link.abort is not None) == fallback == bool(w.rescan)
    assert (qr.crossed is not None) == enabled
    assert (qr.stationary_retries > 0) == fallback
    brake = rest = 0
    if fallback:
        assert link.abort[0] == qr.crossed and link.stopped[2] < 0.003
        assert qr.published[-1][0] > link.braked[0]
        brake = link.stopped[0] - link.abort[0]
        rest = math.dist(w.route.points[1][:2], link.braked[1][:2])
        assert rest <= 55.0 and 0 < brake <= 240
    elif enabled:
        assert qr.published[-1][0] < qr.crossed
    assert link.starts == (7 if enabled and not fallback else 8) + link.nudges
    assert link.tray_commands == 24 and len(table.contacts) == 48
    assert len(table.snapshots) == 6 and table.seq >= 24
    assert data[16] == data[17] and data[16] * 10 <= data[27] < data[16] * 10 + 10
    assert not any(data[k] for k in (22, 23, 55, 60, 61))
    assert data[50] >= 5.0 - 1e-8 and data[51] >= 8.0 and data[54] > 0
    assert 0.0 <= data[52] <= 5.0 and data[53] >= w.cfg.r_safe_z
    assert max(table.under) < 1.95 and max(table.place) < 1.95
    assert all(v < 0.001 and a < 0.005 for v, a in w.arrival_motion)
    assert abs(result["totals"]["total_s"] - w.t) < 1e-6
    assert len(result["stages"]) == 8
    fixes = [q for s in result["stages"] for q in s.get("vision", ())]
    assert len(fixes) == 6 and all(
        q["frames"] == 4 and q["inliers"] >= 3 and q["span_px"] < 0.8 and q["std_px"] < 0.35
        for q in fixes
    )
    return dict(
        row=i,
        code=code,
        mode=key,
        seed=seed,
        zone=w.zone,
        lag_ms=20 + 10 * ((seed // 2) % 5),
        phase_ms=seed % 10 + 1,
        index_phase_s=round(w.phase, 9),
        starts=link.starts,
        jpeg=len(qr.votes),
        visible=qr.clear,
        stationary_retries=qr.stationary_retries,
        aborts=int(link.abort is not None),
        brake_ms=brake,
        rest_mm=round(rest, 6),
        nudges=link.nudges,
        wake_mm=round(qr.approach, 6),
        latch_ms=qr.published[-1][0] - w.start_ms,
        cross_ms=(qr.crossed - w.start_ms) if enabled else None,
        first_raw_s=round(w.origin - w.phase, 6),
        **result["totals"],
        onsets=sum(s["onsets"] for s in result["stages"]),
        order="".join(map(str, table.taken)),
        tray=link.tray_commands,
        contacts=len(table.contacts),
        images=table.seq,
        updates=int(data[16]),
        guard_ms=int(data[54]),
        tray_collision=int(data[55]),
        min_gap_mm=data[50],
        outside_mm=data[51],
        drive_x_mm=data[52],
        drive_z_mm=data[53],
        abs_mm=max(table.place),
        stack_mm=max(table.under),
    )


def distribution(values):
    seq = sorted(float(x) for x in values)
    return dict(
        min=min(seq),
        median=median(seq),
        mean=round(mean(seq), 9),
        p95=seq[math.ceil(0.95 * len(seq)) - 1],
        max=max(seq),
    )


def difference(deltas):
    d = list(deltas)
    return dict(
        **distribution(d),
        faster=sum(x < 0 for x in d),
        equal=d.count(0),
        slower=sum(x > 0 for x in d),
    )


def audit(folder, reference):
    with (folder / "paired.csv").open("r", encoding="utf-8", newline="") as fp:
        rows = list(csv.DictReader(fp))
    with (reference / "matches.csv").open("r", encoding="utf-8", newline="") as fp:
        reference_rows = list(csv.DictReader(fp))
    assert len(rows) == 1296 * len(MODES)
    assert len(reference_rows) == 1296 and {x["code"] for x in reference_rows} == codes()
    assert sorted(permutation(i) for i in range(1296)) == list(range(1296))
    result = {}
    groups = {}
    for key in MODES:
        group = groups[key] = [r for r in rows if r["mode"] == key]
        assert len(group) == 1296
        enabled, fallback = key != "stop", key == "glare"
        for i, (q, base) in enumerate(zip(group, reference_rows)):
            assert int(q["row"]) == int(base["seed"]) == i
            seed = permutation(i) if key == "shuffle" else i
            assert int(q["seed"]) == seed
            assert int(q["zone"]) == 1 + (seed // 36 + seed % 36) % 2
            assert int(q["lag_ms"]) == 20 + 10 * ((seed // 2) % 5)
            assert int(q["phase_ms"]) == seed % 10 + 1
            assert abs(float(q["index_phase_s"]) - (seed % 36 - 1) * 4.3 / 12) < 1e-8
            assert q["code"] == base["code"] and q["order"] == "".join(q["code"].split("+")[::2])
            assert int(q["aborts"]) == int(fallback)
            assert int(q["starts"]) == (8 if key in ("stop", "glare") else 7) + int(q["nudges"])
            assert 2 <= int(q["visible"]) <= int(q["jpeg"]) and 400 <= float(q["wake_mm"]) <= 450
            assert bool(q["cross_ms"]) == enabled
            assert (int(q["stationary_retries"]) > 0) == fallback
            if fallback:
                assert 0 < int(q["brake_ms"]) <= 240 and float(q["rest_mm"]) <= 55
                assert int(q["latch_ms"]) > int(q["cross_ms"]) + int(q["brake_ms"])
            else:
                assert int(q["brake_ms"]) == int(q["nudges"]) == float(q["rest_mm"]) == 0
                if enabled:
                    assert int(q["latch_ms"]) < int(q["cross_ms"])
            assert (
                0 < int(q["latch_ms"]) < float(q["first_raw_s"]) * 1000 < float(q["total_s"]) * 1000
            )
            assert int(q["tray"]) == 24 and int(q["contacts"]) == 48
            assert int(q["images"]) >= 24 and int(q["guard_ms"]) > 0 and int(q["updates"]) > 0
            assert not int(q["tray_collision"]) and float(q["min_gap_mm"]) >= 5.0 - 1e-8
            assert float(q["outside_mm"]) >= 8.0 and float(q["drive_z_mm"]) >= 75.0
            assert 0 <= float(q["drive_x_mm"]) <= 5.0
            assert max(float(q[k]) for k in ("stack_mm", "abs_mm")) < 1.95
            *parts, overlap, other, total = [float(q[k + "_s"]) for k in KEYS]
            assert (
                min(*parts, overlap, other) >= 0
                and abs(sum(parts) - overlap + other - total) <= 1e-6
            )

        def stat(col):
            return distribution(r[col] for r in group)

        def count(col):
            return sum(int(r[col]) for r in group)

        def condition(z):
            sub = [q for q in group if int(q["zone"]) == z]
            assert len(sub) == 648
            return dict(
                total_s=distribution(r["total_s"] for r in sub),
                drive_s=distribution(r["drive_s"] for r in sub),
                first_raw_s=distribution(r["first_raw_s"] for r in sub),
            )

        result[key] = dict(
            total=len(group),
            strict_order=len(group),
            zone1=condition(1),
            zone2=condition(2),
            times={k: stat(k + "_s") for k in KEYS},
            first_raw_s=stat("first_raw_s"),
            jpeg=count("jpeg"),
            visible=count("visible"),
            aborts=count("aborts"),
            nudges=count("nudges"),
            brake_ms=stat("brake_ms"),
            rest_mm=stat("rest_mm"),
            contacts=count("contacts"),
            landings=count("tray"),
            images=count("images"),
            updates=count("updates"),
            onsets=count("onsets"),
            tray_collision=count("tray_collision"),
            min_gap_mm=stat("min_gap_mm")["min"],
            outside_mm=stat("outside_mm")["min"],
            max_x_mm=stat("drive_x_mm")["max"],
            min_z_mm=stat("drive_z_mm")["min"],
            max_abs_mm=stat("abs_mm")["max"],
            max_stack_mm=stat("stack_mm")["max"],
            le112=sum(float(r["total_s"]) <= 112 for r in group),
            le132=sum(float(r["total_s"]) <= 132 for r in group),
        )
    for key in (*MODES[1:], "world32"):
        other = reference_rows if key == "world32" else groups[key]
        for col in ("total_s", "drive_s"):
            result[key + "_minus_fly_" + col] = difference(
                round(float(a[col]) - float(b[col]), 6) for a, b in zip(other, groups["fly"])
            )
    return result


def digest(file):
    return sha256(file.read_bytes()).hexdigest()


def summary(folder, ref):
    sys.path.insert(0, str(ROOT / "deploy"))
    import qualify

    return dict(
        source_sha256=qualify.source_hash(),
        harness_sha256=qualify.harness_hash(),
        script_sha256=digest(Path(__file__)),
        table_sha256=digest(folder / "paired.csv"),
        world_sha256=digest(ref / "matches.csv"),
        hardware=False,
        model="F429-V6.2 + 01OPS-V3.1 C, world32 with moving 640x360 JPEG QR, "
        "1080p JPEG at fixed stations and synthetic 60 Hz wrist observations",
        paired_on="task code, zone, wheel response and index phase at RAW1 arrival except shuffle",
        results=audit(folder, ref),
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--reference", type=Path, default=ROOT / "validation/world32")
    parser.add_argument("--workers", type=int, default=6)
    parser.add_argument("--jpeg-sdk", type=Path)
    parser.add_argument("--turbojpeg", type=Path)
    args = parser.parse_args()
    if not __debug__:
        parser.error("Assertions required")
    if args.output is None:
        file = HERE / "modes/result.json"
        if summary(file.parent, args.reference) != json.loads(file.read_bytes()):
            raise ValueError("QR comparison is inconsistent")
        print(
            "PASS 4 x 1296 QR competitions including matched stops, recovery and phase permutation"
        )
        return
    work = args.output.resolve()
    if work.is_relative_to(ROOT) or work.exists():
        parser.error("Provide a new working directory outside the package")
    sys.path.insert(0, str(ROOT / "deploy"))
    import qualify
    from native import compile_to

    if args.jpeg_sdk:
        os.environ["R1_TEST_JPEG_SDK"] = str(args.jpeg_sdk.resolve(strict=True))
    if args.turbojpeg:
        os.environ["R1_TEST_TURBOJPEG"] = str(args.turbojpeg.resolve(strict=True))
    work.mkdir(parents=True)
    qualify.paths(work)
    compile_to(work / "lib", ("field", "rig", "vision", "serial", "gate", "chain"))
    import commission_checks as cc
    import match_replay as m

    _, calibration = cc.optical(work / "calibration")
    assert abs(calibration.cfg.doc["hand_eye"]["L0_mm"] - 180.0) < 1
    tasks = m.codes(False)
    assert len(tasks) == 1296 and set(tasks) == codes()
    jobs = [
        (i, code, key, calibration.cfg.paths.root) for i, code in enumerate(tasks) for key in MODES
    ]
    with (
        ProcessPoolExecutor(args.workers, mp_context=mp.get_context("spawn")) as pool,
        (work / "paired.csv").open("x", encoding="utf8", newline="") as out,
    ):
        for n, row in enumerate(pool.map(one, jobs, chunksize=1), 1):
            if n == 1:
                writer = csv.DictWriter(out, fieldnames=row)
                writer.writeheader()
            writer.writerow(row)
            if n % 108 == 0:
                out.flush()
                print("QR", n, "/", len(jobs), flush=True)
    result = summary(work, args.reference)
    (work / "result.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", "utf8")
    print("PASS", len(jobs), "full competitions")
    for key in MODES:
        print(key, result["results"][key]["times"]["total"])


if __name__ == "__main__":
    main()
