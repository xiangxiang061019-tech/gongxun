"""Run every assignment of two colour and two ring permutations once."""

from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor
from contextlib import contextmanager
import csv
import gzip
import io
import json
import multiprocessing as mp
from statistics import median

import match_replay as m
import contact_budget
from live_match import replay
from r1_mission.spline import STAGES


def worker(case):
    i, code, dock = case
    row, report, w, marks = replay(code, i, detail=True, dock=dock)
    data = w.link.data
    row.update(
        corrections=int(data[62]),
        fe=int(data[61]),
        ack_failures=int(data[23]),
        disables=int(data[22]),
        tx_drops=int(data[60]),
        cmds=len(w.link.requests),
    )
    assert tuple(s["stage"] for s in report["stages"]) == STAGES
    assert row["picks"] == "".join(code.split("+")[::2])
    assert not row["aborts"] and not row["nudges"] and row["fly"] and row["starts"] == 7
    assert row["tray_landings"] == 24 and row["contacts"] == 48
    assert row["preturns"] == 12 and row["lead_z_mm"] >= 9.95 and row["lead_r_deg"] > 17.9
    assert row["elapsed"] < 180.0 and row["ticks"] == row["ops"] and row["guard_ms"] > 0
    assert row["min_gap"] >= 5.0 - 1e-8 and row["outside_zone"] >= 8.0
    assert row["x_max"] <= 5.0 and row["z_min"] >= 75.0 and not row["tray_collision"]
    assert (
        abs(
            sum(row[k] for k in ("drive", "axes", "grip", "wait", "other"))
            - row["overlap"]
            - row["elapsed"]
        )
        < 2e-6
    )
    # Counterfactuals are reported independently, never credited to elapsed.
    # Preserve all observed concurrency. Treat every wait and all overhead
    # as free, and then replace the travel time by 24 s (the stated ideal).
    # If wait intervals overlap other operations this double counts savings.
    row["no_wait_s"] = round(row["elapsed"] - row["wait"] - row["other"], 6)
    row["no_wait_drive24_s"] = round(row["no_wait_s"] - row["drive"] + 24.0, 6)
    stages = [
        (
            s["stage"],
            *(s[k + "_s"] for k in ("drive", "axes", "grip", "wait", "overlap", "other", "total")),
            s["windows"],
            s["onsets"],
            s["table_counts"]["arrival_motion"],
        )
        for s in report["stages"]
    ]
    return row, marks, stages, report, contact_budget.extract(w, marks)


@contextmanager
def archive_csv(path, columns):
    with (
        path.open("wb") as file,
        gzip.GzipFile(filename="", fileobj=file, mode="wb", mtime=0) as zipped,
    ):
        with io.TextIOWrapper(zipped, encoding="utf-8", newline="") as out:
            wr = csv.writer(out)
            wr.writerow(columns.split())
            yield wr


def run(folder, workers=4, *, production_dock=False):
    dock = m.default_layout()["docks"]["raw_x_mm"] if production_dock else m.REFERENCE_DOCK
    assert (dock, m.stroke(dock)) == ((2080.0, 75.0) if production_dock else (2135.0, 20.0))
    tag = "default32" if production_dock else "chain32"
    tasks = m.codes(False)
    assert len(set(tasks)) == len(tasks) == 1296
    rows = []
    samples = {}
    timelines = []
    visits = []
    # Spawn gives the dual-controller library a private image lifetime even
    # after unrelated camera/ROS tests have created background threads.
    with (
        ProcessPoolExecutor(workers, mp_context=mp.get_context("spawn")) as pool,
        (folder / "matches.csv").open("w", encoding="utf-8", newline="") as file,
        archive_csv(
            folder / "contacts.csv.gz", "seed contact t_s site color slot ring z_mm x_mm r_deg"
        ) as contacts,
        archive_csv(folder / "approaches.csv.gz", "seed " + contact_budget.COLUMNS) as approaches,
        archive_csv(
            folder / "stages.csv.gz",
            "seed stage drive axes grip wait overlap other total windows onsets recent_index",
        ) as stages,
    ):
        for i, (row, marks, timing, report, steps) in enumerate(
            pool.map(worker, ((j, c, dock) for j, c in enumerate(tasks)), chunksize=2)
        ):
            assert i == row["seed"] and row["code"] == tasks[i]
            if not rows:
                writer = csv.DictWriter(file, fieldnames=row)
                writer.writeheader()
            if not rows or row["elapsed"] < samples["fastest"][0]["elapsed"]:
                samples["fastest"] = row, report
            if not rows or row["elapsed"] > samples["slowest"][0]["elapsed"]:
                samples["slowest"] = row, report
            writer.writerow(row)
            contacts.writerows((i, *x) for x in marks)
            stages.writerows((i, *x) for x in timing)
            approaches.writerows((i, *x) for x in steps)
            visits.append(timing)
            timelines.append((row["code"], row["drive"], marks, steps))
            rows.append(row)
            if len(rows) % 108 == 0:
                file.flush()
                print(tag, len(rows), "/1296", flush=True)
    assert len(rows) == 1296
    (folder / "extremes.json").write_text(
        json.dumps(samples, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )

    def ticks(k):
        return sum(r[k] for r in rows)

    def series(k):
        return [r[k] for r in rows]

    def distribution(k):
        q = sorted(series(k))
        return {
            key: round(value, 6)
            for key, value in dict(
                min=q[0], median=median(q), p95=q[1231], max=q[-1], mean=sum(q) / len(q)
            ).items()
        }

    measures = {
        k: distribution(k) for k in ("elapsed", "drive", "axes", "wait", "grip", "overlap", "other")
    }
    return dict(
        model="F429-V6.2 + OPS 100 Hz, 1 ms sweep, 10 us UART3, synthetic 60 Hz cap measurements",
        reference=dict(
            work_z=40.0,
            gate=75.0,
            tray_r=198.0,
            dock=dock,
            servo_ms=120,
            phase_count=36,
            period_s=m.PERIOD,
            spin_s=m.SPIN,
            lag_ms=sorted(set(series("lag_ms"))),
        ),
        total=len(rows),
        strict_order=len(rows),
        visits=len(rows) * 8,
        contacts=ticks("contacts"),
        preturns=ticks("preturns"),
        min_preturn_z_mm=min(series("lead_z_mm")),
        min_preturn_r_deg=min(series("lead_r_deg")),
        landings=ticks("tray_landings"),
        tray_collision=ticks("tray_collision"),
        collisions=sum(r["min_gap"] <= 0 for r in rows),
        min_gap_mm=min(series("min_gap")),
        outside_mm=min(series("outside_zone")),
        max_x_mm=max(series("x_max")),
        max_release_mps=max(series("release_mps")),
        max_release_rads=max(series("release_rads")),
        min_z_mm=min(series("z_min")),
        max_dock_mm=max(series("dock_error")),
        max_bus_reserved_us=max(series("bus3_peak_us")),
        drive_ticks=ticks("ticks"),
        poses=ticks("ops"),
        correction_groups=ticks("corrections"),
        windows=ticks("windows"),
        onsets=ticks("onsets"),
        recent_index=ticks("recent_index"),
        arm_fe=ticks("fe"),
        tx_drops=ticks("tx_drops"),
        ack_failures=ticks("ack_failures"),
        z_disables=ticks("disables"),
        tray_guard_ms=ticks("guard_ms"),
        sweep_ms=ticks("sweep_ms"),
        cbf_relaxed=ticks("cbf_relaxed"),
        zone1=series("zone").count(1),
        zone2=series("zone").count(2),
        timing=measures,
        contact_budget=contact_budget.summarize(folder, timelines, visits),
        optimistic={k: distribution(k) for k in ("no_wait_s", "no_wait_drive24_s")},
        le112=sum(v <= 112.0 for v in series("elapsed")),
        le132=sum(v <= 132.0 for v in series("elapsed")),
        margin_s=round(180.0 - max(series("elapsed")), 6),
    )
