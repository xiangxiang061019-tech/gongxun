"""Forward-rendered fixed stations, independent motor/field contact ledger."""

from __future__ import annotations

import csv
import json
from concurrent.futures import ProcessPoolExecutor
import multiprocessing as mp
from statistics import median
from chain32 import archive_csv
from r1_mission.settings import Paths
from dataclasses import replace
from wrist_scene import WristScene
from contextlib import contextmanager
import math
from types import SimpleNamespace as NS
from unittest.mock import patch

import cv2
import numpy as np

from r1_base.protocol import Frame
from r1_mission import stations
from r1_mission.actuators import ready
from r1_mission.field_layout import template
from r1_mission.geometry import Pose
from r1_mission.match import Match, Workcell
from r1_mission.race_preflight import stationary
from r1_mission.settings import Settings
from live_match import Continuous, laboratory
import match_replay as m
import stack_geometry as lens
from stack_replay import cone


def base_pose(link):
    x, y, a = link.actual()
    return Pose(x * 0.001, y * 0.001, a)


def physical(link):
    pose = base_pose(link)
    _, x, r = link.data[9:12]
    t = math.radians(r - 180.0) + pose.yaw
    return np.array(
        [
            pose.x * 1000.0 + 35 * math.sin(pose.yaw) + (180 + x) * math.cos(t),
            pose.y * 1000.0 - 35 * math.cos(pose.yaw) + (180 + x) * math.sin(t),
        ]
    )


class IndexedField(WristScene):
    """Render the synthetic 60 Hz detections relative to the actual R pivot."""

    def __init__(self, w, batch):
        super().__init__(w, batch)
        base = base_pose(w.link)
        c = lens.body(np.asarray(template()["stations"]["turntable"]["center"]), base) + [0.0, 35.0]
        self.pose = replace(self.pose, pivot=-complex(*c))
        self.phase_correction = math.pi / 2 - base.yaw

    def angle(self, ts):
        return super().angle(ts) + self.phase_correction


def raw(w, batch):
    w.arm.grip("open")
    return IndexedField(w, batch)


class Tabletop:
    def __init__(self, w, folder=None):
        self.w = w
        self.link = w.link
        self.ring = self
        self.seq = 0
        self.mode = None
        self.folder = folder
        self.snapshots = set()
        self.ground = {
            k: np.asarray(template()["stations"][k]["rings"], float) for k in ("rough", "storage")
        }
        self.items = {"rough": {}, "storage": {}}
        self.contacts = []
        self.tray = {}
        self.held = None
        self.taken = []
        self.under = []
        self.place = []
        self.original = w.link.request
        w.link.request = self.request

    def request(self, name, payload, **k):
        if name == "SERVO_CMD":
            cmd = Frame(name, 0, payload).fields()
            if cmd["cmd"] == 1:
                self.touch(cmd["pos_or_closed"] == 1150)
        return self.original(name, payload, **k)

    def touch(self, closing):
        w = self.w
        stage = w.stage
        link = self.link
        slot, ring = -1, 0
        z, x, r = link.data[9:12]
        dist = contact = 0.0
        assert closing == (self.held is None)
        assert all(ready(link.state, k) for k in "zxr") and stationary(link.state)
        if abs(r - 198.0) < 0.31:
            site = "tray"
            tick = round(link.data[14])
            assert abs(z - 109.0) < 0.36 and abs(x - 20.0) < 0.36 and not link.data[15]
            slot = m.SLOTS.index(tick)
            if closing:
                self.held = self.tray.pop(slot)
            else:
                assert slot not in self.tray
                self.tray[slot] = self.held
        elif stage.startswith("RAW"):
            site = "raw"
            assert closing and abs(z - w.height) < 0.36
            n = math.floor((w.t - w.origin) / m.PERIOD)
            age = w.t - w.origin - n * m.PERIOD
            assert m.SPIN <= age < m.PERIOD - w.servo
            self.held = m.COLORS[n % 3]
            self.taken.append(self.held)
            dist = math.dist(physical(link), (2370.0, 1200.0))
            assert dist < 1.0, (dist, physical(link), stage, r, x)
        else:
            site = stage.split("_")[0].lower()
            centers = self.ground[site]
            q = physical(link)
            ring = int(np.argmin(np.linalg.norm(centers - q, axis=1))) + 1
            dist = math.dist(q, centers[ring - 1])
            assert dist < 4.0, (stage, ring, q, z, x, r, dist)
            books = self.items[site]
            if closing:
                assert site == "rough" and abs(z - 6.0) < 0.36
                self.held, u = books.pop(ring)
                contact = math.dist(q, u)
                assert contact < 3.0, (dist, contact)
            else:
                layer = stage == "STORAGE_2"
                assert abs(z - (66.0 if layer else 6.0)) < 0.36
                if layer:
                    color, u = books[ring]
                    assert color == self.held
                    contact = math.dist(q, u)
                    self.under.append(contact)
                else:
                    assert ring not in books
                books[ring] = (self.held, q)
                self.place.append(dist)
        self.contacts.append(
            (
                len(self.contacts) + 1,
                stage,
                w.t,
                site,
                int(closing),
                self.held,
                slot,
                ring,
                z,
                x,
                r,
                *link.actual(),
                *physical(link),
                dist,
                contact,
            )
        )
        if not closing:
            self.held = None

    def set_mode(self, mode):
        self.mode = mode

    def frame(self):
        stage = self.w.stage
        station = stage.split("_")[0].lower()
        assert self.mode == "work" and stationary(self.link.state)
        assert all(ready(self.link.state, k) for k in "zxr")
        z, x, r = self.link.data[9:12]
        assert abs(r - 90.0) < 0.31 and abs(x) < 0.36 and abs(z - lens.VIEW["z"]) < 0.36
        dz = z - lens.VIEW["z"]

        def project(pt):
            a = math.radians(r - 90.0)
            c, s = math.cos(a), math.sin(a)
            return (lens.body(pt, base_pose(self.link)) + [0.0, 35.0]) @ np.array(
                [[c, -s], [s, c]]
            ) + [0.0, x]

        frame = np.full((1080, 1920, 3), 206, np.uint8)
        radii = [v + t for v in (47.5, 39.0, 31.0, 23.0, 15.0) for t in (0.82, -0.82)]
        for pt in self.ground[station]:
            lens.draw(frame, project(pt), 0.0, (43, 42, 40), radii, dz=dz)
        for k, (color, pos) in self.items[station].items():
            bgr = tuple(map(float, lens.COLORS[lens.IDS.index(color)]))
            cone(
                frame, project(pos), bgr, dz, 60.0, self.seq + 7 * k + 31 * self.w.seed, glint=True
            )
        quality = (95, 96, 98, 97)[self.seq % 4]
        ok, bits = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, quality])
        assert ok
        label = stage + ("-tops" if self.items[station] else "-grid")
        if self.folder and label not in self.snapshots:
            (self.folder / (label + ".jpg")).write_bytes(bits.tobytes())
        self.snapshots.add(label)
        return cv2.imdecode(bits, cv2.IMREAD_COLOR)

    @contextmanager
    def latest(self, seq, timeout):
        assert seq == self.seq
        self.seq += 1
        self.link.advance((33, 33, 34)[seq % 3])
        frame = self.frame()
        yield NS(
            seq=self.seq, source="soe", bgr=frame, exposure_ns=self.link.monotonic_ns() - 3_000_000
        )


def run_one(code, seed, base, dock, folder=None):
    w = Continuous(code, seed, dock=dock)
    doc = {**base.doc, "turntable_grab_z": w.height, "turntable_view": w.cfg.doc["turntable_view"]}
    w.cfg = Settings(base.paths, arm=w.cfg.arm, doc=doc, race=w.cfg.race)
    w.station = Workcell.station.__get__(w)
    w.raw = raw.__get__(w)
    with laboratory(w, lag=20 + 10 * ((seed // 2) % 5), phase=seed % 10 + 1) as link:
        w.bind(link)
        table = w.main = Tabletop(w, folder)
        w.emit = lambda *args: None
        try:
            with patch.object(stations, "time", link):
                returned = Match(w, seed + 1, lambda msg: None).execute(w.route)
            assert returned == code and not table.tray and table.held is None
            assert len(table.contacts) == 48 and not table.items["rough"]
            assert len(table.items["storage"]) == 3
            w.recorder.finish(True, "ok")
            from r1_mission.recorder import summarize

            stats = summarize(w.log)
            table.metrics = link.data[:]
            return table, stats
        finally:
            if w.decoder:
                w.decoder_stop.set()
                w.qr.pulse.set()
                w.decoder.join(1)


def verify_contents(table, code):
    a, b, c, d = code.split("+")
    home = dict(zip(a, b))
    assert (
        "".join(map(str, table.taken)) == a + c and len(table.place) == 12 and len(table.under) == 3
    )
    expected = []
    for batch, (colors, rough) in enumerate(((a, b), (c, d)), 1):
        for stage, src, dst in (
            ("RAW_PICK", "raw", "tray"),
            ("ROUGH", "tray", "rough"),
            ("ROUGH", "rough", "tray"),
            ("STORAGE", "tray", "storage"),
        ):
            for slot, color in enumerate(colors):
                for closing, site in ((1, src), (0, dst)):
                    ring = (
                        int(rough[slot])
                        if site == "rough"
                        else int(home[color])
                        if site == "storage"
                        else 0
                    )
                    expected.append(
                        (
                            stage + "_" + str(batch),
                            site,
                            closing,
                            int(color),
                            slot if site == "tray" else -1,
                            ring,
                        )
                    )
    assert [(q[1], *q[3:8]) for q in table.contacts] == expected


def execute_case(job):
    i, code, path, folder = job
    cv2.setNumThreads(1)
    cfg = Settings(Paths(path))
    dock = m.default_layout()["docks"]["raw_x_mm"]
    assert dock == 2080.0 and m.stroke(dock) == 75.0
    table, report = run_one(code, i, cfg, dock, folder if i == 0 else None)
    verify_contents(table, code)
    w = table.w
    data = table.metrics
    assert len(table.snapshots) == 6 and table.seq >= 24
    assert data[16] == data[17] and data[16] * 10 <= data[27] < data[16] * 10 + 10
    assert not any(data[k] for k in (22, 23, 55, 60))
    assert (
        data[50] >= 5.0 - 1.0e-8
        and data[51] >= 8.0
        and 0 <= data[52] <= 5.0
        and data[53] >= w.cfg.r_safe_z
    )
    assert data[54] > 0 and w.link.tray_commands == 24 and w.link.starts == 7
    assert max(table.under) < 1.95 and max(table.place) < 1.95
    assert (
        max(q[0] for q in w.arrival_motion) < 0.001 and max(q[1] for q in w.arrival_motion) < 0.005
    )
    times = report["totals"]
    assert abs(times["total_s"] - w.t) < 1.0e-6 and w.t < 180.0
    stages = []
    fixes = []
    ops = []
    residual = []
    for stage in report["stages"]:
        key = stage["stage"]
        stages.append(
            (
                key,
                *(
                    stage[k + "_s"]
                    for k in ("drive", "axes", "grip", "wait", "overlap", "other", "total")
                ),
                stage["windows"],
                stage["onsets"],
            )
        )
        for v in stage.get("vision", ()):
            assert (
                v["frames"] == 4 and v["inliers"] >= 3 and v["span_px"] < 0.8 and v["std_px"] < 0.35
            )
            offsets = v.get("ring_offset_mm", [])
            source = v.get("reference")
            if source in ("before_drop", "paper"):
                assert len(offsets) == 3 and v["missing_k"] == 0
                measured = {
                    q[7]: q[-2]
                    for q in table.contacts
                    if q[1] == ("STORAGE_1" if source == "paper" else key)
                    and not q[4]
                    and q[7] in (1, 2, 3)
                }
                residual.extend(abs(o - measured[i]) for i, o in enumerate(offsets, 1))
            else:
                assert source == "registration" and not offsets
            fixes.append(
                (
                    key,
                    v.get("phase", "register"),
                    v["frames"],
                    v["inliers"],
                    v["span_px"],
                    v["std_px"],
                    v["rms_px"],
                    v["max_fit_px"],
                    int(v["occluded"]),
                    int(v.get("ground_prior", False)),
                    v["window_ms"],
                    source,
                    *(offsets or ("", "", "")),
                )
            )
        for v in stage.get("ops", ()):
            ops.append((key, v["dx_mm"], v["dy_mm"], v["dyaw_deg"]))
    assert len(fixes) == 6 and len(ops) == 4 and len(stages) == 8 and len(residual) == 9, (
        i,
        fixes,
        len(ops),
        len(stages),
        residual,
    )

    def series(site, k):
        return [r[k] for r in table.contacts if r[3] == site]

    row = dict(
        seed=i,
        code=code,
        zone=w.zone,
        lag_ms=20 + 10 * ((i // 2) % 5),
        phase_ms=i % 10 + 1,
        **times,
        order="".join(map(str, table.taken)),
        contacts=len(table.contacts),
        frames=table.seq,
        fixes=len(fixes),
        ops=len(ops),
        prior=fixes[-1][9],
        review_mm=max(residual),
        tray_landings=w.link.tray_commands,
        guard_ms=int(data[54]),
        tray_collision=int(data[55]),
        min_gap_mm=data[50],
        outside_mm=data[51],
        drive_x_mm=data[52],
        drive_z_mm=data[53],
        nav_updates=int(data[16]),
        ops_messages=int(data[17]),
        sweep_ms=int(data[27]),
        largest_x_mm=max(series("raw", 9)),
        nudges=w.link.nudges,
        pre_turns=len(w.link.preturns),
        raw_mm=max(series("raw", -2)),
        abs_mm=max(table.place),
        stack_mm=max(table.under),
        regrip_mm=max(series("rough", -1)),
        onsets=sum(s[-1] for s in stages),
    )
    return row, table.contacts, stages, fixes, ops, report if i == 0 else None


def run(folder, workers=4):
    import commission_checks as cc

    folder.mkdir(exist_ok=True, parents=True)
    _, calibration = cc.optical(folder / "calibration")
    cfg = calibration.cfg
    # Fresh optical calibration acquired by the same four independent
    # commissioning procedures as the two one-touch tools. Never use a
    # physical robot configuration file for this scene.
    assert abs(cfg.doc["hand_eye"]["L0_mm"] - 180.0) < 1.0
    tasks = m.codes(False)
    assert len(tasks) == 1296
    jobs = [(i, code, cfg.paths.root, folder) for i, code in enumerate(tasks)]
    rows = []
    with (
        ProcessPoolExecutor(workers, mp_context=mp.get_context("spawn")) as pool,
        (folder / "matches.csv").open("w", encoding="utf-8", newline="") as fp,
        archive_csv(
            folder / "contacts.csv.gz",
            "seed contact stage t_s site closing color slot ring z_mm x_mm r_deg "
            "body_x_mm body_y_mm heading_rad jaw_x_mm jaw_y_mm distance_mm relative_mm",
        ) as contacts,
        archive_csv(
            folder / "stages.csv.gz",
            "seed stage drive axes grip wait overlap other total windows onsets",
        ) as stages,
        archive_csv(
            folder / "vision.csv.gz",
            "seed stage phase frames inliers span_px std_px rms_px max_fit_px "
            "occluded prior window_ms reference k1_mm k2_mm k3_mm",
        ) as fixes,
        archive_csv(folder / "corrections.csv.gz", "seed stage dx_mm dy_mm dyaw_deg") as ops,
    ):
        for i, (row, points, legs, v, c, report) in enumerate(
            pool.map(execute_case, jobs, chunksize=1)
        ):
            assert i == row["seed"]
            if not rows:
                writer = csv.DictWriter(fp, fieldnames=row)
                writer.writeheader()
                (folder / "first_run.json").write_text(
                    json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf8"
                )
            writer.writerow(row)
            for log, records in ((contacts, points), (stages, legs), (fixes, v), (ops, c)):
                log.writerows((i, *record) for record in records)
            rows.append(row)
            if len(rows) % 54 == 0:
                fp.flush()
                print("world32", len(rows), "/1296", flush=True)

    def series(k):
        return [r[k] for r in rows]

    def total(k):
        return sum(series(k))

    def distribution(k):
        s = sorted(series(k))
        return dict(min=s[0], median=median(s), p95=s[1231], max=s[-1], mean=sum(s) / len(s))

    return dict(
        model="F429-V6.2 + OPS, default 2080, forward 1080p JPEG at fixed stations; "
        "synthetic 60 Hz wrist observations, synthetic decoded QR, ideal jaw mechanics",
        calibration_length_mm=cfg.doc["hand_eye"]["L0_mm"],
        dock=2080,
        gate=75,
        work_z=40,
        view_z=140,
        total=len(rows),
        strict_order=len(rows),
        contacts=total("contacts"),
        landings=total("tray_landings"),
        collisions=sum(r["min_gap_mm"] <= 0 for r in rows),
        tray_collision=total("tray_collision"),
        min_gap_mm=min(series("min_gap_mm")),
        outside_mm=min(series("outside_mm")),
        max_x_mm=max(series("drive_x_mm")),
        min_z_mm=min(series("drive_z_mm")),
        peak_raw_x_mm=max(series("largest_x_mm")),
        updates=total("nav_updates"),
        sweep_ms=total("sweep_ms"),
        frames=total("frames"),
        fixes=total("fixes"),
        corrections=total("ops"),
        ground_prior=total("prior"),
        review_samples=len(rows) * 9,
        review_error_mm=distribution("review_mm"),
        preturns=total("pre_turns"),
        nudges=total("nudges"),
        onsets=total("onsets"),
        times={
            k: distribution(k)
            for k in ("drive_s", "axes_s", "grip_s", "wait_s", "overlap_s", "other_s", "total_s")
        },
        error_on_worst_item={
            k: distribution(k) for k in ("raw_mm", "abs_mm", "stack_mm", "regrip_mm")
        },
        margin_s=180.0 - max(series("total_s")),
        le112=sum(t <= 112.0 for t in series("total_s")),
        le132=sum(t <= 132.0 for t in series("total_s")),
    )
