"""Discrete-event fixture. Match, the parser, actuator packet generation, feedback
gates and C arm trajectories run unmodified. No video, motor or field time claims.
"""

from __future__ import annotations
import csv
import ctypes as C
from functools import lru_cache
from itertools import permutations, product
import math
from pathlib import Path
import threading
from types import SimpleNamespace as NS
import numpy as np

from r1_base.link import bits
from r1_base.protocol import Frame, pack
from r1_mission.actuators import Arm, POS
from r1_mission.match import Match
from r1_mission.settings import Settings
from r1_mission.field_layout import default_layout, template
from r1_mission.field_sdf import FieldSDF
from r1_mission.spline import stops
from r1_mission.toppra import plan
from r1_mission.transform import Transform
from r1_vision.task_code import parse_task_code
from drive_replay import encode, rig, execute

PERIOD, SPIN = 4.30, 0.55
Z, X, R = 134.0, 0.0, 90.0
SLOTS = (682, 2048, 3413)
COLORS = (1, 5, 6)
HEIGHTS = (40.0, 89.98)


REFERENCE_DOCK = 2135


def stroke(dock):
    """Level grab at the near pocket. R axis is 35 mm in front of the chassis center."""
    table = template()["stations"]["turntable"]
    near = table["center"][0] - table["pitch_diameter_mm"] / 2
    return near - (dock + 35.0) - 180.0


def config(raw_z, *, tray_r=198.0, gate=100.0, dock=REFERENCE_DOCK):
    ref = dict(z=Z, x=X, r=R)
    return Settings(
        arm=dict(
            arm_limits={
                "0": dict(max_limit=144.7, speed_mm_s=600),
                "1": dict(speed_mm_s=360),
                "2": dict(rotate_min_z_mm=gate, speed_mm_s=520, accel_mm_s2=1200),
            },
            gripper=dict(closed_raw=1150, center_raw=1610, open_raw=2070, speed=2700),
        ),
        doc=dict(
            travel=ref,
            qr_view=ref,
            turntable_view=dict(ref, x=stroke(dock)),
            place_view=ref,
            turntable_grab_z=raw_z,
            ground_layer1_z=6.0,
            ground_layer2_z=66.0,
            tray_work_z=109.0,
            tray_turntable=dict(
                captured_mask=7,
                speed=3500,
                load_pose=dict(saved=True, x=20.0, r=tray_r, work_z=109.0),
                slot_positions={str(i): p for i, p in enumerate(SLOTS)},
            ),
        ),
        race={},
    )


@lru_cache(None)
def floor(zone, dock=REFERENCE_DOCK):
    d = default_layout()
    # At the reference dock, the near pocket and middle ring are each 200 mm from R.
    d["docks"]["raw_x_mm"] = dock
    field = FieldSDF(d)
    legs = plan(field, zone, 1.0)
    pts = tuple(stops(d, zone))
    tf = Transform.at_start(pts[0], 2.46)
    wire, sizes = encode(legs, tf)
    return NS(legs=legs, points=pts), (field, wire, sizes)


@lru_cache(None)
def travel(zone, lag, eff, drift, dock=REFERENCE_DOCK):
    route, link = floor(zone, dock)
    rc, rows, _ = execute(rig(), link, lag, eff, drift)
    assert rc == 0, (rc, zone, lag, eff, drift)
    return {leg.stage: float(row[0]) for leg, row in zip(route.legs, rows)}


@lru_cache(None)
def device():
    f = rig().motor_replay
    f.argtypes = [C.c_char_p] + [C.c_int] * 7 + [C.c_void_p]
    f.restype = C.c_int
    return f


@lru_cache(maxsize=8192)
def motor_event(data, z, x, r, held, gate, phase, tray_ms=0):
    info = (C.c_int * 31)()
    rc = device()(data, z, x, r, int(held), gate, phase, tray_ms, info)
    assert not rc, (rc, (z, x, r), Frame("ARM_CMD", 1, data).fields(), list(info))
    return tuple(info)


@lru_cache(None)
def retract_event(data, z, x, r, gate, phase, gap):
    func = rig().fold_replay
    func.argtypes = [C.c_char_p] + [C.c_int] * 6 + [C.c_void_p]
    func.restype = C.c_int
    info = (C.c_int * 24)()
    rc = func(data, z, x, r, gate, phase, gap, info)
    assert rc == 0 and info[13], (rc, list(info))
    return tuple(info)


def handoff_test(folder):
    """Check the entire time interval after the handoff. A position alone
    may match several frames before the motor's final hold acknowledgment."""
    from r1_mission.actuators import command

    study = rig().observe_handoff
    study.argtypes = [C.c_int]
    study.restype = None
    rows = []
    marked = 0
    motor_event.cache_clear()
    retract_event.cache_clear()
    study(1)
    try:
        for gate in (75.0, 85.0, 100.0):
            cfg = config(40.0, gate=gate)
            target = vars(cfg.travel)
            packets = b"".join(command(cfg, target, axis=k) for k in "zxr")
            for z, x, r in [
                (z, x, r) for z in (6, 66) for x, r in ((70, 53.13), (20, 90), (70, 126.87))
            ] + [(109, 20, 198)]:
                for phase in range(20):
                    for gap in range(2, 10) if z == 109 else (4,):
                        if z == 109:
                            d = retract_event(
                                packets, 10900, 2000, 19800, round(gate * 100), phase, gap
                            )
                        else:
                            d = motor_event(
                                command(cfg, target),
                                100 * z,
                                100 * x,
                                round(100 * r),
                                False,
                                round(gate * 100),
                                phase,
                            )
                        assert d[21] > 0 and d[21] <= d[0]
                        release = d[13] or d[0]
                        assert d[23] < release and release <= d[0]
                        marked += bool(d[22])
                        rows.append((gate, z, x, r, phase, gap, d[0], release, d[21], d[22], d[23]))
    finally:
        study(0)
        motor_event.cache_clear()
        retract_event.cache_clear()
    with (Path(folder) / "handoff.csv").open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(
            (
                "gate_mm",
                "z_mm",
                "x_mm",
                "r_deg",
                "phase_ms",
                "ack_ms",
                "done_ms",
                "release_ms",
                "x4_ms",
                "lost_from_ms",
                "lost_to_ms",
            )
        )
        w.writerows(rows)
    # V6.2 keeps a verified HOLD across the encoder-cache boundary.
    # Require all 840 releases to remain permitted. The negative control
    # (unsafe X-only early samples) must now stay at zero for this fixture.
    assert len(rows) == 840 and marked == 0
    return dict(total=len(rows), unsafe_x_only=marked, lost_after_release=0)


def step_next(time, period=0.02):
    return math.ceil(time / period - 1.0e-9) * period


class SimLink:
    """Events jump to feedback arrival on the 50 Hz state grid."""

    def __init__(self, work):
        self.work = work
        self.state = Frame(
            "ROBOT_STATE",
            0,
            pack(
                "ROBOT_STATE",
                sys_flags=bits("STOPPED"),
                z_cmm=13400,
                x_cmm=0,
                r_cdeg=9000,
                z_stat=82,
                x_stat=82,
                r_stat=82,
                grip_pos=2070,
                grip_flags=11,
                tray_pos=SLOTS[0],
                tray_flags=11,
            ),
        ).fields()
        self.diag = dict(
            z_max_cmm=14470,
            x_max_cmm=7740,
            r_backlash_cdeg=0,
            x_backlash_cmm=0,
            r_safe_z_cmm=round(work.cfg.r_safe_z * 100),
        )
        self.picks = self.releases = self.landings = self.prestaged = 0
        self.tray_delays = []
        self.short = 0
        self.axes = 0.0
        self.jaw = 0.0
        self.history = []
        self.pending = None
        self.contacts = []
        self.queue = []

    def fresh(self, *, diag=False):
        return self.diag if diag else self.state

    def wait(self, predicate, timeout, **_):
        if not predicate(self.state):
            assert self.pending
            t, final = self.pending
            assert t <= self.work.t + timeout
            self.work.t = max(self.work.t, t)
            self.pending = None
            self.state.update(final)
            assert predicate(self.state), self.state
        return self.state

    def request(self, name, data, *, cancel=None):
        if cancel is not None and cancel.is_set():
            raise InterruptedError("cancelled")
        w = self.work
        cmd = Frame(name, 1, data).fields()
        if name == "SERVO_CMD" and cmd["cmd"] == 4:
            assert self.pending and cmd["servo_id"] == 2
            s = self.state
            assert s["z_cmm"] >= 11900 and s["z_stat"] & 0xBF == 18
            assert abs(s["r_cdeg"] - round(w.cfg.tray_pose()["r"] * 100)) > 1800
            target = cmd["pos_or_closed"]
            cost = abs(s["tray_pos"] - target) / cmd["spd_or_open"] + 0.035
            ready = w.t + w.ack + cost
            # This fixed comparison plant finishes the simultaneous tray
            # transfer before the next pickup. Do not book a free movement.
            assert ready <= self.pending[0] + 1e-8, (w.t, ready, self.pending)
            self.pending[1].update(tray_pos=target, tray_flags=11)
            self.prestaged += 1
            w.t += w.ack
            return
        assert not self.pending
        s = self.state
        start = w.t
        if name == "SERVO_CMD":
            assert cmd["cmd"] == 1
            grab = cmd["pos_or_closed"] == 1150
            assert grab != bool(s["grip_flags"] & 32)
            self.contacts.append(
                (start, w.stage, grab, s["tray_pos"], *(s[k] * 0.01 for k in POS.values()))
            )
            if grab:
                self.picks += 1
            else:
                self.releases += 1
            w.t = step_next(start + w.ack + w.servo)
            self.jaw += w.t - start
            s.update(grip_pos=1450 if grab else 2070, grip_flags=43 if grab else 11)
        else:
            assert name == "ARM_CMD"
            loaded = bool(s["grip_flags"] & 32)
            tray = 0.0
            if cmd["flags"] & 1:
                if s["tray_pos"] != cmd["tray_pos"]:
                    tray = abs(s["tray_pos"] - cmd["tray_pos"]) / cmd["tray_spd"] + 0.035
                if cmd["flags"] & 16:
                    self.landings += 1
                else:
                    self.prestaged += 1
                s["tray_pos"] = cmd["tray_pos"]
            if cmd["cmd"] == 2:
                assert cmd["z_lift_gate_cmm"] >= self.diag["r_safe_z_cmm"]
                if cmd["z_final_cmm"] == 10900:
                    assert cmd["flags"] & 17 == 17
            if cmd["flags"] & 8:
                stroke = s["z_cmm"] - cmd["z_final_cmm"]
                if cmd["z_final_cmm"] == round(w.cfg.tray_pose()["z"] * 100):
                    if cmd["cmd"] == 2:
                        assert cmd["flags"] & 16 and 0 < cmd["z_cruise_cmm"] - 10900 <= 2500
                    else:
                        assert 0 < stroke <= 2500 and cmd["cmd"] == 1
                else:
                    assert abs(1800 - stroke) <= 35
                    self.short += 1
            retract = bool(
                self.queue
                or (
                    cmd["cmd"] == 1
                    and cmd["z_final_cmm"] == 13400
                    and s["x_cmm"] > 500
                    and s["z_cmm"] == 10900
                )
            )
            if retract:
                assert not loaded and cmd["axis_or_param"] == len(self.queue)
                self.queue.append(data)
                if len(self.queue) < 3:
                    return
                data = b"".join(self.queue)
                self.queue.clear()
            phase = math.floor(-1000 * (start + w.ack) + 1.0e-6) % 20
            if retract:
                detail = retract_event(
                    data,
                    *(s[v] for v in POS.values()),
                    self.diag["r_safe_z_cmm"],
                    phase,
                    round(1000 * w.ack),
                )
            else:
                detail = motor_event(
                    data,
                    *(s[v] for v in POS.values()),
                    loaded,
                    self.diag["r_safe_z_cmm"],
                    phase,
                    math.ceil(1000 * tray) if cmd["flags"] & 16 else 0,
                )
            if cmd["flags"] & 16:
                ready = detail[14] + math.ceil(1000 * tray)
                assert (
                    detail[12] and detail[12] >= ready and (not detail[11] or detail[11] >= ready)
                )
                self.tray_delays.append((ready, detail[12]))
            dt = max(detail[0] * 0.001, detail[14] * 0.001 + tray)
            w.t = step_next(start + w.ack + dt)
            self.axes += w.t - start
            final = {"sys_flags": bits("STOPPED")}
            for i, (k, pos) in enumerate(POS.items()):
                final[pos] = detail[i + 1]
                final[k + "_stat"] = detail[i + 4]
            if not retract and detail[24]:
                self.pending = w.t, final
                w.t = round(start + w.ack + detail[24] * 0.001, 3)
                assert w.t < self.pending[0]
                s["sys_flags"] |= bits("ARCH_ACT")
                for i, (k, pos) in enumerate(POS.items()):
                    s[pos] = detail[25 + i]
                    s[k + "_stat"] = detail[28 + i]
            elif (
                detail[13]
                and not loaded
                and (
                    retract
                    or (cmd["z_final_cmm"], cmd["x_final_cmm"], cmd["r_final_cdeg"])
                    == (13400, 0, 9000)
                )
            ):
                self.pending = w.t, final
                handoff = round(start + w.ack + detail[13] * 0.001, 3)
                assert handoff <= w.t + 1e-6
                w.overlap += w.t - handoff
                w.t = handoff
                if not retract:
                    s["sys_flags"] |= bits("ARCH_ACT")
                for i, (k, pos) in enumerate(POS.items()):
                    s[pos] = detail[15 + i]
                    s[k + "_stat"] = detail[18 + i]
            else:
                s.update(final)
        self.history.append(
            (start, w.t, name, cmd["cmd"], s["z_cmm"], s["r_cdeg"], s["grip_flags"])
        )


class Indexed:
    def __init__(self, w, batch):
        self.w = w
        self.remaining = list(batch.colors)

    def pick(self, color):
        w = self.w
        assert color == self.remaining.pop(0)
        start = w.t
        z = w.cfg.work_z["turntable_grab_z"]
        point = dict(x=stroke(w.dock), r=90.0, z=z)
        park = dict(point, z=z + 18.0)
        w.arm.move(park if len(self.remaining) < 2 else vars(w.cfg.turntable_view))
        w.t += 0.10  # at least six frames
        for j in range(
            math.floor((w.t - w.origin) / PERIOD), math.floor((w.t - w.origin) / PERIOD) + 6
        ):
            if w.colors[j % 3] != color:
                continue
            index = w.origin + j * PERIOD
            # A prediction in deceleration can start a high hover. At low Z
            # a second vote above the rotation gate precedes the hover.
            can_predict = w.t <= index + SPIN - 0.10
            ready = index + SPIN
            launch = max(w.t, index + SPIN - (0.10 if can_predict else -0.05))
            # An old stop window cannot fit a new approach + witnessed grip.
            if launch + (1.05 if len(self.remaining) == 2 else 0.65) >= index + PERIOD:
                continue
            w.wait += launch - w.t
            w.t = launch
            if can_predict and z + 18 < w.cfg.r_safe_z and len(self.remaining) == 2:
                w.arm.move(dict(point, z=w.cfg.r_safe_z))
                w.t = max(ready, w.t) + 0.0667
            w.arm.move(dict(point, z=z + 18))
            w.t = max(ready, w.t) + 0.12  # re-lock and arm three-frame onset observer
            touch = w.t
            if w.t + (0.70 if z + 18 > w.cfg.r_safe_z else 0.45) >= index + PERIOD:
                w.arm.move(vars(w.cfg.turntable_view))
                continue
            w.arm.descend(point, lambda: None)
            w.arm.grip("pick")
            assert ready <= touch < w.t < index + PERIOD
            assert w.colors[math.floor((touch - w.origin) / PERIOD) % 3] == color
            assert w.t - start < 18.0, (w.t - start, color)
            w.observed.append(color)
            return
        raise AssertionError("no stop window")


class Rings:
    def __init__(self, w, stage):
        self.w = w
        self.stage = stage

    def _expose(self, delay):
        recorder = getattr(self.w, "recorder", None)
        if recorder:
            start = recorder.clock()
        self.w.t += delay
        if recorder:
            recorder.interval("wait", start, recorder.clock())

    def register(self, expected):
        self.w.arm.move(vars(self.w.cfg.place_view))
        self._expose(0.165 if expected else 0.145)
        self.stack = self.stage == "STORAGE_2"
        if self.stack:
            assert tuple(expected) == self.w.first
        elif self.stage == "STORAGE_1":
            self.w.first = tuple(
                self.w.task.batch1.colors[self.w.task.batch1.storage_rings.index(j)]
                for j in (1, 2, 3)
            )

    def reobserve(self, expected):
        self.w.arm.move(vars(self.w.cfg.place_view), slot=0)
        self._expose(0.30)
        b = self.w.task.batch1 if self.stage.endswith("1") else self.w.task.batch2
        assert tuple(expected) == tuple(b.colors[b.rough_rings.index(j)] for j in (1, 2, 3))

    def target(self, k):
        # Measured-contact fixture equivalent to the calibrated reference jig
        # with 180 mm jaw length, 150 mm pitch, and a 35 mm base offset.
        y = 150.0 * (k - 2)
        return dict(
            x=math.hypot(200.0, y) - 180.0,
            r=90.0 + math.degrees(math.atan2(y, 200.0)),
            z=66.0 if self.stack else 6.0,
        )

    def restore(self):
        pass


class Clock:
    def __init__(
        self,
        code,
        height,
        seed,
        *,
        tray_r=198.0,
        servo=0.12,
        gate=100.0,
        ack=0.004,
        launch=0.532,
        dock=REFERENCE_DOCK,
    ):
        self.dock = dock
        self.cfg = config(height, tray_r=tray_r, gate=gate, dock=dock)
        self.link = SimLink(self)
        self.arm = Arm(self.link, self.cfg, threading.Event())
        self.task = parse_task_code(code)
        self.colors = COLORS
        self.origin = None
        self.phase = (seed % 36 - 1) * PERIOD / 12
        self.zone = 1 + ((seed // 36 + seed % 36) % 2)
        self.route = floor(self.zone, dock)[0]
        self.travel = travel(
            self.zone,
            20 + 10 * ((seed // 2) % 5),
            93 + (seed // 10) % 4,
            (-35, 0, 35)[(seed // 40) % 3],
            dock,
        )
        self.servo, self.ack = servo, ack
        self.launch = self.t = launch  # worst of 500 phases for the selected peer
        self.wait = 0.0
        self.overlap = 0.0
        self.observed = []
        self.stages = []

    def arrive(self, leg, first):
        self.stage = leg.stage
        self.stages.append((leg.stage, self.t))
        self.t += self.travel[leg.stage] + (0.020 if first else 0.065)
        self.arm.complete_fold()
        if leg.stage == "RAW_PICK_1":
            self.origin = self.t + self.phase

    def scan(self):
        self.arm.move(vars(self.cfg.qr_view))
        # 320 ms QR vote can use the calibrated approach inside the last 360 mm.
        self.t += 0.04
        return self.task

    def raw(self, batch):
        self.arm.grip("open")
        return Indexed(self, batch)

    def station(self, stage, nominal):
        return Rings(self, stage)

    def depart(self, next_leg=None):
        self.arm.fold(handoff=True)
        assert self.link.state["x_cmm"] <= 500 and not self.arm.loaded


def inventory(w, code, height):
    """Classify each contact using the encoders and location, independent of Match."""
    a, r, b, q = code.split("+")
    homes = dict(zip(a, r))
    tray = {}
    rough = {}
    stack = {}
    held = None
    n = 0
    marks = []
    by_site = {x: y for x, y in zip(("raw", "tray", "rough", "stack"), (height, 109.0, 6.0, 6.0))}
    for batch, (colors, rings) in enumerate(((a, r), (b, q)), 1):
        for src, dst in (("raw", "tray"), ("tray", "rough"), ("rough", "tray"), ("tray", "stack")):
            for slot, c in enumerate(colors):
                k = int(homes[c] if dst == "stack" else rings[slot])
                for grab, site in ((True, src), (False, dst)):
                    ts, stage, close, tick, z, x, angle = w.link.contacts[n]
                    n += 1
                    assert close == grab and (held is None) == grab
                    assert stage.endswith(str(batch))
                    assert (
                        abs(z - (66.0 if site == "stack" and batch == 2 else by_site[site])) < 0.36
                    )
                    if site == "raw":
                        number = math.floor((ts - w.origin) / PERIOD)
                        age = ts - w.origin - number * PERIOD
                        assert SPIN <= age < PERIOD - w.servo and w.colors[number % 3] == int(c)
                        # Reconstruct the global pocket contact independently from the actual encoder.
                        assert abs(w.dock + 35.0 + 180.0 + x - 2370.0) < 0.36
                        assert abs(angle - 90) < 0.31 and stage.startswith("RAW")
                        held = c
                    elif site == "tray":
                        assert tick == SLOTS[slot] and abs(x - 20) < 0.36
                        assert abs(angle - w.cfg.tray_pose()["r"]) < 0.31
                        if close:
                            held = tray.pop(slot)
                        else:
                            assert slot not in tray
                            tray[slot], held = held, None
                    else:
                        dx = 150 * (k - 2)
                        assert abs(x - (70 if dx else 20)) < 0.36
                        assert abs(angle - 90 - math.degrees(math.atan2(dx, 200))) < 0.31
                        if site == "rough":
                            assert stage.startswith("ROUGH")
                            if close:
                                held = rough.pop(k)
                            else:
                                assert k not in rough
                                rough[k], held = held, None
                        else:
                            assert stage.startswith("STORAGE")
                            assert not close and held == c and len(stack.get(k, "")) == batch - 1
                            stack[k] = stack.get(k, "") + c
                            held = None
                    assert held == (c if close else None)
                    marks.append(
                        (
                            n,
                            round(ts, 6),
                            site,
                            c,
                            slot,
                            k,
                            round(z, 3),
                            round(x, 3),
                            round(angle, 3),
                        )
                    )
    assert n == len(w.link.contacts) == 48 and not tray and not rough and held is None
    assert stack == {int(k): c + c for c, k in homes.items()}
    return marks


def case(code, z, seed, **kwargs):
    w = Clock(code, z, seed, **kwargs)
    reports = []
    Match(w, seed + 1, reports.append).execute(w.route)
    assert tuple(w.observed) == w.task.batch1.colors + w.task.batch2.colors
    link = w.link
    assert (link.picks, link.releases, link.short) == (24, 24, 6)
    assert reports[-1]["completed"] == 24
    assert link.landings == len(link.tray_delays) == 24 and link.prestaged >= 14
    contacts = inventory(w, code, z)
    return dict(
        seed=seed,
        code=code,
        z=z,
        zone=w.zone,
        elapsed=round(w.t, 5),
        drive=round(sum(w.travel.values()), 5),
        axes=round(link.axes, 5),
        overlap=round(w.overlap, 5),
        grip=round(link.jaw, 5),
        wait=round(w.wait, 5),
        picks="".join(map(str, w.observed)),
        raw_windows=link.short,
        transfers=link.picks,
        tray_landings=link.landings,
        prestage=link.prestaged,
        tray_min_lead_ms=min(b - a for a, b in link.tray_delays),
        jaws=len(contacts),
        phase_s=round(w.phase, 6),
        start_s=w.launch,
        tray_r=w.cfg.tray_pose()["r"],
        gate=w.cfg.r_safe_z,
    )


def codes(phase_matrix=True):
    colors = ["".join(s) for s in permutations("156")]
    rings = ["".join(s) for s in permutations("123")]
    if phase_matrix:
        return [f"{a}+123+{b}+321" for a, b, _ in product(colors, colors, range(36))]
    return ["+".join(row) for row in product(colors, rings, colors, rings)]


def run(folder=None, count=1296, *, phase_matrix=True, **kwargs):
    totals = {}
    for z in HEIGHTS:
        rows = [case(code, z, i, **kwargs) for i, code in enumerate(codes(phase_matrix)[:count])]
        if folder:
            with (Path(folder) / f"match-{z:g}.csv").open("w", newline="") as f:
                w = csv.DictWriter(f, list(rows[0]))
                w.writeheader()
                w.writerows(rows)
        t = [r["elapsed"] for r in rows]
        totals[str(z)] = dict(
            n=len(t),
            start_s=rows[0]["start_s"],
            median=float(np.median(t)),
            peak=max(t),
            over168=sum(x > 168 for x in t),
            over180=sum(x > 180 for x in t),
            strict=len(rows),
            worst=rows[t.index(max(t))],
            means={
                k: round(float(np.mean([row[k] for row in rows])), 3)
                for k in ("drive", "axes", "grip", "wait", "overlap")
            },
        )
    return totals
