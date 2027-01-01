"""Deterministic dual-MCU integration.  No physical buses or simulated host sleeps.

Only the actuator mechanics, transport times, optics and competition scene are
models.  A new private image lifetime per match resets all peer static storage.
"""

from __future__ import annotations

import _ctypes
from concurrent.futures import Future
from contextlib import contextmanager, nullcontext
from r1_vision import qr as qr_module
import ctypes as C
from functools import lru_cache
import math
import os
import threading
from types import SimpleNamespace as NS

import match_replay as m
from r1_base.protocol import LINK, pack, Frame
from r1_mission import drive, actuators
from r1_mission.match import Match, Workcell
from r1_mission.race_preflight import stationary, safe_to_start
from r1_mission.recorder import Run, summarize
from r1_mission.route import preview
from r1_mission.spline import FLY
from r1_mission.transform import Transform


@lru_cache(None)
def course(zone, dock):
    layout = m.default_layout()
    layout["docks"]["raw_x_mm"] = dock
    return preview(layout, zone)


class LabLink:
    def __init__(self, work, lib, lag, phase, turn):
        self.work, self.lib = work, lib
        self.clock = NS(samples=[])
        self.ms = 0
        self.frames = [
            C.create_string_buffer(LINK[k]["length"]) for k in ("ROBOT_STATE", "DIAG_SNAPSHOT")
        ]
        self.data = (C.c_double * 64)()
        self.requests = []
        self.contacts = []
        self.track = False
        self.tray_commands = 0
        self.preturns = []
        self.reports = 0
        self.abort = None
        self.nudges = 0
        self.starts = 0
        self.braked = None
        self.slower = False
        self.qr_block = 0
        self.stopped = None
        self.cooldown = 0
        self.raw_count = 0
        route = work.route
        self.x0 = route.points[0][0]
        lib.lab_field(C.c_double(self.x0), *route.field.args[:2])
        assert not lib.lab_init(lag, turn, phase)
        self.advance(120)
        drive.sync(self, work.cfg)
        self.request(
            "SERVO_CMD", pack("SERVO_CMD", cmd=1, servo_id=1, pos_or_closed=2070, spd_or_open=2700)
        )
        self.advance(480)
        safe_to_start(self.fresh(), work.cfg)
        self.track = True

    def monotonic_ns(self):
        return self.ms * 1000000

    def monotonic(self):
        return self.ms * 0.001

    def actual(self):
        return self.x0 - 1000 * self.data[1], 150 + 1000 * self.data[0], math.pi / 2 + self.data[2]

    def advance(self, n):
        if not n:
            return
        assert n > 0
        ret = self.lib.lab_advance(n, self.data)
        if ret:
            raise RuntimeError((self.ms, n, ret, self.requests[-3:], self.data[:17]))
        self.ms += n
        self.lib.lab_state(*self.frames)
        for k, raw in zip(("ROBOT_STATE", "DIAG_SNAPSHOT"), self.frames):
            fields = Frame(k, 0, raw.raw).fields()
            fields["received_ns"] = self.monotonic_ns()
            if k == "ROBOT_STATE":
                self.state = fields
            else:
                self.diag = fields
        if self.track and getattr(self.work, "qr", None):
            self.work.qr.update()
        job = getattr(self, "job", None)
        if job is not None and job.thread is not threading.current_thread() and self.ms % 20 == 0:
            job.pump()

    def fresh(self, *, diag=False):
        return self.diag if diag else self.state

    def wait(self, predicate, timeout, *, after=0, diag=False, cancel=None, **_):
        deadline = self.ms + round(timeout * 1000)
        while self.ms <= deadline:
            if cancel and cancel.is_set():
                raise InterruptedError("cancelled")
            # Sample host observations on the 20 ms state-report grid.
            if diag or not self.ms % 20:
                s = self.fresh(diag=diag)
                if (
                    self.qr_block
                    and not diag
                    and self.work.qr.wake is not None
                    and not self.abort
                    and (self.work.drive.pose(s)[0] - 1200) * (1 if self.x0 == 150 else -1) >= 0
                ):
                    # Suppress consecutive state reports without changing the plant.
                    delay, self.qr_block = self.qr_block, 0
                    self.advance(delay)
                    continue
                if s["received_ns"] > after and predicate(s):
                    if (
                        not diag
                        and self.abort
                        and not self.stopped
                        and s["traj_state"] == 5
                        and stationary(s)
                    ):
                        self.stopped = self.ms, self.actual(), self.data[3]
                    self.reports += 1
                    return s
            job = getattr(self, "job", None)
            if job is not None and job.thread is threading.current_thread():
                assert not diag
                job.receive()
            else:
                self.advance(1 if diag else 20 - self.ms % 20)
        raise TimeoutError((self.ms, self.requests[-2:], self.state, self.data[:16]))

    def upload(self, parts, cancel, **_):
        for kind, payload in parts:
            if cancel.is_set():
                raise InterruptedError("cancelled")
            self.request(kind, payload)

    def stop_arm(self):
        return self.send("ARM_CMD", pack("ARM_CMD", cmd=4))

    def send(self, name, data):
        return self.request(name, data)

    def request(self, name, data, **_):
        cmd = Frame(name, 0, data).fields()
        self.requests.append((self.ms, name, cmd))
        if self.track and name == "SERVO_CMD" and cmd["cmd"] == 4:
            tray = self.work.arm.cfg.tray_pose()
            dz = self.data[9] - tray["z"]
            dr = abs(self.data[11] - tray["r"])
            assert self.data[6] and self.data[7] and dz >= 9.95 and dr > 17.9, (dz, dr)
            self.preturns.append((self.ms, cmd["pos_or_closed"], dz, dr))
        if self.track and name == "SERVO_CMD" and cmd["cmd"] == 1:
            s = self.state
            close = cmd["pos_or_closed"] == 1150
            assert stationary(s) and not self.data[6]
            assert close != bool(s["grip_flags"] & 32)
            self.contacts.append(
                (self.work.t, self.work.stage, close, round(self.data[14]), *self.data[9:12])
            )
            if self.work.arm.tray_contact is not None:
                tick = self.work.arm.tray_contact
                assert (
                    not self.data[15] and self.data[14] == tick and self.work.arm.tray_at(s, tick)
                )
        if name == "TRAJ_CTRL":
            if cmd["action"] == 3:
                self.abort = self.ms, self.actual(), self.data[3]
            if cmd["action"] == 4:
                assert stationary(self.state)
                self.nudges += 1
            if cmd["action"] == 1:
                self.starts += 1
        if name == "ARM_CMD" and cmd["cmd"] == 2:
            if cmd["flags"] & 16:
                self.tray_commands += 1
            if not stationary(self.state):
                assert cmd["x_final_cmm"] <= 500 and cmd["z_final_cmm"] >= self.diag["r_safe_z_cmm"]
        rc = self.lib.lab_cmd(LINK[name]["type"], data, len(data))
        if rc:
            raise RuntimeError(("NAK", rc, name, cmd, self.ms, self.state))
        self.advance(3 if name == "TRAJ_SEG" else 4)
        return dict(received_ns=self.monotonic_ns(), retried=False)


@contextmanager
def laboratory(work, *, lag=40, phase=0, turn=50):
    lib = C.CDLL(os.environ["RK_CHAIN_LIB"])
    clock = drive.time, actuators.time, qr_module.time
    try:
        link = LabLink(work, lib, lag, phase, turn)
        # Isolated worker process. Use logical timestamps for this test only.
        drive.time = actuators.time = qr_module.time = link
        yield link
    finally:
        job = getattr(work.link, "job", None) if hasattr(work, "link") else None
        if job is not None and not job.done():
            work.arm.cancel.set()
            job.pump()
            assert job.done()
        drive.time, actuators.time, qr_module.time = clock
        if os.name == "nt":
            _ctypes.FreeLibrary(lib._handle)
        else:
            _ctypes.dlclose(lib._handle)


class ParallelPrepare(Future):
    """Two deterministic clients of one controller clock.

    The preparation thread runs until its next STATUS wait. The drive thread
    then owns time and wakes the worker on each new report. A worker still
    waiting for the tray after docking continues to receive reports until
    completion. No CPU wall time becomes a simulated motor delay.
    """

    def __init__(self, link, procedure, args):
        super().__init__()
        self.link = link
        self.resume = threading.Event()
        self.idle = threading.Event()
        assert getattr(link, "job", None) is None
        link.job = self
        self.thread = threading.Thread(target=self._worker, args=(procedure, args), daemon=True)
        self.thread.start()
        self.wait_idle()

    def _worker(self, procedure, args):
        try:
            assert self.set_running_or_notify_cancel()
            self.set_result(procedure(*args))
        except BaseException as e:
            self.set_exception(e)
        finally:
            self.link.job = None
            self.idle.set()

    def wait_idle(self):
        if not self.idle.wait(4.0):
            raise TimeoutError("preparation worker did not yield")
        self.idle.clear()

    def receive(self):
        self.idle.set()
        if not self.resume.wait(4.0):
            raise TimeoutError("clock owner did not publish STATUS")
        self.resume.clear()

    def pump(self):
        self.resume.set()
        self.wait_idle()

    def result(self, timeout=None):
        deadline = self.link.ms + round(1000 * (timeout or 12.0))
        while not self.done() and self.link.ms < deadline:
            self.link.advance(20 - self.link.ms % 20)
        return super().result(0.0)


class LogicalPool:
    def __init__(self, link):
        self.link = link

    def submit(self, procedure, *args):
        if procedure == self.link.work._prepare:
            return ParallelPrepare(self.link, procedure, args)
        f = Future()
        try:
            f.set_result(procedure(*args))
        except BaseException as e:
            f.set_exception(e)
        return f


class OpticalFixture:
    """Schedule synthetic decoded pixels. Keep the two-SOE latch and retry path real."""

    def __init__(self, w, mode):
        self.w, self.mode = w, mode
        self.wake = self.approach = self.crossed = None
        self.retries = self.stationary_retries = self.seq = 0
        self.requested = threading.Event()
        self.pulse = threading.Event()
        self.at = None
        self.published = []
        self.ring = self
        self.engine = qr_module.QrEngine(
            decoder=NS(decode=lambda x: x), publish=lambda c: self.published.append((w.link.ms, c))
        )
        self.engine.reset(w.seed + 1, w.link.monotonic_ns())

    def acquire(self):
        return nullcontext(self)

    def retry_exposure(self):
        self.retries += 1
        self.stationary_retries += int(self.retrying)

    def update(self):
        if self.at is not None and self.w.link.ms >= self.at:
            self.requested.clear()
            self.pulse.set()
            assert self.requested.wait(2.0), "QR decoder stalled"

    def latest(self, seq, timeout):
        assert seq == self.seq
        if self.retrying:
            self.w.link.advance(35)
        else:
            self.at = self.w.link.ms + 150
            self.requested.set()
            if not self.pulse.wait(3.0):
                raise TimeoutError("fixture lost camera")
            self.pulse.clear()
        self.seq += 1
        good = self.mode == "early" or (
            self.retrying and self.mode != "opaque" and self.w.link.ms - self.retry_start >= 350
        )
        # One valid exposure before crossing and an old result after closing
        # are insufficient. The stationary retry must deliver two new votes.
        if self.mode == "late" and not self.retrying:
            good = self.seq == 1 or self.crossed is not None
        return nullcontext(
            NS(
                seq=self.seq,
                bgr=self.w.task.raw_code if good else None,
                exposure_ns=self.w.link.monotonic_ns() - 3_000_000,
            )
        )

    def scan(self, camera, stop, *, retry_now=False):
        self.retrying = retry_now
        self.at = None
        if retry_now:
            assert stationary(self.w.drive.check()) and self.w.rescan
            self.retry_start = self.w.link.ms
        else:
            self.wake = self.w.link.ms
            self.approach = math.dist(self.w.drive.pose()[:2], self.w.route.points[1][:2])
        try:
            return self.engine.scan(self, stop, retry_now=retry_now)
        finally:
            self.at = None
            self.requested.set()

    def cross(self, run_id):
        self.crossed = self.w.link.ms
        result = self.engine.cross(run_id)
        self.pulse.set()
        return result


class Continuous(Workcell):
    def __init__(
        self,
        code,
        seed=0,
        *,
        dock=m.REFERENCE_DOCK,
        zone=None,
        height=40.0,
        gate=75.0,
        tray_r=198.0,
        mode="early",
        fly=True,
        scene=True,
    ):
        self.scene = scene
        self.zone = zone or (1 + ((seed // 36 + seed % 36) % 2))
        self.seed = seed
        self.dock = dock
        self.height = height
        self.cfg = m.config(height, gate=gate, dock=dock, tray_r=tray_r)
        self.cfg.flyby_qr = fly
        self.mode = mode
        self.route = course(self.zone, dock)
        self.task = m.parse_task_code(code)
        self.colors = m.COLORS
        self.phase = (seed % 36 - 1) * m.PERIOD / 12
        self.servo = 0.12
        self.wait = 0.0
        self.observed = []
        self.dist = []
        self.path = []
        self.stamps = []
        self.arrival_motion = []
        self.prepared = []
        self.stage = "QR_SCAN"

    def bind(self, l):
        self.link = l
        stop = threading.Event()
        arm = actuators.Arm(l, self.cfg, stop)
        d = drive.Drive(l, stop)
        r = self.route
        d.transform = Transform.at_start(r.points[0], self.cfg.mount)
        d.epoch = l.state["ops_epoch_id"]
        d.field = r.field
        d.cfg = self.cfg
        d.run_id = self.seed + 1
        qr = OpticalFixture(self, self.mode)
        super().__init__(d, arm, NS(set_mode=lambda mode: None), None, qr, None)
        self.route = r
        self.profiles.shutdown()
        self.profiles = LogicalPool(l)
        self.start_ms = l.ms
        self.recorder = arm.recorder = d.recorder = Run(
            self, r.key, l.monotonic_ns(), clock=l.monotonic_ns
        )
        self.recorder.run_id = d.run_id
        d.launch_leg = r.launch(self.cfg, l.state)
        # Charge a conservative full startup interval. ZERO/SYNC and UART
        # phasing are covered independently in the launch campaign.
        estimate = 4 * 3 + 3 * len(d.launch_leg.segments)
        l.advance(max(0, 109 - estimate))
        d.begin(d.launch_leg)

    def submit(self, data, frame):
        self.log = data

    @property
    def t(self):
        return (self.link.ms - self.start_ms) * 0.001

    @t.setter
    def t(self, value):
        n = math.ceil(value * 1000 - 1e-7) + self.start_ms - self.link.ms
        assert n >= 0
        self.link.advance(n)

    def _listen(self):
        super()._listen()
        assert self.qr.requested.wait(1)

    def _prepare(self, stage):
        self.prepared.append((stage, self.link.ms, self.link.data[3]))
        super()._prepare(stage)

    def arrive(self, leg, first):
        self.stage = "RAW_PICK_1" if leg.stage == FLY else leg.stage
        self.path.append(leg.stage)
        flew = super().arrive(leg, first)
        speed, spin = self.link.data[3:5]
        self.arrival_motion.append((speed, abs(spin)))
        assert speed < 0.001 and abs(spin) < 0.005, (leg.stage, speed, spin)
        if self.rescan and first:
            self.link.braked = self.link.ms, self.link.actual()
        else:
            q = self.link.actual()
            err = math.dist(q[:2], leg.segments[-1].curve.b)
            self.dist.append(err)
            assert err < 12.0, (leg.stage, err, self.drive.pose(), q)
        if self.stage == "RAW_PICK_1" and (flew or not first):
            self.origin = self.t + self.phase
        self.stamps.append(
            (self.stage, self.t, round(self.link.data[50], 6), round(self.link.data[51], 6))
        )
        return flew

    def raw(self, batch):
        self.arm.grip("open")
        if self.scene:
            from wrist_scene import WristScene

            return WristScene(self, batch)
        return m.Indexed(self, batch)

    def station(self, stage, nominal):
        return m.Rings(self, stage)


def replay(code, seed=0, *, lag=None, phase=None, turn=50, detail=False, **kw):
    w = Continuous(code, seed, **kw)
    lag = 20 + 10 * ((seed // 2) % 5) if lag is None else lag
    phase = seed % 10 + 1 if phase is None else phase
    with laboratory(w, lag=lag, phase=phase, turn=turn) as l:
        try:
            w.bind(l)
            updates = []
            result = Match(w, seed + 1, updates.append).execute(w.route)
            assert result == code and updates[-1]["completed"] == 24
            assert tuple(w.observed) == w.task.batch1.colors + w.task.batch2.colors
            marks = m.inventory(w, code, w.height)
            assert l.tray_commands == 24 and len(marks) == 48
            w.recorder.finish(True, "ok")
            report = summarize(w.log)
            stats = report["totals"]
            q = l.data[:]
            assert q[16] == q[17] and q[16] * 10 <= q[27] < q[16] * 10 + 10
            assert not q[22] and not q[23] and not q[55] and not q[60]
            assert q[54] > 0 and q[26] > 0 and q[52] <= 5 and q[53] >= w.cfg.r_safe_z
            assert q[50] >= 5.0 - 1e-8 and q[51] >= 8.0, (q[50:54], w.stamps)
            assert abs(w.t - stats["total_s"]) < 1e-6 and len(report["stages"]) == 8
            row = dict(
                seed=seed,
                code=code,
                zone=w.zone,
                lag_ms=lag,
                phase_ms=phase,
                turn_us=turn,
                elapsed=w.t,
                drive=stats["drive_s"],
                axes=stats["axes_s"],
                grip=stats["grip_s"],
                wait=round(stats["wait_s"] + w.wait, 6),
                overlap=stats["overlap_s"],
                other=round(stats["other_s"] - w.wait, 6),
                onsets=sum(s["onsets"] for s in report["stages"]),
                windows=sum(s["windows"] for s in report["stages"]),
                recent_index=sum(s["table_counts"]["arrival_motion"] for s in report["stages"]),
                picks="".join(map(str, w.observed)),
                contacts=len(marks),
                tray_landings=l.tray_commands,
                preturns=len(l.preturns),
                lead_z_mm=min((r[2] for r in l.preturns), default=0.0),
                lead_r_deg=min((r[3] for r in l.preturns), default=0.0),
                ticks=int(q[16]),
                ops=int(q[17]),
                sweep_ms=int(q[27]),
                guard_ms=int(q[54]),
                joins=int(q[31]),
                envelope_ms=int(q[56]),
                x_max=q[52],
                z_min=q[53],
                release_mps=max(p[0] for p in w.arrival_motion),
                release_rads=max(p[1] for p in w.arrival_motion),
                min_gap=q[50],
                outside_zone=q[51],
                dock_error=max(w.dist),
                tray_collision=int(q[55]),
                sync_edges=int(q[18]),
                bus3_peak_us=int(q[36]),
                cbf_relaxed=int(q[48]),
                tray_moving_ticks=int(q[47]),
                arm_moving_ticks=int(q[32]),
                fly=w.path[0] == FLY,
                aborts=int(l.abort is not None),
                starts=l.starts,
                nudges=l.nudges,
            )
            if detail:
                return row, report, w, marks
            return row
        except BaseException:
            print(
                "chain failure",
                seed,
                code,
                w.stage,
                w.stamps,
                l.data[:16],
                l.data[50:57],
                flush=True,
            )
            raise
        finally:
            if getattr(w, "decoder", None):
                w.qr.pulse.set()
                w.decoder_stop.set()
                w.decoder.join(1)
