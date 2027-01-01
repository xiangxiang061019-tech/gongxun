"""Drive unmodified link, commissioning, state and launch code on a 1 ms board clock."""

from __future__ import annotations
from contextlib import ExitStack
import ctypes as C
import csv
from collections import deque
from pathlib import Path
from unittest.mock import patch
import math
import os
import statistics
import threading

import r1_base.link as uart
import r1_base.protocol as wire
from r1_mission import drive, race_preflight, supervisor
from r1_mission.route import preview
from r1_mission.field_layout import default_layout
from r1_mission.settings import Paths, Settings
from r1_vision.qr import Code, QrEngine
from match_replay import config


def lib(patched=False):
    peer = C.CDLL(os.environ["RK_GATE_LIB" if patched else "RK_SERIAL_LIB"])
    peer.plant_rx.argtypes = [C.c_char_p, C.c_int]
    peer.plant_preempt.argtypes = [C.c_char_p, C.c_int]
    peer.plant_step.argtypes = [C.c_int, C.c_void_p]
    peer.plant_init.argtypes = [C.c_uint, C.c_uint, C.c_int]
    peer.plant_now.restype = C.c_uint
    return peer


class Plant:
    """Each direction includes 8N1 serialization and task time quantization."""

    def __init__(self, epoch=10, ack_delay=1, err=0, *, heartbeat=True, patched=False):
        self.fw = lib(patched)
        self.fw.plant_init(epoch, ack_delay, err)
        self.stack = ExitStack()
        self.t = self.fw.plant_now() * 1000000
        self.rx = deque()
        self.out = deque()
        self.buf = C.create_string_buffer(128)
        self.link = uart.Link(writer=self.submit)
        self.link.seq = 65530
        # Only the event wait is virtual. The protocol's wait_for,
        # request/ACK, retries, packers and predicates are production code.
        self.link.cv.wait = self.advance
        self.link.cv.wait_for = self.wait_for
        self.sent = []
        self.received = []
        self.filter = lambda f: f
        self.next = self.t + 1_000_000 if heartbeat else 10**18
        self.drop = None
        self.drop_count = 0

    def __enter__(self):
        for module in (uart, wire, drive, race_preflight, supervisor):
            self.stack.enter_context(patch.object(module, "time", self))
        return self

    def __exit__(self, *args):
        self.stack.close()

    def monotonic_ns(self):
        return self.t + 10**12

    def monotonic(self):
        return self.monotonic_ns() / 1e9

    def submit(self, packet):
        f = wire.Stream().feed(packet)[0]
        self.sent.append((self.t, f))
        start = max(self.t, self.out[-1][0] if self.out else 0)
        self.out.append((start + math.ceil(len(packet) * 10e9 / 460800), packet))

    def wait_for(self, predicate, timeout):
        # threading.Condition.wait_for normally reads the process clock.
        end = self.t + round(timeout * 1e9)
        while not predicate() and self.t < end:
            self.advance((end - self.t) * 1e-9)
        return predicate()

    def advance(self, timeout):
        goal = self.t + max(1, math.ceil(timeout * 1e9))
        while self.t < goal:
            self.t += 1_000_000
            if self.t >= self.next:
                self.next += 55_000_000
                self.link.send("TRAJ_CTRL", wire.pack("TRAJ_CTRL", action=2, token=1))
            while self.out and self.out[0][0] <= self.t:
                _, p = self.out.popleft()
                self.fw.plant_rx(p, len(p))
            length = self.fw.plant_step(1, self.buf)
            if length:
                packet = self.buf.raw[:length]
                start = max(self.t, self.rx[-1][0] if self.rx else 0)
                self.rx.append((start + math.ceil(length * 10e9 / 460800), packet))
            if self.rx and self.rx[0][0] <= self.t:
                stamp, packet = self.rx.popleft()
                f = wire.Stream().feed(packet)[0]
                self.received.append((stamp, f))
                if self.drop and self.drop(f):
                    self.drop_count += 1
                    continue
                f = self.filter(f)
                if f:
                    self.link.receive(f.encode(), stamp + 10**12)
                    return True
        return False

    def step(self, ms):
        end = self.t + int(ms) * 1_000_000
        while self.t < end:
            self.advance((end - self.t) * 1e-9)

    def ready(self, cfg):
        self.step(505)
        drive.sync(self.link, cfg)
        assert not race_preflight.fault(self.link.fresh())
        assert self.link.diag["r_safe_z_cmm"] == round(100 * cfg.r_safe_z)

    def sent_commands(self):
        return [f for stamp, f in self.sent if not (f.name == "TRAJ_CTRL" and f.payload[0] == 2)]


def settings(folder, gate=75.0, height=40.0):
    c = config(height, gate=gate)
    return Settings(
        Paths(Path(folder)),
        arm=c.arm,
        doc=c.doc,
        race=dict(scale_x=1.0078, scale_y=0.9841, mount_deg=2.46),
    )


def example(route, cfg, phase, *, epoch=65535, delay=1, lost=False, patched=False, lost_gate=False):
    with Plant(epoch, delay, patched=patched) as p:
        p.ready(cfg)
        p.step(phase)
        assert not (lost and lost_gate)
        if lost or lost_gate:
            req_type = 0x20 if lost_gate else 0x30
            p.drop = (
                lambda f: not p.drop_count
                and f.name == "CMD_ACK"
                and f.fields()["req_type"] == req_type
            )
        s = p.link.fresh()
        race_preflight.safe_to_start(s, cfg)
        assert race_preflight.stationary(s)
        before = p.link.fresh(diag=True)
        race_preflight.readback(before, cfg)
        rate0, rate1 = race_preflight.rates(list(p.link.history))
        assert 90 <= rate0 <= 110 and 45 <= rate1 <= 55
        qr = QrEngine()
        qr.code = Code(0, 4, p.monotonic_ns(), "156+231+615+132", True, True, 0.0, True)
        owner = drive.Drive(p.link, threading.Event())
        plan = route.legs
        seen = []
        p.sent.clear()
        result = owner.start(cfg, route, qr, on_bound=seen.append)
        sent = p.sent_commands()
        names = [(f.name, f.payload[0]) for f in sent]
        prefix = (
            [("OPS_CTRL", 1)] * (1 + int(lost))
            + [("OPS_CTRL", 6)]
            + [("ARM_CMD", 7)] * (1 + int(lost_gate))
        )
        refresh = lost_gate and names[len(prefix)] == ("ARM_CMD", 7)
        if refresh:
            prefix.append(("ARM_CMD", 7))
            assert sent[4].seq != sent[3].seq and sent[4].payload == sent[3].payload
            assert sent[4].fields()["axis_or_param"] == 3
        assert names[: len(prefix)] == prefix, names
        first = names[len(prefix) :]
        expected = route.launch(cfg, s)
        assert expected is owner.launch_leg and sent[len(prefix)].fields()["flags"] == 1
        assert first == [("TRAJ_BEGIN", 0)] + [("TRAJ_SEG", 1)] * len(expected.segments) + [
            ("TRAJ_COMMIT", 2),
            ("TRAJ_CTRL", 1),
        ], first
        if lost:
            assert sent[0] == sent[1] and p.drop_count == 1
        if lost_gate:
            assert sent[2] == sent[3] and p.drop_count == 1
        assert p.fw.plant_commands() == 1
        assert p.fw.plant_proof() == 3, p.fw.plant_proof()
        after = p.link.fresh(diag=True)
        assert all(before[k] == after[k] for k in ("ops_b53_mdps", "ops_b52_mdps"))
        assert after["received_ns"] > before["received_ns"]
        if lost_gate:
            seq = sent[4 if refresh else 3].seq
            acks = [
                stamp
                for stamp, f in p.received
                if f.name == "CMD_ACK"
                and f.fields()["req_seq"] == seq
                and f.fields()["req_type"] == 0x20
            ]
            assert acks and after["received_ns"] > acks[-1] + 10**12
            result["refresh"] = refresh
            result["gate_packets"] = 2 + int(refresh)
            result["post_ack_ns"] = after["received_ns"] - acks[-1] - 10**12
        assert result["epoch"] == ((epoch + 1) & 65535 or 1)
        assert (
            qr.code.run_id == result["run_id"]
            and seen == [qr.code.run_id]
            and not qr.code.latched
            and not qr.code.text
        )
        assert route.legs is plan and route.key == result["route"]
        tx, ty, angle = owner.pose()
        x, y, w = route.points[0]
        assert math.hypot(tx - x, ty - y) < 0.5 and abs(w - angle) < math.radians(0.1)
        return dict(
            phase_ms=phase,
            zone=route.zone,
            ack_delay_ms=delay,
            lost_ack=lost,
            patched=patched,
            limit=cfg.r_safe_z,
            **result,
        )


def rejected(route, cfg, *, patched):
    checks = []
    for mode in (
        "nonzero",
        "missing",
        "stale",
        "wrong_gate",
        "wrong_scale",
        "late_epoch",
        "motion",
        "stop",
        "busy",
        "changed",
        "old_uptime",
        "abort",
    ):
        with Plant(err=55 if mode == "nonzero" else 0, patched=patched) as p:
            p.ready(cfg)
            p.step(408)
            p.sent.clear()
            cancel = threading.Event()
            if mode == "motion":
                p.link.state["fr_rpm_x10"] = 12
            if mode == "stop":
                p.link.state["sys_flags"] |= uart.bits("ESTOP")
            if mode == "busy":
                p.link.state["x_stat"] |= 32
            if mode == "changed":
                p.link.state["z_fault"] = 115
            previous = p.link.state["ops_epoch_id"]

            def reject(f):
                if mode == "missing" and f.name == "CMD_ACK":
                    return None
                if mode == "stale" and f.name == "DIAG_SNAPSHOT":
                    return None
                d = f.fields()
                if mode == "abort" and f.name == "CMD_ACK" and d["req_type"] == 48:
                    cancel.set()
                if mode == "old_uptime" and f.name == "DIAG_SNAPSHOT":
                    d["uptime_ms"] = p.link.diag["uptime_ms"] + 1
                if mode == "wrong_gate" and f.name == "DIAG_SNAPSHOT":
                    d["r_safe_z_cmm"] += 1
                if mode == "wrong_scale" and f.name == "ROBOT_STATE":
                    d["scale_x_x10000"] = 9899
                if mode == "late_epoch" and f.name == "ROBOT_STATE":
                    d["ops_epoch_id"] = previous
                return wire.Frame(f.name, f.seq, wire.pack(f.name, **d))

            p.filter = reject
            qr = QrEngine()
            qr.code = Code(4, 1, p.monotonic_ns(), "156+231+615+132", True, True)
            old = route.legs
            d = drive.Drive(p.link, cancel)
            try:
                d.start(cfg, route, qr)
            except (ValueError, TimeoutError, RuntimeError, InterruptedError) as exc:
                checks.append(dict(mode=mode, reason=str(exc)))
            else:
                raise AssertionError(mode)
            assert all(f.name != "TRAJ_BEGIN" for f in p.sent_commands())
            assert not d.active and old is route.legs and qr.code.latched
            assert p.fw.plant_commands() == (
                0 if mode in ("motion", "stop", "busy", "changed") else 1
            )
    return checks


def retry_interlocks(route, cfg):
    """Drop the first ARM ACK. No fault or cached snapshot may authorize BEGIN."""
    rows = []
    for mode in (
        "wrong_early",
        "veto",
        "not_stopped",
        "bad_reply",
        "wrong_final",
        "old_diag",
        "no_diag",
        "no_ack",
    ):
        with Plant(patched=True) as p:
            p.ready(cfg)
            p.step(255)
            p.sent.clear()
            p.received.clear()
            cancel = threading.Event()
            count = 0
            prior_tick = None

            def mutate(f):
                nonlocal count, prior_tick
                data = f.fields()
                if f.name == "CMD_ACK" and data["req_type"] == 0x20:
                    count += 1
                    if count == 1 or (mode == "no_ack" and count >= 3):
                        return None
                    if count == 2 and mode == "veto":
                        cancel.set()
                    if count >= 3 and mode == "bad_reply":
                        data["code"] = 3
                if f.name == "ROBOT_STATE" and mode == "not_stopped" and count:
                    data["fr_rpm_x10"] = 12
                if f.name == "DIAG_SNAPSHOT" and count:
                    if count < 3:
                        prior_tick = data["uptime_ms"]
                        if mode == "wrong_early":
                            data["r_safe_z_cmm"] += 1
                    elif mode == "old_diag":
                        assert prior_tick is not None
                        data["uptime_ms"] = prior_tick
                    elif mode == "no_diag":
                        return None
                    elif mode == "wrong_final":
                        data["r_safe_z_cmm"] += 1
                return wire.Frame(f.name, f.seq, wire.pack(f.name, **data))

            p.filter = mutate
            db = drive.Drive(p.link, cancel)
            qr = QrEngine()
            qr.code = Code(4, 1, p.monotonic_ns(), "156+231+615+132", True, True)
            old = route.legs
            try:
                db.start(cfg, route, qr)
            except (RuntimeError, TimeoutError, InterruptedError, ValueError) as exc:
                reason = str(exc)
            else:
                raise AssertionError(mode)
            sent = p.sent_commands()
            assert p.fw.plant_commands() == 1 and p.fw.plant_proof() == 3
            assert old is route.legs and not db.active and qr.code.latched
            assert not any(f.name == "TRAJ_BEGIN" for f in sent)
            gate = [f for f in sent if f.name == "ARM_CMD"]
            attempts = (
                2
                if mode in ("wrong_early", "veto", "not_stopped")
                else 4
                if mode == "no_ack"
                else 3
            )
            assert len(gate) == attempts and gate[0] == gate[1], (mode, count, len(gate), reason)
            assert len(set(f.payload for f in gate)) == 1
            assert len(set(f.seq for f in gate)) == (1 if attempts == 2 else 2)
            if len(gate) == 4:
                assert gate[2] == gate[3]
            rows.append(dict(mode=mode, reason=reason, packets=len(gate), zero=1, begin=0))
    return rows


def preempt():
    """At the TX unlock, RX queues an ACK and a fresh gate at the same time."""
    checks = []
    for when in (644, 659, 849):
        with Plant(patched=True) as p:
            p.step(when - 100)
            p.received.clear()
            seq = 3003
            msg = wire.pack("ARM_CMD", cmd=7, axis_or_param=3, z_final_cmm=8713)
            encoded = wire.Frame("ARM_CMD", seq, msg).encode()
            p.fw.plant_preempt(encoded, len(encoded))
            p.step(26)
            ack = [
                t
                for t, f in p.received
                if f.name == "CMD_ACK" and f.fields()["req_seq"] == seq and f.fields()["code"] == 0
            ]
            assert len(ack) == 1, p.received
            diags = [
                f.fields()["uptime_ms"]
                for t, f in p.received
                if f.name == "DIAG_SNAPSHOT" and t > ack[0] and f.fields()["r_safe_z_cmm"] == 8713
            ]
            assert len(diags) == 1 and 0 < diags[0] - when < 14, (
                when,
                diags,
                [(t, f.name) for t, f in p.received],
            )
            checks.append([when, diags[0]])
    return checks


def cadence(cfg):
    with Plant(patched=True) as p:
        p.ready(cfg)
        p.step(33)
        p.received.clear()
        ack = drive.write_param(p.link, 3, 8013)
        frame = p.sent_commands()[-1]
        p.step(14)
        p.submit(frame.encode())  # cache replay must not emit another forced diagnostic
        p.step(14)
        try:
            drive.write_param(p.link, 3, -1)
        except uart.Rejected:
            pass
        else:
            raise AssertionError("negative gate accepted")
        second = drive.write_param(p.link, 4, 1)
        p.step(1100)
        diag = [(t, f.fields()) for t, f in p.received if f.name == "DIAG_SNAPSHOT"]
        ticks = [f["uptime_ms"] for _, f in diag]
        assert (
            len(diag) == 4
            and ticks[2:] == [850, 1350]
            and all(f["r_safe_z_cmm"] == 8013 for _, f in diag)
        )
        # Schema 514 binds a new diagnostic to every successful CONFIG,
        # including precision mode. Duplicates and NAKs must remain silent.
        assert 0 < diag[1][0] + 10**12 - second["received_ns"] < 10_000_000
        assert 0 < diag[0][0] + 10**12 - ack["received_ns"] < 10_000_000
        states = [f.fields()["tick_ms"] for _, f in p.received if f.name == "ROBOT_STATE"]
        assert len(states) >= 56 and max(b - a for a, b in zip(states, states[1:])) <= 22
        return dict(
            diag_ticks=ticks,
            states=len(states),
            new_after_ack=True,
            extra_after_duplicate_or_nak=0,
            precision_refresh=1,
        )


def run(folder):
    root = Path(folder)
    root.mkdir(exist_ok=True, parents=True)
    routes = [preview(default_layout(), k) for k in (1, 2)]
    samples = []
    for i in range(500):
        cfg = settings(root / "test-config", (75.0, 85.0, 100.0, 93.75)[i % 4])
        samples.append(example(routes[i % 2], cfg, i, epoch=65535 if i % 3 == 0 else 15))
    for extra in (dict(delay=22), dict(lost=True)):
        samples.append(example(routes[0], cfg, 255, **extra))
    for i in range(500):
        cfg = settings(root / "test-config", (75.0, 85.0, 100.0, 93.75)[i % 4])
        samples.append(
            example(routes[i % 2], cfg, i, epoch=65535 if i % 3 == 0 else 15, patched=True)
        )
        assert samples[-1]["launch_ms"] < 120
    patched_nominal = samples[-500:]
    for extra in (dict(delay=22), dict(lost=True)):
        samples.append(example(routes[0], cfg, 255, patched=True, **extra))
    gate_pair = []
    for modified in (False, True):
        case = example(routes[0], cfg, 255, patched=modified, lost_gate=True)
        case["lost_zero_ack"] = case.pop("lost_ack")
        case["lost_gate_ack"] = True
        gate_pair.append(case)
    gate_retries = []
    for modified in (False, True):
        for i in range(500):
            cfg = settings(root / "test-config", (75.0, 85.0, 100.0, 93.75)[i % 4])
            case = example(
                routes[i % 2],
                cfg,
                i,
                epoch=65535 if i % 3 == 0 else 15,
                patched=modified,
                lost_gate=True,
            )
            case["lost_zero_ack"] = case.pop("lost_ack")
            case["lost_gate_ack"] = True
            gate_retries.append(case)
    with (root / "gate-ack.csv").open("w", newline="", encoding="utf8") as f:
        writer = csv.DictWriter(f, list(gate_retries[0]))
        writer.writeheader()
        writer.writerows(gate_retries)
    with (root / "launch.csv").open("w", newline="", encoding="utf8") as f:
        wr = csv.DictWriter(f, list(samples[0]))
        wr.writeheader()
        wr.writerows(samples)
    tests = rejected(routes[0], cfg, patched=False)
    patched_tests = rejected(routes[0], cfg, patched=True)

    def stats(key, rows=samples[:500]):
        x = [s[key] for s in rows]
        return dict(
            min=min(x), median=statistics.median(x), max=max(x), below120=sum(v < 120 for v in x)
        )

    return dict(
        phases=500,
        launch=stats("launch_ms"),
        zero=stats("zero_ms"),
        sync=stats("sync_ms"),
        patched=stats("launch_ms", patched_nominal),
        gate_reference=gate_pair,
        retry_rejections=retry_interlocks(routes[0], cfg),
        lost_gate_ack={
            key: dict(
                **stats("launch_ms", rows),
                refreshed=sum(int(r["refresh"]) for r in rows),
                min_post_ack_ns=min(r["post_ack_ns"] for r in rows),
            )
            for key, rows in [("original", gate_retries[:500]), ("patched", gate_retries[500:])]
        },
        ack_reordering=True,
        ack_loss_replay=True,
        old_bias_and_covariance=True,
        negative=tests,
        patched_negative=patched_tests,
        cadence=cadence(cfg),
        preempt_after_ack_check=preempt(),
    )
