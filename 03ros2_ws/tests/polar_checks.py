"""Project a tilted, distorted V3 wrist camera through the same test_pick as Web.

The image model knows the true pivot and contact. The production detector only
sees MJPEG pixels and the scan obtained by the commissioning workflow.
"""

from __future__ import annotations
from contextlib import contextmanager, ExitStack
from pathlib import Path
import math
import threading
from unittest.mock import patch

import cv2
import numpy as np

import stack_geometry as bench
from stack_replay import cone
from indexed_sensor import vertical
from r1_base.protocol import Frame, Stream
from r1_base.link import Link, TickClock
from r1_mission import polar_pick, stations
from r1_mission.actuators import command, positions
from r1_vision.local_frames import FrameView
from r1_vision import motion_guard
from r1_vision.kalman_2d import PolarEKF


def image(v, raw, cid, angle=0.0, *, work=False):
    a = math.radians(v["r"] - 90.0)

    def point(q):
        return np.array(q) @ np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]) + [
            0.0,
            v["x"],
        ]

    dz = v["z"] - bench.VIEW["z"] - (raw - 6.0)
    table = point([0.0, -300.0])
    target = point([-100.0 * math.sin(angle), -300.0 + 100.0 * math.cos(angle)])
    frame = np.full((1080, 1920, 3), 75, "B")
    curve = bench.render(table + 150.0 * bench.RAYS, 0.0, dz)
    cv2.fillConvexPoly(frame, np.rint(8 * curve).astype("i"), (229, 231, 234), cv2.LINE_AA, 3)
    color = {1: (25.0, 23.0, 192.0), 5: (28.0, 28.0, 28.0), 6: (215.0, 185.0, 121.0)}[cid]
    cone(frame, target, color, dz, 60.0, 5, glint=False)
    frame = cv2.GaussianBlur(frame, (3, 3), 0.5)
    if not work:
        frame = cv2.resize(frame, (1280, 720), interpolation=cv2.INTER_AREA)
    return cv2.imdecode(cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 94])[1], 1)


class Table:
    def __init__(self, rig, raw, cid, *, restart=False):
        self.rig, self.arm, self.link = rig, rig.arm, rig.link
        self.mode = "work"
        self.raw, self.cid = raw, cid
        self.restart = restart
        self.seq, self.now, self.tick = 0, 610_000_000_000, -4
        self.trials, self.recovered, self.hold = 0, 0, 0
        self.cache = {}
        self.clock = self.link.clock = TickClock()
        self.stops = []
        self.post_stop = []
        self.axis_hover = []
        self.topics = []
        self.packets = []
        self.ring = self
        self.cv = threading.Condition()
        self.arm.move = self.move
        self.arm.grip = self.grip
        self.rig.emit = self.emit
        self.rig.main = self
        self.link.wait = self.wait
        self.sender = Link(writer=self.enqueue)
        self.link.stop_arm = self.sender.stop_arm
        self.available = self.used = 0
        self.stop_reason = ""
        self.rig.set_grip(False)
        self.rig.work(self.rig.cfg.edit(doc=dict(turntable_grab_z=raw, turntable_calibration=None)))
        self.set_mode("work")

    def monotonic_ns(self):
        return self.now

    def monotonic(self):
        return self.now * 1e-9

    def emit(self, topic, values):
        cls = {
            "turntable": self.rig.feedback.VisionTurntable,
            "materials": self.rig.feedback.VisionMaterials,
        }[topic]
        cls(**values)
        if topic == "turntable" and values["detected"]:
            assert values["target"] == self.cid
        self.topics.append(topic)

    def set_mode(self, mode):
        self.mode = mode
        self.now += 100_000_000

    def enqueue(self, data):
        (frame,) = Stream().feed(data, self.now)
        assert (
            frame.name == "ARM_CMD"
            and frame.fields()["cmd"] == 4
            and frame.fields()["axis_or_param"] == 0
        )
        assert self.arm.loaded is False
        self.stops.append(self.now)

    def _receipt(self):
        return 610_000_000_000 + self.tick * 20_000_000 + 2_400_000

    def _report(self):
        received = self._receipt()
        t = (0xFFFFFDB0 + self.tick * 20) & 0xFFFFFFFF
        self.clock.update(t, received)
        self.rig.state.update(tick_ms=t, received_ns=received)
        self.tick += 1

    def wait(self, predicate, timeout, *, after=0, cancel=None):
        # The old stub offered exactly one cached dict. Continue the same
        # 50 Hz STATE stream after the camera guard has stopped the short
        # descent. Use Link.wait's strictly-newer rule and original deadline.
        assert self.stops and self.restart
        sent = self.stops[-1]
        assert after >= sent + 100_000_000
        deadline = self.now + round(timeout * 1e9)
        while self._receipt() <= deadline:
            if cancel and cancel.is_set():
                raise InterruptedError("cancelled")
            self.now = max(self.now, self._receipt())
            self._report()
            state = self.rig.state
            if state["received_ns"] <= after:
                continue
            accepted = bool(predicate(state))
            self.post_stop.append(
                [(state["received_ns"] - sent), state["tick_ms"], state["z_cmm"], accepted]
            )
            if accepted:
                assert self.stops and len(self.post_stop) == 7
                assert self.post_stop[-1][0] - self.post_stop[0][0] == 120_000_000
                return state
        raise TimeoutError("no confirmed stationary reports after wrist stop")

    def picture(self, v, angle=0.0):
        key = self.mode, tuple(v[k] for k in "zxr"), angle
        if key not in self.cache:
            self.cache[key] = image(v, self.raw, self.cid, angle, work=self.mode == "work")
        return self.cache[key]

    @contextmanager
    def descent_stream(self, tracker):
        yield self.ring

    @contextmanager
    def latest(self, last, timeout):
        watch = threading.current_thread().name == "r1-wrist"
        if watch:
            with self.cv:
                if not self.cv.wait_for(lambda: self.used < self.available, 0.035):
                    raise TimeoutError("no scheduled exposure")
                img = self.queue[self.used]
        else:
            img = self.picture(positions(self.rig.state))
        self.seq += 1
        assert self.seq > last
        self.now += 33_333_333 if self.mode == "work" else 16_666_667
        while self._receipt() <= self.now:
            self._report()
        yield FrameView(self.seq, self.now - 3_000_000, self.now, "soe", img)
        if watch:
            with self.cv:
                self.used += 1
                self.cv.notify_all()

    def offer(self, number, check):
        with self.cv:
            self.available = number
            self.cv.notify_all()
            assert self.cv.wait_for(lambda: self.used >= number, 0.5)
        check()

    def grip(self, mode, *, watch=None):
        if mode == "pick":
            assert self.used == len(self.queue) and (not self.restart or self.recovered)
            watch()
            self.hold += 1
            self.rig.set_grip(True)
        else:
            assert mode == "open"
            self.rig.set_grip(False)
        return self.rig.state

    def move(self, target, *, axis=None, short=False, watch=None, **kw):
        now = positions(self.rig.state)
        packet = command(self.arm.cfg, target, axis=axis, short=short, loaded=self.arm.loaded)
        msg = Frame("ARM_CMD", 1, packet).fields()
        if short:
            self.trials += 1
            self.packets.append(packet.hex())
            assert abs(now["z"] - self.raw - 18.0) < 0.02 and msg["flags"] & 8
            assert msg["cmd"] == (1 if self.raw + 18 <= self.arm.cfg.r_safe_z else 2)
            for i, z in enumerate(self.depths, 4):
                self.rig.state["z_cmm"] = round(z * 100)
                try:
                    self.offer(i, watch)
                except InterruptedError as exc:
                    self.stop_reason = str(exc)
                    raise
        elif axis == "z" and set(target) == {"z", "x", "r"}:
            # An aligned arm may reach hover with a normal Z-only command.
            # This branch cannot account for the post-veto vertical retreat.
            assert not self.arm.loaded and len(self.stops) == self.recovered
            assert self.mode == "index" and now["z"] >= self.arm.cfg.r_safe_z
            assert abs(target["z"] - self.raw - 18.0) < 0.02 and now["z"] > target["z"]
            residual = [round(100 * (target[k] - now[k])) for k in "xr"]
            assert max(map(abs, residual)) <= 5
            assert msg["cmd"] == 1 and msg["axis_or_param"] == msg["flags"] == 0
            assert msg["x_final_cmm"] == msg["r_final_cdeg"] == 0
            assert msg["z_final_cmm"] == round(100 * target["z"])
            self.axis_hover.append([now["z"], msg["z_final_cmm"], *residual])
        elif axis == "z":
            assert self.restart and len(self.stops) == 1 and not self.arm.loaded
            assert set(target) == {"z"} and target["z"] >= self.arm.cfg.r_safe_z
            self.recovered += 1
        self.now += 310_000_000
        pose = self.rig.move(target, axis=axis)
        if axis == "z":
            assert all(pose[k] == now[k] for k in "xr")
        if self.mode == "index" and abs(pose["z"] - self.raw - 18.0) < 0.02 and not short:
            # Pre-render the shutter sequence so test host load cannot move
            # the virtual encoder faster than the independent watchdog.
            duration, at = vertical(self.raw)
            self.depths = [at(i / 60.0) for i in range(1, math.ceil(duration * 60) + 3)]
            self.queue = [self.picture(pose)] * 3
            for i, z in enumerate(self.depths):
                angle = 0.010 if self.restart and not self.recovered and i >= 3 else 0.0
                self.queue.append(self.picture(dict(pose, z=z), angle))
            self.available, self.used = 3, 0
        return pose

    def play(self, folder):
        with ExitStack() as scope:
            for module in (motion_guard, polar_pick, stations):
                scope.enter_context(patch.object(module, "time", self))
            rim = self.rig.call("calibrate_table", pitch_mm=200.0)
            assert rim["fit_rms_px"] < 2.0
            if self.restart:
                img = self.picture(positions(self.rig.state))
                (Path(folder) / "disk.png").write_bytes(cv2.imencode(".png", img)[1].tobytes())
            got = self.rig.call("test_pick", slot=self.rig.slot, color=self.cid)
        assert self.hold == 1 and not self.arm.loaded and self.mode == "work"
        assert (
            len(self.stops) == self.recovered == int(self.restart)
            and self.trials == 1 + self.recovered
        )
        assert "materials" in self.topics and "turntable" in self.topics
        if self.restart:
            assert "切向运动" in self.stop_reason
        pose = got["target"]
        assert abs(pose["z"] - self.raw) < 0.02
        offset = abs((180.0 + pose["x"]) * np.exp(1j * math.radians(pose["r"] - 90.0)) - 200.0)
        assert offset < 1.2
        return dict(
            height=self.raw,
            color=self.cid,
            moves=self.trials,
            stop=self.stop_reason,
            post_stop=self.post_stop,
            axis_hover=self.axis_hover,
            frames=self.seq,
            recoveries=self.recovered,
            contact_error_mm=float(offset),
            short_drop=self.packets,
            rim=rim["rim_px"],
            fit_rms_px=rim["fit_rms_px"],
            target=pose,
        )


def forecast():
    errors = []
    for direction in (-1.0, 1.0):
        for phase in (0.08, 0.28, 0.58, 0.88):
            ekf = PolarEKF((524.0, 312.0), 215.0)
            best = None
            for i in range(55):
                t = (i + phase) / 60.0
                u = min(1.0, t / 0.55)
                a = direction * (u * u * (3.0 - 2.0 * u) - 1) * math.tau / 3.0
                row = {
                    cid: (
                        524.0 + 215.0 * math.cos(a + j * math.tau / 3),
                        312.0 + 215.0 * math.sin(a + j * math.tau / 3),
                    )
                    for j, cid in enumerate((6, 1, 5))
                }
                assert ekf.update(t, row)
                hit = ekf.stop_prediction(6)
                if hit and 0.35 < t < 0.46:
                    best = dict(lead_s=0.55 - t, error_px=math.dist(hit[1], (739.0, 312.0)))
            assert best and best["error_px"] < 6.0 and ekf.still_frames >= 4
            assert not ekf.update(t, row)
            errors.append(best)
    return errors


def run(rig, folder):
    cases = [
        Table(rig, z, cid, restart=(cid == 1 and z == 40.0)).play(folder)
        for z in (40.0, 89.98)
        for cid in (1, 5, 6)
    ]
    return dict(picks=cases, predictions=forecast())
