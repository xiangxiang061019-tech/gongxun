"""Indexed fixture for live_match. Only optical measurement and ROI sampling
are synthetic. Feed actual PolarPick and PolarEKF on the same virtual clock
as the two controllers. The measured near pocket is 200 mm from the pivot.
"""

from __future__ import annotations

import cmath
from contextlib import contextmanager, ExitStack, nullcontext
import math
from types import SimpleNamespace as NS
from unittest.mock import patch

from r1_mission import polar_pick as pick
from match_replay import PERIOD, SPIN, COLORS


class Descent:
    """A virtual ROI stream sampled at 60 Hz. Never authorize a moving contact."""

    def __init__(self, scene, onset):
        self.scene = scene
        self.onset = onset

    def __enter__(self):
        self.next = self.scene.link.ms
        self.scene.link.advance(50)
        self.check()
        return self

    def __exit__(self, exc, *_):
        if exc is None:
            self.check()

    def check(self):
        while self.next + 1000 / 60 <= self.scene.link.ms + 1.0e-7:
            self.next += 1000 / 60
            current = round(self.next)
            stamp = current - 3
            frame = NS(
                exposure_ns=stamp * 1000000,
                source="soe",
                bgr=NS(shape=self.scene.shape, soe=(stamp - self.scene.work.start_ms) * 0.001),
                origin=(0, 0),
            )
            if self.onset.process(frame, current * 1000000):
                raise InterruptedError(self.onset.trigger.reason)


class WristScene:
    def __init__(self, w, batch):
        self.work, self.link = w, w.link
        self.ring = self
        self.seq = 0
        self.remaining = list(batch.colors)
        self.center = 640 + 360j
        self.pose = pick.CameraPose(
            NS(point=lambda p: p),
            NS(depth=300.0, effective=0.0, top=60.0),
            self.center,
            (2470.0 - w.dock - 35) * 1j,
            -1j,
            2.0,
            180.0,
            1.0,
            90.0,
            1,
        )
        self.link.clock.tick_at = (
            lambda t: (self.link.state["tick_ms"] + round(t / 1e6) - self.link.ms) & 0xFFFFFFFF
        )
        self.shape = (120, 120, 3)
        self.state = [0] * 8
        self.chords = 60
        self.count = 0

    def angle(self, ts):
        age = ts - self.work.origin
        n = math.floor(age / PERIOD)
        u = min(1.0, (age - n * PERIOD) / SPIN)
        return math.pi / 2 + (n - 1 + u * u * (3 - 2 * u)) * math.tau / 3

    def at(self, color, ts):
        return self.center + cmath.rect(200.0, self.angle(ts) - COLORS.index(color) * math.tau / 3)

    def sample(self, bgr):
        # The synthetic top moves through its true index angle.
        t = bgr.soe
        delta = self.angle(t) - self.anchor
        if getattr(self, "veto_at", None) is not None and t >= self.veto_at:
            self.work.veto_observed = (self.link.ms, self.link.data[9], t)
            self.veto_at = None
            return 6.0, 0.0
        return 200.0 * math.sin(delta), 200.0 * (1.0 - math.cos(delta))

    def chord(self, bgr):
        return None

    @contextmanager
    def latest(self, seq, timeout):
        assert seq == self.seq
        dt = (17, 17, 16)[seq % 3]
        self.link.advance(dt)
        self.seq += 1
        self.sample_time = self.work.t - 0.003
        yield NS(
            seq=self.seq,
            source="soe",
            bgr=NS(shape=(720, 1280, 3)),
            exposure_ns=self.link.monotonic_ns() - 3_000_000,
        )

    def detect(self, *a, **kw):
        items = []
        for color in self.remaining:
            p = self.at(color, self.sample_time)
            items.append(
                NS(
                    color_id=color,
                    center_x=p.real,
                    center_y=p.imag,
                    top_circle=NS(native=(p.real, p.imag), radius=30.0, rms=0.1),
                )
            )
        return items

    def reset(self):
        pass

    def descent_stream(self, tracker):
        self.anchor = self.angle(self.sample_time)
        if getattr(self.work, "veto_ms", None) is not None:
            self.veto_at = self.work.t + self.work.veto_ms * 0.001
            self.work.veto_ms = None
        return nullcontext(self)

    def pick(self, color):
        assert color == self.remaining[0]
        with ExitStack() as context:
            for k, v in dict(
                time=self.link,
                camera_pose=lambda *a: self.pose,
                measure_materials=self.detect,
                TopMotion=lambda *a: self,
                DescentWatch=Descent,
                TurntableDetector=lambda **kw: NS(
                    detect=lambda b: NS(
                        detected=True, stable=True, center_x_px=640.0, center_y_px=360.0
                    ),
                    reset=self.reset,
                ),
            ).items():
                context.enter_context(patch.object(pick, k, v))
            if not self.count:
                self.picker = pick.PolarPick(self.work.arm, self, indexed=True)
            self.picker.pick(color)
        assert self.work.arm.loaded
        self.remaining.pop(0)
        self.work.observed.append(color)
        self.count += 1
