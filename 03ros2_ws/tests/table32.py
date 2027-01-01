"""Independent angle sequences and a two-reachable-slot wrist exercise.

The latter uses synthetic, already rectified measurements. The real MJPEG
detector and asynchronous veto are exercised separately in polar_checks.
"""

import cmath
from contextlib import contextmanager, ExitStack, nullcontext
import math
from types import SimpleNamespace as NS
from unittest.mock import patch

from r1_base.link import bits
from r1_mission import polar_pick as pick
from r1_vision.kalman_2d import PolarEKF
from link_replay import settings
from r1_mission.race_preflight import WHEELS


def rhythm(sign):
    e = PolarEKF((0.0, 0.0), 215.0)

    def step(i, single=False):
        n, m = divmod(i, 144)
        u = min(1.0, m / 36)
        a = sign * (n + u * u * (3.0 - 2.0 * u)) * math.tau / 3.0
        observed = {
            k: cmath.rect(215.0, a + k * math.tau / 3.0) for k in ((1,) if single else (1, 5, 6))
        }
        return e.update(i / 60.0, {k: (p.real, p.imag) for k, p in observed.items()})

    for i in range(4 * 144):
        assert step(i)
        if i == 3 * 144 + 48:
            assert e.remaining(i / 60.0) > 1.5
        if i == 3 * 144 + 132:
            late = e.remaining(i / 60.0)
            assert 0 < late < 0.32
    assert e.confirmed(6) and abs(e.dwell_s - 1.8) < 0.03
    assert abs(e.step_rad - sign * math.tau / 3) < 1.0e-6
    result = dict(window=e.window_id, dwell_s=e.dwell_s, step_rad=e.step_rad, late_s=late)
    assert not step(i)  # duplicate SOE
    assert step(i + 40) and not e.confirmed(1)
    assert e.remaining((i + 40) / 60.0) is None and len(e.cadence.samples) == 2
    for j in range(i + 41, i + 340):
        assert step(j, True)
    assert len(e.cadence.samples) == 2  # one-colour jitter cannot teach a period
    e.cadence.complete(1.05, -e.step_rad)
    assert e.dwell_s is None and e.step_rad is None
    return result


class Table:
    def __init__(self, folder):
        self.cfg = settings(folder, height=89.98)
        self.ring = self
        self.seq = 0
        self.now = 200_000_000_000
        self.center = 640 + 360j
        self.pose = pick.CameraPose(
            NS(point=lambda p: p),
            NS(depth=300.0, effective=0.0, top=60.0),
            self.center,
            245j,
            -1j,
            2.0,
            180.0,
            1.0,
            90.0,
            1,
        )
        self.link = NS(clock=NS(tick_at=lambda t: int(t // 1000000)), stop_arm=None)
        self.loaded = False
        self.wide = self.trim = self.contacts = 0
        self.position = None
        self.bias = False
        self.missing = False
        self.recorder = self
        self.clock = self.monotonic_ns
        self.wait_s = 0.0
        self.events = []
        self.colors = (1, 5, 6)
        self.points = {
            k: self.center + cmath.rect(200.0, math.radians(a))
            for k, a in zip(self.colors, (30, 150, 270))
        }
        self.view = vars(self.cfg.turntable_view)

    def interval(self, kind, start, end):
        assert kind == "wait" and end >= start
        self.wait_s += (end - start) * 1.0e-9

    def event(self, key, **data):
        self.events.append(data["action"])

    def monotonic_ns(self):
        return self.now

    def monotonic(self):
        return self.now * 1e-9

    def check(self):
        return dict(
            sys_flags=bits("STOPPED"),
            vx_mms=0,
            vy_mms=0,
            wz_cdps=0,
            traj_state=0,
            tick_ms=self.now // 1000000,
            grip_flags=11,
            z_stat=18,
            x_stat=18,
            r_stat=18,
            z_fault=0,
            x_fault=0,
            r_fault=0,
            **{k: 0 for k in WHEELS},
        )

    def move(self, goal):
        self.wide += int(goal == self.view)
        self.position = dict(goal)
        if self.bias and goal != self.view:
            self.position["x"] += 1.2
            self.position["r"] -= 0.65
        self.now += 365000000
        return dict(self.position)

    def trim_hover(self, goal):
        assert self.position["z"] == goal["z"] + 18.0 and self.bias and not self.loaded
        self.bias = False
        self.trim += 1
        self.now += 120000000
        self.position = dict(goal, z=goal["z"] + 18.0)
        return dict(self.position)

    @contextmanager
    def latest(self, seq, timeout):
        assert self.seq == seq
        self.now += 16_666_667
        self.seq += 1
        yield NS(
            seq=self.seq, bgr=NS(shape=(720, 1280, 3)), source="soe", exposure_ns=self.now - 3000000
        )

    def detect(self, *a, **kw):
        colors = (
            self.colors if self.position == self.view else (() if self.missing else self.colors[:1])
        )
        return [
            NS(
                color_id=k,
                center_x=self.points[k].real,
                center_y=self.points[k].imag,
                top_circle=NS(
                    native=(self.points[k].real, self.points[k].imag), radius=30.0, rms=0.1
                ),
            )
            for k in colors
        ]

    def descent_stream(self, *a):
        return nullcontext(self)

    def descend(self, goal, watch):
        assert self.position == dict(goal, z=goal["z"] + 18.0) and not self.missing
        self.contacts += 1
        self.now += 175000000

    def grip(self, mode, watch):
        assert mode == "pick" and not self.loaded
        self.loaded = True
        self.colors = self.colors[1:]

    def trial(self):
        with ExitStack() as context:
            for k, v in dict(
                time=self,
                camera_pose=lambda *a: self.pose,
                measure_materials=self.detect,
                TopMotion=lambda *a: None,
                DescentWatch=lambda *a: nullcontext(NS(check=lambda: None)),
                TurntableDetector=lambda **kw: NS(
                    detect=lambda b: NS(
                        detected=True, stable=True, center_x_px=640.0, center_y_px=360.0
                    )
                ),
            ).items():
                context.enter_context(patch.object(pick, k, v))
            w = pick.PolarPick(self, self)
            w.pick(1)
            assert self.loaded and self.contacts == 1 and self.wide == 1
            assert (
                set(w.pockets) == {5, 6}
                and w.pockets[5].goal is not None
                and w.pockets[6].goal is None
            )
            self.loaded = False
            self.now += 1430000000
            assert not w._known(6, self.monotonic()) and not w._known(5, self.monotonic() + 3.0)
            assert w._known(5, self.monotonic())
            self.bias = True
            w.pick(5)
            assert self.wide == 1 and self.loaded and self.contacts == 2 and self.trim == 1
            assert self.events.count("same_hover") == 1 and self.events.count("picked") == 2
            # A predicted point, even when reachable, cannot authorize a grip.
            self.loaded = False
            self.missing = True
            try:
                w.pick(6, timeout=0.9)
            except TimeoutError:
                pass
            else:
                raise AssertionError("far side accepted")
            assert self.contacts == 2 and not self.loaded and self.wait_s > 0.0
            return dict(
                reachable_center_mm=245,
                confirmed=self.contacts,
                wide_before_second=1,
                trimmed=self.trim,
                events=self.events,
                frames=self.seq,
            )


def one_track():
    counts = []
    for sign in (-1, 1):
        e = PolarEKF((0.0, 0.0), 215.0)

        def emit(i, theta):
            z = cmath.rect(215.0, theta)
            assert e.update(i / 60.0, {5: (z.real, z.imag)})

        for i in range(18):
            emit(i, 0.02 * (-1) ** i)
            assert e.single_motion is None
        for i in range(18, 30):
            emit(i, sign * 0.044 * (i - 18))
        assert e.single_motion == e.time and not e.confirmed(5)
        for i in range(30, 37):
            emit(i, sign * 0.044 * 11.0)
        assert e.confirmed(5) and e.coherent_motion is None
        assert not e.cadence.samples and e.remaining(e.time) is None
        counts.append(e.single_motion)
    return dict(directions=len(counts), jitter_denied=True, trained_samples=0)


def arrival():
    # All orientations, both index directions, independent image offsets.
    # No trigger on a stale/duplicate exposure, a swapped label, a mirror,
    # uniform scale, a changed triangle or just a rigid X translation.
    def triplet(theta, offset):
        return {k: offset + cmath.rect(200.0, theta + (k - 1) * math.tau / 3) for k in (1, 2, 3)}

    accepted = denied = 0
    for degree in range(0, 360, 3):
        t = math.radians(degree)
        for sign in (-1, 1):
            a = triplet(t, 635 + 410j)
            b = triplet(t + 0.08 * sign, 639 + 405j)
            c = triplet(t + 0.51 * sign, 640 + 360j)
            pair = ((0.01, a), (0.027, b))
            step = pick.arrival_step(pair, c, 200.0, 0.61)
            assert abs(step - 0.43 * sign) < 1.0e-6
            accepted += 1
            cases = [
                (pair, c, 200.0, 0.98),
                (((0.027, a), (0.027, b)), c, 200.0, 0.65),
                (pair, {1: c[1], 2: c[3], 3: c[2]}, 200.0, 0.62),
                (pair, {1: c[1], 2: c[2]}, 200.0, 0.62),
                (pair, c, 180.0, 0.62),
                (pair, {k: p + 22j for k, p in b.items()}, 200.0, 0.62),
                (pair, {**c, 2: c[2] + 42 + 70j}, 200.0, 0.62),
                (pair, {k: z.conjugate() for k, z in c.items()}, 200.0, 0.62),
                (pair, {**c, 1: complex(float("nan"), 0)}, 200.0, 0.62),
                (pair, {**b, 3: c[3]}, 200.0, 0.62),
                (pair, {k: p * 1.05 for k, p in c.items()}, 200.0, 0.62),
                (((0.01, c), (0.027, b)), c, 200.0, 0.63),
            ]
            for args in cases:
                assert pick.arrival_step(*args) is None, (degree, sign, args)
                denied += 1
    return dict(accepted=accepted, denied=denied)


def run(folder):
    import cadence32

    return dict(
        noise=cadence32.run(folder),
        arrival=arrival(),
        single=one_track(),
        cadence=[rhythm(s) for s in (-1, 1)],
        same_window=Table(folder).trial(),
    )
