"""Camera-on-wrist indexed table. Predict hover only; require a fresh, stationary cap for grip."""

from __future__ import annotations
import cmath
from dataclasses import dataclass
import logging
import math
import time

from r1_vision.frustum import FeaturePlane
from r1_vision.kalman_2d import PolarEKF, DwellEstimator
from r1_vision.materials import measure_materials
from r1_vision.top_motion import TopMotion
from r1_vision.motion_guard import Onset, DescentWatch
from r1_vision.turntable_detect import TurntableDetector
from r1_base.link import bits
from .actuators import ready
from .recorder import recorded
from .race_preflight import stationary
from .hand_eye import scanned_model
from .settings import bounded, checked


@dataclass(frozen=True)
class CameraPose:
    lens: object
    feature: FeaturePlane
    center: complex
    pivot: complex
    radial: complex
    ppm: float
    length: float
    rotation: complex
    r: float
    sign: int

    def reference(self, uv, base):
        p = self.lens.point(complex(*uv))
        ray = (p - self.center) / self.ppm - self.pivot
        return base.center + base.ppm * (base.pivot + self.rotation * ray / base.rotation)

    def solve(self, point, cfg):
        d = (point - self.center) / self.ppm - self.pivot
        if abs(d) < 5.0:
            raise ValueError("目标过近")
        x = abs(d) - self.length + bounded(cfg.trims.get("x", 0), -5.0, 5.0, "X 微调")
        lo_x = float(cfg.limits["x"]["min_limit"])
        if lo_x - 5.0 <= x < lo_x:
            x = lo_x
        angle = self.sign * math.degrees(cmath.phase(d / self.radial))
        r = self.r + angle + bounded(cfg.trims.get("r", 0), -3.0, 3.0, "R 微调")
        return (round(checked("x", x, cfg.limits), 2), round(checked("r", r, cfg.limits), 2))


def camera_pose(cfg, view, width=1920):
    scan = cfg.hand_eye_scan
    model = scanned_model(cfg)
    ref = scan["view_pose"]
    z1 = cfg.work_z["turntable_grab_z"]
    ground = cfg.work_z["ground_layer1_z"]
    top = cfg.work_z["ground_layer2_z"] - ground
    plane = FeaturePlane.from_scan(
        scan, top=top, pedestal=z1 - ground, view_delta=view["z"] - ref["z"]
    )
    if not plane:
        raise ValueError("先完成双高度视差标定")
    lens = model._lens.for_size((width, width * 9 // 16))
    k = width / 1920.0
    principal = complex(*plane.principal)
    center = (principal + 0.5 + 0.5j) * k - 0.5 - 0.5j
    feature = FeaturePlane(
        plane.effective, plane.focal * k, plane.depth, (center.real, center.imag), top
    )
    ppm = feature.focal / (feature.depth - feature.effective)
    pivot = (complex(model.u_O, model.v_O) - principal) / model.ppm
    radial = cmath.rect(1.0, model.theta0_rad + model.s_r * math.radians(ref["r"]))
    dx = view["x"] - ref["x"]
    if abs(dx) > 0.5 and scan.get("cam_on_x") is None:
        raise ValueError("缺少相机 X 随动测量")
    if scan.get("cam_on_x"):
        pivot += dx * complex(*scan["x_shift_dir"])
    rotation = cmath.rect(1.0, model.s_r * math.radians(view["r"] - ref["r"]))
    return CameraPose(
        lens, feature, center, pivot, radial, ppm, model.L0_mm, rotation, view["r"], model.s_r
    )


def out_of_order(batch, picks):
    return tuple(picks) != tuple(batch.colors[: len(picks)])


@dataclass(frozen=True)
class Pocket:
    exposure: float
    window: int
    stationary: bool
    point: complex
    phase: float
    goal: dict | None
    expires: float | None


class WindowExpired(TimeoutError):
    """No eligible observation before the current hover deadline."""


def arrival_step(frames, observed, radius, now):
    """Recognize a recent rigid index using all three colour-labelled chords.

    Pair differences remove wrist translation. Require both pre-move
    exposures to support the same event, and a fresh stationary triplet
    afterwards. Never return a pose, a colour, a dwell or a grasp vote.
    """
    if len(frames) != 2 or len(observed) != 3 or not 0.0 < radius < 1.0e4:
        return None
    (ta, a), (tb, b) = frames
    if not (0.005 <= tb - ta <= 0.075 and 0.025 <= now - tb and now - ta <= 0.90):
        return None
    if a.keys() != observed.keys() or b.keys() != observed.keys():
        return None
    keys = sorted(observed)
    length = math.sqrt(3.0) * radius
    rotations = []
    for sample in (a, b):
        angles = []
        for i, k in enumerate(keys):
            j = keys[i - 1]
            first = sample[k] - sample[j]
            last = observed[k] - observed[j]
            if not (
                abs(abs(first) - length) < 0.07 * length
                and abs(abs(last) - length) < 0.07 * length
                and abs(abs(first) - abs(last)) < 0.035 * length
            ):
                return None
            angles.append(cmath.phase(last / first))
        if max(angles) - min(angles) > 0.045:
            return None
        rotations.append(sum(angles) / 3.0)
    x, y = rotations
    if x * y <= 0.0 or not (0.16 <= abs(y) <= 2.30) or not (-0.03 <= abs(x) - abs(y) <= 0.27):
        return None
    return y


def _stopped_wrist(arm, target_z):
    """Confirm rest across a full 100 ms idle encoder poll before lifting.

    STOP can clear MOVING before the motor cache updates. Compare distinct
    MCU reports and host receive times. A changed reading starts a fresh
    interval and never extends the original timeout.
    """
    after = time.monotonic_ns() + 100_000_000
    floor = round(100 * target_z)
    opened = arm.cfg.grip()[2]
    first = previous = None
    samples = low = high = 0

    def settled(row):
        nonlocal first, previous, samples, low, high
        arm.check(row)
        if arm.loaded or row["grip_flags"] & 32:
            raise InterruptedError("否决后夹持状态不明，禁止自动恢复")
        if not stationary(row):
            raise InterruptedError("否决后底盘未静止")
        stamp = row["received_ns"], row["tick_ms"]
        if previous is not None:
            if stamp == previous:
                return False
            elapsed = (stamp[1] - previous[1]) & 0xFFFFFFFF
            if stamp[0] <= previous[0] or not 0 < elapsed < 0x80000000:
                raise InterruptedError("否决后状态时序异常")
            if elapsed > 80 or stamp[0] - previous[0] > 80_000_000:
                first = None
        previous = stamp
        if (
            row["grip_flags"] & 63 != 11
            or abs(row["grip_pos"] - opened) > 14
            or not all(ready(row, k) for k in "zxr")
            or row["sys_flags"] & bits("ARCH_ACT")
        ):
            first = None
            return False
        z = row["z_cmm"]
        if not floor - 250 <= z <= floor + 1950:
            raise InterruptedError("否决后 Z 超出本次短降范围")
        low, high = min(low, z), max(high, z)
        if first is None or high - low > 35:
            first, low, high, samples = stamp, z, z, 1
            return False
        samples += 1
        return (
            samples >= 3
            and stamp[0] - first[0] >= 120_000_000
            and (stamp[1] - first[1]) & 0xFFFFFFFF >= 120
        )

    return arm.link.wait(settled, 0.66, after=after, cancel=arm.cancel)


class PolarPick:
    def __init__(self, arm, camera, *, emit=None, indexed=False, rim_center=None):
        self.indexed = indexed
        self.witnessed_motion = False
        self.arrival = ()
        self.arm, self.cfg, self.cam = arm, arm.cfg, camera
        self.send = emit or (lambda topic, values: None)
        self.z = self.cfg.work_z["turntable_grab_z"]
        self.view = vars(self.cfg.turntable_view)
        self.base = camera_pose(self.cfg, self.view)
        prior = (self.cfg.doc.get("turntable_calibration") or {}).get("rim_px")
        self.rim = TurntableDetector(prior=prior, optics=self.base.lens)
        self.ekf = None
        self.center = None
        self._rim_center = None
        self._rim_circle = None
        self.seq = 0
        self.pockets = {}
        self._seen_stops = {}
        self.harvested = set()
        self.last_contact = None
        self.recorder = getattr(arm, "recorder", None)
        if getattr(arm, "cadence", None) is None:
            arm.cadence = DwellEstimator()
        self._warn_at_ns = 0
        if rim_center is not None:
            r_prior = float(prior[2]) if prior and len(prior) >= 3 else None
            self._init_orbit(float(rim_center[0]), float(rim_center[1]), radius_px=r_prior)

    def _init_orbit(self, cx_px, cy_px, *, radius_px=None):
        self._rim_center = (float(cx_px), float(cy_px))
        if radius_px is not None and float(radius_px) > 50.0:
            self._rim_circle = (float(cx_px), float(cy_px), float(radius_px))
        p = self.base.lens.point(complex(cx_px, cy_px))
        ratio = self.base.feature.depth / (
            self.base.feature.depth - self.base.feature.effective
        )
        self.center = self.base.center + (p - self.base.center) * ratio
        pitch = (self.cfg.doc.get("turntable_calibration") or {}).get("pitch_mm", 200.0)
        radius = bounded(pitch, 80.0, 300.0, "料位节圆直径") * 0.5 * self.base.ppm
        self.ekf = PolarEKF(
            (self.center.real, self.center.imag), radius, cadence=self.arm.cadence
        )

    def _event(self, key, **values):
        if self.recorder:
            self.recorder.event("table", action=key, **values)

    def _solve(self, point):
        if (point - self.center).imag < 0.0:
            return None
        try:
            x, r = self.base.solve(point, self.cfg)
        except ValueError:
            return None
        return dict(x=x, r=r, z=self.z)

    def _remember(self, selected):
        e = self.ekf
        if e.moving:
            self.last_contact = None
            if e.coherent_motion == e.time or e.single_motion == e.time:
                self.witnessed_motion = True
        if e.still_frames == 3:
            self._event("window", window=e.window_id, dwell_s=e.dwell_s, step_rad=e.step_rad)
        for k, (p, _) in selected.items():
            if k in self.harvested or e.last_seen.get(k) != e.time:
                continue
            ang = e.angle(k)
            if e.confirmed(k, 3):
                if not self.witnessed_motion:
                    for pk, (pang, _) in self._seen_stops.items():
                        diff = (ang - pang + math.pi) % (2.0 * math.pi) - math.pi
                        if (pk == k and abs(diff) > 0.25) or (pk != k and abs(diff) < 0.45):
                            self.witnessed_motion = True
                            self._event("arrival_motion", color=k, prev=pk)
                            break
                self._seen_stops[k] = (ang, e.time)
            left = e.remaining(e.time)
            self.pockets[k] = Pocket(
                e.time,
                e.window_id,
                e.confirmed(k),
                p,
                ang,
                self._solve(p),
                None if left is None else left + e.time,
            )

    def _known(self, cid, now):
        sample = self.pockets.get(cid)
        if (
            not sample
            or not sample.stationary
            or not sample.goal
            or not self.ekf
            or self.ekf.moving
            or self.last_contact != sample.window
            or self.ekf.window_id != sample.window
            or not 0 <= now - sample.exposure <= 2.4
            or (sample.expires is not None and sample.expires - now < 0.32)
        ):
            return None
        return sample

    def _upcoming(self, cid):
        # Search the actual signed index sequence in temporal order. May
        # only authorize a hover, even at a previously confirmed location.
        sample = self.pockets.get(cid)
        step = self.ekf.step_rad
        if (
            step is None
            or sample is None
            or not sample.stationary
            or sample.window != self.ekf.window_id
            or sample.exposure != self.ekf.time
        ):
            return None
        for offset in (1, 2, 3):
            point = self.center + cmath.rect(self.ekf.radius, sample.phase + offset * step)
            goal = self._solve(point)
            if goal is not None:
                return goal, point, offset
        return None

    @recorded("wait")
    def _arrival_pair(self):
        # The vehicle has already been released by the wheel gate. When R
        # and Z match the taught view, take two exposures before extending
        # X. A missing calibration, a cropped cap or a duplicate makes this
        # optional observation unusable. The taught view is always visited.
        state = self.arm.check()
        pos = self.arm.pose(state)
        if (
            not stationary(state)
            or not all(ready(state, k) for k in "zxr")
            or abs(pos["r"] - self.view["r"]) > 0.30
            or abs(pos["z"] - self.view["z"]) > 0.35
            or abs(pos["x"] - self.view["x"]) <= 0.5
        ):
            return ()
        try:
            camera = camera_pose(self.cfg, pos)
        except ValueError:
            return ()
        after = time.monotonic_ns()
        seq = self.cam.ring.seq
        pair = []
        for _ in range(2):
            try:
                with self.cam.ring.latest(seq, 0.25) as frame:
                    seq = frame.seq
                    stamp = frame.exposure_ns
                    if (
                        frame.bgr.shape != (1080, 1920, 3)
                        or frame.source != "soe"
                        or stamp <= after
                        or not 0 <= time.monotonic_ns() - stamp <= 115_000_000
                    ):
                        return ()
                    hits = measure_materials(frame.bgr, plane=camera.feature, optics=camera.lens)
            except TimeoutError:
                return ()
            if len(hits) != 3 or len({o.color_id for o in hits}) != 3:
                return ()
            state = self.arm.check()
            if not stationary(state) or not all(ready(state, k) for k in "zxr"):
                raise RuntimeError("转盘预观测期间设备发生运动")
            pair.append(
                (
                    stamp * 1.0e-9,
                    {
                        o.color_id: camera.reference((o.center_x, o.center_y), self.base)
                        for o in hits
                    },
                )
            )
        return tuple(pair)

    def _observe(self, pos, cid, *, seek=False, frames=3, min_still=3):
        state = self.arm.check()
        if not stationary(state) or not all(ready(state, k) for k in "zxr"):
            # Allow a brief settle window after fast Z/X/R hover braking vibration
            # (e.g. a 20-60 ms IMU wz/vx ripple on Mecanum rollers) before aborting.
            try:
                state = self.arm.link.wait(
                    lambda row: stationary(row) and all(ready(row, k) for k in "zxr"),
                    0.30,
                    cancel=self.arm.cancel,
                )
            except TimeoutError:
                s = self.arm.check()
                raise RuntimeError(
                    f"转盘取景时车体或机械臂未停稳"
                    f" (vx={s['vx_mms']} vy={s['vy_mms']} wz={s['wz_cdps']}"
                    f" stat={s['z_stat']}/{s['x_stat']}/{s['r_stat']})"
                ) from None
            self.arm.check(state)
        camera = camera_pose(self.cfg, pos)
        try:
            frame_ctx = self.cam.ring.latest(self.seq, 0.35)
            with frame_ctx as frame:
                self.seq = frame.seq
                if frame.bgr.shape != (1080, 1920, 3) or frame.source != "soe":
                    raise ValueError("转盘取料需要原生 1080p30 和 SOE")
                stamp = frame.exposure_ns
                if (
                    stamp <= getattr(self, "after_ns", 0)
                    or not 0 <= time.monotonic_ns() - stamp <= 115_000_000
                ):
                    return None
                tick = self.arm.link.clock.tick_at(stamp)
                if ((tick - state["tick_ms"] + 2**31) & 0xFFFFFFFF) - 2**31 < -80:
                    return None
                if self.ekf is None:
                    hit = self.rim.detect(frame.bgr)
                    if not hit.detected or not hit.stable:
                        return None
                    self._init_orbit(hit.center_x_px, hit.center_y_px, radius_px=hit.radius_px)
                rim_roi = (
                    self._rim_circle
                    if self._rim_circle is not None
                    and abs(pos["z"] - self.view["z"]) < 3.0
                    and abs(pos["x"] - self.view["x"]) < 3.0
                    and abs(pos["r"] - self.view["r"]) < 3.0
                    else None
                )
                hits = measure_materials(
                    frame.bgr, plane=camera.feature, optics=camera.lens, rim=rim_roi
                )
        except TimeoutError:
            # Recover seamlessly if the wrist USB camera briefly re-enumerated during an arm swing.
            logging.getLogger(__name__).warning("转盘相机帧超时，自动重连主相机")
            self.cam.set_mode(self.cam.mode, force=True)
            self.seq = self.cam.ring.seq
            return None
        self.send(
            "materials",
            dict(
                exposure_ns=stamp,
                color_id=[it.color_id for it in hits],
                x_px=[it.center_x for it in hits],
                y_px=[it.center_y for it in hits],
                radius_px=[it.top_circle.radius for it in hits],
                rms_px=[it.top_circle.rms for it in hits],
            ),
        )
        selected = {}
        ambiguous = set()
        for it in hits:
            if it.color_id in self.harvested:
                continue
            point = camera.reference((it.center_x, it.center_y), self.base)
            if abs(abs(point - self.center) - self.ekf.radius) > 0.18 * self.ekf.radius:
                continue
            if it.color_id in ambiguous:
                continue
            if it.color_id in selected:
                self.pockets.pop(it.color_id, None)
                if it.color_id == cid:
                    now = time.monotonic_ns()
                    if now >= self._warn_at_ns:
                        self._warn_at_ns = now + 1_000_000_000
                        logging.getLogger(__name__).warning("转盘目标色 %s 多目标，跳过此帧", cid)
                    return None
                # A split or reflection must not shift another colour's EKF slot.
                ambiguous.add(it.color_id)
                del selected[it.color_id]
                continue
            selected[it.color_id] = point, it
        observations = {k: (p.real, p.imag) for k, (p, _) in selected.items()}
        if not self.ekf.update(stamp * 1e-9, observations):
            return None
        self._remember(selected)
        if self.arrival:
            now = self.ekf.time
            if self.witnessed_motion or now - self.arrival[0][0] > 0.90:
                self.arrival = ()
            elif len(selected) == 3 and all(self.ekf.confirmed(k, 3) for k in selected):
                step = arrival_step(
                    self.arrival, {k: x for k, (x, _) in selected.items()}, self.ekf.radius, now
                )
                self.arrival = ()
                if step is not None:
                    self.witnessed_motion = True
                    self._event("arrival_motion", step_rad=step)
        self.send(
            "turntable",
            dict(
                exposure_ns=stamp,
                detected=cid in selected,
                cx=self.center.real,
                cy=self.center.imag,
                radius_px=self.ekf.radius,
                phase_rad=self.ekf.angle(cid) if cid in self.ekf.slots else 0.0,
                speed_rad_s=self.ekf.omega,
                target=cid,
                status="停稳" if self.ekf.still_frames >= 3 else "跟踪",
            ),
        )
        if cid not in selected or self.ekf.last_seen.get(cid) != self.ekf.time:
            return None
        point, it = selected[cid]
        predicted = False
        # A first glimpse midway through a stationary dwell provides no
        # lower bound on the time left. In an indexed race, learn the first
        # motion from this visit before committing the wrist. Bench pickups
        # on an intentionally static table use the same live descent veto.
        if self.indexed and not self.witnessed_motion:
            return None
        goal = self._solve(point)
        if not self.ekf.confirmed(cid, frames, min_still=min_still):
            return None
        else:
            left = self.ekf.remaining(time.monotonic())
            short = left is not None and left < 0.32
            if short or goal is None:
                return None
        if goal is None or time.monotonic_ns() - stamp > 145_000_000:
            return None
        return goal, predicted, it, camera, point

    @recorded("wait")
    def _lock(self, pos, cid, deadline, *, seek=False, frames=3, min_still=3):
        after = self.after_ns = time.monotonic_ns()
        self.seq = self.cam.ring.seq
        while time.monotonic() < deadline:
            hit = self._observe(pos, cid, seek=seek, frames=frames, min_still=min_still)
            if hit and self.ekf.time * 1e9 > after:
                return hit
        raise WindowExpired(f"等待指定颜色 {cid} 的可达静止窗口超时")

    @staticmethod
    def _correction(goal, actual):
        dx = abs(round((goal["x"] - actual["x"]) * 100))
        dr = abs(round((goal["r"] - actual["r"]) * 100))
        return dx, dr

    def _verify_hover(self, actual, cid, deadline, expires):
        # 2 consecutive stationary frames (frames=1, min_still=1 -> 2 exposures ~66 ms)
        # suffice at hover since view already confirmed stationary target and
        # DescentWatch independently takes 2 more frames before & during the plunge.
        goal, _, item, cam, pt = self._lock(
            actual, cid, min(deadline, time.monotonic() + 1.10), frames=1, min_still=1
        )
        dx, dr = self._correction(goal, actual)
        # Skip unnecessary micro-trim inside 2.50 mm / 1.20 deg (well inside open jaw width).
        if dx >= 250 or dr >= 120:
            if dx > 400 or dr > 300 or (dr >= 120 and actual["z"] < self.cfg.r_safe_z):
                return None
            try:
                actual = self.arm.trim_hover(goal)
            except ValueError:
                return None
            self._event("trim", color=cid, dx_mm=dx * 0.01, dr_deg=dr * 0.01)
            # One new post-motion exposure is sufficient only if continuous
            # stillness is retained. A long exposure gap resets the filter.
            goal, _, item, cam, pt = self._lock(
                actual, cid, min(deadline, time.monotonic() + 0.65), frames=1, min_still=1
            )
            dx, dr = self._correction(goal, actual)
            if dx > 250 or dr > 120:
                return None
        left = self.ekf.remaining(time.monotonic())
        if expires is not None and left is None:
            left = expires - time.monotonic()
        if left is not None and left < 0.32:
            self._event("skip", color=cid, remaining_s=left)
            return None
        return goal, item, cam, pt

    def _grab_frame(self, pos, *, after_ns=0, timeout=0.35):
        state = self.arm.check()
        if not stationary(state) or not all(ready(state, k) for k in "zxr"):
            try:
                state = self.arm.link.wait(
                    lambda row: stationary(row) and all(ready(row, k) for k in "zxr"),
                    0.30,
                    cancel=self.arm.cancel,
                )
            except TimeoutError:
                s = self.arm.check()
                raise RuntimeError(
                    f"转盘取景时车体或机械臂未停稳"
                    f" (vx={s['vx_mms']} vy={s['vy_mms']} wz={s['wz_cdps']}"
                    f" stat={s['z_stat']}/{s['x_stat']}/{s['r_stat']})"
                ) from None
            self.arm.check(state)
        camera = camera_pose(self.cfg, pos)
        try:
            with self.cam.ring.latest(self.seq, timeout) as frame:
                self.seq = frame.seq
                if frame.bgr.shape != (1080, 1920, 3) or frame.source != "soe":
                    raise ValueError("转盘取料需要原生 1080p30 和 SOE")
                stamp = frame.exposure_ns
                if stamp <= after_ns or not 0 <= time.monotonic_ns() - stamp <= 180_000_000:
                    return None
                if self.ekf is None:
                    hit = self.rim.detect(frame.bgr)
                    if not hit.detected or not hit.stable:
                        return None
                    self._init_orbit(hit.center_x_px, hit.center_y_px, radius_px=hit.radius_px)
                rim_roi = (
                    self._rim_circle
                    if self._rim_circle is not None
                    and abs(pos["z"] - self.view["z"]) < 3.0
                    and abs(pos["x"] - self.view["x"]) < 8.0
                    and abs(pos["r"] - self.view["r"]) < 8.0
                    else None
                )
                hits = measure_materials(
                    frame.bgr, plane=camera.feature, optics=camera.lens, rim=rim_roi
                )
        except TimeoutError:
            logging.getLogger(__name__).warning("转盘相机帧超时，自动重连主相机")
            self.cam.set_mode(self.cam.mode, force=True)
            self.seq = self.cam.ring.seq
            return None
        self.send(
            "materials",
            dict(
                exposure_ns=stamp,
                color_id=[it.color_id for it in hits],
                x_px=[it.center_x for it in hits],
                y_px=[it.center_y for it in hits],
                radius_px=[it.top_circle.radius for it in hits],
                rms_px=[it.top_circle.rms for it in hits],
            ),
        )
        selected = {}
        ambiguous = set()
        for it in hits:
            if it.color_id in self.harvested:
                continue
            point = camera.reference((it.center_x, it.center_y), self.base)
            if abs(abs(point - self.center) - self.ekf.radius) > 0.18 * self.ekf.radius:
                continue
            if it.color_id in ambiguous:
                continue
            if it.color_id in selected:
                ambiguous.add(it.color_id)
                del selected[it.color_id]
                continue
            selected[it.color_id] = (point, it)
        return stamp, camera, selected

    @recorded("wait")
    def _wait_still(self, pos, cid, deadline):
        """gongxun-main below_grab style dwell lock: fast, jitter-tolerant, zero EKF vote wipes."""
        after_ns = time.monotonic_ns()
        self.seq = self.cam.ring.seq
        anchor_pt = None
        anchor_t = 0.0
        prev_pt = None
        prev_t = 0.0
        frames = 0
        first_seen = {}
        still_px = 4.5
        stop_speed_px_s = 22.0
        min_frames = 4
        min_dwell_s = 0.12
        while time.monotonic() < deadline:
            obs = self._grab_frame(pos, after_ns=after_ns)
            if obs is None:
                continue
            stamp, camera, selected = obs
            t_s = stamp * 1.0e-9
            if self.indexed and not self.witnessed_motion:
                for k, (pt, _) in selected.items():
                    if k not in first_seen:
                        first_seen[k] = pt
                    elif abs(pt - first_seen[k]) > 24.0:
                        self.witnessed_motion = True
                        self._event("arrival_motion", color=k)
                        break
            hit = selected.get(cid)
            goal = self._solve(hit[0]) if hit is not None else None
            phase = cmath.phase(hit[0] - self.center) if hit is not None else 0.0
            self.send(
                "turntable",
                dict(
                    exposure_ns=stamp,
                    detected=hit is not None,
                    cx=self.center.real,
                    cy=self.center.imag,
                    radius_px=self.ekf.radius,
                    phase_rad=phase,
                    speed_rad_s=0.0,
                    target=cid,
                    status="停稳" if frames >= min_frames else "跟踪",
                ),
            )
            if hit is None or goal is None or (self.indexed and not self.witnessed_motion):
                anchor_pt = prev_pt = None
                frames = 0
                continue
            pt, it = hit
            dt = (t_s - prev_t) if prev_pt is not None else 0.0
            if (
                anchor_pt is None
                or dt > 0.45
                or abs(pt - anchor_pt) > still_px
                or abs(pt - prev_pt) > max(still_px, stop_speed_px_s * max(dt, 0.02))
            ):
                anchor_pt = pt
                anchor_t = t_s
                frames = 1
            else:
                frames += 1
            prev_pt = pt
            prev_t = t_s
            dwell = t_s - anchor_t
            if frames >= min_frames and dwell >= min_dwell_s:
                if time.monotonic_ns() - stamp <= 180_000_000:
                    return goal, pt, selected, stamp
        raise WindowExpired(f"等待指定颜色 {cid} 的可达静止窗口超时")

    def _verify_after_xr(self, actual, cid, before_pt, before_selected, deadline):
        """gongxun-main DescentCheck: one fresh post-XR exposure at safe Z before direct plunge."""
        after_ns = time.monotonic_ns()
        self.seq = self.cam.ring.seq
        check_end = min(deadline, time.monotonic() + 0.55)
        while time.monotonic() < check_end:
            obs = self._grab_frame(actual, after_ns=after_ns, timeout=0.25)
            if obs is None:
                continue
            stamp, _cam, selected = obs
            if cid in selected:
                pt_after, _ = selected[cid]
                err = abs(pt_after - before_pt)
                if err > 24.0:
                    logging.getLogger(__name__).warning(
                        "after_xr 目标位移过大取消下探 color=%s err=%.1fpx", cid, err
                    )
                    self._event("onset", color=cid, closing=False, reason="after_xr目标移动")
                    return None
                return self._solve(pt_after) or self._solve(before_pt)
            # If target is momentarily occluded, check whether any sibling puck moved.
            for k, (pt_after, _) in selected.items():
                if k in before_selected:
                    err = abs(pt_after - before_selected[k][0])
                    if err > 24.0:
                        logging.getLogger(__name__).warning(
                            "after_xr 转盘已转动取消下探 color=%s sibling=%s err=%.1fpx",
                            cid,
                            k,
                            err,
                        )
                        self._event("onset", color=cid, closing=False, reason="after_xr转盘转动")
                        return None
            return self._solve(before_pt)
        logging.getLogger(__name__).warning("after_xr 缺少新鲜曝光，取消下探 color=%s", cid)
        return None

    def pick(self, cid, *, timeout=38.0, slot=None):
        """Fast gongxun-main strategy: view dwell -> safe-Z X+R -> 1-frame after_xr -> direct plunge."""
        if self.arm.loaded or cid in self.harvested:
            raise RuntimeError("取料前需空爪且目标颜色尚未取走")
        deadline = time.monotonic() + timeout
        self.last_contact = None
        while time.monotonic() < deadline:
            t_loop = time.monotonic()
            pos = self.arm.move(self.view, slot=slot, prestage=slot is not None)
            t_view = time.monotonic()
            goal, before_pt, before_selected, _ = self._wait_still(pos, cid, deadline)
            t_lock = time.monotonic()
            # Move horizontally X+R at safe view Z (always Z up -> R/X -> Z down).
            above = {"z": self.view["z"], "x": goal["x"], "r": goal["r"]}
            if max(self._correction(above, pos)) > 15:
                actual = self.arm.move(above)
            else:
                actual = pos
            t_xr = time.monotonic()
            confirmed_goal = self._verify_after_xr(
                actual, cid, before_pt, before_selected, deadline
            )
            if confirmed_goal is None:
                continue
            t_chk = time.monotonic()
            # If target shifted slightly (2.5-5.0 mm) due to view->above parallax, quick XR trim at safe Z.
            if self._correction(confirmed_goal, actual)[0] > 250 or self._correction(confirmed_goal, actual)[1] > 120:
                actual = self.arm.move({"z": self.view["z"], "x": confirmed_goal["x"], "r": confirmed_goal["r"]})
            goal = confirmed_goal
            # Direct fast vertical plunge from safe Z straight to grab Z (no 18 mm pause / no fragile TopMotion veto).
            self.arm.move({"z": goal["z"]}, axis="z")
            t_plunge = time.monotonic()
            try:
                self.arm.grip("pick")
            except (RuntimeError, TimeoutError) as exc:
                # If the turntable happened to index in the final ~0.1 s of plunge and claw missed,
                # recover cleanly at safe Z and retry on the next stop instead of aborting the match.
                if self.arm.cancel.is_set() or "故障" in str(exc):
                    raise
                logging.getLogger(__name__).warning("转盘合爪未确认(%s)，抬起重试 color=%s", exc, cid)
                self.arm.grip("open")
                self.arm.move({"z": self.view["z"]}, axis="z")
                continue
            t_grip = time.monotonic()
            logging.getLogger(__name__).warning(
                "转盘快抓完成 color=%s view=%.2fs wait=%.2fs xr=%.2fs chk=%.2fs plunge=%.2fs grip=%.2fs (exec=%.2fs)",
                cid,
                t_view - t_loop,
                t_lock - t_view,
                t_xr - t_lock,
                t_chk - t_xr,
                t_plunge - t_chk,
                t_grip - t_plunge,
                t_grip - t_lock,
            )
            self.harvested.add(cid)
            self.pockets.pop(cid, None)
            self._event("picked", color=cid, window=0)
            return goal
        raise TimeoutError("转盘重启，未能再次锁定取料窗口")
