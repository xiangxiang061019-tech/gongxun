"""Shared competition and bench station executor. No ROS, hardware or UI dependencies."""

from dataclasses import dataclass
import math
from statistics import median

from .drive_plan import Pose, distance, wrap
from .station_nudge import (
    body_target, displacement, MotionError, safe_target, turntable_limit_x,
    TURNTABLE_PLAN_CLEARANCE_M,
)
from .task_code import parse_task_code

TURNTABLE_RADIAL_MAX_MM = 115.


class CaptureError(MotionError):
    """Camera failure at rest. A checked return may be attempted."""


class NoTarget(CaptureError):
    """Fresh, valid images show no target. Distinct from vision pipeline errors."""


class IncompleteStack(CaptureError):
    """Visible candidates are not an empty, occluded station."""


@dataclass(frozen=True)
class Observation:
    points: tuple
    radius: float
    partial: bool
    stamps: tuple
    ops: tuple = ()


@dataclass(frozen=True)
class Alignment:
    stage: str
    steps: int
    xy_mm: float
    angle_deg: float
    radius: float = 0.
    aligned: bool = True
    fallback: bool = False
    center_px: tuple = ()
    radial_clamped: bool = False
    radial_residual_mm: float = 0.
    lane_residual_mm: float = 0.
    clearance_mm: float = 0.
    ring_pixels: tuple = ()
    true_pose: Pose | None = None
    outer_rings: bool = False


def bounded(value, limit):
    return min(limit, max(-limit, value))


def _median_frame(group, partial, layer="rings"):
    """Return a complete group or discard its worst exposure and refill."""
    n = len(group[0][0])
    result = tuple(tuple(median(f[0][i][j] for f in group)
                         for j in (0, 1)) for i in range(n))
    errors = [max(math.dist(point, center) for point, center in zip(points, result))
              for points, *_ in group]
    worst = max(range(len(group)), key=errors.__getitem__)
    if errors[worst] > (6.0 if layer == "turntable" else 5.5):
        group.pop(worst)
        return None
    return Observation(result, median(f[1] for f in group), partial, tuple(f[2] for f in group),
                       tuple(f[3] for f in group if len(f) > 3))


class _AlignmentSteps:
    """The arm must already be in the bound pose. A fresh fix is spent exactly once."""

    def __init__(self, motion, read_frame, *, event=lambda value: None, restart=None):
        self.motion = motion
        self._frame = read_frame
        self.event = event
        self.last_stamp = 0
        self.moves = 0
        self.seq = []
        self._restart = restart
        self._captured_at = 0
        self.raw_lock = None

    def capture(self, layer, *, count=3, allow_partial=False, static_ops=False, direct=False,
                timeout=10., quick=False):
        from .station_calibration import ordered, finite
        if count not in (3, 4, 5) and not (quick and direct and layer == "rings" and count in (1, 2)):
            raise ValueError("必须采 3 至 5 帧")
        drive = self.motion
        drive.wait()
        # Discard any detector track/history that crossed a motion. Its
        # smoothed centre could otherwise mix moving and static exposures.
        if self._restart and self._captured_at != self.moves:
            self._restart()
            self._captured_at = self.moves
            drive.wait()
        start = after = last_rx = drive.now()
        group = []
        refilling = False
        kind = None
        end = min(start+timeout, drive.deadline)
        recovering = False
        frames = detected = stable = pending = dropped = 0
        detail = ""
        ambiguous = False
        while drive.now() < end:
            ready = drive.observe_static(end)
            t = drive.now()
            if t-last_rx >= 1.20:
                raise CaptureError("连续 1.2 s 无新相机帧，请检查相机和视觉模式")
            if not ready:
                # Any vibration/gap invalidates the entire voting group.
                group.clear()
                refilling = False
                kind = None
                recovering = True
            if recovering:
                # No exposures taken during the recovery window may vote,
                # even if their callbacks arrive after the 120 ms boundary.
                after = t
                recovering = not ready
            obs = self._frame(layer) or {}
            stamp = obs.get("stamp_ns", 0)
            if (obs.get("layer") != layer or not isinstance(stamp, int)
                    or stamp <= self.last_stamp or not start < obs.get("captured", 0.) <= t
                    or not 0. <= t-obs["captured"] < .6):
                drive.sleep(.008)
                continue
            self.last_stamp = stamp
            last_rx = t
            frames += 1
            detail = str(obs.get("detail") or "")[:200]
            detected += bool(obs.get("detected"))
            stable += bool(obs.get("stable"))
            pending += bool(obs.get("detected") and not obs.get("stable"))
            if not ready or obs["captured"] <= after:
                dropped += 1
                drive.sleep(.008)
                continue
            pts = obs.get("centres", ())
            if direct and layer == "stacking" and obs.get("partial"):
                ambiguous = True
            current = "pending"
            if obs.get("detected"):
                if layer == "turntable" and obs.get("partial"):
                    raise CaptureError("转盘圆心观测不完整")
                if obs.get("stable", False):
                    current = "full"
            elif obs.get("partial") and allow_partial:
                current = "partial"
            elif not obs.get("partial"):
                current = "none"
            if kind != current:
                kind = current
                group.clear()
                refilling = False
            if kind == "pending":
                drive.sleep(.008)
                continue
            if kind == "none":
                if direct and layer == "stacking":
                    empty = "未见三个实心物料(候选=0，请确认三环已放好第一层物料)"
                    if pts or detail.startswith("未见完整三件共线物料(候选="):
                        ambiguous = True
                    elif detail and not (detail == empty or detail.startswith(empty+"，")):
                        raise CaptureError("二层视觉诊断异常，禁止 OPS 兜底。"+detail)
                group.append(stamp)
                if len(group) >= count:
                    suffix = f" ({detail})" if detail else ""
                    if direct and layer == "stacking":
                        if detected or pending:
                            raise CaptureError("先前码垛目标未稳定，禁止 OPS 兜底"+suffix)
                        if ambiguous:
                            raise IncompleteStack("码垛出现候选但未形成有效三料"+suffix)
                    raise NoTarget(f"{layer} 连续 {count} 帧未见目标{suffix}")
                continue
            if layer == "turntable" or kind == "partial":
                if len(pts) != 1:
                    raise CaptureError("观测必须包含唯一圆心")
                pts = ((finite(pts[0][0]), finite(pts[0][1])),)
            else:
                pts = ordered(pts)
            radius = finite(obs.get("radius_px", 0.))
            vote = (pts, radius, stamp)
            if static_ops:
                vote += (drive._last.pose,)
            group.append(vote)
            if len(group) >= count:
                result = _median_frame(group, kind == "partial", layer)
                if result is not None:
                    self.event(dict(type="capture", frames=count, layer=layer, partial=result.partial,
                                    stamps_ns=list(result.stamps), pixels=result.points))
                    return result
                # Never cherry-pick one cluster from an alternating track.
                if refilling:
                    group.clear()
                refilling = bool(group)
        if drive.static_reason:
            raise MotionError(drive.static_reason + "，等待停稳超时")
        raise CaptureError(
            f"目标不稳定，未能取得连续静态视觉帧 (elapsed={drive.now()-start:.2f} s, "
            f"frames={frames}, detected={detected}, stable={stable}, pending={pending}, "
            f"discarded={dropped}, detail={detail})")

    def go(self, target, label, *, exact=False, interrupt=lambda: False, speed=.12,
           calibration: bool = False):
        start = self.motion.wait()
        before = self.motion.now()
        # New close-in docks have a 20 mm apron. Plan a slower final
        # approach, retaining the original nudge controller and stop checks.
        field = getattr(self.motion, "field", None)
        if (getattr(field, "layout", None) and field.clearance(target) < .040
                and field.clearance(start) > field.clearance(target)+.001):
            speed = min(speed, .013 if exact else .024)
        result = self.motion.move(target, exact=exact, interrupt=interrupt, speed=speed,
                                  calibration=calibration)
        self.moves += 1
        log = dict(type="move", action=label, step=self.moves,
                   requested=displacement(start, target), actual=displacement(start, result),
                   seconds=round(self.motion.now()-before, 3),
                   min_clearance_mm=round(self.motion.minimum_clearance*1000, 3))
        self.seq.append(log)
        self.event(log)
        return result

    def _observe(self, profile, mapping):
        frame = self.capture(profile, allow_partial=profile == "rings")
        if profile == "turntable":
            if frame.radius <= 0 or (mapping.radius > 0 and
                    not .78 <= frame.radius/mapping.radius <= 1.22):
                raise MotionError("转盘半径与基准不符，请检查物距")
        return frame

    def _search_disk(self, pose, goal, nominal, mapping):
        # A moving image may request a stop, never a displacement or a
        # success. Measure the centre afresh at rest to avoid skipping a
        # disk halfway between the discrete search points.
        start = last_rx = self.motion.now()
        stamp = self.last_stamp
        hits = 0

        def visible():
            nonlocal last_rx, stamp, hits
            now = self.motion.now()
            if now-last_rx >= .6:
                raise MotionError("寻盘时连续 0.6 s 无新相机帧")
            obs = self._frame("turntable") or {}
            new = obs.get("stamp_ns", 0)
            if (obs.get("layer") != "turntable" or not isinstance(new, int)
                    or new <= stamp or not max(start, now-.6) < obs.get("captured", 0.) <= now):
                return False
            last_rx, stamp = now, new
            radius = obs.get("radius_px", 0.)
            good = obs.get("detected") and radius > 0. and (
                not mapping.radius or .78 <= radius/mapping.radius <= 1.22)
            hits = hits+1 if good else 0
            return hits >= 2

        dy = bounded(goal-pose.y, .119)
        self.go(Pose(pose.x, pose.y+dy, nominal.yaw), "沿车道寻盘", speed=.085,
                exact=True, interrupt=visible)

    def align(self, stage, mapping, nominal):
        """Evaluate after every move including the last. Never trust an unverified stop."""
        from .station_calibration import dot, profile, pixel_motion
        layer = profile(stage)
        if layer != mapping.layer:
            raise MotionError("标定与工位不一致")
        first = self.moves
        quick = layer == "turntable" and self.raw_lock is not None
        max_steps = 2 if quick else 4
        partial_used = found = False
        search = iter(round(nominal.y+u, 6) for u in (-.100, .018, .100))
        radius = 0.
        while True:
            steps = self.moves-first
            pose = self.motion.wait()
            try:
                frame = self._observe(layer, mapping)
            except NoTarget as miss:
                if layer != "turntable" or found or steps >= max_steps:
                    raise
                goal = next(search, None)
                if goal is None:
                    raise NoTarget(f"沿车道搜索后仍未见转盘 ({miss})") from miss
                # A single nominal offset as large as 200 mm is split into
                # short measured steps. Search never advances toward the wall.
                self._search_disk(pose, goal, nominal, mapping)
                continue
            pose = self.motion.wait()
            if frame.partial:
                if partial_used or steps >= 4:
                    raise NoTarget("局部环恢复后仍缺少完整三环")
                dx, dy = (frame.points[0][i]-mapping.ref[i] for i in (0, 1))
                lane, _ = dot(pixel_motion(mapping.affine, mapping.matrix), (dx, dy))
                if abs(lane) < 1.:
                    raise NoTarget("局部环不足以确定车道恢复方向")
                self.go(body_target(pose, bounded(lane, 40.)), "边环出画，沿车道恢复")
                partial_used = True
                continue
            found = True
            x, y, yaw = mapping.correction(frame.points)
            if layer == "turntable":
                # A circle carries no yaw information.
                yaw = math.degrees(wrap(nominal.yaw-pose.yaw))
                radius = frame.radius
                field = self.motion.field
                measured = body_target(pose, x, y)
                radial = (measured.x-pose.x)*1000.
                lane = (measured.y-pose.y)*1000.
                limit = turntable_limit_x(field, pose.yaw)
                clamped = radial > 0. and measured.x > limit
            xy = math.hypot(x, y)
            self.event(dict(type="residual", step=steps, ex=x, ey=y, eyaw=yaw,
                            position_error_mm=xy, angle_error_deg=yaw))
            if quick:
                gap = field.clearance(pose)
                if not math.isfinite(gap) or gap < TURNTABLE_PLAN_CLEARANCE_M:
                    raise MotionError(f"转盘实测静态净空 {gap*1000:.2f} mm 不足 14 mm")
                reachable = mapping.radius > 0. and self.raw_lock(frame)
                if xy <= 35. and abs(yaw) <= .8 and reachable:
                    self.event(dict(type="raw_direct_lock", steps=steps, residual_mm=xy,
                                    clearance_mm=gap*1000.))
                    return Alignment(stage, steps, xy, abs(yaw), radius, center_px=frame.points[0],
                                     clearance_mm=gap*1000.)
            if layer == "turntable" and clamped and radial > TURNTABLE_RADIAL_MAX_MM+1e-9:
                raise MotionError(f"转盘径向偏差过大（{radial:.1f} mm）且受地图净空限制，"
                                  "请核对地图转盘坐标或重设转盘基准")
            if xy <= mapping.tolerance and abs(yaw) <= (.8 if layer == "turntable" else .4):
                if quick and not reachable:
                    raise MotionError("转盘已对准但 3D 抓区不可达，禁止锁定")
                return Alignment(stage, steps, xy, abs(yaw), radius,
                                 center_px=frame.points[0] if layer == "turntable" else (),
                                 ring_pixels=tuple(frame.points) if layer != "turntable" else ())
            # A projected goal alone is not evidence that the chassis reached it.
            # Only a new settled full-circle observation at the limit can finish.
            if (layer == "turntable" and clamped and limit-pose.x <= .0025
                    and abs(lane) <= min(4., mapping.tolerance)+1e-9 and abs(yaw) <= .8):
                clearance = field.clearance(pose)
                if clearance < TURNTABLE_PLAN_CLEARANCE_M:
                    raise MotionError(f"转盘实测静态净空 {clearance*1000:.2f} mm 不足 14 mm")
                if quick and not reachable:
                    raise MotionError("转盘限幅位的 3D 抓区不可达，禁止锁定")
                if frame.partial or not mapping.radius > 0. or radius <= 20.:
                    raise MotionError("转盘限幅对准缺少有效圆心或基准半径")
                return Alignment(stage, steps, xy, abs(yaw), radius,
                                 center_px=frame.points[0], radial_clamped=True,
                                 radial_residual_mm=radial, lane_residual_mm=lane,
                                 clearance_mm=clearance*1000.)
            if steps >= max_steps:
                limit_text = "两步" if quick else "四步"
                raise MotionError(f"{stage} {limit_text}后残差 {xy:.2f} mm / {yaw:+.2f}°，禁止抓放")
            if abs(yaw) > (1.2 if layer != "turntable" else .8):
                goal = body_target(pose, yaw_deg=bounded(yaw, 8.))
                action = "先转正"
            elif layer == "turntable":
                # Limit each component in the map frame. A radial cap must not
                # shorten the correction along the lane or change its heading.
                tx = pose.x+bounded(measured.x-pose.x, .080)
                ty = pose.y+bounded(measured.y-pose.y, .120)
                requested = Pose(nominal.x+max(-.055, min(.120, tx-nominal.x)),
                                 min(nominal.y+.139, max(nominal.y-.139, ty)), nominal.yaw)
                goal = safe_target(field, pose, requested, turntable=True)
                action = "转盘圆心对准"
            else:
                scale = min(1., 80./max(xy, 1e-6))
                goal = body_target(pose, x*scale, y*scale, yaw)
                action = "三环对准"
            # A saved legacy mapping can specify a tighter final tolerance.
            # Do not spend four attempts issuing a zero-distance correction.
            self.motion.precision_finish = mapping.tolerance < 2.
            try:
                self.go(goal, action, speed=.10)
            finally:
                self.motion.precision_finish = False

    def search_qr(self, nominal, read_code, timeout):
        drive = self.motion
        old_deadline = drive.deadline
        drive.deadline = min(old_deadline, drive.now()+timeout)
        y = drive.wait().y
        value = None

        def confirmed():
            nonlocal value
            text = read_code()
            if text:
                try:
                    parse_task_code(text)
                except ValueError:
                    return False
                value = text
            return bool(value)

        def observe(seconds):
            until = drive.now()+seconds
            while drive.now() < until:
                if not drive.observe_static(until):
                    drive.sleep(.01)
                    continue
                if confirmed():
                    return True
                drive.sleep(.01)
            if drive.static_reason:
                raise MotionError(drive.static_reason + "，等待停稳超时")
            return False

        try:
            if not observe(.8):
                for offset in (-.100, .010, .100):
                    x = round(nominal.x+offset, 6)
                    if confirmed():
                        break
                    # Allow three independent decodes across a narrow scan
                    # window even with a 25 Hz camera and 55 ms decoder gate.
                    self.go(Pose(x, y, nominal.yaw), "沿车道扫码", exact=True,
                            speed=.060, interrupt=confirmed)
                    if value or observe(.8):
                        break
            drive.wait()
            if not value:
                raise NoTarget("二维码搜索结束，未取得合法四组任务码")
            return value
        finally:
            drive.stop()
            drive.deadline = old_deadline

    def recenter(self, nominal):
        """After retraction, undo random offsets without touching the global TF."""
        pose = self.motion.wait()
        if (distance(pose, nominal) <= .012 and
                abs(wrap(nominal.yaw-pose.yaw)) <= math.radians(1.5)):
            return
        # First retract a radial correction, then go back along the lane.
        if abs(nominal.yaw) > 1. and abs(nominal.x-pose.x) > .001:
            pose = self.go(Pose(nominal.x, pose.y, nominal.yaw), "离站径向回正",
                           exact=True, speed=.07)
        while distance(pose, nominal) > .120:
            f = .115/distance(pose, nominal)
            pose = self.go(Pose(pose.x+f*(nominal.x-pose.x), pose.y+f*(nominal.y-pose.y),
                                nominal.yaw), "离站沿车道回正", exact=True)
        pose = self.go(nominal, "离站回到标称点", exact=True)
        if (distance(pose, nominal) > .012 or
                abs(wrap(nominal.yaw-pose.yaw)) > math.radians(1.5)):
            raise MotionError("未回到标称出发点，禁止上传高速轨迹")


class LookAndMoveAligner(_AlignmentSteps):
    """Recover the lane before asking the radial step to retain its Y."""

    def recenter(self, nominal):
        if getattr(self.motion, "turntable", False) or abs(nominal.yaw) > 1.:
            pose = self.motion.wait()
            if abs(pose.y-nominal.y) > .138:
                # The longest lane recovery is 155 mm, within the 165 mm
                # single-step limit. Pull a simultaneous negative X drift
                # inside the ordinary envelope instead of carrying it along.
                x = max(pose.x, nominal.x-.052)
                self.go(Pose(x, nominal.y, nominal.yaw), "离站先回车道",
                        exact=True, speed=.12)
        return super().recenter(nominal)
