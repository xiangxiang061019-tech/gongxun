"""Stopped-camera work at a fixed station. Pixels always refer to their own exposure."""

from __future__ import annotations
from dataclasses import replace
from collections import deque
import numpy as np
from r1_base.link import bits
import math
import time

from r1_vision.frustum import FeaturePlane
from r1_vision.ring_detect import RingStationDetector, direct_axes, load_ring_cfg
from r1_vision.stacked_tops import top_triplet
from .camera_ops_extrinsic import (
    active,
    register,
    ground_pixels,
    stack_view_delta,
    principal_point,
    register_ground,
    map_rings,
)
from .drive import MAX_NUDGE_MM, running_safe
from .geometry import Pose, displacement
from .spline import wrap
from .race_preflight import stationary
from .actuators import ready
from .recorder import recorded
from .ring_assist import RingTarget, check_envelope, check_shift
from .station_calibration import view_pose


def fused_centers(samples, rms):
    """Four independent simultaneous triplets. Reject a bad exposure as a unit."""
    xy = np.asarray(samples, dtype=float)
    noise = np.asarray(rms, dtype=float)
    if (
        xy.shape != (4, 3, 2)
        or noise.shape != (4, 3)
        or not np.isfinite(xy).all()
        or not np.isfinite(noise).all()
        or (noise < 0.0).any()
    ):
        raise ValueError("四帧圆心或 RMS 无效")
    offset = np.linalg.norm(xy - np.median(xy, axis=0), axis=-1)
    med = np.median(offset, axis=0)
    mad = np.median(abs(offset - med), axis=0)
    keep = (offset <= np.maximum(0.35, med + 3.0 * 1.4826 * mad)).all(axis=1)
    if int(keep.sum()) < 3:
        raise ValueError("四帧观测缺少三个共同内点")
    valid = xy[keep]
    span = float(np.linalg.norm(valid[:, None] - valid[None, :], axis=-1).max())
    std = float(np.linalg.norm(np.std(valid, axis=0), axis=-1).max())
    if not span < 1.4 or not std < 0.55:
        raise ValueError("帧间抖动超限，请检查光照与停稳状态")
    weights = 1.0 / np.maximum(noise[keep], 0.05) ** 2
    mean = np.sum(valid * weights[..., None], axis=0) / weights.sum(axis=0)[:, None]
    result = tuple(tuple(map(float, pt)) for pt in mean)
    return result, dict(
        inliers=int(keep.sum()),
        rejected=np.flatnonzero(~keep).tolist(),
        span_px=span,
        std_px=std,
        rms_px=float(np.sqrt(np.mean(noise[keep] ** 2))),
        max_fit_px=float(noise[keep].max()),
    )


class FourExposures:
    def __init__(self):
        self.rows = deque(maxlen=4)

    def push(self, frame, points, rms, key):
        if self.rows:
            seq, t, _, _, old = self.rows[-1]
            step = (frame.seq - seq) & 0xFFFFFFFF
            # Allow 1..3 seq steps so concurrent Web UI FrameRing leases (+2)
            # or >33 ms RK3588 frames do not reset stationary 4-frame fusion,
            # while still rejecting duplicates, key changes, and long gaps.
            if (
                not 1 <= step <= 3
                or key != old
                or not 0 < frame.exposure_ns - t < 220_000_000
                or frame.exposure_ns - self.rows[0][1] > 650_000_000
            ):
                self.rows.clear()
        self.rows.append((frame.seq, frame.exposure_ns, points, rms, key))
        if len(self.rows) < 4:
            return None, "正在采集四帧圆心"
        try:
            centers, info = fused_centers([r[2] for r in self.rows], [r[3] for r in self.rows])
        except ValueError as exc:
            return None, str(exc)
        info.update(window_ms=(frame.exposure_ns - self.rows[0][1]) * 1.0e-6, frames=4)
        return centers, info


def exposure_safe(state):
    return (
        stationary(state)
        and not state["sys_flags"] & bits("ARCH_ACT")
        and not any(state[k + "_stat"] & 32 for k in "zxr")
    )


def frame_after(camera, check, process, *, seconds=2.5):
    """No cross-mode cache or pre-motion exposure. Return plain numeric measurements only."""
    start = time.monotonic_ns()
    seq = camera.ring.seq
    reason = "无有效图像"
    timeouts = 0
    reconnected = False

    def settled_ok(state):
        if exposure_safe(state):
            return True
        if state.get("traj_state") == 3:
            return False
        t_end = time.monotonic() + 0.40
        while time.monotonic() < t_end:
            time.sleep(0.02)
            if exposure_safe(check()):
                return True
        return False

    while time.monotonic_ns() - start < seconds * 1e9:
        if not settled_ok(check()):
            raise RuntimeError("测量期间底盘移动")
        try:
            with camera.ring.latest(seq, 0.18) as frame:
                seq = frame.seq
                timeouts = 0
                if (
                    frame.exposure_ns <= start
                    or frame.bgr.shape != (1080, 1920, 3)
                    or not 0 <= time.monotonic_ns() - frame.exposure_ns <= 130_000_000
                ):
                    continue
                result, reason = process(frame)
                if result is not None:
                    if not settled_ok(check()):
                        raise RuntimeError("观测结束时底盘未停稳")
                    return result
        except TimeoutError:
            reason = "相机帧中断"
            timeouts += 1
            if timeouts >= 2 and not reconnected:
                reconnected = True
                try:
                    camera.set_mode(camera.mode, force=True)
                    seq = camera.ring.seq
                except Exception:
                    pass
    raise TimeoutError("工位观测超时 · " + str(reason))


def announce(
    emit, stamp, centers, *, detected=True, inferred=0, yaw=0.0, confidence=0.0, detail=""
):
    pts = list(centers)
    emit(
        "rings",
        dict(
            exposure_ns=stamp,
            detected=bool(detected),
            inferred=int(inferred),
            x_px=[float(p[0]) for p in pts],
            y_px=[float(p[1]) for p in pts],
            pitch_px=math.dist(pts[0], pts[2]) * 0.5 if len(pts) == 3 else 0.0,
            angle_deg=float(yaw),
            confidence=float(confidence),
            detail=detail,
        ),
    )


def observe_rings(
    cam, check, profile, lens, emit, *, all_three=False, seconds=2.5, diagnostics=None
):
    detector = RingStationDetector(profile, optics=lens)
    burst = FourExposures()

    def observe(frame):
        hit = detector.detect(frame.bgr)
        pts = hit.solved_centers_px
        reason = hit.detail
        result = None
        if all_three and (hit.missing_ring or len(hit.rings) != 3):
            burst.rows.clear()
            reason = "标定必须同时看到三个实体环"
        elif hit.refined_ok and hit.detected and len(pts) == 3:
            # The legacy detector already smooths solved_centers_px over
            # three exposures. Weight each original measurement exactly once.
            instant = hit.exposure_centers_px or pts
            rms = [r.refine_rms_px for r in hit.rings]
            if hit.missing_ring:
                rms.insert(hit.missing_ring - 1, max(rms))
            centers, info = burst.push(frame, instant, rms, hit.missing_ring)
            if centers is None:
                reason = info
            elif hit.stable:
                pts = result = centers
                if diagnostics is not None:
                    diagnostics.update(
                        info, occluded=bool(hit.missing_ring), missing_ring=hit.missing_ring
                    )
            else:
                reason = "等待三环跟踪稳定"
        else:
            burst.rows.clear()
        announce(
            emit,
            frame.exposure_ns,
            pts,
            detected=hit.detected,
            inferred=hit.missing_ring,
            yaw=hit.station_yaw_deg,
            confidence=hit.confidence,
            detail=reason,
        )
        return result, reason

    return frame_after(cam, check, observe, seconds=seconds)


def stack_paper(image, profile, ext, scan, view_delta):
    """An optional second, independent ground mark. Never use inferred rims."""
    if not ext.optics or not scan or not scan.get("H_cam_mm"):
        return None
    height = scan["H_cam_mm"]
    factor = (height + view_delta) / height
    if not 0.65 <= factor <= 1.35:
        return None
    ground_cfg = replace(
        direct_axes(profile, ext.document()), predicted_span_px=300 * ext.ppm / factor
    )
    hit = RingStationDetector(ground_cfg, optics=ext.lens).detect(image)
    if not hit.detected or not hit.refined_ok or hit.missing_ring or len(hit.rings) != 3:
        return None
    try:
        # Convert the ground plane at stack Z back to the calibrated view.
        center = principal_point(ext, scan)
        points = []
        for pixel in hit.centers_px:
            level = ext.lens.point(complex(*pixel))
            p = ext.lens.raw(center + (level - center) * factor)
            points.append((p.real, p.imag))
        ground = ground_pixels(ext, points, image_order=True)
        if register_ground(ext, "STORAGE_2", ground).max_mm <= 0.50:
            return ground
    except ValueError:
        pass
    return None


def observe_tops(cam, check, profile, ext, emit, *, seconds=2.5, paper=None, diagnostics=None):
    burst = FourExposures()

    previous = None

    def observe(frame):
        nonlocal previous
        info = {}
        hit = top_triplet(frame.bgr, profile, diagnostics=info, optics=ext.lens, require_top=True)
        if not hit or len(hit["top_circles"]) != 3:
            burst.rows.clear()
            previous = None
            return None, info.get("reason", "缺少完整顶圆")
        pts = tuple(hit["centers"])
        colors = tuple(hit["colors"])
        rms = [float(p.rms) for p in hit["top_circles"]]
        centers, meta = burst.push(frame, pts, rms, colors)
        if centers is not None:
            pts = centers
        announce(
            emit,
            frame.exposure_ns,
            pts,
            yaw=hit["yaw"],
            confidence=hit["confidence"],
            detail="物料 Ø30 顶圆 · 四帧定位",
        )
        emit(
            "materials",
            dict(
                exposure_ns=frame.exposure_ns,
                color_id=list(colors),
                x_px=[float(p[0]) for p in pts],
                y_px=[float(p[1]) for p in pts],
                radius_px=[float(p.radius) for p in hit["top_circles"]],
                rms_px=rms,
            ),
        )
        # The ground estimate is independent of the cap fit. Use it only
        # on a non-rejected exposure in this exact stationary burst. Keep
        # one private copy, never a borrowed image after the ring unlocks.
        if centers is None:
            previous = (
                (frame.exposure_ns, frame.bgr.copy()) if paper and len(burst.rows) >= 3 else None
            )
            return None, meta
        ground = None
        prior_index = None
        if paper:
            if 3 not in meta["rejected"]:
                ground = paper(frame.bgr)
                if ground is not None:
                    prior_index = 3
            if (
                ground is None
                and 2 not in meta["rejected"]
                and previous
                and previous[0] == burst.rows[2][1]
            ):
                ground = paper(previous[1])
                if ground is not None:
                    prior_index = 2
        if diagnostics is not None:
            diagnostics.update(
                meta, occluded=False, ground_prior=ground is not None, prior_index=prior_index
            )
        return (centers, colors, ground), ""

    return frame_after(cam, check, observe, seconds=seconds)


def world_centers(ext, pose, ground):
    """Physical ring order, in mm. Each exposure uses its own stopped OPS pose."""
    origin = 1000.0 * complex(pose.x, pose.y)
    rotation = complex(math.cos(pose.yaw), math.sin(pose.yaw))
    return tuple(origin + rotation * complex(*ext.body(pixel)) for pixel in ground)


def report_centers(current, reference, missing=0):
    """Never display a reconstructed ring as a measured landing."""
    if len(current) != 3 or len(reference) != 3:
        return []
    return [
        None if k == missing else abs(a - b) for k, (a, b) in enumerate(zip(current, reference), 1)
    ]


def point_pose(p):
    return Pose(0.001 * p[0], 0.001 * p[1], p[2])


def physical_order(ext, pixels, colors):
    return tuple(
        c
        for _, c in sorted(zip(pixels, colors), key=lambda pair: ext.body(pair[0])[0], reverse=True)
    )


class Station:
    """One registration per visit. Reobserve all rough pieces before picking back."""

    def __init__(self, work, stage, nominal):
        self.stage = stage
        self.nominal = point_pose(nominal)
        self.drive, self.arm = work.drive, work.arm
        self.cam, self.emit = work.main, work.emit
        self.cfg = cfg = self.arm.cfg
        self.ext = active(cfg)
        self.stacked = stage == "STORAGE_2"
        self.profile = load_ring_cfg(cfg.paths.ring_station_path)
        self.aligned = None
        self.targets = {}
        self.paper = None
        self.recorder = getattr(work, "recorder", None)
        self.metrics = {}
        self.measured_grid = ()
        self.missing_k = 0
        self.delta = stack_view_delta(cfg)
        self.plane = FeaturePlane.from_workcell(cfg.doc)

    def _stopped(self):
        state = self.arm.check()
        if not all(ready(state, k) for k in "zxr") or not stationary(state):
            # Allow a brief settle window for Mecanum roller recoil right after arm R/Z braking.
            try:
                state = self.arm.link.wait(
                    lambda row: stationary(row) and all(ready(row, k) for k in "zxr"),
                    0.45,
                    cancel=self.arm.cancel,
                )
            except TimeoutError:
                raise RuntimeError("固定站采帧要求三轴和底盘均已静止") from None
            self.arm.check(state)
        return self.drive.check(state)

    @recorded("wait")
    def _tops(self, expected):
        if not self.plane:
            raise ValueError("请完成双高度视差标定")
        profile = direct_axes(self.profile, self.cfg.camera_ops_extrinsic, self.plane)

        def reference(frame):
            return stack_paper(frame, profile, self.ext, self.cfg.hand_eye_scan, self.delta)

        pts, colors, self.paper = observe_tops(
            self.cam,
            self._stopped,
            profile,
            self.ext,
            self.emit,
            paper=reference if self.stacked else None,
            diagnostics=self.metrics,
        )
        if expected and physical_order(self.ext, pts, colors) != tuple(expected):
            raise ValueError("三件底料的颜色顺序与任务码不一致")
        return pts

    def _set_targets(self, ground, origin):
        self.targets = {}
        for k in range(1, 4):
            target = RingTarget(self.cfg, k, self.stacked, ground, ground_plane=True)
            target.image_origin = origin
            self.targets[k] = target

    def _view(self, layer, *, slot=None):
        self.cam.set_mode("work")
        self.arm.move(view_pose(self.cfg, layer), slot=slot)
        if not stationary(self._stopped()):
            raise RuntimeError("到站未停稳")

    @recorded("wait")
    def _rings(self, profile, require_complete):
        return observe_rings(
            self.cam,
            self._stopped,
            profile,
            self.ext.lens,
            self.emit,
            diagnostics=self.metrics,
            all_three=require_complete,
        )

    def _center_nudge_on_miss(self, profile, *, stacked=False):
        """If Ring 1/3 (or Layer-1 puck) is clipped behind a white gripper jaw, nudge along-wall to center."""
        try:
            state = self._stopped()
            if state["x_cmm"] > 500 or self.arm.loaded:
                return
            with self.cam.ring.latest(self.cam.ring.seq, 0.35) as frame:
                if stacked and self.plane is not None:
                    from r1_vision.materials import measure_materials

                    hits = measure_materials(frame.bgr, plane=self.plane, optics=self.ext.lens)
                    us = [h.center_x for h in hits]
                else:
                    hit = RingStationDetector(profile, optics=self.ext.lens).detect(frame.bgr)
                    us = [r.center_px[0] for r in hit.rings]
            if us:
                mean_u = sum(us) / len(us)
                dfwd = self.ext.body((mean_u, 540.0))[0] - self.ext.body((960.0, 540.0))[0]
                if abs(dfwd) < 25.0:
                    dfwd = 55.0 if mean_u < 960.0 else -55.0
                dfwd = max(-80.0, min(80.0, dfwd))
            else:
                dfwd = 50.0
            self.drive.nudge(dfwd, 0.0)
        except Exception:
            pass

    def register(self, expected=(), *, require_complete=False):
        """Repeat an acquisition with fresh exposures on glare, never use a stale location."""
        self._view("stacking" if self.stacked else "rings")
        centered = False
        while True:
            for attempt in range(2):
                self.metrics = {}
                try:
                    if self.stacked:
                        pts = self._tops(expected)
                    else:
                        profile = direct_axes(self.profile, self.cfg.camera_ops_extrinsic)
                        pts = self._rings(profile, require_complete)
                    loc = register(
                        self.ext,
                        self.stage,
                        pts,
                        stacked=self.stacked,
                        scan=self.cfg.hand_eye_scan,
                        image_order=True,
                        view_delta=self.delta if self.stacked else 0.0,
                    )
                    break
                except (TimeoutError, ValueError):
                    if attempt == 0 and not centered:
                        centered = True
                        self._center_nudge_on_miss(
                            direct_axes(self.profile, self.cfg.camera_ops_extrinsic),
                            stacked=self.stacked,
                        )
                        continue
                    if attempt:
                        raise
            paper = loc.paper_grid(self.ext, self.paper) if self.stacked else None
            fixed = register_ground(self.ext, self.stage, paper) if paper else loc
            pose = fixed.true_pose
            check_envelope(self.nominal, pose)
            state = self._stopped()
            before_tf = self.drive.transform
            tf = before_tf.corrected(state, (pose.x * 1000.0, pose.y * 1000.0, pose.yaw))
            running_safe(self.drive.field, tf.apply(state))
            self.drive.transform = tf
            # Pull back to nominal wall distance (dleft) if OPS drifted > 14 mm too far/close
            # (prevents STORAGE/ROUGH RingUnreachable), and center rings horizontally between jaws.
            if not centered and not require_complete:
                dfwd_nom, dleft_nom, _ = displacement(pose, self.nominal)
                us = [p[0] for p in loc.ground]
                cur_clear = self.drive.field.sample(
                    pose.x * 1000.0, pose.y * 1000.0, pose.yaw
                ).distance
                need_side = abs(dleft_nom) > 14.0 or cur_clear < 10.0
                need_center = min(us) < 420.0 or max(us) > 1500.0
                if need_side or need_center:
                    centered = True
                    dfwd = 0.0
                    if need_center:
                        mid_u = 0.5 * (min(us) + max(us))
                        mid_v = 0.5 * (min(p[1] for p in loc.ground) + max(p[1] for p in loc.ground))
                        dfwd = self.ext.body((mid_u, mid_v))[0] - self.ext.body((960.0, mid_v))[0]
                    elif abs(dfwd_nom) > 25.0:
                        dfwd = dfwd_nom
                    dleft = dleft_nom if need_side else 0.0
                    dfwd = max(-100.0, min(100.0, dfwd))
                    dleft = max(-80.0, min(80.0, dleft))
                    min_step = 8.0 if cur_clear < 10.0 else 14.0
                    if math.hypot(dfwd, dleft) >= min_step and state["x_cmm"] <= 500 and not self.arm.loaded:
                        nudged = False
                        for scale in (1.0, 0.75, 0.5):
                            try:
                                self.drive.nudge(dfwd * scale, dleft * scale)
                                nudged = True
                                break
                            except (RuntimeError, ValueError):
                                continue
                        if nudged:
                            continue
            break
        if self.recorder:
            before = before_tf.apply(state)
            ops = dict(
                dx_mm=1000 * pose.x - before[0],
                dy_mm=1000 * pose.y - before[1],
                dyaw_deg=math.degrees(wrap(pose.yaw - before[2])),
            )
            centers = world_centers(self.ext, pose, loc.ground)
            missing = self.metrics.get("missing_ring", 0)
            if not self.stacked:
                self.measured_grid = centers
                # Convert the detector's image ordering to the physical K1..K3 roles.
                self.missing_k = (
                    1 + min(range(3), key=lambda j: math.dist(pts[missing - 1], loc.ground[j]))
                    if missing
                    else 0
                )
            offsets = (
                report_centers(centers, world_centers(self.ext, pose, self.paper)) if paper else []
            )
            fit = report_centers(
                world_centers(self.ext, loc.true_pose, loc.ground),
                map_rings(self.stage),
                self.missing_k,
            )
            self.metrics.update(
                ground_prior=bool(paper),
                max_mm=loc.max_mm,
                ring_offset_mm=offsets,
                ring_fit_mm=fit,
                missing_k=self.missing_k,
                reference="paper" if paper else "registration",
                angle_deg=loc.angle_deg,
            )
            self.recorder.event("vision", **self.metrics)
            self.recorder.event("ops", **ops)
        self.aligned = pose
        self._set_targets(loc.placement_pixels(self.ext, self.stage, self.paper), pose)
        return loc

    def reobserve(self, expected):
        """Use actual first-layer centers in the new body frame. Do not move the map."""
        self.restore(r_hint=view_pose(self.cfg, "stacking")["r"])
        self._view("stacking", slot=0)
        for attempt in range(2):
            self.metrics = {}
            try:
                pts = self._tops(expected)
                ground = ground_pixels(
                    self.ext,
                    pts,
                    stacked=True,
                    scan=self.cfg.hand_eye_scan,
                    image_order=True,
                    view_delta=self.delta,
                )
                break
            except (TimeoutError, ValueError):
                if attempt:
                    raise
        pose = self.drive.aligned_pose()
        check_shift(self.aligned, pose)
        if self.recorder:
            observed = world_centers(self.ext, pose, ground)
            offsets = report_centers(observed, self.measured_grid, self.missing_k)
            self.recorder.event(
                "vision",
                phase="reobserve",
                reference="before_drop",
                ring_offset_mm=offsets,
                missing_k=self.missing_k,
                **self.metrics,
            )
        self._set_targets(ground, pose)

    def target(self, ring, *, r_hint=None):
        if not stationary(self._stopped()):
            raise RuntimeError("抓放前未停稳")
        actual = self.drive.aligned_pose()
        plan = self.targets[ring].plan
        args = self.stage, self.drive.field, self.nominal, self.aligned
        hit = plan(*args, actual)
        if hit["step_mm"]:
            if self.arm.loaded:
                raise RuntimeError("持料时禁止底盘补行程")
            self.arm.park_for_nudge(r_hint=r_hint)
            # Two valid offsets on opposite sides of the exposure may be
            # farther apart than one nudge. Retain the original image anchor.
            # Each intermediate stop gets its own feedback and swept-path test.
            for _ in range(3):
                if self.arm.link.fresh()["x_cmm"] > 500 or self.arm.loaded:
                    raise RuntimeError("补行程前 X 未收回或仍有物料")
                step = hit["step_mm"]
                parts = max(1, math.ceil(abs(step) / MAX_NUDGE_MM))
                actual = self.drive.nudge(step / parts)
                if parts == 1:
                    hit = plan(*args, actual, measured_only=True)
                    break
                hit = plan(*args, actual)
                if not hit["step_mm"]:
                    break
            else:
                raise RuntimeError("工位分段补行程未收敛")
        return {k: hit[k] for k in "zxr"}

    def restore(self, *, r_hint=None):
        actual = self.drive.aligned_pose()
        check_shift(self.aligned, actual)
        dx, dy, yaw = displacement(actual, self.aligned)
        if math.hypot(dx, dy) > 0.8 or abs(yaw) > 0.15:
            self.arm.park_for_nudge(r_hint=r_hint)
            if math.hypot(dx, dy) > MAX_NUDGE_MM:
                # A small cross-track component can push the return vector
                # beyond one stroke even if its projection is within bounds.
                actual = self.drive.nudge(dx / 2, dy / 2)
                check_shift(self.aligned, actual)
                dx, dy, yaw = displacement(actual, self.aligned)
            self.drive.nudge(dx, dy, yaw)
        check_envelope(self.nominal, self.drive.aligned_pose())
