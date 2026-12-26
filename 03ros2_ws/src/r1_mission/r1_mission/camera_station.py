"""Safety-checked station actions for a calibrated camera at place_view.

Never change map->odom during calibration or a recovery step. Only a fresh
three-point registration at the final stop is eligible for a correction.
"""
from __future__ import annotations

import math
from statistics import median

from .camera_ops_extrinsic import (ANGLE_DEG, MAX_MM, Extrinsic, Fix, KEY, MODE, map_pixels,
                                   outer_for_stack, principal_point, register, solve_extrinsic)
from .drive_plan import Pose, SWEEP_MARGIN, distance, wrap
from .look_and_move import Alignment, CaptureError, NoTarget, IncompleteStack
from .ops_calibration import pose_mm
from .ring_assist import RingTarget, RingUnreachable, check_envelope
from .station_calibration import CalibrationError, FIXED, view_pose
from .station_nudge import MotionError, body_target, displacement, safe_target
from .workcell_config import checked, update_file


def checked_path(field, start, goal):
    safe_target(field, start, goal, exact=True)
    if not field.permits(start, goal, SWEEP_MARGIN):
        raise MotionError("工位扫掠路径不满足地图净空要求")


def local_origin(field, nominal):
    """A manually aligned shell has its OPS yaw offset by alpha."""
    alpha = getattr(field, "ops_mount_yaw_deg", 0.)
    return body_target(nominal, yaw_deg=alpha) if alpha else nominal


def check_local_delta(x, y, yaw):
    # Ranges relative to the as-yet unregistered P0, in mm and degrees.
    straight = -8. <= x <= 50. and abs(y) <= 6. and abs(yaw) <= 1.5
    pivot = math.hypot(x, y) <= 9. and abs(yaw) <= 9.5
    if not (straight or pivot):
        raise MotionError("未登记标定动作越过预检扫掠范围，已停车")


def check_local_sweep(field, nominal):
    """Bound every start in the confirmed area, before the first motor enable.

    Confirmed shell placement in dock axes: ±30 mm longitudinal, -10..+30
    mm away from the rings, ±6°. Bound the entire check_local_delta domain,
    including return errors. The furthest corner travels at most r * |dyaw|.
    """
    alpha = getattr(field, "ops_mount_yaw_deg", 0.)
    # Translation follows OPS, while the manual angular tolerance describes
    # the shell. Bound cross terms of the rotated [-8,50] x [-6,6] box.
    sine = math.sin(math.radians(6. + abs(alpha)))
    dx, dy = 6. * sine, 50. * sine
    boxes = [(-38.-dx, 80.+dx, -16.-dy, 36.+dy, -7.5, 7.5),
             (-39., 39., -19., 39., -15.5, 15.5)]
    remaining = 4096
    while boxes:
        remaining -= 1
        box = boxes.pop()
        centre = [(a+b)/2 for a, b in zip(box[::2], box[1::2])]
        x, y, yaw = centre
        radii = ((box[1]-x)/1000., (box[3]-y)/1000.,
                 field.radius*math.radians(box[5]-yaw))
        gap = field.clearance(body_target(nominal, x, y, yaw + alpha))
        if math.isfinite(gap) and gap >= SWEEP_MARGIN+math.hypot(*radii[:2])+radii[2]:
            continue
        if not remaining or not math.isfinite(gap) or gap < SWEEP_MARGIN or max(radii) < .0005:
            raise MotionError("首次标定扫掠范围净空不足或无法确认，请核对车位和场地图")
        k = radii.index(max(radii))
        for edge in (2*k, 2*k+1):
            half = list(box)
            half[edge] = centre[k]
            boxes.append(half)


def _static_fix(frame):
    if len(frame.ops) != 5 or len(set(frame.stamps)) != 5 or frame.partial:
        raise CalibrationError("每个姿态需要 5 帧独立的静态三环和 OPS 采样")
    first = frame.ops[0]
    p = Pose(median(q.x for q in frame.ops), median(q.y for q in frame.ops),
             wrap(first.yaw + median(wrap(q.yaw-first.yaw) for q in frame.ops)))
    if any(distance(p, q) > .0015 or abs(wrap(p.yaw-q.yaw)) > math.radians(.25) for q in frame.ops):
        raise CalibrationError("五帧期间静态 OPS 离散过大，未保存外参")
    return Fix(p, frame.points)


def mount_angle(nominal, fit):
    if not (0. <= fit.max_mm <= MAX_MM+1e-8 and 0. <= fit.angle_deg <= ANGLE_DEG+1e-8):
        raise CalibrationError("三环静态配准残差超限，请重新摆正并检查外参")
    value = math.degrees(wrap(fit.true_pose.yaw - nominal.yaw))
    if not abs(value) <= 8. + 1e-10:
        raise CalibrationError("安装偏角超出 ±8°，请核对所选工位和贴线方向")
    return round(value, 4)


def measure_mount(session):
    """Static read-only measurement. No enable, motion recovery or OPS update."""
    if session.stage not in ("ROUGH_1", "STORAGE_1") or session.layer != "rings":
        raise CalibrationError("请在加工区或暂存区一层贴线摆正，使用空地面三环")

    def load():
        doc = session._poses()
        return Extrinsic.load(doc.get(KEY), view_pose(doc, "rings"))

    ext = load()
    session._calibrating_camera = True
    try:
        session._enter(calibration=True)
        frame = session.align.capture("rings", count=5, static_ops=True, direct=True)
        fix = _static_fix(frame)
        fit = register(ext, session.stage, fix.pixels, image_order=True)
        check_envelope(session.nominal, fit.true_pose)
        value = mount_angle(session.nominal, fit)
        session._verified()
        if load() != ext:
            raise CalibrationError("采样期间相机-OPS 外参发生变化，请重新测算")
        return dict(type="mount_yaw", measured_deg=value, frames=5,
                    true_pose=pose_mm(fit.true_pose), max_mm=fit.max_mm,
                    angle_deg=fit.angle_deg, nominal_deg=math.degrees(session.nominal.yaw))
    finally:
        session._calibrating_camera = False
        session._release(static=True)


def _move(session, label, *, forward=0., yaw=0., goal=None, departure=False):
    """Issue a fixed-axis move, or a bounded coarse move after both path checks."""
    drive = session.motion
    session._check_saved()
    start = drive.wait(before_move=True)
    coarse = goal is not None
    if not coarse:
        if forward and yaw:
            raise MotionError("标定禁止混合平移与旋转")
        goal = body_target(start, forward, 0., yaw)
    session._limit(goal)
    checked_path(drive.field, start, goal)
    if coarse:
        if departure and getattr(session.arm.poses, "fast_departure", True):
            drive.move_coarse(goal, speed=.12)
        else:
            drive.move_coarse(goal)
    elif yaw:
        drive.turn_in_place(yaw)
    else:
        drive.move_forward(forward)
    actual = drive.wait()
    session.align.moves += 1
    session.event(dict(type="move", action=label, step=session.align.moves,
                       requested=displacement(start, goal), actual=displacement(start, actual),
                       min_clearance_mm=round(drive.minimum_clearance*1000, 3)))
    return actual


def calibrate_camera(session):
    """Acquire +X and +/-yaw with a locked view. Return a validated candidate, never write here."""
    if session.stage not in FIXED or session.layer != "rings":
        raise CalibrationError("自动外参标定需要加工区或暂存区的空地面三环")
    drive = session.motion
    session._calibrating_camera = True
    try:
        drive.deadline = min(drive.deadline, drive.now()+100.)
        if session.local_bench:
            check_local_sweep(drive.field, session.nominal)
            session.event(dict(type="camera_sweep", min_required_mm=1000.*SWEEP_MARGIN))
        session._enter(calibration=True)
        fixes = []

        def capture():
            frame = session.align.capture("rings", count=5, static_ops=True)
            fix = _static_fix(frame)
            session._verified()
            session.event(dict(type="camera_fix", point=f"P{len(fixes)}", ops=pose_mm(fix.pose),
                               pixels=fix.pixels, frames=5))
            fixes.append(fix)
            return fix.pose

        start = capture()
        # Check the whole planned sequence before enabling the drive. Every
        # actual move is rechecked from fresh measured OPS, including returns.
        for dx, yaw in ((40., 0.), (0., 8.), (0., -8.)):
            goal = body_target(start, dx, 0., yaw)
            session._limit(goal)
            checked_path(drive.field, start, goal)
        session.enable()
        _move(session, "P1 纯前进", forward=40.)
        capture()
        step = displacement(drive.wait(), start)[0]
        if not -50. <= step <= -30.:
            raise MotionError("P1 向前实测位移异常")
        _move(session, "直行回 P0", forward=step)

        def turn_to(angle, label):
            # The station controller limits each pivot to 8.05 degrees.
            # Split the +8 -> -8 transit, without translating between pivots.
            goal = body_target(start, yaw_deg=angle)
            for _ in range(3):
                delta = displacement(drive.wait(), goal)[2]
                if abs(delta) <= .25:
                    return
                _move(session, label, yaw=max(-8., min(8., delta)))
            if abs(displacement(drive.wait(), goal)[2]) > .5:
                raise MotionError("原地标定旋转未到达")

        turn_to(8., "P2 原地正转")
        capture()
        turn_to(-8., "P3 原地反转")
        capture()
        turn_to(0., "原地回 P0")
        session._verified()
        end = drive.wait()
        if distance(start, end) > .005 or abs(displacement(start, end)[2]) > .5:
            raise MotionError("标定未回到原位，保留原外参")
        ext = solve_extrinsic(fixes, session.view, image_order=True)
        # The provisional local bench origin is never used by the solver as
        # ground truth. Check the reconstructed physical paths as well.
        poses = [register(ext, session.stage, f.pixels, image_order=True).true_pose for f in fixes]
        check_envelope(session.nominal, poses[0])
        for a, b in ((0, 1), (1, 0), (0, 2), (2, 3), (3, 0)):
            checked_path(drive.field, poses[a], poses[b])
        session._verified()
        return ext
    finally:
        session._calibrating_camera = False
        session._release()


def save_camera(path, before, ext):
    """Call under the joint mission/UI bus lease, after motion has been disabled."""
    raw = before.get("place_view") or {}
    if not all(k in raw for k in "xr") or any(raw.get(k) is not None and
            raw[k] != ext.calibrated_view_pose[k] for k in "zxr"):
        raise CalibrationError("place_view 与标定姿态不一致，未写入")
    eye = before.get("hand_eye")
    scan = before.get("hand_eye_scan")
    view = ext.calibrated_view_pose
    ref = (before.get("hand_eye_reference") or {}).get("view_pose")
    if eye and (eye.get("calib_view_z_mm", view["z"]) != view["z"] or
                (ref and any(ref.get(k) != view[k] for k in view))):
        eye = None
    if scan and any((scan.get("view_pose") or {}).get(k) != view[k] for k in view):
        scan = None
    if scan:
        try:
            principal_point(ext, scan)
        except CalibrationError:
            # A one-layer calibration still works before the hand-eye scan.
            # Never label an unvalidated optical centre as measured.
            scan = None
    doc = ext.document(hand_eye=eye, scan=scan)
    patch = {KEY: doc, MODE: "direct", "place_view": view}
    update_file(path, patch, expected=before, replace_keys=(KEY,))
    return doc


def _reachable(session, truth, pixels, stacked):
    if session.align_only:
        return
    poses = session.arm.poses
    for idx in (1, 2, 3):
        target = RingTarget(poses, idx, stacked, pixels, ground_plane=True)
        checked("z", target.z, poses.limits)
        target.plan(session.stage, session.motion.field, session.nominal, truth, truth)


def _coarse_goal(start, goal):
    dx, dy, yaw = displacement(start, goal)
    ratio = min(1., 150./max(math.hypot(dx, dy), 1.), 7.9/max(abs(yaw), 1.))
    return body_target(start, dx*ratio, dy*ratio, yaw*ratio)


def _recover(session, actual, truth, reason):
    if session.align.moves >= 2:
        raise MotionError("已完成两次粗拉回，三环仍超出作业窗。"+reason)
    goal = _coarse_goal(truth, session.nominal)
    # True and currently published OPS coordinates differ by a rigid transform.
    # Never send the absolute goal blindly into the old odometry frame.
    dx, dy, yaw = displacement(truth, goal)
    if math.hypot(dx, dy) <= 5. and abs(yaw) <= .65:
        raise MotionError("已在工位窗口内，无法用粗调解决不可达。"+reason)
    checked_path(session.motion.field, truth, goal)
    _move(session, reason, goal=body_target(actual, dx, dy, yaw))


def _partial(session, point):
    if session.local_bench:
        raise MotionError("单站预演尚无地图初值，请先让三环完整入画")
    if session.align.moves:
        raise MotionError("局部环只允许一次沿车道恢复视野")
    ext = session._direct
    nominal_mid = map_pixels(ext, session.stage, session.nominal)[1]
    dx, dy = (a-b for a, b in zip(ext.body(point), ext.body(nominal_mid)))
    if not (5. < abs(dx) <= 70. and math.hypot(dx, dy) <= 75.):
        raise MotionError("局部环方向不确定或超出半环距，不允许盲动")
    _move(session, "边环出画，沿车道恢复", forward=max(-55., min(55., dx)))


def _fallback(session):
    pose = session.motion.wait()
    if not (session.stage == "STORAGE_2" and session.layer == "stacking"
            and not session.align.moves and distance(pose, session.nominal) <= .004
            and abs(displacement(pose, session.nominal)[2]) <= .5 and session.allow_fallback()):
        return None
    session._verified()
    pixels = map_pixels(session._direct, session.stage, pose)
    _reachable(session, pose, pixels, True)
    session._direct_origin = pose
    session.event(dict(type="ops_fallback", reason="码垛目标被遮挡，沿用 ROUGH_2 定位",
                       visual_aligned=False, update_ops=False))
    return Alignment(session.stage, 0, 0., 0., aligned=False, fallback=True, ring_pixels=pixels)


def direct_align(session):
    drive, ext = session.motion, session._direct
    stacked = session.layer == "stacking"
    outer = stacked and session.stage == "STORAGE_2" and outer_for_stack(session.arm.poses)
    if outer:
        session._capture_layer = "rings"
    try:
        if stacked and not outer:
            principal_point(ext, getattr(session.arm.poses, "hand_eye_scan", None))
        session._enter(calibration=True)  # bypass legacy offsets and reference search
        outer = outer and session._capture_layer == "rings"
        session.enable()
        begin = drive.now()
        drive.deadline = min(drive.deadline, begin+32.)
        recovering = False
        while True:
            fit = None
            if outer:
                # Bounded independent detector first. Never run the legacy CPU
                # recovery on the ROS worker while the floor circles suffice.
                try:
                    frame = session.align.capture("rings", count=3, direct=True, timeout=1.2)
                    fit = register(ext, session.stage, frame.points, stacked=False, image_order=True)
                except (CaptureError, CalibrationError) as exc:
                    session.event(dict(type="outer_fallback", reason=str(exc)))
                    principal_point(ext, getattr(session.arm.poses, "hand_eye_scan", None))
                    session._capture_layer = "stacking"
                    session._observe_mode()
                    outer = False
            try:
                if fit is None:
                    frame = session.align.capture(session.layer, count=3, allow_partial=not stacked, direct=True)
            except (NoTarget, IncompleteStack) as exc:
                if isinstance(exc, NoTarget) and stacked:
                    if (fallback := _fallback(session)) is not None:
                        return fallback
                    raise
                # A legacy scale rejection can persist even after recentering.
                # Recheck the fresh image once per stop. _partial / _recover
                # still bound all motion and the reader never updates OPS.
                if not session.recover_view:
                    raise
                session.event(dict(type="recheck", reason=str(exc)))
                frame = session.recover_view()
            if frame.partial:
                _partial(session, frame.points[0])
                continue
            if fit is None:
                fit = register(ext, session.stage, frame.points, stacked=stacked, image_order=True,
                               scan=getattr(session.arm.poses, "hand_eye_scan", None))
            truth = fit.true_pose
            actual = drive.wait()
            check_envelope(session.nominal, truth)
            checked_path(drive.field, truth, truth)
            dx, dy, yaw = displacement(truth, session.nominal)
            session.event(dict(type="registration", outer_rings=outer, true_pose=pose_mm(truth), ops_before=pose_mm(actual),
                               max_mm=fit.max_mm, angle_deg=fit.angle_deg,
                               parking_mm=math.hypot(dx, dy), parking_deg=yaw))
            cfg = session.ops_limits
            if (distance(truth, actual) > cfg[0] or abs(displacement(actual, truth)[2]) > cfg[1]):
                raise MotionError("视觉真值与 OPS 偏差超出安全纠偏限幅，禁止粗拉回及刷新")
            reason = ""
            if abs(yaw) > 6. or (recovering and (math.hypot(dx, dy) > 15. or abs(yaw) > 2.)):
                reason = "回到抓放视野窗"
            else:
                try:
                    _reachable(session, truth, fit.ground, stacked)
                except RingUnreachable as exc:
                    reason = str(exc)
            if reason:
                _recover(session, actual, truth, reason)
                recovering = True
                continue

            session._verified()
            result = Alignment(session.stage, session.align.moves, fit.max_mm, fit.angle_deg,
                               ring_pixels=fit.ground, true_pose=truth, outer_rings=outer)
            session.update(session.stage, result)
            session._direct_origin = truth
            session.event(dict(type="aligned", steps=result.steps, xy_mm=result.xy_mm,
                               yaw_deg=result.angle_deg, true_pose=pose_mm(truth),
                               seconds=round(drive.now()-begin, 3)))
            return result
    finally:
        session._release()


def _connected(session, pose):
    target = session.nominal
    if (distance(pose, target) > .015 or abs(wrap(pose.yaw-target.yaw)) > math.radians(2.)
            or not session.motion.field.permits(pose, target, SWEEP_MARGIN)):
        return False
    if session.next_leg is not None:
        try:
            session.next_leg.validate(session.motion.field, pose)
        except ValueError:
            return False
    return True


def _return_to_window(session):
    drive, target = session.motion, session.nominal
    if session.next_leg is not None:
        session.next_leg.validate(drive.field, target)
    session._check_saved()
    try:
        locked = session.arm.park_for_ring_shift()
        session._lock_view(locked)
        session._ring_lock = True
        drive.reset_rest()
        drive.deadline = min(drive.deadline, drive.now()+18.)
        actual = drive.wait(before_move=True)
        if _connected(session, actual):
            return
        step = displacement(actual, target)[0]
        forward = body_target(actual, forward_mm=step)
        if _connected(session, forward):
            actual = _move(session, "离站直行回发车窗口", forward=step)
        # A non-zero transverse/yaw error is handled only after raising,
        # retracting, verifying an open claw and locking all three axes.
        for _ in range(2):
            if _connected(session, actual):
                return
            actual = _move(session, "收臂回发车窗口", goal=_coarse_goal(actual, target), departure=True)
        if not _connected(session, actual):
            raise MotionError("回程实测位置、航向或扫掠净空不满足下一段要求")
    finally:
        drive.stop()
        drive.deadline = math.inf
        session._ring_lock = False
        session._lock = session._pull_since = session._settle_since = None


def depart(session):
    """At the travel pose, test the actual leg. Never move on a stale pre-update fix."""
    session._ring_origin = None
    session._check_saved()
    actual = session.motion.aligned_pose()
    if not _connected(session, actual):
        _return_to_window(session)
        session.wait_arm()
        session.arm.move_to_travel()
        actual = session.motion.wait()
    if not _connected(session, actual):
        raise MotionError("三环离站未通过发车位和整段地图校验")
    session.event(dict(type="ring_departure", actual=pose_mm(actual),
                       distance_mm=1000.*distance(actual, session.nominal),
                       yaw_deg=displacement(session.nominal, actual)[2]))
    session.ring_targets = {}
    session._direct_origin = None


def reobserve(session, actual):
    """Refresh the image reference at rest without changing global TF or the shift budget."""
    from .station_calibration import check_ring_geometry
    from .ring_assist import transformed_uv
    drive, arm = session.motion, session.arm
    if drive.deadline-drive.now() < .75:
        session.event(dict(type="ring_reobserve_skipped", reason="工位剩余时间不足"))
        return actual
    view = view_pose(arm.poses, "rings")
    session.wait_arm()
    session._check_saved()
    arm.require_shift_gripper(wait_s=1.2)
    if arm._position()["z"] < arm._safe_height():
        raise MotionError("补行程复拍要求机械臂处于安全高度")
    arm.move_to_place_view(stacked=False)
    session._lock_view(view)
    try:
        session._capture_layer = "rings"
        drive.reset_rest()
        at_view = drive.wait()
        session._observe_mode()
        session.align._captured_at = session.align.moves
        try:
            frame = session.align.capture("rings", count=2, timeout=.48, direct=True, quick=True)
        except CaptureError as exc:
            # A healthy stopped OPS solution is still required by resolve_ring.
            session.event(dict(type="ring_reobserve_skipped", reason=str(exc)))
            return drive.wait()
        session._verified()
        origin = drive.wait()
        if distance(origin, at_view) > .002 or abs(displacement(at_view, origin)[2]) > .35:
            raise MotionError("复拍期间车位移动，禁止抓放")
        if session._direct:
            fit = register(session._direct, session.stage, frame.points, stacked=False, image_order=True)
            check_envelope(session.nominal, fit.true_pose)
            checked_path(drive.field, fit.true_pose, fit.true_pose)
            if distance(origin, fit.true_pose) > .015 or abs(displacement(origin, fit.true_pose)[2]) > 3.5:
                raise MotionError("复拍与停稳 OPS 不一致，禁止抓放")
            pixels = fit.ground
        else:
            pixels = check_ring_geometry(frame.points)
        fresh = {}
        residuals = []
        for i, old in session.ring_targets.items():
            anchor = old.image_origin if old.image_origin is not None else session._ring_origin
            expected = transformed_uv(arm.poses, session.stage, i, session.nominal, old.uv,
                                      displacement(anchor, origin))
            residuals.append(math.dist(expected,pixels[i-1])/old.model.ppm)
            new = RingTarget(arm.poses, i, old.stacked, pixels, ground_plane=True)
            new.image_origin = origin
            new.source = "补行程地面复拍"
            fresh[i] = new
        if max(residuals) > 18.:
            raise MotionError("复拍环号或位移异常，禁止使用不一致的像素")
        session.ring_targets = fresh
        session.event(dict(type="ring_reobserve", frames=len(frame.stamps),
                           residuals_mm=residuals, anchor=pose_mm(origin)))
        return origin
    finally:
        session._release(static=True)
