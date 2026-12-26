"""ROS adapters for static images, field checks and per-run station data."""
import json
import math
import os
from pathlib import Path
import time

from .drive_plan import Pose
from .camera_ops_extrinsic import active
from .station_calibration import FIXED, profile, view_pose
from .station_nudge import MotionError
from .station_session import StationSession
from .workcell_config import chassis_quiet, read_doc


def frame_time(node, msg):
    """Use camera exposure/header time. A late callback cannot refresh an old image."""
    stamp = msg.header.stamp
    stamp_ns = int(stamp.sec)*1_000_000_000 + int(stamp.nanosec)
    age = (node.get_clock().now().nanoseconds-stamp_ns)*1e-9
    captured = time.monotonic()-age if stamp_ns > 0 and 0. <= age < .6 else -math.inf
    return dict(stamp_ns=stamp_ns, captured=captured)


def station_diag_problem(d):
    """Same health test for admission and invalidating a bench reference.

    link_alive reflects an enabled command stream. It is normally false while
    acquiring a stationary image and is not a transport health indicator.
    """
    if d.get("serial_connected") != "True":
        return "工位底盘串口未连接"
    if d.get("emergency_stop") != "False":
        return "工位底盘急停或急停状态未知"
    if d.get("motor_ready") != "True":
        return "工位底盘电机未就绪"
    try:
        flags = int(d.get("safety_flags"), 16)
    except (ValueError, TypeError):
        return "工位底盘安全标志无效"
    if flags < 0 or flags & 0x15:
        return "工位底盘安全故障 " + str(d["safety_flags"])
    if d.get("motion_blocker"):
        return d["motion_blocker"]
    if d.get("pose_valid") != "True":
        return "工位 OPS 定位无效"
    if d.get("motion_ready") == "False" or d.get("message") not in ("ready", ""):
        return d.get("message") if d.get("message") not in (None, "", "ready") else "工位底盘未就绪"
    try:
        age = float(d.get("status_age_s"))
    except (TypeError, ValueError, OverflowError):
        return "工位下位机状态时间无效"
    if not 0 <= age < .25:
        return "工位下位机状态过期"
    if d.get("restart"):
        return "下位机重启或运行时间无效，请重新登记车位"
    if d.get("diagnostic_gap"):
        return "工位底盘诊断中断，请重新登记车位"
    return ""


def diag_reason(node):
    if reason := node._arm_stop_reason():
        return reason
    if not 0 <= time.monotonic() - node._dock_diag_at <= .60:
        return "工位底盘诊断已过期"
    return station_diag_problem(node._latest_base_diag or {})


def alignment_views(path, live):
    """Read only the three used views if unrelated pick/QR data is absent or invalid."""
    from .arm_executor import AxisPose, PlaceView, WorkcellPoses
    from .workcell_config import calibrated_profiles, calibration, checked_pose
    from .workcell_geometry import resolved_doc
    limits = calibration(live=live)
    data = read_doc(path)
    # Alignment-only uses the ground view at both levels. Keep unrelated
    # legacy pick/tray and stack settings out of the explicit-view path.
    keys = ("travel", "turntable_view", "place_view")
    for key in keys:
        raw = data.get(key)
        if not isinstance(raw, dict) or not all(k in raw for k in "xr"):
            raise ValueError(f"请先在机械臂页示教或保存 {key}")
    if any(data[key].get("z") is None for key in keys):
        data = resolved_doc(path, data, limits)
    poses = WorkcellPoses(limits=limits)
    poses.camera_ops_extrinsic = data.get("camera_ops_extrinsic")
    poses.camera_ops_mode = data.get("camera_ops_mode", "auto")
    for key in keys:
        view = checked_pose(key, {k: data[key][k] for k in "zxr"}, limits)
        if key == "place_view" and data[key].get("stack_z") is not None:
            try:
                view["stack_z"] = checked_pose(key, data[key], limits)["stack_z"]
            except (ValueError, TypeError, OverflowError):
                # Legacy ground-only runs ignore an unusable optional stack
                # height. It must never enter the command allowlist.
                pass
        setattr(poses, key, (PlaceView if key == "place_view" else AxisPose)(**view))
    for k in "zxr":
        speed, accel = k + "_speed", k + "_accel"
        v, a = calibrated_profiles(limits, k, data.get(speed, getattr(poses, speed)),
                                    data.get(accel, getattr(poses, accel)))
        setattr(poses, speed, int(v))
        setattr(poses, accel, int(a))
    cal_path = Path(os.environ.get("R1_CONFIG_HOME") or Path.home() / ".config") / "r1_ui" / "arm_calibration.json"
    try:
        gripper = read_doc(cal_path).get("gripper")
    except Exception:
        gripper = None
    if isinstance(gripper, dict):
        gs = gripper.get("speed")
        if type(gs) is int and 0 <= gs <= 4095:
            poses.grip_speed = gs
        op = gripper.get("open_raw")
        if type(op) is int and 0 <= op <= 4095:
            poses.fallback_open_pos = op
    poses.move_timeout_s = float(data.get("move_timeout_s", poses.move_timeout_s))
    if active(poses):
        poses.auto_safe_z = max(limits["z"]["safe"], poses.travel.z)
    return poses


def travel_pose_only(path, live):
    """Read only the saved travel pose and axis limits for plain map-* runs."""
    from .arm_executor import AxisPose, WorkcellPoses
    from .workcell_config import calibrated_profiles, calibration, checked_pose
    from .workcell_geometry import Z_KEYS, work_heights
    limits = calibration(live=live)
    data = read_doc(path)
    raw = data.get("travel")
    if not isinstance(raw, dict) or not all(k in raw for k in "xr"):
        raise ValueError("请先在机械臂页示教或保存 travel")
    if raw.get("z") is None or any(k in data for k in (*Z_KEYS, "hand_eye")):
        _, safe_z = work_heights(data, limits)
    else:
        safe_z = float(data.get("auto_safe_z", max(limits["z"]["safe"], raw["z"])))
    if raw.get("z") is None:
        raw = dict(raw, z=safe_z)
    view = checked_pose("travel", {k: raw[k] for k in "zxr"}, limits)
    poses = WorkcellPoses(limits=limits, auto_safe_z=safe_z)
    poses.travel = AxisPose(**view)
    for k in "zxr":
        speed, accel = k + "_speed", k + "_accel"
        v, a = calibrated_profiles(limits, k, data.get(speed, getattr(poses, speed)),
                                    data.get(accel, getattr(poses, accel)))
        setattr(poses, speed, int(v))
        setattr(poses, accel, int(a))
    poses.move_timeout_s = float(data.get("move_timeout_s", poses.move_timeout_s))
    return poses


def preflight(node, poses, *, align_only=False):
    if not node.enable_visual_align:
        raise MotionError("纯纠偏必须启用视觉对准" if align_only else "比赛抓放必须启用视觉对准")
    if not (node._ops_corrector.cfg.enabled and node._ops_corrector.cfg.correct_yaw
            and node.publish_map_to_odom):
        if align_only:
            raise MotionError("纯纠偏必须启用固定站 OPS 更新、偏航修正和地图 TF")
        raise MotionError("比赛工位必须启用固定站 OPS 更新、偏航修正和地图 TF")
    ext = active(poses)
    layers = ("rings", "turntable") if align_only else ("rings", "stacking", "turntable")
    for layer in (("turntable",) if ext else layers):
        node._station_store.load(layer, view_pose(poses, layer))
    if ext and not align_only and not getattr(poses, "hand_eye", None):
        raise MotionError("看图直抓必须先完成手眼标定")
    if not align_only and getattr(poses, "hand_eye", None):
        from .workcell_geometry import Z_KEYS
        from .ring_assist import RingTarget, nominal_ring
        if not all(k in poses.work_z for k in Z_KEYS):
            raise MotionError("请先完成四个工作 Z 示教")
        if poses.below_grab.enabled:
            from .below_grab import prepare_below
            try:
                prepare_below(poses)
            except (ValueError, TypeError, KeyError, OverflowError) as exc:
                raise MotionError(str(exc)) from exc
        field = getattr(getattr(node, "drive", None), "field", None)
        for stacked in (False, True):
            for idx in (1, 2, 3):
                ring = None if ext else RingTarget(poses, idx, stacked)
                if ring and ring.direct_hit():
                    continue
                stages = ("STORAGE_2",) if stacked else ("ROUGH_1", "ROUGH_2", "STORAGE_1")
                for stage in stages:
                    cp = next((p for p in node.mission.checkpoints if p.stage == stage), None)
                    if cp is None:
                        raise MotionError(f"缺少 {stage} 的地图坐标，无法校验补行程")
                    origin = Pose(cp.x, cp.y, math.radians(cp.yaw_deg))
                    if ext:
                        ring = nominal_ring(poses, stage, origin, idx)
                    ring.plan(stage, field, origin, origin, origin)
    for cp in node.mission.checkpoints:
        if (cp.stage in FIXED and not ext) or cp.stage.startswith("RAW_") or (not align_only and cp.stage == "QR_SCAN"):
            node._station_store.offset(cp.stage)


def stacking_allowed(node, stage):
    if (stage != "STORAGE_2" or not node.stacking_fallback_to_ops
            or node._rough2_health is None or diag_reason(node)):
        return False
    with node._ops_lock:
        history = node._ops_corrector.history
        return bool(history and history[-1].accepted and history[-1].stage == "ROUGH_2"
                    and node._rough2_health == node._station_faults)


def make_session(node, cp, *, bench=None, layer=None):
    stage = cp.stage
    align_only = bench is None and getattr(node, "_active_align_only", False)
    layer = layer or ("rings" if align_only and stage == "STORAGE_2" else profile(stage))
    nominal = Pose(cp.x, cp.y, math.radians(cp.yaw_deg))
    read = (lambda: node._drive_reading(station=True)) if bench is None else bench.read
    guard = lambda: diag_reason(node)

    def quiet(item):
        return chassis_quiet(node._latest_base_diag or {}, time.monotonic()-node._dock_diag_at,
                             item.velocity)

    def poses():
        from .workcell_geometry import resolved_doc
        raw = read_doc(node._poses_path)
        if align_only and all((raw.get(k) or {}).get("z") is not None
                              for k in ("travel", "turntable_view", "place_view")):
            return raw
        limits = getattr(node.arm_executor.poses, "limits", None)
        return resolved_doc(node._poses_path, raw, limits) if limits else raw

    def camera(layer):
        return node._read_obs("_vision_turntable" if layer == "turntable" else "_vision_rings")

    def event(data):
        record = dict(stage=stage, **data)
        if bench:
            bench.event(record)
        elif node.recorder.active:
            node.recorder.record_station_event(record)
        if data["type"] != "capture":
            node.get_logger().info("[station] " + json.dumps(record, ensure_ascii=False))

    def fallback():
        return bench is None and not align_only and stacking_allowed(node, stage)

    def reload_vision():
        # The vision node reloads the selected detector synchronously on
        # set_mode(reset_history=True). Read parameters on each invocation.
        mode = {"rings": "ring_station", "stacking": "ring_stacking",
                "turntable": "turntable"}[layer]
        ok, reason = node._set_vision_mode(mode, True)
        if not ok:
            raise MotionError("标定已保存，视觉热重载失败 " + reason)

    def static_guard():
        diag = node._latest_base_diag or {}
        try:
            if int(diag.get("actual_valid_mask", -1)) != 15:
                return "静态采样时四轮反馈无效"
            rpm = diag.get("wheel_rpm")
            if rpm is not None:
                values = rpm.split(",") if isinstance(rpm, str) else rpm
                if len(values) != 4 or any(float(v) for v in values):
                    return "静态采样时检测到非零轮速指令"
        except (ValueError, TypeError, OverflowError):
            return "静态采样时四轮指令或反馈无效"
        return ""

    motion = node.drive.station_motion(read, quiet, guard)
    motion.static_guard = static_guard
    motion.feedback_detail = lambda: getattr(node, "_odom_rejection", "")
    current = view_pose(poses(), layer)
    if current != view_pose(node.arm_executor.poses, layer):
        raise MotionError("任务中观测位已变化，禁止使用旧机械臂参数")
    session = StationSession(stage, nominal, motion=motion, arm=node.arm_executor,
                          store=node._station_store, poses=poses, position=node._read_arm_state,
                          wait_arm=node._wait_arm_window if not bench else bench.wait_arm,
                          vision=node._set_vision_mode, read_frame=camera, event=event,
                          update=node._on_station_visual_aligned if not bench else bench.preview,
                          fallback=fallback, enable=(lambda: None) if not bench else bench.enable,
                          reload_vision=reload_vision, layer=layer, align_only=align_only)
    if stage in FIXED:
        from .camera_recovery import recover_view
        session.local_bench = getattr(bench, "camera_origin", None) == "local_only"
        session.recover_view = lambda: recover_view(node, session)
        cfg = getattr(getattr(node, "_ops_corrector", None), "cfg", None)
        session.ops_limits = (getattr(cfg, "max_xy_corr_m", .15), getattr(cfg, "max_yaw_corr_deg", 12.))
    if bench is None and stage in FIXED and getattr(node.drive, "ops_fast_route", False):
        index = getattr(node, "current_index", -1)
        legs = getattr(node, "_legs", ()) or ()
        if 0 <= index < len(legs)-1:
            session.next_leg = legs[index+1]
    return session
