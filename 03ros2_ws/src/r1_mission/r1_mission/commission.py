"""One command registry behind the console. Each command has one activity owner."""

from __future__ import annotations

import math
import time
from r1_base.link import bits
from r1_base.protocol import pack, ops
from .actuators import grip_holding, positions, ready
from .calibration import Calibration
from .drive import sync, zero
from .race_preflight import stationary
from .settings import Settings, integer, bounded, checked, raw, boolean
from .backlash import configure as configure_backlash
from .workcell_config import FACTORY, read_doc, update_file, merge, checked_pose
from .workcell_geometry import work_z_patch, Z_KEYS

ACTIONS = {
    "home",
    "fold",
    "move",
    "teach",
    "goto",
    "clear_fault",
    "torque",
    "servo_midpoint",
    "servo_tick",
    "grip",
    "tray",
    "grip_cal",
    "tray_cal",
    "tray_pose",
    "prepare",
    "work_z",
    "trim",
    "table_trim",
    "ops_zero",
    "ops_scale",
    "ops_bias",
    "rls_reset",
    "reset",
    "lens_capture",
    "lens_solve",
    "lens_clear",
    "lens_level",
    "calib_rect",
    "calib_auto",
    "calib_six",
    "scan_rings",
    "single_drop",
    "bind_ring",
    "calibrate_three_ring_drop",
    "fix",
    "fix_clear",
    "solve_ext",
    "extrinsic",
    "calibrate_table",
    "test_pick",
    "test_place",
    "test_grab",
    "stack_reference",
    "rings",
    "exposure",
    "qr_scan",
    "preflight",
    "field",
    "limits",
    "rotate",
    "view",
    "servo_speeds",
    "flyby_qr",
    "backlash",
    "measure_backlash",
    "measure_release",
    "apply_release",
}


def set_limits(paths, link, cancel, op, d):
    path = paths.arm
    original = read_doc(path)
    if op == "rotate":
        # The merged Settings below also checks the machine's saved Z limits.
        gate = bounded(d["z"], *FACTORY["z"], "旋转安全高度")
        patch = {"2": dict(rotate_min_z_mm=round(gate, 2))}
    else:
        changes = d["limits"]
        fields = ("min_limit", "max_limit", "speed_mm_s", "accel_mm_s2")
        patch = {str(i): {k: changes[a][k] for k in fields} for i, a in enumerate("zxr")}
        if "safe" in changes["z"]:
            patch["2"]["rotate_min_z_mm"] = changes["z"]["safe"]
    fragment = dict(arm_limits=patch)
    updated = Settings(paths, arm=merge(original, fragment))
    state = link.fresh()
    if not stationary(state) or any(state[k + "_stat"] & 32 for k in "zxr"):
        raise ValueError("限位写入要求底盘和机械臂静止")
    for k, v in positions(state).items():
        if ready(state, k):
            checked(k, v, updated.limits)
    try:
        result = sync(link, updated, grip=False, cancel=cancel)
        update_file(path, fragment, expected=original)
    except Exception as exc:
        # A partial board update must never make the readiness check green.
        # Restore the saved values where the controller still permits it.
        try:
            if not cancel.is_set():
                sync(link, Settings(paths), grip=False, cancel=cancel)
        except Exception as restore:
            raise RuntimeError(f"{exc}，回滚未确认，禁止发车 · {restore}") from exc
        raise
    return {k: result[k] for k in ("z_max_cmm", "x_max_cmm", "r_safe_z_cmm")}


def servo_sample(s, name, d):
    if "value" in d and d["value"] is not None:
        return raw(d["value"])
    if s[name + "_flags"] & 23 != 3 or (name == "tray" and s["tray_age_10ms"] > 5):
        raise ValueError("缺少新鲜、静止的舵机回读")
    return raw(s[name + "_pos"])


def scale_write(cfg, link, cancel, d):
    x, y = [round(bounded(d["scale_" + k], 0.90, 1.10, "倍率"), 4) for k in "xy"]
    mount = bounded(d.get("mount_deg", cfg.mount), -8.0, 8.0, "OPS 安装角")
    if not stationary(link.fresh()):
        raise RuntimeError("请先停稳")
    ack = link.request(
        "OPS_CTRL", ops(6, scale_x=x, scale_y=y, yaw_offset=math.radians(-mount)), receipt=True
    )
    link.wait(
        lambda s: (s["scale_x_x10000"], s["scale_y_x10000"])
        == (round(x * 10000), round(y * 10000)),
        0.4,
        after=ack["received_ns"],
        cancel=cancel,
    )
    cfg.edit(race=dict(scale_x=x, scale_y=y, mount_deg=mount))
    return dict(scale_x=x, scale_y=y, mount_deg=mount)


def dispatch(core, op, d):
    if op not in ACTIONS:
        raise ValueError("不支持的操作")
    link, cancel = core.link, core.cancel
    if op == "field":
        if d.get("route_revision", "") != (core.route.key if core.route else ""):
            raise ValueError("其他终端已更改路线，请刷新后重试")
        return core.layout(d["layout"])
    if op in ("rotate", "limits"):
        return set_limits(core.paths, link, cancel, op, d)
    if op == "reset":
        if not stationary(link.fresh()):
            raise ValueError("仅允许静止复机")
        link.request("SYS_CTRL", pack("SYS_CTRL", cmd=2, magic=0xA55A))
        return {"reset": "请复核四轮、重新回零并体检"}
    if op == "qr_scan":
        cfg = Settings(core.paths)
        if cfg.qr_override:
            code = core.qr.inject(cfg.qr_override, manual=True)
            return dict(text=code.raw_code)
        code = core.qr.scan(core.cameras["qr"], cancel, manual=True)
        return dict(text=code.raw_code)
    if op == "ops_zero":
        core.drive.transform = None
        return dict(epoch=zero(link, cancel))
    if op in ("ops_bias", "rls_reset"):
        if not stationary(link.fresh()):
            raise ValueError("请先停稳")
        if op == "ops_bias":
            return dict(epoch=link.request("OPS_CTRL", ops(4), timeout=15.5, attempts=1))
        return dict(result=link.request("SYS_CTRL", pack("SYS_CTRL", cmd=5)))
    if op == "clear_fault":
        k = d["axis"]
        if k not in ("z", "x", "r") or not stationary(link.fresh()):
            raise ValueError("清故障前请停稳并选择轴")
        link.request("ARM_CMD", pack("ARM_CMD", cmd=6, axis_or_param="zxr".index(k)))
        return dict(axis=k)
    cfg = Settings(core.paths)
    if op == "preflight":
        return core.preflight(cfg)
    if op == "flyby_qr":
        if core.route is None or core.route.key != d.get("route_revision"):
            raise ValueError("路线已经变化，请刷新后重试")
        enabled = boolean(d["enabled"], "飞越扫码")
        return core.flyby(cfg, enabled)
    if op == "ops_scale":
        core.drive.transform = None
        return scale_write(cfg, link, cancel, d)
    work = core.work(cfg)
    bench = Calibration(work, core.session, core.route)
    arm = work.arm
    if op in ("backlash", "measure_backlash"):
        return configure_backlash(bench, d, measure=op == "measure_backlash")
    if op == "apply_release":
        return bench.apply_release(d)
    if op == "servo_speeds":
        kind = d["kind"]
        spd = integer(d["speed"], 1, 4095, "舵机速度")
        if kind == "grip":
            cfg.edit(arm=dict(gripper=dict(speed=spd)))
        elif kind == "tray":
            cfg.edit(doc=dict(tray_turntable=dict(speed=spd)))
        else:
            raise ValueError("未知舵机")
        return dict(kind=kind, speed=spd)
    if op == "work_z":
        value = d.get("value")
        taught = bench.pose() if value is None else None
        key = d["key"]
        patch = work_z_patch(
            cfg.doc, cfg.limits, key, taught["z"] if taught else value, taught=taught
        )
        return cfg.edit(doc=patch).work_z
    if op == "trim" or op == "table_trim":
        x = bounded(d["x"], -5.0, 5.0, "X 微调")
        r = bounded(d["r"], -3.0, 3.0, "R 微调")
        if op == "trim":
            k = integer(d["ring"], 1, 3, "环号")
            return cfg.edit(doc=dict(ring_trim={str(k): dict(dx_mm=x, dr_deg=r)})).ring_trim
        return cfg.edit(doc=dict(turntable_trim=dict(x=x, r=r))).trims
    if op in ("teach", "view"):
        key = d["view"]
        row = bench.pose() if op == "teach" else d["pose"]
        if key == "place_view" and op == "teach":
            row["stack_z"] = getattr(cfg.place_view, "stack_z", None)
        pose = checked_pose(key, row, cfg.limits)
        if key == "travel" and pose["x"] > 5.0:
            raise ValueError("行车位要求 X ≤ 5 mm")
        patch = {key: pose}
        if key == "turntable_view" and row != cfg.doc.get(key):
            patch["turntable_calibration"] = None
        cfg.edit(doc=patch)
        return pose
    if op == "grip_cal":
        key = d["point"]
        if key not in ("closed", "center", "open"):
            raise ValueError("请选择夹爪标定点")
        v = servo_sample(bench.check(), "grip", d)
        fragment = dict(gripper={key + "_raw": v})
        candidate = Settings(cfg.paths, arm=merge(cfg.arm, fragment), doc=cfg.doc, race=cfg.race)
        if all(candidate.servo.get(k + "_raw") is not None for k in ("closed", "center", "open")):
            candidate.grip()
            sync(link, candidate, cancel=cancel)
        return cfg.edit(arm=fragment).servo
    if op == "tray_cal":
        i = integer(d["slot"], 0, 2, "槽位")
        tick = servo_sample(bench.check(), "tray", d)
        mask = int(cfg.tray.get("captured_mask", 0)) | 1 << i
        patch = dict(slot_positions={str(i): tick}, selected_slot=i, captured_mask=mask)
        return cfg.edit(doc=dict(tray_turntable=patch)).tray
    if op == "tray_pose":
        pose = bench.pose()
        patch = work_z_patch(cfg.doc, cfg.limits, Z_KEYS[3], pose["z"], taught=pose)
        patch["tray_turntable"]["load_pose"].update(x=pose["x"], r=pose["r"], saved=True)
        return cfg.edit(doc=patch).tray_pose()
    if op.startswith("lens_"):
        return bench.optics(op, d)
    if op.startswith("calib_"):
        return bench.color(op, d)
    if op == "exposure":
        camera = core.cameras[d["camera"]]
        camera.set_mode("qr" if camera.name == "qr" else d["mode"], force=True)
        return camera.diagnostics(verify=True)
    if op == "fix_clear":
        core.session.fixes.clear()
        return core.session.counts()
    if op == "solve_ext":
        return bench.solve()
    if op == "fix":
        return bench.capture_fix()
    if op == "bind_ring":
        return bench.bind_ring(d)
    if op == "rings":
        bench.at_view()
        return dict(centers=bench.rings(require=False))
    if op in ("torque", "servo_midpoint"):
        # Allow torque release and hardware midpoint (2048) even when grip_flags has bit 4
        # or safety_fault_code == 0x08 (SAFETY_FLAG_SERVO_OFF from wrap-past-0), while
        # keeping ESTOP, non-servo safety faults, ARCH_ACT, chassis-moving, and loaded guards.
        s = link.fresh()
        if (
            s["sys_flags"] & bits("ESTOP ARCH_ACT")
            or (s["safety_fault_code"] & ~8)
            or not stationary(s)
        ):
            raise RuntimeError("舵机操作前请先停稳底盘并确保无急停或联动")
        loaded = grip_holding(s, cfg)
        if op == "torque":
            enable = integer(d["enable"], 0, 1, "扭矩")
            if not enable and loaded:
                raise ValueError("持料时禁止卸扭矩")
            link.request("SERVO_CMD", pack("SERVO_CMD", cmd=2, servo_id=1, torque_en=enable))
            return dict(torque=enable)
        kind = d.get("kind", "grip")
        if kind not in ("grip", "tray"):
            raise ValueError("未知舵机")
        if kind == "grip" and loaded:
            raise ValueError("持料时禁止设置硬件中位")
        servo_id = 2 if kind == "tray" else 1
        ack = link.request(
            "SERVO_CMD",
            pack("SERVO_CMD", cmd=2, servo_id=servo_id, torque_en=0x80),
            receipt=True,
        )
        fresh = link.wait(
            lambda row: (row[kind + "_flags"] & 19) == 3
            and (kind != "tray" or row["tray_age_10ms"] <= 5),
            0.8,
            after=ack["received_ns"] + 30_000_000,
            cancel=cancel,
        )
        return dict(kind=kind, pos=fresh[kind + "_pos"])
    s = bench.check()
    arm.loaded = grip_holding(s, cfg)
    if op == "home":
        if not d.get("mechanical_zero") and not ready(s, "r"):
            raise ValueError("R 软回零需要先确认机械基准")
        if arm.loaded:
            raise ValueError("请先安全卸料")
        out = arm.home()
        if all(cfg.servo.get(k + "_raw") is not None for k in ("closed", "center", "open")):
            arm.grip("open")
        if cfg.tray.get("slot_positions", {}).get("0") is not None:
            arm.tray(0)
        return out
    if op == "servo_tick":
        tick = raw(d["value"])
        if d["kind"] == "tray":
            arm.tray_tick(tick)
        elif d["kind"] == "grip" and not arm.loaded:
            link.request(
                "SERVO_CMD",
                pack(
                    "SERVO_CMD", cmd=1, servo_id=1, pos_or_closed=tick, spd_or_open=cfg.grip_speed
                ),
            )
        else:
            raise ValueError("手动调节前请确认空爪和舵机")
        return dict(tick=tick)
    if op == "grip":
        return dict(position=arm.grip(d["mode"])["grip_pos"])
    if op == "tray":
        slot = integer(d["slot"], 0, 2, "槽位")
        actual = arm.tray(slot)
        cfg.edit(doc=dict(tray_turntable=dict(selected_slot=slot)))
        return dict(slot=slot, tick=actual["tray_pos"])
    if op == "prepare":
        if arm.loaded:
            raise ValueError("请先卸料")
        sync(link, cfg, cancel=cancel)
        arm.fold()
        arm.grip("open")
        arm.tray(0)
        return dict(grip="open", tray=0)
    if op == "fold":
        return arm.fold()
    if op == "move":
        axis = d["axis"]
        if axis not in ("z", "x", "r"):
            raise ValueError("未知轴")
        return arm.move({axis: checked(axis, d["value"], cfg.limits)}, axis=axis)
    if op == "goto":
        name = d["view"]
        if name not in ("travel", "qr_view", "turntable_view", "place_view"):
            raise ValueError("未知示教位置")
        return arm.move(checked_pose(name, cfg.doc.get(name), cfg.limits))
    if op == "scan_rings":
        return bench.scan_rings()
    if op == "single_drop":
        return bench.single_drop(d)
    if op == "calibrate_three_ring_drop":
        return bench.fine(d)
    if op == "extrinsic":
        return bench.extrinsic(d["stage"])
    if op == "calibrate_table":
        return bench.calibrate_table(d)
    if op == "test_pick":
        return bench.try_table(d)
    if op == "stack_reference":
        return bench.stacked()
    if op == "measure_release":
        return bench.trial(d, False, measure=True)
    if op in ("test_place", "test_grab"):
        return bench.trial(d, op == "test_grab")
    raise ValueError("未处理的操作")
