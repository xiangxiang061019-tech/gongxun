"""Six independent evidence groups. Missing telemetry cannot be a green check."""

from __future__ import annotations
import math
import time

from r1_base.link import bits
from r1_vision.optics_undistort import current
from .settings import centi
from .arm_limits import near_endpoint

WHEELS = ("fl_rpm_x10", "fr_rpm_x10", "rr_rpm_x10", "rl_rpm_x10")
AXES = "zxr"


def stationary(state):
    return (
        bool(state["sys_flags"] & bits("STOPPED"))
        and state["traj_state"] != 3
        and max(abs(state[k]) for k in WHEELS) <= 10
        and math.hypot(state["vx_mms"], state["vy_mms"]) < 15
        and abs(state["wz_cdps"]) < 170
    )


def fault(state):
    if state["sys_flags"] & bits("ESTOP SAFE_FAULT") or state["safety_fault_code"]:
        return f"底盘安全故障 0x{state['safety_fault_code']:02X}"
    if state["wheel_fault_mask"] & 15:
        return f"车轮堵转或掉线 0x{state['wheel_fault_mask']:02X}"
    for k in AXES:
        if state[k + "_fault"] or state[k + "_stat"] & 128:
            return f"{k.upper()} 轴故障 0x{state[k + '_fault']:02X}"
    if (state["grip_flags"] | state["tray_flags"]) & 16:
        return "舵机故障"
    return ""


def safe_to_start(state, cfg):
    why = fault(state)
    if why:
        raise RuntimeError(why)
    if not stationary(state) or state["wheel_fault_mask"] != 240:
        raise RuntimeError("四轮未在线静止")
    need = bits("LINK MOTORS_OK OPS_OK GYRO_OK OPS_ZUPT")
    if state["sys_flags"] & need != need or state["ops_age_ms"] > 60:
        raise RuntimeError("OPS 未锁止或融合姿态过期")
    from .route import at_qr_view

    qr_prepared = cfg.flyby_qr and at_qr_view(cfg, state)
    if (
        any(state[k + "_stat"] & 0xBF != 18 for k in AXES)
        or state["sys_flags"] & bits("ARCH_ACT")
        or not -50 <= state["x_cmm"] <= 500
        or state["z_cmm"] < centi(cfg.r_safe_z)
        or state["z_cmm"] > centi(cfg.z_max) + 30
        or cfg.travel is None
        or (
            not qr_prepared
            and not near_endpoint(cfg, "r", cfg.travel.r, state["r_cdeg"], 50)
        )
    ):
        raise RuntimeError("请完成回零并收回至行车位")
    if state["grip_flags"] & 32:
        raise RuntimeError("发车时夹爪内仍有物料")


def readback(diag, cfg):
    expected = (centi(cfg.z_max), centi(cfg.x_max), centi(cfg.r_safe_z))
    got = tuple(diag[k + "_cmm"] for k in ("z_max", "x_max", "r_safe_z"))
    if got != expected:
        raise RuntimeError(f"限位回读 {got} 与保存值 {expected} 不符")
    values = diag.get("r_backlash_cdeg"), diag.get("x_backlash_cmm")
    expected = centi(cfg.r_backlash_deg), centi(cfg.x_backlash_mm)
    if values != expected:
        raise RuntimeError(f"回程间隙回读 {values} 与保存值 {expected} 不符")
    return True


def rates(history):
    if len(history) < 15:
        raise ValueError("等待至少 15 帧状态")
    rows = history[-45:]
    first, last = rows[0], rows[-1]
    dt = ((last["tick_ms"] - first["tick_ms"]) & 0xFFFFFFFF) / 1000
    if not 0.15 < dt < 1.2:
        raise ValueError("下位机时钟不连续")
    return ((last["ops_seq"] - first["ops_seq"]) & 65535) / dt, (len(rows) - 1) / dt


def inspect(link, cfg, cameras):
    try:
        state = link.fresh()
        diag = link.fresh(diag=True)
        with link.cv:
            history = list(link.history)
        op_hz, hz = rates(history)
    except Exception as exc:
        state = diag = {}
        op_hz = hz = 0.0
        error = str(exc)
    else:
        error = ""
    checks = []

    def check(label):
        def call(fn):
            try:
                result = fn()
                checks.append(dict(label=label, ok=True, detail=result))
            except Exception as exc:
                checks.append(
                    dict(
                        label=label,
                        ok=False,
                        detail=error
                        if error and not state and isinstance(exc, KeyError)
                        else str(exc),
                    )
                )

        return call

    @check("01OPS-V3.1")
    def ops():
        need = bits("POSE_VALID ZUPT_LOCKED GYRO_VALID IMU_VALID ENCODER_QUIET", "ops_flags")
        flags = diag["ops_flags"]
        if (
            flags & need != need
            or flags & bits("DEGRADED IMUCAL_BUSY", "ops_flags")
            or state["ops_age_ms"] > 60
            or not 90 <= op_hz <= 110
            or not state["ops_epoch_id"]
        ):
            raise ValueError(f"检查 ZUPT、编码器、IMU 或链路频率 {op_hz:.1f} Hz")
        bias = (diag["ops_b53_mdps"], diag["ops_b52_mdps"])
        if max(map(abs, bias)) >= 32767:
            raise ValueError("零偏反馈饱和")
        return f"{op_hz:.1f} Hz · ZUPT · 零偏 {bias} mdps"

    @check("F429-V6.2")
    def base():
        fw = diag["fw_build_id"]
        if (
            not (fw == 0x00060002 or (fw >> 8) == 0x000602)
            or state["proto_schema"] != 0x0202
            or not 45 <= hz <= 55
            or not state["sys_flags"] & bits("GYRO_OK")
            or any(diag["rls_" + k] == 0 for k in ("kx", "ky", "kw"))
        ):
            raise ValueError("检查版本、50 Hz、EKF 和 RLS")
        return f"{hz:.1f} Hz · EKF {diag['ekf_max_us']} µs · RLS {diag['rls_kx']}/{diag['rls_ky']}/{diag['rls_kw']}"

    @check("电机与双舵机")
    def motors():
        safe_to_start(state, cfg)
        if (
            any(state[k + "_flags"] & 31 != 11 for k in ("grip", "tray"))
            or state["tray_age_10ms"] > 5
        ):
            raise ValueError("夹爪或托盘未静止、无扭矩或状态过期")
        a, _, b = cfg.grip()
        if (a, b) != (diag["grip_closed_raw"], diag["grip_open_raw"]):
            raise ValueError("夹爪标定上下界未回读")
        return "四轮在线静止 · 三轴已回零折叠 · 夹爪与托盘在线"

    @check("限位与旋转门槛")
    def limits():
        readback(diag, cfg)
        return f"Z {cfg.z_max:g} · X {cfg.x_max:g} · 旋转 Z ≥ {cfg.r_safe_z:g} mm"

    @check("相机与零拷贝")
    def camera():
        keys = ("main",) if cfg.qr_override else ("main", "qr")
        for key in keys:
            row = cameras[key]
            if (
                not all(
                    row.get(k)
                    for k in ("open", "shm", "exposure_locked", "wb_locked", "direct_decode")
                )
                or row["buffers"] < 4
                or row["error"]
            ):
                raise ValueError(key + " 采集、锁曝或共享缓冲不可用")
            if key == "main" and (
                row["source"] != "soe"
                or not row["fast_supported"]
                or row["age_ms"] is None
                or row["age_ms"] > 150
                or row["hz"] < 25
            ):
                raise ValueError("主相机需要 SOE 时标、稳定帧率及 1080p30 能力")
        if cfg.qr_override:
            return f"主相机已锁定 · 扫码临时自动下发 ({cfg.qr_override}) · BGR 直写"
        return "主相机已锁定 · 扫码相机按需启用 · BGR 直写"

    @check("光学与手眼")
    def optics():
        cfg.complete(lens=current((1920, 1080), cfg.paths.optics))
        return "内参、三环外参、手眼、工作 Z 与示教完整"

    return dict(ok=all(row["ok"] for row in checks), checks=checks, stamp_ns=time.monotonic_ns())
