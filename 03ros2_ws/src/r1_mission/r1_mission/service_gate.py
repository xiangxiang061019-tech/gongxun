"""Shared access policy for the small, strongly typed bench services."""

from __future__ import annotations
import math
import time
from r1_base.protocol import bundle
from .race_preflight import stationary, safe_to_start, readback, fault
from .settings import Settings, centi
from .actuators import ready, independent_tray
from .arm_limits import check_target
from r1_base.link import bits
from .drive import sync, zero
from .commission import scale_write


class ServiceGate:
    def __init__(self, owner):
        self.core = owner
        self.upload = None

    def __call__(self, name, fields, parts):
        c = self.core
        cmd = fields.get("cmd")
        action = fields.get("action")
        if name == "SYS_CTRL" and cmd == 1:
            c.stop("ROS 急停")
            return 0
        if name == "SYS_CTRL" and cmd == 3 and fields.get("val0") == 0:
            return c.link.request(*parts[0])
        if name == "ARM_CMD" and cmd == 4:
            if c.owner.locked():
                c.cancel.set()
            return c.link.request(*parts[0])
        if name == "TRAJ_CTRL" and action == 3:
            if c.drive.active and c.drive.active[0] == fields["token"]:
                c.cancel.set()
            self.upload = None
            return c.link.request(*parts[0])
        if name == "TRAJ_CTRL" and action == 2:
            if not c.drive.active or c.drive.active[0] != fields["token"] or c.cancel.is_set():
                raise ValueError("拒绝过期续约")
            return c.link.request(*parts[0])
        c._enter(name)
        try:
            s = c.link.fresh()
            if not stationary(s):
                raise RuntimeError("单步服务要求底盘静止")
            cfg = Settings(c.paths)
            if name == "TRAJ_UPLOAD" or name == "TRAJ_CTRL":
                return self.leg(name, fields, parts, s, cfg)
            self.upload = None
            if name == "OPS_CTRL":
                if cmd == 1:
                    c.drive.transform = None
                    return zero(c.link, c.cancel)
                if cmd == 6:
                    c.drive.transform = None
                    scale_write(cfg, c.link, c.cancel, fields)
                    return 0
                if cmd in (2, 3, 4):
                    c.drive.transform = None
                return c.link.request(*parts[0], timeout=15.5 if cmd == 4 else 0.8, attempts=1)
            if name == "SYS_CTRL":
                if cmd == 3:
                    readback(c.link.fresh(diag=True), cfg)
                    s = c.link.fresh()
                    if (
                        fault(s) or not stationary(s) or s["sys_flags"] & bits("ARCH_ACT")
                        or not all(ready(s, k) for k in "zxr")
                        or not -50 <= s["x_cmm"] <= 500 or s["z_cmm"] < centi(cfg.r_safe_z)
                    ):
                        raise RuntimeError("调轮要求三轴就绪、收回 X 并抬高 Z")
                if cmd == 2:
                    c.ready_session = None
                return c.link.request(*parts[0])
            if fault(s) and not (name == "ARM_CMD" and cmd == 6):
                raise RuntimeError(fault(s))
            if name == "ARM_CMD":
                if cmd == 7 and fields["axis_or_param"] not in (4, 7, 8, 9, 10):
                    param = fields["axis_or_param"]
                    if (
                        param not in (1, 2, 3, 5, 6)
                        or fields["z_final_cmm"]
                        != centi(
                            (
                                cfg.z_max,
                                cfg.x_max,
                                cfg.r_safe_z,
                                None,
                                cfg.r_backlash_deg,
                                cfg.x_backlash_mm,
                            )[param - 1]
                        )
                        or fields["x_final_cmm"]
                    ):
                        raise ValueError("限位必须来自已保存的控制台数值")
                    sync(c.link, cfg, cancel=c.cancel)
                    return 0
                if cmd in (1, 2):
                    readback(c.link.fresh(diag=True), cfg)
                    if cmd == 1 and fields["axis_or_param"] not in (0, 1, 2):
                        raise ValueError("无效轴编号")
                    axes = "zxr" if cmd == 2 else "zxr"[fields["axis_or_param"]]
                    for k in axes:
                        check_target(
                            cfg,
                            k,
                            fields[k + ("_final_cdeg" if k == "r" else "_final_cmm")] / 100.0,
                        )
                        if fields[k + "_spd_x10"] > round(
                            cfg.limits[k]["speed_mm_s"] * 10
                        ) or fields[k + "_acc"] > round(cfg.limits[k]["accel_mm_s2"]):
                            raise ValueError("速度或加速度超过用户限值")
                    if cmd == 2 and fields["z_lift_gate_cmm"] != centi(cfg.r_safe_z):
                        raise ValueError("旋转门槛与控制台不符")
                if cmd in (3, 5) and (
                    fields["axis_or_param"] != 0
                    and (not ready(s, "z") or s["z_cmm"] < centi(cfg.r_safe_z))
                    or s["grip_flags"] & 32
                ):
                    raise ValueError("请空爪并将 Z 回零至安全位")
            if name == "SERVO_CMD":
                if cmd == 3:
                    a, _, b = cfg.grip()
                    if (fields["pos_or_closed"], fields["spd_or_open"]) != (a, b):
                        raise ValueError("夹爪边界与标定不一致")
                if cmd == 4:
                    readback(c.link.fresh(diag=True), cfg)
                    independent_tray(c.link.fresh(), cfg)
                if cmd == 2 and s["grip_flags"] & 32 and not fields["torque_en"]:
                    raise ValueError("持料时禁止卸扭矩")
            return c.link.request(*parts[0])
        except Exception:
            c._halt_moving()
            raise
        finally:
            c._leave()

    def leg(self, name, f, parts, state, cfg):
        """An individual bench leg is legal only against the current plan and binding."""
        c = self.core
        d = c.drive
        safe_to_start(state, cfg)
        readback(c.link.fresh(diag=True), cfg)
        d.pose(state)
        d.cfg = cfg
        if name == "TRAJ_UPLOAD":
            self.upload = None
            if not c.route or d.field is not c.route.field:
                raise ValueError("未绑定当前预览路线")
            for leg in c.route.legs:
                if (
                    bundle(
                        f["token"],
                        round(min(90.0, 2 * leg.seconds + 6.0) * 1000),
                        d.transform.wire(),
                        [p.payload() for p in leg.segments],
                        flags=leg.flags,
                    )
                    == parts
                ):
                    break
            else:
                raise ValueError("上传内容并非已核验的整腿轨迹")
            for kind, data in parts:
                d.check()
                c.link.request(kind, data)
            self.upload = (
                c.route.key,
                d.epoch,
                d.transform,
                c.link.session,
                f["token"],
                time.monotonic() + 2.0,
                leg,
            )
            return 0
        entry, self.upload = self.upload, None
        if f["action"] == 4:
            if (
                f["mode"]
                or f["vmax_mms"] != 245
                or f["wmax_cdps"] != 3200
                or f["timeout_ms"] != 4500
                or not f["token"]
            ):
                raise ValueError("微动需要已校验的站内限速与超时")
            theta = -d.transform.yaw_offset
            x, y = f["dx_dmm"] * 0.1, f["dy_dmm"] * 0.1
            d.nudge(
                math.cos(theta) * x - math.sin(theta) * y,
                math.sin(theta) * x + math.cos(theta) * y,
                f["dyaw_cdeg"] * 0.01,
                token=f["token"],
            )
            return 0
        if (
            f["action"] != 1
            or not entry
            or not c.route
            or time.monotonic() > entry[-2]
            or entry[:5] != (c.route.key, d.epoch, d.transform, c.link.session, f["token"])
        ):
            raise RuntimeError("单腿轨迹未上传或已失效")
        d._act(f["token"], parts[0][1], 2 * entry[-1].seconds + 6.0)
        d.finish()
        return 0
