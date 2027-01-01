"""Feedback-confirmed arm and two servos. Distances in mm, angles in degrees."""

from __future__ import annotations
import math
import threading
import time
from r1_base.link import bits
from r1_base.protocol import pack, ARM_ARCH_WAIT_TRAY
from .drive import sync
from .recorder import recorded
from .race_preflight import fault, stationary, readback
from .settings import centi, raw, checked, reachable_top
from .arm_limits import angular_gap, check_target, trims

POS = {"z": "z_cmm", "x": "x_cmm", "r": "r_cdeg"}
TOL = {"z": 35, "x": 35, "r": 48}


def positions(state):
    return {k: state[name] * 0.01 for k, name in POS.items()}


def ready(state, k):
    return state[k + "_stat"] & 0xBF == 18 and not state[k + "_fault"]


def _clamp_axis(cfg, k, value):
    lim = cfg.limits[k]
    return max(lim["min_limit"], min(lim["max_limit"], float(value)))


def grip_holding(state, cfg=None, *, strict=False, carry=False):
    """Confirm grasp via MCU flag or gentle-claw gap+load (avoids bending 3D-printed jaws).

    Once grip('pick') strictly confirms a puck, carry=True allows the high-torque
    HX-30HM metal gearbox to relax into its 1-tick PWM deadband (load=0%) while
    still verifying online + torque-enabled + jaw stays closed.
    """
    flags = state["grip_flags"]
    mask = 31 if strict else 27
    if flags & mask != 11:
        return False
    if flags & 32:
        return True
    if cfg is None:
        return False
    try:
        closed, _, opened = cfg.grip()
    except ValueError:
        return False
    sign = 1 if opened >= closed else -1
    gap = sign * (state["grip_pos"] - closed)
    span = sign * (opened - closed)
    if carry:
        return -8 <= gap <= min(280, span - 16)
    load = state.get("grip_load_pct", 0)
    if not (0 <= gap <= min(260, span - 16)):
        return False
    if strict:
        return (gap >= 2 and load >= 2) or load >= 4
    return (gap >= 1 and load >= 2) or (gap >= 2 and load >= 1) or load >= 3


def independent_tray(state, cfg):
    """Manual rotation is distinct from the claimed, coordinated arch."""
    if fault(state) or not stationary(state) or state["sys_flags"] & bits("ARCH_ACT"):
        raise RuntimeError("独立换槽要求底盘静止且无故障或联动")
    if not all(ready(state, k) for k in "zxr") or state["z_cmm"] < centi(cfg.r_safe_z):
        raise RuntimeError("独立换槽需要三轴就绪并抬高 Z")
    try:
        pose = cfg.tray_pose()
    except ValueError:
        if state["z_cmm"] < reachable_top(cfg.z_max) or not -50 <= state["x_cmm"] <= 500:
            raise RuntimeError("未示教装卸位，须收臂并升至顶部后才能标定换槽")
        return
    if (
        angular_gap(state["r_cdeg"], centi(pose["r"])) <= 1800 + centi(cfg.r_backlash_deg)
        and state["z_cmm"] < centi(pose["z"]) + 1000
    ):
        raise RuntimeError("腕部仍在托盘扇区，请先抬至装卸位上方 10 mm")


def command(
    cfg,
    target,
    *,
    slot=None,
    axis=None,
    short=False,
    loaded=False,
    wait_tray=False,
    clear_tray=False,
    level=False,
    z_from=None,
):
    """Compile a bounded single/arch. No inferred increase of the rotation gate."""
    if level and (axis is not None or slot is not None or short or loaded):
        raise ValueError("等高修正只允许静止空爪")
    if (wait_tray or clear_tray) and (slot is None or axis is not None or short):
        raise ValueError("托盘联动需要带槽号的拱门转运")
    if wait_tray and clear_tray:
        raise ValueError("托盘指令冲突")
    keys = "zxr" if axis is None else axis
    values = {}
    for k in keys:
        a = cfg.limits[k]
        spd = float(a["speed_mm_s"])
        acc = float(a["accel_mm_s2"])
        if k == "r" and loaded:
            spd = min(spd, 155.0)
            acc = min(acc, 420.0)
        elif k == "z" and not short:
            if target["z"] > cfg.z_max - 3.5:
                spd = min(spd, 28.0)
                acc = min(acc, 600.0)
            elif z_from is not None and target["z"] > z_from + 1.0:
                spd = min(spd, 240.0)
                acc = min(acc, 850.0)
            else:
                spd = min(spd, 260.0)
                acc = min(acc, 1050.0)
        values.update(
            {
                k + "_spd_x10": round(spd * 10),
                k + "_acc": round(acc),
                k + ("_final_cdeg" if k == "r" else "_final_cmm"): check_target(cfg, k, target[k]),
            }
        )
    if axis is not None:
        if axis not in POS or slot is not None or (short and axis != "z"):
            raise ValueError("单轴指令组合无效")
        return pack(
            "ARM_CMD", cmd=1, axis_or_param="zxr".index(axis), flags=8 if short else 0, **values
        )
    gate = centi(cfg.r_safe_z)
    end = values["z_final_cmm"]
    margin = 1000
    # Travel well above the work piece only when a vertical approach is needed.
    if level:
        if end < gate:
            raise ValueError("悬停过低，禁止旋转")
        cruise = end
    elif short:
        # Full 18 mm cruise. Release only after horizontal axes have stopped.
        # Keep the interlock independent of encoder quantization at the hover.
        cruise = end + 1800
        if cruise < gate:
            raise ValueError("低位 18 mm 下探须在悬停完成后单轴执行")
    elif end >= centi(cfg.transfer_z):
        cruise = end
    else:
        cruise = max(gate, centi(cfg.transfer_z), end + margin)
        if cruise < gate + 500:
            cruise = max(cruise, min(gate + 500, reachable_top(cfg.z_max)))
    if cruise > centi(cfg.z_max):
        raise ValueError("拱门高度超过 Z 上限")
    if cruise > reachable_top(cfg.z_max):
        # An unaligned upper limit is not an encoder count. Preserve the
        # rotation floor, the full approach margin and the saved coordinates.
        top = reachable_top(cfg.z_max)
        if short or top < max(gate, centi(cfg.transfer_z)) or (end < cruise and end + margin > top):
            raise ValueError("Z 编码器在上限内无法满足拱门净空，请核对工作高度")
        if end == cruise:
            values["z_final_cmm"] = top
        cruise = top
    flags = 2 if level else (0 if loaded else 2) | (8 if short else 0)
    if slot is not None:
        values.update(tray_pos=cfg.slot(slot), tray_spd=cfg.tray_speed)
        flags |= 1
        if wait_tray:
            flags |= ARM_ARCH_WAIT_TRAY
            # The MCU applies SHORT_DROP only to ARCH_LAND, never to the
            # rise or to an unconfirmed tray. No guarded partial descent.
            if 0 < cruise - end <= 2500:
                flags = (flags & ~4) | 8
        if clear_tray:
            # TRANSFER_TRAY is launched on the rising gate, unlike WAIT_TRAY.
            # Do not rotate a loaded slot through a wrist still in the tray.
            gate = max(gate, centi(cfg.tray_pose()["z"]) + margin)
            if gate > cruise:
                raise ValueError("托盘上方缺少预转净空")
            # Leave the 10 mm tray interlock at its measured height. A
            # further 5 mm of available stroke lets the encoder cross it
            # during the rise rather than waiting at a zero-speed endpoint.
            if end < gate:
                cruise = max(cruise, min(gate + 500, reachable_top(cfg.z_max)))
            elif end == gate and end + margin <= reachable_top(cfg.z_max):
                cruise = max(cruise, end + margin)
    return pack(
        "ARM_CMD",
        cmd=2,
        flags=flags,
        z_lift_gate_cmm=gate,
        z_cruise_cmm=cruise,
        drop_r_win_cdeg=1800,
        drop_x_win_cmm=1200,
        vert_margin_cmm=margin,
        **values,
    )


class Arm:
    def __init__(self, link, cfg, cancel):
        self.link, self.cfg, self.cancel = link, cfg, cancel
        self._lock = threading.RLock()
        self.loaded = False
        self.folding = None
        self.compensation = {}
        self.recorder = None
        self.tray_contact = None
        self.cadence = None
        self._servo_glitch_ns = None
        self._grip_loss_ns = None

    def _check_impl(self, s=None, *, grip=True, poll=False):
        if self.cancel.is_set():
            raise InterruptedError("动作已取消")
        s = s or self.link.fresh()
        now_ns = s["received_ns"]
        why = fault(s)
        if why == "舵机故障":
            if poll:
                # Filter single-frame USART6 half-duplex EMI glitches during motion.
                if self._servo_glitch_ns is None:
                    self._servo_glitch_ns = now_ns
                    return None
                if now_ns - self._servo_glitch_ns < 55_000_000:
                    return None
            else:
                s = self.link.wait(
                    lambda nxt: nxt["received_ns"] != now_ns, 0.08, cancel=self.cancel
                )
                why = fault(s)
        else:
            self._servo_glitch_ns = None
        if why:
            raise RuntimeError(why)
        if grip and self.loaded:
            if not grip_holding(s, self.cfg, carry=True):
                if poll:
                    if self._grip_loss_ns is None:
                        self._grip_loss_ns = now_ns
                        return None
                    if now_ns - self._grip_loss_ns < 55_000_000:
                        return None
                else:
                    s = self.link.wait(
                        lambda nxt: nxt["received_ns"] != now_ns, 0.08, cancel=self.cancel
                    )
                    why = fault(s)
                    if why:
                        raise RuntimeError(why)
                    if grip_holding(s, self.cfg, carry=True):
                        self._grip_loss_ns = None
                        return s
                raise RuntimeError(
                    f"物料夹持确认已丢失(pos={s['grip_pos']} flags={s['grip_flags']} load={s.get('grip_load_pct', 0)}%)"
                )
            self._grip_loss_ns = None
        return s

    def check(self, s=None, *, grip=True):
        return self._check_impl(s, grip=grip, poll=False)

    def _wait(self, stamp, condition, timeout, *, observer=None, grip=True):
        def predicate(s):
            if self._check_impl(s, grip=grip, poll=True) is None:
                return False
            if observer:
                observer()
            return condition(s)

        return self.link.wait(predicate, timeout, after=stamp, cancel=self.cancel)

    def _coordinate(self, s, k):
        value = s[POS[k]]
        with self._lock:
            entry = self.compensation.get(k)
        if entry is not None and ready(s, k):
            actual, trim, _ = entry
            if abs(value - actual) <= 15:
                return value - trim
        return value

    def _wait_z_still(self, timeout=0.6):
        """Ensure Z motor has finished coasting after an upward FD pulse."""
        deadline = time.monotonic() + timeout
        since = None
        lo = hi = None
        while time.monotonic() < deadline:
            s = self.check()
            z = s["z_cmm"]
            if lo is None or abs(z - lo) > 10 or abs(z - hi) > 10:
                lo = hi = z
                since = time.monotonic()
            else:
                lo = min(lo, z)
                hi = max(hi, z)
                if time.monotonic() - since >= 0.08:
                    return s
            time.sleep(0.02)
        return self.check()

    def pose(self, s=None):
        s = self.check() if s is None else s
        return {k: self._coordinate(s, k) * 0.01 for k in POS}

    @recorded("axes")
    def move(
        self,
        target,
        *,
        axis=None,
        slot=None,
        short=False,
        watch=None,
        handoff=False,
        wait_tray=False,
        prestage=False,
        hover_trim=False,
        preload=None,
    ):
        if watch:
            watch()
        if self.folding:
            self.complete_fold()
        if preload is not None and not handoff:
            raise ValueError("仅允许在离站折臂时预装")
        if handoff and (self.loaded or target != vars(self.cfg.travel)):
            raise ValueError("仅空爪折回行车位允许提前交接")
        state = self.check()
        if (
            not stationary(state)
            and state["traj_state"] != 3
            and max(abs(state[k]) for k in ("fl_rpm_x10", "fr_rpm_x10", "rr_rpm_x10", "rl_rpm_x10"))
            <= 15
        ):
            try:
                state = self._wait(time.monotonic_ns(), stationary, 0.50, observer=watch)
            except TimeoutError:
                state = self.check()
        cfg = self.cfg
        readback(self.link.fresh(diag=True), cfg)
        for k in axis or "zxr":
            check_target(cfg, k, target[k])
        # A reversal near zero would take the compensated FD count
        # through the mechanical stop. On an empty, parked return, take
        # up the gap on an interior waypoint. Continue to the *unchanged*
        # taught endpoint only after a measured, monotone retraction.
        takeup = centi(cfg.x_backlash_mm)
        if (
            takeup
            and axis is None
            and not (self.loaded or short or wait_tray or hover_trim)
            and stationary(state)
            and ready(state, "x")
            and centi(target["z"]) >= centi(cfg.r_safe_z)
            and 0 <= centi(target["x"]) <= takeup
            and state["grip_flags"] & 63 == 11
        ):
            goal = centi(target["x"])
            approach = goal + takeup + 80
            if state["x_cmm"] > approach + 50:
                self.move(
                    dict(target, x=approach * 0.01), slot=slot, watch=watch, prestage=prestage
                )
                gate = self.check()
                if (
                    not stationary(gate)
                    or not ready(gate, "x")
                    or not ready(gate, "z")
                    or gate["z_cmm"] < centi(cfg.r_safe_z)
                    or not goal + 35 < gate["x_cmm"] < state["x_cmm"] - 5
                ):
                    raise RuntimeError("收回预靠点反馈异常")
                return self.move(target, axis="x", watch=watch)
        if hover_trim:
            if axis is not None or slot is not None or handoff or short or self.loaded:
                raise ValueError("悬停精修仅允许空爪 X/R")
            if (
                not stationary(state)
                or not all(ready(state, k) for k in "zxr")
                or state["grip_flags"] & 63 != 11
                or abs(centi(target["z"]) - state["z_cmm"]) > 35
            ):
                raise ValueError("悬停精修须在静止状态")
            delta = {k: abs(centi(target[k]) - self._coordinate(state, k)) for k in "xr"}
            if delta["x"] > 400 or delta["r"] > 300:
                raise ValueError("悬停修正超限")
            axis = "".join(k for k in "xr" if delta[k] >= {"r": 27, "x": 30}[k])
            if not axis:
                return self.pose(state)
            if "r" in axis and state["z_cmm"] < centi(cfg.r_safe_z):
                raise ValueError("悬停过低，禁止旋转")
        if (
            axis is None
            and not short
            and slot is None
            and all(
                ready(state, k) and abs(self._coordinate(state, k) - centi(target[k])) <= 1
                for k in "xr"
            )
        ):
            axis = "z"
        parallel_axes = None
        if (
            axis is None
            and not short
            and not hover_trim
            and not wait_tray
            and stationary(state)
        ):
            if not all(ready(state, k) for k in "zxr") or state["sys_flags"] & bits("ARCH_ACT"):
                raise RuntimeError("机械臂尚未就绪")
            cur_x = self._coordinate(state, "x") * 0.01
            cur_r = self._coordinate(state, "r") * 0.01
            tgt_z = target["z"]
            need_z = abs(centi(tgt_z) - state["z_cmm"]) > TOL["z"]
            need_x = abs(self._coordinate(state, "x") - centi(target["x"])) > TOL["x"]
            need_r = abs(self._coordinate(state, "r") - centi(target["r"])) > TOL["r"]
            desired_tick = cfg.slot(slot) if slot is not None else None
            need_tray = desired_tick is not None and not self.tray_at(state, desired_tick)
            same_sector_safe = (
                slot is None
                and not self.loaded
                and preload is None
                and not handoff
                and state["z_cmm"] >= centi(cfg.r_safe_z)
                and centi(tgt_z) >= centi(cfg.r_safe_z)
                and (
                    abs(cur_r - target["r"]) <= 25.0
                    or (
                        cur_x <= 25.0
                        and 30.0 <= cur_r <= 150.0
                        and 30.0 <= target["r"] <= 150.0
                        and abs(cur_r - target["r"]) <= 60.0
                    )
                )
            )
            if same_sector_safe and (need_x or need_r or need_z):
                top_safe = min(cfg.z_max - 4.5, reachable_top(cfg.z_max) * 0.01 - 4.5)
                if (
                    need_z
                    and tgt_z - state["z_cmm"] * 0.01 > 3.5
                    and tgt_z > cfg.z_max - 3.5
                    and top_safe > state["z_cmm"] * 0.01 + 0.8
                ):
                    self.move(dict(target, z=top_safe), watch=watch)
                    self._wait_z_still()
                    return self.move({"z": tgt_z}, axis="z", watch=watch)
                active_axes = "".join(
                    k for k, need in (("z", need_z), ("x", need_x), ("r", need_r)) if need
                )
                if len(active_axes) == 1:
                    axis = active_axes
                elif "z" in active_axes and "r" in active_axes:
                    # F429 rotation_unsafe() requires Z witness polls (arm_box[Z].active == 0)
                    # while R moves via ARM_SINGLE; separate Z and XR to prevent R 0xE4.
                    if tgt_z > state["z_cmm"] * 0.01:
                        self.move({"z": tgt_z}, axis="z", watch=watch)
                        return self.move(target, watch=watch)
                    self._move_xr_fast(target, watch=watch)
                    return self.move({"z": tgt_z}, axis="z", watch=watch)
                else:
                    parallel_axes = active_axes
            elif need_x or need_r or need_tray:
                lift_z = self._transit_z()
                if state["z_cmm"] < centi(lift_z) - TOL["z"]:
                    self.move({"z": lift_z}, axis="z", watch=watch)
                tray_started = False
                if need_tray:
                    now_t = self.check()
                    if now_t["x_cmm"] > 480:
                        self.move({"x": 2.5}, axis="x", watch=watch)
                        cur_x = 2.5
                        need_x = abs(centi(target["x"]) - 250) > TOL["x"]
                        now_t = self.check()
                    try:
                        tray_r = centi(cfg.tray_pose()["r"])
                    except ValueError:
                        tray_r = None
                    if (
                        self.loaded
                        and tray_r is not None
                        and angular_gap(now_t["r_cdeg"], tray_r) <= 3000
                        and angular_gap(centi(target["r"]), tray_r) > 3000
                    ):
                        self.move({"r": target["r"]}, axis="r", watch=watch)
                        need_r = False
                    self._start_tray(desired_tick)
                    tray_started = True
                if need_x or need_r:
                    z_up = (
                        tgt_z
                        if (
                            not need_r
                            and not self.loaded
                            and tgt_z > lift_z + 0.35
                            and self.check()["z_cmm"] >= centi(lift_z) - TOL["z"]
                        )
                        else None
                    )
                    self._move_xr_fast(target, watch=watch, z_target=z_up)
                if preload is not None:
                    preload()
                now = self.check()
                if abs(now["z_cmm"] - centi(tgt_z)) > TOL["z"]:
                    res = self.move({"z": tgt_z}, axis="z", watch=watch)
                    if tray_started and not prestage and not self.tray_at(self.check(), desired_tick):
                        self._wait(
                            time.monotonic_ns() - 50_000_000,
                            lambda s: self.tray_at(s, desired_tick),
                            3.0,
                            observer=watch,
                        )
                    return res
                if tray_started and not prestage and not self.tray_at(now, desired_tick):
                    now = self._wait(
                        time.monotonic_ns() - 50_000_000,
                        lambda s: self.tray_at(s, desired_tick),
                        3.0,
                        observer=watch,
                    )
                return self.pose(now)
            elif need_z:
                if preload is not None:
                    preload()
                axis = "z"
                slot = None
        if axis == "z" and not short:
            cur_z = state["z_cmm"] * 0.01
            tgt_z = target["z"]
            top_safe = min(cfg.z_max - 4.5, reachable_top(cfg.z_max) * 0.01 - 4.5)
            if tgt_z - cur_z > 3.5 and tgt_z > cfg.z_max - 3.5 and top_safe > cur_z + 0.8:
                self.move({"z": top_safe}, axis="z", watch=watch)
                self._wait_z_still()
                return self.move({"z": tgt_z}, axis="z", watch=watch)
        if (
            axis is None
            and not short
            and not handoff
            and not hover_trim
            and not wait_tray
            and centi(target["z"]) < centi(cfg.r_safe_z)
        ):
            hover_z = min(
                max(cfg.r_safe_z + 5.0, cfg.transfer_z),
                reachable_top(cfg.z_max) * 0.01,
            )
            self.move(
                dict(target, z=hover_z),
                slot=slot,
                watch=watch,
                wait_tray=wait_tray,
                prestage=prestage,
            )
            return self.move(target, axis="z", watch=watch)
        keys = parallel_axes or axis or "zxr"
        if not all(ready(state, k) for k in keys) or state["sys_flags"] & bits("ARCH_ACT"):
            raise RuntimeError("机械臂尚未就绪")
        if axis == "r" and (not ready(state, "z") or state["z_cmm"] < centi(cfg.r_safe_z)):
            raise ValueError("Z 未达到保存的旋转安全高度")
        if not stationary(state) and (
            ("x" in keys and target["x"] > 5.0)
            or not -50 <= state["x_cmm"] <= 500
            or state["z_cmm"] < centi(cfg.r_safe_z)
            or target.get("z", cfg.r_safe_z) < cfg.r_safe_z
        ):
            if state["traj_state"] != 3:
                try:
                    state = self._wait(time.monotonic_ns(), stationary, 0.45, observer=watch)
                except TimeoutError:
                    state = self.check()
            if not stationary(state):
                raise ValueError("行进时禁止伸臂或下探")
        # An empty wrist leaving a high tray can retract X independently
        # while Z rises. V6 otherwise stretches X to the full R profile.
        retract = (
            handoff
            and axis is None
            and not short
            and slot is None
            and stationary(state)
            and state["grip_flags"] & 63 == 11
            and state["x_cmm"] > 500
            and centi(cfg.r_safe_z) + 50 <= state["z_cmm"] < centi(target["z"])
            and abs(state["r_cdeg"] - centi(target["r"])) > TOL["r"]
        )
        if prestage and (wait_tray or slot is None):
            raise ValueError("预转槽位无效")
        leaving = self.tray_contact is not None and slot is not None and not wait_tray
        # A normal departure from a high tray can use the calibrated R
        # gate. Dispatch the *next* tray only from fresh encoder feedback
        # after both vertical and angular separation. Until then its
        # original, confirmed slot stays under the wrist.
        concurrent = False
        if leaving and prestage and stationary(state):
            tray = cfg.tray_pose()
            clearance = centi(tray["z"]) + 1000
            concurrent = (
                self.tray_at(state, self.tray_contact)
                and state["z_cmm"] >= centi(cfg.r_safe_z)
                and abs(state["z_cmm"] - centi(tray["z"])) <= TOL["z"]
                and abs(self._coordinate(state, "r") - centi(tray["r"])) <= TOL["r"]
                and centi(cfg.transfer_z) >= clearance
                and centi(target["z"]) < centi(tray["z"])
                and angular_gap(centi(target["r"]), centi(tray["r"])) > 3600
            )
        z_cur = state["z_cmm"] * 0.01
        if concurrent:
            packets = [command(cfg, target, loaded=self.loaded, z_from=z_cur)]
        elif hover_trim and "r" in keys and (not cfg.x_backlash_mm or "x" in keys):
            # A zero-height arch uses V6.2's scoped empty-gripper profile.
            # Do not change global R precision. Hold the measured height
            # and never reissue a compensated but unrequested X target.
            target = dict(target, z=_clamp_axis(cfg, "z", z_cur))
            if "x" not in keys:
                target["x"] = _clamp_axis(cfg, "x", state["x_cmm"] * 0.01)
            packets = [command(cfg, target, level=True, z_from=z_cur)]
            keys = "zxr"
        elif hover_trim:
            packets = [command(cfg, target, axis=k, z_from=z_cur) for k in keys]
        elif parallel_axes:
            packets = [command(cfg, target, axis=k, z_from=z_cur) for k in parallel_axes]
        elif retract:
            packets = [command(cfg, target, axis=k, z_from=z_cur) for k in "zxr"]
        else:
            packets = [
                command(
                    cfg,
                    target,
                    axis=axis,
                    slot=slot,
                    short=short,
                    loaded=self.loaded,
                    wait_tray=wait_tray,
                    clear_tray=leaving,
                    z_from=z_cur,
                )
            ]
        desired = cfg.slot(slot) if slot is not None else None

        # READY reports encoder coordinates, including any persistent signed flank bias
        # clamped to soft limits (and <= 5.00 mm on X while driving).
        cands = {}
        for k in keys:
            goal = centi(target[k])
            _, pos_trim, neg_trim = trims(cfg, k, goal)
            ldelta = goal - self._coordinate(state, k)
            if ldelta > 5:
                cands[k] = tuple(dict.fromkeys((pos_trim, 0)))
            elif ldelta < -5:
                cands[k] = tuple(dict.fromkeys((neg_trim, 0)))
            else:
                cands[k] = tuple(dict.fromkeys((0, pos_trim, neg_trim)))

        def confirmed(final):
            with self._lock:
                for k in keys:
                    self.compensation.pop(k, None)
                    if ready(final, k):
                        goal = centi(target[k])
                        err = final[POS[k]] - goal
                        best = min(cands[k], key=lambda v: abs(err - v))
                        if best:
                            self.compensation[k] = final[POS[k]], best, goal

        def arrived(s):
            return (
                not s["sys_flags"] & bits("ARCH_ACT")
                and all(
                    ready(s, k)
                    and min(abs(s[POS[k]] - centi(target[k]) - v) for v in cands[k])
                    <= (10 if hover_trim else TOL[k])
                    for k in keys
                )
                and (desired is None or prestage or self.tray_at(s, desired))
            )

        if (
            not short
            and not hover_trim
            and arrived(state)
            and (desired is None or self.tray_at(state, desired))
            and all(abs(self._coordinate(state, k) - centi(target[k])) <= TOL[k] for k in keys)
        ):
            return self.pose(state)
        if axis is None or axis in ("x", "r"):
            self.tray_contact = None
        start = time.monotonic_ns()
        if watch:
            watch()
        try:
            for packet in packets:
                self.check()
                self.link.request("ARM_CMD", packet, cancel=self.cancel)

            if preload is not None:
                preload()

            def done(s):
                if hover_trim and (not stationary(s) or abs(centi(target["z"]) - s["z_cmm"]) > 35):
                    raise RuntimeError("悬停高度或底盘状态变化")
                if arrived(s):
                    return True
                # V6 chassis permission checks both current and commanded X.
                # Neither a predicted clearance nor a cached pose is sufficient.
                # READY also closes the short encoder-cache gap during the
                # motor's final hold ACK. Require the *observed* retraction.
                motion = s["r_stat"] & 32 if retract else s["sys_flags"] & bits("ARCH_ACT")
                if (
                    handoff
                    and motion
                    and ready(s, "x")
                    and s["x_cmm"] <= 475
                    and s["z_cmm"] >= centi(cfg.r_safe_z)
                    and s["grip_flags"] & 63 == 11
                ):
                    self.folding = start, arrived, confirmed
                    return True
                return False

            if concurrent:

                def free(s):
                    return (
                        s["sys_flags"] & bits("ARCH_ACT")
                        and stationary(s)
                        and ready(s, "z")
                        and s["z_cmm"] >= clearance
                        and angular_gap(s["r_cdeg"], centi(tray["r"])) > 1800 + centi(cfg.r_backlash_deg)
                    )

                reported = self._wait(start, lambda s: free(s) or arrived(s), 8.0, observer=watch)
                if free(reported) and free(self.check()):
                    self.link.request(
                        "SERVO_CMD",
                        pack(
                            "SERVO_CMD",
                            cmd=4,
                            servo_id=2,
                            pos_or_closed=desired,
                            spd_or_open=cfg.tray_speed,
                        ),
                        cancel=self.cancel,
                    )
                # If reports were lost and this gate was missed, leave
                # positioning to the next hardware-interlocked landing.
            final = self._wait(
                start, done, 12.0 if (self.loaded and "r" in keys) else 8.0, observer=watch
            )
        except BaseException:
            self.link.send("ARM_CMD", pack("ARM_CMD", cmd=4, axis_or_param=255))
            raise
        confirmed(final)
        return self.pose(final)

    def _wait_tray_ready(self):
        state = self.check()
        if not stationary(state) or state["sys_flags"] & bits("ARCH_ACT"):
            try:
                state = self._wait(
                    time.monotonic_ns(),
                    lambda row: stationary(row) and not (row["sys_flags"] & bits("ARCH_ACT")),
                    0.45,
                )
            except TimeoutError:
                state = self.check()
        return state

    def _start_tray(self, value):
        """Queue non-blocking tray rotation after verifying F429 hardware preconditions."""
        readback(self.link.fresh(diag=True), self.cfg)
        independent_tray(self._wait_tray_ready(), self.cfg)
        value = raw(value)
        self.link.request(
            "SERVO_CMD",
            pack(
                "SERVO_CMD", cmd=4, servo_id=2, pos_or_closed=value, spd_or_open=self.cfg.tray_speed
            ),
            cancel=self.cancel,
        )
        return value

    def _move_xr_fast(self, target, *, watch=None, z_target=None):
        """Execute X and R in parallel above safe Z, keeping X tucked until R exits back sector."""
        cfg = self.cfg
        state = self.check()
        cur_x = self._coordinate(state, "x") * 0.01
        cur_r = self._coordinate(state, "r") * 0.01
        tgt_x = checked("x", target["x"], cfg.limits)
        tgt_r = checked("r", target["r"], cfg.limits)
        need_x = abs(self._coordinate(state, "x") - centi(tgt_x)) > TOL["x"]
        need_r = abs(self._coordinate(state, "r") - centi(tgt_r)) > TOL["r"]
        need_z = (
            z_target is not None
            and not need_r
            and not self.loaded
            and abs(state["z_cmm"] - centi(z_target)) > TOL["z"]
            and z_target > state["z_cmm"] * 0.01 + 0.35
            and state["z_cmm"] >= centi(cfg.r_safe_z)
        )
        if not need_x and not need_r and not need_z:
            return self.pose(state)
        if need_x and not need_r and not need_z:
            return self.move({"x": tgt_x}, axis="x", watch=watch)
        if need_r and not need_x and not need_z:
            return self.move({"r": tgt_r}, axis="r", watch=watch)
        if need_z and not need_x and not need_r:
            return self.move({"z": z_target}, axis="z", watch=watch)
        active = tuple(k for k, need in (("z", need_z), ("x", need_x), ("r", need_r)) if need)
        if not all(ready(state, k) for k in active) or state["sys_flags"] & bits("ARCH_ACT"):
            raise RuntimeError("机械臂尚未就绪")
        if not ready(state, "z") or state["z_cmm"] < centi(cfg.r_safe_z):
            raise ValueError("Z 未达到保存的旋转安全高度")
        self.tray_contact = None
        z_cur = state["z_cmm"] * 0.01
        pkt_z = command(cfg, {"z": z_target}, axis="z", loaded=self.loaded, z_from=z_cur) if need_z else None
        pkt_x = command(cfg, {"x": tgt_x}, axis="x", loaded=self.loaded) if need_x else None
        pkt_r = command(cfg, {"r": tgt_r}, axis="r", loaded=self.loaded) if need_r else None
        cands = {}
        goals = {}
        if need_z:
            goals["z"] = z_target
            cands["z"] = (0,)
        for k, val, need in (("x", tgt_x, need_x), ("r", tgt_r, need_r)):
            if not need:
                continue
            goals[k] = val
            goal = centi(val)
            _, pos_trim, neg_trim = trims(cfg, k, goal)
            ldelta = goal - self._coordinate(state, k)
            if ldelta > 5:
                cands[k] = tuple(dict.fromkeys((pos_trim, 0)))
            elif ldelta < -5:
                cands[k] = tuple(dict.fromkeys((neg_trim, 0)))
            else:
                cands[k] = tuple(dict.fromkeys((0, pos_trim, neg_trim)))

        def axis_done(s, k):
            return (
                ready(s, k)
                and min(abs(s[POS[k]] - centi(goals[k]) - v) for v in cands[k]) <= TOL[k]
            )

        # When carrying a puck, retract X to its smaller target BEFORE a large R swing
        # so F429's X-dependent ZV/EI input shaper sees constant minimum inertia and
        # no Coriolis torque excites R oscillation at the tray endpoint.
        if self.loaded and need_r and need_x and cur_x > tgt_x + 3.0 and abs(tgt_r - cur_r) > 25.0:
            self.move({"x": tgt_x}, axis="x", watch=watch)
            return self.move({"r": tgt_r}, axis="r", watch=watch)
        # If swinging OUT of the back/tray sector (>145 deg) with a large X extension (>15 mm),
        # keep X tucked until R crosses <=145 deg into open work space, then launch X in parallel.
        stagger = need_r and need_x and cur_r > 145.0 and tgt_r <= 145.0 and tgt_x > max(cur_x + 5.0, 15.0)
        start = time.monotonic_ns()
        try:
            self.check()
            if pkt_z is not None:
                self.link.request("ARM_CMD", pkt_z, cancel=self.cancel)
            if pkt_r is not None:
                self.link.request("ARM_CMD", pkt_r, cancel=self.cancel)
            if stagger:
                self._wait(
                    start,
                    lambda s: s["r_cdeg"] <= 14500 or axis_done(s, "r"),
                    8.0,
                    observer=watch,
                )
            start_wait = time.monotonic_ns()
            if pkt_x is not None:
                self.check()
                self.link.request("ARM_CMD", pkt_x, cancel=self.cancel)
            final = self._wait(
                start_wait,
                lambda s: all(axis_done(s, k) for k in active),
                12.0 if self.loaded else 8.0,
                observer=watch,
            )
        except BaseException:
            self.link.send("ARM_CMD", pack("ARM_CMD", cmd=4, axis_or_param=255))
            raise
        with self._lock:
            for k in active:
                if k == "z":
                    continue
                self.compensation.pop(k, None)
                if ready(final, k):
                    goal = centi(goals[k])
                    err = final[POS[k]] - goal
                    best = min(cands[k], key=lambda v: abs(err - v))
                    if best:
                        self.compensation[k] = final[POS[k]], best, goal
        return self.pose(final)

    def trim_hover(self, goal):
        return self.move(dict(goal, z=goal["z"] + 18.0), hover_trim=True)

    def descend(self, target, watch):
        """Hover is a real measurement. Plunge vertically on Z only."""
        s = self.check()
        if abs(s["z_cmm"] - centi(target["z"]) - 1800) > 45 or any(
            abs(self._coordinate(s, k) - centi(target[k])) > {"x": 260, "r": 130}[k] for k in "xr"
        ):
            raise RuntimeError("未在目标上方 18 mm 悬停")
        return self.move(target, axis="z", short=True, watch=watch)

    @staticmethod
    def tray_at(s, position):
        return (
            s["tray_flags"] & 31 == 11
            and s["tray_age_10ms"] <= 5
            and abs(s["tray_pos"] - position) <= 12
        )

    def tray(self, slot):
        self.check()
        return self.tray_tick(self.cfg.slot(slot))

    @recorded("axes")
    def tray_tick(self, value):
        readback(self.link.fresh(diag=True), self.cfg)
        independent_tray(self._wait_tray_ready(), self.cfg)
        value = raw(value)
        t = time.monotonic_ns()
        self.link.request(
            "SERVO_CMD",
            pack(
                "SERVO_CMD", cmd=4, servo_id=2, pos_or_closed=value, spd_or_open=self.cfg.tray_speed
            ),
            cancel=self.cancel,
        )
        return self._wait(t, lambda s: self.tray_at(s, value), 3.0)

    @recorded("grip")
    def grip(self, mode, *, watch=None):
        closed, center, opened = self.cfg.grip()
        pos = {"open": opened, "close": closed, "center": center, "pick": closed}[mode]
        if watch:
            watch()
        s = self.check()
        if (
            mode == "open"
            and not self.loaded
            and s["grip_flags"] & 63 == 11
            and abs(s["grip_pos"] - pos) <= 14
        ):
            return s
        if self.tray_contact is not None and not self.tray_at(s, self.tray_contact):
            raise RuntimeError("托盘反馈过期，禁止夹放")
        stamp = time.monotonic_ns()
        self.link.request(
            "SERVO_CMD",
            pack(
                "SERVO_CMD", cmd=1, servo_id=1, pos_or_closed=pos, spd_or_open=self.cfg.grip_speed
            ),
            cancel=self.cancel,
        )

        settle_state = {"anchor": None, "since": None}

        def settled(s):
            flags = s["grip_flags"]
            if flags & 31 != 11:
                settle_state["anchor"] = None
                settle_state["since"] = None
                return False
            if mode == "pick":
                now_ns = s["received_ns"]
                p = s["grip_pos"]
                # Wait for the jaw to finish closing and settle on the puck before
                # confirming grasp, preventing mid-stroke load=100% premature Z lift.
                if now_ns - stamp < 140_000_000:
                    settle_state["anchor"] = p
                    settle_state["since"] = None
                    return False
                if settle_state["anchor"] is None or abs(p - settle_state["anchor"]) > 5:
                    settle_state["anchor"] = p
                    settle_state["since"] = now_ns
                    return False
                if now_ns - settle_state["since"] < 50_000_000:
                    return False
                if grip_holding(s, self.cfg, strict=True):
                    return True
                # High-torque HX-30HM metal gearbox driving compliant 3D-printed jaws can
                # settle into its +/-1-tick PWM deadband (load=0%) while holding the puck
                # tightly; accept once settled cleanly at the closed clamp position.
                if now_ns - settle_state["since"] >= 65_000_000:
                    return grip_holding(s, self.cfg, carry=True)
                return False
            return not grip_holding(s, self.cfg) and abs(s["grip_pos"] - pos) <= 14

        value = self._wait(stamp, settled, 1.5, observer=watch, grip=False)
        self.loaded = mode == "pick"
        self._servo_glitch_ns = None
        self._grip_loss_ns = None
        return value

    def _transit_z(self, floor=0.0):
        cfg = self.cfg
        try:
            tray_clear = cfg.tray_pose()["z"] + 35.5
        except ValueError:
            tray_clear = 0.0
        top = min(cfg.z_max - 4.5, reachable_top(cfg.z_max) * 0.01)
        return min(max(cfg.r_safe_z + 5.0, cfg.transfer_z, tray_clear, floor), top)

    def _at_slot(self, slot):
        pose = self.cfg.tray_pose()
        tick = self.cfg.slot(slot)
        hover_z = self._transit_z(pose["z"] + 35.5)
        state = self.check()
        if state["z_cmm"] < centi(hover_z) - TOL["z"]:
            self.move({"z": hover_z}, axis="z")
            state = self.check()
        tray_started = False
        if not self.tray_at(state, tick):
            if not self.loaded:
                # Unloaded above tray clearance: retract X->2.5 mm + swing R->tray in parallel,
                # start tray non-blocking, then overlap X->pose["x"] with tray travel.
                if state["x_cmm"] > 480 or abs(self._coordinate(state, "r") - centi(pose["r"])) > TOL["r"]:
                    keep_x = 2.5 if state["x_cmm"] > 480 else _clamp_axis(self.cfg, "x", state["x_cmm"] * 0.01)
                    self._move_xr_fast({"x": keep_x, "r": pose["r"]})
                    state = self.check()
                self._start_tray(tick)
                tray_started = True
            else:
                # Loaded: never rotate tray directly beneath a held puck over the tray sector.
                if state["x_cmm"] > 480:
                    self.move({"x": 2.5}, axis="x")
                    state = self.check()
                if angular_gap(state["r_cdeg"], centi(pose["r"])) <= 3000:
                    safe_r = checked("r", max(0.0, pose["r"] - 50.0), self.cfg.limits)
                    self.move({"r": safe_r}, axis="r")
                    state = self.check()
                self._start_tray(tick)
                tray_started = True
        if any(abs(self._coordinate(state, k) - centi(pose[k])) > TOL[k] for k in "xr"):
            self._move_xr_fast(pose)
            state = self.check()
        if tray_started and not self.tray_at(state, tick):
            state = self._wait(time.monotonic_ns() - 50_000_000, lambda s: self.tray_at(s, tick), 3.0)
        if not self.tray_at(state, tick):
            if state["x_cmm"] > 480:
                self.move({"x": 2.5}, axis="x")
            self.tray_tick(tick)
            if any(abs(self._coordinate(self.check(), k) - centi(pose[k])) > TOL[k] for k in "xr"):
                self._move_xr_fast(pose)
        self.move({"z": pose["z"]}, axis="z")
        if not self.tray_at(self.check(), tick):
            raise RuntimeError("托盘未确认到位，禁止夹放")
        self.tray_contact = tick

    def park_for_nudge(self, r_hint=None):
        """Retract X inside travel envelope (2.5 mm, off X=0 bumper) for an intra-station nudge."""
        if self.loaded:
            raise RuntimeError("持料时禁止底盘补行程")
        state = self.check()
        lift_z = self._transit_z()
        if state["z_cmm"] < centi(lift_z) - TOL["z"]:
            self.move({"z": lift_z}, axis="z")
            state = self.check()
        tgt_r = (
            _clamp_axis(self.cfg, "r", state["r_cdeg"] * 0.01)
            if r_hint is None
            else checked("r", r_hint, self.cfg.limits)
        )
        tgt_x = 2.5 if state["x_cmm"] > 450 else _clamp_axis(self.cfg, "x", state["x_cmm"] * 0.01)
        if state["x_cmm"] > 450 or abs(self._coordinate(state, "r") - centi(tgt_r)) > TOL["r"]:
            self._move_xr_fast({"x": tgt_x, "r": tgt_r})
        return self.pose()

    def place(self, target, next_slot=None):
        """Apply the optional positive approach only to precision drops."""
        if not self.loaded:
            raise RuntimeError("精放前未确认夹持")
        # Release 2.5 mm above very low (<12 mm) contact height so smooth Z
        # braking never presses the held puck into the mat (0xEB overcurrent).
        if target["z"] < 12.0:
            target = dict(target, z=min(self.cfg.z_max - 10.0, target["z"] + 2.5))
        hover_z = self._transit_z()
        if self.cfg.unidirectional_approach:
            r_lim, x_lim = self.cfg.limits["r"], self.cfg.limits["x"]
            lead_r = max(r_lim["min_limit"], min(r_lim["max_limit"], target["r"] - 1.5))
            lead_x = max(x_lim["min_limit"], min(x_lim["max_limit"], target["x"] - 1.0))
            if abs(lead_r - target["r"]) > 0.05 or abs(lead_x - target["x"]) > 0.05:
                lead = dict(
                    z=hover_z,
                    r=checked("r", lead_r, self.cfg.limits),
                    x=checked("x", lead_x, self.cfg.limits),
                )
                self.move(lead)
        return self.move(target)

    def load(self, slot):
        if self.loaded:
            raise RuntimeError("已有物料")
        self.grip("open")
        self._at_slot(slot)
        self.grip("pick")

    def unload(self, slot):
        if not self.loaded:
            raise RuntimeError("未确认夹持，禁止向托盘放料")
        self._at_slot(slot)
        self.grip("open")

    def observe_fold(self, state):
        with self._lock:
            pending = self.folding
            if not pending or not pending[1](state):
                return
            self.folding = None
        pending[2](state)
        if self.recorder:
            self.recorder.interval("axes", pending[0], self.recorder.clock())

    def complete_fold(self):
        with self._lock:
            pending = self.folding
            if not pending:
                return
            self.folding = None
        start, arrived, confirmed = pending
        confirmed(self._wait(start, arrived, 1.0))
        if self.recorder:
            self.recorder.interval("axes", start, self.recorder.clock())

    def fold(self, *, handoff=False, preload=None):
        if not self.cfg.travel or self.cfg.travel.x > 5.0:
            raise ValueError("行车位未示教或没有收回 X")
        return self.move(vars(self.cfg.travel), handoff=handoff, preload=preload)

    def home(self):
        """Z seeks its upper switch, X retracts and R uses the taught mechanical zero."""
        if not stationary(self.check()):
            raise RuntimeError("请先停稳底盘")
        sync(self.link, self.cfg, cancel=self.cancel)
        for index, k in enumerate("zxr"):
            s = self.check()
            if not stationary(s) or (k != "z" and s["z_cmm"] < centi(self.cfg.r_safe_z)):
                raise RuntimeError("回零前置条件不满足")
            if k == "r" and ready(s, "r"):
                self.move({"r": 0.0}, axis="r")
                continue
            t = time.monotonic_ns()
            self.link.request(
                "ARM_CMD", pack("ARM_CMD", cmd=3, axis_or_param=index), cancel=self.cancel
            )
            target = centi(self.cfg.z_max) if k == "z" else 0
            self._wait(
                t + 20_000_000, lambda s: ready(s, k) and abs(s[POS[k]] - target) <= TOL[k], 30.0
            )
        if self.cfg.travel:
            self.fold()
        return positions(self.link.fresh())
