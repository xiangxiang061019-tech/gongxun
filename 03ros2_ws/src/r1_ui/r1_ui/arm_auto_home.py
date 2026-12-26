"""Boot and STM32-reset automatic homing state machine for R1 3-axis arm."""

from __future__ import annotations

import math
import threading

_AXES = ("0", "1", "2")
_MAX_TELEM_AGE_S = 0.60

_BOOL_PARAMS = {"enabled", "lift_after_home"}
_FLOAT_PARAMS = {"lift_z_mm", "settle_s", "axis_timeout_s", "r_timeout_s", "lift_timeout_s"}


class ArmAutoHomer:
    """Restore Z travel, home X/Z together, check height before R."""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self.enabled = True
        self.lift_after_home = False
        self.lift_z_mm = 150.0
        self.settle_s = 1.0
        self.axis_timeout_s = 25.0
        self.r_timeout_s = 6.0
        self.lift_timeout_s = 12.0

        self.state = "idle"
        self.reason = ""
        self._z_home_requested = False
        self._boot_handled = False
        self._saw_all_homed = False
        self._force_all = False
        self._waiting_since: float | None = None
        self._phase_started_at = 0.0
        self._cmd_sent = False
        self._cmd_sent_at = float("-inf")
        self._saw_phase_active = False
        self._lift_target_z: float | None = None

    def configure(self, **kwargs) -> dict:
        with self._lock:
            self._apply_overrides(kwargs)
            return self._status_locked()

    def export_config(self) -> dict:
        with self._lock:
            return {
                "enabled": bool(self.enabled),
                "lift_after_home": bool(self.lift_after_home),
                "lift_z_mm": float(self.lift_z_mm),
                "settle_s": float(self.settle_s),
                "axis_timeout_s": float(self.axis_timeout_s),
                "r_timeout_s": float(self.r_timeout_s),
                "lift_timeout_s": float(self.lift_timeout_s),
            }

    def _apply_overrides(self, kwargs: dict) -> None:
        for key, value in kwargs.items():
            if value is None:
                continue
            if key in _BOOL_PARAMS:
                setattr(self, key, bool(value))
            elif key in _FLOAT_PARAMS:
                val = float(value)
                if not math.isfinite(val):
                    raise ValueError(f"{key} must be finite")
                if key == "lift_z_mm":
                    if not 0.0 <= val <= 500.0:
                        raise ValueError("lift_z_mm must be in [0, 500]")
                elif key == "settle_s":
                    if not 0.0 <= val <= 10.0:
                        raise ValueError("settle_s must be in [0, 10]")
                elif val <= 0.0:
                    raise ValueError(f"{key} must be positive")
                setattr(self, key, val)

    def is_active(self) -> bool:
        with self._lock:
            return self.state in (
                "homing_r",
                "homing_xz",
                "restoring_limits",
                "lifting_z",
            )

    def start_manual(self, now_mono: float = 0.0, *, force_all: bool = True) -> dict:
        with self._lock:
            self._boot_handled = True
            self._z_home_requested = False
            self._force_all = bool(force_all)
            self._waiting_since = None
            self._reset_phase_tracking()
            self.state = "restoring_limits"
            self.reason = "manual_home_requested"
            self._phase_started_at = now_mono
            return self._status_locked()

    def abort(self, reason: str = "user_stop") -> dict:
        with self._lock:
            was_running = self.state in (
                "waiting_ready",
                "homing_r",
                "homing_xz",
                "restoring_limits",
                "lifting_z",
            )
            self._boot_handled = True
            self._waiting_since = None
            self._reset_phase_tracking()
            if was_running or self.state == "idle":
                self.state = "aborted"
                self.reason = str(reason or "user_stop")
            return self._status_locked()

    def _reset_phase_tracking(self) -> None:
        self._cmd_sent = False
        self._cmd_sent_at = float("-inf")
        self._saw_phase_active = False
        self._lift_target_z = None
        self._r_move_to_zero = False
        self._xz_sent = {"1": False, "0": False}
        self._xz_sent_at = {"1": float("-inf"), "0": float("-inf")}
        self._xz_saw_active = {"1": False, "0": False}

    @staticmethod
    def _axes_fresh(arm_map: dict, now_mono: float) -> bool:
        for ax in _AXES:
            info = arm_map.get(ax) or {}
            rx = info.get("rx_mono")
            if rx is None or (now_mono - float(rx)) > _MAX_TELEM_AGE_S:
                return False
        return True

    @staticmethod
    def _axis_healthy(info: dict) -> bool:
        if not info.get("motor_ok", True):
            return False
        if int(info.get("fault") or 0) != 0:
            return False
        if info.get("bus_faulted") or info.get("motion_blocked"):
            return False
        if str(info.get("state_name") or "") in ("FAULT", "OFFLINE"):
            return False
        return True

    def _enter_phase(self, phase: str, now_mono: float, reason: str = "") -> None:
        self.state = phase
        if reason:
            self.reason = reason
        self._phase_started_at = now_mono
        self._reset_phase_tracking()

    def _fail(self, reason):
        self.state, self.reason = "failed", reason
        self._reset_phase_tracking()
        return []

    def _finish(self):
        self.state, self.reason = "done", "auto_home_completed"
        self._force_all = False
        self._saw_all_homed = True
        self._reset_phase_tracking()

    @staticmethod
    def _limit_matches(z, saved, rotate_min_z_mm=75.):
        # RK telemetry resolves 0.1 mm, SET_MAX accepts 0.01 mm.
        live = float(z.get("max_limit") or 0)
        minimum = max(1., rotate_min_z_mm)
        return (minimum <= live <= 500 and (saved is None or
                (minimum <= float(saved) <= 500 and abs(live - float(saved)) <= .05001)))

    def _restore(self, z, busy_axes, now, saved):
        if saved is not None and not max(1., self._rotate_min) <= float(saved) <= 500:
            return self._fail("invalid_saved_z_limit")
        if now - self._phase_started_at >= self.axis_timeout_s:
            return self._fail("z_limit_restore_timeout")
        if z.get("state_name") != "READY" or z.get("moving") or 0 in busy_axes:
            return []
        # A newly booted Z is not homed yet. Restore before HOME, and never
        # mistake a service ACK or an old cached maximum for a fresh readback.
        if saved is not None and not self._cmd_sent:
            self._cmd_sent, self._cmd_sent_at = True, now
            return [{"op": 13, "axis": 0, "target_cmm": round(float(saved)*100)}]
        if not self._limit_matches(z, saved, self._rotate_min) or float(z["rx_mono"]) <= self._cmd_sent_at:
            return []
        self._enter_phase("homing_xz", now, "auto_homing_xz")
        return []

    def _after_xz(self, arm_map, now):
        z, r = arm_map["0"], arm_map["2"]
        pos, top = float(z["pos"]), float(z["max_limit"])
        if not math.isfinite(pos) or (self._z_home_requested and
                                     min(abs(pos), abs(pos - top)) > .20):
            return self._fail("z_home_reference_invalid")
        # Legacy S2-lock reports zero after bottom HOME. New zup reports
        # the calibrated top. Only an actual R move needs a clearance lift.
        rotate = self._force_all and r.get("homed") and abs(float(r["pos"])) > 1.2
        target = self._rotate_min if rotate else 0.
        if self.lift_after_home:
            target = max(target, min(self.lift_z_mm, max(self._rotate_min, top - 1.)))
        if target > top:
            return self._fail("r_clearance_above_z_limit")
        if pos < target and target > 0:
            self._enter_phase("lifting_z", now, "lifting_z_for_clearance")
            self._lift_target_z = target
        else:
            self._enter_phase("homing_r", now, "auto_homing_r")

    def _step_home_r(
        self,
        arm_map: dict,
        busy_axes,
        now_mono: float,
        saved_z_max: float | None,
    ) -> list[dict]:
        r_info = arm_map.get("2") or {}
        if not self._axis_healthy(r_info):
            self.state = "failed"
            self.reason = "axis_2_fault"
            self._reset_phase_tracking()
            return []

        r_state = str(r_info.get("state_name") or "")
        r_homed = bool(r_info.get("homed"))
        r_pos = float(r_info.get("pos") or 0.0)

        if not self._cmd_sent:
            if not self._force_all and r_homed and r_state == "READY":
                self._finish()
                return []
            if now_mono - self._phase_started_at > self.r_timeout_s:
                return self._fail("homing_axis_2_timeout")
            if 2 in busy_axes or r_state != "READY" or r_info.get("moving"):
                return []
            z_info = arm_map.get("0") or {}
            z_homed = bool(z_info.get("homed"))
            z_pos = float(z_info.get("pos") or 0.0)
            self._cmd_sent = True
            self._cmd_sent_at = now_mono
            if r_homed and abs(r_pos) > 1.2:
                if not z_homed or not z_pos >= self._rotate_min:
                    return self._fail("r_clearance_not_confirmed")
                self._r_move_to_zero = True
                self._saw_phase_active = False
                return [{"op": 2, "axis": 2, "target_cmm": 0, "speed": 750, "accel": 100}]
            self._r_move_to_zero = False
            self._saw_phase_active = (r_state in ("INIT", "HOMING")) or (not r_homed)
            return [{"op": 1, "axis": 2}]

        if self._r_move_to_zero:
            if r_state in ("MOVING", "INIT", "HOMING") or r_info.get("moving"):
                self._saw_phase_active = True
            if (
                r_homed
                and r_state == "READY"
                and abs(r_pos) <= 1.5
                and 2 not in busy_axes
                and (self._saw_phase_active or (now_mono - self._cmd_sent_at) >= 0.4)
            ):
                self._finish()
                return []
            if (now_mono - self._phase_started_at) > max(self.r_timeout_s, 10.0):
                self.state = "failed"
                self.reason = "homing_axis_2_timeout"
                self._reset_phase_tracking()
                return []
            return []

        if r_state in ("INIT", "HOMING") or not r_homed:
            self._saw_phase_active = True
        done_ready = r_homed and r_state == "READY" and 2 not in busy_axes
        if done_ready and (self._saw_phase_active or (now_mono - self._cmd_sent_at) >= 0.8):
            self._finish()
            return []
        if (now_mono - self._phase_started_at) > self.r_timeout_s:
            self.state = "failed"
            self.reason = "homing_axis_2_timeout"
            self._reset_phase_tracking()
            return []
        return []

    def _step_home_xz(
        self,
        arm_map: dict,
        busy_axes,
        now_mono: float,
        saved_z_max: float | None,
    ) -> list[dict]:
        for ax_str in ("1", "0"):
            info = arm_map.get(ax_str) or {}
            if not self._axis_healthy(info):
                self.state = "failed"
                self.reason = f"axis_{ax_str}_fault"
                self._reset_phase_tracking()
                return []

        cmds: list[dict] = []
        ax_done: dict[str, bool] = {"1": False, "0": False}
        for ax_str in ("1", "0"):
            ax_int = int(ax_str)
            info = arm_map.get(ax_str) or {}
            state_name = str(info.get("state_name") or "")
            homed = bool(info.get("homed"))
            if not self._xz_sent[ax_str]:
                if ax_int in busy_axes or state_name != "READY" or info.get("moving"):
                    continue
                if not self._force_all and homed:
                    ax_done[ax_str] = True
                elif ax_int not in busy_axes:
                    if ax_str == "0":
                        self._z_home_requested = True
                    self._xz_sent[ax_str] = True
                    self._xz_sent_at[ax_str] = now_mono
                    self._xz_saw_active[ax_str] = (state_name in ("INIT", "HOMING")) or (not homed)
                    cmds.append({"op": 1, "axis": ax_int})
            else:
                if state_name in ("INIT", "HOMING") or not homed:
                    self._xz_saw_active[ax_str] = True
                ax_done[ax_str] = (
                    homed
                    and state_name == "READY"
                    and not info.get("moving") and ax_int not in busy_axes
                    and float(info["rx_mono"]) > self._xz_sent_at[ax_str]
                    and (self._xz_saw_active[ax_str] or (now_mono - self._xz_sent_at[ax_str]) >= 0.8)
                )
        if cmds:
            return cmds
        if ax_done["1"] and ax_done["0"]:
            self._after_xz(arm_map, now_mono)
            return []
        if (now_mono - self._phase_started_at) > self.axis_timeout_s:
            self.state = "failed"
            self.reason = "homing_xz_timeout"
            self._reset_phase_tracking()
            return []
        return []

    def step(
        self,
        arm_map: dict,
        estop: bool,
        link_ok: bool,
        now_mono: float,
        *,
        busy_axes=(),
        saved_z_max: float | None = None,
        external_busy: bool = False,
        rotate_min_z_mm: float = 75.,
    ) -> list[dict]:
        with self._lock:
            active_now = self.state in (
                "homing_r",
                "homing_xz",
                "restoring_limits",
                "lifting_z",
            )
            if estop:
                if active_now or self.state == "waiting_ready":
                    self.state = "aborted"
                    self.reason = "emergency_stop"
                    self._boot_handled = True
                    self._waiting_since = None
                    self._reset_phase_tracking()
                return []

            if not link_ok or not self._axes_fresh(arm_map, now_mono):
                if self.state == "waiting_ready":
                    self._waiting_since = None
                elif active_now and (now_mono - self._phase_started_at) > self.axis_timeout_s:
                    self.state = "failed"
                    self.reason = "telemetry_stale_during_home"
                    self._reset_phase_tracking()
                return []

            all_homed = all(bool((arm_map.get(ax) or {}).get("homed")) for ax in _AXES)
            none_homed = all(not bool((arm_map.get(ax) or {}).get("homed")) for ax in _AXES)
            if all_homed:
                self._saw_all_homed = True
            elif self._saw_all_homed and none_homed and not active_now:
                # STM32 rebooted / reset: re-arm automatic homing on fresh unhomed telemetry
                self._saw_all_homed = False
                self._boot_handled = False
                self._waiting_since = None
                self.state = "idle"
                self.reason = "stm32_reset_detected"

            if self.state in ("idle", "waiting_ready"):
                if not self.enabled or self._boot_handled or external_busy:
                    return []
                all_ready = all(
                    self._axis_healthy(arm_map.get(ax) or {})
                    and str((arm_map.get(ax) or {}).get("state_name") or "") == "READY"
                    for ax in _AXES
                )
                if not all_ready:
                    self._waiting_since = None
                    return []
                if all_homed:
                    self._boot_handled = True
                    self._saw_all_homed = True
                    self.state = "done"
                    self.reason = "already_homed"
                    return []
                if self.state == "idle":
                    self.state = "waiting_ready"
                    self.reason = "waiting_boot_settle"
                    self._waiting_since = now_mono
                    return []
                if self._waiting_since is None:
                    self._waiting_since = now_mono
                    return []
                if (now_mono - self._waiting_since) < self.settle_s:
                    return []
                self._boot_handled = True
                self._waiting_since = None
                self._force_all = False
                self._z_home_requested = False
                self._enter_phase("restoring_limits", now_mono, "restoring_z_limit")

            if not self.is_active():
                return []
            for ax in _AXES:
                if not self._axis_healthy(arm_map[ax]):
                    return self._fail(f"axis_{ax}_fault")
            self._rotate_min = 75. if rotate_min_z_mm is None else float(rotate_min_z_mm)
            if not 0. <= self._rotate_min <= 220.:
                return self._fail("invalid_rotate_min_z")
            z = arm_map["0"]
            if self.state == "restoring_limits":
                cmds = self._restore(z, busy_axes, now_mono, saved_z_max)
                if self.state != "homing_xz":
                    return cmds
            if not self._limit_matches(z, saved_z_max, self._rotate_min):
                return self._fail("z_limit_changed")
            if self.state == "homing_xz":
                cmds = self._step_home_xz(arm_map, busy_axes, now_mono, saved_z_max)
                if self.state not in ("lifting_z", "homing_r"):
                    return cmds
            if not z.get("homed") or not arm_map["1"].get("homed"):
                return self._fail("xz_reference_lost")
            if self.state == "lifting_z":
                if now_mono - self._phase_started_at > self.lift_timeout_s:
                    return self._fail("lifting_z_timeout")
                if z.get("state_name") != "READY" or z.get("moving") or 0 in busy_axes:
                    return []
                if float(z["pos"]) < self._lift_target_z:
                    if self._cmd_sent:
                        return []
                    self._cmd_sent = True
                    self._cmd_sent_at = now_mono
                    return [{"op": 2, "axis": 0, "target_cmm": round(self._lift_target_z*100),
                             "speed": 900, "accel": 320}]
                self._enter_phase("homing_r", now_mono, "auto_homing_r")
            if self.state == "homing_r":
                if any(arm_map[k].get("state_name") != "READY" or arm_map[k].get("moving")
                       or int(k) in busy_axes for k in ("0", "1")):
                    return self._fail("xz_not_stationary")
                return self._step_home_r(arm_map, busy_axes, now_mono, saved_z_max)
            return []

    def status(self) -> dict:
        with self._lock:
            return self._status_locked()

    def _status_locked(self) -> dict:
        return {
            "enabled": bool(self.enabled),
            "lift_after_home": bool(self.lift_after_home),
            "lift_z_mm": round(float(self.lift_z_mm), 1),
            "settle_s": round(float(self.settle_s), 2),
            "state": self.state,
            "reason": self.reason,
            "active": self.state in (
                "waiting_ready",
                "homing_r",
                "homing_xz",
                "restoring_limits",
                "lifting_z",
            ),
            "lift_target_z": round(self._lift_target_z, 1) if self._lift_target_z is not None else None,
        }
