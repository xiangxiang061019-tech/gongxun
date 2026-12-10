"""Boot and STM32-reset automatic homing state machine for R1 3-axis arm."""

from __future__ import annotations

import math
import threading

_AXES = ("0", "1", "2")
_MAX_TELEM_AGE_S = 0.60

_BOOL_PARAMS = {"enabled", "lift_after_home"}
_FLOAT_PARAMS = {"lift_z_mm", "settle_s", "axis_timeout_s", "r_timeout_s", "lift_timeout_s"}


class ArmAutoHomer:
    """Safely auto-home R first -> (X, Z) together, restore Z limit, and lift Z."""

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
                    if not 75.0 <= val <= 200.0:
                        raise ValueError("lift_z_mm must be in [75, 200]")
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
            self._force_all = bool(force_all)
            self._waiting_since = None
            self._reset_phase_tracking()
            self.state = "homing_r"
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

    def _advance_after_homing(
        self, next_step: str, arm_map: dict, now_mono: float, saved_z_max: float | None,
    ) -> None:
        order = ["homing_r", "homing_xz", "restoring_limits", "lifting_z"]
        idx = order.index(next_step) if next_step in order else len(order)
        for step_name in order[idx:]:
            if step_name == "homing_r":
                r_info = arm_map.get("2") or {}
                if not self._force_all and r_info.get("homed") and str(r_info.get("state_name") or "") == "READY":
                    continue
                self._enter_phase("homing_r", now_mono, "auto_homing_r")
                return
            if step_name == "homing_xz":
                x_info = arm_map.get("1") or {}
                z_info = arm_map.get("0") or {}
                xz_ready = (
                    x_info.get("homed") and str(x_info.get("state_name") or "") == "READY"
                    and z_info.get("homed") and str(z_info.get("state_name") or "") == "READY"
                )
                if not self._force_all and xz_ready:
                    continue
                self._enter_phase("homing_xz", now_mono, "auto_homing_xz")
                return
            if step_name == "restoring_limits":
                z_info = arm_map.get("0") or {}
                live_max = z_info.get("max_limit")
                if (
                    saved_z_max is not None
                    and 75.0 <= float(saved_z_max) <= 500.0
                    and (live_max is None or abs(float(live_max) - float(saved_z_max)) > 0.15)
                ):
                    self._enter_phase("restoring_limits", now_mono, "restoring_z_limit")
                    return
                continue
            if step_name == "lifting_z":
                if self.lift_after_home:
                    z_info = arm_map.get("0") or {}
                    z_lim = float(z_info.get("max_limit") or 144.7)
                    target_z = min(self.lift_z_mm, max(75.0, z_lim - 1.0))
                    if float(z_info.get("pos") or 0.0) < target_z - 1.5:
                        self._enter_phase("lifting_z", now_mono, f"lifting_z_to_{target_z:.1f}")
                        self._lift_target_z = target_z
                        return
                continue
        self.state = "done"
        self.reason = "auto_home_completed"
        self._force_all = False
        self._saw_all_homed = True
        self._reset_phase_tracking()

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
                self._advance_after_homing("homing_xz", arm_map, now_mono, saved_z_max)
                return []
            if 2 in busy_axes:
                return []
            z_info = arm_map.get("0") or {}
            z_homed = bool(z_info.get("homed"))
            z_pos = float(z_info.get("pos") or 0.0)
            self._cmd_sent = True
            self._cmd_sent_at = now_mono
            if r_homed and r_state == "READY" and abs(r_pos) > 1.2 and z_homed and z_pos >= 75.0:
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
                self._advance_after_homing("homing_xz", arm_map, now_mono, saved_z_max)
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
            self._advance_after_homing("homing_xz", arm_map, now_mono, saved_z_max)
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
                if not self._force_all and homed and state_name == "READY":
                    ax_done[ax_str] = True
                elif ax_int not in busy_axes:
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
                    and ax_int not in busy_axes
                    and (self._xz_saw_active[ax_str] or (now_mono - self._xz_sent_at[ax_str]) >= 0.8)
                )
        if cmds:
            return cmds
        if ax_done["1"] and ax_done["0"]:
            self._advance_after_homing("restoring_limits", arm_map, now_mono, saved_z_max)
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
                self._advance_after_homing("homing_r", arm_map, now_mono, saved_z_max)
                # Fall through into immediate first command

            if self.state == "homing_r":
                cmds = self._step_home_r(arm_map, busy_axes, now_mono, saved_z_max)
                if cmds or self.state != "homing_xz":
                    return cmds

            if self.state == "homing_xz":
                cmds = self._step_home_xz(arm_map, busy_axes, now_mono, saved_z_max)
                if cmds or self.state not in ("restoring_limits", "lifting_z"):
                    return cmds

            if self.state == "restoring_limits":
                z_info = arm_map.get("0") or {}
                live_max = z_info.get("max_limit")
                if (
                    saved_z_max is None
                    or (live_max is not None and abs(float(live_max) - float(saved_z_max)) <= 0.15)
                    or (now_mono - self._phase_started_at) >= 1.2
                ):
                    self._advance_after_homing("lifting_z", arm_map, now_mono, saved_z_max)
                    if self.state != "lifting_z":
                        return []
                else:
                    if not self._cmd_sent and 0 not in busy_axes:
                        self._cmd_sent = True
                        self._cmd_sent_at = now_mono
                        return [{
                            "op": 13,
                            "axis": 0,
                            "target_cmm": int(round(float(saved_z_max) * 100.0)),
                        }]
                    return []

            if self.state == "lifting_z":
                z_info = arm_map.get("0") or {}
                if not self._axis_healthy(z_info) or not z_info.get("homed"):
                    self.state = "failed"
                    self.reason = "lifting_z_fault"
                    self._reset_phase_tracking()
                    return []
                z_lim = float(z_info.get("max_limit") or 144.7)
                target_z = min(self.lift_z_mm, max(75.0, z_lim - 1.0))
                self._lift_target_z = target_z
                z_pos = float(z_info.get("pos") or 0.0)
                z_state = str(z_info.get("state_name") or "")
                if not self._cmd_sent:
                    if z_pos >= target_z - 1.5 and z_state == "READY":
                        self.state = "done"
                        self.reason = "auto_home_completed"
                        self._force_all = False
                        self._saw_all_homed = True
                        self._reset_phase_tracking()
                        return []
                    if z_state == "READY" and 0 not in busy_axes:
                        self._cmd_sent = True
                        self._cmd_sent_at = now_mono
                        return [{
                            "op": 2,
                            "axis": 0,
                            "target_cmm": int(round(target_z * 100.0)),
                            "speed": 900,
                            "accel": 320,
                        }]
                    return []
                if z_state == "READY" and abs(z_pos - target_z) <= 1.5 and 0 not in busy_axes:
                    self.state = "done"
                    self.reason = "auto_home_completed"
                    self._force_all = False
                    self._saw_all_homed = True
                    self._reset_phase_tracking()
                    return []
                if (now_mono - self._phase_started_at) > self.lift_timeout_s:
                    self.state = "failed"
                    self.reason = "lifting_z_timeout"
                    self._reset_phase_tracking()
                    return []
                return []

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
