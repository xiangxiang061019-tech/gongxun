#!/usr/bin/env python3
"""Eye-in-hand color-material visual servoing for the R1 3-axis arm — PID + EMA version."""

from __future__ import annotations

import math
import threading

COLOR_NAMES = {
    1: "红",
    2: "黄",
    3: "蓝",
    4: "绿",
    5: "黑",
    6: "浅蓝",
}

COLOR_SLUGS = {
    1: "red",
    2: "yellow",
    3: "blue",
    4: "green",
    5: "black",
    6: "light_blue",
}

_COLOR_ALIASES = {
    "1": 1, "red": 1, "r": 1, "红": 1, "红色": 1,
    "2": 2, "yellow": 2, "y": 2, "黄": 2, "黄色": 2,
    "3": 3, "blue": 3, "b": 3, "蓝": 3, "蓝色": 3,
    "4": 4, "green": 4, "g": 4, "绿": 4, "绿色": 4,
    "5": 5, "black": 5, "k": 5, "黑": 5, "黑色": 5,
    "6": 6, "light_blue": 6, "lightblue": 6, "cyan": 6, "lb": 6, "浅蓝": 6, "浅蓝色": 6,
}

_FLOAT_PARAMS = {
    "target_u", "target_v", "deadband_px", 
    "kp_r", "kp_x", "kd_r", "kd_x", "ki_r", "ki_x",
    "sign_r", "sign_x",
    "max_step_r", "max_step_x", "r_min", "r_max", "x_min", "x_max",
    "z_safe_min_mm", "min_cmd_interval_s", "settle_vision_delay_s",
    "vision_timeout_s", "vision_alpha",
    "integral_max_r", "integral_max_x",
}
_INT_PARAMS = {"speed_r", "accel_r", "speed_x", "accel_x"}
_BOOL_PARAMS = {"require_stable"}


def resolve_color_id(value) -> int:
    """Resolve integer id, slug, or Chinese color name to 1..6."""
    if isinstance(value, bool):
        raise ValueError(f"invalid color: {value!r}")
    if isinstance(value, (int, float)):
        cid = int(value)
        if cid in COLOR_NAMES:
            return cid
        raise ValueError(f"unsupported color_id: {cid}")
    key = str(value or "").strip().lower().replace("-", "_").replace(" ", "_")
    if key in _COLOR_ALIASES:
        return _COLOR_ALIASES[key]
    raise ValueError(f"unsupported color: {value!r}")


def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


class ArmColorTracker:
    """Track a chosen material color with R (axis 2) + X (axis 1) visual servoing — PID + EMA."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.enabled = False
        self.target_color_id = 1
        self.state = "idle"
        self.reason = ""

        self.target_u = 960.0
        self.target_v = 540.0
        self.deadband_px = 20.0
        
        # PID gains (保守初始值，可通过 HTTP API 实时调整)
        self.kp_r = 0.04      # 比例（从 0.06 降低，因为加了 D）
        self.kp_x = 0.10      # 比例（从 0.17 降低）
        self.kd_r = 0.015     # 微分（阻尼，减少抖动）
        self.kd_x = 0.025     # 微分
        self.ki_r = 0.0005    # 积分（很小，消稳态误差）
        self.ki_x = 0.0005    # 积分
        self.integral_max_r = 5.0  # 积分饱和上限（度）
        self.integral_max_x = 5.0  # 积分饱和上限（mm）
        
        # Vision smoothing
        self.vision_alpha = 0.5    # EMA 低通滤波系数（0=全平滑, 1=不过滤）
        
        self.sign_r = 1.0
        self.sign_x = -1.0
        self.max_step_r = 35.0
        self.max_step_x = 35.0
        self.r_min = -90.0
        self.r_max = 90.0
        self.x_min = 2.0
        self.x_max = 74.0
        self.z_safe_min_mm = 75.0
        self.speed_r = 1200
        self.accel_r = 500
        self.speed_x = 1200
        self.accel_x = 800
        self.min_cmd_interval_s = 0.08
        self.settle_vision_delay_s = 0.04
        self.vision_timeout_s = 0.8
        self.require_stable = True

        self._last_cmd_mono = {"1": 0.0, "2": 0.0}
        self._last_ready_mono = {"1": 0.0, "2": 0.0}
        self._prev_axis_state = {"1": "", "2": ""}
        self._last_target = None
        self._last_cmd = None
        
        # PID 状态变量
        self._prev_err_r = 0.0
        self._prev_err_x = 0.0
        self._integral_r = 0.0
        self._integral_x = 0.0
        self._filt_u = None    # EMA 滤波后的 U 坐标
        self._filt_v = None    # EMA 滤波后的 V 坐标
        self._prev_step_mono = 0.0

    def configure(self, **kwargs) -> dict:
        with self._lock:
            self._apply_overrides(kwargs)
            return self._status_locked()

    def _apply_overrides(self, kwargs: dict) -> None:
        for key, value in kwargs.items():
            if value is None:
                continue
            if key in _FLOAT_PARAMS:
                val = float(value)
                if key in ("sign_r", "sign_x"):
                    val = -1.0 if val < 0 else 1.0
                setattr(self, key, val)
            elif key in _INT_PARAMS:
                setattr(self, key, max(1, int(value)))
            elif key in _BOOL_PARAMS:
                setattr(self, key, bool(value))

    def start(self, color, **kwargs) -> dict:
        cid = resolve_color_id(color)
        with self._lock:
            self._apply_overrides(kwargs)
            self.target_color_id = cid
            self.enabled = True
            self.state = "searching"
            self.reason = ""
            self._last_target = None
            self._last_cmd = None
            self._last_cmd_mono = {"1": 0.0, "2": 0.0}
            # Reset PID state
            self._prev_err_r = 0.0
            self._prev_err_x = 0.0
            self._integral_r = 0.0
            self._integral_x = 0.0
            self._filt_u = None
            self._filt_v = None
            self._prev_step_mono = 0.0
            return self._status_locked()

    def stop(self, reason: str = "stopped") -> dict:
        with self._lock:
            self.enabled = False
            self.state = "idle"
            self.reason = str(reason or "stopped")
            return self._status_locked()

    def _update_axis_readiness(self, arm_map: dict, now_mono: float) -> None:
        for ax in ("1", "2"):
            cur = str((arm_map.get(ax) or {}).get("state_name") or "")
            if cur == "READY" and self._prev_axis_state[ax] != "READY":
                self._last_ready_mono[ax] = now_mono
            self._prev_axis_state[ax] = cur

    def _check_interlocks(self, arm_map: dict) -> str:
        z = arm_map.get("0") or {}
        x = arm_map.get("1") or {}
        r = arm_map.get("2") or {}
        if not z or not x or not r:
            return "waiting_arm_telemetry"
        if not z.get("homed"):
            return "z_not_homed"
        if float(z.get("pos") or 0.0) < self.z_safe_min_mm:
            return f"z_below_{self.z_safe_min_mm:.0f}mm"
        if not x.get("homed"):
            return "x_not_homed"
        if not r.get("homed"):
            return "r_not_homed"
        return ""

    def _select_target(self, materials: list[dict]) -> tuple[dict | None, str]:
        matches = [
            m for m in (materials or [])
            if int(m.get("color_id") or 0) == self.target_color_id
        ]
        if not matches:
            return None, "target_not_visible"
        if self.require_stable:
            stable = [m for m in matches if m.get("stable")]
            if not stable:
                return None, "target_stabilizing"
            matches = stable
        best = min(
            matches,
            key=lambda m: (
                math.hypot(
                    float(m.get("center_x") or 0.0) - self.target_u,
                    float(m.get("center_y") or 0.0) - self.target_v,
                ),
                -float(m.get("area_px") or 0.0),
            ),
        )
        return best, ""

    def _axis_ready_for_cmd(self, ax: str, axis_info: dict, vision_mono: float, now_mono: float) -> bool:
        if str(axis_info.get("state_name") or "") != "READY":
            return False
        if now_mono - self._last_cmd_mono[ax] < self.min_cmd_interval_s:
            return False
        ref_mono = max(self._last_ready_mono[ax], self._last_cmd_mono[ax])
        if vision_mono <= ref_mono + self.settle_vision_delay_s:
            return False
        return True

    def step(
        self,
        materials: list[dict],
        vision_mono: float | None,
        arm_map: dict,
        estop: bool,
        now_mono: float,
    ) -> list[dict]:
        """Compute next MOVE_ABS commands using PID + EMA filter."""
        with self._lock:
            self._update_axis_readiness(arm_map, now_mono)
            if not self.enabled:
                return []
            if estop:
                self.enabled = False
                self.state = "idle"
                self.reason = "emergency_stop"
                return []

            blocker = self._check_interlocks(arm_map)
            if blocker:
                self.state = "blocked"
                self.reason = blocker
                return []

            if vision_mono is None or (now_mono - vision_mono) > self.vision_timeout_s:
                self.state = "searching"
                self.reason = "vision_stale"
                return []

            hit, miss_reason = self._select_target(materials)
            if hit is None:
                self.state = "searching"
                self.reason = miss_reason
                self._last_target = None
                return []

            # Raw vision coordinates
            cx_raw = float(hit.get("center_x") or 0.0)
            cy_raw = float(hit.get("center_y") or 0.0)
            
            # EMA low-pass filter on vision input
            alpha = self.vision_alpha
            if self._filt_u is None:
                self._filt_u = cx_raw
                self._filt_v = cy_raw
            else:
                self._filt_u = alpha * cx_raw + (1.0 - alpha) * self._filt_u
                self._filt_v = alpha * cy_raw + (1.0 - alpha) * self._filt_v
            
            du = self._filt_u - self.target_u
            dv = self._filt_v - self.target_v
            err_px = math.hypot(du, dv)
            
            # Time delta for D and I terms
            dt = now_mono - self._prev_step_mono
            if dt <= 0.0 or dt > 0.5:
                dt = 0.04  # Fallback / initialization
            self._prev_step_mono = now_mono
            
            self._last_target = {
                "color_id": self.target_color_id,
                "color_name": COLOR_NAMES.get(self.target_color_id, ""),
                "cx": round(cx_raw, 1),
                "cy": round(cy_raw, 1),
                "du": round(du, 1),
                "dv": round(dv, 1),
                "err_px": round(err_px, 1),
                "radius": round(float(hit.get("radius") or 0.0), 1),
            }

            cmds: list[dict] = []
            r_info = arm_map.get("2") or {}
            x_info = arm_map.get("1") or {}
            r_pos = float(r_info.get("pos") or 0.0)
            x_pos = float(x_info.get("pos") or 0.0)

            # === R axis (rotation) PID control ===
            if abs(du) > self.deadband_px and self._axis_ready_for_cmd("2", r_info, vision_mono, now_mono):
                # Update integral with antiwindup
                self._integral_r += du * dt
                max_integral = self.integral_max_r / max(self.ki_r, 1e-6)
                self._integral_r = _clamp(self._integral_r, -max_integral, max_integral)
                
                # PID terms
                p_term_r = self.kp_r * du
                i_term_r = self.ki_r * self._integral_r
                d_term_r = self.kd_r * (du - self._prev_err_r) / dt if dt > 0 else 0.0
                
                delta_r = _clamp(
                    self.sign_r * (p_term_r + i_term_r + d_term_r),
                    -self.max_step_r,
                    self.max_step_r
                )
                next_r = _clamp(r_pos + delta_r, self.r_min, self.r_max)
                if abs(next_r - r_pos) >= 0.3:
                    cmds.append({
                        "op": 2,
                        "axis": 2,
                        "target_cmm": int(round(next_r * 100.0)),
                        "speed": self.speed_r,
                        "accel": self.accel_r,
                    })
                    self._last_cmd_mono["2"] = now_mono
            else:
                # Clear integral when not commanding
                self._integral_r = 0.0
            
            self._prev_err_r = du

            # === X axis (extend) PID control ===
            if abs(dv) > self.deadband_px and self._axis_ready_for_cmd("1", x_info, vision_mono, now_mono):
                # Update integral with antiwindup
                self._integral_x += dv * dt
                max_integral = self.integral_max_x / max(self.ki_x, 1e-6)
                self._integral_x = _clamp(self._integral_x, -max_integral, max_integral)
                
                # PID terms
                p_term_x = self.kp_x * dv
                i_term_x = self.ki_x * self._integral_x
                d_term_x = self.kd_x * (dv - self._prev_err_x) / dt if dt > 0 else 0.0
                
                delta_x = _clamp(
                    self.sign_x * (p_term_x + i_term_x + d_term_x),
                    -self.max_step_x,
                    self.max_step_x
                )
                next_x = _clamp(x_pos + delta_x, self.x_min, self.x_max)
                if abs(next_x - x_pos) >= 0.3:
                    cmds.append({
                        "op": 2,
                        "axis": 1,
                        "target_cmm": int(round(next_x * 100.0)),
                        "speed": self.speed_x,
                        "accel": self.accel_x,
                    })
                    self._last_cmd_mono["1"] = now_mono
            else:
                # Clear integral when not commanding
                self._integral_x = 0.0
            
            self._prev_err_x = dv

            if cmds:
                self._last_cmd = list(cmds)

            if abs(du) <= self.deadband_px and abs(dv) <= self.deadband_px:
                self.state = "locked"
                self.reason = "within_deadband"
            else:
                self.state = "tracking"
                self.reason = ""
            return cmds

    def status(self) -> dict:
        with self._lock:
            return self._status_locked()

    def _status_locked(self) -> dict:
        return {
            "enabled": self.enabled,
            "state": self.state,
            "reason": self.reason,
            "target_color_id": self.target_color_id,
            "target_color_name": COLOR_NAMES.get(self.target_color_id, ""),
            "target_color_slug": COLOR_SLUGS.get(self.target_color_id, ""),
            "target_uv": [round(self.target_u, 1), round(self.target_v, 1)],
            "deadband_px": round(self.deadband_px, 1),
            "kp_r": self.kp_r,
            "kp_x": self.kp_x,
            "sign_r": self.sign_r,
            "sign_x": self.sign_x,
            "r_limits": [self.r_min, self.r_max],
            "x_limits": [self.x_min, self.x_max],
            "z_safe_min_mm": self.z_safe_min_mm,
            "last_target": dict(self._last_target) if self._last_target else None,
            "last_cmd": list(self._last_cmd) if self._last_cmd else None,
        }
