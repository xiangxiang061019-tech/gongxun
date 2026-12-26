"""ROS-free 3-slot onboard tray calibration mirroring gripper three-point UX."""

from __future__ import annotations

import threading
import time
import math
from typing import Any, Callable

from r1_mission.servo_tray import slot_index, tick


def _signed_servo_pos(raw_pos: int) -> int:
    val = int(raw_pos) & 0xFFFF
    return val - 0x10000 if val >= 0x8000 else val


def indexed_slots(base_tick, step_deg=60.0, direction=1):
    """Absolute targets avoid accumulated rounding and clamp-induced slot collapse."""
    angle = float(step_deg)
    if not math.isfinite(angle) or not 1 <= angle <= 120:
        raise ValueError("每格角度必须在 1~120° 内")
    if isinstance(direction, bool) or float(direction) not in (-1, 1):
        raise ValueError("方向必须为 +1 或 -1")
    base = tick(base_tick)
    slots = {str(i): base + int(direction) * round(i * angle * 4096 / 360) for i in range(3)}
    if any(not 0 <= tick <= 4095 for tick in slots.values()):
        raise ValueError("生成槽位跨越编码器边界，请在基准位置中2048后重新记录；不会截断或绕回")
    return slots


class TrayCalController:
    """Temporarily switches STM32 servo bus polling to tray ID=2 for hand-turn calibration."""

    def __init__(
        self,
        *,
        send_arm_cmd: Callable[[dict], dict | None],
        read_servo_status: Callable[[], tuple[dict, dict]],
        load_tray_config: Callable[[], dict],
        save_tray_config: Callable[[dict], Any],
        gripper_id: int = 1,
        require_lock_ack: bool = False,
        sleep_fn: Callable[[float], None] = time.sleep,
        now_fn: Callable[[], float] = time.monotonic,
        log_fn: Callable[[str], None] | None = None,
    ) -> None:
        self._send_arm_cmd = send_arm_cmd
        self._read_servo_status = read_servo_status
        self._load_tray_config = load_tray_config
        self._save_tray_config = save_tray_config
        self.gripper_id = int(gripper_id)
        self._require_lock_ack = require_lock_ack
        self._sleep = sleep_fn
        self._now = now_fn
        self._log = log_fn or (lambda _msg: None)

        # _state_lock protects only non-blocking in-memory fields (never held across I/O or sleep).
        # _io_lock serializes bus switch/cal operations without blocking status() or ROS callbacks.
        self._state_lock = threading.RLock()
        self._io_lock = threading.Lock()
        self.active = False
        self.servo_id = 2
        self.speed: int = 500
        self.switched_at_mono = 0.0
        self.slot_positions: dict[str, int] = {"0": 682, "1": 2048, "2": 3413}
        self.captured_mask = 0
        self.last_error = ""
        self._retry_lock = False
        self.step_deg = 60.0
        self.direction = 1
        self.base_tick = None
        try:
            self.sync_from_config(self._load_tray_config())
        except Exception:
            pass

    def is_active(self) -> bool:
        with self._state_lock:
            return bool(self.active)

    def sync_from_config(self, tt_doc: dict | None) -> None:
        if not isinstance(tt_doc, dict):
            return
        with self._state_lock:
            self.step_deg = float(tt_doc.get("step_deg", self.step_deg))
            self.direction = int(tt_doc.get("direction", self.direction))
            self.base_tick = tt_doc.get("base_tick", self.base_tick)
            sid = int(tt_doc.get("servo_id", self.servo_id) or self.servo_id)
            if 2 <= sid <= 253:
                self.servo_id = sid
            if "speed" in tt_doc and tt_doc["speed"] is not None:
                self.speed = max(0, min(4095, int(tt_doc["speed"])))
            slots = tt_doc.get("slot_positions")
            if isinstance(slots, dict):
                merged = dict(self.slot_positions)
                for key in ("0", "1", "2"):
                    if key in slots or int(key) in slots:
                        val = slots.get(key, slots.get(int(key)))
                        merged[key] = max(0, min(4095, int(val)))
                self.slot_positions = merged
            if "captured_mask" in tt_doc and tt_doc["captured_mask"] is not None:
                self.captured_mask = int(tt_doc["captured_mask"]) & 0x07

    def status(self) -> dict[str, Any]:
        with self._state_lock:
            active = self.active
            sid = self.servo_id
            speed = int(self.speed)
            switched_at = self.switched_at_mono
            slots = dict(self.slot_positions)
            mask = int(self.captured_mask) & 0x07
            last_error = self.last_error

        online: bool | None = None
        torque_enabled = True
        pos: int | None = None
        pos_signed: int | None = None
        wrapped_negative = False
        moving = False
        err_status = 0
        telemetry_fresh = False

        if active:
            g, gc = self._read_servo_status()
            g = g or {}
            gc = gc or {}
            # A newly published 0x89 may contain a position from before the
            # ID switch. Qualify its device sample time as well as both frames.
            rx_mono = float(gc.get("rx_mono") or g.get("rx_mono") or -math.inf)
            age = float(gc.get("position_age_ms", g.get("age_ms", 0))) / 1000
            stamp = min(rx_mono - age,
                        float(g.get("rx_mono", rx_mono)) - float(g.get("age_ms", 0))/1000)
            if (not self._retry_lock and math.isfinite(stamp) and age >= 0
                    and stamp >= switched_at + .05 and self._now() - stamp <= .35):
                telemetry_fresh = True
                online = bool(g.get("online") and g.get("valid", True) and gc.get("active", True))
                torque_enabled = bool(gc.get("torque_enabled", g.get("torque_enabled", False)))
                raw_pos = gc.get("current_raw") if gc.get("current_raw") is not None else g.get("pos")
                if raw_pos is not None:
                    raw_int = int(raw_pos)
                    pos = raw_int
                    pos_signed = _signed_servo_pos(raw_int)
                    wrapped_negative = bool(raw_int > 4095 or (raw_int & 0x8000))
                moving = bool(g.get("moving", False))
                err_status = int(g.get("err_status") or gc.get("last_error") or 0)

        return {
            "active": active,
            "servo_id": sid,
            "speed": speed,
            "online": online,
            "torque_enabled": torque_enabled,
            "pos": pos,
            "pos_signed": pos_signed,
            "wrapped_negative": wrapped_negative,
            "moving": moving,
            "err_status": err_status,
            "telemetry_fresh": telemetry_fresh,
            "slot_positions": slots,
            "captured_mask": mask,
            "calibrated": (mask & 0x07) == 0x07,
            "last_error": last_error,
            "step_deg": self.step_deg,
            "direction": self.direction,
            "base_tick": self.base_tick,
        }

    def _enter_locked(self, servo_id: int | None = None) -> dict[str, Any]:
        self.sync_from_config(self._load_tray_config())
        with self._state_lock:
            sid = int(servo_id) if servo_id is not None else int(self.servo_id)
            if sid != 2:
                raise ValueError("托盘仅允许 ID=2")
            self.servo_id = sid
            self.last_error = ""

        # Switch STM32 servo_bus active polling ID to tray servo (baud=0 skips UART reconfig).
        with self._state_lock:
            self.switched_at_mono = math.inf
        released = False
        try:
            self._send_arm_cmd({"op": 10, "axis": 0, "target_cmm": sid, "speed": 0})
            self._sleep(0.12)
            self._send_arm_cmd({"op": 21, "axis": 0})
            released = True
            self._sleep(0.06)
            self._send_arm_cmd({"op": 26, "axis": 0})
        except Exception as exc:
            with self._state_lock:
                self.active = True
                self.last_error = str(exc)
            self._restore_locked(released)
            raise

        with self._state_lock:
            self.active = True
            self.switched_at_mono = self._now()
        self._log(f"tray calibration entered (ID={sid}, torque released)")
        return self.status()

    def enter(self, servo_id: int | None = None) -> dict[str, Any]:
        with self._io_lock:
            return self._enter_locked(servo_id=servo_id)

    def set_midpoint(self) -> dict[str, Any]:
        with self._io_lock:
            if self._retry_lock:
                raise RuntimeError("请先重试退出锁力")
            if not self.is_active():
                self._enter_locked()
            self._send_arm_cmd({"op": 21, "axis": 0})
            self._sleep(0.06)
            # Invalidate first. If the write or the bus fails, never use pre-midpoint ticks.
            self._save(captured_mask=0, base_tick=None, calibration_mode="independent")
            self._send_arm_cmd({"op": 26, "axis": 2})
            with self._state_lock:
                self.switched_at_mono = self._now()
            return self.status()

    def _save(self, **patch):
        tt = dict(self._load_tray_config() or {})
        tt.update(patch, servo_id=2, enabled=True)
        self._save_tray_config(tt)
        self.sync_from_config(tt)

    def _sample(self):
        st = self.status()
        if not st["active"]:
            raise RuntimeError("请先进入对准（释力）")
        if not st["telemetry_fresh"]:
            raise RuntimeError("等待托盘舵机 ID=2 最新遥测")
        if (not st["online"] or st["moving"] or st["err_status"] or st["torque_enabled"]
                or st["pos"] is None):
            raise RuntimeError("托盘离线、未释力、运动中或有故障")
        if st["wrapped_negative"] or st["pos"] < 0:
            raise ValueError(f"编码器已跨零（原始值 {st['pos']}），请置中 2048 后重新标定三槽")
        return tick(st["pos"])

    def _set_slot(self, slot, pos):
        tt = self._load_tray_config() or {}
        slots = {str(k): int(v) for k, v in (tt.get("slot_positions") or {}).items()}
        slots[str(slot)] = pos
        self._save(slot_positions=slots, captured_mask=int(tt.get("captured_mask", 0)) | (1 << slot),
                   calibration_mode="independent", base_tick=None)
        return self.status()

    def set_slot(self, slot, pos):
        with self._io_lock:
            return self._set_slot(slot_index(slot), tick(pos))

    def capture_slot(self, slot):
        with self._io_lock:
            return self._set_slot(slot_index(slot), self._sample())

    capture = capture_slot

    def configure_indexing(self, step_deg=60.0, direction=1):
        with self._io_lock:
            tt = self._load_tray_config() or {}
            base = tt.get("base_tick")
            # With independent slots only store the preference. Explicit capture_base
            # is the only way to replace hand-trimmed ticks with an inferred triplet.
            infer = base is not None and tt.get("calibration_mode") == "single_reference"
            slots = indexed_slots(base if infer else (0 if float(direction) > 0 else 4095),
                                  step_deg, direction)
            self._save(step_deg=float(step_deg), direction=int(direction),
                       **({"slot_positions": slots} if infer else {}))
        return self.status()

    def capture_base(self, step_deg=None, direction=None):
        with self._io_lock:
            raw = self._sample()
            tt = self._load_tray_config() or {}
            step = tt.get("step_deg", 60) if step_deg is None else step_deg
            sign = tt.get("direction", 1) if direction is None else direction
            slots = indexed_slots(raw, step, sign)
            self._save(base_tick=raw, slot_positions=slots, captured_mask=7,
                       step_deg=float(step), direction=int(sign), calibration_mode="single_reference")
        return self.status()

    def _restore_locked(self, relock):
        # Never interpret a failed exit as permission to rotate, even if the
        # final switch to ID 1 went through. A retry must address ID 2 again.
        try:
            try:
                if relock:
                    if self._retry_lock:
                        self._send_arm_cmd({"op": 10, "axis": 0, "target_cmm": 2, "speed": 0})
                        self._sleep(.12)
                    start = self._now()
                    self._send_arm_cmd({"op": 22, "axis": 0})
                    self._sleep(.12)
                    # On 0x89-equipped boards wait for the new torque indication
                    # before changing IDs. No position/torque query is transmitted.
                    for _ in range(20):
                        _, gc = self._read_servo_status()
                        if not self._require_lock_ack and (not gc or "active" not in gc):
                            break
                        if (gc and gc.get("rx_mono", -math.inf) > start and gc.get("active") is False
                                and gc.get("torque_enabled") and not gc.get("last_error")):
                            break
                        self._sleep(.03)
                    else:
                        raise RuntimeError("未确认 ID=2 重新锁力，请检查遥测并重试退出")
            finally:
                self._send_arm_cmd({"op": 10, "axis": 0, "target_cmm": self.gripper_id, "speed": 0})
                self._sleep(.08)
        except Exception as exc:
            with self._state_lock:
                self._retry_lock = self.active = True
                self.last_error = str(exc)
            raise
        with self._state_lock:
            self._retry_lock = self.active = False

    def exit(self, *, force: bool = False) -> dict[str, Any]:
        with self._io_lock:
            active = self.is_active()
            if active or force:
                self._restore_locked(active)
                self._log(f"tray calibration exited (restored ID={self.gripper_id})")
            return self.status()

    def restore_gripper_id(self) -> None:
        with self._io_lock:
            if not self.is_active():
                self._send_arm_cmd({"op": 10, "axis": 0, "target_cmm": self.gripper_id, "speed": 0})

    def clear(self) -> dict[str, Any]:
        with self._io_lock:
            self._save(captured_mask=0, base_tick=None, calibration_mode="independent")
            self._log("tray calibration marks cleared")
            return self.status()
