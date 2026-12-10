"""ROS-free 3-slot onboard tray calibration mirroring gripper three-point UX."""

from __future__ import annotations

import threading
import time
import math
from typing import Any, Callable


def _signed_servo_pos(raw_pos: int) -> int:
    val = int(raw_pos) & 0xFFFF
    return val - 0x10000 if val >= 0x8000 else val


def indexed_slots(base_tick, step_deg=60.0, direction=1):
    """Absolute targets avoid accumulated rounding and clamp-induced slot collapse."""
    angle = float(step_deg)
    if not math.isfinite(angle) or not 1 <= angle <= 120:
        raise ValueError("每格角度必须在 1~120° 内")
    if int(direction) not in (-1, 1):
        raise ValueError("方向必须为 +1 或 -1")
    base = int(base_tick)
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
        sleep_fn: Callable[[float], None] = time.sleep,
        now_fn: Callable[[], float] = time.monotonic,
        log_fn: Callable[[str], None] | None = None,
    ) -> None:
        self._send_arm_cmd = send_arm_cmd
        self._read_servo_status = read_servo_status
        self._load_tray_config = load_tray_config
        self._save_tray_config = save_tray_config
        self.gripper_id = int(gripper_id)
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
            rx_mono = float(
                gc.get("rx_mono")
                or g.get("rx_mono")
                or float("-inf")
            )
            if rx_mono >= switched_at + 0.05:
                telemetry_fresh = True
                online = bool(g.get("online", True))
                torque_enabled = bool(gc.get("torque_enabled", g.get("torque_enabled", False)))
                raw_pos = gc.get("current_raw") if gc.get("current_raw") is not None else g.get("pos")
                if raw_pos is not None:
                    raw_int = int(raw_pos)
                    pos = raw_int
                    pos_signed = _signed_servo_pos(raw_int)
                    wrapped_negative = bool(raw_int > 4095 or (raw_int & 0x8000))
                moving = bool(g.get("moving", False))
                err_status = int(g.get("err_status") or 0)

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
            if sid < 2 or sid > 253:
                raise ValueError(f"托盘舵机 ID 必须在 2~253 之间，当前: {sid}")
            self.servo_id = sid
            self.last_error = ""

        # Switch STM32 servo_bus active polling ID to tray servo (baud=0 skips UART reconfig).
        self._send_arm_cmd({"op": 10, "axis": 0, "target_cmm": sid, "speed": 0})
        try:
            self._sleep(0.12)
            self._send_arm_cmd({"op": 21, "axis": 0})
            self._sleep(0.06)
            self._send_arm_cmd({"op": 26, "axis": 0})
        except Exception as exc:
            try:
                self._send_arm_cmd({"op": 10, "axis": 0, "target_cmm": self.gripper_id, "speed": 0})
            except Exception:
                pass
            with self._state_lock:
                self.active = False
                self.last_error = str(exc)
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
            if not self.is_active():
                self._enter_locked()
            self._send_arm_cmd({"op": 21, "axis": 0})
            self._sleep(0.06)
            self._send_arm_cmd({"op": 26, "axis": 2})
            with self._state_lock:
                sid = int(self.servo_id)
                self.captured_mask = 0
                self.switched_at_mono = self._now()
            tt = dict(self._load_tray_config() or {})
            tt["servo_id"] = sid
            tt["captured_mask"] = 0
            tt["base_tick"] = None
            self.base_tick = None
            self._save_tray_config(tt)
            self._log(f"tray servo ID={sid} midpoint calibrated to 2048")
            return self.status()

    def capture(self, slot: int) -> dict[str, Any]:
        slot_idx = int(slot)
        if slot_idx not in (0, 1, 2):
            raise ValueError(f"无效托盘槽位: {slot!r}，应为 0/1/2")
        with self._io_lock:
            with self._state_lock:
                active = self.active
                sid = int(self.servo_id)
                switched_at = self.switched_at_mono
                fallback_slots = dict(self.slot_positions)
            if not active:
                raise RuntimeError("请先点击「进入对准(释力)」切换读取托盘舵机后再记录槽位")
            g, gc = self._read_servo_status()
            g = g or {}
            gc = gc or {}
            rx_mono = float(gc.get("rx_mono") or g.get("rx_mono") or float("-inf"))
            if rx_mono < switched_at + 0.05:
                raise RuntimeError("正在等待托盘舵机 ID=2 最新遥测，请稍候 0.2s 再试")
            if g.get("online") is False:
                raise RuntimeError(f"托盘舵机 ID={sid} 离线无应答，请检查接线与供电")
            raw_pos = gc.get("current_raw") if gc.get("current_raw") is not None else g.get("pos")
            if raw_pos is None:
                raise RuntimeError("托盘舵机编码器位置无效")
            raw_int = int(raw_pos)
            if raw_int < 0 or raw_int > 4095:
                signed_val = _signed_servo_pos(raw_int)
                raise ValueError(
                    f"当前托盘舵机编码器已跨零（原始值 {raw_int} / 有符号 {signed_val}），"
                    "请手动转到槽位1附近后点「舵机置中(2048)」，再逐槽记录"
                )
            # Do NOT emit op=23 here: op=23 writes into STM32's gripper calibration struct.
            with self._state_lock:
                self.slot_positions[str(slot_idx)] = raw_int
                self.captured_mask = (int(self.captured_mask) | (1 << slot_idx)) & 0x07
                new_mask = int(self.captured_mask)
            tt = dict(self._load_tray_config() or {})
            slots = {str(k): int(v) for k, v in (tt.get("slot_positions") or fallback_slots).items()}
            slots[str(slot_idx)] = raw_int
            tt["servo_id"] = sid
            tt["slot_positions"] = slots
            tt["captured_mask"] = new_mask
            self._save_tray_config(tt)
            self._log(f"tray calibration captured slot={slot_idx} raw={raw_int} (ID={sid})")
            return self.status()

    def configure_indexing(self, step_deg=60.0, direction=1):
        with self._io_lock:
            tt = dict(self._load_tray_config() or {})
            base = tt.get("base_tick")
            # Validate even when no reference has been captured yet.
            indexed_slots(2048 if base is None else base, step_deg, direction)
            tt.update(step_deg=float(step_deg), direction=int(direction))
            if base is not None:
                tt["slot_positions"] = indexed_slots(base, step_deg, direction)
            self._save_tray_config(tt)
            self.sync_from_config(tt)
        return self.status()

    def capture_base(self):
        # Reuse fresh-ID/online/range validation without accepting arbitrary legacy slots.
        with self._state_lock:
            if not self.active:
                raise RuntimeError("请先进入对准(释力)，手动将槽位0对准装料位置")
            switched = self.switched_at_mono
        g, gc = self._read_servo_status()
        g, gc = g or {}, gc or {}
        stamp = float(gc.get("rx_mono") or g.get("rx_mono") or float('-inf'))
        if stamp < switched + .05 or self._now() - stamp > .35:
            raise RuntimeError("等待料盘最新遥测")
        if g.get("online") is False or g.get("moving") or g.get("err_status"):
            raise RuntimeError("料盘离线、运动中或有故障")
        raw = gc.get("current_raw", g.get("pos"))
        if raw is None:
            raise RuntimeError("料盘位置无效")
        with self._io_lock:
            tt = dict(self._load_tray_config() or {})
            slots = indexed_slots(raw, tt.get("step_deg", 60), tt.get("direction", 1))
            tt.update(base_tick=int(raw), slot_positions=slots, captured_mask=7,
                      calibration_mode="single_reference")
            self._save_tray_config(tt)
            self.sync_from_config(tt)
        return self.status()

    def exit(self, *, force: bool = False) -> dict[str, Any]:
        with self._io_lock:
            with self._state_lock:
                was_active = self.active
                sid = int(self.servo_id)
            if was_active or force:
                try:
                    if was_active:
                        self._send_arm_cmd({"op": 22, "axis": 0})
                        self._sleep(0.12)
                finally:
                    self._send_arm_cmd({"op": 10, "axis": 0, "target_cmm": self.gripper_id, "speed": 0})
                    self._sleep(0.08)
                    with self._state_lock:
                        self.active = False
                self._log(f"tray calibration exited (ID={sid} locked, restored ID={self.gripper_id})")
            return self.status()

    def restore_gripper_id(self) -> None:
        with self._io_lock:
            if not self.is_active():
                self._send_arm_cmd({"op": 10, "axis": 0, "target_cmm": self.gripper_id, "speed": 0})

    def clear(self) -> dict[str, Any]:
        with self._io_lock:
            with self._state_lock:
                sid = int(self.servo_id)
                self.captured_mask = 0
            tt = dict(self._load_tray_config() or {})
            tt["servo_id"] = sid
            tt["captured_mask"] = 0
            tt["base_tick"] = None
            self._save_tray_config(tt)
            self.sync_from_config(tt)
            self._log("tray calibration marks cleared")
            return self.status()
