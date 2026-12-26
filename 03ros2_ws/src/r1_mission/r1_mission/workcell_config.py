"""Shared calibration, pose checks and lossless updates. No ROS or hardware I/O."""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import tempfile
import threading
import time

ROOT = Path(os.environ.get("R1_CONFIG_HOME") or Path.home() / ".config")
DEFAULT_POSES_PATH = ROOT / "r1_arm" / "workcell_poses.json"
ARM_CAL_FILE = ROOT / "r1_ui" / "arm_calibration.json"
NAMES = ("travel", "qr_view", "turntable_view", "place_view")
Z_ROTATE_SAFE_MIN_MM = 75.0
# Defaults only when a field has never been calibrated. Same axes as S2-lock.
FACTORY = {"z": (0., 144.7), "x": (0., 77.4), "r": (-180., 360.)}
_WRITE_LOCK = threading.RLock()


def read_doc(path):
    path = Path(path)
    if not path.exists():
        return {}
    raw = json.loads(path.read_text(encoding="utf-8-sig"))
    if not isinstance(raw, dict):
        raise ValueError(f"{path.name} 必须为 JSON 对象")
    return raw


def merge(base, patch):
    result = dict(base)
    for k, v in patch.items():
        k = str(k)
        if isinstance(v, dict) and isinstance(result.get(k), dict):
            v = merge(result[k], v)
        result[k] = v
    return result


def update_file(path, patch, *, expected=None, replace_keys=(), before_replace=None):
    """Keep vendor-specific nested data, even on a legacy file."""
    path = Path(path)
    with _WRITE_LOCK:
        path.parent.mkdir(parents=True, exist_ok=True)
        current = read_doc(path)
        if expected is not None and current != expected:
            raise ValueError("配置在操作期间已变更，未覆盖原文件，请重新操作")
        doc = merge({k: v for k, v in current.items() if k not in replace_keys}, patch)
        text = json.dumps(doc, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
        fd, name = tempfile.mkstemp(dir=path.parent, prefix="." + path.name)
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as stream:
                stream.write(text)
                stream.flush()
                os.fsync(stream.fileno())
            if path.exists():
                os.chmod(name, path.stat().st_mode & 0o777)
            if hasattr(os, "geteuid") and os.geteuid() == 0:
                # A root UI may create the file for a non-root ROS process.
                st = (path if path.exists() else path.parent).stat()
                os.chown(name, st.st_uid, st.st_gid)
            # An optional final validity check may veto this transaction.
            # Run it once, even if the atomic replacement needs a retry.
            if before_replace is not None:
                before_replace()
            replace_json(name, path)
        finally:
            Path(name).unlink(missing_ok=True)
        return doc


def replace_json(name, path):
    # A transient Windows handle without delete sharing can veto
    # replacement even after fsync. Retry the same atomic operation,
    # never remove the old file or fall back to an in-place write.
    for pause in (.01, .025, .05, None):
        try:
            os.replace(name, path)
            return
        except PermissionError as exc:
            if pause is None or getattr(exc, "winerror", None) not in (5, 32, 33):
                raise
            time.sleep(pause)


def number(v, label):
    if isinstance(v, bool) or v is None or not math.isfinite(float(v)):
        raise ValueError(f"{label} 必须为有限数值")
    return float(v)


def rotate_gate(value, z_max=220.0):
    """Use the same 0.01 mm resolution as ARM_CMD_SET_ROTATE_MIN_Z."""
    gate = Z_ROTATE_SAFE_MIN_MM if value is None else number(value, "rotate_min_z_mm")
    maximum = min(220.0, number(z_max, "Z 上限"))
    if not 0.0 <= gate <= maximum or round(gate * 100) / 100 > maximum:
        raise ValueError(f"旋转高度需在 0 到 {maximum:g} mm 之间，且不得高于 Z 上限")
    return round(gate * 100) / 100


def calibration(path=ARM_CAL_FILE, live=None):
    saved = read_doc(path).get("arm_limits") or {}
    result = {}
    for axis, k in enumerate("zxr"):
        item = saved.get(str(axis)) or {}
        feedback = (live or {}).get(str(axis)) or {}
        lo, hi = FACTORY[k]
        row = {}
        for key, fallback in (("min_limit", lo), ("max_limit", hi)):
            v = item.get(key)
            if v is None:
                v = feedback.get(key)
            row[key] = number(fallback if v is None else v, k + "." + key)
        if row["min_limit"] >= row["max_limit"]:
            raise ValueError(f"{k} 软限位区间无效")
        for key, factor, maximum in (("speed_mm_s", 10, 32767), ("accel_mm_s2", 1, 65535)):
            if item.get(key) is not None:
                v = number(item[key], k + "." + key)
                if not 1 <= round(v * factor) <= maximum:
                    raise ValueError(f"{k} {key} 超出通信字段范围")
                row[key] = v
        result[k] = row
    gate = rotate_gate((saved.get("2") or {}).get("rotate_min_z_mm"), result["z"]["max_limit"])
    result["z"]["safe"] = max(result["z"]["min_limit"], gate)
    return result


def bounded_defaults(limits):
    def fit(k, v):
        return min(limits[k]["max_limit"], max(limits[k]["min_limit"], v))
    def pose(x, z):
        return dict(x=fit("x", x), r=fit("r", 0), z=fit("z", z))
    top = limits["z"]["max_limit"]
    return {"travel": pose(0, limits["z"]["safe"]),
            "qr_view": pose(0, top), "turntable_view": pose(25, top),
            "place_view": dict(pose(25, top), stack_z=None)}


def checked(k, value, limits):
    value = number(value, k)
    lo, hi = limits[k]["min_limit"], limits[k]["max_limit"]
    if not lo <= value <= hi or not lo <= round(value * 100) / 100 <= hi:
        raise ValueError(f"{k.upper()}={value:g} 超出校准区间 [{lo:g}, {hi:g}]")
    return value


def checked_pose(name, data, limits):
    if name not in NAMES or not isinstance(data, dict):
        raise ValueError("未知位姿或数据格式错误")
    values = {k: checked(k, data.get(k), limits) for k in "zxr"}
    if name != "qr_view" and values["z"] < limits["z"]["safe"]:
        title = {"travel": "跑图位", "turntable_view": "转盘观测位", "place_view": "放置观测位"}[name]
        raise ValueError(f"{title}低于安全旋转高度 {limits['z']['safe']:g} mm")
    if name == "place_view":
        z = data.get("stack_z")
        values["stack_z"] = None if z is None or z == "" else checked("z", z, limits)
        if values["stack_z"] is not None and values["stack_z"] < limits["z"]["safe"]:
            raise ValueError(f"码垛观测位低于安全旋转高度 {limits['z']['safe']:g} mm")
    return values


def calibrated_profiles(limits, axis, speed, accel):
    row = limits[axis]
    return (round(row["speed_mm_s"] * 10) if "speed_mm_s" in row else int(speed),
            round(row["accel_mm_s2"]) if "accel_mm_s2" in row else int(accel))


def arm_detail(k, info, lock=None, tol=None):
    unit = "°" if k == "r" else "mm"
    def fmt(value):
        return f"{value:.2f}{unit}" if type(value) in (float, int) else str(value)
    fields = [f"live={fmt(info.get('pos'))}", f"target={fmt(info.get('target'))}"]
    if lock is not None:
        fields.append(f"lock={fmt(lock[k])}")
    if tol is not None:
        fields.append(f"tol={fmt(tol)}")
    fields.extend((f"state={info.get('state_name')}", f"moving={bool(info.get('moving'))}",
                   f"fault={info.get('fault', 0)}"))
    return "(" + ", ".join(fields) + ")"


def arm_feedback(arm, now, *, require_stamp=True, lock=None):
    """Check *all* hard faults before considering any transient axis motion."""
    axes = {}
    for i, k in enumerate("zxr"):
        info = (arm or {}).get(str(i)) or (arm or {}).get(i) or {}
        reason = ""
        stamp = info.get("rx_mono")
        try:
            if require_stamp or stamp is not None:
                age = now - number(stamp, "rx_mono")
                if not 0 <= age <= .60:
                    reason = f"反馈过期 age={age:.3f}s"
            pos = number(info.get("pos"), k)
        except (TypeError, ValueError, OverflowError) as exc:
            raise RuntimeError(f"{k.upper()} 轴反馈无效 {exc} {arm_detail(k, info, lock)}") from exc
        if not reason:
            if not info.get("homed"):
                reason = "未回零"
            elif info.get("state_name") not in ("READY", "MOVING"):
                reason = "状态异常"
            elif info.get("motor_ok") is False:
                reason = "motor_ok=False"
            else:
                reason = next((key for key in ("fault", "bus_faulted", "motion_blocked", "estop", "emergency_stop")
                               if info.get(key)), "")
        if reason:
            raise RuntimeError(f"{k.upper()} 轴{reason} {arm_detail(k, info, lock)}")
        axes[k] = (pos, info)
    return axes


def arm_positions(arm, now, *, require_stamp=True):
    axes = arm_feedback(arm, now, require_stamp=require_stamp)
    for k, (_, info) in axes.items():
        if info.get("moving") or info["state_name"] != "READY":
            raise RuntimeError(f"{k.upper()} 轴未停稳 {arm_detail(k, info)}")
    return {k: pos for k, (pos, _) in axes.items()}


def wheels_still(diag, limit_x10):
    """Check target RPM and measured tenths of RPM separately."""
    def four(key):
        raw = diag[key]
        items = raw.split(",") if isinstance(raw, str) else raw
        samples = [number(v, key) for v in items]
        if len(samples) != 4:
            raise ValueError(key)
        return samples

    try:
        if "wheel_rpm" in diag and any(four("wheel_rpm")):
            return False
        return max(map(abs, four("actual_rpm_x10"))) <= limit_x10
    except (KeyError, TypeError, ValueError, OverflowError):
        return False


def chassis_quiet(diag, age, speed):
    """Station entry only. Arm recoil is not a command to drive the base."""
    try:
        vx, vy, wz = speed
        return (0 <= age <= .60 and diag.get("emergency_stop") == "False"
                and int(diag["actual_valid_mask"]) == 15
                and 0 <= float(diag["status_age_s"]) < .25
                and wheels_still(diag, 30)
                and math.hypot(vx, vy) <= .04 and abs(wz) <= math.radians(8))
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
        return False


def try_bus():
    """Nonblocking process lease between the ROS mission and Web control.
    No device access. Linux closes the lease on process exit.
    """
    if os.name != "posix":
        return open(os.devnull, "rb")  # offline host tests
    import fcntl
    directory = DEFAULT_POSES_PATH.parent
    directory.mkdir(parents=True, exist_ok=True)
    # Linux directory locks are independent of atomic JSON replacement.
    # Use a read-only fd so different systemd users can take the same lease.
    from contextlib import ExitStack
    lease = ExitStack()
    fd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
    lease.callback(os.close, fd)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        lease.close()
        return None
    except OSError:
        lease.close()
        raise
    return lease
