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
FACTORY = {"z": (0.0, 155.0), "x": (0.0, 85.0), "r": (-180.0, 360.0)}
DEFAULTS = {"z": (0.0, 150.0), "x": (0.0, 77.4), "r": (-180.0, 360.0)}
_WRITE_LOCK = threading.RLock()


def json_record(path):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def read_doc(path):
    path = Path(path)
    if not path.exists():
        return {}
    raw = json_record(path)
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
    for pause in (0.01, 0.025, 0.05, None):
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
