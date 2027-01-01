"""The mission owns the on-disk layout. All external dimensions use millimetres."""

from functools import lru_cache
import hashlib
import json
import os
from pathlib import Path
import tempfile
from .workcell_config import replace_json


def asset(name):
    source = Path(__file__).resolve().parents[1] / name
    if source.is_file():
        return source
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory("r1_mission")) / name


@lru_cache(maxsize=1)
def template():
    return json.loads(asset("config/competition_field.json").read_text("utf8"))


def default_layout():
    return dict(
        version=1,
        qr=dict(center_x_mm=1200, width_mm=300, thickness_mm=25),
        turntable=dict(center_x_mm=2470, center_y_mm=1200, diameter_mm=300),
        docks=dict(bottom_y_mm=370, raw_x_mm=2080, rough_x_mm=310, storage_y_mm=2090),
        obstacles=[],
    )


def number(v, name, lo, hi):
    if type(v) not in (int, float) or not lo <= v <= hi:
        raise ValueError(f"{name} 应在 {lo}～{hi} mm 范围内")
    return float(v)


def validate_layout(data):
    d = default_layout()
    if not isinstance(data, dict) or set(data) != set(d) or data["version"] != 1:
        raise ValueError("需要完整的版本 1 场地配置")
    for key, bounds in (
        ("qr", [(600, 1800), (300, 300), (25, 25)]),
        ("turntable", [(2400, 2600), (650, 1750), (100, 500)]),
        ("docks", [(260, 385), (2050, 2210), (310, 418), (1982, 2090)]),
    ):
        src = data[key]
        if not isinstance(src, dict) or set(src) != set(d[key]):
            raise ValueError(f"{key} 配置字段不完整")
        for k, (lo, hi) in zip(d[key], bounds):
            d[key][k] = number(src[k], k, lo, hi)
    ids = set()
    if not isinstance(data["obstacles"], list):
        raise ValueError("障碍物必须为列表")
    for item in data["obstacles"]:
        if not isinstance(item, dict):
            raise ValueError("障碍物格式错误")
        uid = item.get("id")
        if not isinstance(uid, str) or not uid.strip() or len(uid) > 64 or uid in ids:
            raise ValueError("障碍物编号为空、过长或重复")
        ids.add(uid)
        shape = item.get("shape", "circle")
        label = item.get("label", uid)
        enabled = item.get("enabled", True)
        if (
            shape not in ("circle", "rect")
            or type(enabled) is not bool
            or not isinstance(label, str)
            or len(label) > 80
        ):
            raise ValueError(f"{uid} 形状、标签或开关无效")
        o = dict(id=uid, label=label, shape=shape, enabled=enabled)
        for k in ("x_mm", "y_mm"):
            o[k] = number(item.get(k), k, 0, 2400)
        for k in ("diameter_mm", "width_mm", "height_mm"):
            o[k] = number(item.get(k, 50), k, 1, 2400)
        if set(item) - set(o):
            raise ValueError(f"{uid} 存在未知障碍物字段")
        d["obstacles"].append(o)
    return d


def revision(data):
    return hashlib.sha256(json.dumps(validate_layout(data), sort_keys=True).encode()).hexdigest()


def config_path():
    return (
        Path(os.environ.get("R1_CONFIG_HOME") or Path.home() / ".config")
        / "r1_mission/field_layout.json"
    )


def load_layout(path=None):
    try:
        return validate_layout(json.loads((path or config_path()).read_text("utf8")))
    except FileNotFoundError:
        return validate_layout(default_layout())


def save_layout(data, path=None):
    data = validate_layout(data)
    p = path or config_path()
    p.parent.mkdir(parents=True, exist_ok=True)
    fd, name = tempfile.mkstemp(dir=p.parent, prefix=".layout-")
    try:
        with os.fdopen(fd, "w", encoding="utf8") as f:
            json.dump(data, f, ensure_ascii=False, indent=2, allow_nan=False)
            f.flush()
            os.fsync(f.fileno())
        replace_json(name, p)
    finally:
        Path(name).unlink(missing_ok=True)


def shapes(d):
    qr = d["qr"]["center_x_mm"]
    yield "二维码板", (qr - 150, 0, qr + 150, 25), 0
    t = d["turntable"]
    x, y, r = t["center_x_mm"], t["center_y_mm"], t["diameter_mm"] / 2
    yield "转盘", (x - r, y - r, x + r, y + r), r
    for o in d["obstacles"]:
        if not o["enabled"]:
            continue
        x, y = o["x_mm"], o["y_mm"]
        r = o["diameter_mm"] / 2 if o["shape"] == "circle" else 0
        h, w = r or o["height_mm"] / 2, r or o["width_mm"] / 2
        yield o["id"], (x - w, y - h, x + w, y + h), r
