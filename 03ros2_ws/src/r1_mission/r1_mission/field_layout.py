"""The mission owns the on-disk layout. All external dimensions use millimetres."""
from dataclasses import replace
from functools import lru_cache
import hashlib
import json
import math
import os
from pathlib import Path
import tempfile

from .drive_plan import Field, Pose
from .mission_definition import load_mission_definition


def asset(package, name):
    source = Path(__file__).resolve().parents[2] / package / name
    if source.is_file():
        return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory(package)) / name


@lru_cache(maxsize=1)
def template():
    return json.loads(asset("r1_navigation", "maps/competition_field.json").read_text("utf8"))


def default_layout():
    return dict(version=1, qr=dict(center_x_mm=1200, width_mm=300, thickness_mm=25),
                turntable=dict(center_x_mm=2470, center_y_mm=1200, diameter_mm=300),
                docks=dict(bottom_y_mm=370, raw_x_mm=2080, rough_x_mm=310, storage_y_mm=2090),
                obstacles=[])


def number(v, name, lo, hi):
    if type(v) not in (int, float) or not lo <= v <= hi:
        raise ValueError(f"{name} 应在 {lo}～{hi} mm 范围内")
    return float(v)


def validate_layout(data):
    d = default_layout()
    if not isinstance(data, dict) or set(data) != set(d) or data["version"] != 1:
        raise ValueError("需要完整的版本 1 场地配置")
    for key, bounds in (
        ("qr", [(600,1800), (300,300), (25,25)]),
        ("turntable", [(2400,2600), (650,1750), (100,500)]),
        ("docks", [(260,385), (2050,2210), (310,418), (1982,2090)]),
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
        if not isinstance(uid, str) or not uid.strip() or len(uid)>64 or uid in ids:
            raise ValueError("障碍物编号为空、过长或重复")
        ids.add(uid)
        shape = item.get("shape", "circle")
        label = item.get("label", uid)
        enabled = item.get("enabled", True)
        if (shape not in ("circle", "rect") or type(enabled) is not bool
                or not isinstance(label, str) or len(label)>80):
            raise ValueError(f"{uid} 形状、标签或开关无效")
        o = dict(id=uid, label=label, shape=shape, enabled=enabled)
        for k in ("x_mm", "y_mm"):
            o[k] = number(item.get(k), k, 0, 2400)
        for k in ("diameter_mm", "width_mm", "height_mm"):
            o[k] = number(item.get(k, 50), k, 1, 2400)
        if set(item)-set(o):
            raise ValueError(f"{uid} 存在未知障碍物字段")
        d["obstacles"].append(o)
    return d


def revision(data):
    return hashlib.sha256(json.dumps(validate_layout(data), sort_keys=True).encode()).hexdigest()


def config_path():
    return Path.home()/".config/r1_mission/field_layout.json"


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
        os.replace(name, p)
    finally:
        Path(name).unlink(missing_ok=True)


def locations(d):
    k = d["docks"]
    return dict(QR_SCAN=Pose(.001*d["qr"]["center_x_mm"], .001*k["bottom_y_mm"], 0.),
                RAW_PICK=Pose(.001*k["raw_x_mm"], .001*d["turntable"]["center_y_mm"], math.pi/2),
                ROUGH=Pose(.001*k["rough_x_mm"], 1.2, -math.pi/2),
                STORAGE=Pose(1.2, .001*k["storage_y_mm"], math.pi))


def bind_mission(base, layout):
    points = locations(layout)
    def update(cp):
        p = points.get(cp.stage.rsplit("_", 1)[0] if cp.stage[-1].isdigit() else cp.stage)
        return replace(cp, x=p.x, y=p.y, yaw_deg=math.degrees(p.yaw)) if p else cp
    return replace(base, checkpoints=tuple(map(update, base.checkpoints)))


def standard_mission():
    return load_mission_definition(asset("r1_mission", "config/mission.yaml"))


def shapes(d):
    qr = d["qr"]["center_x_mm"]
    yield "二维码板", (qr-150, 0, qr+150, 25), 0
    t = d["turntable"]
    x, y, r = t["center_x_mm"], t["center_y_mm"], t["diameter_mm"]/2
    yield "转盘", (x-r, y-r, x+r, y+r), r
    for o in d["obstacles"]:
        if not o["enabled"]:
            continue
        x,y = o["x_mm"],o["y_mm"]
        r = o["diameter_mm"]/2 if o["shape"]=="circle" else 0
        h,w = r or o["height_mm"]/2, r or o["width_mm"]/2
        yield o["id"], (x-w,y-h,x+w,y+h), r


def _fill(grid, rect, radius=0, capsule=None):
    # Grid rows increase in map +Y. Occupy cells with nonzero area overlap.
    l,b,r,t = rect
    for row in range(max(0,math.floor(b/5)+30), min(540,math.ceil(t/5)+30)):
        x0,x1 = l,r
        if radius:
            y = 5*(row-30)
            lo,hi = capsule or ((b+t)/2,)*2
            dy = max(0,lo-y-5,y-hi)
            if dy >= radius:
                continue
            reach = math.sqrt(radius**2-dy**2)
            x0,x1 = (l+r)/2-reach,(l+r)/2+reach
            if capsule:
                x0 -= 1e-6
                x1 += 1e-6
        first = max(0,math.floor(x0/5)+30)
        last = min(540,math.ceil(x1/5)+30)
        if first<last:
            grid[540*row+first:540*row+last] = b"\xfe"*(last-first)


MATERIAL = {"rough": (0,910,100,1490), "storage": (910,2300,1490,2400)}
PAPER = ((100,910,150,1490), (910,2250,1490,2300))


@lru_cache(maxsize=1)
def static_layers():
    geom = template()
    if (geom["size_mm"],geom["border_mm"],geom["resolution_mm"]) != (2400,150,5):
        raise ValueError("不支持的赛场栅格")
    grid = bytearray(b"\xfe"*(540**2))
    for y in range(30,510):
        grid[540*y+30:540*y+510] = bytes(480)
    stations = geom["stations"]
    for rect in [*geom["no_drive"], *MATERIAL.values()]:
        _fill(grid, rect)
    # Only the known static footprints may be removed from the incoming map.
    # Unknown cells and new lethal returns remain blocked.
    mask = bytearray(len(grid))
    for rect in PAPER:
        _fill(mask,rect)
    _fill(mask,stations["qr"]["blocked_rect"])
    t = stations["turntable"]
    x = t["min_center_x_mm"]
    lo,hi = t["center_y_range_mm"]
    rad = t["diameter_mm"]/2
    _fill(mask,(x-rad,lo-rad,x+rad,hi+rad),rad,(lo,hi))
    return bytes(grid),bytes(mask)


class LiveFieldCache:
    """One verified live grid per drive. Preview maps never populate this cache."""

    def __init__(self):
        self._entry = None

    def resolve(self, layout, extents, grid, origin, *, ops_mount_yaw_deg=0.):
        md = grid.metadata
        layout = validate_layout(layout)  # Build from the same private revision used for the key.
        # Compare every cell, including non-lethal costs. A private uint8 copy
        # avoids aliasing ROS arrays reused/mutated between successive requests.
        cells = bytes(grid.data)
        size = (md.size_x, md.size_y, md.resolution)
        extents = tuple(extents)
        if not all(map(math.isfinite, (*origin, md.resolution, *extents))):
            raise ValueError("动态场地栅格或底盘足迹存在非有限值")
        q = md.origin.orientation
        z = getattr(md.origin.position, "z", 0.)
        if not all(map(math.isfinite, (z, q.x, q.y, q.z, q.w))):
            raise ValueError("动态场地原点包含非有限值")
        loaded = getattr(md, "map_load_time", None)
        # Header/update timestamps describe polling, not geometry. Include
        # the map's load epoch as well as all spatial metadata and the layer.
        key = (revision(layout), extents, ops_mount_yaw_deg, grid.header.frame_id,
               getattr(md, "layer", ""), getattr(loaded, "sec", None),
               getattr(loaded, "nanosec", None), size, origin,
               z, q.x, q.y, q.z, q.w, cells)
        previous = self._entry
        if previous is not None and key == previous[0]:
            return previous[1]
        field = dynamic_field(layout, extents, incoming=(cells, *size, origin),
                              ops_mount_yaw_deg=ops_mount_yaw_deg)
        self._entry = (key, field)
        return field


def dynamic_field(layout, extents=(.145,.140), *, incoming=None, nominal=False, ops_mount_yaw_deg=0.):
    d = validate_layout(layout)
    fixed, mask = static_layers()
    grid = bytearray(fixed)
    if incoming is not None:
        data,w,h,res,origin = incoming
        if (w,h,len(data)) != (540,540,540**2) or abs(res-.005)>1e-7 or max(
                abs(origin.x+.15),abs(origin.y+.15),abs(origin.yaw))>1e-6:
            raise ValueError("动态场地要求标准 540×540、5 mm 栅格和原点 (-150,-150)")
        for j,v in enumerate(data):
            if v<0 or (not nominal and v==255) or (not mask[j] and v>=(65 if nominal else 254)):
                grid[j]=254
    for _,rect,r in shapes(d):
        _fill(grid,rect,r)
    field = Field(grid,540,540,.005,Pose(-.15,-.15,0),extents, ops_mount_yaw_deg=ops_mount_yaw_deg)
    field.layout = d
    field.grid = bytes(grid)
    return field
