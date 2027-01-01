"""Bidirectional optical return error at the taught three-ring view."""

from __future__ import annotations
import cmath
import math
from .actuators import ready
from .drive import sync
from .geometry import displacement
from .race_preflight import stationary
from .settings import Settings, boolean, bounded, checked
from .station_calibration import view_pose
from .workcell_config import merge, update_file


def optical_gap(scan, lens, axis, low, high):
    """low approaches the target from smaller commands, high from larger ones."""
    if axis not in ("x", "r") or len(low) != 3 or len(high) != 3:
        raise ValueError("双向测量需要每侧三个实体环")
    a, b = ([lens.point(complex(*p)) for p in row] for row in (low, high))
    if not all(math.isfinite(abs(q)) for q in a + b):
        raise ValueError("双向测量像素无效")
    ppm = scan["ppm"]
    if min(abs(a[2] - a[0]), abs(b[2] - b[0])) < 290.0 * ppm:
        raise ValueError("三环跨度异常")
    rotation = (b[2] - b[0]) / (a[2] - a[0])
    if abs(abs(rotation) - 1.0) > 0.0025:
        raise ValueError("视场尺度发生变化")
    angle = cmath.phase(rotation)
    if axis == "r":
        pivot = complex(scan["u_O"], scan["v_O"])
        error = (
            max(abs((q - pivot) - (p - pivot) * cmath.rect(1.0, angle)) for p, q in zip(a, b)) / ppm
        )
        gap = -scan["s_r"] * math.degrees(angle)
    else:
        if not scan.get("cam_on_x") or "x_shift_dir" not in scan:
            raise ValueError("未证实相机随 X 轴移动，不能光学测量 X 间隙")
        direction = complex(*scan["x_shift_dir"])
        translation = sum((q - p) / direction for p, q in zip(a, b)) / (3.0 * ppm)
        gap = translation.real
        error = max(abs((q - p) / ppm - gap * direction) for p, q in zip(a, b))
        if abs(math.degrees(angle)) > 0.06:
            raise ValueError("X 测量混入旋转，请检查夹具和底盘")
    if error > 0.22 or abs(gap) > 3.10:
        raise ValueError("双向光学残差或间隙超限，请检查机构")
    return float(gap), float(error)


def _candidate(cfg, patch):
    return Settings(cfg.paths, arm=merge(cfg.arm, patch), doc=cfg.doc, race=cfg.race)


def _measure(bench, scan, view, *, verify=False):
    from .calibration import at_ops

    cfg = bench.arm.cfg
    lens = bench.lens()
    anchor = at_ops(bench.ops(), cfg.mount)
    rows = {}
    for axis in ("r", "x"):
        readings = []
        for _ in range(1 if verify else 2):
            observations = []
            for side in (-1, 1):
                bench.arm.move({axis: view[axis] + side * 4.0}, axis=axis)
                bench.arm.move({axis: view[axis]}, axis=axis)
                position = bench.arm.pose()
                if any(abs(position[k] - view[k]) > 0.12 for k in "zxr"):
                    raise ValueError("未回到同一观测位")
                points = bench.rings(require=True)
                dx, dy, da = displacement(anchor, at_ops(bench.ops(), cfg.mount))
                if math.hypot(dx, dy) > 0.25 or abs(da) > 0.06 or bench.check()["grip_flags"] & 32:
                    raise ValueError("双向实测期间底盘或夹爪状态变化")
                observations.append(points)
            readings.append(optical_gap(scan, lens, axis, *observations))
        values = [a for a, _ in readings]
        if max(values) - min(values) > 0.12 or (not verify and min(values) < -0.10):
            raise ValueError("双向间隙重复性或方向异常")
        rows[axis] = dict(
            gap=sum(values) / len(values), repeat=values, residual_mm=max(e for _, e in readings)
        )
    return rows


def configure(bench, data, *, measure=False):
    cfg, link, arm = bench.cfg, bench.link, bench.arm
    s = bench.check()
    if not stationary(s) or any(s[k + "_stat"] & 32 for k in "zxr") or s["grip_flags"] & 32:
        raise ValueError("回程间隙配置要求空爪并停稳底盘和三轴")
    opt = boolean(data.get("unidirectional_approach", cfg.unidirectional_approach), "单向趋近")
    evidence = {}
    if measure:
        if not all(ready(s, k) for k in "zxr") or s["grip_flags"] & 63 != 11:
            raise ValueError("先回零并张开空爪")
        scan = bench._scan()
        if not scan.get("cam_on_x") or not scan.get("x_shift_dir"):
            raise ValueError("未证实相机随 X 轴移动，请先扫描三环或改用实测值")
        view = dict(view_pose(cfg, "rings"))
        # Most travel-safe teaching positions are at X=0. Move the test
        # centre inside the stroke, preserving all three measured marks.
        lo, hi = (cfg.limits["x"][k] for k in ("min_limit", "max_limit"))
        view["x"] = min(hi - 6.0, max(lo + 6.0, view["x"]))
        shift = (view["x"] - scan["view_pose"]["x"]) * scan["ppm"] * complex(*scan["x_shift_dir"])
        scan = dict(scan, u_O=scan["u_O"] + shift.real, v_O=scan["v_O"] + shift.imag)
        if view["z"] < cfg.r_safe_z or not cfg.r_safe_z <= s["z_cmm"] * 0.01:
            raise ValueError("请先抬升至旋转安全高度")
        for k in "xr":
            for side in (-1, 1):
                checked(k, view[k] + side * 4.0, cfg.limits)
    else:
        patch = {
            k: round(bounded(data[k], 0.0, 3.0, "回程间隙"), 2)
            for k in ("r_backlash_deg", "x_backlash_mm")
        }

    def install(values):
        updated = _candidate(cfg, values)
        diag = sync(link, updated, grip=False, cancel=arm.cancel)
        arm.cfg = updated
        arm.compensation.clear()
        return diag

    try:
        if measure:
            install(dict(r_backlash_deg=0.0, x_backlash_mm=0.0))
            arm.move(view)
            before = _measure(bench, scan, view)
            # V6.2 adds +c or -c on a reversal. The two endpoints are
            # separated by twice c. Re-measure rather than assuming centering.
            patch = dict(
                r_backlash_deg=round(max(0.0, before["r"]["gap"]) * 0.5, 2),
                x_backlash_mm=round(max(0.0, before["x"]["gap"]) * 0.5, 2),
            )
            for k, amount in zip("rx", (patch["r_backlash_deg"], patch["x_backlash_mm"])):
                for side in (-1, 1):
                    checked(k, view[k] + side * (4.0 + amount), cfg.limits)
        patch["unidirectional_approach"] = opt
        diag = install(patch)
        if measure:
            after = _measure(bench, scan, view, verify=True)
            for k in "rx":
                if abs(after[k]["gap"]) > max(0.12, 0.60 * abs(before[k]["gap"])):
                    raise ValueError("补偿复测未收敛，保留原配置")
            arm.move(view_pose(cfg, "rings"))
            evidence = dict(before=before, after=after, probe=view)
        arm.check()
        update_file(cfg.paths.arm, patch, expected=cfg.arm)
    except Exception as exc:
        # Never submit more motion or config writes after a cancellation.
        arm.cfg = cfg
        arm.compensation.clear()
        if arm.cancel.is_set():
            raise RuntimeError("实测已取消，须重新同步并体检") from exc
        try:
            sync(link, Settings(cfg.paths), grip=False, cancel=arm.cancel)
        except Exception as restore:
            raise RuntimeError(f"{exc}，恢复回读未确认，禁止发车 · {restore}") from exc
        raise
    return dict(
        **patch,
        **evidence,
        r_backlash_cdeg=diag["r_backlash_cdeg"],
        x_backlash_cmm=diag["x_backlash_cmm"],
        uptime_ms=diag["uptime_ms"],
    )
