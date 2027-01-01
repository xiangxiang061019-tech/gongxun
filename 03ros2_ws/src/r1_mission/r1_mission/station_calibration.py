import math


FIXED = ("ROUGH_1", "STORAGE_1", "ROUGH_2", "STORAGE_2")


RECALIBRATE = "观测位已修改，请一键重跑自动微动标定"


class CalibrationError(ValueError):
    """A profile may still be sampled but must never be used to move."""


def finite(value):
    if isinstance(value, bool):
        raise CalibrationError("标定含无效数值")
    result = float(value)
    if not math.isfinite(result):
        raise CalibrationError("标定含非有限数值")
    return result


def view_pose(poses, layer):
    key = {
        "turntable": "turntable_view",
        "rings": "place_view",
        "stacking": "place_view",
        "qr": "qr_view",
        "travel": "travel",
    }[layer]
    p = poses[key] if isinstance(poses, dict) else getattr(poses, key)
    pose = p if isinstance(p, dict) else vars(p)
    result = {k: finite(pose[k]) for k in "zxr"}
    if layer == "stacking" and pose.get("stack_z") is not None:
        result["z"] = finite(pose["stack_z"])
    return result


def check_view(saved, current):
    if not isinstance(saved, dict) or not all(k in saved for k in "zxr"):
        raise CalibrationError("缺少观测位快照，请先设为工位基准并自动微动标定")
    dz, dx, dr = [finite(current[k]) - finite(saved[k]) for k in "zxr"]
    dr = (dr + 180.0) % 360.0 - 180.0
    if abs(dz) > 3.0 or abs(dx) > 5.0 or abs(dr) > 15.0:
        raise CalibrationError(f"{RECALIBRATE} (ΔZ {dz:+.2f} mm, ΔX {dx:+.2f} mm, ΔR {dr:+.2f}°)")
    if abs(dr) > 0.005:
        # The optical centre need not lie on the R shaft. A pure 2D rotation
        # cannot compensate a change of origin without camera extrinsics.
        raise CalibrationError(f"相机随 R 转动 {dr:+.2f}°，光心偏置未知。{RECALIBRATE}")


def dot(rows, vec):
    return tuple(sum(a * b for a, b in zip(row, vec)) for row in rows)
