"""Small validated workcell controls shared by competition and the offline UI."""
from .workcell_config import number

FLAGS = dict(lift_overlap=True, fast_gripper=True, arm_fast_profile=False,
             ring_comfort=True, ring_one_way=True, ring_shift_reobserve=True, turntable_phase_tracking=True,
             quick_raw_lock=True, fast_departure=True, compact_ring_z=True)
# RK MOVE_ABS uses tenths of mm/s (or deg/s) and whole mm/s² (deg/s²).
R512 = dict(z=(5400, 1250), x=(3200, 480), r=(4200, 800))


def bounded(v, name, lo, hi):
    if type(v) not in (float, int):
        raise ValueError(f"{name} 必须为数值")
    v = number(v, name)
    if not lo <= v <= hi:
        raise ValueError(f"{name} 应在 {lo:g} 至 {hi:g} 之间")
    return v


def trims(raw):
    if not isinstance(raw, dict) or set(raw) - {"1", "2", "3"}:
        raise ValueError("落点微调仅允许 1、2、3 号环")
    result = {}
    for key in ("1", "2", "3"):
        row = raw.get(key, {})
        if not isinstance(row, dict) or set(row) - {"dx_mm", "dr_deg"}:
            raise ValueError("请按伸长 dx_mm、角度 dr_deg 保存落点微调")
        result[key] = dict(dx_mm=bounded(row.get("dx_mm", 0.), "伸长微调 mm", -15., 15.),
                           dr_deg=bounded(row.get("dr_deg", 0.), "角度微调 °", -5., 5.))
    return result


def controls(doc):
    flags = {k: doc.get(k, default) for k, default in FLAGS.items()}
    if any(type(v) is not bool for v in flags.values()):
        raise ValueError("速度和精度开关必须为布尔值")
    return dict(flags, ring_trim=trims(doc.get("ring_trim", {})),
                fresh_window_s=bounded(doc.get("fresh_window_s", 1.), "新鲜停顿窗口 s", .1, 1.),
                material_centroid_mm=bounded(doc.get("material_centroid_mm", 28.), "物料有效质心高度 mm", 1., 60.))


def control_patch(base, values):
    if not isinstance(values, dict) or not values or set(values)-set(controls({})):
        raise ValueError("请选择速度、质心高度或环位微调参数")
    selected = dict(values)
    if "ring_trim" in selected:
        rows = selected["ring_trim"]
        if not isinstance(rows, dict) or set(rows)-{"1","2","3"}:
            raise ValueError("环位微调格式无效")
        merged = trims(base.get("ring_trim", {}))
        for key, patch in rows.items():
            if not isinstance(patch, dict):
                raise ValueError("请输入环位微调数值")
            merged[key].update(patch)
        selected["ring_trim"] = merged
    valid = controls({**base, **selected})
    return {k:valid[k] for k in selected}


def trim_for(poses, idx):
    row = trims(getattr(poses, "ring_trim", {}))[str(idx)]
    return row["dx_mm"], row["dr_deg"]
