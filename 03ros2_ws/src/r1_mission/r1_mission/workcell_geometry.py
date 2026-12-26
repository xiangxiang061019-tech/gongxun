"""Resolve all working heights before validation. No write on read."""
from math import dist
from pathlib import Path

from .workcell_config import bounded_defaults, checked, merge, number, read_doc
from .hand_eye import HandEye

Z_KEYS = ("turntable_grab_z", "ground_layer1_z", "ground_layer2_z", "tray_work_z")


def station_docs(path):
    root = Path(path).expanduser().parent.parent
    def load(name):
        # A portable competition bundle may keep the same three files together.
        local = Path(path).parent / Path(name).name
        return read_doc(root/name if Path(path).parent.name == "r1_arm" or not local.exists() else local)
    return {key: load(name) for key, name in (
        ("rings", "r1_vision/ring_station.json"),
        ("stacking", "r1_vision/ring_station_stack.json"),
        ("turntable", "r1_mission/station_align.json"))}


def work_heights(doc, limits):
    values = {}
    old = doc.get("below_grab") or {}
    tray = (doc.get("tray_turntable") or {}).get("load_pose") or {}
    if old.get("grab_z_saved", True):
        values[Z_KEYS[0]] = old.get("grab_z_mm")
    if tray.get("saved", True):
        values[Z_KEYS[3]] = tray.get("work_z")
    # Old ring Z values may be suggestions and disagree between rings.
    # Preserve them on disk without promoting guesses to a shared working Z.
    for key in Z_KEYS:
        if key in doc:
            values[key] = doc[key]
    values = {k: checked("z", v, limits) for k, v in values.items() if v is not None}
    if Z_KEYS[1] in values and Z_KEYS[2] in values:
        first, second = values[Z_KEYS[1]], values[Z_KEYS[2]]
        if first >= second or round(first*100) >= round(second*100):
            raise ValueError("二层 Z 必须高于一层 Z（指令分辨率 0.01 mm）")
    gate, top = limits["z"]["safe"], limits["z"]["max_limit"]
    high = max([gate, *values.values()])
    safe = min(top-5., high+25.)
    if safe <= high:
        safe = top-2.
    safe = round(safe, 2)
    if safe < gate or any(z >= safe or round(z*100) >= round(safe*100) for z in values.values()):
        raise ValueError("工作 Z 或旋转门槛太靠近软上限，无法安全抬升")
    return values, checked("z", safe, limits)


def work_z_patch(data, limits, key, value, *, taught=None):
    """One validated transaction. A typed Z4 must never invent tray X/R."""
    if key not in Z_KEYS:
        raise ValueError("工作高度名称无效")
    z = checked("z", value, limits)
    patch = {key: z}
    if key == Z_KEYS[0]:
        patch["below_grab"] = dict(grab_z_mm=z, grab_z_saved=True)
    if key == Z_KEYS[3]:
        prior = (data.get("tray_turntable") or {}).get("load_pose") or {}
        load = dict(work_z=z)
        if not (prior.get("saved") and "x" in prior and "r" in prior):
            if taught is None:
                load["saved"] = False
            else:
                load.update(x=checked("x", taught["x"], limits),
                            r=checked("r", taught["r"], limits), saved=True)
        patch["tray_turntable"] = dict(load_pose=load)
    _, safe = work_heights(merge(data, patch), limits)
    patch["auto_safe_z"] = safe
    # Keep the on-disk tray interlock consistent with its resolved value.
    patch.setdefault("tray_turntable", {}).setdefault("load_pose", {})["safe_z"] = safe
    return patch


def snapshot_z(doc):
    saved = (doc.get("turntable") or {}).get("calibrated_view_pose") or doc.get("calibrated_view_pose") or {}
    return saved.get("z")


def calibration_warnings(poses, docs):
    """Compare even a single encoder tick, without changing any calibration."""
    from .station_calibration import view_pose
    from .camera_ops_extrinsic import status
    camera = status(poses)
    warnings = {}
    if camera["error"]:
        warnings["camera_ops_extrinsic"] = camera["error"]
    for layer, label in (("rings", "一层三环"), ("stacking", "二层码垛"), ("turntable", "转盘")):
        if layer != "turntable" and camera["enabled"]:
            continue
        prior = snapshot_z(docs.get(layer) or {})
        if prior is not None:
            z = view_pose(poses, layer)["z"]
            if abs(z-number(prior, "标定 Z")) > 1e-6:
                warnings[layer] = f"{label}观测 Z 已变更，请重标对应工位基准和底盘映射"
    eye = poses.get("hand_eye") if isinstance(poses, dict) else getattr(poses, "hand_eye", None)
    if eye and eye.get("calib_view_z_mm") is not None:
        if abs(view_pose(poses, "rings")["z"]-number(eye["calib_view_z_mm"], "手眼 Z")) > 1e-6:
            warnings["hand_eye"] = "地面观测 Z 已变更，请重标手眼"
    return warnings


def resolved_doc(path, data, limits, docs=None, *, display_only=False):
    values, safe = work_heights(data, limits)
    docs = station_docs(path) if docs is None else docs
    defaults = bounded_defaults(limits)
    patch = dict(values, auto_safe_z=safe, height_model=dict(safe_z_mm=safe))
    for key, layer, coord in (("travel", None, "z"), ("place_view", "rings", "z"),
                              ("place_view", "stacking", "stack_z"), ("turntable_view", "turntable", "z")):
        saved = data.get(key) or {}
        view = patch.setdefault(key, merge(defaults[key], saved))
        v = saved.get(coord)
        if coord == "stack_z" and coord in saved and v in (None, ""):
            # Explicitly blank means follow the main Z, even over an old snapshot.
            view[coord] = None
            continue
        if v is None:
            v = snapshot_z(docs.get(layer) or {})
        if v is None and coord == "stack_z" and saved.get("z") is not None:
            v = view["z"]
        # A changed soft limit must leave the original value editable.
        # The unvalidated display document is never used for motion.
        v = safe if v is None else v
        view[coord] = number(v, "Z") if display_only else checked("z", v, limits)
        if not display_only and view[coord] < limits["z"]["safe"]:
            raise ValueError(f"{key}.{coord} 低于安全旋转高度 {limits['z']['safe']:g} mm")
    if Z_KEYS[0] in values:
        patch["below_grab"] = dict(grab_z_mm=values[Z_KEYS[0]], grab_z_saved=True)
    load = dict(safe_z=safe)
    if Z_KEYS[3] in values:
        load["work_z"] = values[Z_KEYS[3]]
    patch["tray_turntable"] = dict(load_pose=load)
    return merge(data, patch)


def model_for(poses):
    if not poses.hand_eye:
        raise ValueError("请先完成自动手眼标定")
    model = HandEye(**poses.hand_eye)
    if abs(model.calib_view_z_mm-poses.place_view.z) > 1e-6:
        raise ValueError("地面观测高度已改变，请重新标定手眼")
    reference = getattr(poses, "hand_eye_reference", None)
    if reference:
        view = reference.get("view_pose") if isinstance(reference, dict) else None
        if not isinstance(view, dict) or any(view.get(k) != getattr(poses.place_view, k) for k in "xrz"):
            raise ValueError("手眼观测位已改变，请重新扫描并解算")
    if reference and any(k in reference for k in ("turntable_model", "fine_binding", "three_ring_drop")):
        from .hand_eye import _binding
        from dataclasses import asdict
        raw = reference.get("turntable_model")
        report = reference.get("three_ring_drop")
        if (not isinstance(raw, dict) or not isinstance(report, dict)
                or reference.get("fine_binding") != _binding(poses.hand_eye_scan, asdict(model), raw)):
            raise ValueError("三环精校、转盘模型与扫描不匹配，请重新绑定")
    return model


def centres(doc):
    from .station_calibration import check_ring_geometry
    points = (doc.get("reference") or {}).get("ring_centers_px")
    if not points or doc.get("ring1_side", "left") != "left":
        raise ValueError("缺少左起 1/2/3 号环基准")
    pts = check_ring_geometry(points)
    if not pts[0][0] < pts[1][0] < pts[2][0]:
        raise ValueError("三环左右顺序异常")
    return pts


def ring_observation(poses, idx, stacked=False, pixels=(), *, ground_plane=False):
    from .station_calibration import check_ring_geometry
    if type(idx) is not int or idx not in (1, 2, 3):
        raise ValueError("环号无效")
    model = model_for(poses)
    from .camera_ops_extrinsic import active, ground_pixels, principal_point, OuterRings, outer_for_stack
    ext = active(poses)
    if ext:
        if not pixels:
            raise ValueError("看图直抓需要本次完整三环像素，禁止使用旧工位基准")
        if isinstance(pixels, OuterRings):
            if not stacked or not outer_for_stack(poses):
                raise ValueError("外圈观测位与二层不一致，禁止使用地面像素")
            pts = ground_pixels(ext, pixels, stacked=False, image_order=True)
            return model, pts[idx-1], poses.work_z.get(Z_KEYS[2]), "二层外圈三环实测"
        if ground_plane:
            # Labelled ground coordinates from the registration that updated OPS.
            # A stacked exposure has already been projected about (cx, cy).
            pts = tuple(pixels)
        else:
            if stacked:
                principal_point(ext, getattr(poses, "hand_eye_scan", None))
            pts = ground_pixels(ext, pixels, stacked=stacked, image_order=True,
                                scan=getattr(poses, "hand_eye_scan", None))
        source = "二层反投影" if stacked else "三环实测"
        return model, pts[idx-1], poses.work_z.get(Z_KEYS[2 if stacked else 1]), source
    if ground_plane:
        reference = ((poses.visual_docs.get("rings") or {}).get("reference") or {}).get("ring_centers_px")
        pts = check_ring_geometry(pixels, reference)
        return model, pts[idx-1], poses.work_z.get(Z_KEYS[2 if stacked else 1]), "补行程地面复拍"
    layer = "stacking" if stacked else "rings"
    ground = poses.visual_docs.get("rings") or {}
    doc = poses.visual_docs.get(layer) or {}
    if pixels and not stacked and not (ground.get("reference") or {}).get("ring_centers_px"):
        pts = check_ring_geometry(pixels)
    else:
        base = centres(ground)
        ref = centres(doc) if stacked else base
        pts = check_ring_geometry(pixels, ref) if pixels else ref
    if not pts[0][0] < pts[1][0] < pts[2][0]:
        raise ValueError("三环左右顺序异常")
    i = idx-1
    u, v = pts[i]
    if stacked:
        # Transfer a differential at the top plane, never its absolute UV.
        raw = doc.get("reference") or {}
        ppm = number(raw.get("ppm_stack", doc.get("ppm_stack", dist(ref[0], ref[2])/300.)), "ppm_stack")
        if ppm <= 0 or abs(dist(ref[0], ref[2])/ppm-300.) > 15.:
            raise ValueError("码垛比例与三环跨度不符")
        du, dv = (u-ref[i][0])/ppm, (v-ref[i][1])/ppm
        if dist((du, dv), (0., 0.)) > 10.:
            raise ValueError("码垛偏差过大，请重新对准")
        u, v = base[i][0]+du*model.ppm, base[i][1]+dv*model.ppm
    source = "视觉" if pixels else "工位基准"
    reference = getattr(poses, "hand_eye_reference", None)
    if not stacked and pixels and reference and list(pixels) == reference.get("ring_centers_px"):
        source = "扫描基准"
    return model, (u, v), poses.work_z.get(Z_KEYS[2 if stacked else 1]), source


def ring_solution(poses, idx, stacked=False, pixels=()):
    model, uv, z, source = ring_observation(poses, idx, stacked, pixels)
    from .speed_accuracy import trim_for
    dx, dr = trim_for(poses, idx)
    x, r = model.inverse(*uv)
    x, r = checked("x", x+dx, poses.limits), checked("r", r+dr, poses.limits)
    return dict(x=x, r=r, z=z, source=source)


def preview(poses, stacked=False, pixels=(), *, layout=None):
    from .ring_assist import preview_ring
    result = {}
    for idx in (1, 2, 3):
        try:
            result[str(idx)] = preview_ring(poses, idx, stacked, pixels, layout=layout)
        except (ValueError, KeyError, TypeError, OSError, OverflowError) as exc:
            result[str(idx)] = dict(error=str(exc))
    return result
