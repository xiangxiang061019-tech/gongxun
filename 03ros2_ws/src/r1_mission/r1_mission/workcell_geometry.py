"""Resolved work heights and ground pixel observations."""

from .workcell_config import checked, merge
from .hand_eye import HandEye

Z_KEYS = ("turntable_grab_z", "ground_layer1_z", "ground_layer2_z", "tray_work_z")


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
        if first >= second or round(first * 100) >= round(second * 100):
            raise ValueError("二层 Z 必须高于一层 Z（指令分辨率 0.01 mm）")
    gate, top = limits["z"]["safe"], limits["z"]["max_limit"]
    # Travel clearance is distinct from the controller's rotation interlock.
    safe = max(gate, max(values.values(), default=0.0) + 10.0)
    if round(safe * 100) > round(top * 100):
        raise ValueError("工作高度上方需保留 10 mm 垂直行程")
    return values, checked("z", round(safe, 2), limits)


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
                load.update(
                    x=checked("x", taught["x"], limits), r=checked("r", taught["r"], limits), saved=True
                )
        patch["tray_turntable"] = dict(load_pose=load)
    _, safe = work_heights(merge(data, patch), limits)
    patch["auto_safe_z"] = safe
    # Keep the on-disk tray interlock consistent with its resolved value.
    patch.setdefault("tray_turntable", {}).setdefault("load_pose", {})["safe_z"] = safe
    return patch


def model_for(poses):
    if not poses.hand_eye:
        raise ValueError("请先完成自动手眼标定")
    model = HandEye(**poses.hand_eye)
    if abs(model.calib_view_z_mm - poses.place_view.z) > 1e-6:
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
        if (
            not isinstance(raw, dict)
            or not isinstance(report, dict)
            or reference.get("fine_binding") != _binding(poses.hand_eye_scan, asdict(model), raw)
        ):
            raise ValueError("三环精校、转盘模型与扫描不匹配，请重新绑定")
    return model


def ring_observation(poses, idx, stacked=False, pixels=(), *, ground_plane=False):
    if type(idx) is not int or idx not in (1, 2, 3):
        raise ValueError("环号无效")
    model = model_for(poses)
    from .camera_ops_extrinsic import (
        active,
        ground_pixels,
        principal_point,
        OuterRings,
        outer_for_stack,
        stack_view_delta,
    )

    ext = active(poses)
    if ext:
        if model.optics != ext.optics:
            raise ValueError("手眼与相机-OPS 内参不一致，请重标")
        if not pixels:
            raise ValueError("看图直抓需要本次完整三环像素，禁止使用旧工位基准")
        if isinstance(pixels, OuterRings):
            if not stacked or not outer_for_stack(poses):
                raise ValueError("外圈观测位与二层不一致，禁止使用地面像素")
            pts = ground_pixels(ext, pixels, stacked=False, image_order=True)
            return model, pts[idx - 1], poses.work_z.get(Z_KEYS[2]), "二层外圈三环实测"
        if ground_plane:
            # Labelled ground coordinates from the registration that updated OPS.
            # A stacked exposure has already been projected about (cx, cy).
            pts = tuple(pixels)
        else:
            if stacked:
                principal_point(ext, getattr(poses, "hand_eye_scan", None))
            pts = ground_pixels(
                ext,
                pixels,
                stacked=stacked,
                image_order=True,
                scan=getattr(poses, "hand_eye_scan", None),
                view_delta=stack_view_delta(poses) if stacked else 0.0,
            )
        source = "二层反投影" if stacked else "三环实测"
        return model, pts[idx - 1], poses.work_z.get(Z_KEYS[2 if stacked else 1]), source
    raise ValueError("需要完整手眼扫描与相机外参")
