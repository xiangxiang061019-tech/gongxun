#!/usr/bin/env python3
"""One-click calibration for ~/.config/r1_vision/ring_station.json and ~/.config/r1_mission/station_align.json.

Fixes the inverted affine sign/scale bug in legacy tools (outputs exact mm/px A = S^{-1})
and optionally solves the full 3x3 chassis_image_to_motion matrix via safe manual nudges
with /odom (--mode ops) or manual displacement entry (--mode manual).
"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
from statistics import median
import sys
import tempfile
import time
from typing import Sequence
import urllib.error
import urllib.request

from .drive_plan import Pose, wrap
from .workcell_config import replace_json
from .visual_align import (
    DEFAULT_ALIGN_CONFIG_PATH,
    RingAlignController,
    load_align_config,
    save_align_config,
)

DEFAULT_RING_STATION_PATH = Path("~/.config/r1_vision/ring_station.json").expanduser()


def wrap_deg(angle: float) -> float:
    """Wrap angle in degrees to (-180, 180]."""
    wrapped = (float(angle) + 180.0) % 360.0 - 180.0
    return 180.0 if wrapped == -180.0 else wrapped


def _sort_centers_by_x(centers_px: Sequence[Sequence[float]]) -> list[tuple[float, float]]:
    if len(centers_px) != 3:
        raise ValueError(f"expected exactly 3 ring centers, got {len(centers_px)}")
    pts = [(float(p[0]), float(p[1])) for p in centers_px]
    # Preserve left-to-right ordering except at a nearly vertical baseline.
    xs, ys = zip(*pts)
    vertical = max(xs)-min(xs) < .05 * (max(ys)-min(ys))
    pts.sort(key=lambda pt: pt[1 if vertical else 0])
    return pts


def compute_ring_affine(
    centers_px: Sequence[Sequence[float]], spacing_mm: float = 150.0
) -> tuple[list[list[float]], float]:
    """Compute exact mm/px affine A = S^{-1} from 3 ring centers ordered left->right.

    Given station +X pointing left->right (2*spacing_mm span) and station +Y pointing
    image-up (90 deg CCW from +X in right-handed station frame, i.e. (ex[1], -ex[0]) in image coords),
    S = [[ex[0], ey[0]], [ex[1], ey[1]]] maps station mm -> image px.
    Returns A = S^{-1} mapping image pixel deltas -> station mm, plus px_per_mm scale.
    """
    if spacing_mm <= 0.0:
        raise ValueError(f"spacing_mm must be > 0, got {spacing_mm}")
    c_left, _, c_right = _sort_centers_by_x(centers_px)
    dx = c_right[0] - c_left[0]
    dy = c_right[1] - c_left[1]
    span_px = math.hypot(dx, dy)
    if span_px < 20.0:
        raise ValueError(f"ring span too small ({span_px:.2f}px < 20px)")

    ex0 = dx / (2.0 * float(spacing_mm))
    ex1 = dy / (2.0 * float(spacing_mm))
    ey0 = ex1
    ey1 = -ex0
    norm2 = ex0 * ex0 + ex1 * ex1
    inv = 1.0 / norm2
    affine = [
        [ex0 * inv, ex1 * inv],
        [ey0 * inv, ey1 * inv],
    ]
    px_per_mm = span_px / (2.0 * float(spacing_mm))
    return affine, px_per_mm


def ring_vision_error(
    centers_px: Sequence[Sequence[float]],
    yaw_deg: float,
    ref_centers_px: Sequence[Sequence[float]],
    ref_yaw_deg: float,
    affine_2x2: Sequence[Sequence[float]],
) -> tuple[float, float, float]:
    """Compute (error_x_mm, error_y_mm, angle_error_deg) matching ring_detect.py."""
    cur = _sort_centers_by_x(centers_px)
    ref = _sort_centers_by_x(ref_centers_px)
    du = cur[1][0] - ref[1][0]
    dv = cur[1][1] - ref[1][1]
    ex_mm = float(affine_2x2[0][0]) * du + float(affine_2x2[0][1]) * dv
    ey_mm = float(affine_2x2[1][0]) * du + float(affine_2x2[1][1]) * dv
    eyaw_deg = wrap_deg(float(yaw_deg) - float(ref_yaw_deg))
    return ex_mm, ey_mm, eyaw_deg


def body_displacement_mm_deg(ref_pose: Pose, cur_pose: Pose) -> tuple[float, float, float]:
    """Project (cur_pose - ref_pose) into ref_pose base_link (+X forward, +Y left, mm, deg)."""
    dx_w = float(cur_pose.x) - float(ref_pose.x)
    dy_w = float(cur_pose.y) - float(ref_pose.y)
    c = math.cos(float(ref_pose.yaw))
    s = math.sin(float(ref_pose.yaw))
    dx_body_mm = (c * dx_w + s * dy_w) * 1000.0
    dy_body_mm = (-s * dx_w + c * dy_w) * 1000.0
    dyaw_deg = math.degrees(wrap(float(cur_pose.yaw) - float(ref_pose.yaw)))
    return dx_body_mm, dy_body_mm, dyaw_deg


def _det3(m: Sequence[Sequence[float]]) -> float:
    return (
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    )


def _invert_3x3(m: Sequence[Sequence[float]]) -> list[list[float]]:
    aug = [
        [float(m[r][0]), float(m[r][1]), float(m[r][2]), 1.0 if r == 0 else 0.0, 1.0 if r == 1 else 0.0, 1.0 if r == 2 else 0.0]
        for r in range(3)
    ]
    for col in range(3):
        piv = max(range(col, 3), key=lambda r: abs(aug[r][col]))
        if abs(aug[piv][col]) < 1e-10:
            raise ValueError("singular 3x3 matrix (calibration motions are linearly dependent)")
        if piv != col:
            aug[col], aug[piv] = aug[piv], aug[col]
        scale = aug[col][col]
        for j in range(6):
            aug[col][j] /= scale
        for r in range(3):
            if r != col and aug[r][col] != 0.0:
                factor = aug[r][col]
                for j in range(6):
                    aug[r][j] -= factor * aug[col][j]
    return [row[3:] for row in aug]


def _mat3_mul(a: Sequence[Sequence[float]], b: Sequence[Sequence[float]]) -> list[list[float]]:
    return [
        [sum(float(a[i][k]) * float(b[k][j]) for k in range(3)) for j in range(3)]
        for i in range(3)
    ]


def _frobenius_norm3(m: Sequence[Sequence[float]]) -> float:
    return math.sqrt(sum(float(m[i][j]) ** 2 for i in range(3) for j in range(3)))


def solve_chassis_image_to_motion(
    ref_centers_px: Sequence[Sequence[float]],
    ref_yaw_deg: float,
    affine_2x2: Sequence[Sequence[float]],
    offset_samples: Sequence[
        tuple[Sequence[Sequence[float]], float, tuple[float, float, float]]
    ],
    *,
    max_cond: float = 80.0,
) -> tuple[list[list[float]], dict]:
    """Solve M (3x3) mapping [error_x_mm, error_y_mm, angle_error_deg] -> [-dx_body, -dy_body, -dyaw_body]."""
    if len(offset_samples) < 3:
        raise ValueError(f"need at least 3 linearly independent offset samples, got {len(offset_samples)}")

    e_cols: list[tuple[float, float, float]] = []
    u_cols: list[tuple[float, float, float]] = []
    for centers_k, yaw_k, disp in offset_samples:
        ex, ey, eyaw = ring_vision_error(centers_k, yaw_k, ref_centers_px, ref_yaw_deg, affine_2x2)
        e_cols.append((ex, ey, eyaw))
        u_cols.append((-float(disp[0]), -float(disp[1]), -float(disp[2])))

    # Normalize each feature row so mm (~20) and deg (~5) share comparable numerical conditioning.
    # For N == 3, this solves M @ E = U directly via normal equations on the scaled basis.
    gram = [[0.0, 0.0, 0.0] for _ in range(3)]
    u_et = [[0.0, 0.0, 0.0] for _ in range(3)]
    for e_k, u_k in zip(e_cols, u_cols):
        for i in range(3):
            for j in range(3):
                gram[i][j] += e_k[i] * e_k[j]
                u_et[i][j] += u_k[i] * e_k[j]

    det_g = _det3(gram)
    if abs(det_g) < 1e-6:
        raise ValueError(f"degenerate calibration motions (det={det_g:.3e}); nudge X, Y, and Yaw separately")

    gram_inv = _invert_3x3(gram)
    # Use Frobenius condition bound sqrt(||G||_F * ||G^{-1}||_F) for normalized conditioning check.
    col_scales = [
        max(math.sqrt(sum(e_k[c] * e_k[c] for e_k in e_cols)), 1e-6)
        for c in range(3)
    ]
    gram_scaled = [
        [gram[i][j] / (col_scales[i] * col_scales[j]) for j in range(3)]
        for i in range(3)
    ]
    gram_scaled_inv = _invert_3x3(gram_scaled)
    cond_est = _frobenius_norm3(gram_scaled) * _frobenius_norm3(gram_scaled_inv) / 3.0
    if not math.isfinite(cond_est) or cond_est > float(max_cond):
        raise ValueError(
            f"ill-conditioned calibration motions (cond={cond_est:.1f} > {max_cond}); make nudges more orthogonal"
        )

    m_3x3 = _mat3_mul(u_et, gram_inv)

    sq_xy = 0.0
    sq_yaw = 0.0
    for e_k, u_k in zip(e_cols, u_cols):
        pred = [
            sum(m_3x3[r][c] * e_k[c] for c in range(3))
            for r in range(3)
        ]
        sq_xy += (pred[0] - u_k[0]) ** 2 + (pred[1] - u_k[1]) ** 2
        sq_yaw += (pred[2] - u_k[2]) ** 2
    n = float(len(e_cols))
    metrics = {
        "sample_count": len(e_cols),
        "rms_xy_mm": round(math.sqrt(sq_xy / n), 4),
        "rms_yaw_deg": round(math.sqrt(sq_yaw / n), 4),
        "det": round(det_g, 4),
        "cond_est": round(cond_est, 2),
    }
    return [[round(float(v), 6) for v in row] for row in m_3x3], metrics


def build_ring_station_doc(
    centers_px: Sequence[Sequence[float]],
    yaw_deg: float,
    *,
    spacing_mm: float = 150.0,
    outer_diameter_mm: float = 95.0,
    chassis_image_to_motion: Sequence[Sequence[float]] | None = None,
) -> dict:
    """Build format_version=1 JSON compatible with r1_vision/ring_detect.py:load_ring_cfg."""
    sorted_centers = _sort_centers_by_x(centers_px)
    affine, px_per_mm = compute_ring_affine(sorted_centers, spacing_mm=spacing_mm)
    return {
        "format_version": 1,
        "profile_name": "r1_main_camera",
        "geometry": {
            "center_spacing_mm": float(spacing_mm),
            "outer_diameter_mm": float(outer_diameter_mm),
            "ring1_side": "left",
        },
        "detection": {
            "canny_low": 60,
            "canny_high": 160,
            "min_contour_points": 40,
            "min_minor_axis_px": 25.0,
            "max_major_axis_px": 320.0,
            "min_ellipse_aspect": 0.25,
            "center_cluster_radius_px": 22.0,
            "diameter_band_gap_px": 5.0,
            "min_cluster_support": 5,
            "min_diameter_bands": 4,
            "min_station_span_ratio": 0.14,
            "max_collinearity_error_ratio": 0.07,
            "roi_margin_px": 100,
            "roi_fallback_after_failures": 2,
            "ref_width": 1280.0,
        },
        "reference": {
            "station_yaw_deg": round(float(yaw_deg), 4),
            "ring_centers_px": [[round(c[0], 3), round(c[1], 3)] for c in sorted_centers],
            "image_to_station_affine": [[round(v, 6) for v in row] for row in affine],
            "px_per_mm": round(px_per_mm, 5),
            "minimum_confidence": 0.90,
            "stable_frame_count": 3,
            "maximum_center_jitter_px": 1.5,
            "maximum_affine_residual": 0.35,
            "perspective_ratio_range": [0.85, 1.15],
        },
        "acceptance": {
            "maximum_position_error_mm": 1.5,
            "maximum_angle_error_deg": 0.6,
        },
        "correction_calibration": {
            "chassis_image_to_motion": (
                [[round(float(v), 6) for v in row] for row in chassis_image_to_motion]
                if chassis_image_to_motion is not None
                else None
            ),
        },
        "saved_at_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
    }


def atomic_write_json(doc: dict, path: str | Path) -> Path:
    resolved = Path(os.path.expanduser(str(path)))
    resolved.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=f".{resolved.stem}_", dir=str(resolved.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            json.dump(doc, fh, ensure_ascii=False, indent=2)
            fh.write("\n")
            fh.flush()
            os.fsync(fh.fileno())
        replace_json(tmp_name, resolved)
    finally:
        if os.path.exists(tmp_name):
            os.unlink(tmp_name)
    return resolved


def save_station_align_matrix(
    matrix_3x3: Sequence[Sequence[float]],
    path: str | Path = DEFAULT_ALIGN_CONFIG_PATH,
) -> Path:
    resolved = Path(os.path.expanduser(str(path)))
    # Manual ring solve must not rewrite, trust or depend on the unrelated
    # turntable mapping (which may itself be awaiting calibration).
    from .visual_align import check_matrix
    doc = json.loads(resolved.read_text(encoding="utf8")) if resolved.exists() else {}
    doc.setdefault("rings", {})["chassis_image_to_motion"] = check_matrix(matrix_3x3, 3)
    return atomic_write_json(doc, resolved)


def _http_json(url: str, *, method: str = "GET", timeout_s: float = 3.0) -> dict:
    data = b"" if method.upper() == "POST" else None
    req = urllib.request.Request(url, data=data, method=method.upper())
    with urllib.request.urlopen(req, timeout=timeout_s) as resp:
        return json.loads(resp.read().decode("utf-8"))


def sample_rings_from_api(
    base_url: str = "http://127.0.0.1:8091",
    samples: int = 5,
    timeout_s: float = 8.0,
) -> dict:
    """Trigger single-frame detection via /api/v3/rings/run and gather median centers + yaw."""
    root = base_url.rstrip("/")
    target_n = max(1, int(samples))
    deadline = time.monotonic() + max(1.0, float(timeout_s))
    collected: list[dict] = []
    last_detail = ""
    while len(collected) < target_n and time.monotonic() < deadline:
        run_env = _http_json(f"{root}/api/v3/rings/run", method="GET", timeout_s=3.0)
        if not run_env.get("ok"):
            last_detail = str((run_env.get("error") or {}).get("message") or run_env)
            time.sleep(0.08)
            continue
        state_env = _http_json(f"{root}/api/v3/rings/state", method="GET", timeout_s=3.0)
        data = state_env.get("data") or {}
        rings = data.get("rings") or []
        if data.get("detected") and len(rings) == 3:
            pts = sorted((float(r["cx"]), float(r["cy"])) for r in rings)
            collected.append({
                "centers": pts,
                "yaw_deg": float(data.get("yaw_deg") or 0.0),
                "confidence": float(data.get("confidence") or 0.0),
                "error_x_mm": float(data.get("error_x_mm") or 0.0),
                "error_y_mm": float(data.get("error_y_mm") or 0.0),
                "angle_error_deg": float(data.get("angle_error_deg") or 0.0),
                "calibrated": bool(data.get("calibrated")),
            })
        else:
            last_detail = str(data.get("detail") or "rings not detected")
        time.sleep(0.05)

    if len(collected) < target_n:
        raise RuntimeError(
            f"only captured {len(collected)}/{target_n} valid 3-ring frames from {root}: {last_detail}"
        )

    med_centers = [
        (
            float(median(item["centers"][i][0] for item in collected)),
            float(median(item["centers"][i][1] for item in collected)),
        )
        for i in range(3)
    ]
    jitter = max(
        math.hypot(item["centers"][i][0] - med_centers[i][0], item["centers"][i][1] - med_centers[i][1])
        for item in collected
        for i in range(3)
    )
    return {
        "centers_px": med_centers,
        "yaw_deg": float(median(item["yaw_deg"] for item in collected)),
        "confidence": float(median(item["confidence"] for item in collected)),
        "jitter_px": jitter,
        "calibrated": bool(collected[-1]["calibrated"]),
    }


def reload_vision_rings(base_url: str = "http://127.0.0.1:8091") -> tuple[bool, str]:
    root = base_url.rstrip("/")
    try:
        env = _http_json(f"{root}/api/v3/rings/reload", method="POST", timeout_s=3.0)
    except urllib.error.HTTPError as exc:
        body = exc.read().decode("utf-8", "ignore")
        return False, f"HTTP {exc.code}: {body or exc.reason}"
    except Exception as exc:
        return False, str(exc)
    if not env.get("ok"):
        return False, str((env.get("error") or {}).get("message") or env)
    data = env.get("data") or {}
    return True, f"calibrated={data.get('calibrated')} yaw={data.get('reference_yaw_deg')}"


def read_odom_once(timeout_s: float = 3.0) -> Pose:
    """Lazy-import rclpy to sample a single fresh /odom pose."""
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node

    own_init = not rclpy.ok()
    if own_init:
        rclpy.init(args=None)
    result: list[Pose] = []

    class _OdomProbe(Node):
        def __init__(self) -> None:
            super().__init__("ring_calib_odom_probe")
            self.create_subscription(Odometry, "/odom", self._on_odom, 10)

        def _on_odom(self, msg: Odometry) -> None:
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            yaw_rad = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            if not result:
                result.append(Pose(float(p.x), float(p.y), yaw_rad))

    node = _OdomProbe()
    try:
        deadline = time.monotonic() + max(0.5, float(timeout_s))
        while not result and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if not result:
            raise RuntimeError("timed out waiting for /odom message")
        return result[0]
    finally:
        node.destroy_node()
        if own_init and rclpy.ok():
            rclpy.shutdown()


def _prompt(msg: str) -> str:
    sys.stdout.write(msg)
    sys.stdout.flush()
    return sys.stdin.readline().strip()


def _run_quick(args) -> int:
    snap = sample_rings_from_api(args.vision_url, samples=args.samples)
    doc = build_ring_station_doc(
        snap["centers_px"], snap["yaw_deg"], spacing_mm=args.spacing_mm
    )
    out = atomic_write_json(doc, args.ring_out)
    print(
        f"[quick] saved {out}\n"
        f"  centers={doc['reference']['ring_centers_px']}\n"
        f"  yaw={doc['reference']['station_yaw_deg']:.3f}deg px/mm={doc['reference']['px_per_mm']:.4f} "
        f"jitter={snap['jitter_px']:.2f}px affine={doc['reference']['image_to_station_affine']}"
    )
    ok, reload_msg = reload_vision_rings(args.vision_url)
    print(f"[quick] reload r1-vision: ok={ok} ({reload_msg})")
    if not ok:
        print("[quick] NOTE: run 'sudo systemctl restart r1-vision' so the running node loads the new calibration.")
        return 0
    verify = sample_rings_from_api(args.vision_url, samples=3)
    ex, ey, eyaw = ring_vision_error(
        verify["centers_px"],
        verify["yaw_deg"],
        doc["reference"]["ring_centers_px"],
        doc["reference"]["station_yaw_deg"],
        doc["reference"]["image_to_station_affine"],
    )
    print(f"[quick] verify at rest: err=({ex:+.2f}, {ey:+.2f})mm yaw_err={eyaw:+.3f}deg")
    return 0


def _run_full(args, *, use_odom: bool) -> int:
    mode = "ops" if use_odom else "manual"
    _prompt(f"[{mode}] Put robot cleanly aligned in front of the 3 rings (Ref pose), then press Enter...")
    ref_vis = sample_rings_from_api(args.vision_url, samples=args.samples)
    ref_odom = read_odom_once() if use_odom else None
    affine, px_per_mm = compute_ring_affine(ref_vis["centers_px"], spacing_mm=args.spacing_mm)
    print(
        f"[{mode}] Ref captured: yaw={ref_vis['yaw_deg']:.3f}deg px/mm={px_per_mm:.4f} "
        f"jitter={ref_vis['jitter_px']:.2f}px"
    )

    prompts = [
        ("Step 1/3 (+X forward ~30mm)", (30.0, 0.0, 0.0)),
        ("Step 2/3 (+Y left ~30mm)", (0.0, 30.0, 0.0)),
        ("Step 3/3 (+Yaw CCW ~8deg)", (0.0, 0.0, 8.0)),
    ]
    offset_samples = []
    for label, default_disp in prompts:
        if use_odom:
            _prompt(f"[{mode}] Hand-push {label} (keep all 3 rings visible), hold still & press Enter...")
            cur_vis = sample_rings_from_api(args.vision_url, samples=args.samples)
            cur_odom = read_odom_once()
            disp = body_displacement_mm_deg(ref_odom, cur_odom)
        else:
            raw = _prompt(
                f"[{mode}] Hand-push {label} and enter 'dx_mm dy_mm dyaw_deg' "
                f"[default {default_disp[0]} {default_disp[1]} {default_disp[2]}]: "
            )
            if not raw:
                disp = default_disp
            else:
                parts = raw.replace(",", " ").split()
                if len(parts) != 3:
                    raise ValueError(f"expected 3 numbers (dx_mm dy_mm dyaw_deg), got {raw!r}")
                disp = (float(parts[0]), float(parts[1]), float(parts[2]))
            cur_vis = sample_rings_from_api(args.vision_url, samples=args.samples)

        ex, ey, eyaw = ring_vision_error(
            cur_vis["centers_px"], cur_vis["yaw_deg"],
            ref_vis["centers_px"], ref_vis["yaw_deg"], affine,
        )
        print(
            f"  body_disp=({disp[0]:+.1f}mm, {disp[1]:+.1f}mm, {disp[2]:+.2f}deg) "
            f"<-> vision_err=({ex:+.2f}mm, {ey:+.2f}mm, {eyaw:+.2f}deg)"
        )
        offset_samples.append((cur_vis["centers_px"], cur_vis["yaw_deg"], disp))

    m_3x3, metrics = solve_chassis_image_to_motion(
        ref_vis["centers_px"], ref_vis["yaw_deg"], affine, offset_samples
    )
    doc = build_ring_station_doc(
        ref_vis["centers_px"],
        ref_vis["yaw_deg"],
        spacing_mm=args.spacing_mm,
        chassis_image_to_motion=m_3x3,
    )
    ring_path = atomic_write_json(doc, args.ring_out)
    align_path = save_station_align_matrix(m_3x3, args.align_out)
    print(
        f"[{mode}] Solved M={m_3x3}\n"
        f"  fit={metrics}\n"
        f"  saved ring_station -> {ring_path}\n"
        f"  saved station_align -> {align_path}"
    )
    ok, reload_msg = reload_vision_rings(args.vision_url)
    print(f"[{mode}] reload r1-vision: ok={ok} ({reload_msg})")
    if not ok:
        print(f"[{mode}] NOTE: run 'sudo systemctl restart r1-vision' to activate the new ring_station.json.")
    return 0


def _run_verify(args) -> int:
    ring_path = Path(os.path.expanduser(str(args.ring_out)))
    if not ring_path.is_file():
        raise FileNotFoundError(f"missing {ring_path}; run --mode quick/ops/manual first")
    ring_doc = json.loads(ring_path.read_text(encoding="utf-8"))
    ref = ring_doc["reference"]
    align_cfg = load_align_config(args.align_out)
    ctrl = RingAlignController(align_cfg.rings)
    print(
        f"[verify] Watching {args.vision_url} using {ring_path} + {args.align_out}. "
        "Hand-nudge chassis to check velocity signs (Ctrl+C to stop)."
    )
    try:
        while True:
            snap = sample_rings_from_api(args.vision_url, samples=1, timeout_s=2.0)
            ex, ey, eyaw = ring_vision_error(
                snap["centers_px"],
                snap["yaw_deg"],
                ref["ring_centers_px"],
                ref["station_yaw_deg"],
                ref["image_to_station_affine"],
            )
            now = time.monotonic()
            obs = {
                "detected": True,
                "stable": True,
                "calibrated": True,
                "error_x_mm": ex,
                "error_y_mm": ey,
                "angle_error_deg": eyaw,
                "position_error_mm": math.hypot(ex, ey),
                "stamp_mono": now,
            }
            res = ctrl.step(obs, now)
            print(
                f"err=({ex:+6.2f}, {ey:+6.2f})mm yaw={eyaw:+5.2f}deg -> "
                f"cmd=(vx={res.vx_mps:+.3f}, vy={res.vy_mps:+.3f}, wz={res.wz_rps:+.3f}) "
                f"aligned={res.aligned} [{res.detail}]"
            )
            time.sleep(0.25)
    except KeyboardInterrupt:
        print("\n[verify] stopped.")
        return 0


def main(argv: Sequence[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="One-click ring station & chassis direction calibration")
    ap.add_argument("--mode", choices=("quick", "ops", "manual", "verify"), default="quick")
    ap.add_argument("--vision-url", default="http://127.0.0.1:8091")
    ap.add_argument("--spacing-mm", type=float, default=150.0)
    ap.add_argument("--ring-out", default=str(DEFAULT_RING_STATION_PATH))
    ap.add_argument("--align-out", default=str(DEFAULT_ALIGN_CONFIG_PATH))
    ap.add_argument("--samples", type=int, default=5)
    args = ap.parse_args(argv)

    if args.mode == "quick":
        return _run_quick(args)
    if args.mode == "ops":
        return _run_full(args, use_odom=True)
    if args.mode == "manual":
        return _run_full(args, use_odom=False)
    return _run_verify(args)


if __name__ == "__main__":
    sys.exit(main())
