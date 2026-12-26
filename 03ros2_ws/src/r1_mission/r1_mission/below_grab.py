"""ROS-free turntable window, polar hand-eye solve and exposure-time dwell."""
from __future__ import annotations

from dataclasses import dataclass, fields, replace
import math

from .workcell_config import FACTORY, Z_ROTATE_SAFE_MIN_MM, checked, number


def _finite(*values):
    try:
        return all(not isinstance(x, bool) and math.isfinite(x) for x in values)
    except (TypeError, OverflowError):
        return False


def is_below_turntable_center(u, v, cx_tt, cy_tt, radius_px, *,
                               min_dv_px=20., half_width_px=420., max_radius_ratio=1.15):
    if not _finite(u, v, cx_tt, cy_tt, radius_px, min_dv_px, half_width_px, max_radius_ratio):
        return False
    du, dv = u - cx_tt, v - cy_tt
    if dv < min_dv_px or (half_width_px > 0 and abs(du) > half_width_px):
        return False
    if radius_px > 20. and max_radius_ratio > 0.:
        return math.hypot(du, dv) <= radius_px * max_radius_ratio
    return True


def solve_below_center_xr(u, v, *, obs_x_mm, obs_r_deg, target_u, target_v,
                          px_per_mm_u, px_per_mm_v, polar_l0_mm, sign_x, sign_r,
                          x_min_mm, x_max_mm, r_min_deg, r_max_deg):
    if not _finite(u, v, obs_x_mm, obs_r_deg, target_u, target_v, px_per_mm_u, px_per_mm_v,
                   polar_l0_mm, sign_x, sign_r, x_min_mm, x_max_mm, r_min_deg, r_max_deg):
        return 0., 0., False, "non_finite"
    if (min(px_per_mm_u, px_per_mm_v, polar_l0_mm) <= 0 or
            sign_x not in (-1, 1) or sign_r not in (-1, 1) or
            x_min_mm >= x_max_mm or r_min_deg >= r_max_deg):
        return 0., 0., False, "invalid_parameters"
    radial = polar_l0_mm + obs_x_mm + sign_x * ((v - target_v) / max(px_per_mm_v, 1e-6))
    tangent = sign_r * ((u - target_u) / max(px_per_mm_u, 1e-6))
    if not _finite(radial, tangent, math.hypot(radial, tangent)):
        return 0., 0., False, "non_finite"
    if radial <= 5.:
        return 0., round(obs_r_deg, 2), False, "target_behind_pivot"
    x = round(math.hypot(radial, tangent) - polar_l0_mm, 2)
    r = round(obs_r_deg + math.degrees(math.atan2(tangent, radial)), 2)
    if not x_min_mm <= x <= x_max_mm:
        return x, r, False, "x_out_of_range"
    if not r_min_deg <= r <= r_max_deg:
        return x, r, False, "r_out_of_range"
    return x, r, True, "ok"


@dataclass
class BelowGrabConfig:
    enabled: bool = True
    target_u: float = 960.
    target_v: float = 540.
    uv_saved: bool = False
    grab_z_mm: float = 50.
    grab_z_saved: bool = False
    px_per_mm_u: float = 2.85
    px_per_mm_v: float = 2.85
    polar_l0_mm: float = 160.
    sign_x: float = -1.
    sign_r: float = 1.
    min_dv_px: float = 20.
    half_width_px: float = 420.
    max_radius_ratio: float = 1.15
    still_px: float = 10.
    still_dwell_s: float = .18
    wait_timeout_s: float = 35.
    offset_x_mm: float = 0.
    offset_r_deg: float = 0.
    motion_confirm_px: float = 24.
    motion_speed_px_s: float = 45.
    stop_speed_px_s: float = 25.
    min_still_frames: int = 4

    def validate(self, limits):
        for f in fields(self):
            value = getattr(self, f.name)
            if isinstance(f.default, bool):
                if not isinstance(value, bool):
                    raise ValueError(f"{f.name} 必须为布尔值")
            elif f.name == "min_still_frames":
                if type(value) is not int or not 2 <= value <= 120:
                    raise ValueError("min_still_frames 须为 2 到 120 的整数")
            else:
                try:
                    setattr(self, f.name, number(value, f.name))
                except (TypeError, OverflowError) as exc:
                    raise ValueError(f"{f.name} 必须为有限数值") from exc
        checked("z", self.grab_z_mm, limits)
        if abs(self.offset_x_mm) > 15. or abs(self.offset_r_deg) > 5.:
            raise ValueError("转盘微调 X 限 ±15 mm，R 限 ±5°")
        if self.sign_x not in (-1., 1.) or self.sign_r not in (-1., 1.):
            raise ValueError("sign_x / sign_r 只能为 ±1")
        if min(self.px_per_mm_u, self.px_per_mm_v, self.polar_l0_mm) <= 0.:
            raise ValueError("像素比例与臂基长必须大于 0")
        if self.min_dv_px < 0 or min(self.half_width_px, self.max_radius_ratio) <= 0:
            raise ValueError("下方距离不得为负，半宽与半径比例必须大于 0")
        if not (0 <= self.still_px <= 1920 and 0 < self.still_dwell_s <= 120
                and 0 < self.wait_timeout_s <= 600):
            raise ValueError("静止容差须在 0 到 1920 px 内，停稳时间、超时须为正且分别不超过 120、600 s")
        if not (0 < self.motion_confirm_px <= 1920
                and 0 < self.stop_speed_px_s < self.motion_speed_px_s <= 10000):
            raise ValueError("运动位移须在 (0,1920] px 内，速度须满足 0 < 停稳 < 转动 ≤ 10000 px/s")
        return self

    @classmethod
    def from_document(cls, doc, limits):
        old = doc.get("chassis_arm_servo", {})
        raw = doc.get("below_grab", {})
        if not isinstance(raw, dict):
            raise ValueError("below_grab 必须为对象")
        # Tracking sign_x describes a different controller. Only below_sign_x
        # is the radial sign. Old defaults alone are never proof of teaching.
        names = dict(enabled="below_center_grab_mode", min_dv_px="below_min_dv_px",
                     half_width_px="below_half_width_px", max_radius_ratio="below_max_radius_ratio",
                     wait_timeout_s="below_wait_timeout_s", sign_x="below_sign_x")
        values = {}
        for f in fields(cls):
            key = names.get(f.name, f.name)
            if f.name in raw:
                values[f.name] = raw[f.name]
            elif isinstance(old, dict) and key in old:
                values[f.name] = old[key]
        if "grab_z_mm" not in values:
            z = limits["z"]
            values["grab_z_mm"] = min(z["max_limit"], max(z["min_limit"], cls.grab_z_mm))
        if doc.get("hand_eye"):
            from .hand_eye import HandEye
            model = HandEye(**doc["hand_eye"])
            values.update(polar_l0_mm=model.L0_mm, sign_x=-1., sign_r=float(model.s_r))
        cfg = cls(**values).validate(limits)
        if not all(k in values for k in ("target_u", "target_v")):
            cfg.uv_saved = False
        if not ("grab_z_mm" in raw or isinstance(old, dict) and "grab_z_mm" in old):
            cfg.grab_z_saved = False
        return cfg

    def solve(self, u, v, view, limits):
        x, r = limits["x"], limits["r"]
        return solve_below_center_xr(
            u, v, obs_x_mm=view.x, obs_r_deg=view.r, target_u=self.target_u, target_v=self.target_v,
            px_per_mm_u=self.px_per_mm_u, px_per_mm_v=self.px_per_mm_v, polar_l0_mm=self.polar_l0_mm,
            sign_x=self.sign_x, sign_r=self.sign_r, x_min_mm=x["min_limit"], x_max_mm=x["max_limit"],
            r_min_deg=r["min_limit"], r_max_deg=r["max_limit"])


def _limits(poses):
    # A standalone, injected station can use the executor's factory envelope.
    return poses.limits or {k: dict(min_limit=lo, max_limit=hi) for k, (lo, hi) in FACTORY.items()}


def _has_scan(poses):
    # An incomplete scan/binding must never silently route a real pick to taught UV.
    return bool(getattr(poses, "hand_eye_scan", None) or getattr(poses, "hand_eye_reference", None))


@dataclass(frozen=True)
class _TopPlane:
    center: complex
    pivot: complex
    radial: complex
    ppm: float
    distance: float
    jaw: complex
    length: float
    sign: int

    def meta(self):
        return dict(ppm_top=self.ppm, D_top_mm=self.distance, jaw_uv=(self.jaw.real, self.jaw.imag))


def _top_plane(poses, cfg, limits, *, view=None):
    from .hand_eye import scanned_model, unit
    model = scanned_model(poses)
    scan = poses.hand_eye_scan
    base = scan["view_pose"]
    if view is None:
        view = poses.turntable_view
    for k in "xrz":
        checked(k, getattr(view, k), limits)
    if "ground_layer1_z" not in poses.work_z:
        raise ValueError("请先记录一层工作 Z2")
    ground = checked("z", poses.work_z["ground_layer1_z"], limits)
    if "ground_layer2_z" in poses.work_z:
        height = checked("z", poses.work_z["ground_layer2_z"], limits) - ground
        if height <= 0.:
            raise ValueError("二层 Z3 必须高于一层 Z2")
    else:
        height = min(120., max(20., number(poses.height_model.material_height_mm, "物料高度")))
    distance = scan["H_cam_mm"] + (view.z - base["z"]) - (cfg.grab_z_mm - ground) - height
    if not 80. <= distance <= 900.:
        raise ValueError(f"镜头到物料顶面距离 D_top={distance:.2f} mm 超出 [80, 900] mm")
    ppm = scan["H_cam_mm"] * model.ppm / distance
    center = complex(scan["cx"], scan["cy"])
    pivot = (complex(model.u_O, model.v_O) - center) / model.ppm
    # The camera rotates with R. Its radial basis is fixed at the scan orientation.
    radial = unit(model.theta0_rad + model.s_r * math.radians(base["r"]))
    dx = view.x - base["x"]
    follows = scan.get("cam_on_x")
    if follows is not None and type(follows) is not bool:
        raise ValueError("扫描的 cam_on_x 随动标记无效")
    if follows is None and abs(dx) > .5:
        raise ValueError("X 行程未测随动方向，请将转盘观测位 X 设为与放置观测位一致或重新扫描三环")
    if follows is True and abs(dx) > 1e-6:
        # PX measures stationary scene motion, the opposite of camera travel.
        direction = complex(*scan["x_shift_dir"]) if "x_shift_dir" in scan else -radial
        pivot += dx * direction
    jaw = center + ppm * (pivot + (model.L0_mm + view.x) * radial)
    if not _finite(jaw.real, jaw.imag):
        raise ValueError("手眼投影数值无效")
    return _TopPlane(center, pivot, radial, ppm, distance, jaw, model.L0_mm, model.s_r)


@dataclass(frozen=True)
class BelowSolver:
    cfg: BelowGrabConfig
    view: object
    limits: dict
    plane: _TopPlane | None

    @property
    def mode(self):
        return "3d_hand_eye" if self.plane else "legacy_uv"

    def meta(self):
        if self.plane:
            return self.plane.meta()
        return dict(ppm_top=None, D_top_mm=None, jaw_uv=(self.cfg.target_u, self.cfg.target_v))

    def solve(self, u, v):
        p = self.plane
        if not p:
            return self.cfg.solve(u, v, self.view, self.limits)
        if not _finite(u, v):
            return 0., 0., False, "non_finite"
        d = (complex(u, v) - p.center) / p.ppm - p.pivot
        if abs(d) <= 5.:
            return 0., 0., False, "target_behind_pivot"
        x = abs(d) - p.length + self.cfg.offset_x_mm
        angle = math.atan2(d.imag, d.real) - math.atan2(p.radial.imag, p.radial.real)
        dr = 180. - (180. - p.sign * math.degrees(angle)) % 360.
        r = self.view.r + dr + self.cfg.offset_r_deg
        if not _finite(x, r):
            return 0., 0., False, "non_finite"
        # Remove only floating point roundoff at an exact endpoint. Check both
        # the continuous solution and the 0.01-unit wire command before motion.
        for k, value in (("x", x), ("r", r)):
            try:
                checked(k, round(value, 10), self.limits)
            except ValueError:
                return round(x, 2), round(r, 2), False, k + "_out_of_range"
        return round(x, 2), round(r, 2), True, "ok"


def prepare_below(poses, *, preview=False, dry_run=False, require_3d=False):
    """Resolve once per operation, including the authoritative working Z1."""
    limits = _limits(poses)
    cfg = replace(poses.below_grab)
    use_scan = require_3d or _has_scan(poses)
    z1 = getattr(poses, "work_z", {}).get("turntable_grab_z")
    if z1 is not None:
        cfg.grab_z_mm, cfg.grab_z_saved = z1, True
    cfg.validate(limits)
    if not preview and not cfg.enabled:
        raise ValueError("比赛已选用旧槽位模式")
    if not cfg.grab_z_saved and (use_scan or not (preview or dry_run)):
        raise ValueError("请先记录转盘抓料 Z1")
    if (cfg.grab_z_saved and cfg.grab_z_mm >
            max(limits["z"].get("safe", Z_ROTATE_SAFE_MIN_MM), poses.turntable_view.z)):
        raise ValueError("抓料 Z 高于观测安全高度")
    if not use_scan and not preview and not cfg.uv_saved:
        raise ValueError("转盘缺少夹爪 UV，请先完成 02 手眼标定")
    plane = _top_plane(poses, cfg, limits) if use_scan else None
    return BelowSolver(cfg, poses.turntable_view, limits, plane)


def turntable_3d_ready(poses):
    try:
        prepare_below(poses, preview=True, require_3d=True)
    except (ValueError, TypeError, KeyError, OverflowError):
        return False
    return True


def predicted_jaw_uv(poses):
    return prepare_below(poses, preview=True, require_3d=True).meta()["jaw_uv"]


def jaw_at_pose(poses, tx, tr, z):
    """Project the jaw in the camera that has just moved with the arm.

    The lens and the jaw share R. In camera coordinates their R rotations
    cancel. The X terms cancel only for an exactly radial, following camera.
    Recompute D_top as the actual transit Z can exceed the observation Z.
    """
    solver = prepare_below(poses)
    if solver.plane is None:
        # Legacy rigs teach a co-moving jaw pixel. Never use it for a scan.
        return solver.meta()["jaw_uv"]
    view = replace(solver.view, x=tx, r=tr, z=z)
    return _top_plane(poses, solver.cfg, solver.limits, view=view).meta()["jaw_uv"]


def solve_turntable_3d(poses, u, v):
    try:
        solver = prepare_below(poses, preview=True, require_3d=True)
    except (ValueError, TypeError, KeyError, OverflowError) as exc:
        return 0., 0., False, str(exc), dict(ppm_top=None, D_top_mm=None, jaw_uv=None)
    return (*solver.solve(u, v), solver.meta())


def reachable_lower_window(solver, frame):
    """Require a patch with margin, not just a single reachable boundary pixel."""
    if solver.plane is None or frame.partial or frame.radius <= 20. or len(frame.points) != 1:
        return False
    cx, cy = frame.points[0]
    cfg = solver.cfg
    for fraction in (.5, .65, .8):
        for u in (cx, cx-.15*frame.radius, cx+.15*frame.radius):
            v = cy + frame.radius*fraction
            if all(0 <= a < 1920 and 0 <= b < 1080 and is_below_turntable_center(
                    a, b, cx, cy, frame.radius, min_dv_px=cfg.min_dv_px,
                    half_width_px=cfg.half_width_px, max_radius_ratio=cfg.max_radius_ratio)
                    and solver.solve(a,b)[2]
                    for a,b in ((u-10,v),(u+10,v),(u,v-10),(u,v+10),(u,v))):
                return True
    return False


def fresh_materials(items, now, after=-math.inf):
    """Only use valid centroids from the most recent exposure."""
    live = [m for m in items or () if _finite(m.get("captured"))
            and after < m["captured"] <= now and now - m["captured"] < .6]
    latest = max((m["captured"] for m in live), default=None)
    return [m for m in live if m["captured"] == latest
            and _finite(m.get("center_x"), m.get("center_y")) and m.get("color_id") in range(1, 7)]


def preview_below(poses, circle, items, color, now, after=-math.inf):
    """One decision for UI preview and both motion paths. No dwell inferred here."""
    try:
        solver = prepare_below(poses, preview=True)
    except (ValueError, TypeError, KeyError, OverflowError) as exc:
        return dict(ok=False, status=str(exc), reason=str(exc), mode="invalid",
                    ppm_top=None, d_top_mm=None, jaw_uv=None)
    return _preview(solver, circle, items, color, now, after)


def _preview(solver, circle, items, color, now, after):
    cfg = solver.cfg
    meta = solver.meta()
    info = dict(mode=solver.mode, ppm_top=meta["ppm_top"], d_top_mm=meta["D_top_mm"], jaw_uv=meta["jaw_uv"])
    hits = [m for m in fresh_materials(items, now, after) if m["color_id"] == color]
    if not hits:
        return dict(info, ok=False, status="等待所选颜色的新鲜帧")
    if not circle or len(circle) != 3 or not _finite(*circle) or circle[2] <= 20.:
        return dict(info, ok=False, status="缺少有效的转盘外圆基准")
    options = []
    for m in hits:
        u, v = m["center_x"], m["center_y"]
        inside = is_below_turntable_center(
            u, v, *circle, min_dv_px=cfg.min_dv_px,
            half_width_px=cfg.half_width_px, max_radius_ratio=cfg.max_radius_ratio)
        x, r, ok, reason = solver.solve(u, v)
        status = "未在下方窗口" if not inside else ("可抓" if ok else "超限位或解算无效")
        options.append(dict(info, u=u, v=v, x_mm=x, r_deg=r, ok=inside and ok, inside=inside,
                            captured=m["captured"], status=status, reason=reason))
    return min(options, key=lambda p: (not p["ok"], not p["inside"],
                                       math.dist((p["u"], p["v"]), info["jaw_uv"])))


WAIT_MOTION = "等待转盘转动进入新鲜停稳窗口"


class MaterialFrame(list):
    """List-compatible exposure, including a stamped frame with zero detections."""
    def __init__(self, materials, captured, stamp_ns=None, *, previous=None):
        super().__init__(materials)
        self.captured = captured
        self.stamp_ns = stamp_ns
        # Exactly one raw predecessor, independently of polling cadence.
        self.previous = previous


def valid_material_report(msg):
    """A camera error or an incomplete report is not evidence of occlusion."""
    return (not getattr(msg, "error", "") and getattr(msg, "count", len(msg.materials)) == len(msg.materials)
            and getattr(msg, "detected", bool(msg.materials)) == bool(msg.materials))


def _exposure(items, now):
    """Keep a genuine negative detection distinct from a missing camera frame."""
    rows = list(items or ())
    captured = getattr(items, "captured", None)
    if captured is None:
        captured = max((m["captured"] for m in rows if isinstance(m, dict)
                        and _finite(m.get("captured")) and m["captured"] <= now), default=None)
    if not _finite(captured) or not 0 <= now-captured < .6:
        return None
    if isinstance(items, MaterialFrame) and any(not isinstance(m, dict) or m.get("captured") != captured
                                                 for m in rows):
        return None
    rows = [m for m in rows if isinstance(m, dict) and m.get("captured") == captured]
    stamp = getattr(items, "stamp_ns", None)
    if stamp is None and rows:
        stamp = rows[0].get("stamp_ns")
    if stamp is not None and (type(stamp) is not int or stamp <= 0):
        return None
    if any(not _finite(m.get("center_x"), m.get("center_y"))
           or type(m.get("color_id")) is not int or not 1 <= m["color_id"] <= 6
           or m.get("stamp_ns", stamp) != stamp for m in rows):
        return None
    return MaterialFrame(rows, captured, stamp, previous=getattr(items, "previous", None))


@dataclass
class _Track:
    color: int
    origin: complex
    point: complex
    fast_step: complex = 0j
    path: float = 0.
    speed_confirmed: bool = False
    speed_origin: complex | None = None
    quiet_s: float = 0.
    quiet_steps: int = 0

    def advance(self, uv, dt, cfg):
        step = uv-self.point
        distance = abs(step)
        fast = distance > cfg.motion_speed_px_s*dt + 1e-9
        continued = fast and (step * self.fast_step.conjugate()).real > 0
        # Short speed-only tracks remain provisional through the dwell.
        # Reject backtracking within the static Hough noise cloud.
        origin = self.origin if self.speed_origin is None else self.speed_origin
        path = self.path + distance
        # An absolute 10 px allowance alone would also accept orthogonal
        # Hough steps of 2 px each. A short physical turn follows a smooth
        # arc. Require 90% net progress until the displacement gate latches.
        coherent = path-abs(uv-origin) <= min(cfg.still_px, .10*path) + 1e-9
        speed = (continued or self.speed_confirmed) and coherent
        quiet = distance <= min(cfg.still_px, cfg.stop_speed_px_s*dt+1e-9)
        elapsed = self.quiet_s+dt if quiet else 0.
        steps = self.quiet_steps+1 if quiet else 0
        if not speed and elapsed+1e-9 >= cfg.still_dwell_s and steps+1 >= cfg.min_still_frames:
            # Don't let a long old pause poison a subsequent two-frame start.
            # The cumulative displacement anchor is *never* rebased.
            origin, path = uv, 0.
        return _Track(self.color, self.origin, uv, step if fast else 0j, path, speed,
                      origin, elapsed, steps)


class _DiskMotion:
    """One-to-one, same-colour nearest neighbours across consecutive exposures."""
    def __init__(self, cfg, circle, color):
        self.cfg, self.color = cfg, color
        self.center = complex(*circle[:2])
        self.radius = circle[2] * cfg.max_radius_ratio
        self.tracks = []
        self.outside = 0
        self.latched = None

    def update(self, frame, dt, inside):
        if self.latched:
            return self.latched
        entered = inside and self.outside >= 2
        self.outside = 0 if inside else self.outside + 1
        points = []
        for row in frame:
            uv = complex(row["center_x"], row["center_y"])
            if abs(uv-self.center) <= self.radius:
                points.append((row["color_id"], uv))
        # A detection cannot confirm two tracks. Disappearing colours lose
        # their anchors instead of "moving" across an unobserved interval.
        pairs = sorted((abs(uv-t.point), i, j)
                       for i, t in enumerate(self.tracks)
                       for j, (c, uv) in enumerate(points) if c == t.color)
        used, matched, moving, definite = set(), {}, set(), set()
        for _, i, j in pairs:
            if i in used or j in matched:
                continue
            used.add(i)
            t, (c, uv) = self.tracks[i], points[j]
            matched[j] = t.advance(uv, dt, self.cfg)
            if abs(uv-t.origin) > self.cfg.motion_confirm_px:
                definite.add(c)
            if matched[j].speed_confirmed:
                # Once the fast track spans two disjoint still windows its
                # evidence survives occlusion or departure from the disk.
                origin = matched[j].speed_origin
                if abs(uv-origin) >= 2*self.cfg.still_px:
                    definite.add(c)
                else:
                    moving.add(c)
        self.tracks = [matched.get(j) or _Track(c, uv, uv) for j, (c, uv) in enumerate(points)]
        if entered:
            self.latched = "entered_window"
        elif definite:
            self.latched = "target_moved" if self.color in definite else "disk_moved"
        if self.latched:
            return self.latched
        if self.color in moving:
            return "target_moved"
        if moving:
            return "disk_moved"
        return None


def _last_camera_step(solver, circle, color, frame, uv, anchor, clock):
    """Also veto a jump between the last two camera exposures on fast streams."""
    if frame.previous is None:
        return True
    prior = _exposure(frame.previous, clock)
    if prior is None or not anchor[1] <= prior.captured < frame.captured:
        return False
    if (frame.stamp_ns is not None and
            (prior.stamp_ns is None or prior.stamp_ns >= frame.stamp_ns)):
        return False
    q = _preview(solver, circle, prior, color, clock, -math.inf)
    if not q["ok"]:
        return False
    before = complex(q["u"], q["v"])
    return (max(abs(before-anchor[0]), abs(uv-before)) <= solver.cfg.still_px
            and abs(uv-before) <= solver.cfg.stop_speed_px_s*(frame.captured-prior.captured) + 1e-9)


def wait_below(poses, circle, color, read, check_stop, now, sleep, label, *,
               require_motion_first: bool = False, min_timeout_s=0., status=None, phase=None):
    """A return proof is single-use. Always remeasure the target after arrival."""
    solver = prepare_below(poses)
    cfg = solver.cfg
    if not circle or len(circle) != 3 or not _finite(*circle) or circle[2] <= 20.:
        raise ValueError("缺少有效的转盘外圆基准")
    if (type(require_motion_first) is not bool or not _finite(min_timeout_s)
            or not 0 <= min_timeout_s <= 600):
        raise ValueError("转停选项或最短等待时间无效")
    started = newest = now()
    deadline = started + max(cfg.wait_timeout_s, min_timeout_s)
    motion_reason = None if require_motion_first else "not_required"
    last = WAIT_MOTION if require_motion_first else "等待物料"
    if status:
        status(last)
    disk = _DiskMotion(cfg, circle, color)
    stamp = anchor = previous = None
    warm = phase.take(poses, circle, color, started) if require_motion_first and phase else None
    if warm is not None:
        stamp = warm[2]
    frames = 0
    # Space the requested independent observations across the dwell. Read
    # the latest image, never interpolate or multiply votes from one image.
    sample_period = max(.010, min(.080, cfg.still_dwell_s/(cfg.min_still_frames-1)))
    while deadline - now() > 1e-9:
        check_stop()
        items = read()
        clock = now()
        frame = _exposure(items, clock)
        if (frame is not None and frame.captured > newest
                and (stamp is None or (frame.stamp_ns is not None and frame.stamp_ns > stamp))):
            dt = frame.captured - newest
            newest, stamp = frame.captured, frame.stamp_ns
            if dt >= .6:
                warm = None
                anchor = previous = None
                disk = _DiskMotion(cfg, circle, color)
                if require_motion_first:
                    motion_reason = None
                    if status:
                        status(WAIT_MOTION)
            p = _preview(solver, circle, frame, color, clock, started)
            if require_motion_first:
                old_reason = motion_reason
                motion_reason = disk.update(frame, dt, p.get("inside", False))
                if warm is not None:
                    uv_now = complex(p["u"],p["v"]) if p["ok"] else None
                    first = motion_reason is None and old_reason is None
                    if (motion_reason or clock > warm[1] or not p["ok"] or dt > phase.GAP
                            or first and frame.captured-phase.last > phase.GAP
                            or sum(r["color_id"]==color for r in frame) != 1):
                        warm = None
                    elif abs(uv_now-warm[0]) <= cfg.still_px:
                        motion_reason = "fresh_return"
                    elif first and phase.join(frame, uv_now):
                        warm = (uv_now, warm[1], stamp)
                        motion_reason = "fresh_return"
                    else:
                        warm = None
                if motion_reason != old_reason:
                    anchor = previous = None
                    if status:
                        status(f"已确认转动 motion_reason={motion_reason}，等待{label}色停稳"
                               if motion_reason else WAIT_MOTION)
            if not motion_reason:
                last = WAIT_MOTION
            elif not p["ok"]:
                anchor = previous = None
                last = p["status"] + (" " + p["reason"] if p.get("inside") else "")
            else:
                uv = complex(p["u"], p["v"])
                if (anchor is None or abs(uv-anchor[0]) > cfg.still_px
                        or abs(uv-previous) > cfg.still_px
                        or abs(uv-previous) > cfg.stop_speed_px_s * dt + 1e-9):
                    anchor = uv, newest
                    frames = 0
                previous = uv
                frames += 1
                dwell = newest - anchor[1]
                last = f"等待停稳 {dwell:.2f}/{cfg.still_dwell_s:g} 秒，{frames}/{cfg.min_still_frames} 帧"
                if frames >= cfg.min_still_frames and dwell + 1e-9 >= cfg.still_dwell_s:
                    if _last_camera_step(solver, circle, color, frame, uv, anchor, clock):
                        check_stop()
                        end = now()
                        if (end < deadline and 0 <= end-newest < .6
                                and (warm is None or end <= warm[1])):
                            return dict(p, motion_reason=motion_reason, wait_s=end-started,
                                        dwell_s=dwell, frames=frames, stamp_ns=stamp)
                    else:
                        anchor, frames = (uv, newest), 1
                        last = "相机末帧不稳，重新计时"
        due = min(deadline, clock + (sample_period if anchor is not None else .025))
        while (remaining := due-now()) > 1e-9:
            check_stop()
            sleep(min(.020, remaining))
    raise RuntimeError(f"等待{label}色物料超时，最后状态：{last}")


class TurntableMovedAbort(RuntimeError):
    """Recoverable cancellation. Nothing has descended or closed on a part."""


class DescentCheck:
    """One attempt, one hit. Never treat a missing camera as jaw occlusion."""
    def __init__(self, arm, hit, color, read, check_stop, now, sleep, release):
        self.arm, self.hit, self.color = arm, hit, color
        self.read, self.check_stop, self.now = read, check_stop, now
        self.sleep, self.release = sleep, release
        self.before = None
        self.verdict = None

    def _nearest(self, frame, expected):
        return min((math.dist(expected, (m["center_x"], m["center_y"]))
                    for m in frame if m["color_id"] == self.color), default=None)

    def before_move(self):
        """Called after the arm lease and again if opening the gripper took time."""
        self.check_stop()
        items = self.read()
        self.check_stop()
        now = self.now()
        frame = _exposure(items, now)
        last = self.before.captured if self.before is not None else self.hit["captured"]
        stamp = self.before.stamp_ns if self.before is not None else self.hit.get("stamp_ns")
        if (frame is None or frame.captured < last or now-frame.captured >= .35
                or (stamp is not None and (frame.stamp_ns is None or frame.stamp_ns < stamp))):
            raise TurntableMovedAbort("before_xr 画面过期或倒退")
        error = self._nearest(frame, (self.hit["u"], self.hit["v"]))
        if error is None:
            raise TurntableMovedAbort("before_xr 目标消失")
        if error > 20.:
            raise TurntableMovedAbort(f"before_xr offset={error:.2f}px limit=20px")
        self.before = frame

    def __call__(self, tx, tr):
        xr_done = self.now()
        if self.before is None or self.verdict is not None:
            raise RuntimeError("落爪复检顺序无效")
        # Consume the first fresh exposure. Never wait out a visible failure.
        while True:
            self.check_stop()
            items = self.read()
            self.check_stop()
            clock = self.now()
            frame = _exposure(items, clock)
            if (frame is not None and frame.captured >= xr_done-.15
                    and 0 <= clock-frame.captured < .35
                    and frame.captured > self.before.captured
                    and (self.before.stamp_ns is None or
                         (frame.stamp_ns is not None and frame.stamp_ns > self.before.stamp_ns))):
                break
            remaining = xr_done+.35-clock
            if remaining <= 1e-9:
                raise TurntableMovedAbort("after_xr 缺少新鲜曝光，禁止下 Z")
            self.sleep(min(.01, remaining))

        # A stamped negative at the jaw is valid. Empty unstamped lists,
        # malformed coordinates and stale images have already failed above.
        if any(m["color_id"] == self.color for m in frame):
            expected = jaw_at_pose(self.arm.poses, tx, tr, self.arm._position()["z"])
            error = self._nearest(frame, expected)
            if error > 85.:
                raise TurntableMovedAbort(f"after_xr expected_uv={expected} offset={error:.2f}px limit=85px")
            self.verdict = f"visible offset={error:.2f}px"
        else:
            self.verdict = "occluded"
        self.check_stop()
        self.release()
        self.check_stop()
        if not 0 <= self.now()-frame.captured < .80:
            raise RuntimeError("切回 idle 后物料画面过期，已取消下 Z")
