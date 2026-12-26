"""ROS-free chassis visual precision alignment controllers for stations."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
import json
import math
from pathlib import Path

from .look_and_move import LookAndMoveAligner

DEFAULT_ALIGN_CONFIG_PATH = Path.home() / ".config" / "r1_mission" / "station_align.json"


def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, float(value)))


def _apply_deadband_min(val: float, err_active: bool, min_mag: float, max_mag: float) -> float:
    if not err_active or abs(val) < 1e-9:
        return 0.0
    mag = min(max_mag, max(min_mag, abs(val)))
    return math.copysign(mag, val)


def _slew_limit(prev: float, target: float, max_delta: float) -> float:
    if max_delta <= 0.0:
        return float(target)
    delta = _clamp(float(target) - float(prev), -max_delta, max_delta)
    return float(prev) + delta


@dataclass
class TurntableAlignConfig:
    ref_x_px: float = 640.0
    ref_y_px: float = 360.0
    # 2x2 matrix mapping image pixel offset [dx_px, dy_px] -> chassis [dx_mm, dy_mm].
    image_to_body_mm: tuple[tuple[float, float], tuple[float, float]] = (
        (0.0, -0.495),
        (-0.495, 0.0),
    )
    kp_xy: float = 1.2
    max_v_mps: float = 0.12
    min_v_mps: float = 0.015
    max_accel_mps2: float = 0.40
    pos_tol_mm: float = 3.0
    confirm_frames: int = 3
    obs_timeout_s: float = 0.6
    timeout_s: float = 12.0


@dataclass
class RingAlignConfig:
    # 3x3 matrix mapping [error_x_mm, error_y_mm, angle_error_deg] -> chassis motion.
    chassis_image_to_motion: tuple[
        tuple[float, float, float],
        tuple[float, float, float],
        tuple[float, float, float],
    ] = (
        (1.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        (0.0, 0.0, 1.0),
    )
    kp_xy: float = 1.2
    kp_yaw: float = 1.4
    max_v_mps: float = 0.10
    min_v_mps: float = 0.012
    max_wz_rps: float = 0.35
    min_wz_rps: float = 0.03
    pos_tol_mm: float = 1.2
    yaw_tol_deg: float = 0.5
    confirm_frames: int = 5
    dual_stage: bool = True
    coarse_pos_tol_mm: float = 6.0
    coarse_yaw_tol_deg: float = 2.0
    coarse_confirm_frames: int = 2
    coarse_max_v_mps: float = 0.10
    coarse_max_wz_rps: float = 0.35
    fine_max_v_mps: float = 0.045
    fine_min_v_mps: float = 0.008
    fine_max_wz_rps: float = 0.18
    fine_min_wz_rps: float = 0.02
    yaw_priority_deg: float = 4.0
    yaw_priority_xy_scale: float = 0.35
    max_accel_mps2: float = 0.40
    max_alpha_rps2: float = 1.20
    coarse_view_z_mm: float | None = None
    fine_view_z_mm: float | None = None
    obs_timeout_s: float = 0.6
    timeout_s: float = 15.0
    require_calibrated: bool = True


@dataclass
class StationAlignConfig:
    turntable: TurntableAlignConfig = field(default_factory=TurntableAlignConfig)
    rings: RingAlignConfig = field(default_factory=RingAlignConfig)


@dataclass(frozen=True)
class AlignStepResult:
    vx_mps: float
    vy_mps: float
    wz_rps: float
    aligned: bool
    valid_obs: bool
    pos_err_mm: float
    yaw_err_deg: float
    detail: str


class TurntableAlignController:
    """Visual servoing for chassis alignment onto the 300 mm turntable outer circle."""

    def __init__(self, cfg: TurntableAlignConfig) -> None:
        self.cfg = cfg
        self.confirm_count = 0
        self._last_cmd = (0.0, 0.0)
        self._last_step_mono: float | None = None

    def reset(self) -> None:
        self.confirm_count = 0
        self._last_cmd = (0.0, 0.0)
        self._last_step_mono = None

    def step(self, obs: dict | None, now_mono: float) -> AlignStepResult:
        if not obs or (now_mono - float(obs.get("stamp_mono", float("-inf")))) > self.cfg.obs_timeout_s:
            self.confirm_count = 0
            self._last_cmd = (0.0, 0.0)
            self._last_step_mono = None
            return AlignStepResult(0.0, 0.0, 0.0, False, False, math.inf, 0.0, "turntable obs stale")
        if not obs.get("detected"):
            self.confirm_count = 0
            self._last_cmd = (0.0, 0.0)
            self._last_step_mono = None
            return AlignStepResult(0.0, 0.0, 0.0, False, False, math.inf, 0.0, "searching turntable")

        dx_px = float(obs.get("center_x_px") or 0.0) - self.cfg.ref_x_px
        dy_px = float(obs.get("center_y_px") or 0.0) - self.cfg.ref_y_px
        m = self.cfg.image_to_body_mm
        body_dx_mm = m[0][0] * dx_px + m[0][1] * dy_px
        body_dy_mm = m[1][0] * dx_px + m[1][1] * dy_px
        pos_err_mm = math.hypot(body_dx_mm, body_dy_mm)

        if pos_err_mm <= self.cfg.pos_tol_mm:
            self._last_cmd = (0.0, 0.0)
            self._last_step_mono = None
            if obs.get("stable", True):
                self.confirm_count += 1
            else:
                self.confirm_count = 0
            aligned = self.confirm_count >= max(1, int(self.cfg.confirm_frames))
            return AlignStepResult(0.0, 0.0, 0.0, aligned, True, pos_err_mm, 0.0, f"err={pos_err_mm:.2f}mm")

        self.confirm_count = 0
        vx = (body_dx_mm / 1000.0) * self.cfg.kp_xy
        vy = (body_dy_mm / 1000.0) * self.cfg.kp_xy
        # Scale proportionally if vector norm exceeds max_v_mps, while preserving direction.
        norm = math.hypot(vx, vy)
        if norm > self.cfg.max_v_mps and norm > 1e-9:
            scale = self.cfg.max_v_mps / norm
            vx *= scale
            vy *= scale
        elif 1e-9 < norm < self.cfg.min_v_mps:
            scale = self.cfg.min_v_mps / norm
            vx *= scale
            vy *= scale

        dt = (
            _clamp(now_mono - self._last_step_mono, 0.02, 0.20)
            if self._last_step_mono is not None
            else 0.04
        )
        max_dv = self.cfg.max_accel_mps2 * dt
        vx = _slew_limit(self._last_cmd[0], vx, max_dv)
        vy = _slew_limit(self._last_cmd[1], vy, max_dv)
        self._last_cmd = (vx, vy)
        self._last_step_mono = float(now_mono)
        return AlignStepResult(vx, vy, 0.0, False, True, pos_err_mm, 0.0, f"aligning err={pos_err_mm:.2f}mm")


class RingAlignController:
    """Two-stage coarse-to-fine visual precision alignment using the 3x3 chassis_image_to_motion matrix."""

    def __init__(self, cfg: RingAlignConfig) -> None:
        self.cfg = cfg
        self.confirm_count = 0
        self.coarse_confirm_count = 0
        self.phase: str = "coarse" if self.cfg.dual_stage else "fine"
        self._last_cmd = (0.0, 0.0, 0.0)
        self._last_step_mono: float | None = None

    def reset(self) -> None:
        self.confirm_count = 0
        self.coarse_confirm_count = 0
        self.phase = "coarse" if self.cfg.dual_stage else "fine"
        self._last_cmd = (0.0, 0.0, 0.0)
        self._last_step_mono = None

    def force_phase(self, phase: str) -> None:
        if phase not in ("coarse", "fine"):
            raise ValueError(f"invalid ring align phase: {phase!r}")
        self.phase = phase
        self.confirm_count = 0
        self.coarse_confirm_count = 0

    def step(self, obs: dict | None, now_mono: float) -> AlignStepResult:
        if not obs or (now_mono - float(obs.get("stamp_mono", float("-inf")))) > self.cfg.obs_timeout_s:
            self.confirm_count = 0
            self.coarse_confirm_count = 0
            self._last_cmd = (0.0, 0.0, 0.0)
            self._last_step_mono = None
            return AlignStepResult(0.0, 0.0, 0.0, False, False, math.inf, math.inf, "ring obs stale")
        if not obs.get("detected"):
            self.confirm_count = 0
            self.coarse_confirm_count = 0
            self._last_cmd = (0.0, 0.0, 0.0)
            self._last_step_mono = None
            return AlignStepResult(0.0, 0.0, 0.0, False, False, math.inf, math.inf, "searching rings")
        if self.cfg.require_calibrated and not obs.get("calibrated"):
            self.confirm_count = 0
            self.coarse_confirm_count = 0
            self._last_cmd = (0.0, 0.0, 0.0)
            self._last_step_mono = None
            return AlignStepResult(0.0, 0.0, 0.0, False, False, math.inf, math.inf, "rings uncalibrated")

        ex = float(obs.get("error_x_mm") or 0.0)
        ey = float(obs.get("error_y_mm") or 0.0)
        eyaw = float(obs.get("angle_error_deg") or 0.0)
        pos_err_mm = float(obs.get("position_error_mm") or math.hypot(ex, ey))
        if pos_err_mm == 0.0 and (ex != 0.0 or ey != 0.0):
            pos_err_mm = math.hypot(ex, ey)

        if pos_err_mm <= self.cfg.pos_tol_mm and abs(eyaw) <= self.cfg.yaw_tol_deg:
            self.phase = "fine"
            self.coarse_confirm_count = 0
            self._last_cmd = (0.0, 0.0, 0.0)
            self._last_step_mono = None
            if obs.get("stable", True):
                self.confirm_count += 1
            else:
                self.confirm_count = 0
            aligned = self.confirm_count >= max(1, int(self.cfg.confirm_frames))
            return AlignStepResult(
                0.0, 0.0, 0.0, aligned, True, pos_err_mm, eyaw,
                f"[fine] in_tol pos={pos_err_mm:.2f}mm yaw={eyaw:+.2f}deg ({self.confirm_count}/{self.cfg.confirm_frames})",
            )

        self.confirm_count = 0
        if self.phase == "coarse":
            in_coarse = (
                pos_err_mm <= self.cfg.coarse_pos_tol_mm
                and abs(eyaw) <= self.cfg.coarse_yaw_tol_deg
            )
            if in_coarse and obs.get("stable", True):
                self.coarse_confirm_count += 1
                if self.coarse_confirm_count >= max(1, int(self.cfg.coarse_confirm_frames)):
                    self.phase = "fine"
                    self.coarse_confirm_count = 0
            else:
                self.coarse_confirm_count = 0

        if self.phase == "coarse":
            max_v = min(self.cfg.max_v_mps, self.cfg.coarse_max_v_mps)
            min_v = self.cfg.min_v_mps
            max_wz = min(self.cfg.max_wz_rps, self.cfg.coarse_max_wz_rps)
            min_wz = self.cfg.min_wz_rps
        else:
            max_v = min(self.cfg.max_v_mps, self.cfg.fine_max_v_mps)
            min_v = min(self.cfg.min_v_mps, self.cfg.fine_min_v_mps)
            max_wz = min(self.cfg.max_wz_rps, self.cfg.fine_max_wz_rps)
            min_wz = min(self.cfg.min_wz_rps, self.cfg.fine_min_wz_rps)

        m = self.cfg.chassis_image_to_motion
        dx_mm = m[0][0] * ex + m[0][1] * ey + m[0][2] * eyaw
        dy_mm = m[1][0] * ex + m[1][1] * ey + m[1][2] * eyaw
        dyaw_deg = m[2][0] * ex + m[2][1] * ey + m[2][2] * eyaw

        if abs(eyaw) > self.cfg.yaw_priority_deg:
            dx_mm *= self.cfg.yaw_priority_xy_scale
            dy_mm *= self.cfg.yaw_priority_xy_scale

        vx = _apply_deadband_min(
            (dx_mm / 1000.0) * self.cfg.kp_xy,
            pos_err_mm > self.cfg.pos_tol_mm and abs(dx_mm) > 0.3,
            min_v,
            max_v,
        )
        vy = _apply_deadband_min(
            (dy_mm / 1000.0) * self.cfg.kp_xy,
            pos_err_mm > self.cfg.pos_tol_mm and abs(dy_mm) > 0.3,
            min_v,
            max_v,
        )
        wz = _apply_deadband_min(
            math.radians(dyaw_deg) * self.cfg.kp_yaw,
            abs(eyaw) > self.cfg.yaw_tol_deg and abs(dyaw_deg) > 0.1,
            min_wz,
            max_wz,
        )

        dt = (
            _clamp(now_mono - self._last_step_mono, 0.02, 0.20)
            if self._last_step_mono is not None
            else 0.04
        )
        max_dv = self.cfg.max_accel_mps2 * dt
        max_dw = self.cfg.max_alpha_rps2 * dt
        vx = _slew_limit(self._last_cmd[0], vx, max_dv)
        vy = _slew_limit(self._last_cmd[1], vy, max_dv)
        wz = _slew_limit(self._last_cmd[2], wz, max_dw)
        self._last_cmd = (vx, vy, wz)
        self._last_step_mono = float(now_mono)

        return AlignStepResult(
            vx, vy, wz, False, True, pos_err_mm, eyaw,
            f"[{self.phase}] aligning pos={pos_err_mm:.2f}mm yaw={eyaw:+.2f}deg",
        )


def check_matrix(value, size):
    try:
        if (not isinstance(value, (list, tuple)) or len(value) != size or
                any(not isinstance(row, (list, tuple)) or len(row) != size
                    or any(isinstance(a, bool) for a in row) for row in value)):
            raise ValueError
        rows = tuple(tuple(float(v) for v in row) for row in value)
        if not all(math.isfinite(v) for row in rows for v in row):
            raise ValueError
        a, b = rows[:2]
        det = a[0]*b[1]-a[1]*b[0]
        if size == 3:
            c = rows[2]
            det = det*c[2]+(a[1]*b[2]-a[2]*b[1])*c[0]+(a[2]*b[0]-a[0]*b[2])*c[1]
        if abs(det) < 1e-8 or not math.isfinite(det):
            raise ValueError
        return rows
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f"{size}×{size} 标定矩阵缺失、奇异或含非有限值，请重标") from exc


def check_scale(value):
    """Both singular values of a pixel-to-mm mapping, allowing mirror optics."""
    rows = check_matrix(value, 2)
    (a, b), (c, d) = rows
    u, v = math.hypot(a+d, c-b), math.hypot(a-d, c+b)
    lo, hi = abs(u-v)/2., (u+v)/2.
    if not .10-1e-7 <= lo <= hi <= .80+1e-7:
        raise ValueError(f"标定尺度 {lo:.3f}–{hi:.3f} mm/px 超出 0.10–0.80，请重标")
    return rows


def load_align_config(path: str | Path = DEFAULT_ALIGN_CONFIG_PATH) -> StationAlignConfig:
    p = Path(path)
    if not p.is_file():
        return StationAlignConfig()
    data = json.loads(p.read_text(encoding="utf-8"))
    t_raw = data.get("turntable") or {}
    r_raw = data.get("rings") or {}

    t_def = TurntableAlignConfig()
    turntable = TurntableAlignConfig(
        ref_x_px=float(t_raw.get("ref_x_px", t_def.ref_x_px)),
        ref_y_px=float(t_raw.get("ref_y_px", t_def.ref_y_px)),
        image_to_body_mm=check_scale(t_raw.get("image_to_body_mm", t_def.image_to_body_mm)),
        kp_xy=float(t_raw.get("kp_xy", t_def.kp_xy)),
        max_v_mps=float(t_raw.get("max_v_mps", t_def.max_v_mps)),
        min_v_mps=float(t_raw.get("min_v_mps", t_def.min_v_mps)),
        max_accel_mps2=float(t_raw.get("max_accel_mps2", t_def.max_accel_mps2)),
        pos_tol_mm=float(t_raw.get("pos_tol_mm", t_def.pos_tol_mm)),
        confirm_frames=max(1, int(t_raw.get("confirm_frames", t_def.confirm_frames))),
        obs_timeout_s=float(t_raw.get("obs_timeout_s", t_def.obs_timeout_s)),
        timeout_s=float(t_raw.get("timeout_s", t_def.timeout_s)),
    )

    r_def = RingAlignConfig()
    coarse_z = r_raw.get("coarse_view_z_mm", r_def.coarse_view_z_mm)
    fine_z = r_raw.get("fine_view_z_mm", r_def.fine_view_z_mm)
    rings = RingAlignConfig(
        chassis_image_to_motion=check_matrix(r_raw.get("chassis_image_to_motion", r_def.chassis_image_to_motion), 3),
        kp_xy=float(r_raw.get("kp_xy", r_def.kp_xy)),
        kp_yaw=float(r_raw.get("kp_yaw", r_def.kp_yaw)),
        max_v_mps=float(r_raw.get("max_v_mps", r_def.max_v_mps)),
        min_v_mps=float(r_raw.get("min_v_mps", r_def.min_v_mps)),
        max_wz_rps=float(r_raw.get("max_wz_rps", r_def.max_wz_rps)),
        min_wz_rps=float(r_raw.get("min_wz_rps", r_def.min_wz_rps)),
        pos_tol_mm=float(r_raw.get("pos_tol_mm", r_def.pos_tol_mm)),
        yaw_tol_deg=float(r_raw.get("yaw_tol_deg", r_def.yaw_tol_deg)),
        confirm_frames=max(1, int(r_raw.get("confirm_frames", r_def.confirm_frames))),
        dual_stage=bool(r_raw.get("dual_stage", r_def.dual_stage)),
        coarse_pos_tol_mm=float(r_raw.get("coarse_pos_tol_mm", r_def.coarse_pos_tol_mm)),
        coarse_yaw_tol_deg=float(r_raw.get("coarse_yaw_tol_deg", r_def.coarse_yaw_tol_deg)),
        coarse_confirm_frames=max(1, int(r_raw.get("coarse_confirm_frames", r_def.coarse_confirm_frames))),
        coarse_max_v_mps=float(r_raw.get("coarse_max_v_mps", r_def.coarse_max_v_mps)),
        coarse_max_wz_rps=float(r_raw.get("coarse_max_wz_rps", r_def.coarse_max_wz_rps)),
        fine_max_v_mps=float(r_raw.get("fine_max_v_mps", r_def.fine_max_v_mps)),
        fine_min_v_mps=float(r_raw.get("fine_min_v_mps", r_def.fine_min_v_mps)),
        fine_max_wz_rps=float(r_raw.get("fine_max_wz_rps", r_def.fine_max_wz_rps)),
        fine_min_wz_rps=float(r_raw.get("fine_min_wz_rps", r_def.fine_min_wz_rps)),
        yaw_priority_deg=float(r_raw.get("yaw_priority_deg", r_def.yaw_priority_deg)),
        yaw_priority_xy_scale=float(r_raw.get("yaw_priority_xy_scale", r_def.yaw_priority_xy_scale)),
        max_accel_mps2=float(r_raw.get("max_accel_mps2", r_def.max_accel_mps2)),
        max_alpha_rps2=float(r_raw.get("max_alpha_rps2", r_def.max_alpha_rps2)),
        coarse_view_z_mm=float(coarse_z) if coarse_z is not None else None,
        fine_view_z_mm=float(fine_z) if fine_z is not None else None,
        obs_timeout_s=float(r_raw.get("obs_timeout_s", r_def.obs_timeout_s)),
        timeout_s=float(r_raw.get("timeout_s", r_def.timeout_s)),
        require_calibrated=bool(r_raw.get("require_calibrated", r_def.require_calibrated)),
    )
    return StationAlignConfig(turntable=turntable, rings=rings)


def save_align_config(cfg: StationAlignConfig, path: str | Path = DEFAULT_ALIGN_CONFIG_PATH) -> Path:
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    from .calibrate_ring_station import atomic_write_json
    saved = json.loads(p.read_text(encoding="utf-8")) if p.exists() else {}
    for section, values in asdict(cfg).items():
        saved.setdefault(section, {}).update(values)
    atomic_write_json(saved, p)
    return p
