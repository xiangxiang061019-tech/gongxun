"""ROS-free 4-state Constant-Velocity 2D Kalman filter for material centers."""

from __future__ import annotations

import math

import numpy as np


class Kalman2D:
    """Tracks image-plane (x, y, vx, vy) with adaptive boost on genuine motion."""

    __slots__ = (
        "meas_std_px",
        "accel_std_px_s2",
        "vel_damping",
        "fast_innov_px",
        "default_dt_s",
        "_x",
        "_P",
        "_last_t",
    )

    def __init__(
        self,
        x: float = 0.0,
        y: float = 0.0,
        now: float = 0.0,
        *,
        meas_std_px: float = 2.2,
        accel_std_px_s2: float = 120.0,
        vel_damping: float = 0.985,
        fast_innov_px: float = 14.0,
        default_dt_s: float = 1.0 / 30.0,
    ) -> None:
        self.meas_std_px = max(0.1, float(meas_std_px))
        self.accel_std_px_s2 = max(1.0, float(accel_std_px_s2))
        self.vel_damping = float(np.clip(vel_damping, 0.0, 1.0))
        self.fast_innov_px = max(1.0, float(fast_innov_px))
        self.default_dt_s = max(0.005, float(default_dt_s))
        self._x = np.zeros((4, 1), dtype=np.float64)
        self._P = np.eye(4, dtype=np.float64)
        self._last_t = 0.0
        self.reset(x, y, now)

    @property
    def x(self) -> float:
        return float(self._x[0, 0])

    @property
    def y(self) -> float:
        return float(self._x[1, 0])

    @property
    def vx(self) -> float:
        return float(self._x[2, 0])

    @property
    def vy(self) -> float:
        return float(self._x[3, 0])

    def reset(self, x: float, y: float, now: float = 0.0) -> None:
        self._x[:, 0] = (float(x), float(y), 0.0, 0.0)
        self._P = np.diag([25.0, 25.0, 200.0, 200.0]).astype(np.float64)
        self._last_t = float(now)

    def _compute_dt(self, now: float) -> float:
        now_f = float(now)
        if now_f > 0.0 and self._last_t > 0.0 and now_f > self._last_t:
            dt = now_f - self._last_t
            return float(max(0.01, min(0.25, dt)))
        return self.default_dt_s

    def predict(self, now: float = 0.0) -> tuple[float, float]:
        dt = self._compute_dt(now)
        if float(now) > 0.0:
            self._last_t = float(now)

        d = self.vel_damping
        F = np.array(
            [
                [1.0, 0.0, dt, 0.0],
                [0.0, 1.0, 0.0, dt],
                [0.0, 0.0, d, 0.0],
                [0.0, 0.0, 0.0, d],
            ],
            dtype=np.float64,
        )
        dt2 = dt * dt
        dt3 = dt2 * dt
        dt4 = dt2 * dt2
        sa2 = self.accel_std_px_s2 ** 2
        q00 = 0.25 * dt4 * sa2
        q02 = 0.5 * dt3 * sa2
        q22 = dt2 * sa2
        Q = np.array(
            [
                [q00, 0.0, q02, 0.0],
                [0.0, q00, 0.0, q02],
                [q02, 0.0, q22, 0.0],
                [0.0, q02, 0.0, q22],
            ],
            dtype=np.float64,
        )
        self._x = F @ self._x
        self._P = F @ self._P @ F.T + Q
        return float(self._x[0, 0]), float(self._x[1, 0])

    def update(self, mx: float, my: float, now: float = 0.0) -> tuple[float, float]:
        self.predict(now)
        z = np.array([[float(mx)], [float(my)]], dtype=np.float64)
        H = np.array(
            [
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
            ],
            dtype=np.float64,
        )
        innov = z - (H @ self._x)
        innov_norm = math.hypot(float(innov[0, 0]), float(innov[1, 0]))
        if innov_norm > self.fast_innov_px:
            # Adaptive covariance inflation lets genuine turntable/arm motion follow with low lag.
            boost = min(25.0, (innov_norm / self.fast_innov_px) ** 2)
            self._P *= boost

        R = np.eye(2, dtype=np.float64) * (self.meas_std_px ** 2)
        S = H @ self._P @ H.T + R
        K = self._P @ H.T @ np.linalg.inv(S)
        I4 = np.eye(4, dtype=np.float64)
        IKH = I4 - (K @ H)
        self._x = self._x + (K @ innov)
        # Joseph form preserves symmetry & positive semi-definiteness across long runs.
        self._P = IKH @ self._P @ IKH.T + K @ R @ K.T
        return float(self._x[0, 0]), float(self._x[1, 0])

    def damp_velocity(self, factor: float = 0.5) -> None:
        f = float(np.clip(factor, 0.0, 1.0))
        self._x[2, 0] *= f
        self._x[3, 0] *= f
