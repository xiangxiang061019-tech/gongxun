import numpy as np
import math
from collections import deque
from statistics import median


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class DwellEstimator:
    """Only complete, continuously observed indexes contribute. No pose survives a visit."""

    def __init__(self):
        self.samples = deque(maxlen=7)

    def complete(self, dwell, step):
        if not (0.32 <= dwell <= 15.0 and 0.1 <= abs(step) <= math.pi):
            return False
        self.samples.append((float(dwell), float(step)))
        return True

    @property
    def estimate(self):
        if len(self.samples) < 2:
            return None
        # A speed or direction change immediately vetoes the previous estimate.
        d, a = self.samples[-1]
        close = [
            (s, k)
            for s, k in self.samples
            if abs(s - d) <= max(0.09, d * 0.065) and abs(_wrap(k - a)) < 0.065
        ]
        if len(close) < 2 or self.samples[-2] not in close:
            return None
        return float(median(s for s, _ in close)), float(
            _wrap(a + median(_wrap(k - a) for _, k in close))
        )


class _IndexWindow:
    """Measure only multi-colour plateaus. This clock cannot vote for a grasp.

    A single difference between two nearby exposures is a noisy speed
    measure. Compare positions over a short baseline before timing a stop.
    The movement -> still -> restart sequence requires independent common
    rotation evidence at both ends and two matching colours across indexes.
    """

    def __init__(self):
        self.recent = deque(maxlen=32)
        self.clear()

    def clear(self):
        self.recent.clear()
        self.last = self.level = None
        self.began = self.edge = self.step = None
        self.indexed = False

    @staticmethod
    def _differences(current, anchor):
        return [_wrap(a - anchor[k]) for k, a in current.items() if k in anchor]

    def _rest(self, band):
        if len(self.recent) < 3 or self.recent[-1][0] - self.recent[0][0] < 0.077:
            return None
        ref = self.recent[-1][1]
        colors = set(ref).intersection(*(s for _, s in self.recent))
        if len(colors) < 2:
            return None
        level = {}
        for k in colors:
            delta = [_wrap(a[k] - ref[k]) for _, a in self.recent]
            if max(delta) - min(delta) > band:
                return None
            level[k] = _wrap(ref[k] + median(delta[-3:]))
        return level

    def update(self, t, seen, coherent, sigma, cadence):
        if len(seen) < 2:
            self.clear()
            return
        recent = self.recent
        while len(recent) >= 2 and t - recent[1][0] >= 0.078:
            recent.popleft()
        recent.append((t, seen))
        # Radians. A five-sigma span identifies a candidate plateau;
        # use its tighter centre band to locate the first and last quiet SOE.
        band = min(0.028, max(0.009, 5.2 * sigma))
        epsilon = min(0.010, max(0.0012, 1.25 * sigma))
        if self.level is not None:
            move = self._differences(seen, self.level)
            if len(move) < 2:
                self.clear()
                return
            drift = median(move)
            if abs(drift) <= epsilon and max(map(abs, move)) <= band:
                self.edge = t
            if (
                abs(drift) > 2 * band
                and coherent
                and t - self.edge <= 0.20
                and max(abs(_wrap(a - drift)) for a in move) < 0.045
            ):
                if self.began is not None and self.step is not None:
                    cadence.complete(self.edge - self.began, self.step)
                self.last = self.level
                self.began = self.step = self.level = None
                self.indexed = True
                recent.clear()
            if t - self.edge > 0.20:
                self.clear()
            return
        if coherent:
            self.indexed = True
        level = self._rest(band)
        if level is None:
            return
        self.level = level
        self.edge = t
        if self.indexed:
            self.began = t
            for stamp, row in recent:
                offsets = self._differences(row, level)
                if abs(median(offsets)) <= epsilon:
                    self.began = stamp
                    break
            if self.last:
                shifts = self._differences(level, self.last)
                if len(shifts) >= 2:
                    v = median(shifts)
                    if max(abs(_wrap(a - v)) for a in shifts) < 0.045 and abs(v) >= 0.1:
                        self.step = v
                        if cadence.samples and abs(_wrap(v - cadence.samples[-1][1])) >= 0.065:
                            cadence.samples.clear()
                if self.step is None:
                    self.began = None
        self.indexed = False


class PolarEKF:
    """Three colour-indexed phase states with one rigid angular velocity/acceleration.

    The nonlinear measurement h_i = centre + R*[cos(theta_i),sin(theta_i)] is
    projected onto the tangent. Radial errors cannot pull the state off the orbit.
    Units are seconds, pixels and radians. Use exposure time, not receipt time.
    """

    def __init__(
        self, center, radius, *, noise_px=0.7, angular_gate=math.radians(4.0), cadence=None
    ):
        self.center = np.asarray(center, float)
        self.radius = float(radius)
        if (
            self.center.shape != (2,)
            or not np.isfinite(self.center).all()
            or not 5.0 < self.radius < 1.0e5
            or not 0.0 < noise_px < self.radius / 3.0
        ):
            raise ValueError("invalid polar geometry")
        self.noise = float(noise_px)
        self.threshold = angular_gate
        self.cadence = cadence if cadence is not None else DwellEstimator()
        self.window_id = 0
        self.reset()

    def _break_history(self):
        self._single = deque(maxlen=4)
        self.single_motion = None
        self._clock = _IndexWindow()
        self._began = None
        self._votes = {}

    def reset(self):
        self._break_history()
        self.x = np.zeros(5)
        self.P = np.diag([0.2, 0.2, 0.2, 9.0, 64.0])
        self.time = self.still_since = self.last_motion = None
        self.coherent_motion = None
        self.still_frames = 0
        self.slots = {}
        self._rates = []
        self.last = {}
        self.last_seen = {}
        self.count = {}
        self.moving = False
        self.restarted = False

    @property
    def dwell_s(self):
        return (self.cadence.estimate or (None, None))[0]

    @property
    def step_rad(self):
        return (self.cadence.estimate or (None, None))[1]

    def remaining(self, when):
        # The beginning of a stop seen only after a blind interval is unknown.
        if self._began is None or self.still_frames < 3 or self.dwell_s is None:
            return None
        # A sampled plateau can begin early or end late. Reserve one
        # 30 Hz frame per edge before applying the 320 ms descent veto.
        # This is a conservative estimate, not a brake guarantee.
        return self._began + self.dwell_s - when - 2.0 / 30.0

    def confirmed(self, cid, frames=3, *, min_still=3):
        return (
            self.still_frames >= min_still
            and self.last_seen.get(cid) == self.time
            and self._votes.get(cid, 0) >= frames
        )

    def _one_track(self, observed_rates):
        # A late occlusion can leave only one disc before the first index
        # of a visit. Six consecutive, signed angular displacements can
        # witness motion. They never train the shared dwell/step estimate.
        if len(observed_rates) != 1:
            self._single.clear()
            return
        color, (delta, gap) = next(iter(observed_rates.items()))
        if (
            self.last_seen.get(color) != self.time
            or not 0.005 < gap < 0.075
            or abs(delta) * self.radius < 2.0
            or abs(delta / gap) < 0.40
        ):
            self._single.clear()
            return
        if self._single:
            prior, step, prev = self._single[-1]
            if prior != color or step * delta <= 0.0 or abs(self.time - gap - prev) > 1.0e-5:
                self._single.clear()
        self._single.append((color, delta, self.time))
        if (
            len(self._single) == self._single.maxlen
            and abs(sum(d for _, d, _ in self._single)) > 0.12
        ):
            self.single_motion = self.time

    def _index(self, dt, increments):
        t = self.time
        if dt > 0.18 or not increments:
            self._break_history()
            return
        seen = {k: self.last[k] for k, last in self.last_seen.items() if last == t}
        self._votes = {k: self._votes.get(k, 0) + 1 for k in seen} if self.still_frames else {}
        if self.still_frames == 3:
            self.window_id += 1
        self._clock.update(
            t, seen, self.coherent_motion == t, self.noise / self.radius, self.cadence
        )
        self._began = self._clock.began

    @property
    def omega(self):
        return float(self.x[3])

    @property
    def alpha(self):
        return float(self.x[4])

    def angle(self, cid):
        return float(_wrap(self.x[self.slots[cid]]))

    def point(self, cid, dt=0.0):
        theta = self.angle(cid) + dt * (self.omega + 0.5 * self.alpha * dt)
        return tuple(
            map(float, self.center + self.radius * np.array([math.cos(theta), math.sin(theta)]))
        )

    def stop_prediction(self, cid, horizon=0.9):
        if (
            cid not in self.slots
            or self.count[cid] < 4
            or self.omega * self.alpha >= 0
            or abs(self.alpha) < 0.12
        ):
            return None
        # During fast indexing the deceleration itself changes appreciably
        # within a frame. Fit the integrated rate over the last short arc for
        # feed-forward only. Keep the five-state covariance unchanged.
        if abs(self.omega) > 1.65 and len(self._rates) >= 6:
            t = self.time
            basis, rates = [], []
            for end, gap, rate in self._rates:
                p = end - t
                basis.append([1.0, p - 0.5 * gap, 0.5 * (p * p - p * gap + gap * gap / 3.0)])
                rates.append(rate)
            coeff = np.linalg.lstsq(basis, rates, rcond=None)[0]
            w, a, j = coeff
            residue = max(abs(np.asarray(basis) @ coeff - rates))
            disc = a * a - 2.0 * w * j
            if (
                w * self.omega > 0
                and a * w < 0
                and 20.0 < abs(j) < 360.0
                and j * w < 0
                and abs(w - self.omega) < 0.6
                and residue < 0.24
                and disc > 0.0
            ):
                dt = (-a + math.copysign(math.sqrt(disc), a)) / j
                if 0.015 < dt <= min(0.38, horizon):
                    angle = self.angle(cid) + dt * (w + dt * (0.5 * a + j * dt / 6.0))
                    return float(dt), tuple(
                        map(
                            float,
                            self.center
                            + self.radius * np.array([math.cos(angle), math.sin(angle)]),
                        )
                    )
            if abs(self.alpha) < 24.0:
                return None
        dt = -self.omega / self.alpha
        if not 0.015 < dt <= horizon:
            return None
        return dt, self.point(cid, dt)

    def update(self, exposure, observations):
        t = float(exposure)
        if not math.isfinite(t) or self.time is not None and t <= self.time:
            return False
        if self.time is not None and t - self.time > 0.24:
            self.reset()
        dt = t - self.time if self.time is not None else 0.0
        if dt:
            f = np.eye(5)
            f[:3, 3] = dt
            f[:3, 4] = 0.5 * dt * dt
            f[3, 4] = dt
            g = np.array([dt**2 / 6.0] * 3 + [dt / 2, 1.0])
            self.x = f @ self.x
            q = 2000.0 if abs(self.omega) > 1.65 or abs(self.alpha) > 9.0 else 4.0
            self.P = f @ self.P @ f.T + (q * dt) * np.outer(g, g)
            self.P[:3, :3] += np.eye(3) * 1.0e-7
        self.time = t
        angles, increments, observed_rates = {}, [], {}
        for cid, uv in observations.items():
            if not 1 <= int(cid) <= 6:
                continue
            v = np.asarray(uv, float) - self.center
            if v.shape != (2,) or not np.isfinite(v).all():
                continue
            r = math.hypot(*v)
            if abs(r - self.radius) > 0.19 * self.radius:
                continue
            theta = math.atan2(v[1], v[0])
            if cid not in self.slots:
                if len(self.slots) == 3:
                    continue
                i = self.slots[cid] = len(self.slots)
                self.x[i] = theta
                self.P[i, :] = self.P[:, i] = 0.0
                self.P[i, i] = (self.noise / self.radius) ** 2 * 4.0
                self.count[cid] = 0
            i = self.slots[cid]
            if cid in self.last:
                gap = t - self.last_seen[cid]
                d = _wrap(theta - self.last[cid])
                if gap <= 0.14:
                    if abs(d) > max(0.12, 7.0 * gap):
                        continue
                    increments.append(d / gap)
                    observed_rates[cid] = (d, gap)
                elif gap > 0.35:
                    # Reappeared after rotating off-screen (where other colours
                    # kept the EKF alive across stops). Re-seed this slot's phase
                    # instead of permanently rejecting it against stale x[i].
                    self.x[i] = theta
                    self.P[i, :] = self.P[:, i] = 0.0
                    self.P[i, i] = (self.noise / self.radius) ** 2 * 4.0
                    self.count[cid] = 0
                elif abs(_wrap(theta - self.x[i])) > 0.35:
                    continue
            angles[cid] = theta
        self.restarted = False
        if not angles:
            self._break_history()
            self.still_frames = 0
            self.still_since = None
            return False
        # Tangent Jacobian at the predicted point. Scalar Joseph-equivalent
        # updates keep all cross-covariances with the other two phase states.
        r2 = (self.noise / self.radius) ** 2
        for cid, theta in angles.items():
            i = self.slots[cid]
            innovation = _wrap(theta - self.x[i])
            if abs(innovation) > 0.03 and len(increments) > 1 and self.count[cid] > 2:
                residual = _wrap(
                    theta - self.last[cid] - np.median(increments) * (t - self.last_seen[cid])
                )
                if abs(residual) > 0.045:
                    continue
            if abs(innovation) > 0.025:
                self.P[3, 3] += 0.075
                self.P[4, 4] += 2.0
                self.P[i, i] += r2 * 6.0
            gain = self.P[:, i] / (self.P[i, i] + r2)
            self.x += gain * math.sin(innovation)
            self.P -= np.outer(gain, self.P[i, :])
            self.last[cid] = theta
            self.last_seen[cid] = t
            self.count[cid] += 1
        self.P = 0.5 * (self.P + self.P.T)
        self.x[:3] = _wrap(self.x[:3])
        if increments:
            speed = float(np.median(increments))
            if not 0.005 < dt < 0.11 or (self._rates and t - self._rates[-1][0] > 0.11):
                self._rates.clear()
            elif abs(speed) > 0.25:
                self._rates.append((t, dt, speed))
                self._rates = [s for s in self._rates[-10:] if t - s[0] < 0.30]
            else:
                self._rates.clear()
            threshold = self.threshold + min(0.035, 0.32 * self.noise / self.radius / max(dt, 0.01))
            if abs(speed) < threshold:
                self.still_frames += 1
                if self.still_since is None:
                    self.still_since = t
                if self.still_frames >= 2:
                    # A mechanical indexer clamps to rest. The zero-motion
                    # observation removes trailing angular acceleration.
                    self.x[3:] = 0.0
                    self.P[:, 3:] = self.P[3:, :] = 0.0
                    self.P[3, 3], self.P[4, 4] = 0.02, 6.0
                    for cid, theta in angles.items():
                        self.x[self.slots[cid]] = theta
                    self.moving = False
            else:
                self.restarted = self.still_frames >= 2 and abs(speed) > max(0.13, 1.5 * threshold)
                self.still_frames = 0
                self.still_since = None
                self.moving = True
                if abs(speed) > max(0.14, threshold * 1.6):
                    self.last_motion = t
                    # A stop can straddle an alignment/pick mode change. Save
                    # the last common rotation separately from one-point noise.
                    if (
                        0.005 < dt < 0.095
                        and abs(speed) * self.radius * dt >= 3.0
                        and sum(abs(v - speed) < max(0.14, 0.15 * abs(speed)) for v in increments)
                        >= 2
                    ):
                        self.coherent_motion = t
        else:
            self.still_since = None
            self.still_frames = 0
        self._one_track(observed_rates)
        self._index(dt, increments)
        # A median across colours must not vote an individually moving or
        # newly reappeared cap stationary on behalf of its neighbours.
        for cid in list(self._votes):
            change, gap = observed_rates.get(cid, (math.inf, 0.0))
            if gap > 0.18 or abs(change) > max(4.5 * self.noise / self.radius, 0.14 * gap):
                self._votes.pop(cid)
        return True

    def snapshot(self):
        return dict(
            omega=self.omega,
            alpha=self.alpha,
            still_frames=self.still_frames,
            window_id=self.window_id,
            dwell_s=self.dwell_s,
            step_rad=self.step_rad,
            still_since=self.still_since,
            exposure=self.time,
            center=self.center.tolist(),
            last_motion=self.last_motion,
            coherent_motion=self.coherent_motion,
            seen=[k for k, t in self.last_seen.items() if t == self.time],
            radius=self.radius,
            restarted=self.restarted,
            theta={k: self.angle(k) for k in self.slots},
            stop={k: self.stop_prediction(k) for k in self.slots},
        )
