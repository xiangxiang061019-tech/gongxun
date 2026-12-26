"""Single-use evidence of a physical disk turn during a wrist-camera return."""
from collections import deque
import cmath
import math
from types import SimpleNamespace

from .below_grab import _exposure, _finite, _top_plane, prepare_below


class TurntablePhase:
    """No time prediction. Keep only contiguous, pose-bracketed camera exposures.

    During XR motion require a common turn of two different colours about the
    disk after compensation. At the locked view a single tracked colour suffices.
    Never count an appearance, loss or mode transition as rotation.
    """
    GAP = .24

    def __init__(self, poses, circle, color, started):
        self.poses, self.color, self.circle = poses, color, tuple(circle)
        self.solver = prepare_below(poses, require_3d=True)
        self.cfg = self.solver.cfg
        self.started = self.last = started
        self.center = complex(*circle[:2])
        self.history = [deque(maxlen=40) for _ in range(3)]
        self.pending = deque(maxlen=12)
        self.stamp = None
        self.consumed = False
        self._reset()

    def _reset(self):
        self.anchor = self.prev = {}
        self.locked = False
        self.last_motion_ts = self.still_since_ts = None
        self.confirmed = False

    def poll(self, state, items, now):
        if self.consumed:
            return
        for i, history in enumerate(self.history):
            row = state.get(str(i)) or state.get(i) or {}
            t, pos = row.get("rx_mono"), row.get("pos")
            if (not _finite(t, pos) or not 0 <= now-t <= .18 or not row.get("homed")
                    or row.get("fault") or row.get("bus_faulted") or row.get("motion_blocked")
                    or row.get("state_name") not in ("MOVING", "READY")):
                self.pending.clear()
                self._reset()
                return
            if not history or t > history[-1][0]:
                history.append((t, pos, row["state_name"] == "READY" and not row.get("moving")))
        frame = _exposure(items, now)
        if (frame is not None and frame.captured > self.last
                and (not self.pending or frame.captured > self.pending[-1].captured)
                and (self.stamp is None or frame.stamp_ns is not None and frame.stamp_ns > self.stamp)):
            self.pending.append(frame)
            self.stamp = frame.stamp_ns
        while self.pending:
            f = self.pending[0]
            if min(h[-1][0] for h in self.history) < f.captured:
                break
            self.pending.popleft()
            dt = f.captured-self.last
            self.last = f.captured
            sample = [self._at(h, f.captured) for h in self.history]
            if dt > self.GAP or now-f.captured > self.GAP or None in sample:
                self._reset()
                if None in sample or now-f.captured > self.GAP:
                    continue
            z, x, r = (p[0] for p in sample)
            ref = self.solver.view
            # Admit the visible part of the return arc. Off-axis samples still
            # need a second colour and the rigid rotation test below.
            if abs(r-ref.r) > 55. or abs(x-ref.x) > 50 or abs(z-ref.z) > 60:
                self._reset()
                continue
            locked = (all(row[1] for row in sample) and abs(z-ref.z) <= .5 and
                      abs(x-ref.x) <= .5 and abs(r-ref.r) <= .5)
            try:
                current = _top_plane(self.poses, self.cfg, self.solver.limits,
                                     view=SimpleNamespace(z=z, x=x, r=r))
            except (ValueError, KeyError, TypeError):
                self._reset()
                continue
            base = self.solver.plane
            rot = cmath.exp(1j*base.sign*math.radians(r-ref.r))
            points = {}
            duplicate = set()
            for item in f:
                color = item["color_id"]
                uv = complex(item["center_x"], item["center_y"])
                ray = (uv-current.center)/current.ppm - current.pivot
                p = base.center + base.ppm*(base.pivot + ray*rot)
                if not 30. <= abs(p-self.center) <= self.circle[2]*self.cfg.max_radius_ratio:
                    continue
                if color in points:
                    duplicate.add(color)
                points[color] = p
            self._track({k:p for k,p in points.items() if k not in duplicate}, dt, locked)

    @staticmethod
    def _at(history, ts):
        before = None
        for cur in history:
            if cur[0] == ts:
                return cur[1:]
            if cur[0] > ts:
                if before is None or cur[0]-before[0] > .12:
                    return None
                fraction = (ts-before[0])/(cur[0]-before[0])
                return (before[1]+fraction*(cur[1]-before[1]), before[2] and cur[2])
            before = cur
        return None

    def _track(self, points, dt, locked):
        if self.color not in points or self.color not in self.prev:
            self._reset()
        # The same object must be visible throughout. A jump to a different
        # radius, or a camera pan masquerading as a turn, revokes the proof.
        if locked and not self.locked:
            self.anchor = dict(points)
        common = points.keys() & self.prev.keys()
        anchored = {k:self.anchor.get(k,p) if k in common else p for k,p in points.items()}
        if self.color in common:
            delta = abs(points[self.color]-self.prev[self.color])
            moving = delta > self.cfg.stop_speed_px_s*dt + 1e-9
            if moving:
                a = anchored[self.color]-self.center
                b = points[self.color]-self.center
                if abs(abs(a)-abs(b)) > 12. or delta > self.circle[2]*.8:
                    self._reset()
                    anchored = dict(points)
                else:
                    rotation = (b/a)/abs(b/a)
                    coherent = any(k != self.color and abs(anchored[k]-anchored[self.color]) >= 80.
                                   and abs((anchored[k]-self.center)*rotation -
                                           (points[k]-self.center)) <= 10. for k in common)
                    if abs(b-a) > self.cfg.motion_confirm_px and (coherent or locked and self.locked):
                        self.confirmed = True
                        self.last_motion_ts = self.last
                        self.still_since_ts = None
                        anchored = dict(points)
            elif self.confirmed and self.still_since_ts is None:
                self.still_since_ts = self.last-dt
        self.prev, self.anchor, self.locked = points, anchored, locked

    def join(self, frame, point):
        """Bridge a turn ending between the last return and first locked exposure.

        Only an in-progress turn can cross this boundary. Two tracked colours
        must still describe the same disk rotation. Never extend the expiry.
        """
        dt = frame.captured-self.last
        if self.still_since_ts is not None or not 0. < dt <= .16:
            return False
        a, b = self.prev[self.color]-self.center, point-self.center
        if (abs(abs(a)-abs(b)) > 8. or abs(b-a) > .45*self.circle[2]
                or abs(b) < 30. or sum(r["color_id"]==self.color for r in frame) != 1):
            return False
        rotation = (b/a)/abs(b/a)
        for row in frame:
            k = row["color_id"]
            if k==self.color or k not in self.prev or sum(r["color_id"]==k for r in frame)!=1:
                continue
            before = self.prev[k]-self.center
            now = complex(row["center_x"],row["center_y"])-self.center
            if abs(before-a) >= 80. and abs(before*rotation-now) <= 8.:
                return True
        return False

    def take(self, poses, circle, color, now):
        if self.consumed:
            return None
        self.consumed = True
        if (poses is not self.poses or tuple(circle) != self.circle or color != self.color
                or not self.confirmed or self.last_motion_ts is None or color not in self.prev
                or not 0 <= now-self.last <= self.GAP
                or not 0 <= now-self.last_motion_ts <= poses.fresh_window_s):
            return None
        return self.prev[color], self.last_motion_ts + poses.fresh_window_s, self.stamp
