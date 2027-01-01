"""One-way, independent descent veto. No ROS scheduling or full-frame search."""

from __future__ import annotations
from dataclasses import dataclass
import threading
import time


@dataclass(frozen=True)
class Trigger:
    reason: str
    exposure_ns: int
    tick_ms: int
    tangent_px: float
    silhouette_px: float | None


class Onset:
    def __init__(self, tracker, clock, stop):
        self.tracker = tracker
        self.align = clock
        self.stop = stop
        self.last = 0
        self.tick = 0
        self.trigger = None
        self.bias = 0.0
        self.silhouette_bias = 0.0
        self.samples = 0
        self.missed = 0
        self.recent = ()
        self.tangent = 0.0
        self.bottom = None

    def trip(self, reason):
        if self.trigger is None:
            self.trigger = Trigger(reason, self.last, self.tick, self.tangent, self.bottom)
            self.stop()
        return self.trigger

    def process(self, frame, now_ns):
        if self.trigger:
            return self.trigger
        stamp = frame.exposure_ns
        if (
            frame.source != "soe"
            or frame.bgr.shape != self.tracker.shape
            or frame.origin != (self.tracker.state[6], self.tracker.state[7])
            or not 0 <= now_ns - stamp <= 95_000_000
            or (self.last and not 0 < stamp - self.last <= 80_000_000)
        ):
            return self.trip("帧失步或非曝光开始时标")
        self.last = stamp
        scale = max(
            1.0,
            getattr(self.tracker, "size", (1280, 720))[0] / 1280.0,
            getattr(self.tracker, "radius", 45.0) / 45.0,
        )
        try:
            self.tick = self.align(stamp)
            pair = self.tracker.sample(frame.bgr)
            if pair is None:
                # At the very bottom of the 18 mm plunge (z ~ 87-90 mm), the white
                # gripper jaws briefly enter the rim strip. Tolerate at most ONE
                # single occluded frame ONLY when already armed and quiet; two
                # consecutive misses (66 ms) or any miss while drifting still trip.
                self.missed += 1
                if self.samples >= 3 and self.missed <= 1 and abs(self.tangent) < 2.2 * scale:
                    return None
                return self.trip("顶缘支持不足")
            self.missed = 0
            tangent, distance = pair
            self.tangent = tangent
            self.bottom = self.tracker.chord(frame.bgr)
        except Exception:
            return self.trip("采样或时钟异常")
        self.samples += 1
        jump = tangent - self.bias
        # Expansion moves a weak, dark cap across different compression blocks.
        # Estimate only the slow residual of the paired silhouette edges. Both
        # the innovation and the absolute displacement trip in a single frame.
        if self.bottom is not None:
            delta = self.bottom - self.silhouette_bias
            if abs(delta) > 0.021 or abs(self.bottom) > 0.032:
                return self.trip("底缘切向运动")
            self.silhouette_bias = min(0.012, max(-0.012, self.silhouette_bias + 0.25 * delta))
        # Scale pixel thresholds with both sensor width and current top-circle
        # pixel density (~5.6-6.2 px/mm during 1080p hover/grab) so fast 18 mm
        # plunges (~0.6-0.7 mm Z-rail/cantilever flex) do not false-veto while
        # genuine turntable indexing (>1.2 mm/frame) still trips in one frame.
        paired = self.bottom is not None and getattr(self.tracker, "chords", 0) >= 35
        if (
            abs(tangent) > 3.8 * scale
            or abs(jump) > 2.8 * scale
            or distance > 5.5 * scale
            or (
                not paired
                and (
                    abs(jump) > 2.6 * scale
                    or abs(tangent) > 3.4 * scale
                    or (
                        len(self.recent) == 3
                        and abs(tangent) > 2.8 * scale
                        and (tangent - sorted(self.recent)[1]) * (1 if tangent > 0 else -1) > 2.0 * scale
                    )
                )
            )
        ):
            return self.trip("顶缘切向运动")
        self.recent = (*self.recent[-2:], tangent)
        self.bias = min(1.0 * scale, max(-1.0 * scale, self.bias + 0.2 * jump))
        return None


class DescentWatch:
    """Freeze a reference at hover, follow expansion until confirmed grip."""

    def __init__(self, ring, onset):
        self.ring, self.onset = ring, onset
        self.halt = threading.Event()
        self.armed = threading.Event()
        self.worker = threading.Thread(target=self._watch, name="r1-wrist", daemon=True)
        self.error = ""

    def _watch(self):
        seq = self.ring.seq
        try:
            while not self.halt.is_set():
                with self.ring.latest(seq, 0.11) as frame:
                    if self.halt.is_set():
                        return
                    seq = frame.seq
                    if self.onset.process(frame, time.monotonic_ns()):
                        break
                    if self.onset.samples >= 2:
                        self.armed.set()
        except Exception as exc:
            # A wait already in progress may time out *after* grip confirmation.
            # During an active descent the same timeout must still latch STOP.
            if not self.halt.is_set():
                self.error = str(exc)
                self.onset.trip("相机失联")
        finally:
            self.armed.set()

    def check(self):
        if self.onset.trigger or self.error:
            raise InterruptedError("下探联锁 " + (self.error or self.onset.trigger.reason))

    def __enter__(self):
        self.worker.start()
        if not self.armed.wait(0.24):
            self.halt.set()
            self.worker.join(0.1)
            raise TimeoutError("下探监控未就绪")
        self.check()
        return self

    def __exit__(self, kind, *_):
        self.halt.set()
        self.worker.join(0.1)
        if self.worker.is_alive():
            self.onset.trip("监控未退出")
        if kind is None:
            self.check()
