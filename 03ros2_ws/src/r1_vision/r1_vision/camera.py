"""Serialized mode transitions, latest-only decode and demand-driven preview."""

from __future__ import annotations
from collections import deque
from contextlib import contextmanager
import os
from pathlib import Path
import threading
import time
import cv2

from .controls import profile
from .local_frames import FrameRing
from .turbo import DirectMJPEG
from .v4l2_capture import Capture


def _load_exposure_env():
    env = {}
    p = Path.home() / ".config/r1_vision/camera_exposure.env"
    try:
        for raw in p.read_text(encoding="utf-8").splitlines():
            line = raw.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            k, v = line.split("=", 1)
            try:
                env[k.strip()] = int(v.strip())
            except ValueError:
                pass
    except OSError:
        pass
    return env


def _build_controls():
    e = _load_exposure_env()
    sat = e.get("SAT", 48)
    m_exp = e.get("MAIN_EXP", 160)
    m_gain = e.get("MAIN_GAIN", 1)
    m_gamma = e.get("MAIN_GAMMA", 100)
    m_sharp = e.get("MAIN_SHARP", 2)
    m_wb = e.get("MAIN_WB", 4600)
    idx_exp = e.get("INDEX_EXP", min(m_exp, 120))
    idx_gain = e.get("INDEX_GAIN", m_gain)
    q_exp = e.get("QR_EXP", 160)
    q_gain = e.get("QR_GAIN", 1)
    q_gamma = e.get("QR_GAMMA", 100)
    q_sharp = e.get("QR_SHARP", 2)
    q_wb = e.get("QR_WB", 4600)
    return {
        "work": profile(m_exp, m_wb, m_gain, gamma=m_gamma, sharpness=m_sharp, saturation=sat),
        "index": profile(idx_exp, m_wb, idx_gain, gamma=m_gamma, sharpness=m_sharp, saturation=sat),
        "qr": profile(q_exp, q_wb, q_gain, qr=True, gamma=q_gamma, sharpness=q_sharp, saturation=sat),
        "retry": profile(min(q_exp + 120, 400), q_wb, min(q_gain + 2, 4), qr=True, gamma=q_gamma, sharpness=q_sharp, saturation=sat),
    }


MODE = {"work": (1920, 1080, 30), "index": (1920, 1080, 30), "qr": (1920, 1080, 30)}
CONTROLS = _build_controls()
PATH = {
    "main": "/dev/v4l/by-path/platform-fc800000.usb-usb-0:1.1:1.0-video-index0",
    "qr": "/dev/v4l/by-path/platform-fc880000.usb-usb-0:1:1.0-video-index0",
}


class Camera:
    def __init__(self, name, path=None, *, folder="/dev/shm/r1", capture=Capture):
        self.name = name
        self.path = path or os.environ.get("R1_" + name.upper() + "_CAMERA") or PATH[name]
        self.source = capture
        self.ring = FrameRing(Path(folder) / (name + ".bgr"), create=True)
        self.mode = "qr" if name == "qr" else "work"
        self.holds = 0
        self.cap = None
        self.mutex = threading.RLock()
        self.generation = 0
        self.pending = None
        self.priority = None
        self.protected = False
        self.condition = threading.Condition()
        self.decoder = DirectMJPEG()
        self.error = ""
        self.stamps = deque(maxlen=90)
        self.drops = 0
        self.stream_lock = threading.Lock()
        self.preview_seq = 0
        self.preview = None
        self.last_jpeg = None
        self.encoded = self.clients = 0
        self.closed = False
        self.worker = threading.Thread(target=self._decode, name="decode-" + name, daemon=True)
        self.worker.start()

    def _fault(self, message):
        self.error = str(message)

    def _offer(self, *item):
        # Capture supplies immutable bytes before re-queuing the V4L2 buffer.
        # Keep the original MJPEG, including during priority wrist decoding.
        if len(item) >= 2 and isinstance(item[0], bytes) and item[0].startswith(b"\xff\xd8"):
            self.last_jpeg = (item[0], item[1])
        with self.condition:
            if self.priority is not None:
                self.priority.offer(item)
                # While the wrist is guarded there is no station consumer.
                # Keep a normal full-frame preview only for active viewers.
                if not self.clients:
                    return
            if self.pending:
                self.drops += 1
            self.pending = (self.generation, self.mode, item)
            self.condition.notify()

    @contextmanager
    def descent_stream(self, tracker):
        """Arm one veto consumer before the first protected exposure."""
        from .wrist_frames import WindowFrames, native_reader

        rect = tracker.window()
        with self.mutex, self.condition:
            if self.closed or not self.cap or self.error or self.mode != "index" or self.protected:
                raise RuntimeError("下探相机未就绪或正在使用")
            stream = WindowFrames(tracker, rect) if rect and native_reader() else None
            self.protected = True
            self.priority = stream
        try:
            yield stream if stream is not None else self.ring
        finally:
            with self.condition:
                self.protected = False
                self.priority = None
                if stream is not None:
                    self.drops += stream.drops
                    stream.close()

    def _decode(self):
        while True:
            with self.condition:
                self.condition.wait_for(lambda: self.closed or self.pending is not None)
                if self.closed:
                    return
                gen, mode, (jpeg, t, d, source) = self.pending
                self.pending = None
            try:
                w, h, _ = MODE[mode]

                def fill(out):
                    return self.decoder.decode(jpeg, out) and gen == self.generation

                if self.ring.publish(w, h, t, d, source, fill) and gen == self.generation:
                    self.stamps.append(t)
                else:
                    self.drops += 1
            except Exception as exc:
                self._fault(exc)

    def set_mode(self, mode, *, force=False):
        if mode not in MODE or (mode == "qr") != (self.name == "qr"):
            raise ValueError("相机模式不匹配")
        with self.mutex:
            if self.closed:
                raise RuntimeError("相机已关闭")
            if self.cap and self.mode == mode and not self.error and not force:
                return self.ring.seq
            if self.protected:
                raise RuntimeError("下探监控期间禁止切档")
            fresh_stream = bool(
                self.stamps and (time.monotonic_ns() - self.stamps[-1]) < 800_000_000
            )
            if (
                self.cap
                and not self.error
                and not force
                and fresh_stream
                and MODE[self.mode] == MODE[mode]
            ):
                try:
                    self.cap.target = CONTROLS[mode]
                    self.cap.verify(write=True)
                    self.mode = mode
                    self.since_ns = time.monotonic_ns()
                    return self.ring.seq
                except OSError:
                    pass
            old_seq = self.ring.seq
            had_cap = self.cap is not None
            if self.cap:
                self.cap.close()
                self.cap = None
            self.last_jpeg = None
            with self.condition:
                self.pending = None
                self.generation += 1
            self.stamps.clear()
            self.mode = mode
            self.error = ""
            self.since_ns = time.monotonic_ns()
            # Tolerate brief (~350 ms) USB UVC re-enumeration on active main camera swings,
            # but fail fast during background reconnect when an unplugged QR camera is absent.
            reopen_until = time.monotonic() + (1.8 if (self.name == "main" or had_cap) else 0.0)
            last_exc = None
            cap = None
            while True:
                if not os.path.exists(self.path) and time.monotonic() < reopen_until:
                    time.sleep(0.08)
                    continue
                cand = self.source(self._offer, self._fault)
                if self.name == "qr" and not self.holds:
                    cand.paused.set()
                cand.target = CONTROLS[mode]
                try:
                    cand.open(self.path, *MODE[mode])
                    cap = cand
                    break
                except Exception as exc:
                    last_exc = exc
                    try:
                        cand.close()
                    except Exception:
                        pass
                    if time.monotonic() >= reopen_until:
                        self._fault(last_exc)
                        raise
                    time.sleep(0.10)
            self.cap = cap
            wait_first = not (self.name == "qr" and not self.holds)
        if wait_first:
            try:
                with self.ring.latest(old_seq, timeout=1.5):
                    pass
            except TimeoutError:
                pass
        return self.ring.seq

    @contextmanager
    def acquire(self):
        """A QR camera is idle unless a decoder or an explicit viewer holds it."""
        with self.mutex:
            self.reconnect()
            if self.name == "qr" and not self.holds:
                self.stamps.clear()
                self.since_ns = time.monotonic_ns()
                self.cap.pause(False)
            self.holds += 1
        try:
            yield self
        finally:
            with self.mutex:
                self.holds -= 1
                if self.name == "qr" and not self.holds and self.cap:
                    self.cap.pause(True)
                    if self.cap.target != CONTROLS["qr"]:
                        self.normal_exposure()

    def _exposure(self, mode):
        # Caller holds mutex. A successful ioctl alone cannot confirm the
        # mode. Some drivers ignore writes or apply them on the next frame.
        cap = self.cap
        desired = CONTROLS[mode]
        cap.target = desired
        for _ in range(2):
            try:
                status = cap.verify(write=True) or {}
                if status.get("exposure_locked") and (
                    not status.get("requested")
                    or status["requested"].get("exposure_time_absolute") == desired["exposure_time_absolute"]
                ):
                    return
                reason = str(status.get("write_errors") or "读回不匹配")
            except Exception as exc:
                reason = str(exc)
        message = f"扫码相机曝光未锁定，目标 {desired['exposure_time_absolute'] / 10:g} ms，{reason}"
        self._fault(message)
        raise RuntimeError(message)

    def retry_exposure(self):
        with self.mutex:
            if self.name != "qr" or not self.holds or not self.cap:
                raise RuntimeError("未处于扫码模式")
            self._exposure("retry")

    def normal_exposure(self):
        with self.mutex:
            if self.name != "qr" or not self.cap:
                raise RuntimeError("扫码相机已关闭，无法确认曝光")
            if self.cap.target != CONTROLS["qr"] or self.error or not self.cap.status.get("exposure_locked"):
                self._exposure("qr")

    def diagnostics(self, *, verify=False):
        with self.mutex:
            cap = self.cap
            wrist = self.priority
            stamps = list(self.stamps)
            age = (time.monotonic_ns() - stamps[-1]) / 1e6 if stamps else None
            hz = (
                (len(stamps) - 1) * 1e9 / (stamps[-1] - stamps[0])
                if len(stamps) > 1 and stamps[-1] > stamps[0]
                else 0.0
            )
            return dict(
                name=self.name,
                mode=self.mode,
                open=bool(cap),
                age_ms=age,
                hz=hz,
                frames=len(stamps),
                paused=bool(cap and cap.paused.is_set()),
                fast_supported=bool(cap and cap.can_fast),
                direct_decode=bool(self.decoder.handle),
                source=cap.timestamp_source if cap else "none",
                shm=not self.ring.closed,
                buffers=len(cap.buffers) if cap else 0,
                wrist_window=wrist is not None,
                wrist_seq=wrist.seq if wrist else 0,
                wrist_age_ms=(time.monotonic_ns() - wrist.stamp) / 1e6
                if wrist and wrist.stamp
                else None,
                drops=self.drops + self.ring.dropped + (wrist.drops if wrist else 0),
                viewers=self.clients,
                encoded=self.encoded,
                error=self.error,
                **((cap.verify() if verify else cap.status) if cap else {}),
            )

    def reconnect(self):
        with self.mutex:
            if self.closed:
                raise RuntimeError("相机已关闭")
            if self.cap and not self.error:
                try:
                    self.cap.probe(self.path)
                    return
                except OSError as exc:
                    self._fault(exc)
            self.set_mode(self.mode, force=True)

    def mjpeg(self):
        with self.acquire():
            with self.mutex:
                self.clients += 1
            try:
                seq = self.ring.seq
                while not self.closed:
                    start = time.monotonic()
                    with self.ring.latest(seq, timeout=0.8) as f:
                        seq = f.seq
                        if f.exposure_ns < self.since_ns:
                            continue
                        with self.stream_lock:
                            if seq != self.preview_seq:
                                # Only this subscriber path performs JPEG encoding.
                                w = f.bgr.shape[1]
                                small = (
                                    cv2.resize(
                                        f.bgr,
                                        (min(w, 960), round(f.bgr.shape[0] * min(w, 960) / w)),
                                        interpolation=cv2.INTER_AREA,
                                    )
                                    if w > 960
                                    else f.bgr
                                )
                                ok, out = cv2.imencode(
                                    ".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 84]
                                )
                                if not ok:
                                    raise ValueError("预览编码失败")
                                self.preview = out.tobytes()
                                self.preview_seq = seq
                                self.encoded += 1
                            data = self.preview
                    yield data
                    time.sleep(max(0.0, 0.09 - (time.monotonic() - start)))
            finally:
                with self.mutex:
                    self.clients -= 1

    def close(self):
        with self.mutex:
            if self.closed:
                return
            if self.cap:
                self.cap.close()
                self.cap = None
            self.last_jpeg = None
            with self.condition:
                self.closed = True
                if self.priority is not None:
                    self.priority.close()
                self.condition.notify_all()
        self.worker.join()
        self.decoder.close()
        self.ring.close()
