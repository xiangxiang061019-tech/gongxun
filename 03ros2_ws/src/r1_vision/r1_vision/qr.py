"""Single QR path. The camera has already decoded JPEG directly into a BGR slot."""

from __future__ import annotations
from dataclasses import dataclass, replace
import threading
import time

import cv2
import numpy as np
import zxingcpp

from .task_code import parse_task_code


@dataclass(frozen=True)
class Code:
    run_id: int
    revision: int
    exposure_ns: int = 0
    text: str = ""
    confirmed: bool = False
    latched: bool = False
    age_s: float = 0.0
    manual: bool = False

    def aged(self, now_ns):
        return replace(
            self, age_s=max(0.0, (now_ns - self.exposure_ns) * 1e-9) if self.exposure_ns else 0.0
        )


def valid(text):
    if not isinstance(text, str) or len(text) != 15 or not text.isascii():
        return None
    try:
        return parse_task_code(text).raw_code
    except ValueError:
        return None


def has_quirc():
    return any(
        "QUIRC" in line and "YES" in line for line in cv2.getBuildInformation().upper().splitlines()
    )


class Decoder:
    def __init__(self):
        self.finder = cv2.QRCodeDetector()
        self.quirc = has_quirc()

    def _zxing(self, grey):
        return [
            b.text
            for b in zxingcpp.read_barcodes(
                grey, formats=zxingcpp.BarcodeFormat.QRCode, try_rotate=True, try_downscale=True
            )
        ]

    def decode(self, bgr):
        grey = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY) if bgr.ndim == 3 else bgr
        texts = self._zxing(grey)
        if texts:
            return valid(texts[0]) if len(set(texts)) == 1 else None
        # Never enter an OpenCV decoder when QUIRC is missing. Rectification
        # and detection do not require it and share the original grey view.
        k = min(1.0, 760.0 / grey.shape[1])
        preview = (
            cv2.resize(grey, None, fx=k, fy=k, interpolation=cv2.INTER_AREA) if k < 1 else grey
        )
        ok, points = self.finder.detect(preview)
        if not ok or points is None:
            return None
        quad = (points.reshape(4, 2).astype("f") + 0.5) / k - 0.5
        if not np.isfinite(quad).all() or abs(cv2.contourArea(quad)) < 14**2:
            return None
        target = np.array([[48, 48], [431, 48], [431, 431], [48, 431]], np.float32)
        flat = cv2.warpPerspective(
            grey,
            cv2.getPerspectiveTransform(quad, target),
            (480, 480),
            borderMode=cv2.BORDER_CONSTANT,
            borderValue=255,
        )
        texts = self._zxing(flat)
        if not texts and self.quirc:
            try:
                text, _, _ = self.finder.detectAndDecode(flat)
                texts = [text] if text else []
            except cv2.error:
                self.quirc = False
        return valid(texts[0]) if len(set(texts)) == 1 else None


class QrEngine:
    """One owner for the latch. Re-observing a frame never counts as a vote."""

    supports_flyby_options = True

    def __init__(self, run_id=0, *, decoder=None, publish=None):
        self.decoder = decoder or Decoder()
        self.publish = publish or (lambda code: None)
        self.lock = threading.RLock()
        self.code = Code(run_id, 0)
        self.candidate = None
        self.begin_ns = self.last_stamp = 0
        self.manual = False
        self.scanning = False

    def reset(self, run_id, now_ns):
        with self.lock:
            if run_id <= self.code.run_id:
                raise ValueError("run_id 必须单调递增")
            self.scanning = False
            self.candidate = None
            self.begin_ns = self.last_stamp = now_ns
            self.code = Code(run_id, 0)
            self.publish(self.code)

    def begin(self, now_ns, *, manual=False):
        with self.lock:
            if self.scanning or (self.code.latched and not manual):
                raise RuntimeError("扫码任务已启动或已锁存")
            self.begin_ns = self.last_stamp = now_ns
            self.manual = manual
            self.candidate = None
            self.scanning = True

    def offer(self, view, *, now_ns=None):
        with self.lock:
            if not self.scanning or view.exposure_ns <= self.last_stamp:
                return None
            stamp = self.last_stamp = view.exposure_ns
            run, begin = self.code.run_id, self.begin_ns
        text = self.decoder.decode(view.bgr)
        now = time.monotonic_ns() if now_ns is None else now_ns
        with self.lock:
            if (
                not self.scanning
                or run != self.code.run_id
                or begin != self.begin_ns
                or stamp != self.last_stamp
                or not 0 <= now - stamp <= 300_000_000
            ):
                return None
            if not text or not valid(text):
                self.candidate = None
                return None
            if (
                not self.candidate
                or self.candidate[0] != text
                or stamp - self.candidate[1] > 300_000_000
            ):
                self.candidate = (text, stamp)
                return None
            self.code = Code(
                run,
                self.code.revision + 1,
                stamp,
                text,
                True,
                True,
                (now - stamp) * 1e-9,
                self.manual,
            )
            self.scanning = False
            self.publish(self.code)
            return self.code

    def cross(self, run_id):
        """Close voting at the board centre, even during a slow decode."""
        with self.lock:
            if self.code.run_id != run_id:
                raise RuntimeError("扫码局号已改变")
            self.scanning = False
            self.candidate = None
            return (
                parse_task_code(self.code.text)
                if self.code.latched and not self.code.manual
                else None
            )

    def inject(self, text, *, manual=False):
        """Latch a configured task code directly (temporary fallback when QR camera is offline)."""
        clean = valid(text)
        if not clean:
            raise ValueError(f"临时任务码格式无效: {text!r}")
        now = time.monotonic_ns()
        with self.lock:
            self.scanning = False
            self.candidate = None
            self.code = Code(
                self.code.run_id,
                self.code.revision + 1,
                now,
                clean,
                True,
                True,
                0.0,
                manual,
            )
            self.publish(self.code)
        return parse_task_code(clean)

    def scan(self, camera, cancel, *, manual=False, timeout=4.5, retry_now=False, allow_retry=True):
        with camera.acquire():
            start = time.monotonic_ns()
            self.begin(start, manual=manual)
            seq = camera.ring.seq
            changed = False
            try:
                if retry_now:
                    changed = True
                    camera.retry_exposure()
                    seq = camera.ring.seq
                while time.monotonic_ns() - start < timeout * 1e9:
                    if cancel.is_set():
                        raise InterruptedError("扫码已取消")
                    if allow_retry and not changed and time.monotonic_ns() - start > 900_000_000:
                        changed = True
                        camera.retry_exposure()
                        seq = camera.ring.seq
                    try:
                        with camera.ring.latest(seq, 0.18) as view:
                            seq = view.seq
                            code = self.offer(view)
                            if code:
                                return parse_task_code(code.text)
                    except TimeoutError:
                        continue
                raise TimeoutError("未取得两帧一致的合法任务码")
            finally:
                try:
                    if changed and hasattr(camera, "normal_exposure"):
                        camera.normal_exposure()
                finally:
                    with self.lock:
                        self.scanning = False
