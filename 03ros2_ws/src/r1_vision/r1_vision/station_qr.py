"""Per-exposure QR votes for a stationary arm and a moving search.

The display node intentionally remembers a previously confirmed task. Its
counters cannot identify *which* code was just decoded. This reader lives
only in the station_qr mode. No display latch is read or written.
"""
from __future__ import annotations

import re
import time
from collections import deque

import cv2
import numpy as np


def decode_factory():
    """Use the same ZXing / OpenCV backends as the ordinary scanner."""
    try:
        import zxingcpp as zx
        qr_format = zx.BarcodeFormat.QRCode
    except (ImportError, AttributeError):
        zx = None
    fallback = cv2.QRCodeDetector()

    def decode(image):
        if zx is not None:
            try:
                values = {str(x.text).strip() for x in zx.read_barcodes(image, formats=qr_format)}
                if len(values) > 1:
                    return "", "ambiguous"
                if values:
                    return next(iter(values)), "zxing"
            except (ValueError, TypeError, RuntimeError):
                pass
        try:
            text, _, _ = fallback.detectAndDecode(image)
        except cv2.error:
            text = ""
        return str(text or "").strip(), "opencv"

    return decode


class FrameVotes:
    def __init__(self, now_ns, decode=None):
        self.decode = decode or decode_factory()
        self.now_ns = now_ns
        self.last_ns = now_ns()
        self.scans = self.hits = 0
        self.recent = deque(maxlen=3)

    def process(self, image, out):
        stamp = image.header.stamp
        ns = int(stamp.sec)*1_000_000_000 + int(stamp.nanosec)
        if not (ns > self.last_ns and 0 <= self.now_ns()-ns < 600_000_000):
            return None
        # At most 18 Hz. Keep the latest exposure, never a camera backlog.
        if self.scans and ns-self.last_ns < 55_000_000:
            return None
        self.last_ns = ns
        start = time.monotonic()
        try:
            grey = cv2.imdecode(np.frombuffer(bytes(image.data), np.uint8), cv2.IMREAD_GRAYSCALE)
        except (cv2.error, ValueError):
            grey = None
        if grey is None or grey.size == 0:
            self.recent.clear()
            return None
        text, backend = self.decode(grey)
        if not 0 <= self.now_ns()-ns < 600_000_000:
            self.recent.clear()
            return None
        self.scans += 1
        if not re.fullmatch(r"[1-6]{3}\+[1-3]{3}\+[1-6]{3}\+[1-3]{3}", text):
            text = ""
        if not text or (self.recent and self.recent[-1][1] != text):
            self.recent.clear()
        if text:
            self.hits += 1
            self.recent.append((ns, text))
            for i, value in enumerate(text.split("+"), 1):
                setattr(out, "group"+str(i), [int(v) for v in value])
        out.header = image.header
        out.scans, out.hits = self.scans, self.hits
        out.text = text
        out.latched = False
        out.decoder = backend
        out.confirmed = (len(self.recent) == 3 and self.now_ns()-self.recent[0][0] < 600_000_000)
        out.decode_ms = (time.monotonic()-start)*1000.
        # Header already carries the exposure time. No reuse of older decodes.
        out.age_s = 0. if text else -1.
        return out


class StationQR:
    def __init__(self, node, qos, image_type, result_type, publisher):
        self.node = node
        self.qos = qos
        self.image_type = image_type
        self.result_type = result_type
        self.publisher = publisher
        self.reader = self.sub = None

    def activate(self, enabled):
        if enabled:
            self.reader = FrameVotes(lambda: self.node.get_clock().now().nanoseconds)
            if self.sub is None:
                self.sub = self.node.create_subscription(
                    self.image_type, "/r1/camera/qr/image/compressed", self.receive, self.qos)
        else:
            self.reader = None
            if self.sub is not None:
                self.node.destroy_subscription(self.sub)
                self.sub = None

    def receive(self, image):
        reader = self.reader
        if reader is not None:
            msg = reader.process(image, self.result_type())
            if msg is not None and self.reader is reader:
                self.publisher.publish(msg)
