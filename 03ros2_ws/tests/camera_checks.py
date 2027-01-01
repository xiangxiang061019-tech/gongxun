import os
import struct
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path
import cv2
import numpy as np

from r1_vision.camera import Camera
from r1_vision.local_frames import FrameRing
from r1_vision.v4l2_capture import exposure
from r1_vision.controls import apply, profile


class CaptureStub:
    active = 0

    def __init__(self, frame, fault):
        self.frame = frame
        self.paused = threading.Event()
        self.status = {}
        self.can_fast = True
        self.timestamp_source = "soe"
        self.buffers = [0] * 4

    def probe(self, path):
        assert self.active == 1

    def pause(self, value):
        self.paused.set() if value else self.paused.clear()

    def verify(self, write=False):
        self.status = {"exposure_locked": True, "wb_locked": True}
        return self.status

    def open(self, path, w, h, fps):
        CaptureStub.active += 1
        assert CaptureStub.active == 1
        self.size = (h, w)
        self.verify(True)

    def emit(self):
        assert not self.paused.is_set()
        img = np.full((*self.size, 3), 82, np.uint8)
        data = cv2.imencode(".jpg", img)[1].tobytes()
        t = time.monotonic_ns()
        self.frame(data, t, t + 1, "soe")

    def close(self):
        CaptureStub.active -= 1


def child(path):
    ring = FrameRing(path)
    with ring.latest() as view:
        print("held", view.seq, flush=True)
        sys.stdin.readline()
        os._exit(17)  # no finally block, no ring.close()


def protected_view(cam):
    from r1_vision.top_motion import TopMotion
    from r1_vision.optics_undistort import IDENTITY, Optics
    from r1_vision.wrist_frames import native_reader
    from r1_vision.motion_guard import DescentWatch, Onset

    def tracker(radius=46, lens=IDENTITY):
        return TopMotion(lens, 640 + 360j, 623 + 418j, radius, 1 + 0j, 60, 208)

    def refused(fn, error=RuntimeError):
        try:
            fn()
        except error:
            return
        raise AssertionError("应拒绝无效切换或坏帧")

    with cam.descent_stream(tracker(180)) as ring:
        assert ring is cam.ring
        refused(lambda: cam.set_mode("work"))
    read = native_reader()
    if read is None:
        return dict(available=False)
    rng = np.random.default_rng(10)
    image = rng.integers(0, 256, (720, 1280, 3), dtype=np.uint8)

    def encode(img=image, opts=()):
        ok, buf = cv2.imencode(".jpg", img, list(opts))
        assert ok
        return buf.tobytes()

    jpeg = encode()
    root = cam.ring.seq
    variants = [jpeg, jpeg + bytes(8)]
    for sampling in ("420", "422", "444"):
        value = getattr(cv2, "IMWRITE_JPEG_SAMPLING_FACTOR_" + sampling, None)
        if value is not None:
            variants.append(encode(opts=[cv2.IMWRITE_JPEG_SAMPLING_FACTOR, value]))
    lens = Optics(
        [[710, 0, 640], [0, 710, 360], [0, 0, 1]], [-0.04, 0.017, 0.005, 0.001, 0.002], size=(1280, 720)
    )
    old = cam.drops
    with cam.descent_stream(tracker(lens=lens)) as stream:
        assert stream is not cam.ring and cam.diagnostics()["wrist_window"]
        refused(lambda: cam.set_mode("work"))
        refused(lambda: cam.descent_stream(tracker()).__enter__())
        for pair, data in enumerate(variants):
            s = time.monotonic_ns()
            cam.cap.frame(data, s - 1, s, "soe")
            cam.cap.frame(data, s, s + 1, "soe")
            with stream.latest() as v:
                x, y = v.origin
                h, w = v.bgr.shape[:2]
                assert v.exposure_ns == s and v.seq == (pair + 1) * 2 and not v.bgr.flags.writeable
                full = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
                assert np.array_equal(full[y : y + h, x : x + w], v.bgr)
                assert cam.ring.seq == root and cam.diagnostics()["wrist_age_ms"] >= 0
        refused(lambda: stream.latest(stream.seq, 0).__enter__(), TimeoutError)
        for broken in (
            jpeg[:-3],
            jpeg[:300] + b"\xff\xd9",
            encode(image[:180]),
            encode(image[:, :, 0]),
            encode(opts=[cv2.IMWRITE_JPEG_PROGRESSIVE, 1]),
        ):
            cam.cap.frame(broken, s, s + 1, "soe")
            refused(lambda: stream.latest().__enter__(), ValueError)
        assert not read(jpeg, len(jpeg), stream.ptr, stream.raw.nbytes - 1, *stream.rect)
        assert not read(jpeg, len(jpeg), stream.ptr, stream.raw.nbytes, 1, 32, 320, 320)
        assert not read(jpeg, len(jpeg), stream.ptr, stream.raw.nbytes, 1152, 0, 320, 320)
        # A live viewer must still get an intact full BGR image.
        with cam.condition:
            cam.clients += 1
        try:
            cam.cap.frame(jpeg, s + 1, s + 2, "soe")
            with stream.latest() as v, cam.ring.latest(root, timeout=2) as pub:
                assert pub.bgr.shape == image.shape and pub.origin == (0, 0)
                assert v.seq > 0 and v.origin != (0, 0) and pub.exposure_ns == v.exposure_ns
        finally:
            with cam.condition:
                cam.clients -= 1
    assert stream.closed and not cam.protected and not cam.priority and cam.drops - old == len(variants)
    # A decode failure during the guard MUST submit a STOP exactly once.
    m = tracker()
    with cam.descent_stream(m) as live:
        stops = []
        trigger = Onset(m, lambda t: 0, lambda: stops.append(1))

        class FirstBad:
            seq = 0

            def latest(self, last, timeout):
                cam.cap.frame(jpeg[:-3], s, s + 1, "soe")
                return live.latest(last, timeout)

        watch = DescentWatch(FirstBad(), trigger)
        refused(watch.__enter__, InterruptedError)
        watch.worker.join(0.3)
        assert stops == [1] and not watch.worker.is_alive() and "局部解码失败" in watch.error
        stops.clear()
        trigger = Onset(m, lambda t: 0, lambda: stops.append(1))
        cam.cap.frame(jpeg, s, s + 1, "soe")
        # Invalid origin is rejected before sampling or command submission.
        from dataclasses import replace

        with live.latest() as view:
            bad = replace(view, origin=(0, 0))
            trigger.process(bad, s + 1)
            trigger.process(view, s + 1)
        assert stops == [1] and trigger.samples == 0
    return dict(
        available=True,
        window_variants=len(variants),
        malformed=5,
        bounds=3,
        independent_preview=True,
        mode_locked=True,
        one_stop=True,
    )


def checks(tmp):
    p = Path(tmp) / "buffer"
    ring = FrameRing(p, create=True)
    t = 9867113456123543

    def put(value):
        def fill(img):
            img[:] = value
            return True

        return ring.publish(160, 90, t + value, t + value + 10, "soe", fill)

    assert put(1)
    try:
        with ring.latest() as v:
            assert not v.bgr.flags.writeable and v.exposure_ns == t + 1
            assert put(2) and np.all(v.bgr == 1)
            raise RuntimeError("simulated detector exit")
    except RuntimeError:
        pass
    assert put(3)
    env = os.environ.copy()
    env["PYTHONPATH"] = os.pathsep.join(map(str, sys.path))
    with subprocess.Popen(
        [sys.executable, __file__, "child", str(p)],
        stdout=subprocess.PIPE,
        stdin=subprocess.PIPE,
        env=env,
        text=True,
    ) as proc:
        try:
            assert proc.stdout.readline().strip() == "held 3"
            assert put(4)
            with ring.latest() as live:
                assert put(5) and not put(6) and np.all(live.bgr == 4)
                proc.stdin.write("exit\n")
                proc.stdin.flush()
                assert proc.wait(5) == 17
                assert put(7) and ring.seq == 6
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait()
    assert not ring.publish(160, 90, t, t, "soe", lambda x: False)
    with ring.latest() as v:
        assert v.seq == 6 and np.all(v.bgr == 7)

    def produce():
        time.sleep(0.02)
        assert put(99)

    worker = threading.Thread(target=produce)
    worker.start()
    start = time.monotonic()
    with ring.latest(6, 0.8) as v:
        assert v.bgr[0, 0, 0] == 99
    worker.join()
    wait = (time.monotonic() - start) * 1000
    ring.close()
    meta = bytearray(88)
    struct.pack_into("<qq", meta, 24, 5400, 123456)
    ns = 5400123456000
    for flags, tag in ((0x12000, "soe"), (0x2000, "eof"), (0, "dequeue")):
        struct.pack_into("<I", meta, 12, flags)
        assert exposure(meta, ns + 5) == (ns if flags else ns + 5, tag)
    controls = {}

    def ctl(cmd, buf):
        idx, value = struct.unpack("<Ii", buf)
        if cmd == 28:
            controls[idx] = value
        return struct.pack("<Ii", idx, controls[idx])

    target = profile(40, 4600, 4)
    assert apply(ctl, target, write=True)["exposure_locked"]
    target["gain"] = 9
    assert not apply(ctl, target, write=False)["exposure_locked"]
    cam = Camera("main", folder=tmp, capture=CaptureStub)
    try:
        cam.set_mode("work")
        threads = [
            threading.Thread(target=cam.set_mode, args=(m,)) for m in ("index", "work", "index") * 4
        ]
        for th in threads:
            th.start()
        for th in threads:
            th.join()
        cam.set_mode("index")
        cam.cap.emit()
        with cam.ring.latest(timeout=0.8) as view:
            assert view.bgr.shape == (720, 1280, 3) and view.bgr[2, 2, 1] == 82
        assert cam.diagnostics()["encoded"] == 0
        preview = cam.mjpeg()
        th = threading.Thread(target=lambda: (time.sleep(0.03), cam.cap.emit()))
        th.start()
        assert next(preview)[:2] == bytes([255, 216])
        preview.close()
        th.join()
        assert cam.clients == 0 and cam.encoded == 1
        wrist = protected_view(cam)
        # Survive the former 2.5 s idle threshold without a mode request.
        time.sleep(2.55)
        assert cam.mode == "index" and cam.encoded == 1
    finally:
        cam.close()
    cam = Camera("qr", folder=tmp, capture=CaptureStub)
    try:
        cam.set_mode("qr")
        assert cam.cap.paused.is_set()
        with cam.acquire():
            with cam.acquire():
                cam.retry_exposure()
                assert not cam.cap.paused.is_set()
            assert not cam.cap.paused.is_set()
        assert cam.cap.paused.is_set()
    finally:
        cam.close()
    return dict(
        wrist=wrist,
        crashed_reader_recovered=True,
        wait_ms=wait,
        concurrent_switches=12,
        no_client_encodes=0,
        one_client_encodes=1,
        qr_default_paused=True,
        wait_implementation="OFD+futex" if os.name != "nt" else "Windows byte lock+condition",
    )


def run():
    with tempfile.TemporaryDirectory() as d:
        return checks(d)


if __name__ == "__main__":
    if len(sys.argv) > 1:
        child(sys.argv[2])
    else:
        print(run())
