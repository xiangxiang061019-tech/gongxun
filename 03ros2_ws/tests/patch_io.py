"""Check deferred unmapping, wake-up edges, camera enumeration and HTTP streaming."""

from contextlib import contextmanager
import errno
from http.client import HTTPConnection
import json
import os
import sys
import threading
import time
from types import SimpleNamespace as NS
from unittest.mock import patch

from camera_checks import CaptureStub
from r1_base.local_api import LocalHandler
from http.server import ThreadingHTTPServer
from r1_ui.web_server import Web
from r1_vision.camera import Camera
from r1_vision.local_frames import FrameRing
from r1_vision import v4l2_capture as driver


def ring_close(folder):
    path = folder / "wake.bgr"
    ring = FrameRing(path, create=True)
    assert ring.publish(80, 50, 10, 11, "soe", lambda a: a.fill(27) is None)
    other = FrameRing(path)
    count = 6
    ready = threading.Barrier(count + 1)
    wakes = []
    errors = []
    wait = threading.Event()

    def reader(source):
        try:
            ready.wait(timeout=4.0)
            with source.latest(1, 5.0):
                raise AssertionError("reader obtained a phantom frame")
        except TimeoutError:
            wakes.append(time.monotonic_ns())
        except BaseException as exc:
            errors.append(str(exc))

    pool = [threading.Thread(target=reader, args=(ring if i % 2 else other,)) for i in range(count)]
    with ring.latest() as frame:
        for thread in pool:
            thread.start()
        ready.wait(timeout=4.0)
        deadline = time.monotonic() + 1.0
        while (ring.users + other.users < count + 1) and time.monotonic() < deadline:
            wait.wait(0.002)
        assert ring.users + other.users == count + 1
        start = time.monotonic_ns()
        ring.close()
        elapsed = (time.monotonic_ns() - start) / 1e6
        assert not ring.buf.closed and frame.bgr.mean() == 27
        for thread in pool:
            thread.join(1.0)
        assert not errors and len(wakes) == count and all(not th.is_alive() for th in pool), errors
        assert ring.users == 1 and other.users == 0
    assert ring.buf.closed and not ring.users
    ring.close()
    other.close()
    assert other.buf.closed
    tail_ms = (max(wakes) - start) / 1e6
    assert max(tail_ms, elapsed) < 500.0, (tail_ms, elapsed)

    # Hold the reader exactly between its generation check and FUTEX_WAIT.
    # A wake without changing the predicate would be lost in this interval.
    reader_ring = FrameRing(folder / "gap.bgr", create=True)
    asleep, resume, done = threading.Event(), threading.Event(), threading.Event()
    original = reader_ring._sleep

    def delayed(word, ns):
        asleep.set()
        assert resume.wait(2)
        return original(word, ns)

    def interleaving():
        try:
            with reader_ring.latest(0, 4.0):
                raise AssertionError("unexpected publication")
        except TimeoutError:
            done.set()

    reader_ring._sleep = delayed
    worker = threading.Thread(target=interleaving)
    worker.start()
    assert asleep.wait(1)
    reader_ring.close()
    assert reader_ring.closed and not reader_ring.buf.closed
    resume.set()
    worker.join(1.0)
    assert done.is_set() and reader_ring.buf.closed and not worker.is_alive()

    # A stopped subscriber must not tear down the publisher. Closing during
    # a decoder write must leave the mapped pixels alive until fill returns.
    src = FrameRing(folder / "write.bgr", create=True)
    subscriber = FrameRing(src.path)
    subscriber.close()
    assert src.publish(80, 50, 1, 2, "soe", lambda a: a.fill(19) is None)
    with src.latest() as live:
        assert live.bgr.mean() == 19
    started, release = threading.Event(), threading.Event()

    def fill(arr):
        started.set()
        assert release.wait(2)
        arr.fill(39)
        return True

    writes = []
    writer = threading.Thread(target=lambda: writes.append(src.publish(80, 50, 2, 3, "soe", fill)))
    writer.start()
    assert started.wait(1)
    src.close()
    assert not src.buf.closed
    release.set()
    writer.join(1)
    assert not writer.is_alive() and writes == [True] and src.buf.closed
    return dict(
        waiters=count,
        close_ms=elapsed,
        max_wakeup_ms=tail_ms,
        late_wait=True,
        deferred_reader=True,
        deferred_writer=True,
        primitive="OFD+futex" if os.name != "nt" else "Windows condition",
    )


def usb(folder):
    binding = NS(rdev=123, error=None, removed=False, probes=0, opens=0, closed=0)

    def stat(path):
        assert path == "/dev/video-node"
        if binding.removed:
            raise FileNotFoundError(path)
        return NS(st_rdev=binding.rdev)

    def ioctl(fd, cmd, buf, mutable):
        assert fd == 71 and cmd == 0x80685600 and len(buf) == 104 and mutable
        binding.probes += 1
        if binding.error:
            code, binding.error = binding.error, None
            raise OSError(code, "simulated stale camera")

    class Stub(CaptureStub):
        probe = driver.Capture.probe

        def open(self, path, *args):
            self.device = stat("/dev/video-node").st_rdev
            self.fd = 71
            binding.opens += 1
            super().open(path, *args)

        def close(self):
            binding.closed += 1
            super().close()

    def realpath(path):
        assert path == "/mock/by-path"
        return "/dev/video-node"

    api = NS(path=NS(realpath=realpath), stat=stat)
    cam = Camera("qr", "/mock/by-path", folder=folder, capture=Stub)
    try:
        with patch.object(driver, "os", api), patch.dict(sys.modules, {"fcntl": NS(ioctl=ioctl)}):
            cam.reconnect()
            assert cam.cap.paused.is_set()
            cam.reconnect()
            assert binding.probes == 1 and binding.opens == 1
            binding.rdev += 1
            cam.reconnect()
            assert cam.cap.device == binding.rdev and binding.opens == 2 and cam.cap.paused.is_set()
            binding.error = errno.ENODEV
            with cam.acquire():
                assert binding.opens == 3 and not cam.cap.paused.is_set() and cam.holds == 1
            assert cam.cap.paused.is_set() and not cam.holds
            binding.error = errno.EIO
            cam.reconnect()
            assert binding.opens == 4 and cam.cap.paused.is_set()
            binding.rdev += 1
            with cam.acquire():
                assert cam.cap.device == binding.rdev and binding.opens == 5
            binding.removed = True
            try:
                with cam.acquire():
                    raise AssertionError("acquired an unplugged camera")
            except FileNotFoundError:
                pass
            assert cam.cap is None and cam.error and not cam.holds
            binding.removed = False
            cam.reconnect()
            assert binding.opens == 6 and not cam.error and cam.cap.paused.is_set()
            assert cam.clients == 0 and cam.encoded == 0
    finally:
        cam.close()
    assert binding.opens == binding.closed and not CaptureStub.active
    return dict(
        opens=binding.opens,
        closes=binding.closed,
        querycap=binding.probes,
        same_node_errors=["ENODEV", "EIO"],
        remapped=2,
        removed_recovered=True,
    )


def previews(folder):
    cam = Camera("main", folder=folder, capture=CaptureStub)
    readers = []
    errors = []
    ready = threading.Event()
    arrived = []

    def client():
        view = cam.mjpeg()
        try:
            assert next(view).startswith(bytes([255, 216]))
            arrived.append(1)
            ready.wait(3)
        except Exception as exc:
            errors.append(repr(exc))
        finally:
            view.close()

    try:
        cam.set_mode("work")
        for _ in range(4):
            th = threading.Thread(target=client)
            readers.append(th)
            th.start()
        deadline = time.monotonic() + 3.0
        while len(arrived) != len(readers) and time.monotonic() < deadline:
            cam.cap.emit()
            time.sleep(0.025)
        assert cam.clients == len(arrived) == 4, (cam.clients, arrived, errors)
    finally:
        ready.set()
        for th in readers:
            th.join(3)
        cam.close()
    assert not cam.holds and not cam.clients and not errors, errors
    assert not any(th.is_alive() for th in readers)
    return dict(simultaneous=4, remaining=cam.clients, holds=cam.holds)


def streams(folder):
    class Demo:
        live = False

        def mjpeg(self):
            if not self.live:
                raise ConnectionError("相机未连接")
            yield b"\xff\xd8test\xff\xd9"

    cam = Demo()
    inner = ThreadingHTTPServer(("127.0.0.1", 0), LocalHandler)
    worker = threading.Thread(target=inner.serve_forever, daemon=True)
    inner.owner = NS(cameras=dict(main=cam, qr=cam))
    worker.start()

    @contextmanager
    def call(endpoint):
        conn = HTTPConnection(*inner.server_address, timeout=2.5)
        try:
            conn.request("GET", endpoint)
            with conn.getresponse() as response:
                yield response
        finally:
            conn.close()

    public = Web(NS(), ("127.0.0.1", 0), media=call)
    public.serve()
    try:
        codes = []
        for live in (False, True):
            cam.live = live
            for name in ("main", "qr"):
                with call("/stream/" + name) as r:
                    codes.append(r.status)
                    if live:
                        assert b"\xff\xd8test" in r.read()
                    else:
                        assert "相机" in json.load(r)["message"]
                conn = HTTPConnection(*public.server_address, timeout=2.5)
                try:
                    conn.request("GET", "/api/stream/" + name)
                    with conn.getresponse() as r:
                        codes.append(r.status)
                        if live:
                            assert b"\xff\xd8test" in r.read()
                finally:
                    conn.close()
        assert codes == [503] * 4 + [200] * 4, codes
    finally:
        public.close()
        inner.shutdown()
        inner.server_close()
        worker.join(2)
    return dict(offline=codes[:4], online=codes[4:])


def run(folder):
    return dict(
        frames=ring_close(folder), usb=usb(folder), viewers=previews(folder), mjpeg=streams(folder)
    )
