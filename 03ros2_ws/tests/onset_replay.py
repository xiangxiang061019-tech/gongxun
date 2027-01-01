"""Independent indexer, V6 short drop, actual MJPEG pixels, interlock and v2 STOP.

Timing is a virtual budget from a physical motion onset to serial submission.
Host kernel timings and slower delivery sensitivity are reported separately.
"""

from concurrent.futures import ProcessPoolExecutor
from itertools import product
import csv
import os
import ctypes as ct
import hashlib
from functools import lru_cache
from pathlib import Path
import time

import cv2
import numpy as np
from indexed_sensor import H, IDS, vertical, fixture
from r1_base.link import TickClock, Link
from r1_base.protocol import Stream
from r1_vision.local_frames import FrameView
from r1_vision.motion_guard import Onset
from r1_vision.optics_undistort import IDENTITY, Optics
from r1_vision.top_motion import TopMotion
from r1_vision.wrist_frames import WindowFrames, native_reader
from r1_vision.turbo import DirectMJPEG

# Exposure centre -> decoded pixels; pixel analysis + serial enqueue.
# Neither value is a measured camera or scheduler guarantee.
DELIVERY_NS = 1_700_000
CHECK_NS = 300_000
BASE = 550_000_000_000


@lru_cache(maxsize=1)
def decoder():
    path = os.environ.get("R1_TEST_TURBOJPEG")
    result = DirectMJPEG(library=ct.CDLL(str(Path(path).resolve(strict=True))) if path else None)
    if path and not result.handle:
        raise RuntimeError("无法打开指定的 TurboJPEG")
    return result


def decode(jpeg, image):
    lib = decoder()
    if not lib.handle:
        return cv2.imdecode(jpeg, cv2.IMREAD_COLOR)
    assert lib.decode(jpeg, image)
    return image


def camera(s, z):
    c = complex(s.u, s.v)
    depth = H + z + 18 - 134.0 - (z - 6) - 60.0
    a = s.f / depth
    return TopMotion(IDENTITY, c, c + 20j * a, 15 * a, 1 + 0j, 60, depth)


def one_group(key):
    cid, z, start, finite = key
    half_ns = 2_000_000 if finite else 0
    delivery = half_ns + 1_000_000 if finite else DELIVERY_NS
    cv2.setNumThreads(1)
    target = np.empty((720, 1280, 3), dtype=np.uint8)
    duration, at = vertical(z)
    assert 0.18 <= duration <= 0.25 and abs(at(0) - z - 18) < 0.01 and abs(at(duration) - z) < 0.01
    rows = []
    for index in range(start, start + 10):
        still = {}
        for sign in (0, -1, 1):
            s = fixture(index, cid, sign, z)
            if finite:
                s.orbit = 100.0  # Ø200 mm indexed turntable
            onset = (2 + index % 8 + (index + 0.5) * 0.01) / 60
            if sign:
                s.start = onset
            stop = []
            clock = TickClock()
            parser = Stream()

            def enqueue(data):
                (cmd,) = parser.feed(data, now)
                assert (
                    cmd.name == "ARM_CMD"
                    and cmd.fields()["cmd"] == 4
                    and cmd.fields()["axis_or_param"] == 0
                )
                stop.append(now + CHECK_NS)

            link = Link(writer=enqueue)
            tracker = camera(s, z)
            rect = tracker.window()
            live = WindowFrames(tracker, rect) if native_reader() else None
            detector = Onset(tracker, clock.tick_at, link.stop_arm)
            tick = -5
            for j in range(-3, 15):
                t = j / 60.0
                # Independently programmed shutter grid. No future motion
                # parameters or encoder truth are passed into the veto.
                center = BASE + round(t * 1e9)
                exposure = center - half_ns
                now = center + delivery
                while BASE + tick * 20_000_000 + 2_400_000 <= now:
                    clock.update(
                        (0xFFFFFFC0 + tick * 20) & 0xFFFFFFFF, BASE + tick * 20_000_000 + 2_400_000
                    )
                    tick += 1
                # The three trials have identical light and noise until onset.
                # Reuse the encoded bytes and resume the exact PRNG stream.
                if sign and t + half_ns * 1.0e-9 <= onset:
                    jpg, state = still[j]
                    s.rng.bit_generator.state = state
                else:
                    jpg = s.jpeg(t, at(max(0.0, t)), descent=at if finite else None)
                    if not sign:
                        still[j] = jpg, s.rng.bit_generator.state
                payload = jpg.tobytes() if live else None
                begin = time.perf_counter_ns()
                if live:
                    live.offer((payload, exposure, now, "soe"))
                    with live.latest(j + 3, 0) as view:
                        decoded = time.perf_counter_ns()
                        hit = detector.process(view, now)
                else:
                    img = decode(jpg, target)
                    decoded = time.perf_counter_ns()
                    view = FrameView(j + 4, exposure, now, "soe", img)
                    hit = detector.process(view, now)
                end = time.perf_counter_ns()
                if hit:
                    assert hit.reason in ("顶缘切向运动", "底缘切向运动"), (key, index, hit)
                    break
            if sign:
                assert len(stop) == 1 and t + half_ns * 1.0e-9 >= onset, (
                    key,
                    index,
                    sign,
                    t,
                    onset,
                    detector.trigger,
                )
                sample = (center - BASE - round(onset * 1e9)) / 1e6
                total = (stop[0] - BASE - round(onset * 1e9)) / 1e6
                assert 0 < total and (finite or total <= 22), (cid, z, sign, index, total)
                cause = hit.reason
            else:
                assert not stop, (key, index, detector.trigger)
                sample = total = cause = ""
            rows.append(
                (
                    cid,
                    z,
                    index,
                    sign,
                    detector.samples,
                    detector.tick,
                    detector.tangent,
                    detector.bottom,
                    cause,
                    sample,
                    total,
                    decoded - begin,
                    end - decoded,
                )
            )
    return rows


def decoder_regression():
    """Replay exactly the same stationary MJPEG bytes through both IDCT modes.

    Use a separate library handle for the historical control. Never alter the
    camera or timing decoder. No specific failure count on other lib versions.
    """
    precise = decoder()
    if not precise.handle:
        return {"available": False}
    alt = DirectMJPEG(library=ct.CDLL(precise.lib._name))
    assert alt.handle
    fast = alt.lib.tjDecompress2

    def historical(*args):
        assert args[-1] == 0
        return fast(*args[:-1], 256 | 2048)  # fast upsampling and fast DCT

    alt.lib.tjDecompress2 = historical
    rows = []
    worst = [0, 0]
    window_error = 0
    window_pixels = 0
    target = np.empty((720, 1280, 3), np.uint8)
    try:
        for z in (40.0, 89.98):
            _, at = vertical(z)
            for cid in IDS:
                for index in (0, 2, 5):
                    scene = fixture(index, cid, 0, z)
                    hits = [[], []]
                    guards = [
                        Onset(camera(scene, z), lambda t: 0, lambda h=h: h.append(j)) for h in hits
                    ]
                    tracker = camera(scene, z)
                    window = WindowFrames(tracker, tracker.window()) if native_reader() else None
                    partial = Onset(tracker, lambda t: 0, lambda: None)
                    for j in range(-3, 15):
                        t = j / 60
                        stamp = BASE + round(t * 1e9)
                        now = stamp + DELIVERY_NS
                        jpg = scene.jpeg(t, at(max(0.0, t)))
                        reference = cv2.imdecode(jpg, cv2.IMREAD_COLOR)
                        for k, dec in enumerate((precise, alt)):
                            assert dec.decode(jpg, target)
                            worst[k] = max(worst[k], int(cv2.norm(target, reference, cv2.NORM_INF)))
                            guards[k].process(FrameView(j + 4, stamp, now, "soe", target), now)
                        if window:
                            window.offer((jpg.tobytes(), stamp, now, "soe"))
                            with window.latest(j + 3, 0) as v:
                                x, y = v.origin
                                h, w = v.bgr.shape[:2]
                                window_pixels += h * w
                                window_error = max(
                                    window_error,
                                    int(cv2.norm(v.bgr, reference[y : y + h, x : x + w], cv2.NORM_INF)),
                                )
                                assert not partial.process(v, now)
                                assert (
                                    partial.tangent == guards[0].tangent
                                    and partial.bottom == guards[0].bottom
                                )
                    assert not hits[0], (cid, z, index, guards[0].trigger)
                    if hits[1]:
                        rows.append([cid, z, index, hits[1][0], guards[1].trigger.reason])
    finally:
        alt.close()
    assert window_error == 0
    count = 2 * len(IDS) * 3
    return dict(
        available=True,
        stationary_trials=count,
        frames=count * 18,
        max_channel_error=worst,
        window_pixels=window_pixels,
        window_max_error=window_error if window_pixels else None,
        stops_precise=0,
        stops_fast=len(rows),
        control_events=rows,
    )


def benchmark(folder=None):
    cv2.setNumThreads(1)
    times = []
    both = []
    for cid in IDS:
        s = fixture(37, cid, 1, 40.0)
        bgr = decode(s.jpeg(0, 58.0), np.empty((720, 1280, 3), np.uint8))
        model = camera(s, 40.0)
        # Also exercise the Brown path, which costs more than an identity map.
        lens = Optics(
            [[710, 0, s.u], [0, 710, s.v], [0, 0, 1]], [-0.02, 0.02, 0.0, 0.0, 0.0], size=(1280, 720)
        )
        model = TopMotion(lens, complex(s.u, s.v), complex(*model.p), model.radius, 1 + 0j, 60, 203.62)
        for j in range(520):
            a = time.perf_counter_ns()
            assert model.sample(bgr) is not None
            b = time.perf_counter_ns()
            model.chord(bgr)
            c = time.perf_counter_ns()
            if j >= 20:
                times.append((b - a) / 1_000_000)
                both.append((c - a) / 1_000_000)

    def report(x):
        return dict(
            zip(["p50", "p95", "p99", "max"], map(float, np.percentile(x, [50, 95, 99, 100]))),
            over_150us=sum(v >= 0.15 for v in x),
            calls=len(x),
        )

    if folder is not None:
        with (Path(folder) / "kernel-timing.csv").open("w", newline="") as f:
            out = csv.writer(f)
            out.writerow(("color", "call", "narrow_ns", "with_chord_ns"))
            out.writerows(
                (IDS[j // 500], j % 500, round(a * 1e6), round(b * 1e6))
                for j, (a, b) in enumerate(zip(times, both))
            )
    return {"narrow_ms": report(times), "both_ms": report(both)}


def run(folder, workers=4, finite=False, neon=None):
    opts = {}
    if neon:
        from neon_checks import install

        opts = {"initializer": install, "initargs": (str(neon),)}
    rows = []
    keys = list(product(IDS, (40.0, 89.98), range(0, 100, 10), (finite,)))
    if workers > 1 or neon:
        with ProcessPoolExecutor(workers, **opts) as pool:
            for group in pool.map(one_group, keys):
                rows.extend(group)
    else:
        for key in keys:
            rows.extend(one_group(key))
    name = "onset" + ("_4ms" if finite else "") + ("_neon" if neon else "") + ".csv"
    with (Path(folder) / name).open("w", newline="", encoding="utf8") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(
            (
                "color",
                "z",
                "phase",
                "sign",
                "frames",
                "tick_ms",
                "top",
                "bottom",
                "reason",
                "to_center_ms",
                "to_submit_ms",
            )
        )
        writer.writerows(r[:11] for r in rows)
    motion = [r for r in rows if r[3]]
    assert len(rows) == 3600 and len(motion) == 2400
    delays = np.array([r[10] for r in motion])
    extra = {}
    if not neon and not finite:
        extra["control"] = decoder_regression()
    if not neon:
        with (Path(folder) / "wall.csv").open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(("color", "z", "phase", "sign", "to_center_ms", "decode_ns", "process_ns"))
            writer.writerows((*r[:4], r[9], r[11], r[12]) for r in motion)
        # Keep wall time independent of the modeled 0.30 ms analysis budget.
        # Even this projection excludes transmission from the actual device,
        # USB queues, wakeups, and the physical port. No outliers removed.
        wall = np.array([[r[9], r[11] / 1e6, r[12] / 1e6] for r in motion])

        def describe(v):
            return dict(zip(("median", "p99", "max"), map(float, np.percentile(v, [50, 99, 100]))))

        projection = wall.sum(axis=1) + (2.0 if finite else 0.0)
        extra["wall"] = dict(
            trigger_frames=len(motion),
            decode_ms=describe(wall[:, 1]),
            process_ms=describe(wall[:, 2]),
            model_plus_cpu_ms=describe(projection),
            within22=int((projection <= 22).sum()),
            misses=int((projection > 22).sum()),
            usb_included=False,
            queue_included=False,
        )
    lib = os.environ.get("R1_TEST_TURBOJPEG")
    if lib:
        extra["decoder_sha256"] = hashlib.sha256(Path(lib).read_bytes()).hexdigest()
    sdk = os.environ.get("R1_TEST_JPEG_SDK")
    if sdk and native_reader():
        extra["jpeg_static_sha256"] = hashlib.sha256(
            (Path(sdk) / "lib/libjpeg.a").read_bytes()
        ).hexdigest()
    delivery = 3.0 if finite else DELIVERY_NS / 1e6
    budget = delivery + CHECK_NS / 1e6
    return dict(
        motion=2400,
        decoder="libjpeg-turbo partial ISLOW"
        if native_reader()
        else "DirectMJPEG TurboJPEG flags=0"
        if decoder().handle
        else "OpenCV (no TurboJPEG on host)",
        **extra,
        quiet=1200,
        false_stops=0,
        shutter_phases=100,
        delivery_ms=delivery,
        shutter_ms=4 if finite else 0,
        orbit_mm=100 if finite else "holdout",
        kernel="AArch64 NEON / Unicorn" if neon else "host",
        csv=name,
        check_ms=CHECK_NS / 1e6,
        passing=int((delays <= 22).sum()),
        median=float(np.median(delays)),
        p99=float(np.percentile(delays, 99)),
        maximum=float(delays.max()),
        max_sample=max(r[9] for r in motion),
        sensitivity={
            str(d): dict(
                passing=int((delays - budget + d <= 22).sum()), peak_ms=float(delays.max() - budget + d)
            )
            for d in (2.0, 2.3, 2.8, 3.0, 3.3, 4.0, 5.3, 6.0, 9.0)
            if not finite or d >= 2.3
        },
        available_after_center_ms=22.0 - max(r[9] for r in motion),
    )
