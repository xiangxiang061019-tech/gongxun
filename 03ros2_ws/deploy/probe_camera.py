#!/usr/bin/env python3
"""Detached 60 Hz camera-to-STOP probe. No V4L2, USB, UART or live services."""

from __future__ import annotations
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import platform
import struct
import sys
import tempfile
import threading
import time
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from contextlib import nullcontext

from native import ROOT, SRC, TEST, compile_to
from qualify import source_hash

sys.path[:0] = [str(TEST), *(str(SRC / name) for name in ("r1_base", "r1_vision"))]
HALF = 2_000_000
SIGNS = (0, -1, 1)
TIMES = range(-3, 15)


def start(index):
    return (2 + index % 8 + (index + 0.5) * 0.01) / 60


def prepare(args):
    """Render outside the measurement window. Only our own JPEG blocks are replayed."""
    import cv2
    from indexed_sensor import fixture, vertical

    cv2.setNumThreads(1)
    key, path = args
    cid, z, index = key
    _, at = vertical(z)
    onset = start(index)
    still = {}
    with path.open("xb") as f:
        for sign in SIGNS:
            scene = fixture(index, cid, sign, z)
            scene.orbit = 100.0
            if sign:
                scene.start = onset
            for j in TIMES:
                t = j / 60
                if sign and t + 0.002 <= onset:
                    data, scene.rng.bit_generator.state = still[j]
                else:
                    data = scene.jpeg(t, at(max(0.0, t)), descent=at).tobytes()
                    if not sign:
                        still[j] = data, scene.rng.bit_generator.state
                f.write(struct.pack("<I", len(data)))
                f.write(data)
    return path.stat().st_size


def frames(f):
    result = []
    for _ in TIMES:
        (length,) = struct.unpack("<I", f.read(4))
        data = f.read(length)
        if len(data) != length or not data.startswith(bytes.fromhex("ffd8")):
            raise ValueError("无效的测试帧")
        result.append(data)
    return result


def trial(cam, key, sign, images, transport_ns, full_frame):
    from indexed_sensor import fixture
    from onset_replay import camera
    from r1_base.link import Link, TickClock
    from r1_base.protocol import Stream
    from r1_vision.motion_guard import DescentWatch, Onset

    cid, z, index = key
    scene = fixture(index, cid, sign, z)
    scene.orbit = 100.0
    clock = TickClock()
    done = threading.Event()
    wire = []
    visits = []
    failed = []
    trigger_ms = ""
    grid = {}

    def submit(data):
        wire.append((time.monotonic_ns(), data))
        done.set()

    class Observer(Onset):
        def process(self, frame, now_ns):
            visits.append((frame.exposure_ns, frame.dequeue_ns, now_ns))
            result = super().process(frame, now_ns)
            if frame.exposure_ns == last_stamp:
                done.set()
            return result

    link = Link(writer=submit)
    guard = Observer(camera(scene, z), clock.tick_at, link.stop_arm)
    scope = nullcontext(cam.ring) if full_frame else cam.descent_stream(guard.tracker)
    with scope as live:
        if not full_frame and live is cam.ring:
            raise RuntimeError("本次探针需要有效的手腕窗口和原生解码库")
        watch = DescentWatch(live, guard)
        n_drops = cam.drops
        old_busy = cam.ring.dropped
        old_seq = live.seq
        t0 = time.monotonic_ns() + 60_000_000
        event = t0 + round(start(index) * 1e9)
        last_stamp = t0 + round(TIMES[-1] * 1e9 / 60) - HALF

        def feed():
            tick = -6
            try:
                for j, jpg in zip(TIMES, images):
                    center = t0 + round(j * 1e9 / 60)
                    target = center + HALF + transport_ns
                    stamp = center - HALF
                    remaining = target - time.monotonic_ns()
                    if remaining > 0:
                        time.sleep(remaining / 1e9)
                    if done.is_set():
                        return
                    while t0 + tick * 20_000_000 + 2_400_000 <= target:
                        clock.update(
                            (0xFFFFFFC0 + tick * 20) & 0xFFFFFFFF, t0 + tick * 20_000_000 + 2_400_000
                        )
                        tick += 1
                    grid[stamp] = center
                    actual = time.monotonic_ns()
                    cam.cap.frame(jpg, stamp, actual, "soe")
            except BaseException as exc:
                failed.append(exc)
                done.set()

        task = threading.Thread(target=feed, name="replay-source")
        task.start()
        error = ""
        try:
            with watch:
                if not done.wait(0.60):
                    error = "等待超时"
        except (TimeoutError, InterruptedError) as exc:
            error = str(exc)
        finally:
            done.set()
            task.join()
            watch.halt.set()
            watch.worker.join(0.25)
        if failed:
            raise failed[0]
    if watch.worker.is_alive() or cam.error or not cam.worker.is_alive():
        raise RuntimeError(cam.error or "保护线程没有退出")
    if len(wire) > 1:
        raise AssertionError("多次提交 STOP")
    if wire:
        stop, data = wire[0]
        (cmd,) = Stream().feed(data, stop)
        if cmd.name != "ARM_CMD" or cmd.fields()["cmd"] != 4 or cmd.fields()["axis_or_param"] != 0:
            raise AssertionError("STOP 编码错误")
        if sign:
            trigger_ms = (stop - event) / 1e6
    reason = guard.trigger.reason if guard.trigger else ""
    if not wire:
        outcome = (
            "missing" if sign else ("quiet" if not error and len(visits) == len(TIMES) else "incomplete")
        )
    elif not sign:
        outcome = "false_stop"
    elif reason not in ("顶缘切向运动", "底缘切向运动"):
        outcome = "fail_safe"
    elif guard.trigger.exposure_ns + 2 * HALF < event or trigger_ms < 0:
        outcome = "early"
    else:
        outcome = "pass" if trigger_ms <= 22.0 else "late"
    row = dict(
        color=cid,
        z=z,
        phase=index,
        sign=sign,
        outcome=outcome,
        reason=reason or error,
        sent=len(grid),
        observed=len(visits),
        dropped=cam.drops - n_drops,
        stops=len(wire),
        busy=cam.ring.dropped - old_busy,
        seq_delta=live.seq - old_seq,
        watch_error=watch.error,
        center_ns="",
        feed_delay_ns="",
        handoff_ns="",
        decision_ns="",
        latency_ms=trigger_ms,
    )
    if (
        wire
        and visits
        and guard.trigger
        and guard.trigger.exposure_ns == visits[-1][0]
        and reason in ("顶缘切向运动", "底缘切向运动")
    ):
        stamp, actual, entered = visits[-1]
        center = grid[stamp]
        row.update(
            center_ns=center - event if sign else "",
            feed_delay_ns=actual - center - HALF,
            handoff_ns=entered - actual,
            decision_ns=stop - entered,
        )
    return row


def stats(rows):
    import numpy as np
    from collections import Counter

    def describe(values):
        if not values:
            return {}
        return dict(zip(("median", "p99", "maximum"), map(float, np.percentile(values, [50, 99, 100]))))

    motion = [r for r in rows if r["sign"]]
    quiet = [r for r in rows if not r["sign"]]
    measured = [r for r in motion if r["outcome"] in ("pass", "late")]
    return dict(
        trials=len(rows),
        motion=len(motion),
        still=len(quiet),
        within_22=sum(r["outcome"] == "pass" for r in motion),
        quiet_complete=sum(r["outcome"] == "quiet" for r in quiet),
        false_stops=sum(r["stops"] for r in quiet),
        outcomes=dict(Counter(r["outcome"] for r in rows)),
        submitted_frames=sum(r["sent"] for r in rows),
        visited_frames=sum(r["observed"] for r in rows),
        total_drops=sum(r["dropped"] for r in rows),
        busy_drops=sum(r["busy"] for r in rows),
        latency_ms=describe([r["latency_ms"] for r in measured]),
        components_ms={
            k: describe([r[k] / 1e6 for r in measured])
            for k in ("center_ns", "feed_delay_ns", "handoff_ns", "decision_ns")
        },
    )


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--output", type=Path, required=True)
    cli.add_argument("--phases", type=int, choices=range(1, 101), metavar="1..100", default=10)
    cli.add_argument("--workers", type=int, choices=range(1, 9), default=2)
    cli.add_argument("--turbojpeg", type=Path)
    cli.add_argument("--jpeg-sdk", type=Path)
    cli.add_argument(
        "--full-frame",
        action="store_true",
        help="Force the control path via the full shared frame lease",
    )
    cli.add_argument("--transport-us", type=int, default=0)
    cli.add_argument("--strict", action="store_true")
    args = cli.parse_args()
    folder = args.output.resolve()
    if (
        not __debug__
        or folder.is_relative_to(ROOT)
        or folder.exists()
        or not 0 <= args.transport_us <= 20000
    ):
        cli.error("请启用断言，选择发布树外的新目录并检查传输时间")
    folder.mkdir(parents=True)
    if args.turbojpeg:
        os.environ["R1_TEST_TURBOJPEG"] = str(args.turbojpeg.resolve(strict=True))
    if args.jpeg_sdk:
        os.environ["R1_TEST_JPEG_SDK"] = str(args.jpeg_sdk.resolve(strict=True))
    compile_to(folder / "lib", ("rig", "vision"))
    import cv2
    from indexed_sensor import IDS
    from onset_replay import decoder
    from camera_checks import CaptureStub
    from r1_vision.camera import Camera

    cv2.setNumThreads(1)
    direct = decoder()
    if not direct.handle:
        raise RuntimeError("此项需要 TurboJPEG 直接解码")
    indices = [round(i * 99 / (args.phases - 1)) if args.phases > 1 else 2 for i in range(args.phases)]
    keys = list(product(IDS, (40.0, 89.98), indices))
    info = dict(
        source_sha256=source_hash(),
        platform=platform.system(),
        machine=platform.machine(),
        python=platform.python_version(),
        opencv=cv2.__version__,
        hardware=False,
        hz=60,
        exposure_ms=4,
        additional_transport_us=args.transport_us,
        decoder="DirectMJPEG TurboJPEG flags=0" if args.full_frame else "libjpeg-turbo partial ISLOW",
        jpeg_static_sha256=hashlib.sha256((args.jpeg_sdk / "lib/libjpeg.a").read_bytes()).hexdigest()
        if args.jpeg_sdk
        else None,
        decoder_sha256=hashlib.sha256(args.turbojpeg.read_bytes()).hexdigest()
        if args.turbojpeg
        else None,
        phases=indices,
        workers=args.workers,
        model="Time from scheduled motion onset to in-memory serial writer. JPEG ready at exposure end plus configured transport. Includes feeder jitter, actual decoder, frame handoff, watcher, STOP and CRC. No camera, USB, physical port, ACK or braking.",
    )
    rows = []
    with tempfile.TemporaryDirectory(dir=folder) as tmp:
        plan = [(k, Path(tmp) / f"frames-{i}") for i, k in enumerate(keys)]
        print("Rendering", len(plan), "independent series", flush=True)
        with ProcessPoolExecutor(args.workers) as pool:
            info["prepared_bytes"] = sum(pool.map(prepare, plan))
        cam = Camera("main", path="fixture", capture=CaptureStub, folder=tmp)
        try:
            cam.decoder.close()
            cam.decoder = direct
            cam.set_mode("index")
            print("Playback begins", info["prepared_bytes"], "bytes", flush=True)
            with (folder / "pipeline.csv").open("w", newline="", encoding="utf8") as f:
                for group, (key, path) in enumerate(plan):
                    with path.open("rb") as src:
                        for sign in SIGNS:
                            row = trial(
                                cam, key, sign, frames(src), args.transport_us * 1000, args.full_frame
                            )
                            if not rows:
                                wr = csv.DictWriter(f, list(row))
                                wr.writeheader()
                            wr.writerow(row)
                            rows.append(row)
                        if src.read(1):
                            raise RuntimeError("多余测试图像")
                    if (group + 1) % 30 == 0:
                        f.flush()
                        print(group + 1, len(keys), stats(rows)["outcomes"], flush=True)
        finally:
            cam.close()
    result = {**info, **stats(rows)}
    (folder / "result.json").write_text(
        json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf8"
    )
    print(json.dumps(result["outcomes"]), result["latency_ms"], flush=True)
    if args.strict and (
        result["within_22"] != result["motion"] or result["quiet_complete"] != result["still"]
    ):
        raise SystemExit(2)


if __name__ == "__main__":
    main()
