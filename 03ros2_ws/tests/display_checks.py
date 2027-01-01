"""Real QR pixels -> single publisher -> HTTP SSE -> kiosk Cairo raster.

The typed ROS publish/subscribe boundary uses an in-process adapter when
Humble is absent. Rendering includes the actual vector paths and pixel count.
"""

from __future__ import annotations

import csv
from dataclasses import asdict
import math
from pathlib import Path
import threading
import time
from types import SimpleNamespace as NS
from urllib.request import build_opener, ProxyHandler
import cv2
import numpy as np
import qrcode

from r1_base.topics import TOPICS
from r1_mission.route import preview
from r1_mission.field_layout import default_layout
from r1_ui.board import Board, INK, W, H, COLORS, digit_row, ink_mm
from r1_ui.kiosk_screen import Painter, messages, choose_monitor
from r1_ui.web_server import Web, Feed
from r1_vision.qr import Decoder, QrEngine, valid
from cairo_buffer import Canvas

TASKS = ("156+231+615+132", "243+132+432+123")


def qr_view(text, tilt=False):
    code = qrcode.QRCode(box_size=8, border=4)
    code.add_data(text)
    code.make(fit=True)
    image = np.asarray(code.make_image().convert("RGB"))
    n = image.shape[0]
    source = np.array([(0, 0), (n, 0), (n, n), (0, n)], "f")
    dest = np.array([(170, 60), (452, 71), (494, 376), (138, 409)], "f") if tilt else source + [170, 70]
    return cv2.warpPerspective(
        image,
        cv2.getPerspectiveTransform(source, dest.astype("f")),
        (640, 480),
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=(236,) * 3,
    )


def regressions():
    assert [k for k, v in TOPICS.items() if v[0] == "task_code"] == ["task_code"]
    dec = Decoder()
    legal = qr_view(TASKS[0], True)
    assert dec.decode(legal) == TASKS[0]
    for bad in (
        "111+111+222+222",
        "1２3+123+321+321",
        "135+122+135+123",
        "123+231+456+312",
        TASKS[1] + " ",
        "156+231+615+002",
        "123+321",
    ):
        assert valid(bad) is None
    assert dec.decode(qr_view("111+111+222+222")) is None
    # Force lens rectification after a direct miss. With no QUIRC even
    # a failed rectified ZXing pass must never call the OpenCV decoder.
    dec.quirc = False
    real = dec._zxing
    dec.finder = NS(
        detect=dec.finder.detect,
        detectAndDecode=lambda *_: (_ for _ in ()).throw(AssertionError("unsafe decoder")),
    )

    def miss(gray):
        return real(gray) if gray.shape == (480, 480) else []

    dec._zxing = miss
    assert dec.decode(qr_view(TASKS[0])) == TASKS[0]
    dec._zxing = lambda *_: []
    assert dec.decode(qr_view(TASKS[0])) is None
    dec._zxing = lambda *_: list(TASKS)
    assert dec.decode(legal) is None
    # Stale image, duplicate image, conflicting readings, old confirmation.
    q = QrEngine(7)
    base = time.monotonic_ns()
    q.begin(base, manual=True)

    def give(text, ms, lag=6):
        ts = base + ms * 1_000_000
        return q.offer(NS(bgr=qr_view(text), exposure_ns=ts), now_ns=ts + lag * 1_000_000)

    assert not give(TASKS[0], -1)
    assert not give(TASKS[0], 1, 301) and q.candidate is None
    assert not give(TASKS[0], 21) and not give(TASKS[0], 21)
    assert not give(TASKS[1], 41) and not give(TASKS[0], 61)
    # A gap of 301 ms starts a new pair. Both freshness and consensus
    # include exactly 300 ms; a delayed 180 ms observation is now valid.
    assert not give(TASKS[0], 362, 180)
    assert give(TASKS[0], 662, 300).manual
    old = q.code
    base += 750_000_000
    q.reset(8, base + 300_000_000)
    assert not q.code.latched and not q.code.text and not q.code.confirmed
    board = Board()

    def offer(n, qr, running=True):
        board.update(dict(mission=dict(run_id=n, running=running), qr=qr))

    offer(7, asdict(old), False)
    assert board.task and board.page == "code"
    board.page = "route"
    offer(7, asdict(old), False)
    assert board.page == "route"
    offer(8, asdict(old))
    assert board.run == 8 and not board.task
    for run, data in (
        (7, asdict(old)),
        (8, dict(asdict(old), run_id=9)),
        (8, dict(asdict(old), run_id=8, manual=False, confirmed=False)),
        (8, dict(asdict(old), run_id=8, manual=True)),
        (8, dict(asdict(old), run_id=8, manual=False, text="111+111+222+222")),
    ):
        offer(run, data)
        assert board.page == "route" and board.task is None
    q.begin(base + 400_000_000)
    event = threading.Event()
    resume = threading.Event()

    def blocked(frame):
        event.set()
        assert resume.wait(3)
        return TASKS[1]

    q.decoder.decode = blocked
    th = threading.Thread(target=give, args=(TASKS[1], 420))
    th.start()
    assert event.wait(3)
    q.reset(9, base + 430_000_000)
    resume.set()
    th.join(3)
    assert not th.is_alive() and q.code.run_id == 9 and not q.code.confirmed and not q.candidate
    screen = NS(
        get_n_monitors=lambda: 2,
        get_monitor_plug_name=lambda i: ["eDP", "HDMI-A-1"][i],
        get_monitor_geometry=lambda i: NS(width=[1920, 1024][i], height=[1080, 600][i]),
    )
    assert choose_monitor(screen) == 1
    return dict(
        illegal=7,
        quirc_guard=True,
        perspective=True,
        stale_veto=True,
        reset_during_decode=True,
        manual_idle=True,
        repeat_does_not_reopen=True,
    )


def pixels(image, board):
    heights = []
    for batch in (1, 2):
        for x, y, digit, cid in digit_row(board.task, batch):
            color = bytes.fromhex(COLORS[cid][1:])[::-1]
            crop = image[y - 3 : y + INK + 3, x : x + 85]
            area = np.all(crop == np.frombuffer(color, "B"), axis=2)
            rows = np.where(np.any(area, axis=1))[0]
            assert len(rows) > 80, (batch, x, y, cid)
            h = int(rows.max() - rows.min() + 1)
            assert h == INK, (digit, cid, h)
            heights.append(h)
    return heights


def run(folder, visits=12):
    root = Path(folder)
    root.mkdir(parents=True, exist_ok=True)
    tested = regressions()
    route = preview(default_layout())
    board = Board()
    board.data["route"] = route.document
    buf = Canvas(W, H)
    pen = Painter(buf.ctx)
    stream = Feed()
    server = Web(NS(feed=stream), ("127.0.0.1", 0))
    server.serve()
    uri = "http://127.0.0.1:%d/api/live" % server.server_port
    ui = build_opener(ProxyHandler({}))
    info = dict(
        run_id=1,
        running=False,
        phase="待机",
        stage="",
        zone=1,
        pose_valid=True,
        x_mm=2250,
        y_mm=150,
        yaw_rad=math.pi / 2,
        speed_scale=1.0,
        route_revision=route.key,
    )
    stream.put("mission", info.copy())
    stream.put("materials", dict(color_id=[1, 2, 3]))
    records = []
    heights = []
    pictures = [qr_view(text, bool(j)) for j, text in enumerate(TASKS)]
    published = []

    def topic(row):
        published.append((time.monotonic_ns(), row))
        stream.put("task_code", asdict(row))

    reader = QrEngine(1, publish=topic)

    def draw(name=None):
        board.draw(pen)
        img = buf.flush()
        if name:
            (root / name).write_bytes(cv2.imencode(".png", img)[1].tobytes())
        return img

    try:
        with ui.open(uri, timeout=3) as diagnostic:
            assert next(messages(diagnostic))["materials"]["color_id"] == [1, 2, 3]
        with ui.open(uri + "?view=kiosk", timeout=3) as response:
            events = messages(response)
            first = next(events)
            assert set(first) == {"mission", "connected"}
            board.update(first)
            draw("route.png")
            assert board.at(835, 168) == "zone2" and board.at(580, 185) == "zone1"
            assert board.at(731, 501) == "start" and board.at(880, 421) == "stop"
            for visit in range(visits):
                manual = visit == 0
                n = visit + 1
                if not manual:
                    info.update(run_id=n, running=True, stage="RAW_PICK_1", phase="比赛中")
                    reader.reset(n, time.monotonic_ns())
                stream.put("mission", info.copy())
                stream.put(
                    "progress", dict(run_id=n, operation="取料入托盘", completed=min(24, visit + 1))
                )
                while True:
                    state = next(events)
                    board.update(state)
                    if state["mission"]["run_id"] == n and state.get("progress", {}).get("run_id") == n:
                        break
                assert board.page == "route" and not board.task
                frame = pictures[visit % 2]
                reader.begin(time.monotonic_ns(), manual=manual)
                for j in range(2):
                    stamp = time.monotonic_ns()
                    answer = reader.offer(NS(bgr=frame, exposure_ns=stamp))
                    assert bool(answer) == bool(j)
                assert answer.text == TASKS[visit % 2] and answer.run_id == n and answer.latched
                pub = published[-1][0]
                while board.page != "code":
                    board.update(next(events))
                received = time.monotonic_ns()
                board.draw(pen)
                image = buf.flush()
                end = time.monotonic_ns()
                if visit < 2:
                    (root / f"code-{visit + 1}.png").write_bytes(
                        cv2.imencode(".png", image)[1].tobytes()
                    )
                assert board.task.raw_code == TASKS[visit % 2] and board.at(910, 33) == "back"
                heights.extend(pixels(image, board))
                records.append(
                    (
                        n,
                        TASKS[visit % 2],
                        int(manual),
                        (pub - stamp) / 1.0e6,
                        (received - pub) / 1.0e6,
                        (end - received) / 1.0e6,
                        (end - pub) / 1.0e6,
                    )
                )
                board.page = "route"
                board.update(stream.snapshot()[1])
                assert board.page == "route"
    finally:
        server.close()
        buf.close()
    with (root / "qr-latency.csv").open("w", newline="") as fp:
        wr = csv.writer(fp)
        wr.writerow("run code manual second_decode_ms sse_ms cairo_ms publish_to_raster_ms".split())
        wr.writerows(records)
    worst = max(v[-1] for v in records)
    assert ink_mm() >= 12.0 and worst < 100.0
    return dict(
        **tested,
        screen=[W, H],
        renderer=buf.engine,
        pixels=min(heights),
        measurements=len(heights),
        nominal_mm=ink_mm(),
        votes=visits,
        confirmed_to_buffer_max_ms=worst,
        confirmed_to_buffer_median_ms=float(np.median([v[-1] for v in records])),
        physical_measurement=False,
        gtk_event_loop=False,
    )
