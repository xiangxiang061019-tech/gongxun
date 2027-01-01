"""Optional isolated Linux test after build.bash. Use xvfb-run, no hardware.

Real DDS messages, service, Action, HTTP, decoded QR and a GTK 3 window.
Only private remapped ROS names are used. The Action server records its goal.
"""

from __future__ import annotations

from dataclasses import asdict
from types import SimpleNamespace as NS
from pathlib import Path
import json
import os
import sys
import threading
import time
import uuid


def exercise(output):
    if (
        os.environ.get("ROS_LOCALHOST_ONLY") != "1"
        or not os.environ.get("DISPLAY", "").startswith(":")
        or not os.environ.get("R1_XVFB_DIR")
    ):
        raise RuntimeError("需要本地虚拟显示与 ROS_LOCALHOST_ONLY=1")
    import cv2
    import numpy as np
    import gi

    gi.require_version("Gtk", "3.0")
    gi.require_version("Gdk", "3.0")
    from gi.repository import Gtk, GLib
    import rclpy
    from rclpy.action import ActionServer, ActionClient
    from unittest.mock import patch
    from rclpy.executors import SingleThreadedExecutor
    from r1_interfaces.action import RunMission
    from r1_interfaces.srv import SelectStartZone
    from r1_base.topics import TOPICS, publish
    from r1_ui.bridge import Bridge
    from r1_ui.web_server import Web
    from r1_ui import kiosk_screen as kiosk
    from r1_ui.board import Board, W, H, ink_mm
    from r1_vision.qr import QrEngine
    from display_checks import qr_view, pixels, TASKS
    from r1_mission.route import preview
    from r1_mission.field_layout import default_layout

    cv2.setNumThreads(1)
    output.mkdir(exist_ok=True, parents=True)
    layout = preview(default_layout(), 2, 0.75)
    assert len(layout.legs) == 8
    args = ["--ros-args"]
    prefix = "/sim_" + uuid.uuid4().hex
    for endpoint in ["run_mission", "select_start_zone", *(path for path, name in TOPICS.values())]:
        args += ["-r", "/r1/" + endpoint + ":=" + prefix + "/" + endpoint]
    rclpy.init(args=args)
    receiver = rclpy.create_node("r1_display_probe")
    source = rclpy.create_node("r1_task_fixture")
    goals = []

    def goal(handle):
        req = handle.request
        goals.append((req.zone, req.route_revision, req.origin))
        handle.succeed()
        return RunMission.Result(success=True, run_id=8, message="offline goal received")

    def select(req, reply):
        reply.ok = req.zone == 2
        reply.message = "离线选择"
        reply.route_revision = layout.key
        return reply

    action = ActionServer(source, RunMission, prefix + "/run_mission", goal)
    service = source.create_service(SelectStartZone, "/r1/select_start_zone", select)
    assert source.resolve_service_name(service.srv_name) == prefix + "/select_start_zone"

    # Humble can expand action subservices before applying name remappings.
    # Inject only the name when constructing a real private ActionClient.
    def private_client(node, kind, name):
        assert name == "/r1/run_mission"
        return ActionClient(node, kind, prefix + "/run_mission")

    with patch("rclpy.action.ActionClient", private_client):
        bridge = Bridge(receiver)
    assert all(
        receiver.resolve_topic_name(sub.topic_name).startswith(prefix + "/") for sub in bridge.subs
    )
    assert all(
        not name.startswith("/r1/")
        for name, _ in source.get_service_names_and_types_by_node(
            source.get_name(), source.get_namespace()
        )
    )
    executor = SingleThreadedExecutor()
    executor.add_node(receiver)
    executor.add_node(source)
    emit = publish(source, *TOPICS)
    sent = []

    def confirmed(row):
        if row.confirmed:
            sent.append(time.monotonic_ns())
        emit("task_code", asdict(row))

    engine = QrEngine(8, publish=confirmed)
    text = TASKS[0]
    views = [qr_view(token, True) for token in TASKS]
    image = views[0]
    base = time.monotonic_ns()
    engine.begin(base)

    def offer(ms):
        stamp = base + ms * 1000000
        return engine.offer(NS(bgr=image, exposure_ns=stamp), now_ns=stamp + 7_000_000)

    assert not offer(10)
    board = Board()
    board.update(
        dict(
            mission=dict(run_id=8, running=True),
            qr=dict(run_id=8, revision=1, text=text, confirmed=True),
        )
    )
    assert board.task
    old = kiosk.ORIGIN

    def route(path):
        assert path == "/route"
        return {"ok": True, "route": layout.document}

    web = Web(bridge, ("127.0.0.1", 0), request=route)
    kiosk.ORIGIN = "http://127.0.0.1:" + str(web.server_port)
    web.serve()
    worker = threading.Thread(target=executor.spin, daemon=True)
    worker.start()
    until = time.monotonic() + 100
    errors = []
    report = {}
    mission = dict(
        run_id=7,
        phase="待机",
        zone=2,
        speed_scale=0.75,
        route_revision=layout.key,
        running=False,
        pose_valid=True,
        x_mm=150.0,
        y_mm=150.0,
        yaw_rad=1.57079633,
    )
    stop = threading.Event()

    def pulse():
        while not stop.is_set():
            emit("mission", mission.copy())
            stop.wait(0.08)

    heart = threading.Thread(target=pulse, daemon=True)
    heart.start()

    def ready(check):
        while not check():
            if time.monotonic() > until:
                raise TimeoutError("DDS endpoints or state missing")
            time.sleep(0.05)

    # Observe the private Xvfb framebuffer. The two pages have distinct
    # bottom-right button fills. Never copy the entire screen just to poll.
    import mmap
    import struct

    with (Path(os.environ["R1_XVFB_DIR"]) / "Xvfb_screen0").open("rb") as f:
        framebuffer = mmap.mmap(f.fileno(), 0, access=mmap.ACCESS_READ)
    h = struct.unpack_from(">25I", framebuffer)
    assert h[1:6] == (7, 2, 24, W, H) and h[11:13] == (32, 4 * W) and h[7] == 0, h
    offset = h[0] + 12 * h[19]
    assert len(framebuffer) >= offset + H * W * 4

    def color(x, y):
        i = offset + 4 * (x + W * y)
        return tuple(framebuffer[i : i + 3])

    def picture():
        data = framebuffer[offset : offset + H * W * 4]
        captured_ns = time.monotonic_ns()
        pixels = np.frombuffer(data, dtype="uint8")
        return captured_ns, cv2.cvtColor(pixels.reshape(H, W, 4), cv2.COLOR_BGRA2BGR)

    def digits(frame):
        try:
            return pixels(frame, board)
        except AssertionError:
            return []

    step = 0
    samples = []
    visits = 12

    def check():
        nonlocal step, base, image, text
        windows = [w for w in Gtk.Window.list_toplevels() if w.get_title() == "R1 赛场"]
        try:
            if time.monotonic() > until:
                raise TimeoutError("GTK test step " + str(step))
            if not windows or not windows[0].get_mapped():
                return True
            window = windows[0]
            if step == 1:
                if color(853, 569) != (58, 48, 184):
                    return True
            elif color(185, 391) != (123, 101, 85):
                return True
            sample_ns, frame = picture()
            # Require the obstacle at (775,775) in the actual route raster.
            on_route = tuple(frame[391, 185]) == (123, 101, 85)
            if step == 0:
                if not on_route:
                    return True
                assert not digits(frame)
                assert cv2.imwrite(str(output / "route.png"), frame)
                result = offer(40)
                assert result.text == text and result.latched
                step = 1
            elif step == 1:
                heights = digits(frame)
                if not heights:
                    return True
                diff = (sample_ns - sent[-1]) * 1.0e-6
                assert len(heights) == 12 and min(heights) == 134
                if not samples:
                    assert cv2.imwrite(str(output / "task.png"), frame)
                assert engine.code.run_id == mission["run_id"] and engine.code.text == text
                samples.append(round(diff, 6))
                print("GTK run, pixels, ms", mission["run_id"], heights, round(diff, 2), flush=True)
                report.update(
                    digits=heights,
                    model_mm=ink_mm(W, H, 5.0),
                    sampled_ms=max(samples),
                    samples_ms=samples,
                    measurements=len(samples) * len(heights),
                )
                mission.update(run_id=8 + len(samples), phase="新局", stage="", running=False)
                step = 2
            elif step == 2:
                run = mission["run_id"]
                if (
                    not on_route
                    or bridge.feed.snapshot()[1]["mission"]["run_id"] != run
                    or digits(frame)
                ):
                    return True
                if len(samples) == 1:
                    assert cv2.imwrite(str(output / "reset.png"), frame)
                # The previous confirmation is deliberately still on DDS.
                assert bridge.feed.snapshot()[1]["qr"]["run_id"] == run - 1
                if len(samples) < visits:
                    i = len(samples) % len(TASKS)
                    text, image = TASKS[i], views[i]
                    base = time.monotonic_ns()
                    engine.reset(run, base)
                    engine.begin(base)
                    mission.update(phase="比赛中", stage="QR_SCAN", running=True)
                    emit("mission", mission.copy())
                    emit("progress", dict(run_id=run, total=24, operation="正在确认任务码"))
                    board.update(
                        dict(
                            mission=mission.copy(),
                            qr=dict(run_id=run, revision=1, text=text, confirmed=True),
                        )
                    )
                    assert not offer(10)
                    result = offer(40)
                    assert result.text == text and result.latched
                    step = 1
                    return True
                assert len(samples) == len(sent) == visits
                report.update(stale_ignored=True, resets=len(samples), visible_layout=layout.key)
                window.destroy()
                return False
            return True
        except Exception as exc:
            errors.append(exc)
            if windows:
                windows[0].destroy()
            else:
                Gtk.main_quit()
            return False

    try:
        ready(
            lambda: bridge.action.server_is_ready()
            and bridge.select.service_is_ready()
            and bridge.feed.snapshot()[1]["connected"]
        )
        emit(
            "materials",
            dict(
                color_id=[1, 5, 6],
                x_px=[1.0, 2.0, 3.0],
                y_px=[3.0, 4.0, 5.0],
                radius_px=[7.0, 8.0, 9.0],
                rms_px=[0.2, 0.1, 0.4],
            ),
        )
        for name in ("rings", "turntable", "state", "diag", "progress"):
            emit(name, {})
        ready(
            lambda: all(
                k in bridge.feed.snapshot()[1]
                for k in ("materials", "rings", "turntable", "state", "diag", "progress")
            )
        )
        assert kiosk.api("status")["materials"]["color_id"] == [1, 5, 6]
        assert kiosk.api("zone", dict(zone=2, speed_scale=0.75))["route_revision"] == layout.key
        assert kiosk.api("mission/start", dict(zone=2, speed_scale=0.75, route_revision=layout.key))[
            "ok"
        ]
        ready(lambda: goals and not bridge.active)
        assert goals == [(2, layout.key, "kiosk")]
        mission.update(
            run_id=8,
            running=True,
            phase="比赛中",
            stage="QR_SCAN",
            detail="等待任务码",
            x_mm=1200.0,
            y_mm=370.0,
            yaw_rad=0.0,
        )
        emit("progress", dict(run_id=8, total=24, operation="正在确认任务码"))
        ready(lambda: bridge.feed.snapshot()[1]["mission"]["run_id"] == 8)
        report.update(
            private_dds=True,
            action=goals,
            service=True,
            cv2=cv2.__version__,
            gtk=[Gtk.get_major_version(), Gtk.get_minor_version(), Gtk.get_micro_version()],
        )
        GLib.timeout_add(4, check, priority=GLib.PRIORITY_LOW)
        kiosk.main()
        if errors:
            raise errors[0]
        assert report.get("stale_ignored") and step == 2
        assert bridge.feed.snapshot()[1]["qr"]["text"] == text
        # The cached, 1:1 compositor must reproduce every pixel and both
        # touchscreen targets. Exercise all 21 possible (digit, color) pairs.
        import cairo
        from r1_ui.board import digit_row

        images = [cairo.ImageSurface(cairo.FORMAT_RGB24, W, H) for _ in range(2)]
        cache = kiosk.CodeTiles(images[1])
        checked = set()
        for task in TASKS:
            for rings in ("123", "231", "312"):
                parts = task.split("+")
                parts[1] = parts[3] = rings
                sheet = Board()
                sheet.update(
                    dict(
                        mission=dict(run_id=10, running=True),
                        qr=dict(run_id=10, confirmed=True, revision=1, text="+".join(parts)),
                        progress=dict(run_id=10, completed=23),
                    )
                )
                assert sheet.task
                for batch in (1, 2):
                    checked.update((d, c) for _, _, d, c in digit_row(sheet.task, batch))
                for img, tiles in zip(images, (None, cache)):
                    sheet.draw(kiosk.Painter(cairo.Context(img), tiles))
                    img.flush()
                    assert sheet.at(907, 28) == "back" and sheet.at(930, 553) == "stop"
                    assert sheet.at(600, 290) is None
                assert bytes(images[0].get_data()) == bytes(images[1].get_data())
        assert checked == set(cache.glyphs)
        report.update(topics=len(TOPICS), identical_tile_pairs=len(checked))
        print("PASS GTK and Humble", json.dumps(report), flush=True)
        (output / "gtk.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")
    finally:
        stop.set()
        framebuffer.close()
        heart.join()
        kiosk.ORIGIN = old
        web.close()
        executor.shutdown()
        worker.join(2.0)
        action.destroy()
        source.destroy_node()
        receiver.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Remove -O")
    exercise(Path(sys.argv[1]))
