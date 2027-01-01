"""Private, real ROS 2 graph from HTTP to the F429-V6.2 START acknowledgement.

The clocks for UART and device observations are simulated. Use the elapsed
times for ordering only. Stop deliberately at the first trajectory ACK.
"""

from __future__ import annotations
import os
from pathlib import Path
import threading
import time
import uuid
from unittest.mock import patch

from r1_base.node import SERVICES, BaseNode
from r1_base.topics import TOPICS, publish
from r1_mission import supervisor, core
from r1_mission.service_gate import ServiceGate
from r1_ui import web_server, kiosk_screen
from r1_ui.bridge import Bridge
from r1_vision.node import VisionNode
from r1_vision.qr import Code
from workflow_checks import Camera, fixture, post
from link_replay import Plant


def run(folder):
    assert os.environ["ROS_LOCALHOST_ONLY"] == "1"
    import rclpy
    from rclpy.action import ActionServer, ActionClient
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.callback_groups import ReentrantCallbackGroup

    prefix = "/trial_" + uuid.uuid4().hex
    args = ["--ros-args"]
    for name in [*SERVICES, "select_start_zone", *(path for path, _ in TOPICS.values())]:
        args += ["-r", "/r1/" + name + ":=" + prefix + "/" + name]

    def sub(factory):
        def create(node, kind, name, *a, **kw):
            assert name == "/r1/run_mission"
            return factory(node, kind, prefix + "/run_mission", *a, **kw)

        return create

    rclpy.init(args=args)
    nodes = [rclpy.create_node("probe_" + s) for s in ("link", "vision", "mission", "console")]
    errors = []
    try:
        with Plant(epoch=65535, patched=True) as p:
            ctx = p.stack.enter_context
            cfg = fixture(Path(folder) / "test-config")
            p.ready(cfg)
            p.step(142)
            ctx(patch.object(core, "time", p))
            ctx(patch.object(web_server, "time", p))
            # A background button waiter would advance the virtual UART clock.
            # Feed the sampled firmware event to the same handler synchronously.
            ctx(patch.object(core.Button, "run", lambda _: None))
            ctx(patch("r1_vision.node.Camera", Camera))
            ctx(patch("rclpy.action.ActionClient", sub(ActionClient)))
            ctx(patch("rclpy.action.ActionServer", sub(ActionServer)))
            cam = VisionNode(nodes[1])
            broadcast = publish(nodes[2], "mission", "progress")

            def emit(k, row):
                (broadcast if k in ("mission", "progress") else cam.emit)(k, row)

            owner = supervisor.Supervisor(p.link, cam.cameras, emit, cfg.paths)
            owner.ready_session = p.link.session
            group = ReentrantCallbackGroup()
            base = BaseNode(nodes[0], p.link, ServiceGate(owner), group)
            server = core.MissionNode(nodes[2], owner, group)
            bridge = Bridge(nodes[3])
            web = web_server.Web(bridge, ("127.0.0.1", 0))
            url = "http://127.0.0.1:" + str(web.server_port)
            server.button.url = url + "/api/mission/start"
            ctx(patch.object(kiosk_screen, "ORIGIN", url))
            assert all(
                nodes[0].resolve_service_name(s.srv_name).startswith(prefix + "/")
                for s in [*base.services, server.service]
            )
            assert all(
                nodes[3].resolve_topic_name(s.topic_name).startswith(prefix + "/")
                for s in bridge.subs
            )
            assert len(base.services) == 6 and len(bridge.subs) == 8
            plan = owner.route
            assert plan and plan.zone == 1
            previous = owner.run_id
            owner.qr.code = Code(
                previous, 7, p.monotonic_ns(), "156+231+615+132", True, True, 0.0, True
            )
            server.update_age()
            executor = MultiThreadedExecutor(num_threads=5)
            for node in nodes:
                executor.add_node(node)

            def spin():
                try:
                    executor.spin()
                except Exception as exc:
                    errors.append(exc)

            worker = threading.Thread(target=spin, daemon=True)
            reached = []

            def boundary(match, route):
                assert owner.drive.active and owner.drive.epoch == 1 and owner.report["ok"]
                assert route is plan and owner.route is plan
                assert (
                    not owner.qr.code.text and owner.run_id == owner.qr.code.run_id == previous + 1
                )
                match.stage = route.legs[0].stage
                match.progress("离线发车确认")
                reached.append(owner.drive.active[0])
                raise RuntimeError("end of launch probe")

            ctx(patch.object(supervisor.Match, "execute", boundary))

            def ready(fn):
                end = time.monotonic() + 25.0
                while not fn():
                    if errors:
                        raise errors[0]
                    if time.monotonic() > end:
                        raise TimeoutError(
                            (owner.detail, owner.report, bridge.feed.snapshot()[1].keys())
                        )
                    time.sleep(0.025)

            def received():
                return bridge.feed.snapshot()[1]

            web.serve()
            worker.start()
            try:
                ready(
                    lambda: bridge.action.server_is_ready()
                    and bridge.select.service_is_ready()
                    and all(k in received() for k in ("state", "diag", "qr", "mission"))
                )
                assert received()["qr"]["confirmed"] and received()["diag"]["r_safe_z_cmm"] == 7500
                assert received()["state"]["ops_epoch_id"] == 65535
                # This zone is preplanned, just as in an unchanged Web preview.
                reply = kiosk_screen.api("zone", dict(zone=1, speed_scale=1.0))
                assert reply["route_revision"] == plan.key and owner.route is plan
                stale = dict(zone=1, speed_scale=1.0, route_revision="stale")
                post(url, stale, reject=True)
                p.sent.clear()
                p.fw.plant_pd1(1)
                p.step(65)
                p.fw.plant_pd1(0)
                p.step(65)
                assert len(p.link.events) == 1
                event = p.link.events.popleft()
                assert event[0] == "PD1_SHORT" and server.button.handle(event)
                ready(lambda: reached and not owner.running and not bridge.active)
                ready(
                    lambda: received()["mission"]["run_id"] == previous + 1
                    and received()["qr"]["run_id"] == previous + 1
                    and received().get("progress", {}).get("operation") == "离线发车确认"
                )
                assert not owner.owner.locked() and owner.detail == "end of launch probe"
                assert owner.route is plan and not received()["qr"]["latched"]
                sent = p.sent_commands()
                sequence = [(f.name, f.payload[0]) for f in sent]
                assert sequence == (
                    [("OPS_CTRL", 1), ("OPS_CTRL", 6), ("ARM_CMD", 7), ("TRAJ_BEGIN", 0)]
                    + [("TRAJ_SEG", 1)] * len(owner.drive.launch_leg.segments)
                    + [("TRAJ_COMMIT", 2), ("TRAJ_CTRL", 1), ("SYS_CTRL", 1), ("ARM_CMD", 4)]
                )
                assert p.fw.plant_proof() == 3 and p.fw.plant_commands() == 1 and len(reached) == 1
                assert (
                    sent[2].fields()["axis_or_param"] == 3
                    and sent[-3].fields()["token"] == reached[0]
                )
                return dict(
                    transport="private Humble DDS, loopback HTTP, F429-V6.2 UART simulation",
                    origin="pd1",
                    checks=len(owner.report["checks"]),
                    steps=sequence,
                    zone_service=True,
                    epoch_wrap=True,
                    prior_code_cleared=True,
                    launch_clock="virtual milliseconds",
                    deliberate_stop_after_start=True,
                    **owner.drive.metrics,
                )
            finally:
                web.close()
                executor.shutdown()
                worker.join(3.0)
                server.action.destroy()
    finally:
        for node in nodes:
            node.destroy_node()
        rclpy.shutdown()
