"""Real HTTP and action callbacks through the serialized F429 host. No DDS or devices."""

from __future__ import annotations
from dataclasses import asdict
import json
from pathlib import Path
from urllib.request import Request, build_opener, ProxyHandler
from urllib.error import HTTPError
from unittest.mock import patch
import numpy as np

from r1_base.node import BaseNode
from r1_base.topics import publish
from r1_vision.node import VisionNode
from r1_vision.qr import Code
from r1_mission import core, supervisor
from r1_mission.settings import Settings
from r1_mission.workcell_config import update_file, read_doc
from r1_mission.service_gate import ServiceGate
from r1_ui.bridge import Bridge
from r1_ui import web_server, kiosk_screen
from ros_host import Node
from link_replay import Plant, settings
import stack_geometry as bench


class Camera:
    def __init__(self, name):
        self.name = name
        self.locked = True

    def diagnostics(self, *, verify):
        return dict(
            open=True,
            shm=True,
            exposure_locked=self.locked,
            wb_locked=True,
            direct_decode=True,
            buffers=4,
            error="",
            source="soe",
            fast_supported=True,
            age_ms=10,
            hz=30,
        )


def fixture(folder):
    cfg = settings(folder)
    rng = np.random.default_rng(7)
    lens, ext = bench.camera(rng)
    scan, model = bench.calibration(rng, lens, 46.0, px=True)
    cfg.doc.update(
        hand_eye_scan=scan,
        hand_eye=asdict(model),
        camera_ops_extrinsic=ext.document(),
        place_view=bench.VIEW,
    )
    for path, doc in (
        (cfg.paths.arm, cfg.arm),
        (cfg.paths.race, dict(cfg.race, zone=1, speed_scale=1.0)),
        (cfg.paths.poses, cfg.doc),
        (cfg.paths.optics, lens.document()),
    ):
        update_file(path, doc)
    cfg = Settings(cfg.paths)
    cfg.complete(lens=lens)
    return cfg


def post(url, body, *, reject=False, origin=None):
    headers = {"Content-Type": "application/json", "X-R1-Client": "web"}
    if origin:
        headers["Origin"] = origin
    request = Request(url + "/api/mission/start", data=json.dumps(body).encode(), headers=headers)
    try:
        with build_opener(ProxyHandler({})).open(request, timeout=3) as reply:
            value = json.load(reply)
    except HTTPError as exc:
        with exc:
            if not reject:
                raise RuntimeError(json.load(exc)) from exc
            assert exc.code in (400, 409)
            assert not json.load(exc)["ok"]
        return
    assert not reject and value["ok"]


def split_rejection(url, body, count=16):
    """HTTP headers and the last request bytes can arrive on separate reads."""
    from http.client import HTTPConnection
    from urllib.parse import urlsplit
    import time

    target = urlsplit(url)
    assert target.hostname == "127.0.0.1"
    for i in range(count):
        # Also verify the source gate precedes JSON decoding.
        raw = json.dumps(body).encode() if i % 2 else b"{?"
        conn = HTTPConnection(target.hostname, target.port, timeout=3)
        try:
            conn.putrequest("POST", "/api/mission/start")
            conn.putheader("X-R1-Client", "web")
            conn.putheader("Origin", "http://foreign.invalid")
            conn.putheader("Content-Type", "application/json")
            conn.putheader("Content-Length", str(len(raw)))
            conn.endheaders(raw[:1])
            time.sleep(0.012)
            conn.send(raw[1:])
            with conn.getresponse() as reply:
                data = json.load(reply)
                assert reply.status == 400 and not data["ok"] and "同源" in data["message"]
        finally:
            conn.close()
    return count


def attach(p, cfg):
    node = Node()
    ctx = p.stack.enter_context
    ctx(node.install())
    ctx(patch.object(core.Button, "run", lambda self: None))
    ctx(patch.object(core, "time", p))
    ctx(patch.object(web_server, "time", p))
    ctx(patch("r1_vision.node.Camera", Camera))
    vision = VisionNode(node)
    broadcast = publish(node, "mission", "progress")

    def emit(k, row):
        (broadcast if k in ("mission", "progress") else vision.emit)(k, row)

    owner = supervisor.Supervisor(p.link, vision.cameras, emit, cfg.paths)
    owner.ready_session = p.link.session
    base = BaseNode(node, p.link, ServiceGate(owner), None)
    server = core.MissionNode(node, owner, None)
    bridge = Bridge(node)
    server.tick()
    base.update()
    server.update_age()
    assert len(node.subscribers) == len(node.outputs) == 8 and len(node.services) == 7
    assert set(node.subscribers) == set(node.outputs)
    web = web_server.Web(bridge, ("127.0.0.1", 0))
    web.serve()
    p.stack.callback(web.close)
    url = "http://127.0.0.1:" + str(web.server_port)
    ctx(patch.object(kiosk_screen, "ORIGIN", url))
    return node, owner, server, bridge, url


def launch(cfg, source, phase, patched):
    with Plant(epoch=65535, patched=patched) as p:
        p.ready(cfg)
        p.step(phase)
        node, owner, server, bridge, url = attach(p, cfg)
        if source == "kiosk":
            selected = kiosk_screen.api("zone", dict(zone=2, speed_scale=0.95))
            assert selected["route_revision"] == owner.route.key
        owner.qr.code = Code(
            owner.run_id, 9, p.monotonic_ns(), "156+231+615+132", True, True, 0.0, True
        )
        server.update_age()
        server.tick()
        plan = owner.route
        assert plan and plan.zone == (2 if source == "kiosk" else 1)
        previous = owner.run_id
        positions = plan.legs
        received = bridge.feed.snapshot()[1]
        assert received["qr"]["confirmed"]
        body = {k: received["mission"][k] for k in ("route_revision", "zone", "speed_scale")}
        p.sent.clear()
        post(url, dict(body, route_revision="stale"), reject=True)
        post(url, body, origin="http://foreign.invalid", reject=True)
        split = split_rejection(url, body) if source == "web" else 0
        button = core.Button(owner, url)
        assert not button.handle(("PD1_SHORT", 2, p.monotonic_ns() - 400_000_000))
        assert not owner.running and not p.sent_commands()
        if source == "web":
            post(url, body)
        elif source == "kiosk":
            assert kiosk_screen.api("mission/start", body)["ok"]
        else:
            p.fw.plant_pd1(1)
            p.step(65)
            p.fw.plant_pd1(0)
            while not p.link.events:
                assert p.monotonic_ns() - owner.qr.code.exposure_ns < 175_000_000
                p.step(1)
            event = p.link.events.popleft()
            assert event[0] == "PD1_SHORT" and button.handle(event)
        assert owner.running and bridge.active and node.last.origin == source
        post(url, body, reject=True)
        assert not button.handle(("PD1_SHORT", 3, p.monotonic_ns()))
        assert owner.running and len(p.sent_commands()) == 0
        # Deliberately stop after the first START ACK. Never report this as a completed race.
        reached = []

        def boundary(match, route):
            state = bridge.feed.snapshot()[1]
            assert state["mission"]["run_id"] == state["qr"]["run_id"] == previous + 1
            assert not state["qr"]["text"] and not state["qr"]["latched"]
            assert owner.drive.active and owner.drive.epoch == 1 and route.legs is positions
            assert owner.route is plan and owner.report["ok"]
            assert len(owner.report["checks"]) == 6
            reached.append(owner.drive.active[0])
            raise RuntimeError("end of launch probe")

        with patch.object(supervisor.Match, "execute", boundary):
            status = node.run()
        assert reached and not status.success and status.message == "end of launch probe", (
            status.message,
            owner.report,
        )
        assert not owner.running and not owner.owner.locked() and not bridge.active
        assert owner.route is plan and owner.drive.transform and owner.run_id == previous + 1
        assert read_doc(cfg.paths.root / "r1_mission/run.json")["run_id"] == owner.run_id
        sent = p.sent_commands()
        assert [(f.name, f.payload[0]) for f in sent] == (
            [("OPS_CTRL", 1), ("OPS_CTRL", 6), ("ARM_CMD", 7), ("TRAJ_BEGIN", 0)]
            + [("TRAJ_SEG", 1)] * len(owner.drive.launch_leg.segments)
            + [("TRAJ_COMMIT", 2), ("TRAJ_CTRL", 1), ("SYS_CTRL", 1), ("ARM_CMD", 4)]
        )
        assert sent[2].fields()["axis_or_param"] == 3 and sent[-3].fields()["token"] == reached[0]
        assert p.fw.plant_proof() == 3 and p.fw.plant_commands() == 1
        if source == "pd1":
            p.step(115)
            assert not p.link.events
        if patched:
            assert owner.drive.metrics["launch_ms"] < 120
        return dict(
            origin=source,
            patched=patched,
            zone=plan.zone,
            actions=1,
            prior_code_cleared=True,
            split_rejections=split,
            first_leg_segments=len(owner.drive.launch_leg.segments),
            **owner.drive.metrics,
        )


def run(folder):
    folder = Path(folder)
    cases = [
        launch(fixture(folder / str(i)), source, phase, patched)
        for patched in (False, True)
        for i, (source, phase) in enumerate(zip(("web", "kiosk", "pd1"), (22, 402, 157)))
    ]
    return dict(
        launch=cases,
        negative=["stale route", "cross origin", "late PD1", "busy", "duplicate"],
        idl=[8, 7, 1],
        transport="synchronous ROS API double + HTTP loopback + serialized C peer",
    )
