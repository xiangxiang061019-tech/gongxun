"""Camera -> production detector -> message adapters -> real station session, ROS-free."""
import math
import threading
from types import SimpleNamespace as NS

import cv2
import numpy as np
import pytest

from r1_mission import field_layout, station_runtime
from r1_mission.drive_plan import distance
from r1_mission.look_and_move import NoTarget
from r1_mission.station_calibration import StationStore
from r1_mission.station_nudge import body_target, displacement
from r1_vision import vision_node
from r1_vision.ring_detect import RingCfg, load_ring_cfg
from r1_vision.stacked_detect import make_detector
from test_station_closed_loop import Rig, _node, seed_config


def rendered(points, occupied):
    image = np.full((1080, 1920, 3), 246, np.uint8)
    for j, ((u, v), color) in enumerate(zip(points, [(34,)*3,(240,227,176),(12,30,201)])):
        # Transform the rig's 2.5 px/mm model to measured 2.844 px/mm.
        p = (round(960+(u-960)*.4*2.844), round(540+(v-540)*.4*2.844))
        for dia in (53, 61, 69, 77, 85, 95):
            cv2.circle(image, p, round(2.844*dia/2), (18,)*3, 3, cv2.LINE_AA)
        if occupied:
            cv2.ellipse(image, p, (90 if j != 1 else 71, 71), 3, 0, 360, color, -1, cv2.LINE_AA)
            cv2.circle(image, (p[0]+(j-1)*10,p[1]-13), 8, (245,)*3, -1)
    return image


def camera(r, monkeypatch, *, occupied=True):
    node = _node(r, monkeypatch)
    node._station_lock = threading.Lock()
    node._vision_rings = None
    node.get_clock = lambda: NS(now=lambda:NS(nanoseconds=round(r.time*1e9)))
    monkeypatch.setattr(station_runtime, "time", NS(monotonic=lambda:r.time))
    monkeypatch.setattr(vision_node, "RingStationDetection", lambda: NS(header=NS()))
    monkeypatch.setattr(vision_node, "RingObs", NS)
    path = r.store.paths["stacking"]
    cfg = load_ring_cfg(path) if path.exists() else RingCfg()
    detector = make_detector(ring_config=cfg)
    v = NS(camera="main", _algo={"stacked":{"ring_config":cfg}})
    stamp = 0
    def mode(name, clear):
        detector.reset()
        return r.mode(name, clear)
    def expose(layer):
        nonlocal stamp
        assert layer == "stacking" and r.frame_kind == "ring_stacking"
        obs = r.captured
        if obs and obs["stamp_ns"] != stamp:
            stamp = obs["stamp_ns"]
            state = detector.detect(rendered(obs["centres"], occupied))
            msg = vision_node.VisionNode._stacked_to_ring_msg(
                v, NS(sec=stamp//10**9, nanosec=stamp%10**9), state)
            node._on_vision_rings(msg)
        return node._read_obs("_vision_rings")
    r.session.vision = mode
    r.session.align._frame = expose


def test_storage_reference_micro_align(tmp_path, monkeypatch):
    r = Rig(tmp_path, "STORAGE_2", delay=.20)
    layout = field_layout.default_layout()
    r.field = field_layout.dynamic_field(layout)
    r.nominal = r.true = r.target = field_layout.locations(layout)["STORAGE"]
    r.readings.clear()
    r.update_odom()
    r.store = StationStore(tmp_path/"profile.json", tmp_path/"rings.json")
    seed_config(r.store, "rings")
    first = r.store.paths["rings"].read_bytes()
    assert not r.store.paths["stacking"].exists()
    for action in ("reference", "micro"):
        r.setup()
        camera(r, monkeypatch)
        r.session.calibrate(action)
        assert r.store.paths["rings"].read_bytes() == first
        assert r.store.read(r.layer)["calibrated_view_pose"]["z"] == r.poses["place_view"]["stack_z"]
    assert r.store.read(r.layer)["micro_calibration"]["complete"]
    moves = [x for x in r.trace if x["type"] == "move"]
    assert [m["action"] for m in moves] == [
        "微动 X", "OPS 回原位", "微动 Y", "OPS 回原位",
        "微动 Yaw", "OPS 回原位"]
    for m in moves:
        dx, dy, da = [a-b for a,b in zip(m["actual"], m["requested"])]
        assert math.hypot(dx,dy) <= 2.5 and abs(da) <= .50
        assert m["min_clearance_mm"] >= 4.
        print(m["action"], tuple(round(a,4) for a in m["actual"]), m["min_clearance_mm"])
    assert not any(r.vel_out)
    r.true = body_target(r.target, 18., 16., 2.5)
    r.advance(.4)
    r.setup()
    camera(r, monkeypatch)
    result = r.session.align_station()
    xy = distance(r.true, r.target)*1000
    yaw = abs(displacement(r.true, r.target)[2])
    assert xy < 1. and yaw <= .4 and 1 <= result.steps <= 3
    assert result.aligned and not result.fallback and not any(r.vel_out)
    assert len(r.corrector.history)==1 and r.corrector.history[0].accepted
    assert first == r.store.paths["rings"].read_bytes()
    print("STORAGE_2 calibrated, steps",result.steps,"true residual mm/deg",round(xy,4),round(yaw,4))


@pytest.mark.parametrize("allow", [False, True])
def test_no_material_detail_and_fallback(tmp_path, monkeypatch, allow):
    r = Rig(tmp_path, "STORAGE_2")
    r.fallback = allow
    camera(r, monkeypatch, occupied=False)
    if not allow:
        with pytest.raises(NoTarget, match="连续 3 帧未见目标.*候选=0.*第一层物料") as err:
            r.session.align_station()
        print(err.value)
    else:
        result = r.session.align_station()
        assert result.fallback and not result.aligned
    assert not r.corrector.history and not any(r.vel_out)


@pytest.mark.parametrize("detail", ["", "主配置=无候选；宽半径CLAHE=边沿短弧"])
def test_missing_turntable_appends_only_nonempty_detail(tmp_path, detail):
    r = Rig(tmp_path, "RAW_PICK_1")
    r.lost = True
    r.session.align._frame = lambda layer: dict(r.captured, detail=detail) if r.captured else {}
    with pytest.raises(NoTarget) as err:
        r.session.calibrate("reference")
    assert str(err.value) == "turntable 连续 5 帧未见目标"+(f" ({detail})" if detail else "")
    assert not any(r.vel_out)
