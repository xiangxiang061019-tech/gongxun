"""Test rendered camera exposures through detection, ROS adapters and the OPS loop."""
import math
import threading
from types import SimpleNamespace as NS

import cv2
import numpy as np
import pytest

from r1_mission import station_runtime
from r1_mission.drive_plan import distance
from r1_mission.station_nudge import displacement
from r1_vision import vision_node
from r1_vision.ring_detect import RingStationDetector, load_ring_cfg, synthetic_scene
from r1_vision.stacked_detect import make_detector
from test_station_closed_loop import Rig, _node


@pytest.mark.parametrize("stage", ["ROUGH_1", "STORAGE_2"])
def test_actual_detector_to_chassis_feedback(tmp_path, monkeypatch, stage):
    r = Rig(tmp_path, stage, drift=(8., -6., .55), offset=(35., -25., 3.5))
    n = _node(r, monkeypatch)
    n._station_lock = threading.Lock()
    n._vision_rings = None
    n.get_clock = lambda:NS(now=lambda:NS(nanoseconds=round(r.time*1e9)))
    monkeypatch.setattr(station_runtime, "time", NS(monotonic=lambda:r.time))
    monkeypatch.setattr(vision_node, "RingStationDetection", lambda:NS(header=NS()))
    monkeypatch.setattr(vision_node, "RingObs", NS)
    cfg = load_ring_cfg(r.store.paths[r.layer])
    v = NS(camera="main", _algo={"stacked":{"ring_config":cfg}})
    stack = r.layer == "stacking"
    detector = make_detector(ring_config=cfg) if stack else RingStationDetector(cfg)
    convert = (vision_node.VisionNode._stacked_to_ring_msg if stack
               else vision_node.VisionNode._to_ring_msg)
    last = 0
    def expose(_):
        nonlocal last
        obs = r.captured
        if obs and obs["stamp_ns"] != last:
            last = obs["stamp_ns"]
            points = [(round(x), round(y)) for x, y in obs["centres"]]
            if stack:
                # Closed top discs coloured black, light blue and red.
                frame = np.full((1080, 1920, 3), 240, np.uint8)
                for pt, col in zip(points, [(24,23,22),(235,211,159),(15,20,215)]):
                    cv2.circle(frame, pt, 38, col, -1, cv2.LINE_AA)
            else:
                frame = synthetic_scene(points, width=1920, height=1080, seed=last%1009)
            result = detector.detect(frame)
            msg = convert(v, NS(sec=last//10**9, nanosec=last%10**9), result)
            n._on_vision_rings(msg)
        return n._read_obs("_vision_rings")
    r.session.align._frame = expose
    r.session.align._restart = detector.reset
    result = r.session.align_station()
    assert result.steps <= 3
    assert distance(r.true, r.target) < .001
    assert abs(displacement(r.true, r.target)[2]) < .4
    assert len(r.corrector.history)==1 and r.corrector.history[0].accepted
