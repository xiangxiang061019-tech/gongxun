"""Synthetic optics, no camera or ROS graph."""
import itertools
import json
import math

import numpy as np
import pytest
import cv2

from r1_vision.ring_detect import RingCfg, RingStationDetector, load_ring_cfg, synthetic_scene
from r1_vision.stacked_detect import make_detector
from r1_vision.stacked_tops import top_triplet

BGR = [(15, 20, 215), (22, 170, 25), (210, 60, 12),
       (15, 208, 250), (24, 23, 22), (235, 211, 159)]


def scene(ids, tilt=4., vertical=False, black_ink=True):
    frame = np.full((980, 1180, 3), 240, dtype=np.uint8)
    a = math.radians(tilt+(90. if vertical else 0.))
    centers = [(round(607+d*math.cos(a)), round(484+d*math.sin(a))) for d in (-330, 0, 330)]
    for p, colour in zip(centers, ids):
        if black_ink:
            for r in (67, 74, 82, 89, 97, 104):
                cv2.circle(frame, p, r, (20,)*3, 3, cv2.LINE_AA)
        if colour:
            cv2.circle(frame, p, 33, BGR[colour-1], -1, cv2.LINE_AA)
            cv2.circle(frame, (p[0]-10, p[1]-10), 4, (230, 230, 230), -1)
    ok, data = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 82])
    assert ok
    return cv2.imdecode(data, cv2.IMREAD_COLOR), centers


@pytest.mark.parametrize("ids", list(itertools.combinations(range(1, 7), 3)))
def test_six_colour_caps(ids):
    frame, centers = scene(ids)
    obj = top_triplet(frame, RingCfg())
    assert obj is not None
    assert max(math.dist(a, b) for a, b in zip(obj["centers"], centers)) < .8
    assert obj["yaw"] == pytest.approx(4., abs=.2)


def test_top_without_reference_then_independent_stacked_calibration():
    frame, expected = scene((5, 6, 1), vertical=True)
    det = make_detector(ring_config=RingCfg())
    for _ in range(4):
        obs = det.detect(frame)
    assert obs.detected and obs.stable
    assert math.dist(obs.middle_center_px, expected[1]) < .8
    cfg = RingCfg(reference_centers_px=tuple(expected),
                  reference_yaw_deg=94., image_to_station_affine=((0., .455), (.455, 0.)))
    det = make_detector(ring_config=cfg)
    for _ in range(4):
        obs = det.detect(frame)
    assert obs.detected and obs.stable and obs.within_tolerance
    assert abs(obs.angle_error_deg) < .3
    blank = np.full_like(frame, 255)
    assert not det.detect(blank).detected


def test_ink_and_ambiguous_coverage_not_faces():
    for ids in ((0, 0, 0), (5, 0, 6), (5, 0, 0)):
        frame, _ = scene(ids)
        assert top_triplet(frame, RingCfg()) is None
    frame, _ = scene((1, 2, 5), black_ink=False)
    frame[205:340] = 240
    for u in (280, 610, 940):
        cv2.circle(frame, (u, 274), 33, (30,)*3, -1)
    assert top_triplet(frame, RingCfg()) is None


def test_uncalibrated_then_partial_middle_only():
    original = ((380., 360.), (640., 360.), (900., 360.))
    det = RingStationDetector(RingCfg(reference_centers_px=original,
                                    image_to_station_affine=((.577, 0.),(0., -.577))))
    frame = synthetic_scene(centers=original)
    for _ in range(4):
        full = det.detect(frame)
    assert full.stable and full.detected
    frame[:, :530] = 255
    frame[:, 750:] = 255
    for _ in range(4):
        partial = det.detect(frame)
    assert not partial.detected and not partial.stable
    assert partial.scope == "partial" and len(partial.rings) == 1
    assert math.dist(partial.centers_px[0], original[1]) < 1.
    frame = synthetic_scene(centers=original)
    frame[:, 520:] = 255
    assert not det.detect(frame).rings


@pytest.mark.parametrize("matrix", [[[.25, 0], [0, 0]], [[.22, 0], [0, 3.44]],
                                     [[.22, 0], [0, float("nan")]]])
def test_ring_file_invalid_scale(tmp_path, matrix):
    path = tmp_path/"ring_station.json"
    path.write_text(json.dumps({"reference":{"image_to_station_affine": matrix}}))
    with pytest.raises(ValueError):
        load_ring_cfg(path)
