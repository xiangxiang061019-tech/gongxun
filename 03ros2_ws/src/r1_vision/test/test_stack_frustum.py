"""Optical acceptance scenes for Figure 5 parts on 150 mm centres."""
import math

import cv2
import numpy as np
import pytest

from r1_vision.ring_detect import RingCfg
from r1_vision.stacked_detect import make_detector
from r1_vision.stacked_tops import top_triplet


# Red, yellow, blue, green, black, pale blue including low-saturation PLA.
COLORS = [(12, 24, 202), (20, 200, 239), (207, 52, 28),
          (30, 142, 21), (32, 32, 32), (240, 227, 176)]
PTS = ((533, 530), (960, 540), (1387, 550))


def station(ids, *, caps="flat", side=.73, points=PTS, printed=True, reflection=True):
    image = np.full((1080, 1920, 3), 248, np.uint8)
    for j, ((x, y), color) in enumerate(zip(points, ids)):
        if printed:
            for dia in (53, 61, 69, 77, 85, 95):
                cv2.circle(image, (x, y), round(dia*2.844/2), (22,)*3, 3, cv2.LINE_AA)
        if not color:
            continue
        body = COLORS[color-1]
        # 2.844 px/mm gives a 142 px tangential diameter. Height elongates
        # the two off-axis silhouettes radially, not across their width.
        aspect = side if j != 1 else 1.
        cv2.ellipse(image, (x, y), (round(71/aspect), 71), 4, 0, 360, body, -1, cv2.LINE_AA)
        cap = (x+(j-1)*round(60*.18), y)
        if caps != "flat":
            delta = -7 if caps == "weak" else (36 if color == 5 else -50)
            top = tuple(max(0, min(255, v+delta)) for v in body)
            cv2.ellipse(image, cap, (46, round(46*aspect)), 4, 0, 360, top, -1, cv2.LINE_AA)
        if reflection:
            cv2.ellipse(image, (cap[0]-18, y-12), (11, 5), -20, 0, 360,
                        (251, 251, 251), -1, cv2.LINE_AA)
    return image


@pytest.mark.parametrize("ids", [(k,)*3 for k in range(1, 7)]+[(5, 6, 1), (4, 2, 3)])
@pytest.mark.parametrize("caps", ["flat", "weak", "separate"])
def test_three_whole_frustums(ids, caps):
    frame = station(ids, caps=caps)
    report = {}
    obs = top_triplet(frame, RingCfg(), diagnostics=report)
    assert obs and obs["confidence"] >= .90, report
    assert max(math.dist(p,q) for p,q in zip(PTS,obs["centers"])) < 1.
    assert obs["radius"] == pytest.approx(71., abs=2.)
    detector = make_detector(ring_config=RingCfg())
    for i in range(3):
        state = detector.detect(frame)
        assert state.detected and state.stable == (i == 2), state.detail
        assert math.dist(state.middle_center_px, PTS[1]) < 1.
    assert state.station_yaw_deg == pytest.approx(math.degrees(math.atan2(20,854)), abs=.15)


@pytest.mark.parametrize("side", [.62, .70, .8, .90])
def test_black_ellipse(side):
    obs = top_triplet(station((5,5,5), side=side), RingCfg())
    assert obs and math.dist(obs["middle"], PTS[1]) < .8


@pytest.mark.parametrize("ids", [(0,0,0), (1,0,0), (0,5,0), (0,0,6), (5,0,5), (1,4,0), (0,6,2)])
@pytest.mark.parametrize("calibrated", [True, False])
def test_paper_and_missing_parts(ids, calibrated):
    frame = station(ids, caps="separate")
    cfg = (RingCfg(reference_centers_px=PTS, image_to_station_affine=((.351,0.),(0.,-.351)))
           if calibrated else RingCfg())
    assert top_triplet(frame,cfg) is None
    obs = make_detector(ring_config=cfg).detect(frame)
    count = sum(bool(cid) for cid in ids)
    assert not obs.detected and not obs.stable and "候选="+str(count) in obs.detail, obs.detail
    if not count:
        assert "第一层物料" in obs.detail
    print(ids, calibrated, obs.detail)


@pytest.mark.parametrize("size", [(.20, .33, .33), (.23, .32, .22),
                                  (.33, .33, .19), (.44, .44, .44), (.12, .12, .12)])
def test_size_mixing_rejected(size):
    frame = station((0,0,0), printed=False)
    for p,ratio in zip(PTS,size):
        cv2.circle(frame, p, round(427*ratio/2), (30,)*3, -1, cv2.LINE_AA)
    det = make_detector(ring_config=RingCfg()).detect(frame)
    assert not det.detected and "尺度" in det.detail, det.detail


def test_different_locations_remain_ambiguous():
    frame = station((5,1,2), printed=False, caps="separate")
    for x,y in PTS:
        cv2.circle(frame, (x,y+310), 71, (26,)*3, -1, cv2.LINE_AA)
    assert top_triplet(frame, RingCfg()) is None


def test_collinearity_and_jitter():
    frame = station((1,2,6), points=(PTS[0],(960,605),PTS[2]))
    result = make_detector(ring_config=RingCfg()).detect(frame)
    assert not result.detected and "共线等距" in result.detail
    d = make_detector(ring_config=RingCfg(stable_frame_count=1, maximum_center_jitter_px=8.))
    for i,dx in enumerate((0, 4, 0, 0, 0)):
        obs = d.detect(station((1,2,6), points=[(x+dx,y) for x,y in PTS]))
        assert obs.detected and obs.stable == (i == 4)


def test_low_relief_with_merged_body_uses_clahe(monkeypatch):
    frame = np.full((630, 1160, 3), 228, np.uint8)
    for x in (240, 565, 890):
        cv2.rectangle(frame, (x-83,220), (x+83,390), (56,)*3, -1)
        cv2.circle(frame, (x,305), 33, (45,)*3, -1, cv2.LINE_AA)
    calls = []
    create = cv2.createCLAHE
    def spy(**params):
        calls.append(params)
        return create(**params)
    monkeypatch.setattr(cv2, "createCLAHE", spy)
    result = top_triplet(frame, RingCfg())
    assert calls == [dict(clipLimit=2.,tileGridSize=(6,4))]
    assert result and math.dist(result["middle"],(565,305)) <= .8


@pytest.mark.parametrize("cap", [0, 1, 2])
def test_foreshortened_bodies_cannot_join_one_cap(cap):
    frame = station((0,0,0), printed=False)
    for k,p in enumerate(PTS):
        axes = (49,49) if k == cap else (71,110)
        cv2.ellipse(frame, p, axes, 0, 0, 360, (20,)*3, -1, cv2.LINE_AA)
    assert top_triplet(frame, RingCfg()) is None


@pytest.mark.parametrize("ratio", [.14, .24, .27, .33, .39, .42])
def test_both_scale_ranges(ratio):
    frame = station((0,0,0), printed=False)
    for p in PTS:
        cv2.circle(frame, p, round(427*ratio/2), (26,)*3, -1, cv2.LINE_AA)
    assert top_triplet(frame, RingCfg())


def test_calibrated_printed_line_cannot_override_missing_body(monkeypatch):
    cfg = RingCfg(reference_centers_px=PTS, image_to_station_affine=((.351,0.),(0.,-.351)))
    d = make_detector(ring_config=cfg)
    # Force an otherwise successful geometric reconstruction, even on empty paper.
    monkeypatch.setattr(d, "_raw_detection", lambda f: dict(
        centers=PTS, middle=PTS[1], radius=135., confidence=.96, yaw=1.34,
        segments=(), top_angle=None, bottom_angle=None))
    for ids in ((0,0,0),(1,0,0),(0,6,5)):
        out = d.detect(station(ids))
        assert not out.detected and not out.stable and "候选=" in out.detail
