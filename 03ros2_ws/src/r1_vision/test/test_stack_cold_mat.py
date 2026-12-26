"""1920x1080 Figure 5 frustums reconstructed from measured HSV and ellipse axes."""
import math

import cv2
import numpy as np
import pytest

from r1_vision import stacked_tops as tops
from r1_vision.ring_detect import RingCfg
from r1_vision.stacked_detect import make_detector


CENTERS = ((273, 541), (741, 573), (1155, 620))
AXES = ((145, 250), (139, 152), (132, 181))  # full minor and major diameters
# The low-saturation blue deliberately needs pale, not chroma.
HSV = {"Y": (27, 195, 232), "G": (66, 176, 176), "R": (1, 210, 217),
       "B": (96, 68, 208), "P": (96, 31, 224), "K": (0, 0, 35)}


def bgr(hsv):
    return tuple(map(int, cv2.cvtColor(np.uint8([[hsv]]), cv2.COLOR_HSV2BGR)[0, 0]))


def scene(ids="YGR", *, seed=1, saturation=18, flood=False, printed=False,
          jagged=True, jpeg=False):
    back = (93, 32, 170) if flood else (80, saturation, 170)
    frame = np.full((1080, 1920, 3), bgr(back), dtype=np.uint8)
    rng = np.random.default_rng(seed)
    for k, (p, axes, cid) in enumerate(zip(CENTERS, AXES, ids)):
        if printed:
            for d in (53, 61, 69, 77, 85, 95):
                cv2.circle(frame, p, round(d * 2.84/2), (23,)*3, 3, cv2.LINE_AA)
        if cid == "-":
            continue
        minor, major = axes
        theta = math.radians((4, 7, 8)[k])
        t = np.linspace(0., 2.*np.pi, 360, endpoint=False)
        dr = rng.normal(0., (.78, .83, 1.13)[k] if jagged else 0., len(t))
        u, v = (.5*major+dr)*np.cos(t), (.5*minor+dr)*np.sin(t)
        xx = p[0]+u*math.cos(theta)-v*math.sin(theta)
        yy = p[1]+u*math.sin(theta)+v*math.cos(theta)
        contour = np.rint(np.column_stack((xx, yy))).astype(np.int32)
        cv2.fillPoly(frame, [contour], bgr(HSV[cid]))
        cv2.ellipse(frame, (p[0]-18, p[1]-12), (14, 6), -30, 0, 360, (250,)*3, -1)
    if jpeg:
        ok, data = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 85])
        assert ok
        frame = cv2.imdecode(data, cv2.IMREAD_COLOR)
    return frame


def metrics(faces):
    a, b, c = sorted(faces)
    spacing = math.dist(a[:2], c[:2])/2.
    diameters = [p[2] for p in (a, b, c)]
    mid = ((a[0]+c[0])/2., (a[1]+c[1])/2.)
    return (max(diameters)/min(diameters), math.dist(mid, b[:2])/spacing,
            [d/spacing for d in diameters])


@pytest.mark.parametrize("sat", [14, 18, 20])
@pytest.mark.parametrize("ids", ["YGR", "BBB", "KKK", "BKP"])
def test_cold_mat_three_solid_frustums(sat, ids):
    cam = make_detector(ring_config=RingCfg())
    for i in range(3):
        frame = scene(ids, seed=1+i, saturation=sat)
        if not i:
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            old = cv2.inRange(hsv, (80, 12, 105), (126, 255, 255))
            assert cv2.countNonZero(old) > .90*old.size
            color, black = tops._masks(frame)
            assert not (color | black)[:400].any()
            assert tops.solid_centers(frame, CENTERS)
        info = {}
        good = tops.top_triplet(frame, RingCfg(), diagnostics=info)
        assert good and info == {"count": 3, "reason": ""}
        assert max(math.dist(p, q) for p, q in zip(CENTERS, good["centers"])) < 1.
        obs = cam.detect(frame)
        assert obs.detected and obs.stable == (i == 2), obs.detail
        assert math.dist(obs.middle_center_px, CENTERS[1]) < 1.


def test_measured_jagged_ellipses_on_first_pass(monkeypatch):
    frame = scene()
    raw, _ = tops._masks(frame)
    contours, _ = cv2.findContours(raw, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    assert len(contours) == 3
    for c in contours:
        assert 4*math.pi*cv2.contourArea(c)/cv2.arcLength(c, True)**2 < .69

    def unexpected(*args, **kwargs):
        pytest.fail("full solid bodies should not need the edge passes")

    monkeypatch.setattr(cv2, "Canny", unexpected)
    found = sorted(next(tops._face_sets(frame, {})))
    assert len(found) == 3
    for (x, y, d), p, (minor, _) in zip(found, CENTERS, AXES):
        assert math.dist((x, y), p) < 1. and abs(d-minor) < 2.
    spread, relative_mid, ratios = metrics(found)
    assert spread <= 1.15 and relative_mid <= .080
    assert min(ratios) > .29 and max(ratios) < .34
    obs = tops.top_triplet(frame, RingCfg())
    assert obs["radius"] == pytest.approx(139/2, abs=1.)
    assert obs["yaw"] == pytest.approx(math.degrees(math.atan2(79, 882)), abs=.1)


@pytest.mark.parametrize("ids", ["YGR", "BKP", "KKK", "PBP"])
@pytest.mark.parametrize("jpeg", [False, True])
def test_printed_rings_below_bodies(ids, jpeg):
    frame = scene(ids, seed=18, printed=True, jpeg=jpeg)
    info = {}
    obs = tops.top_triplet(frame, RingCfg(), diagnostics=info)
    assert info["count"] == 3 and obs, info
    assert max(math.dist(p, q) for p, q in zip(CENTERS, obs["centers"])) < 1.
    assert abs(2*obs["radius"]-139) < 5.


@pytest.mark.parametrize("n", [1500, 1501])
def test_pale_flood_boundary_and_mask_independence(n):
    frame = np.full((100, 100, 3), bgr((80, 14, 170)), np.uint8)
    frame.reshape(-1, 3)[:n] = bgr(HSV["P"])
    frame[80, 0] = bgr(HSV["R"])
    frame[80, 1] = bgr(HSV["K"])
    color, black = tops._masks(frame)
    assert cv2.countNonZero(color) == (n if n == 1500 else 0)+1
    assert color[80, 0] and black[80, 1] and cv2.countNonZero(black) == 1


def test_flood_discards_only_pale_even_in_calibrated_core_check():
    empty = scene("---", flood=True, printed=True)
    assert not tops.solid_centers(empty, CENTERS)
    assert tops.top_triplet(empty, RingCfg()) is None
    real = scene("KBG", flood=True)
    assert tops.solid_centers(real, CENTERS)
    assert tops.top_triplet(real, RingCfg())
    # A true pale-blue cap can fill its ROI without flooding the image.
    assert tops.solid_centers(scene("PPP"), CENTERS)


@pytest.mark.parametrize("ids", ["---", "Y--", "-K-", "--B", "BK-", "K-P", "-YR"])
@pytest.mark.parametrize("calibrated", [False, True])
def test_cold_ink_or_missing_never_pass(ids, calibrated):
    cfg = (RingCfg(reference_centers_px=CENTERS, image_to_station_affine=((.351,0.),(0.,-.351)))
           if calibrated else RingCfg())
    cam = make_detector(ring_config=cfg)
    count = 3 - ids.count("-")
    for jpeg in (False, True):
        frame = scene(ids, printed=True, jpeg=jpeg)
        info = {}
        assert tops.top_triplet(frame, cfg, diagnostics=info) is None
        assert info["count"] == count
        obs = cam.detect(frame)
        assert not obs.detected and not obs.stable, obs.detail
        assert f"候选={count}" in obs.detail


@pytest.mark.parametrize("cap", [0, 1, 2])
def test_measured_50mm_bodies_do_not_pair_with_30mm_cap(cap):
    ids = list("YGR")
    ids[cap] = "-"
    image = scene("".join(ids))
    cv2.circle(image, CENTERS[cap], 43, bgr(HSV["B"]), -1, cv2.LINE_AA)
    info = {}
    assert tops.top_triplet(image, RingCfg(), diagnostics=info) is None
    assert info["count"] == 3 and "尺度" in info["reason"]


def test_three_bodies_preferred_over_concentric_caps():
    frame = scene("YGR")
    for p in CENTERS:
        cv2.circle(frame, p, 43, bgr(HSV["K"]), -1, cv2.LINE_AA)
    obj = tops.top_triplet(frame, RingCfg())
    assert obj and obj["radius"] == pytest.approx(69.5, abs=1.)
    assert max(math.dist(p, q) for p, q in zip(CENTERS, obj["centers"])) < 1.
