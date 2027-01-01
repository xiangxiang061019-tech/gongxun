"""Native CAD observations, including the station consumer and the calibration veto."""

from contextlib import contextmanager
from dataclasses import replace
from types import SimpleNamespace as NS
from unittest.mock import patch
import cv2
import numpy as np

from cad_camera import scene
from r1_base.link import bits
from r1_base.protocol import Frame, pack
from r1_mission import stations
from r1_vision.ring_detect import RingCfg, RingStationDetector


def profile(case):
    return RingCfg(
        direct=True,
        body_reference_uv=(1.0, 0.0),
        predicted_span_px=300 * case.ppm,
        mask_bottom_ratio=0.86,
    )


def blocked(case, n):
    bgr = case.bgr.copy()
    xy = tuple(np.rint(case.native[n - 1]).astype(int))
    cv2.circle(bgr, xy, int(55 * case.ppm), (20, 32, 89), -1)
    return bgr


class Frames:
    def __init__(self, image):
        self.seq = 0
        self.image = image
        self.ring = self

    def monotonic_ns(self):
        return 10**12 + self.seq * 33_333_333

    @contextmanager
    def latest(self, last, timeout):
        assert last == self.seq
        self.seq += 1
        yield NS(seq=self.seq, exposure_ns=self.monotonic_ns(), bgr=self.image)


def observe(case, cfg, missing, *, calibrating=False, reverse=False):
    status = Frame("ROBOT_STATE", 1, pack("ROBOT_STATE", sys_flags=bits("STOPPED"))).fields()
    frames = Frames(blocked(case, missing) if missing else case.bgr)
    messages = []
    with patch.object(stations, "time", frames):
        try:
            centers = stations.observe_rings(
                frames,
                lambda: status,
                cfg,
                case.lens,
                lambda channel, row: messages.append(row),
                all_three=calibrating,
                seconds=0.115,
            )
        except TimeoutError as exc:
            assert calibrating and missing and "标定必须同时看到三个实体环" in str(exc)
            assert frames.seq == 4 and all(row["inferred"] == missing for row in messages)
            return None
    assert not (calibrating and missing)
    assert frames.seq == 4 and len(centers) == 3 and len(messages) == frames.seq
    last = messages[-1]
    assert last["inferred"] == (4 - missing if reverse else missing)
    assert last["detected"] and len(last["x_px"]) == len(last["y_px"]) == 3
    assert np.array_equal(np.column_stack((last["x_px"], last["y_px"])), centers)
    error = np.linalg.norm(np.asarray(centers) - case.native[:: -1 if reverse else 1], axis=1)
    assert max(error) < 0.015, error
    return float(max(error))


def run(folder):
    case = scene(seed=14, yaw=3.5, origin=(956.22, 570.12))
    bare = profile(case)
    clear = RingStationDetector(bare, optics=case.lens).detect(case.bgr)
    assert clear.detected and clear.solved_centers_px == clear.centers_px
    anchored = replace(bare, reference_centers_px=clear.centers_px)
    errors = []
    vetoed = []
    for n in (1, 2, 3):
        img = blocked(case, n)
        hit = RingStationDetector(anchored, optics=case.lens).detect(img)
        assert hit.detected and hit.scope == "occlusion" and hit.missing_ring == n
        assert len(hit.rings) == len(hit.centers_px) == 2
        assert np.allclose(case.lens.native(hit.level_centers), hit.solved_centers_px)
        errors.append(observe(case, anchored, n))
        assert observe(case, anchored, n, calibrating=True) is None
        vetoed.append(n)
        flipped = replace(anchored, ring1_side="right", reference_centers_px=clear.centers_px[::-1])
        errors.append(observe(case, flipped, n, reverse=True))
    errors.append(observe(case, bare, 2))
    errors.append(observe(case, bare, 0, calibrating=True))

    # Retain the two true detections, with no identity anchor and either
    # the left or the right ring hidden. No frame may bootstrap a false lock.
    ambiguous = 0
    for x in (633, 821, 960, 1110, 1287):
        row = scene(seed=x, origin=(x, 552))
        for n in (1, 3):
            det = RingStationDetector(profile(row), optics=row.lens)
            for _ in range(3):
                hit = det.detect(blocked(row, n))
                assert not hit.detected and not hit.stable and hit.scope != "occlusion", (x, n, hit)
                assert not hit.guidance_px, (x, n, hit)
                ambiguous += 1

    # Shift the anchor towards the alternative assignment or away from it.
    # Even a runner-up above the absolute threshold must count for the gap.
    step = case.level[2] - case.level[1]
    decisions = {}
    for shift, valid in (
        (-0.37, True),
        (-0.38, False),
        (-0.50, False),
        (0.44, True),
        (0.46, False),
    ):
        ref = tuple(map(tuple, case.lens.native(case.level + step * shift)))
        det = RingStationDetector(replace(bare, reference_centers_px=ref), optics=case.lens)
        hit = det.detect(blocked(case, 3))
        assert hit.detected == valid and (not valid or hit.missing_ring == 3), (shift, hit)
        decisions[str(shift)] = valid

    # Use the actual sensor edge, not the undistorted frame boundary. Record
    # projected overhang in pixels and the corresponding distance in the plane.
    guides = []
    for x in (100, 145, 180, 232, 290, 1700, 1750, 1800, 1840):
        row = scene(seed=1, origin=(x, 556))
        miss = 1 if x < 960 else 3
        hit = RingStationDetector(profile(row), optics=row.lens).detect(row.bgr)
        assert hit.scope == "partial_pair" and not hit.detected and not hit.stable
        assert hit.recovery_cue and hit.missing_ring == miss and len(hit.rings) == 2
        cue = hit.recovery_cue
        guide = np.asarray(hit.guidance_px)
        expected = (959.5, 539.5) - row.native[1]
        assert np.linalg.norm(guide - expected) < 0.05, (x, hit, expected)
        assert (
            np.linalg.norm(np.array((cue.center_x, cue.center_y)) + guide - [959.5, 539.5]) < 0.01
        )
        edge = 0 if miss == 1 else 1919
        limit = row.lens.points([edge, row.native[miss - 1][1]])[0]
        excess = 47.5 + (1 if edge else -1) * (row.level[miss - 1][0] - limit) / row.ppm
        guides.append(dict(x=x, missing=miss, guide=guide.tolist(), rim_overhang_mm=float(excess)))
    for code in (1, 3):
        assert any(r["missing"] == code and r["rim_overhang_mm"] > 21 for r in guides)
    both = scene(
        seed=4,
        origin=(550, 550),
        tilt=0,
        ppm=5.5,
        texture=False,
        shadow=False,
        glint=False,
        supersample=2,
    )
    hit = RingStationDetector(profile(both), optics=both.lens).detect(both.bgr)
    assert not hit.detected and not hit.guidance_px and not hit.recovery_cue
    return dict(
        both_clipped_rejected=True,
        recovered=3,
        calibration_refusals=vetoed,
        reversed_order=3,
        max_error_px=max(errors),
        ambiguous_frames=ambiguous,
        anchor_offsets=decisions,
        partial_pair=guides,
    )
