"""Calibrated units and binding tests. Never issue motor commands."""
import json
import math

import pytest

from r1_mission.station_calibration import (
    CalibrationError, StationStore, check_view, mapping_from, pixel_motion, solve_table, view_pose,
)
from r1_mission.visual_align import load_align_config

VIEW = dict(z=130., x=25., r=-90.)


def transform(deg, mirror, point):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    x, y = point
    return (c*x-mirror*s*y, s*x+mirror*c*y)


@pytest.mark.parametrize("degree", [90., 180., -90., 0.])
@pytest.mark.parametrize("mirror", [-1., 1.])
def test_actual_map_solve(tmp_path, degree, mirror):
    store = StationStore(tmp_path/"station_align.json", tmp_path/"ring_station.json")
    origin = 860., 603.
    def pixel(dx, dy):
        u, v = transform(degree, mirror, (dx/.4, dy/.4))
        return (origin[0]+u, origin[1]+v)
    def triple(x, y, z):
        # Linear lever error on rotation. Camera axes may be mirrored.
        a = math.radians(-z)
        return [pixel(-x+.8*z+d*math.cos(a), -y-.4*z+d*math.sin(a))
                for d in (-150.,0.,150.)]
    samples = [(30.,-.1,0.),(.2,29.9,0.),(.1,0.,3.95)]
    store.reference("turntable", VIEW, [origin], radius=370.)
    table = store.solve("turntable", VIEW,
        [([pixel(-x,-y)],(x,y,0.)) for x,y,_ in samples[:2]], store.read("turntable"))
    assert table.correction([pixel(13.,-26.)]) == pytest.approx((13.,-26.,0.),abs=1e-7)
    store.reference("rings", VIEW, triple(0.,0.,0.))
    result = store.solve("rings", VIEW, [(triple(*s),s) for s in samples], store.read("rings"))
    assert result.correction(triple(33.,-23.,3.5)) == pytest.approx((-33.,23.,-3.5),abs=1e-4)
    # 3x3 maps *station* mm. Its spatial block composed with the
    # pixel affine must equal the learned turntable map.
    for a,b in zip(pixel_motion(result.affine, result.matrix),table.matrix):
        assert a == pytest.approx(b,abs=1e-6)
    assert abs(result.matrix[2][2]) == pytest.approx(1.,abs=1e-6)


@pytest.mark.parametrize("bad", [[[3.44,0],[0,-3.44]], [[.3,0],[.2,0]],
                                [[float("nan"),0],[0,.4]], [[.4,.2],[.4,.21]],
                                [[.08,0],[0,.49]], [[.4,0],[0,float("inf")]]])
def test_invalid_params(tmp_path, bad):
    f = tmp_path/"align.json"
    doc = dict(turntable=dict(image_to_body_mm=bad, calibrated_view_pose=VIEW,
                              ref_x_px=960., ref_y_px=540.))
    f.write_text(json.dumps(doc), encoding="utf8")
    with pytest.raises(ValueError):
        load_align_config(f)
    with pytest.raises(CalibrationError):
        mapping_from(doc, "turntable", VIEW)


def test_boundaries_and_ambiguous_view():
    check_view(VIEW, dict(VIEW,z=133.,x=30.))
    check_view(VIEW, dict(VIEW,r=270.))
    for new in [dict(VIEW,z=133.01),dict(VIEW,x=30.01),dict(VIEW,r=-74.99)]:
        with pytest.raises(CalibrationError, match="观测位已修改"):
            check_view(VIEW, new)
    with pytest.raises(CalibrationError, match="光心偏置未知"):
        check_view(VIEW,dict(VIEW,r=-85.))
    with pytest.raises(CalibrationError):
        check_view(None, VIEW)


def test_two_heights_and_atomic_failure(tmp_path):
    store=StationStore(tmp_path/"align.json",tmp_path/"ring_station.json")
    docs={"place_view":dict(VIEW,stack_z=151.)}
    stack=view_pose(docs,"stacking")
    pts=((200.,400.),(575.,400.),(950.,400.))
    shifted=tuple((x+10,y+20) for x,y in pts)
    store.reference("rings",VIEW,pts)
    first=store.paths["rings"].read_bytes()
    store.reference("stacking",stack,shifted)
    assert store.paths["rings"].read_bytes() == first
    assert store.load("stacking",stack,reference_only=True).ref == shifted[1]
    assert store.load("rings",VIEW,reference_only=True).ref == pts[1]
    with pytest.raises(CalibrationError):
        store.load("stacking",VIEW,reference_only=True)
    with pytest.raises(CalibrationError):
        store.load("rings",VIEW)
    with pytest.raises(ValueError):
        store.solve("rings", VIEW, [(pts,(0,0,0))]*3, store.read("rings"))
    assert store.paths["rings"].read_bytes() == first
    docs["place_view"]["stack_z"]=None
    assert view_pose(docs,"stacking")==VIEW


def test_atomic_update_and_profile_limits(tmp_path):
    store=StationStore(tmp_path/"align.json",tmp_path/"ring_station.json")
    store.paths["turntable"].write_text(json.dumps({"vendor":"keep","rings":{"vendor":2},
        "station_offsets_mm":{"ROUGH_1":{"forward_mm":15},"RAW_PICK_1":{"left_mm":4}}}))
    store.reference("turntable",VIEW,[(510.,444.)])
    doc=store.read("turntable")
    assert doc["vendor"]=="keep" and doc["rings"]=={"vendor":2}
    assert store.offset("ROUGH_1")== (15.,0.)
    assert store.offset("STORAGE_2")== (0.,0.)
    with pytest.raises(CalibrationError):
        store.offset("RAW_PICK_1")
    with pytest.raises(CalibrationError):
        store.solve("turntable", VIEW, [], dict(doc,vendor=1))
    with pytest.raises(CalibrationError):
        solve_table((0,0), [((100,100),(30,0)),((100.01,100),(0,30))])
