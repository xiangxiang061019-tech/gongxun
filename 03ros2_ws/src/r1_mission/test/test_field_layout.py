import copy
import math
import pytest
from types import SimpleNamespace as NS
from r1_mission import field_layout as fl
from r1_mission.field_planning import preview
from r1_mission.drive_plan import Pose, SWEEP_MARGIN
from r1_mission.detour_route import SLIDE_CAP, SLIDE_BUDGET
from r1_mission.mission_drive import MissionDrive


def at(f,x,y):
    return f.grid[(30+y//5)*540+30+x//5]


def test_map_durability_and_bad_inputs(tmp_path):
    target=tmp_path/'r1_mission/field_layout.json'
    d=fl.load_layout(target)
    assert d==fl.default_layout() and not target.exists()
    d["qr"]["center_x_mm"]=1680
    d["obstacles"]=[dict(id="B",shape="rect",x_mm=760,y_mm=2185,width_mm=110,height_mm=40)]
    fl.save_layout(d,target)
    assert fl.revision(fl.load_layout(target))==fl.revision(d)
    saved=target.read_bytes()
    for bad in (float("nan"), True, 599, 1801, "1100"):
        trial=copy.deepcopy(d)
        trial["qr"]["center_x_mm"]=bad
        with pytest.raises(ValueError):
            fl.save_layout(trial,target)
    d["obstacles"]*=2
    with pytest.raises(ValueError):
        fl.save_layout(d,target)
    assert saved==target.read_bytes()


def test_static_costmap_and_snapshot_agree(monkeypatch):
    from r1_mission import mission_drive as md
    d=fl.default_layout()
    d["qr"]["center_x_mm"]=650
    d["turntable"]["center_y_mm"]=1580
    d["obstacles"]=[dict(id="P",x_mm=1700,y_mm=1200),
                    dict(id="B",shape="rect",x_mm=760,y_mm=2185,width_mm=110,height_mm=40),
                    dict(id="off",x_mm=1200,y_mm=1200,enabled=False)]
    data=fl.asset("r1_navigation","maps/competition_nominal.pgm").read_bytes().split(b"\n",3)[3]
    pixels=b"".join(data[j:j+540] for j in range(len(data)-540,-1,-540))
    static=bytes(100 if v==0 else 0 for v in pixels)
    cost=bytearray(254 if v==0 else 0 for v in pixels)
    info=NS(width=540,height=540,resolution=.005,size_x=540,size_y=540,
            origin=NS(position=NS(x=-.15,y=-.15),orientation=NS(x=0,y=0,z=0,w=1)))
    header=NS(frame_id="map")
    drive=object.__new__(MissionDrive)
    drive.frame="map"
    drive.half_extents=(.145,.14)
    drive.layout=d
    drive._read_footprint=lambda:drive.half_extents
    nominal=drive.nominal_field(NS(header=header,info=info,data=static))
    server=NS(header=header,metadata=info,data=cost)
    drive.costmap=NS(wait_for_service=lambda **kw:True,call_async=lambda r:NS(result=lambda:NS(map=server)))
    drive._wait=lambda *args,**kw:True
    monkeypatch.setattr(md,"GetCostmap",NS(Request=NS))
    live=drive.snapshot()
    assert nominal.grid==live.grid==fl.dynamic_field(d).grid
    assert all(at(live,x,y)==254 for x,y in [(650,5),(2340,1575),(1700,1200),(810,2180),(880,880)])
    assert all(at(live,x,y)==0 for x,y in [(1200,5),(2350,1200),(2320,1500),(1200,1200),(815,2180)])
    cost[(30+200)*540+30+240]=254
    cost[(30+240)*540+30+470]=255
    changed=drive.snapshot()
    assert at(changed,1200,1000)==254 and at(changed,2350,1200)==254
    info.resolution=.01
    with pytest.raises(md.DriveError):
        drive.snapshot()


@pytest.mark.parametrize('z,scale',[(z,s) for z in (1,2) for s in (.75,.85,.90,1.)])
def test_quarter_route(z,scale):
    d=fl.default_layout()
    d['qr']['center_x_mm']=1100
    d['turntable']['center_y_mm']=1300
    d['obstacles']=[dict(id='P1',x_mm=760,y_mm=1200)]
    f=fl.dynamic_field(d)
    report,legs=preview(f,fl.bind_mission(fl.standard_mission(),d),z,scale)
    assert report['feasible'] and len(legs)==8 and any(l.detour for l in legs)
    assert [p['goal'][:2] for p in report['legs'][:4]]==[[1100,370],[2080,1300],[310,1200],[1200,2090]]
    for leg in legs:
        leg.validate(f,leg.start)
        assert len(leg.parts)<=24 and leg.parts[-1].final==0
        assert sum(p.length for p in leg.parts if p.kind=="slide")<=SLIDE_BUDGET+1e-8
        for p in leg.parts:
            assert p.kind in ('line','slide','reverse','turn','zone')
            assert p.kind!='slide' or p.length<=SLIDE_CAP+1e-8
            assert p.kind!='turn' or abs(p.length-math.pi/2)<1e-7
            assert p.kind!='zone' or p.length<=.2
            assert p.kind!='reverse' or max(pt.y for pt in p.points)<=.39
    assert SWEEP_MARGIN==.004 and report['minimum']['mm']>=4


def test_camera_extension_uses_real_wall_instead_of_grid_border():
    from r1_mission.station_session import StationSession, MotionError
    d=fl.default_layout()
    f=fl.dynamic_field(d)
    nominal=fl.locations(d)['RAW_PICK']
    s=NS(stage='RAW_PICK_1',layer='turntable',nominal=nominal,motion=NS(field=f))
    StationSession._limit(s,nominal,dict(x=59.73))
    outside=nominal._replace(x=2.19)
    assert f.x1>2.4 and 2.4-outside.x<.14+.080+.004
    with pytest.raises(MotionError,match="伸臂状态下外墙净空不足"):
        StationSession._limit(s,outside,dict(x=80.))
