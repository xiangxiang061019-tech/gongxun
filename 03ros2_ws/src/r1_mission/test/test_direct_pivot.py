"""Layer 83. Exercise the public planner, live raster and complete RAW session."""
import math
import pytest
from r1_mission import field_layout as fl
from r1_mission import wheel_model
from r1_mission.drive_plan import Pose, SWEEP_MARGIN, distance
from r1_mission.detour_route import BrakingMonitor
from r1_mission.fast_route import route_margin
from r1_mission.field_planning import preview
from r1_mission.station_nudge import MotionError, turntable_limit_x
from test_turntable_clearance import raw_rig

@pytest.mark.parametrize("zone",[1,2])
@pytest.mark.parametrize("x,r,s",[(2080,316,2084),(2050,310,2090),(2098,418,1982),(2145,316,2084)])
def test_live_old_map(zone,x,r,s):
    d=fl.default_layout()
    d["docks"].update(raw_x_mm=x,rough_x_mm=r,storage_y_mm=s)
    grid=bytearray(540**2)
    for k in ("rough","storage"):
        fl._fill(grid,fl.template()["stations"][k]["rect"])
    f=fl.dynamic_field(d,incoming=(grid,540,540,.005,Pose(-.15,-.15,0.)))
    def cell(x,y):return (30+y//5)*540+30+x//5
    for a,b,c,e in fl.MATERIAL.values():
        assert all(f.grid[cell(i,j)]==254 and not fl.static_layers()[1][cell(i,j)]
                   for i in range(a,c,5) for j in range(b,e,5))
    for a,b,c,e in fl.PAPER:
        assert not any(f.grid[cell(i,j)] for i in range(a,c,5) for j in range(b,e,5))
    assert all(not fl.static_layers()[1][cell(*pt)] for pt in [(150,1200),(110,905),(1200,2245),(1490,2260)])
    report,legs=preview(f,fl.bind_mission(fl.standard_mission(),d),zone,.75)
    assert report["feasible"] and len(legs)==8, report
    assert [p.kind for p in legs[0].parts]==["zone","line","turn","reverse" if zone==1 else "line"]
    assert [p.kind for p in legs[-1].parts[-3:]]==["turn","reverse","zone"]
    home=legs[-1].parts[-1].points
    assert home[1].x-legs[0].start.x==pytest.approx(.002 if zone==1 else -.002)
    assert home[1].y==pytest.approx(.15155)
    assert legs[0].start_margin(legs[0].start)==.0015
    assert legs[0].start_margin(legs[0].start._replace(y=.181))==SWEEP_MARGIN
    for leg in legs:
        assert not leg.detour
        leg.validate(f,leg.start)
        BrakingMonitor(f).check(leg)
        slides=[p for p in leg.parts if p.kind=="slide"]
        if x==2145 and leg.stage.startswith(("RAW_PICK","ROUGH")):
            assert len(slides)==1 and sorted(p.x for p in slides[0].points)==[2.05,2.145]
        else: assert not slides
    assert wheel_model.RADIUS==.0375

@pytest.mark.parametrize("offset",[65.,75.,80.,95.])
def test_raw_travel(tmp_path,offset):
    r=raw_rig(tmp_path,ex=22.,ey=-offset,initial_x=2.080)
    assert r.nominal.x==2.080
    result=r.session.align_station()
    assert result.aligned and result.steps<=2
    cap=turntable_limit_x(r.field)
    assert cap==pytest.approx(2.164)
    assert r.true.x==pytest.approx(min(2.080+offset*.001,cap),abs=.004)
    assert result.radial_clamped==(offset>84)
    assert all(abs(e['requested'][1])<=80.001 for e in r.trace if e['type']=='move')
    r.session.travel()
    moves=[e['action'] for e in r.trace if e['type']=='move']
    assert moves[-2:]==['离站径向回正','离站回到标称点']
    assert distance(r.true,r.nominal)<.008 and r.min_true_clearance>=.014
    assert abs(r.true.x-2.080)<.001
    assert not any(r.vel_out)
    for dx in [-.055,.125]:
        r.session._limit(r.nominal._replace(x=r.nominal.x+dx))
    for dx in [-.056,.126]:
        with pytest.raises(MotionError):
            r.session._limit(r.nominal._replace(x=r.nominal.x+dx))

def test_unrelated_obstacle_keeps_normal_margin():
    d=fl.default_layout()
    f=fl.dynamic_field(d)
    _,legs=preview(f,fl.bind_mission(fl.standard_mission(),d),2,.75)
    pivot=legs[2].parts[-1]
    assert route_margin(f,"ROUGH_1",pivot)==.008
    d['obstacles']=[dict(id='extra',x_mm=525,y_mm=1200,diameter_mm=10)]
    g=fl.dynamic_field(d)
    assert route_margin(g,"ROUGH_1",pivot)>=.020
    with pytest.raises(ValueError): legs[2].validate(g,legs[2].start)



def test_live_home_and_departure_guards(monkeypatch):
    from types import SimpleNamespace as NS
    from r1_mission import mission_drive as md
    from r1_mission.wheel_progress import WheelProgress
    d=fl.default_layout()
    field=fl.dynamic_field(d)
    _,legs=preview(field,fl.bind_mission(fl.standard_mission(),d),2,.75)
    drive=object.__new__(md.MissionDrive)
    drive.field=field
    drive._segment_leg=legs[0]
    drive._leg_stage="QR_SCAN"
    drive._leg_phase="f429_zone"
    zero=(0.,0.,0.)
    status=NS(index=0,pose=legs[0].start,velocity=zero,command=(.03,0.,0.),progress=.002,
              ops_age_ms=10,token=9,tick_ms=9000,cross_track=0.,heading_error=0.,predicted_cross=0.,limit_flags=0)
    reading=md.Reading(status.pose,zero,1.)
    assert drive._departure_margin(reading,status)==.0015
    status.progress=.031
    assert drive._departure_margin(reading,status)==.004
    home=legs[-1]
    drive._segment_leg=home
    drive._leg_stage=home.stage
    drive._leg_phase="f429_zone"
    drive._wheel_progress=WheelProgress()
    drive._fast_frames=[]
    status.index=len(home.parts)-1
    status.pose=home.parts[-1].points[-1]
    assert drive._segment_final_ok(home,status.pose,.01,.02)
    assert not drive._segment_final_ok(home,status.pose._replace(y=.143),.01,.02)
    status.command=zero
    monkeypatch.setattr(md,"time",NS(monotonic=lambda:1.03))
    read=md.Reading(status.pose,(-.09,0.,0.),1.)
    drive._monitor_segments(read,status)
    assert drive._fast_frames[-1]["zone_rk_glitch_filtered"]
    with pytest.raises(md.CorridorStop):
        drive._monitor_segments(md.Reading(status.pose,read.velocity,1.02),status)
    drive._home_low=None
    status.velocity=read.velocity
    with pytest.raises(md.CorridorStop):
        drive._monitor_segments(read,status)
