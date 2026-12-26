"""Layer 92 field choreography, real guardrails, camera handoff and travel."""
import math
import pytest
from r1_mission.camera_ops_extrinsic import (outer_for_stack, RUNTIME_RING_MM,
                                              STACK_MM, active, register, status)
from r1_mission.ring_assist import (RingTarget,check_shift,common_parking,parking_advice)
from r1_mission.station_nudge import MotionError,body_target,displacement
from r1_mission.station_calibration import FIXED
from r1_mission.drive_plan import SWEEP_MARGIN
from test_direct_station89 import rig89, run
from test_ring_assist88 import scene88,station


def direct(tmp_path,monkeypatch,stage="STORAGE_2",**kwargs):
    b,r,s,runner=rig89(tmp_path,monkeypatch,stage,**kwargs)
    b.p.camera_ops_mode="direct"
    b.p.place_view.stack_z=b.p.place_view.z
    b.p.ring_comfort=True
    s.view["z"]=b.p.place_view.z
    camera=r.camera
    def read():
        if r.frame_kind=="ring_station":
            return dict(camera(),layer="rings",centres=sorted(b.lens.observe(stage,r.true)))
        return camera()
    r.camera=read
    return b,r,s,runner


def modes(r):
    return [e["mode"] for e in r.trace if e["type"]=="vision"]


@pytest.mark.parametrize("case",["clear","lost","bad_grid","mode_error","camera_timeout",
                                   "different_height","auto"])
def test_outer_first_and_fallback_preserve_second_z(tmp_path,monkeypatch,case):
    b,r,s,runner=direct(tmp_path,monkeypatch,route=True)
    camera=r.camera
    def read():
        obs=camera()
        if obs["layer"]=="rings":
            if case=="lost":
                obs.update(detected=False,centres=())
            if case=="bad_grid":
                pts=obs["centres"]
                pts[1]=(pts[1][0]+60.,pts[1][1])
            if case=="camera_timeout":
                return {}
        return obs
    r.camera=read
    s.recover_view=lambda:pytest.fail("No CPU recovery for complete rings or ordinary outer failure")
    if case=="different_height":
        b.p.place_view.stack_z-=5.
        s.view["z"]-=5.
    if case=="auto":
        b.p.camera_ops_mode="auto"
    if case=="mode_error":
        def switch(name,reset):
            ok,reason=r.mode(name,reset)
            return (False,"unavailable") if name=="ring_station" else (ok,reason)
        s.vision=switch
    outer=case not in ("different_height","auto")
    assert outer_for_stack(b.p) is outer
    assert status(b.p)["outer_for_stack"] is outer
    run(r,runner)
    events=modes(r)
    assert events[0]==("ring_station" if outer else "ring_stacking")
    assert ("ring_stacking" in events)==(case!="clear")
    assert b.calls.count((2,0,9800))==3 and (2,0,2200) not in b.calls
    reg,=[e for e in r.trace if e["type"]=="registration"]
    assert reg["outer_rings"] is (case=="clear")
    assert reg["max_mm"]<.001 and events[-1]=="idle"
    assert [e["accepted"] for e in r.trace if e["type"]=="ops_update"]==[True]


@pytest.mark.parametrize("stage",FIXED)
@pytest.mark.parametrize("error",[0.,5.,-4.])
def test_real_shift_new_anchor_and_both_heights(tmp_path,monkeypatch,stage,error):
    b,r,s,runner=direct(tmp_path,monkeypatch,stage,assist=True)
    b.p.ring_shift_reobserve=True
    camera=r.camera
    def view():
        obs=camera()
        if any(e["type"]=="ring_shift" for e in r.trace):
            new_pose=body_target(r.true,forward_mm=error)
            obs.update(centres=sorted(b.lens.observe(stage,new_pose)))
        return obs
    r.camera=view
    s,_=runner._arrive(stage,stacked=stage=="STORAGE_2")
    origin=s._ring_origin
    idx=max(s.ring_targets,key=lambda i:abs(s.ring_targets[i].plan(
                stage,r.field,r.nominal,origin,r.read().pose)["step_mm"]))
    hit=s.resolve_ring(idx)
    frame,=[e for e in r.trace if e["type"]=="ring_reobserve"]
    assert frame["frames"] in (1,2) and max(frame["residuals_mm"])==pytest.approx(abs(error),abs=.5)
    assert hit["source"]=="补行程地面复拍" and hit["step_mm"]==0.
    assert hit["z"]==(98. if stage=="STORAGE_2" else 22.)
    assert all(t.image_origin is not None for t in s.ring_targets.values())
    assert s._ring_origin==origin and abs(displacement(origin,r.read().pose)[0])>=15.
    assert modes(r)[-2:]==["ring_station","idle"]
    assert all(vel[1:]==(0.,0.) for _,vel in r.motion_log)
    assert r.min_true_clearance>=SWEEP_MARGIN==.004


@pytest.mark.parametrize("case",["disabled","missing","contradict","no_time"])
def test_optional_reobservation_distinguishes_loss_and_contradiction(tmp_path,monkeypatch,case):
    b,r,s,runner=direct(tmp_path,monkeypatch,"ROUGH_1",assist=True)
    b.p.ring_shift_reobserve=case!="disabled"
    s,_=runner._arrive("ROUGH_1")
    anchor=s._ring_origin
    idx=max(s.ring_targets,key=lambda i:abs(s.ring_targets[i].plan(
        s.stage,r.field,r.nominal,anchor,r.read().pose)["step_mm"]))
    if case=="missing":
        r.camera=lambda:dict(layer="rings",detected=False,partial=False,captured=r.time,
                             stamp_ns=round(r.time*1e9))
    if case=="contradict":
        camera=r.camera
        r.camera=lambda:dict(camera(),centres=sorted(b.lens.observe(s.stage,body_target(r.true,50.))))
        with pytest.raises(MotionError,match="复拍"):
            s.resolve_ring(idx)
        assert not any(e["type"]=="ring_target" for e in r.trace)
    else:
        if case=="no_time":
            old=s._ring_step
            def limited(*a,**kw):
                ret=old(*a,**kw)
                s.motion.deadline=s.motion.now()+.5
                return ret
            s._ring_step=limited
        hit=s.resolve_ring(idx)
        assert hit["source"]!="补行程地面复拍"
        assert any(e["type"]=="ring_reobserve_skipped" for e in r.trace)==(case!="disabled")
    assert s._ring_origin==anchor and not any(d["type"]=="ring_reobserve" for d in r.trace)


@pytest.mark.parametrize("side,yaw,ok",[(15.,3.5,True),(-15.,-3.5,True),
                                          (15.1,0.,False),(0.,3.51,False)])
def test_total_residual_envelope(side,yaw,ok):
    nominal=station("ROUGH_1")
    at=body_target(nominal,100.,side,yaw)
    if ok:
        assert check_shift(nominal,at)==pytest.approx((100.,side,yaw))
    else:
        with pytest.raises(MotionError):
            check_shift(nominal,at)
    with pytest.raises(MotionError):
        check_shift(nominal,body_target(nominal,200.01))


@pytest.mark.parametrize("k", [0.,.06,-.03])
def test_comfort_and_parking_intersection(tmp_path,k):
    b=scene88(tmp_path)
    b.p.ring_comfort=True
    b.p.hand_eye["k1_radial"]=k
    ring=RingTarget(b.p,3)
    p=station("ROUGH_1")
    hit=ring.plan("ROUGH_1",b.field,p,p,p)
    assert hit["r"]>=30. and hit["x"]<=ring.inner[1]-10.+1.e-6
    rings=[RingTarget(b.p,i) for i in (1,2,3)]
    step=common_parking(rings,"ROUGH_1",b.field,p)
    if step is not None:
        assert step!=0.
        assert all(not r.plan("ROUGH_1",b.field,p,p,body_target(p,step))["step_mm"] for r in rings)
    b.p.ring_comfort=False
    shortest=RingTarget(b.p,3).plan("ROUGH_1",b.field,p,p,p)
    assert abs(shortest["step_mm"])<abs(hit["step_mm"])


def test_full_inner_fallback_without_30_degree_solution(tmp_path):
    b=scene88(tmp_path,depth=95.,center=-100.)
    b.p.ring_comfort=True
    b.p.limits["r"].update(min_limit=10.,max_limit=29.)
    p=station("ROUGH_1")
    ring=RingTarget(b.p,1)
    hit=ring.plan("ROUGH_1",b.field,p,p,p)
    assert 12.<=hit["r"]<=27. and 2.<=hit["x"]<=84. and hit["step_mm"]


def test_direct_map_parking_no_drive(tmp_path,monkeypatch):
    b,r,s,runner=direct(tmp_path,monkeypatch)
    assert parking_advice(b.p,layout=r.field.layout)==dict(ROUGH=0.,STORAGE=0.)
    assert not b.calls and not r.motion_log
    assert RUNTIME_RING_MM==5. and STACK_MM==10.


@pytest.mark.parametrize("camera,axis,error,ok",[(False,1,1.49,True),(False,2,1.49,True),
    (False,1,1.51,False),(True,2,.51,False),(True,1,.81,False),(True,1,.79,True)])
def test_runtime_lock_vs_precise_calibration(tmp_path,monkeypatch,camera,axis,error,ok):
    b,r,s,runner=direct(tmp_path,monkeypatch)
    s._calibrating_camera=camera
    s._direct=active(b.p)
    b.arm.move_to_place_view()
    s._lock_view(s.view)
    b.axes[str(axis)]["pos"]+=error
    if ok:
        assert s._arm_check(moving=True) == ""
    else:
        with pytest.raises(MotionError):
            s._arm_check(moving=True)


@pytest.mark.parametrize("sign",[-1,1])
@pytest.mark.parametrize("strict,dy,yaw,accept",[
        (False,12.,2.50,True),(False,12.01,0.,False),(False,0.,2.51,False),
        (True,3.,.75,True),(True,3.01,0.,False),(True,0.,.76,False)])
def test_forward_measured_stop_envelope(tmp_path,sign,strict,dy,yaw,accept):
    from test_station_closed_loop import Rig
    from types import SimpleNamespace as NS
    r=Rig(tmp_path)
    d=r.drive
    d.calibrating=strict
    start=d.wait()
    goal=body_target(start,20.,sign*dy,sign*yaw)
    # Inject a completed measured motion after the controller's entrance
    # wait. Neither the permitted nor rejected result can strafe or rotate.
    d.wait=lambda **kw:start
    d.sample=lambda:NS(stamp=r.time,pose=goal,velocity=(0.,0.,0.))
    d.settled=lambda _:True
    if accept:
        assert d.move_forward(20.)==goal
    else:
        with pytest.raises(MotionError,match="横向或偏航"):
            d.move_forward(20.)
    assert not any(r.vel_out)


@pytest.mark.parametrize("strict,dx,yaw,accept",[
        (False,6.,1.,True),(False,6.01,0.,False),(False,0.,1.01,False),
        (True,3.,.5,True),(True,3.01,0.,False),(True,0.,.51,False)])
def test_static_drift_and_calibration_have_distinct_limits(tmp_path,strict,dx,yaw,accept):
    from test_station_closed_loop import Rig
    r=Rig(tmp_path)
    d=r.drive
    d.calibrating=strict
    d._stationary_pose=body_target(r.true,-dx,0.,-yaw)
    if accept:
        assert d.sample(static=True).pose==r.true
    else:
        with pytest.raises(MotionError):
            d.sample(static=True)


@pytest.mark.parametrize("stacked,limit",[(False,5.),(True,10.)])
@pytest.mark.parametrize("delta,accept",[(0.,True),(.01,False)])
def test_runtime_three_ring_spread_boundary(stacked,limit,delta,accept):
    from r1_mission.camera_ops_extrinsic import _geometry, CalibrationError
    tolerance=STACK_MM if stacked else RUNTIME_RING_MM
    assert tolerance==limit
    grid=(150+0j,complex(0.,limit+delta),-150+0j)
    if accept:
        assert _geometry(grid,tolerance)[2]<=limit
    else:
        with pytest.raises(CalibrationError):
            _geometry(grid,tolerance)


@pytest.mark.parametrize("winerror,busy,attempts",[(5,1,2),(32,3,4),(33,5,4),(None,1,1),(50,1,1)])
def test_station_json_atomic_replace_on_busy_handle(tmp_path,monkeypatch,winerror,busy,attempts):
    import json
    from r1_mission import workcell_config
    from r1_mission.calibrate_ring_station import atomic_write_json
    dst = tmp_path/"station_align.json"
    previous = b'{"value":0}'
    dst.write_bytes(previous)
    new = {"value":1}
    called = []
    replace = workcell_config.os.replace
    def attempt(src,dest):
        assert dst.read_bytes()==previous and dest==dst
        called.append(src)
        if len(called) <= busy:
            exc = PermissionError("injected")
            exc.winerror = winerror
            raise exc
        replace(src,dest)
    monkeypatch.setattr(workcell_config.os,"replace",attempt)
    if attempts<=busy:
        with pytest.raises(PermissionError):
            atomic_write_json(new,dst)
        assert dst.read_bytes()==previous
    else:
        assert atomic_write_json(new,dst)==dst
        assert json.loads(dst.read_bytes())==new
    assert len(called)==attempts and len(set(called))==1
    assert list(tmp_path.iterdir())==[dst]
