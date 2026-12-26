"""Independent pinhole and radial lens, fitted releases and held-out validation."""
import copy
from dataclasses import replace, asdict
import math

import pytest
from r1_mission.below_grab import prepare_below
from r1_mission.hand_eye import (HandEye, solve_from_scan_and_drop, fit_three_ring_drop,
                                calibrate_three_ring_drop, fine_reference)
from r1_mission.drop_calibration import drop_error
from r1_mission.workcell_geometry import model_for
from r1_mission.speed_accuracy import controls, control_patch
from test_turntable_3d import Camera
from plant92 import Plant


def observed(scan, model, x, r, h=28.):
    # Forward ray projection, with an independent bisection of the measured radius.
    phi = model.theta0_rad+math.radians(r)*model.s_r
    cx,cy,H = scan["cx"],scan["cy"],scan["H_cam_mm"]
    du=(model.u_O-cx+(model.L0_mm+x)*model.ppm*math.cos(phi))*H/(H-h)
    dv=(model.v_O-cy+(model.L0_mm+x)*model.ppm*math.sin(phi))*H/(H-h)
    lo,hi=.6,1.4
    for _ in range(55):
        s=(lo+hi)/2
        if s*(1.+model.k1_radial*(du*du+dv*dv)*s*s/1e6)>1:
            hi=s
        else:
            lo=s
    return cx+lo*du, cy+lo*dv


def actual(seed,k=.055):
    return replace(seed,u_O=seed.u_O+2.5, v_O=seed.v_O-3.,L0_mm=seed.L0_mm-3.5,
                   theta0_rad=seed.theta0_rad+.016,k1_radial=k)


@pytest.mark.parametrize("observation,h", [("floor",0.),("centroid",28.),("centroid",32.8),("top",60.07)])
def test_correct_height_model(observation,h):
    p=Camera().poses()
    model=model_for(p)
    uv=observed(p.hand_eye_scan,model,44.,102.,h)
    kwargs={} if observation!="centroid" or h==28 else dict(effective_height_mm=h)
    fit=solve_from_scan_and_drop(p.hand_eye_scan,uv,44.,102.,60.07,
                                 observation=observation,**kwargs)
    assert fit.L0_mm==pytest.approx(model.L0_mm)
    assert fit.forward(44.,102.)==pytest.approx(model.forward(44.,102.))
    if observation=="centroid":
        wrong=solve_from_scan_and_drop(p.hand_eye_scan,uv,44.,102.,60.07)
        assert math.dist(wrong.forward(44.,102.),fit.forward(44.,102.))/model.ppm>3.


@pytest.mark.parametrize("sign",[-1,1])
@pytest.mark.parametrize("k",[-.08,.0,.055,.14])
@pytest.mark.parametrize("h",[23.,28.,34.])
def test_three_ring_joint_fit(sign,k,h):
    p=Camera(sign=sign).poses()
    seed=model_for(p)
    lens=actual(seed,k)
    scan=p.hand_eye_scan
    samples=[dict(ring_id=i,x_mm=x,r_deg=r,centroid_px=observed(scan,lens,x,r,h))
             for i,(x,r) in enumerate(((60.,57.),(24.,91.),(65.,127.)),1)]
    fitted,errors=fit_three_ring_drop(scan,seed,list(reversed(samples)),h)
    assert max(errors)<1.e-6
    for name in ("u_O","v_O","L0_mm","theta0_rad","k1_radial"):
        assert getattr(fitted,name)==pytest.approx(getattr(lens,name),abs=1.e-7)
    for x in (1.,25.,74.):
        for r in (49.,73.,89.,117.,138.):
            assert fitted.inverse(*observed(scan,lens,x,r,0.))==pytest.approx((x,r),abs=1.e-6)
            assert fitted.forward(x,r)==pytest.approx(observed(scan,lens,x,r,0.),abs=1.e-6)


def run_cell(error=None):
    b=Plant(start=(150.,0.,90.))
    p=b.p
    scan=p.hand_eye_scan
    seed=model_for(p)
    lens=actual(seed)
    events=[]
    mode=["idle"]
    samples=[]
    def mark(n,label):
        events.append((n,label))
    def rings():
        assert mode[-1]=="ring_station"
        assert tuple(row["pos"] for row in b.read().values())==(150.,0.,90.)
        pts=copy.deepcopy(scan["ring_centers_px"])
        if error=="drift" and events:
            pts=[[x+10.,y] for x,y in pts]
        return dict(centres=pts, stable=True,detected=True,layer="rings",captured=b.now())
    def materials():
        assert mode[-1]=="material_pickup"
        n=events[-1][0]
        release=[e for e in b.moves(op=20) if e["axis"]==2 and e["live"][0]<10.][-1]
        _,x,r=release["live"]
        if len(samples)<n:
            samples.append((x,r))
        u,v=observed(scan,lens,x,r,p.material_centroid_mm)
        if error=="verify" and n==5:
            u+=10.
        if error=="outlier":
            u+=110.
        if error=="cancel":
            b.stop_reason="ESTOP"
        return [dict(color_id=2, center_x=u,center_y=v,captured=b.now(),stable=True)]
    fitted,report=calibrate_three_ring_drop(b.arm,scan,0,materials,mode.append,mark,
                                             read_rings=rings,tray_idx=1)
    assert mode[-1]=="idle"
    assert len(samples)==6 and [n for n,_ in events]==list(range(1,7))
    return b, fitted, report, lens


def test_one_material_six_real_release_commands_new_observations_and_no_raw_drift():
    b,new,report,lens=run_cell()
    p=b.p
    assert report["max_mm"]<.05 and report["color"]==2 and report["tray_idx"]==1
    assert len(report["samples"])==len(report["validation"])==3
    assert max(s["error_mm"] for s in report["samples"])>3.
    assert new.k1_radial==pytest.approx(lens.k1_radial,abs=.0001)
    assert len(b.moves(op=28))==12 and len(b.moves(op=20))==24
    drops=[(i,e) for i,e in enumerate(b.log) if e["op"]==20 and e["axis"]==2 and e["live"][0]<10.]
    assert len(drops)==6
    for i,e in drops:
        r=[x for x in b.log[:i] if x["op"]==2 and x["axis"]==2][-1]
        assert r["live"][2]>e["live"][2]
    old=prepare_below(p,require_3d=True)
    ref=fine_reference(p,new,report)
    p.hand_eye=asdict(new)
    p.hand_eye_reference=ref
    assert model_for(p)==new
    assert prepare_below(p,require_3d=True).plane==old.plane
    assert fine_reference(p,new,report)["turntable_model"]==ref["turntable_model"]
    ref["turntable_model"]["u_O"]+=1.
    with pytest.raises(ValueError,match="不匹配"):
        prepare_below(p)


@pytest.mark.parametrize("problem,match",[("verify","独立验放"),("drift","基准移动"),
                                            ("outlier","禁止盲抓"),("cancel","ESTOP")])
def test_failed_validation_or_interlock_never_returns_candidate(problem,match):
    with pytest.raises((RuntimeError,ValueError),match=match):
        run_cell(problem)


@pytest.mark.parametrize("value",[16.,-15.01,True,None,math.nan,math.inf,"1"])
def test_bad_trim(value):
    with pytest.raises(ValueError):
        control_patch({},{"ring_trim":{"2":{"dx_mm":value}}})


@pytest.mark.parametrize("patch",[{"fresh_window_s":1.01},{"fast_gripper":"1"},{"ring_trim":{"0":{}}},
                                    {"ring_trim":{"1":{"dr_deg":5.01}}},{"unknown":1}])
def test_bad_fields(patch):
    with pytest.raises(ValueError):
        control_patch({},patch)


def test_zero_defaults_and_partial_updates():
    doc=controls({})
    assert doc["material_centroid_mm"]==28. and doc["fresh_window_s"]==1.
    assert all(r==dict(dx_mm=0.,dr_deg=0.) for r in doc["ring_trim"].values())
    doc.update(control_patch(doc,dict(ring_trim={"2":{"dx_mm":-15.}})))
    doc.update(control_patch(doc,dict(ring_trim={"2":{"dr_deg":5.}})))
    assert doc["ring_trim"]["2"]==dict(dx_mm=-15.,dr_deg=5.)


def test_degenerate_or_unobserved_ring_cannot_fit():
    p=Camera().poses()
    row=dict(x_mm=15.,r_deg=80.,centroid_px=[950.,520.])
    for ids in ((1,2,2),(1,2,3),(2,3)):
        with pytest.raises(ValueError):
            fit_three_ring_drop(p.hand_eye_scan,model_for(p),[dict(row,ring_id=i) for i in ids])


@pytest.mark.parametrize("k",[-.08,0.,.055,.14])
@pytest.mark.parametrize("height",[28.,30.])
def test_lens_and_release_noise_scored_on_a_third_unseen_ground_pass(k,height):
    from lens92 import trial
    rows=[trial(k,n,height=height) for n in range(64)]
    assert all(r["accepted"] and r["validation_mm"]<=2. for r in rows)
    assert max(r["held_out_mm"] for r in rows)<=3.
    assert min(r["before_mm"] for r in rows)>5.


def test_out_of_model_height_can_bias_even_the_holdout_check():
    from lens92 import trial
    rows=[trial(.055,i,height=36.,pixel_sigma=1.2,slip_sigma=.6) for i in range(64)]
    assert any(not row["accepted"] for row in rows)
    # A common depth bias cannot be detected by the same image model alone.
    assert any(row["accepted"] and row["held_out_mm"]>3. for row in rows)


@pytest.mark.parametrize("k1",[-.08,0.,.055,.14])
def test_fresh_distorted_scan_held_out_and_changed_dock(k1):
    from scan_lens92 import simulate_scan
    for seed in range(16):
        r=simulate_scan(k1,seed)
        assert max(r["measured_mm"],r["fit_mm"])<=2.
        assert max(r["validation_mm"],r["held_mm"],r["shifted_mm"])<=3.
