"""A rotating disk, a moving camera, stale stops and two strict task batches."""
import cmath
import itertools
import math
from types import SimpleNamespace as NS

import pytest
from r1_mission.turntable_phase import TurntablePhase
from r1_mission.below_grab import MaterialFrame, wait_below, prepare_below, reachable_lower_window
from r1_mission.station_ops import station_dwell
from r1_mission.station_nudge import MotionError
from test_turntable_3d import Camera, tip, TABLE, BLOCK
from test_turntable_cycle91 import Match
from test_turntable_clearance import raw_rig


class Disk:
    def __init__(self):
        self.cam=Camera()
        self.p=self.cam.poses()
        self.ref=(100.,20.,90.)
        self.t=5.
        self.target=complex(*self.cam.project(tip(42.,98.),TABLE+BLOCK,self.ref))
        self.c=self.target-180j
        self.circle=(self.c.real,self.c.imag,405.)
        self.p.below_grab.wait_timeout_s=.72
        self.phase=TurntablePhase(self.p,self.circle,2,self.t)

    def frame(self, angle=0., *, color=2, stamp=None):
        p=self.c+180j*cmath.exp(1j*angle)
        return MaterialFrame([dict(color_id=color,center_x=p.real,center_y=p.imag,captured=self.t)],
                             self.t,round(self.t*1e9) if stamp is None else stamp)

    def state(self, view, locked=True):
        return {str(k):dict(pos=v,rx_mono=self.t,homed=True,moving=not locked,
                   state_name="READY" if locked else "MOVING") for k,v in enumerate(view)}

    def advance(self,dt):
        self.t+=dt

    def warm(self, angles=(-.4,-.22,0.,0.,0.,0.), **kw):
        for angle in angles:
            self.advance(.04)
            self.phase.poll(self.state(self.ref),self.frame(angle,**kw),self.t)

    def wait(self, read=None, color=2):
        return wait_below(self.p,self.circle,color,read or self.frame,lambda:None,lambda:self.t,self.advance,
                           "strict",require_motion_first=True,phase=self.phase)


def test_recent_stop_only_once_and_real_stable_frames():
    d=Disk()
    d.warm()
    assert 0.<d.t-d.phase.last_motion_ts<.2
    assert d.phase.still_since_ts==pytest.approx(d.phase.last_motion_ts)
    q=d.wait()
    assert q["motion_reason"]=="fresh_return" and .18<=q["wait_s"]<.38
    assert q["frames"]>=4 and q["dwell_s"]>=.18-1e-9
    with pytest.raises(RuntimeError,match="等待转盘转动"):
        d.wait()


@pytest.mark.parametrize("fault", ["old","stationary","duplicate","frame_gap","wrong_color","loss",
                                   "expired_dwell","wrong_circle","wrong_model","bad_ts","reversed"])
def test_untrusted_motion_requires_a_new_turn(fault):
    d=Disk()
    if fault=="stationary":
        d.warm([0.]*30)
    elif fault=="duplicate":
        d.warm(stamp=42)
    elif fault=="wrong_color":
        d.warm(color=3)
    elif fault=="reversed":
        for i,a in enumerate((-.4,-.22,0.,0.)):
            d.warm([a],stamp=90-i)
    else:
        d.warm()
    if fault=="old":
        d.warm([0.]*27)
    elif fault=="frame_gap":
        d.advance(.25)
    elif fault=="loss":
        d.warm([0.],color=1)
    elif fault=="expired_dwell":
        d.warm([0.]*19)
    elif fault=="wrong_circle":
        d.circle=(d.c.real+5.,d.c.imag,405.)
    elif fault=="wrong_model":
        d.p=d.cam.poses()
        d.p.below_grab.wait_timeout_s=.68
    elif fault=="bad_ts":
        d.advance(.04)
        state=d.state(d.ref)
        state["1"]["rx_mono"]-=.4
        d.phase.poll(state,d.frame(),d.t)
    with pytest.raises(RuntimeError,match="等待转盘转动"):
        d.wait()


def test_stale_stop_reacquires_after_a_real_turn():
    d=Disk()
    d.warm()
    d.warm([0.]*31)
    start=d.t
    q=d.wait(lambda:d.frame(-.35 if .14 < d.t-start < .24 else 0.))
    assert q["wait_s"]>.4 and q["motion_reason"]=="target_moved"


@pytest.mark.parametrize("sign", [1,-1])
@pytest.mark.parametrize("follows",[True,False])
@pytest.mark.parametrize("rotate",[True,False])
def test_compensated_camera_cannot_arm_itself(sign,follows,rotate):
    d=Disk()
    cam=Camera(sign,follows)
    p=cam.poses()
    origin=complex(219.,0.)
    center=cam.project((origin.real,origin.imag),TABLE+BLOCK,d.ref)
    phase=TurntablePhase(p,(*center,400.),2,d.t)
    raw=[]
    for i in range(10):
        d.advance(.04)
        r=90.+(9-i)*1.2
        view=(100.+(9-i)*2.,20.+(9-i)*2.,r)
        records=[]
        for color,delta in ((2,44.+5j),(1,-44.+6j)):
            point=origin+delta*cmath.exp(1j*(i*.065 if rotate else 0.))
            u,v=cam.project((point.real,point.imag),TABLE+BLOCK,view)
            if color==2:
                raw.append(complex(u,v))
            records.append(dict(color_id=color,center_x=u,center_y=v,captured=d.t))
        phase.poll(d.state(view,locked=False),MaterialFrame(records,d.t),d.t)
    assert abs(raw[0]-raw[-1])>24
    assert phase.confirmed is rotate
    assert (phase.last_motion_ts is not None) is rotate


@pytest.mark.parametrize("colors",list(itertools.permutations([1,2,3])))
@pytest.mark.parametrize("batch",[1,2])
def test_warm_start_while_returning_never_reorders(colors,batch):
    m=Match(["ok"]*3,batch=batch)
    m.batch=NS(batch_index=batch,colors=colors)
    m.arm.poses.turntable_phase_tracking=True
    events=[]
    def mode(name,reset):
        if name=="material":
            assert reset
            m.attempt+=1
            events.append((m.attempt,tuple(m.axes)))
            m.lease=False
            m.started=None
        m.modes.append(name)
        return True,""
    m.runner._set_vision_mode=mode
    def frames():
        if m.started is None and m.axes==[100.,20.,90.]:
            m.started=m.now()
        if m.started is None or m.now()-m.started<.15:
            return MaterialFrame([],m.now())
        target=colors[m.attempt]
        u,v=m.camera.project(m.part,TABLE+BLOCK,m.axes)
        # A missed cycle during the simulated legacy gripper delay requires
        # a fresh turn. The next colour remains visible throughout.
        if .65 < m.now()-m.started < .82 and not m.lease:
            u+=45.
        # A tempting, different colour at the front of every frame.
        return MaterialFrame([dict(color_id=(target%3)+1,center_x=u-41.,center_y=v,captured=m.now()),
                              dict(color_id=target,center_x=u,center_y=v,captured=m.now())],m.now())
    m.runner._read_materials=frames
    send=m.arm._send_arm_cmd
    def send_return(op,axis,val,speed,accel):
        if op==2 and m.modes[-1]=="material" and val==14000 and axis==0:
            m.axes[0]=140.
            m.sleep(.05)
            return True,""
        return send(op,axis,val,speed,accel)
    m.arm._send_arm_cmd=send_return
    m.run()
    assert len(events)==3 and events[0][1]==(100.,20.,90.)
    assert all(e[1][2]==m.arm.poses.tray_turntable.load_pose.r for e in events[1:])
    assert [int(s.split("color=")[1].split("(")[0]) for s in m.messages if "picking color=" in s]==list(colors)
    assert m.counts==[1,2,3] and m.returns==[True,True,False]
    assert m.arm._poll_return is None and m.arm._on_return_view is None
    assert len([row for row in m.commands if row[2:]==(2,0,4012)])==3


def test_reachable_window_and_invalid():
    d=Disk()
    solver=prepare_below(d.p)
    view=NS(points=[d.circle[:2]],radius=360.,partial=False)
    assert reachable_lower_window(solver,view)
    view.partial=True
    assert not reachable_lower_window(solver,view)
    view.partial=False
    view.points=[(-1000.,-1000.)]
    assert not reachable_lower_window(solver,view)


@pytest.mark.parametrize("error",[15.,34.,60.])
def test_station_alignment_with_verified_raw_window(tmp_path,error):
    r=raw_rig(tmp_path,ex=error,ey=0.,gain=1.,initial_x=2.11)
    p=Camera().poses()
    r.session.arm=NS(poses=p,move_to_turntable_view=r.move_to_turntable_view)
    result=r.session.align_station()
    assert result.aligned and result.steps<=2 and r.session.locked_circle
    if error<=35.:
        assert result.steps==0 and not r.motion_log and result.clearance_mm>=14.
    else:
        assert result.steps>0


@pytest.mark.parametrize("enabled,requested,actual",[(False,1.,1.),(True,1.,.1),(True,0.,0.),(True,.05,.05)])
def test_actual_station_dwell(enabled,requested,actual):
    assert station_dwell(requested,enabled)==actual


@pytest.mark.parametrize("fault",["none","one","foreign","old","radius","duplicate","drifting"])
def test_turn_ends_on_first_view_frame_needs_rigid_pair_and_new_dwell(fault):
    d=Disk()
    def pair(angle,active=False):
        rows=[]
        for color,radius in [(2,180.),(1,-180.)]:
            if active and color==1 and fault=="one":
                continue
            if active and color==2 and fault=="radius":
                radius+=22.
            a=.22 if active and color==1 and fault=="foreign" else angle
            q=d.c+1j*radius*cmath.exp(1j*a)
            rows.append(dict(color_id=color,center_x=q.real,center_y=q.imag,captured=d.t))
        if active and fault=="duplicate":
            rows.append(dict(rows[1]))
        return MaterialFrame(rows,d.t,round(d.t*1e9))
    for a in (-.72,-.54,-.36,-.18):
        d.advance(.04)
        d.phase.poll(d.state(d.ref),pair(a),d.t)
    assert d.phase.confirmed and d.phase.still_since_ts is None
    if fault=="old":
        d.advance(.18)
    start=d.t
    if fault=="none":
        hit=d.wait(lambda:pair(0.,True))
        assert hit["motion_reason"]=="fresh_return" and hit["frames"]>=4
        assert hit["dwell_s"]>=.18-1e-8
    elif fault=="drifting":
        with pytest.raises(RuntimeError):
            d.wait(lambda:pair(.48*(d.t-start),True))
    else:
        with pytest.raises(RuntimeError):
            d.wait(lambda:pair(0.,True))


def test_small_raw_residual_cannot_mask_unreachable_3d_window(tmp_path,monkeypatch):
    from r1_mission import below_grab
    r=raw_rig(tmp_path,ex=0.,ey=0.,gain=1.,initial_x=2.11)
    r.session.arm=NS(poses=Camera().poses(),move_to_turntable_view=r.move_to_turntable_view)
    monkeypatch.setattr(below_grab,"reachable_lower_window",lambda *_:False)
    with pytest.raises(MotionError,match="抓区不可达"):
        r.session.align_station()
    assert not r.session.locked_circle and not r.motion_log
