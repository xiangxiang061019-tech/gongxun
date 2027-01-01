"""Cross-endpoint regression for the six V3.2.1 / V6.2.1 audit cases."""
from types import SimpleNamespace as NS
from unittest.mock import patch
import threading
from r1_base.protocol import LINK
from r1_mission.arm_limits import trims
from live_match import Continuous, laboratory
from r1_mission import actuators, race_preflight, service_gate, route
from r1_mission.settings import limits_from, Settings
from r1_base.node import compile_request
from r1_base.protocol import pack
import match_replay as m
def board(x=0.0, r=0.0, rmax=360.0, xmin=0.0, gate=100.0):
    w=Continuous(m.codes(False)[0],0,gate=gate)
    arm=w.cfg.arm
    arm['x_backlash_mm']=x
    arm['r_backlash_deg']=r
    arm['arm_limits']['2']['max_limit']=rmax
    arm['arm_limits']['1']['min_limit']=xmin
    w.cfg=Settings(arm=arm,doc=w.cfg.doc,race={'flyby_qr':True})
    return w
def info(l):
    s=l.state
    return dict(t_ms=l.ms,xyzr=[s[k] for k in ('x_cmm','z_cmm','r_cdeg')],status=[s[k+'_stat'] for k in 'xzr'],
                c_arm_busy=bool(l.data[6]),c_chassis_permitted=bool(l.data[8]),stationary=race_preflight.stationary(s),
                z_gate=l.diag['r_safe_z_cmm'],fault=race_preflight.fault(s))
def pre(l,c):
    try: race_preflight.safe_to_start(l.state,c)
    except RuntimeError as e: return str(e)
    return 'accepted'

def service(w,l,kind,f):
    core=NS(link=l,paths=None,_enter=lambda name:None,_leave=lambda:None,_halt_moving=lambda:None)
    with patch.object(service_gate,'Settings',return_value=w.cfg):
        return service_gate.ServiceGate(core)(kind,f,compile_request(kind,f))


def denied(l,fn,reason):
    before=len(l.requests)
    try:
        fn()
    except (RuntimeError, ValueError) as exc:
        assert reason in str(exc) and len(l.requests)==before, (exc,l.requests[before:])
        return str(exc)
    raise AssertionError("unprotected command")


def wire(l,kind,fields):
    data=pack(kind,**fields)
    return int(l.lib.lab_cmd(LINK[kind]['type'],data,len(data)))


def low_z():
    w=board()
    with laboratory(w,phase=1) as l:
        a=actuators.Arm(l,w.cfg,threading.Event())
        a.move({'z':60.0},axis='z')
        l.advance(100)
        out=dict(start=info(l),preflight=pre(l,w.cfg))
        assert not l.data[8] and out["preflight"]!="accepted"
        f=dict(cmd=3,arg0=0,magic=0,val0=60,val1=100)
        out["upper"]=denied(l,lambda:service(w,l,"SYS_CTRL",f),"调轮")
        out["debug"]=wire(l,"SYS_CTRL",f)
        out["nudge"]=wire(l,"TRAJ_CTRL",dict(action=4,token=64,dx_dmm=100,vmax_mms=245,
                                            wmax_cdps=3200,timeout_ms=4500))
        assert out["debug"]==out["nudge"]==2
        l.advance(150)
        assert race_preflight.stationary(l.state) and not race_preflight.fault(l.state)
        service(w,l,"SYS_CTRL",dict(f,val0=0))
        out["after"]=info(l)
        return out


def limit_case(axis):
    w=board(x=1.0) if axis=='x' else board(r=1.0,rmax=210.0)
    with laboratory(w,phase=1) as l:
        a=actuators.Arm(l,w.cfg,threading.Event())
        if axis=='x':
            a.move({'x':15.0},axis='x')
            arm=w.cfg.arm
            arm['arm_limits']['1']['min_limit']=1.0
            doc=w.cfg.doc
            for k in ['travel','qr_view','place_view']:doc[k]=dict(doc[k],x=1.0)
            a.cfg=w.cfg=Settings(arm=arm,doc=doc,race={'flyby_qr':True})
            race_preflight.readback(l.diag,w.cfg)
        target=1.0 if axis=='x' else 210.0
        out=dict(axis=axis,limits=w.cfg.limits[axis],target=target,start=info(l))
        out['blocked']=denied(l,lambda:a.move({axis:target},axis=axis),"软限位")
        f=dict(cmd=1,axis_or_param="zxr".index(axis))
        f[axis+("_final_cdeg" if axis=="r" else "_final_cmm")]=round(target*100)
        out['service']=denied(l,lambda:service(w,l,"ARM_CMD",f),"软限位")
        assert info(l)==out['start']
        out['interior']=a.move({axis:target+(1 if axis=="x" else -1)},axis=axis)
        out['end']=info(l)
        actual=l.state[actuators.POS[axis]]
        assert 100<=actual<=300 if axis=="x" else 20700<=actual<=21000
        return out


def qr_case():
    w=board(x=1.0)
    w.cfg.qr_view=NS(z=134.,x=4.50,r=94.)
    with laboratory(w,phase=1) as l:
        a=actuators.Arm(l,w.cfg,threading.Event())
        goal=vars(w.cfg.qr_view)
        result=a.move(goal)
        l.advance(300)
        return dict(target=goal,travel=vars(w.cfg.travel),arm_move=result,feedback=info(l),
                    arm_pose=a.pose(),at_qr_view=route.at_qr_view(w.cfg,l.state),
                    preflight=pre(l,w.cfg),fly_available=w.route.flyby is not None)
def independent_tray():
    w=board()
    with laboratory(w,phase=1) as l:
        a=actuators.Arm(l,w.cfg,threading.Event())
        a._at_slot(0)
        l.advance(100)
        out=dict(before=info(l),tray_0=l.state['tray_pos'],goal=w.cfg.slot(1),
                 taught=w.cfg.tray_pose(),transfer_z=w.cfg.transfer_z)
        f=dict(cmd=4,servo_id=2,pos_or_closed=w.cfg.slot(1),spd_or_open=w.cfg.tray_speed)
        out["manual"]=denied(l,lambda:a.tray(1),"托盘扇区")
        out["raw"]=denied(l,lambda:a.tray_tick(w.cfg.slot(1)),"托盘扇区")
        out["service"]=denied(l,lambda:service(w,l,"SERVO_CMD",f),"托盘扇区")
        out["c_blocked"]=wire(l,"SERVO_CMD",f)
        l.advance(200)
        assert out["c_blocked"]==2 and l.state["tray_pos"]==out["tray_0"] and not l.data[15]
        r=round(100*out["taught"]["r"])
        # Both sector edges, including the 360 degree alias.
        for delta in (-1800,1800,-36000,36000):
            denied(l,lambda:actuators.independent_tray(dict(l.state,r_cdeg=r+delta),w.cfg),"托盘扇区")
        actuators.independent_tray(dict(l.state,r_cdeg=r+1801),w.cfg)
        a.move({"z":w.cfg.transfer_z},axis="z")
        l.advance(100)
        # Disable only the lab's automatic pre-turn trace for the manual operation.
        track=l.track
        l.track=False
        try:
            a.tray(1)
        finally:
            l.track=track
        out.update(after=info(l),tray_1=l.state['tray_pos'])
        assert a.tray_at(l.state,w.cfg.slot(1))
        return out


from contextlib import nullcontext
from types import SimpleNamespace as NS
import time, threading, json, cv2
import struct
from r1_vision import camera as hardware, controls, v4l2_capture
from r1_mission.match import Workcell
from r1_vision.qr import QrEngine
from r1_base.link import bits
from r1_mission.race_preflight import WHEELS
from r1_mission.route import at_qr_view
code='156+231+615+132'
matrix=cv2.QRCodeEncoder_create().encode(code)
bgr=cv2.cvtColor(cv2.resize(cv2.copyMakeBorder(matrix,4,4,4,4,cv2.BORDER_CONSTANT,value=255),
                             (360,360),interpolation=cv2.INTER_NEAREST),cv2.COLOR_GRAY2BGR)
class Camera:
    def __init__(self):
        self.seq=0
        self.ring=self
    def acquire(self):return nullcontext()
    def latest(self,seq,timeout):
        self.seq+=1
        if self.seq>10:raise AssertionError("Expected a two-frame vote")
        return nullcontext(NS(bgr=bgr,seq=self.seq,exposure_ns=time.monotonic_ns()))
    def retry_exposure(self):pass
    def normal_exposure(self):pass

def arrived(count):
    w=board()
    w.cfg.flyby_qr=False
    p=w.cfg.qr_view
    s=dict(sys_flags=bits('STOPPED'),x_cmm=round(p.x*100),z_cmm=round(p.z*100),r_cdeg=round(p.r*100),
           vx_mms=0,vy_mms=0,wz_cdps=0,traj_state=4,**dict.fromkeys(WHEELS,0))
    for k in 'zxr':s.update({k+'_stat':82,k+'_fault':0})
    assert at_qr_view(w.cfg,s)
    out=dict(calls=count,observations=[])
    def finish(observe):
        for i in range(count):
            observe(s)
            # Test schedule: a complete two-frame scan before the next state.
            work.decoder.join(2)
            assert not work.decoder.is_alive()
            out['observations'].append(dict(vote=getattr(work.vote,'raw_code',str(work.vote)),
                                         latched=work.qr.code.latched,frames=work.qr_camera.seq))
        return s
    drive=NS(finish=finish,check=lambda:s,pose=lambda state:w.route.points[1])
    arm=NS(cfg=w.cfg,check=lambda *args:s,move=lambda goal:goal,cancel=threading.Event(),complete_fold=lambda:None)
    work=Workcell(drive,arm,NS(set_mode=lambda mode:None),Camera(),QrEngine(run_id=10),lambda *args:None)
    work.route=w.route
    try:
        work.arrive(w.route.legs[0],True)
        out['final']=work.scan().raw_code
    except RuntimeError as e:out['final']=type(e).__name__+' '+str(e)
    finally:work.profiles.shutdown()
    return out
def exposure(fail, count):
    # A mock V4L2 control map accepts 28 ms and fails the write back to 16 ms.
    # Capture.verify, controls.apply, Camera.acquire and the QR path are production.
    values={controls.CID[k]:v for k,v in hardware.CONTROLS['qr'].items()}
    ecid=controls.CID['exposure_time_absolute']
    writes=[]
    def ioctl(kind,buf):
        cid,val=struct.unpack('<Ii',buf)
        if kind==28:
            if cid==ecid:
                writes.append(val)
                if val==fail and writes.count(fail)<=count:raise OSError('injected failure')
            values[cid]=val
        return struct.pack('<Ii',cid,values[cid])
    cap=NS(target=hardware.CONTROLS['qr'],fd=1,probe=lambda p:None,_call=ioctl,status={},pause=lambda yes:None)
    cap.verify=lambda **kw:v4l2_capture.Capture.verify(cap,**kw)
    c=hardware.Camera.__new__(hardware.Camera)
    c.cap,c.ring,c.name,c.path=cap,Camera(),'qr','mock-camera'
    c.holds,c.mutex,c.closed,c.error=1,threading.RLock(),False,''
    qr=QrEngine(run_id=10)
    try:
        task=qr.scan(c,threading.Event(),retry_now=True)
        result=task.raw_code
    except RuntimeError as exc:
        assert "曝光未锁定" in str(exc) and c.error
        result="blocked"
    assert not qr.scanning and c.holds==1
    assert result==("blocked" if count>=2 else code)
    assert writes.count(fail)==min(count+1,2)
    actual=values[ecid]
    if result==code:
        assert actual==160 and cap.status['exposure_locked'] and not c.error
    elif fail==160:
        assert actual==280 and not cap.status['exposure_locked']
        c.normal_exposure()  # next write succeeds despite a cached target of 160
    assert values[ecid]==160
    return dict(failed_value=fail,failures=count,result=result,actual_on_exit=actual,
                actual_final=values[ecid],writes=writes,error=c.error)


def run(folder):
    clamp=qr_case()
    assert clamp["at_qr_view"] and clamp["preflight"]=="accepted" and clamp["fly_available"]
    assert clamp["feedback"]["xyzr"][0]==500 and abs(clamp["arm_pose"]["x"]-4.5)<0.01
    cfg=board(x=1.).cfg
    # 4.85 + 0.15 becomes 451 ticks. The firmware reduces trim by one centi-mm.
    assert trims(cfg,"x",485)==(0,14,-100)
    votes=[arrived(n) for n in (1,2,6)]
    assert all(row["final"]==code and all(obs["frames"]==2 and obs["vote"]==code
               for obs in row["observations"]) for row in votes)
    return dict(low_z=low_z(),tray=independent_tray(),limits=[limit_case(k) for k in "xr"],
                repeated_arrival=votes,clamped_qr=clamp,
                exposure=[exposure(v,n) for v in (160,280) for n in (1,2)])
