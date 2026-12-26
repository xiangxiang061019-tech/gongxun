"""Real frozen OpenCV detectors. No stream, ROS transport, board or camera."""
import math
import sys
import threading
from types import SimpleNamespace as NS

import cv2
import numpy as np
import pytest

from r1_mission import station_runtime
from r1_mission.camera_recovery import RecoveryCamera, recover_view
from r1_mission.camera_station import calibrate_camera
from r1_mission.camera_ops_extrinsic import active
from r1_mission.drive_plan import distance, wrap
from r1_mission.look_and_move import CaptureError
from r1_mission.station_nudge import MotionError
from r1_vision import vision_node
from r1_vision.ring_detect import RingCfg, RingStationDetector, synthetic_scene
from r1_vision.stacked_detect import make_detector
from test_direct_station89 import rig89


def image(points,stack,width=1920,radius=46):
    pts=[tuple(round(v) for v in p) for p in points]
    if not stack:
        return synthetic_scene(pts,width=width,height=1080,seed=89)
    frame=np.full((1080,width,3),240,np.uint8)
    for pt,col in zip(pts,[(24,23,22),(235,211,159),(15,20,215)]):
        cv2.circle(frame,pt,radius,col,-1,cv2.LINE_AA)
    return frame


def bind_detector(r,s,monkeypatch):
    n=r.node
    n._station_lock=threading.Lock()
    n._vision_rings=None
    n.get_clock=lambda:NS(now=lambda:NS(nanoseconds=round(r.time*1e9)))
    monkeypatch.setattr(station_runtime,"time",NS(monotonic=lambda:r.time))
    monkeypatch.setattr(vision_node,"RingStationDetection",lambda:NS(header=NS()))
    monkeypatch.setattr(vision_node,"RingObs",NS)
    stack=s.layer=="stacking"
    cfg=RingCfg()
    assert not cfg.calibrated
    detector=make_detector(ring_config=cfg) if stack else RingStationDetector(cfg)
    convert=vision_node.VisionNode._stacked_to_ring_msg if stack else vision_node.VisionNode._to_ring_msg
    v=NS(camera="main",_algo={"stacked":{"ring_config":cfg}})
    last=0
    def frame(layer):
        nonlocal last
        obs=r.captured
        if obs and obs["stamp_ns"]!=last:
            last=obs["stamp_ns"]
            result=detector.detect(image(obs["centres"],stack))
            msg=convert(v,NS(sec=last//10**9,nanosec=last%10**9),result)
            n._on_vision_rings(msg)
        return n._read_obs("_vision_rings")
    s.align._frame=frame
    s.align._restart=detector.reset


@pytest.mark.parametrize("stage",["ROUGH_1","STORAGE_2"])
def test_no_legacy_full_detection_to_absolute_tf(tmp_path,monkeypatch,stage):
    b,r,s,_=rig89(tmp_path,monkeypatch,stage,offset=(35.,0.,-2.8),drift=(45.,-30.,3.5))
    bind_detector(r,s,monkeypatch)
    fit=s.align_station()
    assert fit.steps==0 and not r.motion_log and len(r.corrector.history)==1
    assert distance(r.true,fit.true_pose)<.0005
    assert abs(math.degrees(wrap(r.true.yaw-fit.true_pose.yaw)))<.08
    assert distance(r.true,r.read().pose)<.0006
    assert not r.node._vision_rings["calibrated"]


@pytest.mark.parametrize("angle",[7.5, -12.])
def test_rendered_four_stops_with_frozen_detector(tmp_path,monkeypatch,angle):
    b,r,s,_=rig89(tmp_path,monkeypatch,offset=(0.,35.,9.),angle=angle)
    b.p.camera_ops_extrinsic=None
    bind_detector(r,s,monkeypatch)
    ext=calibrate_camera(s)
    assert ext.rms_mm<1.5 and ext.max_mm<2.5 and ext.angle_residual_deg<.35
    assert math.dist((ext.u_ops,ext.v_ops),b.lens.origin)/b.lens.ppm<.5
    assert abs(ext.theta_cam_deg-angle)<.1
    assert all(v[1]==0 for _,v in r.motion_log)
    assert not r.corrector.history


@pytest.mark.parametrize("stack",[True,False])
def test_local_clipped_recovery_on_demand_and_fresh_recapture(tmp_path,monkeypatch,stack):
    stage="STORAGE_2" if stack else "ROUGH_1"
    b,r,s,_=rig89(tmp_path,monkeypatch,stage,offset=(40.,0.,0.),angle=0.)
    original=r.camera
    pts=original()["centres"]
    # Simulate a clipped right endpoint. Without old profiles the frozen
    # ground detector does not publish a middle candidate by itself.
    frame=image(pts,stack,width=1400 if stack else 1320)
    if not stack:
        result=RingStationDetector(RingCfg()).detect(frame)
        assert not result.detected and result.scope!="partial"
    ok,jpeg=cv2.imencode(".jpg",frame,[cv2.IMWRITE_JPEG_QUALITY,97])
    assert ok
    n=r.node
    n.callback_group=None
    n.get_clock=lambda:NS(now=lambda:NS(nanoseconds=round(r.time*1e9)))
    monkeypatch.setattr(station_runtime,"time",NS(monotonic=lambda:r.time))
    monkeypatch.setattr(sys.modules["rclpy.qos"],"qos_profile_sensor_data",NS(),raising=False)
    handles=[]
    def subscribe(cls,path,callback,*args,**kwargs):
        assert path=="/r1/camera/main/image/compressed" and not handles
        handles.append(callback)
        return callback
    n.create_subscription=subscribe
    n.destroy_subscription=handles.remove
    def camera():
        obs=original()
        if handles:
            ns=obs["stamp_ns"]
            stamp=NS(sec=ns//10**9,nanosec=ns%10**9)
            handles[0](NS(header=NS(stamp=stamp),data=jpeg.tobytes()))
        if not r.motion_log:
            obs.update(detected=False,stable=False,centres=(),detail="未见完整三件共线物料(候选=2，原因=实心物料不足三件)" if stack else "未见完整三环")
        return obs
    r.camera=camera
    s.recover_view=lambda:recover_view(n,s)
    result=s.align_station()
    assert result.steps==1 and not handles
    assert all(v[1:]==(0.,0.) for _,v in r.motion_log)
    assert distance(r.true,r.nominal)<.006 and len(r.corrector.history)==1
    assert [e["partial"] for e in r.trace if e["type"]=="capture"]==[True,False]


@pytest.mark.parametrize("detail",["解码异常","校验失败","检测器故障(候选=0，无法判断)","未见完整三件共线物料(候选=2，原因=不足)",
                                   "未见完整三件共线物料(候选=4，原因=多组候选)"])
def test_bad_stack_is_never_occlusion(tmp_path,monkeypatch,detail):
    b,r,s,_=rig89(tmp_path,monkeypatch,"STORAGE_2")
    r.lost=True
    s.allow_fallback=lambda:True
    camera=r.camera
    r.camera=lambda:dict(camera(),detail=detail)
    with pytest.raises(CaptureError):
        s.align_station()
    assert not r.corrector.history and not r.motion_log


def test_corrupt_supplementary_input_and_old_stamps(tmp_path,monkeypatch):
    b,r,s,_=rig89(tmp_path,monkeypatch)
    s._direct=active(b.p)
    camera=RecoveryCamera(s)
    camera.latest=({"stamp_ns":1,"captured":r.time-1.},"bad")
    assert not camera.read("rings")
    camera.latest=({"stamp_ns":2,"captured":r.time},b"not-jpeg")
    with pytest.raises(CaptureError):
        camera.read("rings")
    assert not camera.read("rings")
    assert not r.motion_log

@pytest.mark.parametrize("ratio,clipped",[(.78,False),(1.36,False),(1.81,False),(1.36,True)])
def test_old_stack_scale_rejected_then_full_recapture(tmp_path,monkeypatch,ratio,clipped):
    stage="STORAGE_2"
    offset=(40.,0.,0.) if clipped else (0.,0.,0.)
    b,r,s,_=rig89(tmp_path,monkeypatch,stage,offset=offset,angle=0.)
    n=r.node
    n.callback_group=None
    n.get_clock=lambda:NS(now=lambda:NS(nanoseconds=round(r.time*1e9)))
    monkeypatch.setattr(station_runtime,"time",NS(monotonic=lambda:r.time))
    monkeypatch.setattr(sys.modules["rclpy.qos"],"qos_profile_sensor_data",NS(),raising=False)
    reference=tuple(sorted(b.lens.observe(stage,r.nominal)))
    old=RingCfg(reference_centers_px=reference,image_to_station_affine=((.4,0.),(0.,.4)))
    legacy=make_detector(ring_config=old)
    assert old.calibrated
    handles=[]
    attempts=[]
    def subscribe(cls,path,callback,*args,**kwargs):
        assert path=="/r1/camera/main/image/compressed" and not handles
        handles.append(callback)
        attempts.append(r.time)
        return callback
    n.create_subscription=subscribe
    n.destroy_subscription=handles.remove
    frames={}
    original=r.camera
    def camera():
        obs=original()
        early=clipped and not r.motion_log
        if early not in frames:
            pts=sorted(b.lens.observe(stage,r.true,ratio))
            mat=image(pts,True,width=1400 if early else 1920,radius=round(40.*ratio))
            res=legacy.detect(mat)
            assert not res.detected and "候选=" in res.detail
            ok,jpeg=cv2.imencode(".jpg",mat,[cv2.IMWRITE_JPEG_QUALITY,97])
            assert ok
            frames[early]=(res.detail,jpeg.tobytes())
        detail,data=frames[early]
        if handles:
            ns=obs["stamp_ns"]
            stamp=NS(sec=ns//10**9,nanosec=ns%10**9)
            handles[0](NS(header=NS(stamp=stamp),data=data))
        return dict(obs,detected=False,stable=False,centres=(),detail=detail)
    # Do not freeze the scene while the drive is moving.
    r.camera=lambda:original() if any(r.vel_out) or any(r.vel) else camera()
    s.recover_view=lambda:recover_view(n,s)
    result=s.align_station()
    assert len(attempts)==1+int(clipped) and not handles
    assert result.steps==int(clipped) and len(r.corrector.history)==1
    assert distance(r.true,result.true_pose)<.0006
    assert bool(r.motion_log)==clipped and all(v[1:]==(0.,0.) for _,v in r.motion_log)
    assert [e["partial"] for e in r.trace if e["type"]=="capture"]==([True,False] if clipped else [False])
