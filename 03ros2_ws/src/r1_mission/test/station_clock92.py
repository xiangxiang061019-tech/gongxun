"""Full L92 station paths in virtual time. The bus, detections and OPS are simulated."""
import math
from types import SimpleNamespace as NS

from r1_mission.camera_ops_extrinsic import Fix, solve_extrinsic
from r1_mission.drive_plan import distance, wrap
from r1_mission.field_layout import bind_mission, default_layout, dynamic_field, standard_mission
from r1_mission.field_planning import preview
from r1_mission.station_calibration import mapping_from, view_pose
from r1_mission.station_nudge import StationMotion, body_target
from r1_mission.station_session import StationSession
from match92 import DISK, F, H, STAGES


def project_dock(stage, pose):
    """Independent overhead camera. At the nominal stop all centres are 241 mm right."""
    points = []
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    for delta in (-150.,0.,150.):
        x,y = (75.,1200.+delta) if stage.startswith("ROUGH") else (1200.+delta,2325.)
        dx,dy = x-pose.x*1000.,y-pose.y*1000.
        f,l = c*dx+s*dy,-s*dx+c*dy
        points.append((960.-2.835*f,540.+2.835*(241.+l)))
    return tuple(sorted(points))


class StationClock:
    """One intact 95% route. Perfect stops, no lateral or yaw compensation."""
    def __init__(self,*,detector_s=.35,qr_s=.32,ops_commit_s=.10):
        self.detector_s, self.qr_s, self.ops_commit_s = detector_s,qr_s,ops_commit_s
        layout = default_layout()
        layout["docks"].update(rough_x_mm=316,storage_y_mm=2084)
        self.field = dynamic_field(layout,ops_mount_yaw_deg=2.46)
        self.mission = bind_mission(standard_mission(),layout)
        _, legs = preview(self.field,self.mission,2,.95)
        self.legs = {leg.stage:leg for leg in legs}
        assert tuple(self.legs)==STAGES
        self.events, self.checks, self.sessions, self.commits = [], [], [], []

    def connect(self,b,disk,route):
        self.b,self.disk = b,disk
        assert tuple(route[k] for k in STAGES)==(6.75,6.19,6.75,9.53,9.49,6.83,9.53,13.91)
        assert not self.events and b.p.place_view.r==90.
        p0 = body_target(self.legs["ROUGH_1"].goal,0.,35.,9.)
        fixes = []
        for shift in ((0.,0.,0.),(40.,0.,0.),(.5,-.5,8.),(-.5,.5,-8.)):
            p = body_target(p0,*shift)
            fixes.append(Fix(p,project_dock("ROUGH_1",p)))
        ext = solve_extrinsic(fixes,view_pose(b.p,"rings"),image_order=True)
        b.p.camera_ops_mode="direct"
        b.p.camera_ops_extrinsic=ext.document()
        self.center = DISK[0], DISK[1]+b.p.turntable_view.x*F/(H-disk.top)
        self.mapping = mapping_from(dict(turntable=dict(
            ref_x_px=self.center[0], ref_y_px=self.center[1], reference_radius_px=DISK[2],
            calibrated_view_pose=view_pose(b.p,"turntable"),
            image_to_body_mm=[[.35,0.],[0.,-.35]])), "turntable",view_pose(b.p,"turntable"))

    def load(self,layer,view):
        assert layer=="turntable" and view==view_pose(self.b.p,layer)
        return self.mapping

    def offset(self,stage):
        assert stage.startswith("RAW_PICK") or stage=="QR_SCAN"
        return 0.,0.

    def scan(self,code):
        session = self("QR_SCAN")
        def reset():
            self.qr_at = self.b.now()+self.qr_s
        def decode():
            assert self.disk.mode=="station_qr"
            return code if self.b.now() >= self.qr_at else ""
        return session.scan(reset,decode,8.)

    def __call__(self,stage):
        b = self.b
        pose = self.legs[stage].goal
        def sample():
            # 50 Hz independent feedback, including sample freshness.
            stamp = min(b.t,math.floor(b.t*50.)/50.)
            return NS(pose=pose,velocity=(0.,0.,0.),stamp=stamp,wheels=(0,0,0,0))
        def command(item,values):
            assert not any(values), (stage,values)
        def quiet(item):
            self.checks.append(item.stamp)
            return item.wheels==(0,0,0,0)
        motion = StationMotion(self.field,sample,command,lambda:None,quiet,lambda:None,
                               now=b.now,sleep=b.sleep)
        def switch(mode,reset):
            ret = self.disk.switch(mode,reset)
            self.ready = b.t + self.detector_s
            return ret
        def frame(layer):
            # Tracker warmup and discrete 30 Hz frames. Old frames cannot vote.
            captured = math.floor((b.t-.018)*30.)/30.
            if captured < self.ready:
                return {}
            if layer=="turntable":
                assert self.disk.mode=="turntable"
                pts,radius = (self.center,),DISK[2]
            else:
                assert layer=="rings" and self.disk.mode=="ring_station"
                pts,radius = project_dock(stage,pose),0.
            assert all(0.<x<1920. and 0.<y<1080. for x,y in pts)
            return dict(layer=layer,stamp_ns=round(captured*1e9),captured=captured,
                        centres=pts,radius_px=radius,stable=True,detected=True,partial=False)
        def update(name,result):
            assert name==stage and result.aligned and result.steps==0
            assert distance(result.true_pose,pose)<1e-7 and abs(wrap(result.true_pose.yaw-pose.yaw))<1e-7
            if stage=="STORAGE_2":
                assert result.outer_rings
            b.sleep(self.ops_commit_s)
            self.commits.append(stage)
        def wait_arm():
            b.sleep(.020)
            assert all(row["arrived"] for row in b.read().values())
        s = StationSession(stage,pose,motion=motion,arm=b.arm,store=self,poses=lambda:b.p,
                           position=b.read,wait_arm=wait_arm,vision=switch,read_frame=frame,
                           event=lambda ev:self.events.append((stage,b.t,ev)),update=update)
        s.next_leg = self.legs[STAGES[STAGES.index(stage)+1]]
        self.sessions.append(s)
        return s

    def summary(self):
        assert self.commits==["ROUGH_1","STORAGE_1","ROUGH_2","STORAGE_2"]
        assert tuple(s.stage for s in self.sessions)==STAGES[:-1]
        assert len(set(self.checks))>60
        by_type = lambda key:[(name,ev) for name,ts,ev in self.events if ev["type"]==key]
        assert len(by_type("qr_confirmed"))==1
        assert len(by_type("raw_direct_lock"))==2
        assert len(by_type("ring_target"))==18 and len(by_type("ring_departure"))==4
        assert not by_type("ring_shift") and not by_type("outer_fallback")
        assert all(len(set(ev["stamps_ns"]))==ev["frames"] for _,ev in by_type("capture"))
        clearance = min(s.motion.minimum_clearance for s in self.sessions)
        assert clearance >= .004
        return dict(wheel_checks=len(set(self.checks)),ops_updates=len(self.commits),
                    camera_frames=sum(ev["frames"] for _,ev in by_type("capture")),
                    min_station_clearance_mm=round(clearance*1000.,4),outer=True,
                    detector_s=self.detector_s,qr_s=self.qr_s,ops_commit_s=self.ops_commit_s)
