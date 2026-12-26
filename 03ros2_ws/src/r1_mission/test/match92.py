"""Eight-leg offline clock. Drive real station workflows, not sums of per-item goals."""
import cmath
import csv
from dataclasses import asdict
import math
from pathlib import Path
import re
import sys
from types import SimpleNamespace as NS

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from r1_mission.arm_executor import AxisPose, PlaceView, WorkcellPoses
from r1_mission.below_grab import MaterialFrame, prepare_below
from r1_mission.hand_eye import fit_ring_motion_scan, solve_from_scan_and_drop
from r1_mission.ring_assist import RingTarget
from r1_mission.station_ops import StationOpsRunner, station_dwell
from r1_mission.task_code import parse_task_code
from r1_mission.visual_align import StationAlignConfig
from plant92 import Plant

STAGES = ("QR_SCAN","RAW_PICK_1","ROUGH_1","STORAGE_1",
          "RAW_PICK_2","ROUGH_2","STORAGE_2","RETURN_TO_START")
REF = (134., 0., 90.)
H, F = 373.62, 373.62*2.835
DISK = (960., 330., 405.)


def project(world, view=REF, height=0.):
    z, x, r = view
    q = world*cmath.rect(1., math.radians(90.-r)) - (200.+x)
    return 960.+540j - 1j*q*F/(H+z-REF[0]-height)


def geometry(yaw=90.,raw_x=0.,raw_z=40.):
    def row(z=134., x=0., r=90.):
        pts = [project(complex(200., y), (z,x,r)) for y in (-150.,0.,150.)]
        return dict(z=z,x=x,r=r+yaw-90.,centres=[[q.real,q.imag] for q in pts])
    scan = fit_ring_motion_scan(row(),row(z=104.),row(r=80.),row(r=100.),row(x=25.))
    q = project(205.,height=28.)
    model = solve_from_scan_and_drop(scan,[q.real,q.imag],25.,yaw,60.,
                                    observation="centroid",effective_height_mm=28.)
    assert abs(model.L0_mm-180.) < 1e-5
    ref = (REF[0],REF[1],yaw)
    p = WorkcellPoses(travel=AxisPose(*ref), turntable_view=AxisPose(134.,raw_x,yaw),
                      qr_view=AxisPose(*ref), place_view=PlaceView(*ref,stack_z=134.),
                      hand_eye=asdict(model), hand_eye_scan=scan,
                      limits=dict(x=dict(min_limit=0.,max_limit=79.),
                                  r=dict(min_limit=-110.,max_limit=220.),
                                  z=dict(min_limit=0.,max_limit=150.,safe=100.)),
                      auto_safe_z=134.,work_z=dict(ground_layer1_z=6.,
                                                  ground_layer2_z=66.,tray_work_z=109.))
    p.hand_eye_reference = dict(view_pose=dict(scan["view_pose"]),ring_centers_px=scan["ring_centers_px"])
    p.visual_docs = {"rings":{"reference":dict(ring_centers_px=scan["ring_centers_px"])}}
    p.below_grab.grab_z_mm, p.below_grab.grab_z_saved = raw_z, True
    p.work_z["turntable_grab_z"] = raw_z
    tray = p.tray_turntable
    tray.captured_mask = 7
    tray.load_pose.x, tray.load_pose.r, tray.load_pose.safe_z = 20.,198.,134.
    tray.load_pose.work_z, tray.load_pose.saved = 109., True
    solver = prepare_below(p,require_3d=True)
    tx,tr,ok,_ = solver.solve(960.,540.+raw_x*F/(H-(raw_z+54.)))
    assert ok and abs(tx-20.)<.02 and abs(tr-yaw)<.02
    return p


def routes(path, speed=.95):
    grouped = {}
    with Path(path).open(encoding="utf-8",newline="") as f:
        for line in csv.DictReader(f):
            if float(line["speed"]) != speed:
                continue
            assert int(line["ok"]) and float(line["min_pred_mm"]) >= 4.
            key = tuple(line[k] for k in ("alpha_deg","zone","lag_ms","eff_pct"))
            data = grouped.setdefault(key,{})
            assert line["stage"] not in data
            data[line["stage"]] = int(line["ms"])/1000.
    assert len(grouped)==12 and all(set(g)==set(STAGES) for g in grouped.values())
    return sorted(grouped.values(),key=lambda g:sum(g.values()))


class Disk:
    """A clock-driven disk. Its schedule never reads the next requested color."""
    def __init__(self,b,period,epoch,colors,spin=.55,*,replenish=False):
        self.b, self.period, self.epoch, self.colors, self.spin = b,period,epoch,colors,spin
        self.top = b.p.below_grab.grab_z_mm-b.p.work_z["ground_layer1_z"]+60.
        self.mode = "idle"
        self.replenish = replenish
        self.batch_start = 0
        self.previous = None

    def switch(self,mode,reset):
        self.b.sleep(.025)
        if reset:
            self.previous = None
        self.mode = mode
        return True,""

    def phase(self,t):
        count, dt = divmod(t-self.epoch,self.period)
        return count + min(1.,dt/self.spin),dt

    def frame(self):
        assert self.mode=="material"
        b = self.b
        ts = math.floor((b.t-.018)*30.)/30.
        step,_ = self.phase(ts)
        z,x,r = (s.at(ts)[0] for s in b.axes)
        orientation = (z,x,r-b.p.place_view.r+90.)
        rad = 210.*(H-self.top)/F
        items = []
        removed = set()
        if not self.replenish:
            for event in b.log[self.batch_start:]:
                if event["op"]==20 and event["axis"]==0 and event["t"]+b.grip_s < ts:
                    phase,_ = self.phase(event["t"])
                    removed.add((round(phase)-1)%len(self.colors))
        for i,c in enumerate(self.colors):
            if i in removed:
                continue
            pt = 200.+rad-rad*cmath.rect(1.,2*math.pi*(i+1-step)/len(self.colors))
            uv = project(pt,orientation,self.top)
            if 0. <= uv.real < 1920. and 0. <= uv.imag < 1080.:
                items.append(dict(color_id=c,center_x=uv.real,center_y=uv.imag,captured=ts))
        if self.previous is not None and self.previous.captured==ts:
            return self.previous
        # Preserve a genuine immediately preceding exposure only. Sparse
        # polling is not a source of extra stop votes.
        previous = self.previous
        if previous is not None:
            previous.previous = None
        self.previous = MaterialFrame(items,ts,round(ts*1e9),previous=previous)
        return self.previous


class Aligned:
    """Measured station output fixture, including a budget for detection and stop."""
    def __init__(self,b,stage,align):
        self.b, self._direct, self.stage, self.align = b, True, stage, align
        self.locked_circle = DISK[0],DISK[1]+b.p.turntable_view.x*F/(H-b.p.below_grab.grab_z_mm-54.),DISK[2]

    def align_station(self):
        if self.stage.startswith("RAW"):
            self.b.arm.move_to_turntable_view()
        else:
            self.b.arm.move_to_place_view(stacked=self.stage=="STORAGE_2")
        self.b.sleep(self.align)
        return NS(aligned=True,radius=DISK[2],ring_pixels=self.b.p.hand_eye_scan["ring_centers_px"])

    def wait_arm(self):
        self.b.sleep(.02)

    def travel(self):
        self.b.arm.move_to_travel()
        self.b.sleep(.16)

    def begin_ring_work(self,stacked,pixels):
        self.stacked = stacked
        self.ring_targets = {i:RingTarget(self.b.p,i,stacked,pixels,ground_plane=True)
                             for i in range(1,4)}
        assert all(target.direct_hit() for target in self.ring_targets.values())

    def resolve_ring(self,idx):
        self.b.sleep(.14)  # fresh 120 ms rest vote plus an OPS frame
        return dict(self.ring_targets[idx].direct_hit(),ring_id=idx,stacked=self.stacked)


def simulate(route, period=4.3, *, code="156+123+156+321", colors=(1,5,6), offset=.1,
             tracking=True, align=1., hz=50., grip_s=.12, ack=.004, factory=Plant, verbose=False,
             yaw=90., raw_x=0., raw_z=40., overlap=True, replenish=False, stations=None):
    assert set(route)==set(STAGES)
    b = factory(geometry(yaw,raw_x,raw_z),(134.,0.,yaw),hz=hz,grip_s=grip_s,ack=ack)
    b.p.lift_overlap = overlap
    b.p.turntable_phase_tracking = tracking
    plan = parse_task_code(code)
    start = b.t
    disk = Disk(b,period,b.t,colors,replenish=replenish)
    seen, rows, messages = [], [], []
    def report(msg):
        if verbose:
            print(round(b.t-start,3),msg)
        messages.append(msg)
        if msg.startswith("picking color="):
            seen.append(dict(color=int(msg.split("=")[1][0]),**dict(re.findall(
                r"(motion_reason|wait_s|dwell_s|frames)=([^ ]+)",msg))))
    if stations is not None:
        stations.connect(b,disk,route)
    runner = StationOpsRunner(set_vision_mode=disk.switch, publish_twist=None, read_turntable=None,
                              read_pickup=None, read_rings=None, read_materials=disk.frame,
                              arm_executor=b.arm, report_progress=lambda *args:None,
                              align_cfg=StationAlignConfig(), session_factory=(stations if stations is not None
                                else lambda name: Aligned(b,name,align)),
                              sleep_fn=b.sleep, now_fn=b.now, log_fn=report)
    for name in STAGES:
        begin = b.t
        b.sleep(route[name])
        b.sleep(.08)  # segment dispatch and completion
        arrival = b.t
        ix = len(b.log)
        if name=="QR_SCAN":
            if stations is None:
                b.arm.move_to_qr_view()
                b.sleep(.80)
                b.arm.move_to_travel()
            else:
                plan = parse_task_code(stations.scan(code))
        elif name=="RETURN_TO_START":
            b.sleep(.20)
        else:
            batch = plan.batch1 if name.endswith("1") else plan.batch2
            if name.startswith("RAW"):
                # Initial angular phase is an input. No reset at the second visit.
                if name=="RAW_PICK_1":
                    # StationClock times the actual perception loops. The disk
                    # continues independently, first spin set by an input epoch.
                    disk.epoch = b.t+align+offset
                disk.batch_start = ix
                runner.run_raw_pick(batch)
                actual, descent = [], []
                for event in b.log[ix:]:
                    if event["op"]==2 and event["axis"]==0 and event["value"]==round(100*raw_z):
                        step,dt = disk.phase(event["t"])
                        assert disk.spin <= dt < period
                        descent.append(colors[(round(step)-1)%len(colors)])
                    if event["op"]==20 and event["axis"]==0 and abs(event["live"][0]-raw_z)<=.35:
                        step,dt = disk.phase(event["t"])
                        assert disk.spin <= dt < period-grip_s
                        actual.append(colors[(round(step)-1)%len(colors)])
                assert tuple(descent)==tuple(actual)==batch.colors
            elif name.startswith("ROUGH"):
                runner.run_rough_station(batch)
            else:
                runner.run_storage_station(batch)
        station_s = b.t-arrival
        b.sleep(station_dwell(1.,True))
        rows.append(dict(stage=name,route_s=route[name],station_s=round(station_s,4),
                         elapsed_s=round(b.t-begin,4),end_s=round(b.t-start,4)))
    assert runner.grab_ok==runner.place_ok==12
    assert tuple(x["color"] for x in seen)==plan.batch1.colors+plan.batch2.colors
    assert len(b.moves(0,op=20))==len(b.moves(2,op=20))==24
    assert len(b.moves(op=28))==24
    for e in b.log:
        if (e["op"]==2 and e["axis"]!=0) or e["op"]==28:
            assert e["z"] >= (105. if e["up"] else 100.)
        if e["op"]==2 and not e["axis"] and e["value"]<10000:
            assert e["xr_still"]
    assert math.isclose(sum(row["elapsed_s"] for row in rows),b.t-start,abs_tol=.0005)
    return dict(total_s=round(b.t-start,4),route_s=round(sum(route.values()),4),
                raw_s=round(sum(x["station_s"] for x in rows if x["stage"].startswith("RAW")),4),
                ring_s=round(sum(x["station_s"] for x in rows if x["stage"].startswith(("ROUGH","STORAGE"))),4),
                wait_s=round(sum(float(hit["wait_s"]) for hit in seen),4),
                disk_colors=list(colors),replenish=replenish,tracking=tracking,view_r=yaw,raw_x=raw_x,raw_z=raw_z,overlap_enabled=overlap,period_s=period,offset_s=offset,code=code,hz=hz,
                grip_s=grip_s,ack_s=ack,align_s=align,events=seen,rows=rows,
                overlap=sum(e["up"] for e in b.log if e["op"]==28 or e["op"]==2 and e["axis"]),
                moves=len(b.moves()),transfers=24,grabs=runner.grab_ok,places=runner.place_ok)
