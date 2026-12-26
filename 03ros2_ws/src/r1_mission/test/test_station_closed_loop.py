"""Closed-loop host bench. True pose, OPS and camera are independent observations."""
import json
import math
from pathlib import Path
import random
from types import SimpleNamespace as NS

import pytest
from r1_mission.drive_plan import Pose, Field, distance, wrap
from r1_mission.ops_calibration import OpsDriftCorrector, RigidTransform2D
from r1_mission.station_calibration import StationStore, profile, view_pose
from r1_mission.station_nudge import StationMotion, MotionError, body_target, displacement
from r1_mission.station_session import StationSession

VIEWS = dict(travel=dict(z=90., x=0., r=0.), qr_view=dict(z=130., x=0., r=-90.),
             turntable_view=dict(z=130., x=59.73, r=-89.53),
             place_view=dict(z=130., x=0., r=-90., stack_z=165.))


def field_model():
    f = Field([0]*240**2, 240, 240, .01, Pose(0., 0., 0.), (.145, .14))
    f.boxes = [(x, y, .225, .225) for x in (.775, 1.625) for y in (.775, 1.625)]
    f.boxes += [(.05, 1.2, .05, .29), (1.2, 2.35, .29, .05)]
    return f


def anchor(stage):
    return {"QR": Pose(1.2, .3, 0.), "ROUGH": Pose(.35, 1.20, -math.pi/2),
            "STORAGE": Pose(1.20, 2.05, math.pi), "RAW": Pose(2.05, 1.20, math.pi/2)}[stage.split("_")[0]]


def seed_config(store, layer, pts=None):
    p = view_pose(VIEWS, layer)
    disk = layer == "turntable"
    if layer == "qr":
        return
    centres = pts or ([(960., 540.)] if disk else [(585., 540.), (960., 540.), (1335., 540.)])
    store.reference(layer, p, centres, radius=375.)
    doc = store.read(layer)
    if disk:
        doc["turntable"]["image_to_body_mm"] = [[.4, 0.], [0., -.4]]
    else:
        doc["correction_calibration"]["chassis_image_to_motion"] = [[1,0,0],[0,1,0],[0,0,-1]]
    store.paths[layer].write_text(json.dumps(doc), encoding="utf8")


class Rig:
    """50 Hz fresh OPS, delayed velocity FIFO, 25 Hz noisy camera. Time is virtual."""
    def __init__(self, tmp, stage="ROUGH_1", *, delay=.2, seed=1, gain=(1., 1., 1.),
                 drift=(0., 0., 0.), offset=(0., 0., 0.), random_mm=0.):
        self.stage = stage
        self.nominal = anchor(stage)
        self.target = body_target(self.nominal, random_mm)
        self.true = body_target(self.nominal, *offset)
        self.layer = profile(stage)
        self.field = field_model()
        self.store = StationStore(tmp/"station_align.json", tmp/"ring_station.json")
        self.time = 1.
        self.random = random.Random(seed)
        self.delay = delay
        self.gain = gain
        self.raw = self.true
        self.drift = drift
        self.readings = []
        self.trajectory = []
        self.vel = (0., 0., 0.)
        self.vel_out = self.vel
        self.commands = []
        self.trace = []
        self.block = ""
        self.arm_pose = view_pose(VIEWS, "travel")
        self.poses = json.loads(json.dumps(VIEWS))
        self.corrector = OpsDriftCorrector()
        self.corrector.reset_identity()
        self.stop_after = math.inf
        self.lost = False
        self.partial = False
        self.fallback = False
        self.frame_kind = None
        self.captured = None
        self.min_true_clearance = math.inf
        self.next_ops = self.time
        self.next_frame = self.time+.04
        self.update_odom()
        seed_config(self.store, self.layer)
        self.setup()

    def setup(self):
        self.drive = StationMotion(self.field, self.read, self.command, self.zero,
            lambda r: not any(self.vel_out), lambda: self.block, now=lambda:self.time,
            sleep=self.advance)
        self.session = StationSession(self.stage, self.nominal, motion=self.drive, arm=self,
            store=self.store, poses=lambda:self.poses, position=self.axis_feedback,
            wait_arm=self.wait_arm, vision=self.mode, read_frame=lambda layer:self.captured,
            event=self.trace.append, update=self.update, fallback=lambda:self.fallback)

    def axis_feedback(self):
        return {str(i): dict(pos=self.arm_pose[k], target=self.arm_pose[k],
                             state_name="READY", homed=True, rx_mono=self.time,
                             motor_ok=True, moving=False, fault=0)
                for i, k in enumerate("zxr")}

    def update_odom(self):
        x, y, h = self.drift
        self.raw = Pose(self.true.x+x/1000., self.true.y+y/1000., wrap(self.true.yaw+math.radians(h)))
        self.readings.append(NS(pose=self.raw, stamp=self.time, velocity=self.vel))
        self.trajectory.append(self.true)
        self.next_ops += .02
        self.min_true_clearance = min(self.min_true_clearance, self.field.clearance(self.true))

    def advance(self, duration):
        finish = self.time+duration
        while self.time < finish-1e-10:
            dt = min(.0025, finish-self.time)
            if self.commands and self.commands[0][0] <= self.time+1e-9:
                while self.commands and self.commands[0][0] <= self.time+1e-9:
                    _, v = self.commands.pop(0)
                    self.vel = tuple(a*b for a,b in zip(v, self.gain))
            vx, vy, w = self.vel
            self.true = body_target(self.true, vx*dt*1000., vy*dt*1000., math.degrees(w*dt))
            self.time += dt
            if self.time+1e-8 >= self.next_ops:
                self.update_odom()
            if self.time+1e-8 >= self.next_frame:
                self.captured = self.camera()
                self.next_frame += .04
            if self.time >= self.stop_after:
                self.block = "operator stop"

    def read(self):
        last = self.readings[-1]
        return NS(pose=self.corrector.odom_to_map(last.pose), stamp=last.stamp, velocity=last.velocity)

    def command(self, _, values):
        if any(values):
            travel = view_pose(VIEWS, "travel")
            assert self.arm_pose in (view_pose(VIEWS, self.layer), travel, dict(travel,x=2.))
        self.vel_out = values
        self.commands.append((self.time+self.delay, values))

    def zero(self):
        self.command(None, (0., 0., 0.))

    def wait_arm(self):
        assert not any(self.vel_out) and math.hypot(*self.vel[:2]) <= .012 and abs(self.vel[2]) <= .03

    def set_arm(self, layer):
        self.wait_arm()
        self.arm_pose = view_pose(self.poses, layer)
        self.trace.append(dict(type="arm", layer=layer))

    def move_to_place_view(self, stacked):
        self.set_arm("stacking" if stacked else "rings")

    def move_to_turntable_view(self):
        self.set_arm("turntable")

    def move_to_travel(self):
        self.set_arm("travel")

    def move_to_qr_view(self):
        self.set_arm("qr")

    def mode(self, name, clear):
        self.frame_kind = name
        self.trace.append(dict(type="vision", mode=name))
        return True, "ok"

    def camera(self):
        stamp = self.time
        layer = self.layer
        noise = lambda: self.random.gauss(0., .21)
        dx, dy, yaw = displacement(self.true, self.target)
        points = ()
        detected = not self.lost
        partial = False
        if layer == "turntable":
            detected = detected and abs(dx) < 32.
            points = ((960.+dx/.4+noise(), 540.-dy/.4+noise()),)
        elif layer != "qr":
            c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
            points = tuple((960.+(dx+d*c)/.4+noise(), 540.-(dy+d*s)/.4+noise())
                           for d in (-150., 0., 150.))
            if self.partial and abs(dx) > 28.:
                points = (points[1],)
                detected, partial = False, True
        return dict(layer=layer, detected=detected, partial=partial, stable=True, centres=points,
                    stamp_ns=round(stamp*1e9), captured=stamp, radius_px=375.)

    def update(self, stage, result):
        r = self.corrector.update_from_window(stage, self.nominal, self.readings[-16:],
            aligned=result.aligned, now_mono=self.time)
        assert r.accepted, r
        self.trace.append(dict(type="update", **r.as_dict()))

    def code(self):
        if abs(self.true.x-self.target.x) < .008:
            return "156+123+516+231"
        return ""


@pytest.mark.parametrize("stage", ("ROUGH_1", "ROUGH_2", "STORAGE_1", "STORAGE_2"))
def test_ring_drift(tmp_path, stage):
    rig = Rig(tmp_path, stage, offset=(35., -25., 3.5), drift=(8., -6., .55))
    result = rig.session.align_station()
    assert result.steps <= 3
    assert distance(rig.true, rig.target) < .001
    assert abs(wrap(rig.true.yaw-rig.target.yaw)) < math.radians(.4)
    assert rig.min_true_clearance >= .004
    assert rig.corrector.history[-1].accepted
    assert distance(rig.read().pose, rig.nominal) < .0001
    assert [t["action"] for t in rig.trace if t["type"] == "move"][0] == "先转正"


@pytest.mark.parametrize("random_mm", (-95., 95.))
def test_random_table(tmp_path, random_mm):
    rig = Rig(tmp_path, "RAW_PICK_1", random_mm=random_mm)
    result = rig.session.align_station()
    assert result.steps <= 4
    assert distance(rig.true, rig.target) <= .004
    assert not rig.corrector.history
    rig.session.travel()
    assert distance(rig.true, rig.nominal) < .008
    assert not rig.corrector.history
    assert all(1.06 <= p.y <= 1.34 and abs(p.x-rig.nominal.x) < .001 for p in rig.trajectory)


def test_qr_step_and_return(tmp_path):
    rig = Rig(tmp_path, "QR_SCAN", random_mm=90.)
    assert rig.session.scan(lambda: None, rig.code, 12.) == "156+123+516+231"
    assert distance(rig.true, rig.nominal) < .008 and not rig.corrector.history
    assert all(1.06 <= p.x <= 1.34 and p.y == .30 for p in rig.trajectory)


@pytest.mark.parametrize("stage", ("RAW_PICK_2", "ROUGH_2", "STORAGE_2"))
def test_reference_and_micro(tmp_path, stage):
    rig = Rig(tmp_path, stage)
    rig.session.calibrate("reference")
    rig.setup()
    rig.session.calibrate("micro")
    assert distance(rig.true, rig.nominal) < .001
    assert rig.store.read(rig.layer)["micro_calibration"]["complete"]
    assert not rig.corrector.history


def _node(rig, monkeypatch):
    import threading
    from r1_mission import mission_node as mn
    n = object.__new__(mn.MissionNode)
    n._ops_corrector = rig.corrector
    n._ops_lock = threading.Lock()
    n._station_faults = 0
    n._wait_arm_window = rig.wait_arm
    n.target = NS(stage=rig.stage, x=rig.nominal.x, y=rig.nominal.y,
                  yaw_deg=math.degrees(rig.nominal.yaw))
    n._execution_pose_blocker = lambda: ""
    n.drive = NS(checkpoint_reached=lambda: None)
    n.recorder = NS(active=True, record_diag_event=rig.trace.append)
    n.get_logger = lambda: NS(info=lambda t: None)
    n._publish_ops_calibration_status = lambda: None
    n._publish_map_to_odom = lambda: rig.trace.append(dict(type="tf", data=n._segment_transform()))
    monkeypatch.setattr("r1_mission.ops_calibration.time", NS(monotonic=lambda: rig.time))
    return n


def check_upload(rig, node, next_stage, *, goal=None):
    from r1_mission.fast_route import plan_fast
    from r1_mission.mission_definition import load_mission_definition
    from r1_mission.segment_client import SegmentClient
    defn = load_mission_definition(Path(__file__).resolve().parents[1]/"config/mission.yaml")
    leg = plan_fast(defn.corridors, rig.field, rig.nominal, goal or anchor(next_stage), next_stage,
                    reverse_speed=.9, speed_scale=1., f429=True)
    leg.validate(rig.field, rig.read().pose)
    sent = []
    client = SegmentClient(NS(create_publisher=lambda *a:NS(publish=sent.append),
                              create_subscription=lambda *a, **kw: None), node._segment_transform, None)
    client.upload(leg, 20.)
    tf = RigidTransform2D(*sent[0].map_from_odom)
    assert tf == node._segment_transform()
    assert distance(tf.apply(rig.raw), Pose(*sent[0].parts[0].start)) < .008
    return tf


def test_tf_and_actual_f429_upload(tmp_path, monkeypatch):
    rig = Rig(tmp_path, offset=(35., -25., 3.5), drift=(9., -5., .55))
    n = _node(rig, monkeypatch)
    def update(stage, result):
        n._station_samples = rig.readings[-16:]
        n._on_station_visual_aligned(stage, result)
    rig.session.update = update
    rig.session.align_station()
    published, = [e["data"] for e in rig.trace if e["type"] == "tf"]
    assert published != RigidTransform2D()
    assert check_upload(rig, n, "STORAGE_1") == published
    assert len([e for e in rig.trace if e["type"] == "ops_update" and e["accepted"]]) == 1
    for wrong in ("QR_SCAN", "RAW_PICK_1", "RAW_PICK_2", "STORAGE_1"):
        with pytest.raises(RuntimeError):
            n._on_station_visual_aligned(wrong, NS(aligned=True))
    assert len(rig.corrector.history) == 1


@pytest.mark.parametrize("stage,delta,following", [
    ("QR_SCAN", 90., "RAW_PICK_1"), ("RAW_PICK_1", -95., "ROUGH_1"),
    ("RAW_PICK_1", 95., "ROUGH_1"), ("RAW_PICK_2", 95., "ROUGH_2")])
def test_random_actual_next_leg_upload(tmp_path, monkeypatch, stage, delta, following):
    rig = Rig(tmp_path, stage, random_mm=delta)
    n = _node(rig, monkeypatch)
    if stage == "QR_SCAN":
        rig.session.scan(lambda: None, rig.code, 12.)
    else:
        rig.session.align_station()
        rig.session.travel()
    assert check_upload(rig, n, following) == RigidTransform2D()
    assert not rig.corrector.history


def test_partial_missing_and_special_fallback(tmp_path):
    rig = Rig(tmp_path, offset=(55., 0., 0.))
    rig.partial = True
    rig.session.align_station()
    assert len([e for e in rig.trace if "边环" in e.get("action","")]) == 1
    assert rig.corrector.history[-1].accepted
    for ok in (False, True):
        r = Rig(tmp_path, "STORAGE_2")
        r.lost = True
        r.fallback = ok
        if ok:
            assert r.session.align_station().fallback
        else:
            with pytest.raises(MotionError):
                r.session.align_station()
        assert not r.corrector.history


def test_disconnected_camera_and_repeated_frame_stop(tmp_path):
    rig = Rig(tmp_path, "STORAGE_2")
    rig.fallback = True
    rig.session.align._frame = lambda layer: dict(rig.camera(), stamp_ns=1)
    with pytest.raises(MotionError, match="1.2 s"):
        rig.session.align_station()
    assert not any(rig.vel_out) and not rig.corrector.history


@pytest.mark.parametrize("condition", ["stop", "stale", "slip", "arm"])
def test_motion_faults_stop_and_do_not_update(tmp_path, condition):
    rig = Rig(tmp_path, offset=(35., -25., 3.5))
    if condition == "stop":
        rig.stop_after = 1.45
    elif condition == "stale":
        rig.next_ops = 80.
    elif condition == "slip":
        rig.gain = (0., 0., 0.)
    else:
        rig.session._position = lambda: dict(rig.axis_feedback(), **{"0": dict(rig.axis_feedback()["0"], pos=40.)})
    with pytest.raises(MotionError):
        rig.session.align_station()
    assert not any(rig.vel_out)
    assert not rig.corrector.history


def test_clearance_endpoint_and_mid_rotation():
    from r1_mission.station_nudge import safe_target
    f = field_model()
    p = anchor("ROUGH_1")
    goal = body_target(p, 0., -130.)
    q = safe_target(f, p, goal)
    assert .004 <= f.clearance(q) <= .006 and q != goal
    with pytest.raises(MotionError):
        safe_target(f, p, goal, exact=True)
    p = Pose(.18, .28, 0.)
    goal = p._replace(yaw=math.pi/2)
    assert min(f.clearance(p), f.clearance(goal)) > .004
    with pytest.raises(MotionError):
        safe_target(f, p, goal, exact=True)


def test_station_wall_check_before_extending(tmp_path):
    r = Rig(tmp_path, "RAW_PICK_1")
    r.field.x1 = r.nominal.x + .26
    assert r.field.clearance(r.true) > .004
    with pytest.raises(MotionError, match="伸臂状态下外墙净空不足"):
        r.session.align_station()
    assert not [row for row in r.trace if row["type"] == "arm"]
    assert all(not any(v) for _, v in r.commands)


def test_preserve_first_station_error_on_failed_vision_cleanup(tmp_path):
    r = Rig(tmp_path, "ROUGH_1")
    r.block = "operator aborted"
    r.session.vision = lambda *args: (False, "offline")
    with pytest.raises(MotionError, match="operator aborted"):
        r.session.align_station()
    assert r.trace[-1]["type"] == "vision_release_error"
    assert not any(r.vel_out)
