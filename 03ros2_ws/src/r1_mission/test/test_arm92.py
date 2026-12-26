"""Physical interlocks must also hold with acceleration-limited, asynchronous feedback."""
import pytest

from plant92 import Plant
from r1_mission.servo_tray import LIFT_DISPATCH
from r1_mission.speed_accuracy import R512


@pytest.mark.parametrize("z", [6.,66.,89.,109.])
@pytest.mark.parametrize("hz", [25.,50.])
@pytest.mark.parametrize("tray", [True,False])
def test_upward_transfer(z,hz,tray):
    b = Plant(start=(z,35.,80.),hz=hz)
    if tray:
        b.arm.tray_action(1,"go_safe")
    else:
        b.arm.move_xr(20.,198.,132.)
    during = [e for e in b.log if e["op"] == 28 or e["op"] == 2 and e["axis"] in (1,2)]
    assert len(during) == 2+int(tray)
    assert all(105. <= e["z"] < 132. and e["up"] for e in during)
    assert LIFT_DISPATCH.get() is None
    b.arm.move_z(66.)
    assert b.moves(0)[-1]["xr_still"]
    assert all(row["arrived"] for row in b.read().values())


@pytest.mark.parametrize("key,val", [("moving",True),("state_name","MOVING"),("arrived",False),
                                     ("target",75.),("fault",5),("estop",True),("rx_mono",-2.)])
@pytest.mark.parametrize("axis", ["1","2"])
def test_peer_before_down(key,val,axis):
    b = Plant()
    b.inject = lambda d:d[axis].update({key:val})
    with pytest.raises(RuntimeError):
        b.arm.move_z(6.)
    assert not b.log


@pytest.mark.parametrize("fault", ["fault","bus_faulted","motion_blocked","estop","home_active",
                                   "limit_sw","rx_mono","target","stale","motor_ok","cancel","no_rise"])
def test_bad_lift_never_dispatches_xr_or_tray(fault):
    b = Plant(start=(6.,35.,80.))
    b.p.move_timeout_s = 1.1
    def inject(state):
        z = state["0"]
        if not b.log:
            return
        if fault == "cancel":
            b.stop_reason = "stop"
        elif fault in ("target","rx_mono","stale","motor_ok"):
            z[{"stale":"rx_mono"}.get(fault,fault)] = dict(
                target=130.,rx_mono=-1.,stale=5.,motor_ok=False)[fault]
        elif fault=="no_rise":
            z.update(pos=6.,moving=True,state_name="MOVING")
        else:
            z[fault]=True
    b.inject=inject
    with pytest.raises(RuntimeError):
        b.arm.tray_action(2,"go_work")
    assert not b.moves(1) and not b.moves(2) and not b.moves(op=28)
    assert LIFT_DISPATCH.get() is None


@pytest.mark.parametrize("cause", ["drop","echo","estop","limit","motor"])
def test_abort_on_guard_loss_after_overlap(cause):
    b = Plant(start=(6.,52.,85.))
    def inject(d):
        if b.moves(2):
            d["0"].update(dict(drop=dict(pos=104.),echo=dict(target=100.),estop=dict(estop=True),
                                limit=dict(limit_sw=True),motor=dict(motor_ok=False))[cause])
    b.inject = inject
    with pytest.raises(RuntimeError):
        b.arm.tray_action(0,"test_place")
    assert not b.moves(op=20)
    assert all(e["value"]==13200 for e in b.moves(0))
    assert {0,1,2} <= {e["axis"] for e in b.moves(op=3)}
    assert LIFT_DISPATCH.get() is None


@pytest.mark.parametrize("z", [6.,66.,89.,109.])
@pytest.mark.parametrize("offset", [.5,2.,4.])
def test_down_soft_land(z,offset):
    b=Plant()
    b.stall[0]=z+offset
    b.arm.move_z(z)
    stop,=b.moves(op=3)
    assert .45 <= stop["t"]-5. < .56
    assert b.read()["0"]["state_name"]=="READY"
    assert len(b.moves(0))==1
    b.arm.move_z(132.)
    assert b.read()["0"]["pos"]==132.


@pytest.mark.parametrize("start,goal,pause",[(6.,132.,130.),(6.,109.,108.),(132.,6.,10.01),
                                               (140.,131.,133.),(140.,132.,134.),(132.,6.,5.5)])
def test_not_safe_contact_or_up_means_one_retry(start,goal,pause):
    b=Plant(start=(start,30.,90.))
    b.stall[0]=pause
    b.arm.move_z(goal)
    stop,=b.moves(op=3)
    assert stop["t"]-5.>=1.4
    assert [cmd["value"] for cmd in b.moves(0)]==[round(goal*100)]*2
    assert b.read()["0"]["pos"]==goal


@pytest.mark.parametrize("axis", [0,1,2])
def test_persistent_stall_stops_retries_once_and_reports_all_axes(axis):
    b=Plant()
    b.p.move_timeout_s = 2.
    def inject(d):
        if b.moves(axis) and (not b.moves(axis,3) or len(b.moves(axis))==2):
            d[str(axis)].update(moving=True,state_name="MOVING",pos=[136.,25.,100.][axis])
    b.inject=inject
    # The drive must really acknowledge the first stop at the stalled position.
    b.stall[axis]=[136.,25.,100.][axis]
    with pytest.raises(RuntimeError,match="Z/X/R="):
        if axis == 0:
            b.arm.move_z(140.)
        else:
            b.arm.move_xr(50. if axis==1 else 20.,165. if axis==2 else 90.,132.)
    # One retry only. Abort also stops the final outstanding command.
    assert [e["op"] for e in b.log if e["axis"]==axis] == [2,3,2,3]


def test_soft_stop_must_be_acknowledged_before_gripping():
    b=Plant()
    b.stall[0]=8.
    def inject(d):
        if b.moves(0,3):
            d["0"].update(moving=True,state_name="MOVING")
    b.inject=inject
    with pytest.raises(RuntimeError,match="STOP"):
        b.arm.move_z(6.)
    assert not b.moves(op=20)


@pytest.mark.parametrize("hz", [25.,40.,50.])
def test_fast_gripper_open_twice_close_hold(hz):
    b=Plant(hz=hz)
    b.arm.ensure_gripper_open()
    assert b.now()==5. and not b.log
    b.arm.gripper_close()
    assert .27 <= b.now()-5. <= .36
    start=b.now()
    b.arm.gripper_open()
    assert .12 <= b.now()-start < .19
    b.arm.ensure_gripper_open()
    assert [e["axis"] for e in b.moves(op=20)]==[0,2]


def test_claw_wait_for_actual_encoder_and_x2_buffer():
    b=Plant(start=(89.,30.,90.))
    b.servo = (b.now()+.66,b.closed,b.open)
    b.arm.park_for_ring_shift()
    assert b.log[0]["t"]>=5.76
    assert b.moves(1)[-1]["value"]==200 and b.read()["1"]["pos"]==2.
    assert b.p.place_view.x == 0.


@pytest.mark.parametrize("bad", [dict(pos=2726),dict(pos=1890),dict(err=1),dict(err_status=1),
                                 dict(moving=True),dict(online=False),dict(rx_mono=3.49),
                                 dict(age_ms=1501),dict(valid=False),dict(cal_active=True)])
def test_closed_or_bad_gripper_prevents_shift_with_diagnostic(bad):
    b=Plant()
    b.arm._read_gripper_state=lambda:({**b.grip()[0],**bad},b.grip()[1])
    with pytest.raises(RuntimeError,match=r"pos=.*open=.*moving=.*online=.*err=.*age=.*cal_active="):
        b.arm.park_for_ring_shift()
    assert not b.log


def test_jitter_only_short_during_shift():
    b=Plant()
    b.arm._read_gripper_state=lambda:({**b.grip()[0],"moving":True},b.grip()[1])
    b.arm.require_shift_gripper(moving_check=True)
    with pytest.raises(RuntimeError):
        b.arm.require_shift_gripper()
    b.sleep(.16)
    with pytest.raises(RuntimeError):
        b.arm.require_shift_gripper(moving_check=True)


@pytest.mark.parametrize("slot",[0,2])
@pytest.mark.parametrize("bad", ["frozen","eager_ready","invalid","missing","no_motion"])
def test_no_open_or_close_on_bad_stream(slot,bad):
    b=Plant()
    def grip():
        data,cal=b.grip()
        data["pos"] = b.open if slot==0 else b.closed
        if bad=="frozen":
            data["rx_mono"]=5.
        elif bad=="invalid":
            data["valid"]=False
        elif bad=="missing":
            return {},cal
        else:
            data.update(moving=False,speed=0)
        return data,cal
    b.arm._read_gripper_state=grip
    with pytest.raises(RuntimeError):
        b.arm.gripper_open() if slot==2 else b.arm.gripper_close()


def test_r_preload_from_small_angle_and_explicit_opt_out():
    for enabled in (False,True):
        b=Plant(start=(132.,15.,12.))
        b.p.ring_one_way=enabled
        b.arm.approach_ring(34.,58.,132.)
        assert [e["value"] for e in b.moves(2)]==([19800,5800] if enabled else [5800])


def test_no_extra_z_and_serial_control():
    b=Plant(start=(6.,35.,80.))
    b.p.lift_overlap=False
    b.arm.move_xr(30.,90.,132.)
    assert all(not e["up"] for e in b.moves(1)+b.moves(2))
    b.arm.move_z(132.)
    assert len(b.moves(0))==1
    assert R512==dict(z=(5400,1250),x=(3200,480),r=(4200,800))


@pytest.mark.parametrize("axis", ["1","2"])
@pytest.mark.parametrize("when",["before","during"])
@pytest.mark.parametrize("failure",["new_target","echo_lost","stale","unsettled","missing","invalid"])
def test_command_identity_through_descent(axis,when,failure):
    b=Plant()
    b.arm.move_xr(54.,64.,132.)
    def corrupt(state):
        if when=="before" or b.moves(0):
            row=state[axis]
            if failure=="new_target":
                row.update(pos=row["pos"]+6.,target=row["target"]+6.)
            elif failure=="echo_lost":
                del row["target"]
            elif failure=="stale":
                row["rx_mono"]-=.61
            elif failure=="unsettled":
                row["arrived"]=False
            elif failure=="missing":
                del state[axis]
            else:
                row["motor_ok"]=False
    original=b.arm._read_arm_state
    # The test plant's own transmit logger needs all three axes, even when
    # the receiver drops a row.
    def receiver():
        state=original()
        corrupt(state)
        return state
    b.arm._read_arm_state=receiver
    with pytest.raises(RuntimeError):
        b.arm.move_z(6.)
    assert not b.moves(op=20)
    assert len(b.moves(0))==int(when=="during")
    assert len(b.moves(0,op=3))==int(when=="during")


def test_stop_attempts_every_inflight_axis_even_if_one_dispatch_fails():
    b=Plant()
    b.arm._sent={0:4.,1:4.,2:4.}
    attempts=[]
    def failure(op,axis,*args):
        assert op==3
        attempts.append(axis)
        if axis==0:
            raise OSError("offline")
        return axis==2,"link"
    b.arm._send_arm_cmd=failure
    with pytest.raises(RuntimeError,match="STOP"):
        b.arm.stop_issued_axes()
    assert attempts==[0,1,2] and set(b.arm._sent)=={0,1}


@pytest.mark.parametrize("case",["normal","different_slot","command","expired","lost_height","cancel"])
def test_ready_tray_handoff_must_be_local_settled_and_single_use(case):
    from match92 import geometry, REF
    from r1_mission.ring_assist import RingTarget
    b=Plant(geometry(),REF)
    hit=RingTarget(b.p,1,False,b.p.hand_eye_scan["ring_centers_px"],ground_plane=True).direct_hit()
    b.arm.place_tray_to_ring(0,1,next_tray=1,ring_hit=dict(hit,ring_id=1,stacked=False))
    assert len(b.moves(op=28))==2 and b.arm._staged_tray
    if case=="expired":
        b.sleep(.81)
    elif case=="command":
        b.arm.move_xr(15.,198.,134.)
    elif case=="cancel":
        b.stop_reason="stop"
    elif case=="lost_height":
        b.inject=lambda s:s["0"].update(pos=85.)
    if case in ("lost_height","cancel"):
        with pytest.raises(RuntimeError):
            b.arm.tray_action(1,"test_pick")
        assert len(b.moves(0,op=20))==1
    else:
        b.arm.tray_action(2 if case=="different_slot" else 1,"test_pick")
        assert len(b.moves(op=28))==(2 if case=="normal" else 3)
        assert b.arm._staged_tray is None
        assert len(b.moves(0,op=20))==2
        assert all(e["xr_still"] for e in b.moves(0) if e["value"]<11000)


def test_device_age_counts_in_shift_and_open_proof():
    b=Plant()
    def read_old():
        grip,cal=b.grip()
        grip.update(age_ms=900,rx_mono=b.t-.65)
        return grip,cal
    b.arm._read_gripper_state=read_old
    with pytest.raises(RuntimeError,match="1.550"):
        b.arm.require_shift_gripper()


def test_repeated_old_position_cannot_become_new_by_republication():
    b=Plant()
    def freeze():
        grip,cal=b.grip()
        grip.update(age_ms=round(1000*(grip["rx_mono"]-5.)))
        return grip,cal
    b.arm._read_gripper_state=freeze
    with pytest.raises(RuntimeError):
        b.arm.gripper_close()


def test_real_lower_message_layout_and_motion_deadline(monkeypatch):
    import struct
    from types import SimpleNamespace as NS
    import threading
    from r1_mission import mission_node as mn
    n=NS(_station_lock=threading.Lock(),_lower_gripper={})
    raw=bytearray(40)
    struct.pack_into("<HBBH",raw,0,2450,0,3,18)
    struct.pack_into("<H",raw,18,213)
    raw[27]=1
    struct.pack_into("<H",raw,28,1350)  # chassis cycle diagnostic, not the claw age
    mn.MissionNode._on_lower_gripper_status(n,NS(data=raw.hex()))
    grip=n._lower_gripper
    assert grip["pos"]==2450 and grip["age_ms"]==18 and grip["speed"]==213
    assert grip["moving"] and grip["online"] and not grip["cal_active"] and grip["valid"]
    raw[3]=5
    raw[26]=4
    mn.MissionNode._on_lower_gripper_status(n,NS(data=raw.hex()))
    assert not n._lower_gripper["valid"] and n._lower_gripper["cal_active"]
    assert n._lower_gripper["err_status"]==4


@pytest.mark.parametrize("kind",["mission_cancel","timeout","completion","legacy","shutdown"])
def test_rpc_wakeup_needs_a_real_reply(kind,monkeypatch):
    from types import SimpleNamespace as NS
    from r1_mission import mission_node as mn
    ticks=[]
    class FakeEvent:
        signalled=False
        def set(self):
            self.signalled=True
        def wait(self,s):
            ticks.append(s)
            if kind=="completion":
                f.ready=True
                f.callback(f)
                assert self.signalled
    f=NS(ready=False,done=lambda:f.ready,add_done_callback=lambda cb:setattr(f,"callback",cb))
    if kind=="legacy":
        del f.add_done_callback
    monkeypatch.setattr(mn,"threading",NS(Event=FakeEvent))
    monkeypatch.setattr(mn,"time",NS(monotonic=lambda:sum(ticks),sleep=lambda s:ticks.append(s)))
    monkeypatch.setattr(mn,"rclpy",NS(ok=lambda:kind!="shutdown"))
    n=NS(_cancel_event=NS(is_set=lambda:kind=="mission_cancel"))
    result=mn.MissionNode._wait_future(n,f,.05,cancelable=kind=="mission_cancel")
    assert result is (kind=="completion")
    if kind=="completion":
        assert len(ticks)==1
    elif kind in ("timeout","legacy"):
        assert .05<=sum(ticks)<=.06
    else:
        assert not ticks


@pytest.mark.parametrize("path", ["tray","xr", "second_axis", "monitor"])
@pytest.mark.parametrize("field", ["pos","target"])
def test_absolute_rotation_gate_is_not_a_waypoint_tolerance(path,field):
    # Be slightly above the requested waypoint when corrupting only the echo.
    z = 100.02 if field == "target" else 100.
    b = Plant(start=(z,20.,90.))
    b.p.tray_turntable.load_pose.safe_z = 100.
    def low(data):
        if path in ("tray","xr") or len(b.moves()) >= (1 if path=="second_axis" else 2):
            data["0"][field] = 99.99
    b.inject = low
    with pytest.raises(RuntimeError,match="旋转联锁|禁止转盘"):
        if path=="tray":
            b.arm.rotate_tray_to_slot(0,linked=True)
        else:
            b.arm.move_xr(30.,70.,100.)
    assert not b.moves(op=28)
    axes = [e["axis"] for e in b.moves() if e["axis"]]
    assert axes == {"xr":[], "tray":[], "second_axis":[1], "monitor":[1,2]}[path]
    assert axes == [e["axis"] for e in b.moves(op=3) if e["axis"]]


@pytest.mark.parametrize("axis", [0,1,2])
def test_abort_preserves_both_diagnostics_and_retry_handle(axis):
    b = Plant()
    b.p.move_timeout_s = .28
    b.stall[axis] = (133.,22.,92.)[axis]
    b.arm._send_arm_cmd = lambda op,*args: (False,"模拟拒绝") if op==3 else b.send(op,*args)
    with pytest.raises(RuntimeError, match="timed out waiting for axes.*Z/X/R=.*STOP.*模拟拒绝"):
        if axis == 0:
            b.arm.move_z(140.)
        else:
            b.arm.move_xr(50. if axis==1 else 20.,165. if axis==2 else 90.,132.)
    assert axis in b.arm._sent
    b.arm._send_arm_cmd = b.send
    b.arm.stop_issued_axes()
    assert not b.arm._sent
