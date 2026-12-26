"""The existing HTTP handler and arm/vision leases, no network or vehicle."""
import time
from types import SimpleNamespace as NS

import pytest

from r1_mission.below_grab import MaterialFrame, WAIT_MOTION
from r1_mission import workcell_config as wc
from test_servo_tray import rig
from test_workcell_pick import cell, http
from test_turntable_3d_http import setup_cell, target, live, fresh_stream


@pytest.mark.parametrize("bad", ["false", "true", 0, 1, None, [], {}])
def test_http_motion_flag_is_strict_boolean(cell, bad):
    c = setup_cell(cell)
    status, d = http(c.n,"below_grab","pick_to_tray",color=1,tray_idx=0,require_motion_first=bad)
    assert status == 400 and "require_motion_first" in d["error"]
    assert not c.calls and not c.modes


@pytest.mark.parametrize("action", ["dry_run","pick_to_tray"])
@pytest.mark.parametrize("active", [False,True])
def test_enabled_option_never_spends_cached_stationary_target(cell, action, active):
    c = setup_cell(cell)
    live(c)
    if active:
        c.n.vision_mode = "material_pickup"
    fresh_stream(c)
    files = [c.c, c.p, *c.store.paths.values()]
    original = [f.read_bytes() for f in files]
    code,d = http(c.n,"below_grab",action,tray_idx=0,color=1,require_motion_first=True)
    assert code >= 400 and WAIT_MOTION in d["error"] and not c.calls
    assert not c.n._below_wait and len(c.stamps) >= 4
    assert c.modes == ([] if active else [("material_pickup",True),("idle",False)])
    assert original == [f.read_bytes() for f in files]


@pytest.mark.parametrize("option", [{}, {"require_motion_first":False}])
def test_default_static_pick_accepts_unmoving_exposures(cell, option):
    c = setup_cell(cell)
    fresh_stream(c)
    result = c.post("below_grab","pick_to_tray",tray_idx=0,color=1,**option)
    assert result["motion_reason"] == "not_required" and result["frames"] >= 4
    assert result["wait_s"] >= result["dwell_s"] >= .05
    assert c.modes[-1][0] == "idle" and (2,0,4012) in c.calls


@pytest.mark.parametrize("outcome", ["dry_run", "occluded", "moved", "stop"])
def test_opted_in_real_http_flow(cell, outcome):
    c = setup_cell(cell)
    # Keep a generous exposure budget on slow CI machines.
    wc.update_file(c.p, dict(below_grab={"wait_timeout_s":1.5}))
    live(c)
    reads = []
    files = [c.p,c.c,*c.store.paths.values()]
    before = [f.read_bytes() for f in files]

    def observe():
        assert c.n.vision_mode == "material_pickup"
        c.refresh()
        reads.append(c.n._below_wait)
        t = time.monotonic()
        if len(reads) <= 2:
            return MaterialFrame([],t)
        if (2,2,9700) in c.calls:
            assert (2,0,4012) not in c.calls
            if outcome == "stop":
                c.n._pose_stop.set()
            if outcome == "occluded":
                return MaterialFrame([],t)
            return MaterialFrame([dict(target(),center_x=1300.,captured=t)],t)
        return MaterialFrame([dict(target(),captured=t)],t)
    c.n._pick_materials = observe
    action = "dry_run" if outcome == "dry_run" else "pick_to_tray"
    status,d = http(c.n,"below_grab",action,tray_idx=0,color=1,require_motion_first=True)
    assert WAIT_MOTION in reads and (2,2,9700) in c.calls
    assert c.modes == [("material_pickup",True),("idle",False)] and not c.n._below_wait
    assert before == [f.read_bytes() for f in files]
    if outcome in ("occluded","dry_run"):
        assert status == 200 and d["motion_reason"] == "entered_window" and d["frames"] >= 4
        assert ((2,0,4012) in c.calls) == (outcome == "occluded")
    else:
        assert status >= 400 and (2,0,4012) not in c.calls and not any(op == 28 for op,_,_ in c.calls)
        assert ("after_xr" if outcome=="moved" else "停止") in d["error"]


def test_material_callback_preserves_real_empty_stamp_and_drops_duplicate(cell):
    n = cell.n
    n._material_stamp_ns = 0
    n.materials_received_at = None
    n.get_clock = lambda:NS(now=lambda:NS(nanoseconds=1_300_000_000))
    msg = NS(header=NS(stamp=NS(sec=1, nanosec=200_000_000)),materials=[])
    n._on_materials(msg)
    a = n._pick_materials()
    assert not a and a.stamp_ns == 1_200_000_000 and a.captured < time.monotonic()
    n._on_materials(msg)
    b = n._pick_materials()
    assert (a.stamp_ns, a.captured) == (b.stamp_ns, b.captured)


def test_manual_save_limits_and_nonpersistent_flag(cell):
    c = setup_cell(cell)
    tuning = dict(motion_confirm_px=26.,stop_speed_px_s=23.,motion_speed_px_s=47.,min_still_frames=5)
    d = c.post("below_grab","save_config",values=dict(tuning,require_motion_first=True))["below_grab"]
    assert all(d[k] == v for k,v in tuning.items())
    assert "require_motion_first" not in d and "require_motion_first" not in wc.read_doc(c.p)["below_grab"]
    before = c.p.read_bytes()
    for bad in (dict(min_still_frames=2.5),dict(motion_confirm_px=0),dict(stop_speed_px_s=48.)):
        assert http(c.n,"below_grab","save_config",values=bad)[0] == 400
        assert c.p.read_bytes() == before
    assert not c.calls
