"""HTTP dispatch, original servo fixture, disk persistence and scan binding."""
from dataclasses import asdict
import math
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from r1_mission.arm_executor import load_workcell_poses
from r1_mission import workcell_config as wc
from r1_mission.field_layout import default_layout
from r1_mission.hand_eye import HandEye, fit_ring_motion_scan
from r1_mission.station_calibration import view_pose
from r1_mission.station_runtime import preflight
from r1_mission.workcell_geometry import Z_KEYS
from test_servo_tray import rig
from test_workcell_pick import cell, http


def reload(c):
    return load_workcell_poses(c.p, calibration_path=c.c)


@pytest.mark.parametrize("name", wc.NAMES)
def test_edit_teach_and_reopen(cell, name):
    c = cell
    original = {k: path.read_bytes() for k, path in c.store.paths.items()}
    values = dict(z=103.41, x=5.5, r=32.5)
    if name == "place_view":
        values["stack_z"] = 127.75
    res = c.n.workcell_pose_command(dict(action="save", pose=name, values=values))
    for key, value in values.items():
        assert res["poses"][name][key] == value
        assert getattr(getattr(reload(c), name), key) == value
    for i, value in enumerate((101.75, 12.2, 42.1)):
        c.axes[str(i)].update(pos=value, target=value)
    c.refresh()
    c.n.workcell_pose_command(dict(action="teach", pose=name))
    p = reload(c)
    assert [getattr(getattr(p, name), k) for k in "zxr"] == [101.75, 12.2, 42.1]
    if name == "place_view":
        assert p.place_view.stack_z == 127.75
        for i, value in enumerate((115.26, 6.55, 39.4)):
            c.axes[str(i)].update(pos=value, target=value)
        c.refresh()
        c.n.workcell_pose_command(dict(action="teach", pose=name, use_stack_z=True))
        p = reload(c)
        assert view_pose(p, "stacking") == dict(z=115.26, x=6.55, r=39.4)
        assert p.place_view.z == 101.75
        c.n.workcell_pose_command(dict(action="save", pose=name, use_stack_z=True,
                                       values=dict(stack_z=None)))
        assert wc.read_doc(c.p)["place_view"]["stack_z"] is None
        assert view_pose(reload(c), "stacking")["z"] == 101.75
    assert not c.calls and all(path.read_bytes() == original[k] for k, path in c.store.paths.items())
    assert wc.read_doc(c.p)[name]["extra"] is True


@pytest.mark.parametrize("name,key", [("travel", "z"), ("turntable_view", "z"),
                                       ("place_view", "z"), ("place_view", "stack_z")])
@pytest.mark.parametrize("bad", [49.99, 130.01, True, float("nan")])
def test_reject_height_without_disk_change(cell, name, key, bad):
    before = cell.p.read_bytes()
    with pytest.raises(ValueError):
        cell.n.save_workcell_poses({name: {key: bad}})
    assert cell.p.read_bytes() == before


def test_null_and_absent_snapshot_priority(cell):
    c = cell
    wc.update_file(c.p, dict(place_view=dict(z=None), travel=dict(z=None), turntable_view=dict(z=None)))
    p = reload(c)
    assert (p.travel.z, p.turntable_view.z, p.place_view.z, p.place_view.stack_z) == (p.auto_safe_z, 82., 83., 83.)
    wc.update_file(c.p, dict(travel=dict(z=92.), turntable_view=dict(z=110.25),
                             place_view=dict(z=95., stack_z=None)))
    p = reload(c)
    assert (p.travel.z, p.turntable_view.z, p.place_view.z, view_pose(p, "stacking")["z"]) == (92., 110.25, 95., 95.)


def test_work_z_http_and_restart(cell):
    c = cell
    initial = wc.read_doc(c.p)
    zs = [23.41, 12.52, 88.65, 56.76]
    for key, z in zip(Z_KEYS, zs):
        response = c.post("work_z", "save_z", key=key, z=z)
        assert response["z"] == z
        assert reload(c).work_z[key] == z
    p, raw = reload(c), wc.read_doc(c.p)
    assert p.work_z == dict(zip(Z_KEYS, zs))
    assert p.below_grab.grab_z_mm == raw["below_grab"]["grab_z_mm"] == zs[0]
    assert raw["below_grab"]["grab_z_saved"] is True
    assert p.tray_turntable.load_pose.work_z == raw["tray_turntable"]["load_pose"]["work_z"] == zs[3]
    assert p.auto_safe_z == raw["auto_safe_z"] == p.tray_turntable.load_pose.safe_z == 113.65
    assert p.travel.z == 80. and p.turntable_view.z == 82. and p.place_view.z == 83.
    assert raw["vendor"] == initial["vendor"] and raw["tray_turntable"]["foo"] == "keep"
    for k in ("x", "r", "saved"):
        assert raw["tray_turntable"]["load_pose"][k] == initial["tray_turntable"]["load_pose"][k]
    c.axes["0"].update(pos=32.75, target=32.75)
    c.post("hand_eye", "teach_z", key=Z_KEYS[0])
    assert reload(c).below_grab.grab_z_mm == 32.75 and not c.calls


def test_no_guessed_tray_coordinates(cell):
    wc.update_file(cell.p, dict(tray_turntable=dict(load_pose=None)))
    cell.post("work_z", "save", key=Z_KEYS[3], z=44.1)
    row = wc.read_doc(cell.p)["tray_turntable"]["load_pose"]
    assert not row["saved"] and "x" not in row and "r" not in row
    assert not reload(cell).tray_turntable.load_pose.saved


@pytest.mark.parametrize("index,value", [(0, -.001), (0, True), (0, "35"), (0, None), (0, float("inf")),
                                          (1, 85.), (1, 85.01), (2, 21.), (2, 20.), (2, 129.),
                                          (3, 131.), (3, -1.), (4, 55.)])
def test_bad_manual_transaction(cell, index, value):
    cell.post("work_z", "save", key=Z_KEYS[1], z=21.)
    cell.post("work_z", "save", key=Z_KEYS[2], z=85.)
    before = cell.p.read_bytes()
    code, reply = http(cell.n, "work_z", "save", key=(*Z_KEYS, "unknown")[index], z=value)
    assert code in (400, 409) and not reply["ok"] and before == cell.p.read_bytes()


@pytest.mark.parametrize("name,k,layer,z", [("place_view","z","rings",83.01),
                                            ("place_view","stack_z","stacking",83.01),
                                            ("turntable_view","z","turntable",81.99)])
def test_one_tick_requires_recalibration(cell, name, k, layer, z):
    c = cell
    wc.update_file(c.p, dict(hand_eye=asdict(HandEye(960.,1040.,180.,2.5,-math.pi,1,83.))))
    reply = c.n.save_workcell_poses({name: {k: z}})
    assert "重标" in reply["warnings"][layer]
    if layer == "rings":
        assert "手眼" in reply["warnings"]["hand_eye"]
    info = c.post("readiness")
    assert not info["ready"] and not info["lamps"][layer] and "观测 Z 已变更" in info["message"]
    node = NS(enable_visual_align=True, publish_map_to_odom=True, _station_store=c.store,
              _ops_corrector=NS(cfg=NS(enabled=True, correct_yaw=True)), mission=NS(checkpoints=[]))
    with pytest.raises(ValueError, match="重标"):
        preflight(node, reload(c))


def scan_over_limit(c):
    # Depth and camera offset deliberately yield X3=94.7 with X_max=88.
    depth = 215.
    center = math.sqrt(274.7**2-depth**2)-150.
    def sample(x=0., r=90., z=83.):
        a = math.radians(r-90.)
        ppm = 937.5/(375.+z-83.)
        return dict(x=x, r=r, z=z, centres=[
            [960.+ppm*(math.cos(a)*(q+center)-depth*math.sin(a)-center),
             540.+ppm*(-math.sin(a)*(q+center)-depth*math.cos(a)+depth+x)]
            for q in (-150.,0.,150.)])
    scan = fit_ring_motion_scan(sample(),sample(z=55.),sample(r=80.),sample(r=100.),sample(x=25.))
    wc.update_file(c.c, {"arm_limits":{"1":{"max_limit":88.}}})
    wc.update_file(c.p, dict(place_view=dict(x=0.,r=90.), hand_eye_scan=scan,
                             ground_layer1_z=12., ground_layer2_z=72., turntable_grab_z=30.))
    for layer in ("rings","stacking"):
        wc.update_file(c.store.paths[layer], dict(calibrated_view_pose=scan["view_pose"],
            correction_calibration=dict(chassis_image_to_motion=[[-1,0,0],[0,-1,0],[0,0,-1]])))
    c.axes["1"]["pos"] = math.hypot(center, depth)-180.
    c.axes["2"]["pos"] = 90.+math.degrees(math.atan2(center, depth))
    c.n.layout = default_layout()


def test_save_preview_ready_and_no_blind_trial(cell):
    c = cell
    scan_over_limit(c)
    reply = c.post("hand_eye", "bind_ring", ring_id=2)
    p = reload(c)
    assert p.hand_eye == reply["hand_eye"]
    model = HandEye(**p.hand_eye)
    assert model.inverse(*p.hand_eye_scan["ring_centers_px"][2])[0] == pytest.approx(94.7)
    plans = reply["rings"]
    assert plans["1"]["reach"] == plans["2"]["reach"] == "direct"
    assert plans["3"]["step_mm"] < 0 and plans["3"]["x"] == pytest.approx(74.)
    info = c.post("readiness")
    assert info["ready"] and all(info["lamps"].values()), info["errors"]
    assert info["solutions"]["1"] == plans
    assert info["solutions"]["2"]["3"]["reach"] == "assist"
    for action in ("test_pick", "test_place"):
        for stacked in (False, True):
            c.refresh()
            code, error = http(c.n, "ring_slot", action, stacked=stacked, ring_id=3, tray_idx=0)
            assert code in (400, 409) and "补行程" in error["error"]
    assert not c.calls


def test_save_rejected_when_map_blocks_assist(cell):
    c = cell
    scan_over_limit(c)
    c.n.layout["obstacles"] = [dict(id="barrier", x_mm=310., y_mm=1365., diameter_mm=20.)]
    before = c.p.read_bytes()
    c.refresh()
    code, error = http(c.n, "hand_eye", "bind_ring", ring_id=2)
    assert code in (400, 409) and "净空" in error["error"]
    assert c.p.read_bytes() == before and not c.calls


def test_editor_contract():
    root = Path(__file__).resolve().parents[1]/"r1_ui/static"
    html, js = [(root/f).read_text("utf8") for f in ("index.html", "app.js")]
    assert html.count('data-act="save_z"') == html.count('data-act="teach_z"') == 4
    assert html.count('data-adjust="-0.5"') == html.count('data-adjust="0.5"') == 4
    dock = js.split("function bindDockPanels()")[1].split("function updateDockPanels")[0]
    assert "readonly" not in dock and "示教码垛 Z/X/R" in dock
    assert "原地可达" in js and "自动直行" in js and "补行程" in js


def test_stack_only_keeps_legacy_ground_fallback(cell):
    c = cell
    wc.update_file(c.p, dict(place_view=dict(z=None)))
    reply = c.n.workcell_pose_command(dict(action="save", pose="place_view",
                                          use_stack_z=True, values=dict(stack_z=105.01)))
    assert reply["poses"]["place_view"]["z"] == 83.
    assert wc.read_doc(c.p)["place_view"]["z"] is None
    assert view_pose(reload(c), "stacking")["z"] == 105.01
    c.axes["0"].update(pos=115.22, target=115.22)
    c.refresh()
    c.n.workcell_pose_command(dict(action="teach", pose="place_view", use_stack_z=True))
    assert view_pose(reload(c), "stacking")["z"] == 115.22
    assert wc.read_doc(c.p)["place_view"]["z"] is None


def test_missing_axis_is_not_a_saved_dock(cell):
    wc.update_file(cell.p, dict(place_view=None))
    with pytest.raises(ValueError, match="place_view"):
        load_workcell_poses(cell.p, calibration_path=cell.c, require_saved=True, selected="place_view")


def test_no_same_tick_stacking_or_missing_work_height(cell):
    c = cell
    c.post("work_z", "save", key=Z_KEYS[1], z=22.)
    before = c.p.read_bytes()
    status, _ = http(c.n, "work_z", "save", key=Z_KEYS[2], z=22.001)
    assert status in (400,409) and c.p.read_bytes() == before
    wc.update_file(c.p, {Z_KEYS[2]:None})
    assert Z_KEYS[2] not in reload(c).work_z
    assert not c.post("readiness")["lamps"]["four_z"]


def test_reject_unsafe_explicit_view_on_resolve(cell):
    from r1_mission.workcell_geometry import resolved_doc
    doc = wc.read_doc(cell.p)
    doc["travel"]["z"] = 49.99
    with pytest.raises(ValueError, match="旋转"):
        resolved_doc(cell.p, doc, wc.calibration(cell.c))
    assert wc.read_doc(cell.p)["travel"]["z"] == 80.


def test_scan_reachable_does_not_mask_unreachable_station(cell):
    c = cell
    scan_over_limit(c)
    # The current station reference differs from the P0 scan. Its loaded
    # profile is valid but the required lateral reach is impossible.
    pts = c.store.read("rings")["reference"]["ring_centers_px"]
    wc.update_file(c.store.paths["rings"], dict(reference=dict(
        ring_centers_px=[[u, v-200] for u, v in pts])))
    before = c.p.read_bytes()
    c.refresh()
    status, reply = http(c.n, "hand_eye", "bind_ring", ring_id=2)
    assert status in (400,409) and "地面基准" in reply["error"]
    assert c.p.read_bytes() == before and not c.calls


@pytest.mark.parametrize("name,key,bad", [("travel","z",49.99), ("turntable_view","z",140.),
                                           ("place_view","stack_z",44.)])
def test_repair_legacy_height_without_silent_override(cell, name, key, bad):
    c = cell
    wc.update_file(c.p, {name:{key:bad}})
    before = c.p.read_bytes()
    doc = c.n.get_workcell_poses()
    assert doc["poses"][name][key] == bad and "请修正" in doc["warnings"][name]
    c.refresh()
    with pytest.raises(ValueError):
        c.n.workcell_pose_command(dict(action="go", pose=name, use_stack_z=key=="stack_z"))
    assert not c.calls and c.p.read_bytes() == before
    saved = c.n.save_workcell_poses({name:{key:99.}})
    assert name not in saved["warnings"]
    assert getattr(getattr(reload(c), name), key) == 99.


@pytest.mark.parametrize("busy", ["mission", "command"])
def test_edits_cannot_race_an_active_operation(cell, busy):
    c = cell
    before = c.p.read_bytes()
    if busy == "command":
        c.n._mission_command_lock.acquire()
    else:
        c.n.mission_goal_handle = object()
    try:
        with pytest.raises(RuntimeError):
            c.n.save_workcell_poses({"place_view": {"z":85.}})
        status, reply = http(c.n, "work_z", "save_z", key=Z_KEYS[0], z=39.)
        assert status == 409 and not reply["ok"]
        assert not c.calls and c.p.read_bytes() == before
    finally:
        if busy == "command":
            c.n._mission_command_lock.release()
        else:
            c.n.mission_goal_handle = None


@pytest.mark.parametrize("winerror,failures,tries", [(5,2,3), (32,99,4), (None,99,1)])
def test_atomic_height_write_under_file_contention(tmp_path, monkeypatch, winerror, failures, tries):
    path = tmp_path/"workcell_poses.json"
    wc.update_file(path, {"vendor": True, "tray_work_z": 51.})
    original, replace = path.read_bytes(), wc.os.replace
    calls = []
    def busy(src, dst):
        assert Path(dst) == path and path.read_bytes() == original
        calls.append(src)
        if len(calls) <= failures:
            error = PermissionError("file busy")
            if winerror is not None:
                error.winerror = winerror
            raise error
        return replace(src, dst)
    with monkeypatch.context() as patch:
        patch.setattr(wc.os, "replace", busy)
        if failures >= tries:
            with pytest.raises(PermissionError):
                wc.update_file(path, {"tray_work_z": 57.25})
            assert path.read_bytes() == original
        else:
            wc.update_file(path, {"tray_work_z": 57.25})
            assert wc.read_doc(path) == {"vendor": True, "tray_work_z": 57.25}
    assert len(calls) == tries and len(set(calls)) == 1 and not Path(calls[0]).exists()
