"""Tests for Layer 86 persistent station_align_only and plain map-* travel pose."""
import json
from types import SimpleNamespace as NS

import pytest

from r1_mission import mission_node as mn, workcell_config as wc
from test_align_only import STAGES, tour  # noqa: F401


def test_align_only_option_persists_roundtrip_and_handles_corrupt(tmp_path, monkeypatch):
    monkeypatch.setenv("R1_CONFIG_HOME", str(tmp_path))
    p = mn._mission_options_path()
    assert p == tmp_path / "r1_mission" / "mission_options.json"
    assert mn._load_saved_align_only() is False

    mn._save_align_only(True)
    assert json.loads(p.read_text(encoding="utf-8")) == {"station_align_only": True}
    assert mn._load_saved_align_only() is True

    mn._save_align_only(False)
    assert mn._load_saved_align_only() is False

    p.write_text("{corrupt", encoding="utf-8")
    assert mn._load_saved_align_only() is False


def test_on_set_parameters_persists_and_enforces_competition_guard(tmp_path, monkeypatch):
    monkeypatch.setenv("R1_CONFIG_HOME", str(tmp_path))
    node = object.__new__(mn.MissionNode)
    node.enable_station_ops = False
    logs = []
    node.get_logger = lambda: NS(error=logs.append, warn=logs.append, info=logs.append)

    res = node._on_set_parameters([NS(name="station_align_only", value=True)])
    assert res.successful and mn._load_saved_align_only() is True

    bad = node._on_set_parameters([NS(name="station_align_only", value="true")])
    assert not bad.successful and mn._load_saved_align_only() is True

    # Switching to stations-* rejects True and does not clobber saved map-* preference on False.
    node.enable_station_ops = True
    rej = node._on_set_parameters([NS(name="station_align_only", value=True)])
    assert not rej.successful and "比赛档" in rej.reason
    ok_false = node._on_set_parameters([NS(name="station_align_only", value=False)])
    assert ok_false.successful and mn._load_saved_align_only() is True

    # In map-* mode, setting False updates persisted file to False.
    node.enable_station_ops = False
    ok_off = node._on_set_parameters([NS(name="station_align_only", value=False)])
    assert ok_off.successful and mn._load_saved_align_only() is False


@pytest.mark.parametrize("saved_z,expected_z", [(137.08, 137.08), (None, 140.), ("missing", 140.)])
def test_plain_map_moves_online_homed_arm_to_travel_before_driving(tour, tmp_path, monkeypatch, saved_z, expected_z):
    from functools import partial
    t = tour
    cal = tmp_path / "arm_calibration.json"
    cal.write_text(json.dumps({"arm_limits": {"0": {"max_limit": 150.0},
                                               "1": {"max_limit": 88.0},
                                               "2": {"max_limit": 330.0, "rotate_min_z_mm": 100.0}}}))
    monkeypatch.setattr(wc, "calibration", partial(wc.calibration, path=cal))

    t.params["station_align_only"] = False
    t.n.enable_visual_align = False
    t.doc["travel"] = {"z": saved_z, "x": 0.0, "r": 0.0}
    if saved_z == "missing":
        del t.doc["travel"]["z"]
    t.doc["tray_work_z"] = 115.0
    t.doc["turntable_grab_z"] = 40.12
    t.doc["ground_layer1_z"] = 6.01
    t.doc["ground_layer2_z"] = 66.08
    t.n._poses_path.write_text(json.dumps(t.doc))
    # Arm starts parked out at place_view (Z=150, X=20, R=90)
    t.r.arm_pose = {"z": 150.0, "x": 20.0, "r": 90.0}

    result = t.n._execute_mission(t.goal)
    assert result.success, (result.message, t.messages)
    assert len(t.legs) == 8
    # Preserve the 115+25 fallback, but never override an explicitly saved Z.
    assert t.n._workcell_poses.auto_safe_z == 140.
    assert t.r.arm_pose == {"z": expected_z, "x": 0.0, "r": 0.0}
    assert any(op == 2 and axis == 2 and target == 0 for op, axis, target in t.wire)
    assert any(op == 2 and axis == 0 and target == round(100*expected_z) for op, axis, target in t.wire)
    assert not any(e["type"] == "vision" for e in t.r.trace)


def test_plain_map_skips_when_arm_offline_or_empty(tour):
    t = tour
    t.params["station_align_only"] = False
    t.n.enable_visual_align = False
    t.n._read_arm_state = lambda: {}
    result = t.n._execute_mission(t.goal)
    assert result.success, result.message
    assert len(t.legs) == 8 and not t.wire


def test_plain_map_refuses_online_unhomed_arm_before_driving(tour):
    t = tour
    t.params["station_align_only"] = False
    t.n.enable_visual_align = False
    orig = t.r.axis_feedback
    def unhomed():
        fb = orig()
        fb["0"]["homed"] = False
        return fb
    t.n._read_arm_state = unhomed
    result = t.n._execute_mission(t.goal)
    assert not result.success and "未回零" in result.message
    assert not t.legs and not t.wire
