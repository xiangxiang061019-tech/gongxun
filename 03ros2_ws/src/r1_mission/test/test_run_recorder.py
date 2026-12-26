import csv
import pytest
import json
import math
from pathlib import Path
import time

from r1_mission.drive_plan import Pose
from r1_mission.run_recorder import (
    RunRecorder,
    downsample_poses,
    load_config_snapshot,
    signed_cross_track_error,
)


def _sample_metrics(*, xy_err_mm=1.2, yaw_err_deg=0.2, clr_mm=24.5, duration_s=4.5, max_cte_mm=14.2):
    return {
        "duration_s": duration_s,
        "phase_s": {"departure": 0.6, "pivot": 1.4, "mppi": 1.8, "dock": 0.7},
        "final_pose": {"x": 2.25, "y": 0.15, "yaw_deg": 90.0},
        "xy_err_mm": xy_err_mm,
        "yaw_err_deg": yaw_err_deg,
        "min_clearance_mm": clr_mm,
        "min_clearance_pose": {"x": 1.8, "y": 0.4, "yaw_deg": 45.0},
        "max_abs_cte_mm": max_cte_mm,
        "max_cte_left_mm": max_cte_mm,
        "max_cte_right_mm": 6.4,
        "mppi_timing": {
            "frames": 36,
            "avg_dt_ms": 50.2,
            "max_dt_ms": 62.5,
            "over_80ms_count": 0,
            "stale_count": 0,
        },
        "max_vx_m_s": 0.52,
        "max_abs_vy_m_s": 0.08,
        "max_abs_wz_rad_s": 1.38,
        "actual_travel_m": 1.62,
        "attempts": 1,
        "track_count": 1,
        "planned_poses": [{"x": 1.2, "y": 0.35, "yaw_deg": 0.0}, {"x": 2.05, "y": 0.35, "yaw_deg": 0.0}],
    }


def test_default_directory_writes_json_latest_and_csv(tmp_path):
    rec = RunRecorder(log_dir=str(tmp_path), sample_interval_s=0.0)
    rec.start_run(
        start_zone=1,
        controller_mode="mppi",
        total_checkpoints=2,
        config_snapshot={"nav2": {"FollowPath": {"vx_max": 0.55}}},
        start_diag={"message": "ready", "safety_flags": "0x00"},
    )
    rec.set_planned_route_length(13.0)
    rec.set_task_code("123+321")
    rec.record_diag_event({"message": "warning", "safety_flags": "0x01"})
    rec.record_sample(
        stage="QR_SCAN",
        phase="mppi",
        pose=Pose(1.0, 0.35, 0.0),
        velocity=(0.45, 0.01, 0.02),
        command=(0.48, 0.0, 0.0),
        clearance_m=0.042,
        nav_command=(0.49, 0.01, 0.0),
        smoothed_command=(0.47, 0.01, 0.0),
        cte_m=-0.012,
        heading_err_rad=math.radians(1.5),
    )
    rec.record_leg(
        index=0,
        stage="QR_SCAN",
        name="扫描任务码",
        target_pose=Pose(1.2, 0.3, 0.0),
        metrics=_sample_metrics(xy_err_mm=5.2, yaw_err_deg=0.8, clr_mm=31.0, duration_s=5.0, max_cte_mm=18.5),
        ok=True,
        dwell_s=1.0,
    )
    rec.record_leg(
        index=1,
        stage="RETURN_TO_START",
        name="返回启停区",
        target_pose=Pose(2.25, 0.15, math.radians(90.0)),
        metrics=_sample_metrics(xy_err_mm=0.55, yaw_err_deg=0.13, clr_mm=5.1, duration_s=6.0, max_cte_mm=9.0),
        ok=True,
        dwell_s=1.0,
    )
    saved = rec.finish_run(
        status="COMPLETED",
        longest_lateral_mm=65.2,
        total_replans=0,
        end_diag={"message": "ready", "safety_flags": "0x00"},
    )
    assert saved is not None

    report_path = Path(saved["report_path"])
    assert report_path.is_file()
    latest = tmp_path / "latest_run.json"
    assert latest.is_file()
    data = json.loads(latest.read_text(encoding="utf-8"))
    assert data["summary"]["status"] == "COMPLETED"
    assert data["summary"]["task_code"] == "123+321"
    assert data["summary"]["completed_checkpoints"] == 2
    assert data["summary"]["min_clearance_mm"] == 5.1
    assert data["summary"]["min_clearance_stage"] == "RETURN_TO_START"
    assert data["summary"]["max_abs_cte_mm"] == 18.5
    assert data["summary"]["mppi_max_dt_ms"] == 62.5
    assert data["summary"]["return_to_start"]["xy_err_mm"] == 0.55
    assert data["config_snapshot"]["nav2"]["FollowPath"]["vx_max"] == 0.55
    assert len(data["diagnostics"]["events"]) == 1
    assert data["trajectory"][0]["nav_vx"] == 0.49
    assert data["trajectory"][0]["smooth_vx"] == 0.47
    assert data["trajectory"][0]["cte_mm"] == -12.0
    assert data["trajectory"][0]["heading_err_deg"] == 1.5
    assert len(data["legs"]) == 2
    assert len(data["legs"][0]["planned_poses"]) == 2

    rec.start_run(start_zone=2, controller_mode="mppi", total_checkpoints=1, planned_route_length_m=12.8)
    rec.record_leg(
        index=0,
        stage="QR_SCAN",
        name="扫描任务码",
        target_pose=Pose(1.2, 0.3, 0.0),
        metrics=_sample_metrics(clr_mm=19.5),
        ok=False,
        error="timeout",
        dwell_s=0.0,
    )
    rec.finish_run(status="ERROR", error_message="timeout", total_replans=1)

    rows = list(csv.DictReader((tmp_path / "runs_summary.csv").open("r", encoding="utf-8")))
    assert len(rows) == 2
    assert rows[0]["status"] == "COMPLETED"
    assert rows[0]["max_abs_cte_mm"] == "18.5"
    assert rows[0]["mppi_max_dt_ms"] == "62.5"
    assert rows[0]["return_xy_err_mm"] == "0.55"
    assert rows[1]["status"] == "ERROR"
    assert rows[1]["error_message"] == "timeout"


def test_explicit_file_modes_jsonl_csv_and_json(tmp_path):
    jsonl_file = tmp_path / "logs" / "all_runs.jsonl"
    rec = RunRecorder(log_file=str(jsonl_file), record_trajectory=False)
    for zone in (1, 2):
        rec.start_run(start_zone=zone, controller_mode="mppi", total_checkpoints=1)
        rec.record_sample(
            stage="QR_SCAN",
            phase="mppi",
            pose=Pose(1.0, 0.35, 0.0),
            velocity=(0.2, 0.0, 0.0),
            command=(0.2, 0.0, 0.0),
            clearance_m=0.03,
        )
        rec.record_leg(
            index=0,
            stage="QR_SCAN",
            name="扫描任务码",
            target_pose=Pose(1.2, 0.3, 0.0),
            metrics=_sample_metrics(),
            ok=True,
        )
        rec.finish_run(status="COMPLETED")
    lines = jsonl_file.read_text(encoding="utf-8").strip().splitlines()
    assert len(lines) == 2
    assert json.loads(lines[1])["summary"]["start_zone"] == 2
    assert json.loads(lines[1])["trajectory"] == []

    csv_file = tmp_path / "custom.csv"
    rec_csv = RunRecorder(log_file=str(csv_file))
    rec_csv.start_run(start_zone=1, controller_mode="mppi", total_checkpoints=1)
    rec_csv.finish_run(status="CANCELED", error_message="mission canceled")
    rows = list(csv.DictReader(csv_file.open("r", encoding="utf-8")))
    assert len(rows) == 1
    assert rows[0]["status"] == "CANCELED"

    json_file = tmp_path / "single.json"
    rec_json = RunRecorder(log_file=str(json_file))
    rec_json.start_run(start_zone=1, controller_mode="mppi", total_checkpoints=1)
    saved = rec_json.finish_run(status="COMPLETED")
    assert saved["report_path"] == str(json_file)
    assert json_file.is_file()
    assert (tmp_path / "runs_summary.csv").is_file()


def test_trajectory_sampling_throttle(tmp_path):
    rec = RunRecorder(log_dir=str(tmp_path), sample_interval_s=0.10)
    rec.start_run(start_zone=1, controller_mode="mppi", total_checkpoints=1)
    for _ in range(5):
        rec.record_sample(
            stage="QR_SCAN",
            phase="mppi",
            pose=Pose(1.0, 0.35, 0.0),
            velocity=(0.2, 0.0, 0.0),
            command=(0.2, 0.0, 0.0),
            clearance_m=math.inf,
        )
    time.sleep(0.11)
    rec.record_sample(
        stage="QR_SCAN",
        phase="dock",
        pose=Pose(1.1, 0.35, 0.0),
        velocity=(0.1, 0.0, 0.0),
        command=(0.1, 0.0, 0.0),
        clearance_m=0.025,
    )
    saved = rec.finish_run(status="COMPLETED")
    data = json.loads((tmp_path / "latest_run.json").read_text(encoding="utf-8"))
    assert saved is not None
    assert len(data["trajectory"]) == 2
    assert data["trajectory"][0]["clearance_mm"] is None
    assert data["trajectory"][1]["clearance_mm"] == 25.0


def test_cte_and_downsample_helpers():
    ref = [Pose(0.0, 0.0, 0.0), Pose(0.03, 0.0, 0.0), Pose(0.50, 0.0, 0.0)]
    cte_left, yaw_err = signed_cross_track_error(Pose(0.20, 0.015, math.radians(3.0)), ref)
    assert math.isclose(cte_left, 0.015, abs_tol=1e-6)
    assert math.isclose(math.degrees(yaw_err), 3.0, abs_tol=1e-5)

    cte_right, _ = signed_cross_track_error(Pose(0.20, -0.022, 0.0), ref)
    assert math.isclose(cte_right, -0.022, abs_tol=1e-6)

    kept = downsample_poses(ref, min_step_m=0.05)
    assert len(kept) == 2
    assert kept[0]["x"] == 0.0 and kept[-1]["x"] == 0.5

    snap = load_config_snapshot(mission_file="", nav2_file="", base_file="")
    assert snap == {}


def test_error_run_keeps_ros_scalar_frames(tmp_path):
    import pytest
    np = pytest.importorskip('numpy')
    rec = RunRecorder(log_dir=str(tmp_path))
    rec.start_run(start_zone=1, controller_mode='ops', total_checkpoints=1)
    metrics = _sample_metrics()
    metrics['braking_frames'] = [dict(board_velocity=[np.float32(.125), np.float32(-.0625), np.float32(1)],
                                      tick_ms=np.uint32(456), predicted_mm=[np.float32(19.7)])]
    rec.record_leg(index=0, stage='RAW_PICK_1', name='arc', target_pose=Pose(0., 0., 0.),
                   metrics=metrics, ok=False)
    rec.finish_run(status='ERROR', error_message='insufficient clearance')
    data = json.loads((tmp_path / 'latest_run.json').read_text(encoding='utf-8'))
    frame = data['legs'][0]['braking_frames'][0]
    assert frame['board_velocity'] == [.125, -.0625, 1.]
    assert frame['tick_ms'] == 456
    assert frame['predicted_mm'] == pytest.approx([19.7])


def test_ops_phase_and_full_runtime_snapshot_survive_recording(tmp_path):
    rec = RunRecorder(log_dir=str(tmp_path))
    config = {"mission_node": {"corridor_controller": "ops"},
              "r1_base": {"command_yaw_sign": 0.78, "ops_yaw_offset_deg": 90.0}}
    rec.start_run(start_zone=1, controller_mode="ops", total_checkpoints=1)
    rec.set_config_snapshot(config)
    metrics = _sample_metrics()
    metrics["phase_s"] = {"pivot": 0.25, "ops": 1.23456, "dock": 0.5}
    rec.record_leg(index=0, stage="RETURN_TO_START", name="return",
                   target_pose=Pose(0.0, 0.0, 0.0), metrics=metrics, ok=True)
    rec.finish_run(status="COMPLETED")
    data = json.loads((tmp_path / "latest_run.json").read_text(encoding="utf-8"))
    assert data["summary"]["controller_mode"] == "ops"
    assert data["config_snapshot"] == config
    assert data["legs"][0]["phase_s"]["ops"] == 1.235
    assert data["legs"][0]["phase_s"]["mppi"] == 0.0


def test_config_snapshot_records_command_yaw_and_ops_axes(tmp_path):
    base_file = tmp_path / "base.yaml"
    values = {"command_y_sign": -1.45, "command_yaw_sign": 0.78,
              "ops_x_sign": -1.0, "ops_y_sign": -1.0,
              "ops_yaw_sign": 1.0, "ops_yaw_offset_deg": 90.0,
              "odom_x_offset_m": 0.01, "odom_y_offset_m": 0.02}
    base_file.write_text(json.dumps({"r1_base": {"ros__parameters": values}}),
                         encoding="utf-8")
    snapshot = load_config_snapshot(base_file=str(base_file))
    assert snapshot["r1_base"] == values


def test_config_snapshot_keeps_smoother_timing_and_feedback_fallback(tmp_path):
    nav2_file = tmp_path / "nav2.yaml"
    values = {
        "max_velocity": [0.52, 0.10, 1.15], "min_velocity": [-0.30, -0.10, -1.15],
        "max_accel": [0.50, 0.25, 1.75], "max_decel": [-0.65, -0.25, -2.0],
        "smoothing_frequency": 20.0, "deadband_velocity": [0.005, 0.005, 0.01],
        "feedback": "OPEN_LOOP", "velocity_timeout": 0.25,
    }
    nav2_file.write_text(json.dumps({"velocity_smoother": {"ros__parameters": values}}), encoding="utf-8")
    snapshot = load_config_snapshot(nav2_file=str(nav2_file))
    assert snapshot["nav2"]["velocity_smoother"] == values


@pytest.mark.parametrize("wall, expected", [(59.5, True), (60.0001, False)])
def test_full_map_includes_dwell_setup_and_recorded_poll_gap(tmp_path, monkeypatch, wall, expected):
    now = [100.0]
    monkeypatch.setattr("r1_mission.run_recorder.time.monotonic", lambda: now[0])
    rec = RunRecorder(log_dir=str(tmp_path))
    rec.start_run(start_zone=2, controller_mode="ops", total_checkpoints=8)
    for i in range(8):
        rec.record_leg(index=i, stage="RETURN_TO_START" if i == 7 else "checkpoint",
                       name=str(i), target_pose=Pose(0., 0., 0.),
                       metrics=dict(_sample_metrics(duration_s=6.), executor="f429", max_poll_gap_ms=22.1),
                       ok=True, dwell_s=1.)
    now[0] += wall
    rec.finish_run(status="COMPLETED")
    data = json.loads((tmp_path / "latest_run.json").read_text(encoding="utf-8"))
    assert data["summary"]["eight_stop_wall_60s_met"] is expected
    assert data["legs"][-1]["max_poll_gap_ms"] == 22.1
    assert data["legs"][-1]["executor"] == "f429"


def test_route_time_target_excludes_workcell_wait_and_counts_setup(tmp_path, monkeypatch):
    now = [100.0]
    monkeypatch.setattr("r1_mission.run_recorder.time.monotonic", lambda: now[0])
    rec = RunRecorder(log_dir=str(tmp_path))
    for status, drive_s, setup_s, ok, expected in (
        ("COMPLETED", 55.0, 4.0, True, True),
        ("COMPLETED", 55.0, 6.0, True, False),
        ("ERROR", 15.0, 5.0, False, False),
        ("COMPLETED", 15.0, 5.0, False, False),
    ):
        rec.start_run(start_zone=1, controller_mode="ops", total_checkpoints=1)
        rec.record_navigation_setup_duration(setup_s)
        for invalid in (-1.0, math.inf, math.nan):
            rec.record_navigation_setup_duration(invalid)
        rec.record_leg(index=0, stage="RETURN_TO_START", name="return",
                       target_pose=Pose(0.0, 0.0, 0.0),
                       metrics=_sample_metrics(duration_s=drive_s), ok=ok,
                       dwell_s=10.0)
        now[0] += drive_s + setup_s + 100.0
        rec.finish_run(status=status)
        summary = json.loads((tmp_path / "latest_run.json").read_text(encoding="utf-8"))["summary"]
        assert summary["route_time_target_s"] == 60.0
        assert summary["route_time_target_basis"] == "navigation_duration_s"
        assert summary["navigation_duration_s"] == drive_s + setup_s
        assert summary["navigation_setup_duration_s"] == setup_s
        assert summary["driving_duration_s"] == drive_s
        assert summary["total_duration_s"] > 100.0
        assert summary["route_time_target_met"] is expected
        rec.record_navigation_setup_duration(1000.0)
        assert rec._navigation_setup_duration_s == setup_s
