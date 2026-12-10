from pathlib import Path
import json
import runpy

import yaml


def test_navigation_config_uses_required_plugins():
    root = Path(__file__).resolve().parents[1]
    params = yaml.safe_load(
        (root / "config" / "nav2.yaml").read_text(encoding="utf-8")
    )
    assert (
        params["planner_server"]["ros__parameters"]["GridBased"]["plugin"]
        == "nav2_smac_planner/SmacPlannerLattice"
    )
    assert (
        params["controller_server"]["ros__parameters"]["FollowPath"][
            "motion_model"
        ]
        == "Omni"
    )
    assert (
        params["smoother_server"]["ros__parameters"][
            "ConstrainedSmoother"
        ]["plugin"]
        == "nav2_constrained_smoother/ConstrainedSmoother"
    )
    for key in ("local_costmap", "global_costmap"):
        costmap = params[key][key]["ros__parameters"]
        assert costmap["plugins"][0] == "static_layer"
        obstacle = costmap["obstacle_layer"]
        assert obstacle["observation_sources"] == "startup_obstacles"
        assert "scan" not in obstacle
    metadata = json.loads((root / "config" / "omni_5mm.json").read_text())["lattice_metadata"]
    global_map = params["global_costmap"]["global_costmap"]["ros__parameters"]
    nominal = yaml.safe_load((root / "maps" / "competition_nominal.yaml").read_text())
    assert metadata["motion_model"] == "omni"
    assert metadata["grid_resolution"] == global_map["resolution"] == nominal["resolution"]


def test_nominal_map_assets_exist():
    root = Path(__file__).resolve().parents[1]
    assert (root / "maps" / "competition_nominal.pgm").is_file()
    yaml.safe_load(
        (root / "maps" / "competition_nominal.yaml").read_text(
            encoding="utf-8"
        )
    )
    bt = root / "behavior_trees" / "plan_once.xml"
    text = bt.read_text(encoding="utf-8")
    assert "ComputePathToPose" in text
    assert "FollowPath" in text
    assert "ClearEntireCostmap" not in text


def test_turntable_is_occupied_across_the_allowed_placement_range():
    maps = Path(__file__).resolve().parents[1] / "maps"
    field = json.loads((maps / "competition_field.json").read_text())
    regenerate = runpy.run_path(str(maps / "generate_nominal_map.py"))
    raster = (maps / "competition_nominal.pgm").read_bytes()
    assert regenerate["rasterize"](field) == raster
    _, dimensions, _, pixels = raster.split(b"\n", 3)
    width, height = (int(value) for value in dimensions.split())
    border, resolution = field["border_mm"], field["resolution_mm"]

    def cell(x, y):
        col = (x + border) // resolution
        row = height - 1 - (y + border) // resolution
        return pixels[row * width + col]

    for turntable_y in (1100, 1200, 1300):
        assert cell(2350, turntable_y) == 0
        assert cell(2100, turntable_y) == 254
    assert cell(2350, 900) == 254
    assert cell(1200, 2270) == 0
    assert cell(2250, 150) == cell(150, 150) == 254
