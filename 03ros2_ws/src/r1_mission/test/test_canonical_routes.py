import json
from pathlib import Path


def test_canonical_routes_match_competition_sequence():
    root = Path(__file__).resolve().parents[1]
    routes = json.loads(
        (root / "config" / "canonical_routes.json").read_text(
            encoding="utf-8"
        )
    )
    assert len(routes["1"]["points"]) == 317
    assert len(routes["2"]["points"]) == 318
    assert abs(routes["1"]["distance_mm"] - 14194.53) < 0.1
    assert abs(routes["2"]["distance_mm"] - 14241.09) < 0.1

    for zone in ("1", "2"):
        checkpoints = routes[zone]["checkpoints"]
        assert len(checkpoints) == 8
        assert checkpoints[0]["name"] == "扫描任务码"
        assert (checkpoints[0]["x"], checkpoints[0]["y"]) == (1200, 350)
        assert checkpoints[-1]["name"] == f"返回启停区{zone}"
