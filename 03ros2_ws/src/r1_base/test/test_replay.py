import json
from pathlib import Path

from r1_base.odom_replay_node import load_ops_samples


def test_load_json_array_replay(tmp_path: Path):
    filename = tmp_path / "ops.json"
    filename.write_text(
        json.dumps([{"t": 0.0}, {"t": 0.1}]),
        encoding="utf-8",
    )
    assert len(load_ops_samples(str(filename))) == 2


def test_load_json_lines_replay(tmp_path: Path):
    filename = tmp_path / "ops.jsonl"
    filename.write_text(
        '{"t":0.0}\n{"t":0.1}\n',
        encoding="utf-8",
    )
    assert len(load_ops_samples(str(filename))) == 2
