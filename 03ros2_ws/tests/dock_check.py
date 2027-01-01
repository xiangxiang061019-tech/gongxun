"""Rebuild the 14 timing series with the default docking point and the same pocket in field space."""

import argparse
import csv
import json
from pathlib import Path
import statistics
import sys


def read(path):
    with path.open(newline="", encoding="utf8") as stream:
        return list(csv.DictReader(stream))


def run(work, reference):
    from match_replay import run as replay, stroke, REFERENCE_DOCK, HEIGHTS
    from r1_mission.field_layout import default_layout
    from qualify import source_hash
    from match_replay import config, SimLink
    from types import SimpleNamespace

    dock = default_layout()["docks"]["raw_x_mm"]
    cfg = config(40.0, dock=dock)
    xmax = SimLink(SimpleNamespace(cfg=cfg)).diag["x_max_cmm"] / 100
    assert (REFERENCE_DOCK, dock, stroke(REFERENCE_DOCK), stroke(dock)) == (2135, 2080, 20, 75)
    assert 0 < stroke(dock) <= xmax
    source = json.loads((reference / "result.json").read_bytes())
    assert set(source) == {
        "gate75",
        "ring_orders",
        "gate85",
        "gate100",
        "patched75",
        "patched85",
        "patched100",
    }
    result = dict(
        source_sha256=source_hash(),
        hardware=False,
        dock_mm=dock,
        reference_mm=REFERENCE_DOCK,
        pocket_mm=2370,
        axis_offset_mm=35,
        jaw_mm=180,
        extension_mm=stroke(dock),
        reference_extension_mm=stroke(REFERENCE_DOCK),
        x_max_mm=xmax,
        profiles={},
    )
    for name, ref in source.items():
        out = work / name
        out.mkdir()
        gate = ref["40.0"]["worst"]["gate"]
        start = ref["40.0"]["start_s"]
        totals = replay(out, phase_matrix=name != "ring_orders", gate=gate, launch=start, dock=dock)
        profile = {}
        for z in HEIGHTS:
            file = f"match-{z:g}.csv"
            prev, now = read(reference / name / file), read(out / file)
            assert len(prev) == len(now) == 1296
            assert all(
                row[k] == peer[k]
                for row, peer in zip(now, prev)
                for k in (
                    "seed",
                    "code",
                    "z",
                    "zone",
                    "picks",
                    "raw_windows",
                    "transfers",
                    "jaws",
                    "phase_s",
                    "start_s",
                    "tray_r",
                    "gate",
                )
            )
            stats = totals[str(z)]
            assert stats["strict"] == stats["n"] == 1296
            for index, group in enumerate((prev, now)):
                times = [float(r["elapsed"]) for r in group]
                baseline = stats if index else ref[str(z)]
                assert statistics.median(times) == baseline["median"] and max(times) == baseline["peak"]
            delta = {}
            for key in ("elapsed", "drive", "axes", "grip", "wait", "overlap"):
                diff = [round(float(r[key]) - float(b[key]), 5) for r, b in zip(now, prev)]
                delta[key] = [min(diff), statistics.median(diff), max(diff)]
            profile[str(z)] = dict(stats=stats, delta_s=delta)
        result["profiles"][name] = profile
        print(
            name,
            [(round(v["stats"]["median"], 4), v["stats"]["peak"]) for v in profile.values()],
            flush=True,
        )
    return result


def main():
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deploy"))
    from native import ROOT, compile_to
    from qualify import paths

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--reference", type=Path, default=ROOT / "validation/matches")
    args = parser.parse_args()
    work = args.output.resolve()
    if not __debug__ or work.exists() or work.is_relative_to(ROOT):
        parser.error("开启断言并指定发布树外的新目录")
    work.mkdir(parents=True)
    paths(work)
    compile_to(work / "lib", ("field", "rig", "vision"))
    result = run(work, args.reference)
    (work / "result.json").write_text(
        json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf8"
    )


if __name__ == "__main__":
    main()
