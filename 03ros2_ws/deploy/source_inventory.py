#!/usr/bin/env python3
"""Count source without old overlays, tests, packaged binaries or duplicate files."""

from __future__ import annotations

import argparse
import hashlib
import json
from collections import Counter
from pathlib import Path

SUFFIXES = {".c", ".cpp", ".h", ".hpp", ".py", ".js", ".css", ".html", ".msg", ".srv", ".action"}
ROOT = Path(__file__).resolve().parents[1]


def inventory(packages):
    records = {}
    content = Counter()
    seen = set()
    for name, path in sorted(packages.items()):
        counts = Counter()
        for f in sorted(path.rglob("*")):
            rel = f.relative_to(path)
            if (
                f.suffix.lower() not in SUFFIXES
                or f.name.startswith("test_")
                or any(
                    p in {"test", "tests", "examples", "example", "docs"} or p.startswith(".")
                    for p in rel.parts
                )
            ):
                continue
            data = f.read_bytes().replace(b"\r\n", b"\n")
            key = hashlib.sha256(data).digest()
            if key in seen:
                continue
            seen.add(key)
            rows = data.splitlines()
            counts["physical"] += len(rows)
            counts["files"] += 1
            nonempty = [b" ".join(line.split()) for line in rows if line.strip()]
            counts["nonblank"] += len(nonempty)
            content.update(nonempty)
        if counts:
            records[name] = dict(counts)
    return dict(
        by_package=records, total=dict(sum((Counter(v) for v in records.values()), Counter()))
    ), content


def workspaces(src):
    return {d.name: d for d in src.iterdir() if d.is_dir() and (d / "package.xml").is_file()}


def audit(repository, layer):
    orig = workspaces(repository)
    old = workspaces(layer)
    if "teb_local_planner" not in orig or "r1_mission" not in old or "r1_board" not in orig:
        raise ValueError("输入应为完整仓库的 03ros2_ws/src 和 Layer 93.2 的 src 目录")
    before, lines0 = inventory({**orig, **old})
    after, lines1 = inventory(workspaces(ROOT / "03ros2_ws/src"))
    delta = {k: before["total"][k] - after["total"][k] for k in before["total"]}
    return dict(
        whole_packages_from_layer=sorted(old),
        extensions=sorted(SUFFIXES),
        before=before,
        after=after,
        net_reduction=delta,
        absent_nonblank_occurrences=sum((lines0 - lines1).values()),
        new_nonblank_occurrences=sum((lines1 - lines0).values()),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("repository_src", type=Path)
    parser.add_argument("layer_src", type=Path)
    args = parser.parse_args()
    print(json.dumps(audit(args.repository_src, args.layer_src), indent=2))
