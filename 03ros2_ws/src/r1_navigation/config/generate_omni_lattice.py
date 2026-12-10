"""Generate the 5 mm Smac State Lattice actions for the competition map."""

import argparse
import json
import math
from pathlib import Path


RESOLUTION = 0.005
HEADINGS = tuple(i * math.tau / 8 for i in range(8))


def lattice():
    primitives = []

    def add(start, end, poses, left_turn=False):
        length = round(math.hypot(*poses[-1][:2]), 6)
        primitives.append({
            "trajectory_id": len(primitives),
            "start_angle_index": start,
            "end_angle_index": end,
            "left_turn": left_turn,
            "trajectory_radius": 0.0,
            "trajectory_length": length,
            "arc_length": 0.0,
            "straight_length": length,
            "poses": poses,
        })

    for index, heading in enumerate(HEADINGS):
        if index % 2 == 0:
            dx, dy = round(math.cos(heading)), round(math.sin(heading))
            add(index, index, [[dx * RESOLUTION, dy * RESOLUTION, heading]])
            # Reserve strafing for the local controller and station alignment.
        for sign in (-1, 1):
            end = (index + sign) % len(HEADINGS)
            poses = [[0.0, 0.0, (heading + sign * step * math.pi / 36) % math.tau]
                     for step in range(9)]
            poses.append([0.0, 0.0, HEADINGS[end]])
            add(index, end, poses, left_turn=sign > 0)
    return {
        "version": 1.0,
        "lattice_metadata": {
            "motion_model": "omni",
            "turning_radius": 0.05,
            "grid_resolution": RESOLUTION,
            "stopping_threshold": 1,
            "num_of_headings": len(HEADINGS),
            "heading_angles": HEADINGS,
            "number_of_trajectories": len(primitives),
        },
        "primitives": primitives,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    target = Path(__file__).with_name("omni_5mm.json")
    data = json.dumps(lattice(), indent=2) + "\n"
    if args.check:
        return 0 if target.read_text(encoding="utf-8") == data else 1
    target.write_text(data, encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
