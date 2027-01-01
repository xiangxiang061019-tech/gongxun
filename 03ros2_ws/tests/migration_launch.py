"""Replay the customer's 150 mm configuration from cold setup through START.

Only the host motor double simulates the transition through HOME. The two V6
C libraries still parse all parameter writes, produce ACKs and supply feedback.
"""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import shutil
import statistics
import struct
import sys
from unittest.mock import patch


# The original fixture begins with all axes homed. Save its measured positions
# and restore them only after the pre-home configuration has been acknowledged.
ADAPTER = b"""
static arm_axis_rt_t migration_feedback[3];
int migration_cold(void) {
    memcpy(migration_feedback, g, sizeof migration_feedback);
    return (int)arm_init();
}
void migration_home_feedback(void) {
    memcpy(g, migration_feedback, sizeof migration_feedback);
}
"""


def replay(work):
    import link_replay as link
    from r1_mission import drive
    from r1_mission.settings import Paths, Settings

    paths = Paths(work / "isolated")
    reference = link.config(40.0, gate=100)
    arm, doc = reference.arm, reference.doc
    arm["arm_limits"]["0"]["max_limit"] = 150.0
    arm["arm_limits"]["1"]["max_limit"] = 80.0
    doc["place_view"] = {"x": 79.02, "z": 150, "r": 35}
    doc["ring1"] = {"x": 79.02}
    ops = dict(ops_mount_yaw_deg=2.5, ops_scale_xy=[1.018, 1.005])
    original = {}
    for path, value in ((paths.arm, arm), (paths.poses, doc), (paths.ops, ops)):
        path.parent.mkdir(parents=True, exist_ok=True)
        original[path] = json.dumps(value, ensure_ascii=False, indent=2).encode("utf8")
        path.write_bytes(original[path])
    cfg = Settings(paths)
    assert not cfg.problems and cfg.mount == 2.5 and cfg.scale == (1.018, 1.005)
    assert cfg.place_view.x == 79.02 and cfg.place_view.z == cfg.z_max == 150.0
    assert cfg.r_safe_z == 100.0 and cfg.x_max == 80.0
    expected = struct.pack("<BBH3f12x", 6, 0, 0, 1.018, 1.005, math.radians(-2.5))
    rejected = []
    for modified in (False, True):
        with link.Plant(patched=modified) as peer:
            peer.step(505)
            assert peer.link.fresh()["z_stat"] & 16
            assert peer.link.fresh(diag=True)["z_max_cmm"] == 14470
            peer.sent.clear()
            try:
                drive.sync(peer.link, cfg)
            except RuntimeError as exc:
                assert "未回零" in str(exc) and not peer.sent_commands()
                rejected.append(str(exc))
            else:
                raise AssertionError("Homed axis changed its calibration")

    class Migrating(link.Plant):
        def ready(self, settings):
            assert self.fw.migration_cold() == 1
            self.step(505)
            assert not self.link.fresh()["z_stat"] & 16
            info = drive.sync(self.link, settings)
            assert [info[k] for k in ("z_max_cmm", "x_max_cmm", "r_safe_z_cmm")] == [
                15000, 8000, 10000
            ]
            writes = [
                frame.fields()["axis_or_param"] for frame in self.sent_commands()
                if frame.name == "ARM_CMD" and frame.fields()["cmd"] == 7
            ]
            assert writes == [1, 2, 3], writes
            self.fw.migration_home_feedback()
            super().ready(settings)
            assert self.link.fresh()["z_stat"] & 16

        def submit(self, packet):
            super().submit(packet)
            _, frame = self.sent[-1]
            if frame.name == "OPS_CTRL" and frame.payload[0] == 6:
                assert frame.payload == expected

    routes = [link.preview(link.default_layout(), k) for k in (1, 2)]
    data = []
    profiles = {}
    with patch.object(link, "Plant", Migrating):
        for patched in (False, True):
            for loss in (False, True):
                key = ("patched" if patched else "original") + ("_ack_loss" if loss else "")
                for phase in range(500):
                    result = link.example(
                        routes[phase % 2], cfg, phase, epoch=65535 if phase % 3 == 0 else 15,
                        patched=patched, lost_gate=loss,
                    )
                    data.append(dict(profile=key, **result))
                times = [r["launch_ms"] for r in data[-500:]]
                profiles[key] = dict(
                    min=min(times), median=statistics.median(times), max=max(times),
                    below120=sum(x < 120 for x in times),
                )
                print(key, profiles[key], flush=True)
    assert not paths.race.exists() and all(p.read_bytes() == v for p, v in original.items())
    assert len(data) == 2000 and len(rejected) == 2
    csv_path = work / "migration.csv"
    with csv_path.open("w", encoding="utf8", newline="") as f:
        writer = csv.DictWriter(f, list(dict.fromkeys(k for row in data for k in row)))
        writer.writeheader()
        writer.writerows(data)
    return dict(
        profiles=profiles,
        trials=len(data),
        z_x_gate_cmm=[15000, 8000, 10000],
        preserved=len(original),
        yaw_packet=expected.hex(),
        rejected_homed=rejected,
        home="simulated axis feedback, no physical movement",
        csv_sha256=hashlib.sha256(csv_path.read_bytes()).hexdigest(),
    )


def main():
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "deploy"))
    import native
    from qualify import paths, source_hash

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    work = parser.parse_args().output.resolve()
    if not __debug__ or work.exists() or work.is_relative_to(native.ROOT):
        parser.error("请开启断言并指定发布树外的新目录")
    work.mkdir(parents=True)
    paths(work)
    scratch = work / "host"
    scratch.mkdir()
    shutil.copytree(native.TEST / "fixtures", scratch / "fixtures")
    for name in ("serial_plant.c", "servo_plant.c", "ops_plant.c"):
        shutil.copyfile(native.TEST / name, scratch / name)
    with (scratch / "serial_plant.c").open("ab") as f:
        f.write(ADAPTER)
    native.compile_to(work / "lib", ("field", "vision", "rig"))
    with patch.object(native, "TEST", scratch):
        native.compile_to(work / "lib", ("serial", "gate"))
    result = dict(source_sha256=source_hash(), hardware=False, **replay(work))
    (work / "result.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf8"
    )


if __name__ == "__main__":
    main()
