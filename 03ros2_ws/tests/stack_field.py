"""Stack from the V3 storage dock, with consecutive measured NUDGE actions.

This is an additional test series. Each work visit starts at the observed
docking error envelope. Distinct orders can cross the anchor several times.
Only the image generator, physical simulator and error scorer know the truth.
"""

from __future__ import annotations

import ctypes as C
import math
from types import SimpleNamespace

import cv2
import numpy as np

from r1_base.link import bits
from r1_base.protocol import Frame
from r1_mission.drive import Drive, MAX_NUDGE_MM
from r1_mission.field_layout import default_layout
from r1_mission.field_sdf import FieldSDF
from r1_mission.geometry import Pose, displacement
from r1_mission.stations import Station
from r1_mission.transform import Transform
from drive_replay import rig
import stack_replay
from vision_checks import save_csv


class Storage(Drive):
    """Run the production target solver and micro-move serializer on simulated feedback."""

    def __init__(self):
        super().__init__(None, None)
        self.fw = rig()
        d, i, p = C.c_double, C.c_int, C.c_void_p
        self.fw.cell_begin.argtypes = [p, i, d, d, d, d, i, d, d]
        self.fw.cell_step.argtypes = [C.c_char_p, i, p]
        layout = default_layout()
        self.field = FieldSDF(layout)
        self.nominal = Pose(1.2, layout["docks"]["storage_y_mm"] * 0.001, math.pi)
        self.history = []
        self.targets = {}
        self.folded = False
        self.arm = SimpleNamespace(
            check=lambda: dict(
                self.check(), x_stat=18, r_stat=18, z_stat=18, x_fault=0, r_fault=0, z_fault=0
            ),
            loaded=False,
            fold=self.fold,
            link=SimpleNamespace(fresh=lambda: dict(x_cmm=0)),
        )
        self.drive = self
        self.split = self.assisted = self.placed = self.folds = self.returns = 0

    def begin(self, index, stage, true, aligned):
        self.case = index
        self.stage = stage
        self.aligned = aligned
        self.observed = aligned
        self.true = self.first = true
        self.mount = (0.0, 2.46, 2.50)[index % 3]
        self.lag = (20, 30, 40, 50, 60, 65)[(index // 3) % 6]
        self.eff = (93, 94, 95, 96)[(index // 9) % 4]
        self.drift = (-35, 0, 35)[(index // 16) % 3]
        self.transform = Transform.at_start(
            (aligned.x * 1000, aligned.y * 1000, aligned.yaw), self.mount
        )
        rc = self.fw.cell_begin(
            *self.field.args[:2],
            *true,
            math.radians(self.mount),
            self.lag,
            self.eff * 0.01,
            self.drift * 0.001,
        )
        assert rc == 0, (self.case, rc)

    def fold(self):
        self.folded = True
        self.folds += 1

    def check(self):
        return dict(
            sys_flags=bits("STOPPED"),
            traj_state=4,
            fl_rpm_x10=0,
            fr_rpm_x10=0,
            rl_rpm_x10=0,
            rr_rpm_x10=0,
            vx_mms=0,
            vy_mms=0,
            wz_cdps=0,
        )

    _stopped = Station._stopped

    def aligned_pose(self):
        return self.observed

    def _act(self, token, payload, timeout):
        assert self.folded and not self.active
        packet = Frame("TRAJ_CTRL", token & 65535, payload)
        cmd = packet.fields()
        length = math.hypot(cmd["dx_dmm"], cmd["dy_dmm"]) * 0.1
        assert length <= MAX_NUDGE_MM + 0.08 and cmd["action"] == 4 and cmd["mode"] == 0
        if self.ring:
            assert cmd["dyaw_cdeg"] == 0
        data = packet.encode()
        out = (C.c_double * 9)()
        rc = self.fw.cell_step(data, len(data), out)
        assert not rc, (self.case, self.stage, self.ring, cmd, rc, list(out))
        assert out[6] > 4 and out[7] < 1000 * timeout
        x, y, w = self.transform.apply(
            dict(
                ekf_x_cmm=round(out[0] * 1e5),
                ekf_y_cmm=round(out[1] * 1e5),
                ekf_yaw_mdeg=round(math.degrees(out[2]) * 1000),
            )
        )
        self.observed = Pose(x * 0.001, y * 0.001, w)
        self.true = Pose(*out[3:6])
        self.active = token
        self.history.append(
            dict(
                case=self.case,
                stage=self.stage,
                ring=self.ring,
                token=token,
                mount=self.mount,
                lag_ms=self.lag,
                eff=self.eff,
                drift=self.drift,
                step_mm=length,
                dx_dmm=cmd["dx_dmm"],
                dy_dmm=cmd["dy_dmm"],
                yaw_cdeg=cmd["dyaw_cdeg"],
                gap_mm=out[6],
                elapsed_ms=out[7],
                true_mm=displacement(self.first, self.true)[0],
                observed_mm=displacement(self.aligned, self.observed)[0],
            )
        )

    def finish(self, callback=None):
        assert self.active
        self.active = None

    def __call__(self, index, stage, goal, field, nominal, aligned, turn, slip, noise):
        # Slip is generated by V6 drive + the wheel plant in this series.
        # Consume the same seeded hand-eye and release draws as the bench.
        assert self.case == index and self.stage == stage and field is self.field
        self.ring = goal.idx
        self.targets[goal.idx] = goal
        goal.image_origin = aligned
        self.folded = False
        start = len(self.history)
        result = Station.target(self, goal.idx)
        count = len(self.history) - start
        self.split += count > 1
        self.assisted += count > 0
        self.placed += 1
        return displacement(self.first, self.true)[0], result, count > 0

    def contact(self, point):
        dx, dy, degrees = displacement(self.first, self.true)
        c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
        return point @ np.array([[c, s], [-s, c]]) + np.array([dx, dy])

    def restore_station(self):
        self.ring = 0
        self.folded = False
        Station.restore(self)
        dx, dy, deg = displacement(self.first, self.true)
        assert math.hypot(dx, dy) < 3.0 and abs(deg) < 0.25, (self.case, dx, dy, deg)
        self.returns += 1


def run(folder, n=200):
    cv2.setNumThreads(1)
    plant = Storage()
    from stack32 import fingerprint, compare

    pixels = []
    rows, stats = stack_replay.run(n, course=plant, capture=fingerprint(pixels))
    stats["paired_optical"] = compare(folder, Storage(), pixels, rows)
    save_csv(folder / "field-stack.csv", rows)
    save_csv(folder / "nudges.csv", plant.history)
    assert plant.placed == 6 * n and plant.returns == 2 * n
    if n == 200:
        assert plant.split > 0
    return dict(
        **stats,
        placements=plant.placed,
        returns=plant.returns,
        split=plant.split,
        strokes=len(plant.history),
        min_gap_mm=min(r["gap_mm"] for r in plant.history),
        max_step_mm=max(r["step_mm"] for r in plant.history),
    )
