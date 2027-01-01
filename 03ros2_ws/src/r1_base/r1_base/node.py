"""Serial endpoint for the composed core. A policy callback owns actuator access."""

from __future__ import annotations

from .link import Rejected
from .topics import record, publish
from .protocol import LINK, bundle, ops, pack

SERVICES = {
    "upload_trajectory": ("UploadTrajectory", "TRAJ_UPLOAD"),
    "traj_ctrl": ("TrajCtrl", "TRAJ_CTRL"),
    "arm_cmd": ("ArmCmd", "ARM_CMD"),
    "servo_cmd": ("ServoCmd", "SERVO_CMD"),
    "ops_ctrl": ("OpsCtrl", "OPS_CTRL"),
    "sys_ctrl": ("SysCtrl", "SYS_CTRL"),
}


def compile_request(name, fields):
    if name == "TRAJ_UPLOAD":
        columns = ["seg_flags", *LINK["TRAJ_SEG"]["fields"][5:]]
        if len({len(fields[key]) for key in columns}) != 1:
            raise ValueError("轨迹各列长度不一致")
        tf = [fields[k] for k in LINK["TRAJ_BEGIN"]["fields"][5:14]]
        segments = list(zip(*(fields[key] for key in columns)))
        return bundle(
            fields["token"],
            fields["timeout_ms"],
            tf,
            segments,
            fields["max_v_ms"],
            fields["max_w_rads"],
            flags=fields.get("flags", 0),
        )
    if name == "OPS_CTRL":
        data = ops(
            fields["cmd"],
            save=fields["save"],
            scale_x=fields["scale_x"],
            scale_y=fields["scale_y"],
            pose=fields["pose"],
            cal=fields["calibration"],
        )
    else:
        data = pack(name, **fields)
    return [(name, data)]


class BaseNode:
    def __init__(self, node, link, policy, group):
        import threading
        import r1_interfaces.srv as srv

        self.link = link
        self.policy = policy
        self.emit = publish(node, "state", "diag")
        self.last = {}
        self.services = [
            node.create_service(
                getattr(srv, kind), "/r1/" + key, self.callback(name), callback_group=group
            )
            for key, (kind, name) in SERVICES.items()
        ]
        self._thread = threading.Thread(target=self._pump, name="r1-base-pub", daemon=True)
        self._thread.start()

    def _pump(self):
        while not self.link.halt.is_set():
            with self.link.cv:
                self.link.cv.wait(0.05)
            if self.link.halt.is_set():
                break
            try:
                self.update()
            except Exception:
                break

    def callback(self, name):
        def call(request, response):
            try:
                fields = record(request)
                response.detail = self.policy(name, fields, compile_request(name, fields)) or 0
                response.ok, response.code, response.message = True, 0, "已确认"
            except Rejected as exc:
                response.ok, response.code = False, exc.code
                response.message, response.detail = str(exc), exc.detail
            except Exception as exc:
                response.ok = False
                response.code = 1 if isinstance(exc, (ValueError, KeyError, TypeError)) else 5
                response.message = str(exc)
            return response

        return call

    def update(self):
        for name in ("state", "diag"):
            row = getattr(self.link, name)
            if row and row["received_ns"] != self.last.get(name):
                self.emit(name, row)
                self.last[name] = row["received_ns"]
