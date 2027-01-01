"""Small IDL-checked, synchronous transport double. Does not emulate the DDS scheduler."""

from __future__ import annotations
import re
import math
import sys
from pathlib import Path
from concurrent.futures import Future
from unittest.mock import patch
from types import SimpleNamespace as NS


def check(kind, value):
    array = re.fullmatch(r"(\w+)\[(<=)?(\d*)\]", kind)
    if array:
        item, bounded, size = array.groups()
        if size:
            assert len(value) <= int(size) if bounded else len(value) == int(size)
        for v in value:
            check(item, v)
    elif kind in ("string", "bool"):
        assert isinstance(value, str if kind == "string" else bool)
    elif kind.startswith("float"):
        assert isinstance(value, float) and math.isfinite(value)
    else:
        unsigned = kind.startswith("u")
        bits = int(kind[kind.index("t") + 1 :])
        assert isinstance(value, int) and not isinstance(value, bool)
        assert 0 <= value < 2**bits if unsigned else -(2 ** (bits - 1)) <= value < 2 ** (bits - 1)


def message(name, section):
    types = {}
    for line in section.strip().splitlines():
        kind, field = line.split()
        assert re.fullmatch("[a-z][a-z0-9_]*", field) and "__" not in field and field not in types
        types[field] = kind

    class Message:
        def __init__(self, **row):
            if row:
                assert set(row) == set(types), (name, set(row) ^ set(types))
                for k, v in row.items():
                    setattr(self, k, v)

        def __setattr__(self, k, v):
            try:
                check(types[k], v)
            except Exception as exc:
                raise ValueError(f"{name}.{k} = {v!r}") from exc
            super().__setattr__(k, v)

        def get_fields_and_field_types(self):
            return types

    Message.__name__ = name
    return Message


def generated():
    root = Path(__file__).resolve().parents[1] / "03ros2_ws/src/r1_interfaces"
    group = NS(msg=NS(), srv=NS(), action=NS())
    for folder, symbols, count in (
        ("msg", ["msg"], 8),
        ("srv", ["Request", "Response"], 7),
        ("action", ["Goal", "Result", "Feedback"], 1),
    ):
        files = sorted((root / folder).glob("*." + folder))
        assert len(files) == count
        for p in files:
            parts = p.read_text("utf8").split("---")
            assert len(parts) == len(symbols)
            parsed = {key: message(p.stem + "." + key, section) for key, section in zip(symbols, parts)}
            setattr(getattr(group, folder), p.stem, parsed["msg"] if folder == "msg" else NS(**parsed))
    return group


def done(value):
    f = Future()
    f.set_result(value)
    return f


class Node:
    def __init__(self):
        self.subscribers = {}
        self.outputs = {}
        self.services = {}
        self.log = []
        self.actions = {}
        self.types = generated()

    def install(self):
        qos = NS(QoSProfile=NS, DurabilityPolicy=NS(TRANSIENT_LOCAL=1))
        action = NS(
            ActionServer=self.server,
            ActionClient=self.client,
            GoalResponse=NS(ACCEPT=True, REJECT=False),
            CancelResponse=NS(ACCEPT=True),
        )
        return patch.dict(
            sys.modules,
            {
                "rclpy": NS(action=action, qos=qos),
                "rclpy.action": action,
                "rclpy.qos": qos,
                "r1_interfaces": self.types,
                **{"r1_interfaces." + k: getattr(self.types, k) for k in ("srv", "msg", "action")},
            },
        )

    def server(self, node, kind, path, **callbacks):
        assert path not in self.actions
        self.actions[path] = NS(**callbacks)
        return self.actions[path]

    def client(self, node, kind, path):
        def send(req):
            callbacks = self.actions[path]
            self.last = req
            self.handle = NS(
                accepted=callbacks.goal_callback(req),
                is_cancel_requested=False,
                publish_feedback=self.log.append,
                succeed=lambda: None,
                canceled=lambda: None,
                abort=lambda: None,
            )
            self.result = Future()
            self.handle.get_result_async = lambda: self.result
            self.execute = lambda: callbacks.execute_callback(self.handle)
            self.cancel = lambda: callbacks.cancel_callback(self.handle)
            return done(self.handle)

        return NS(server_is_ready=lambda: path in self.actions, send_goal_async=send)

    def run(self):
        result = self.execute()
        self.result.set_result(NS(result=result))
        return result

    def create_publisher(self, kind, path, qos):
        assert path not in self.outputs
        self.outputs[path] = []

        def send(value):
            assert isinstance(value, kind)
            self.outputs[path].append(value)
            if path in self.subscribers:
                self.subscribers[path](value)

        return NS(publish=send)

    def create_subscription(self, kind, path, receiver, qos):
        self.subscribers[path] = receiver
        return receiver

    def create_service(self, kind, path, callback, **kw):
        self.services[path] = lambda req: callback(req, kind.Response())
        return callback

    def create_timer(self, interval, callback):
        return callback

    def create_client(self, kind, path):
        return NS(
            service_is_ready=lambda: path in self.services,
            call_async=lambda r: done(self.services[path](r)),
        )

    def get_logger(self):
        return NS(info=self.log.append, warning=self.log.append, error=self.log.append)
