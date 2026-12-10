#!/usr/bin/env python3
"""Capture and restore the HX-30HM gripper three-point calibration."""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path


SOF_0 = 0xA5
SOF_1 = 0x5A
VERSION = 1
MSG_ARM_CMD = 0x05
MSG_GRIPPER_CAL_STATUS = 0x89

OP_RAW = 9
OP_APPLY = 20
OP_CAL_ENTER = 21
OP_CAL_EXIT = 22
OP_CAL_CAPTURE = 23
OP_CAL_SET_POINTS = 24
OP_CAL_CLEAR = 25
OP_TORQUE = 26

POINTS = {"closed": 0, "center": 1, "open": 2}
POINT_NAMES = ("closed", "center", "open")


def crc16_ccitt(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = (
                ((crc << 1) ^ 0x1021) & 0xFFFF
                if crc & 0x8000
                else (crc << 1) & 0xFFFF
            )
    return crc


def build_frame(message_type, sequence, payload):
    payload = bytes(payload)
    body = (
        bytes((VERSION, message_type))
        + int(sequence & 0xFFFF).to_bytes(2, "little")
        + len(payload).to_bytes(2, "little")
        + payload
    )
    return (
        bytes((SOF_0, SOF_1))
        + body
        + crc16_ccitt(body).to_bytes(2, "little")
    )


def arm_payload(op, point=0, target=0, speed=0):
    payload = bytearray(16)
    payload[0] = op & 0xFF
    payload[1] = point & 0xFF
    payload[4:8] = int(target).to_bytes(4, "little", signed=True)
    payload[8:10] = int(speed).to_bytes(2, "little")
    return bytes(payload)


def extract_frames(buffer):
    frames = []
    while True:
        start = buffer.find(b"\xA5\x5A")
        if start < 0:
            if len(buffer) > 1:
                buffer[:] = buffer[-1:]
            return frames
        if start:
            del buffer[:start]
        if len(buffer) < 10:
            return frames
        payload_len = int.from_bytes(buffer[6:8], "little")
        total = 8 + payload_len + 2
        if payload_len > 96:
            del buffer[:2]
            continue
        if len(buffer) < total:
            return frames
        frame = bytes(buffer[:total])
        expected = int.from_bytes(frame[-2:], "little")
        if crc16_ccitt(frame[2:-2]) != expected:
            del buffer[:2]
            continue
        frames.append(
            (
                frame[3],
                int.from_bytes(frame[4:6], "little"),
                frame[8:-2],
            )
        )
        del buffer[:total]


def parse_calibration(payload):
    if len(payload) < 16:
        return None
    flags = payload[0]
    return {
        "active": bool(flags & 0x01),
        "valid": bool(flags & 0x02),
        "torque_enabled": bool(flags & 0x04),
        "all_captured": bool(flags & 0x08),
        "captured_mask": payload[1],
        "last_result": payload[2],
        "last_error": payload[3],
        "current_raw": int.from_bytes(payload[4:6], "little"),
        "closed_raw": int.from_bytes(payload[6:8], "little"),
        "center_raw": int.from_bytes(payload[8:10], "little"),
        "open_raw": int.from_bytes(payload[10:12], "little"),
        "position_age_ms": int.from_bytes(payload[12:14], "little"),
        "schema": payload[14],
        "point_order": payload[15],
    }


class GripperLink:
    def __init__(self, port: str, baud: int):
        try:
            import serial
        except ImportError as exc:
            raise RuntimeError(
                "pyserial is required: python -m pip install pyserial"
            ) from exc
        self.serial = serial.Serial(port, baud, timeout=0.05)
        self.sequence = 0
        self.buffer = bytearray()
        self.latest = None

    def close(self):
        self.serial.close()

    def send(self, op, point=0, target=0, speed=0):
        self.sequence = (self.sequence + 1) & 0xFFFF
        frame = build_frame(
            MSG_ARM_CMD,
            self.sequence,
            arm_payload(op, point, target, speed),
        )
        self.serial.write(frame)
        self.serial.flush()

    def poll(self):
        data = self.serial.read(max(1, self.serial.in_waiting))
        if not data:
            return
        self.buffer.extend(data)
        for message_type, _sequence, payload in extract_frames(self.buffer):
            if message_type == MSG_GRIPPER_CAL_STATUS:
                parsed = parse_calibration(payload)
                if parsed is not None:
                    self.latest = parsed

    def wait(self, predicate, timeout=3.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.poll()
            if self.latest is not None and predicate(self.latest):
                return self.latest
            time.sleep(0.02)
        raise RuntimeError("timed out waiting for gripper calibration status")


def print_status(status):
    captured = [
        POINT_NAMES[index]
        for index in range(3)
        if status["captured_mask"] & (1 << index)
    ]
    print(
        json.dumps(
            {
                **status,
                "captured_points": captured,
            },
            ensure_ascii=False,
            indent=2,
        )
    )


def load_points(path):
    document = json.loads(Path(path).read_text(encoding="utf-8"))
    points = document.get("points", document)
    values = []
    for name in POINT_NAMES:
        value = int(points[name])
        if not 0 <= value <= 4095:
            raise ValueError(f"{name} raw position out of range: {value}")
        values.append(value)
    return values


def main():
    parser = argparse.ArgumentParser(
        description="HX-30HM gripper three-point calibration"
    )
    parser.add_argument("--port", required=True, help="e.g. COM12")
    parser.add_argument("--baud", type=int, default=460800)
    parser.add_argument(
        "--file",
        default="gripper_calibration.json",
        help="JSON file used by save/restore",
    )
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("status")
    sub.add_parser("enter")
    sub.add_parser("exit")
    torque = sub.add_parser("torque")
    torque.add_argument("state", choices=("on", "off"))
    raw = sub.add_parser("raw")
    raw.add_argument("position", type=int)
    raw.add_argument("--speed", type=int, default=100)
    capture = sub.add_parser("capture")
    capture.add_argument("point", choices=tuple(POINTS))
    apply_cmd = sub.add_parser("apply")
    apply_cmd.add_argument("point", choices=tuple(POINTS))
    apply_cmd.add_argument("--speed", type=int, default=100)
    sub.add_parser("clear")
    sub.add_parser("save")
    sub.add_parser("restore")
    args = parser.parse_args()

    link = GripperLink(args.port, args.baud)
    try:
        if args.command == "enter":
            link.send(OP_CAL_ENTER)
            print_status(link.wait(lambda s: s["active"]))
        elif args.command == "exit":
            link.send(OP_CAL_EXIT)
            print_status(link.wait(lambda s: not s["active"]))
        elif args.command == "torque":
            enabled = args.state == "on"
            link.send(OP_TORQUE, point=1 if enabled else 0)
            print_status(
                link.wait(
                    lambda s: s["torque_enabled"] == enabled
                    and s["active"]
                    and s["last_result"] == 8
                )
            )
        elif args.command == "raw":
            if not 0 <= args.position <= 4095:
                raise ValueError("position must be in 0..4095")
            link.send(OP_RAW, target=args.position, speed=args.speed)
            time.sleep(0.5)
            print_status(link.wait(lambda _s: True))
        elif args.command == "capture":
            point = POINTS[args.point]
            link.send(OP_CAL_CAPTURE, point=point)
            print_status(
                link.wait(
                    lambda s: bool(s["captured_mask"] & (1 << point))
                )
            )
        elif args.command == "apply":
            link.send(
                OP_APPLY,
                point=POINTS[args.point],
                speed=args.speed,
            )
            time.sleep(0.5)
            print_status(link.wait(lambda _s: True))
        elif args.command == "clear":
            link.send(OP_CAL_CLEAR)
            print_status(
                link.wait(lambda s: s["captured_mask"] == 0)
            )
        elif args.command == "save":
            status = link.wait(lambda s: s["valid"])
            document = {
                "schema": 1,
                "saved_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
                "point_order": status["point_order"],
                "points": {
                    name: status[f"{name}_raw"]
                    for name in POINT_NAMES
                },
            }
            Path(args.file).write_text(
                json.dumps(document, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )
            print(f"saved {args.file}")
            print_status(status)
        elif args.command == "restore":
            closed, center, opened = load_points(args.file)
            payload = bytearray(16)
            payload[0] = OP_CAL_SET_POINTS
            payload[1] = 0x07
            payload[4:6] = closed.to_bytes(2, "little")
            payload[6:8] = center.to_bytes(2, "little")
            payload[8:10] = opened.to_bytes(2, "little")
            link.sequence = (link.sequence + 1) & 0xFFFF
            link.serial.write(
                build_frame(MSG_ARM_CMD, link.sequence, payload)
            )
            link.serial.flush()
            print_status(link.wait(lambda s: s["valid"]))
        elif args.command == "status":
            print_status(link.wait(lambda _s: True))
    finally:
        link.close()


if __name__ == "__main__":
    main()
