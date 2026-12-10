import struct

from r1_base.rk_protocol import (
    MSG_ARM_CMD,
    MSG_CHASSIS_STATUS,
    MSG_OPS_CMD,
    MSG_SERVICE_RESET,
    FrameParser,
    build_arm_command_frame,
    build_ops_command_frame,
    build_service_reset_frame,
    build_velocity_frame,
    crc8_ops,
    parse_chassis_status,
    parse_ops_pose_text,
)


def status_payload() -> bytes:
    payload = bytearray(95)
    struct.pack_into("<I", payload, 0, 123456)
    struct.pack_into("<H", payload, 12, 0x0011)
    struct.pack_into("<H", payload, 14, 77)
    struct.pack_into("<i", payload, 38, 1234)
    struct.pack_into("<i", payload, 42, -567)
    payload[47] = 0x03
    payload[48] = 0
    struct.pack_into("<i", payload, 49, 90000)
    struct.pack_into("<i", payload, 57, 1200)
    struct.pack_into("<i", payload, 61, -500)
    struct.pack_into("<i", payload, 65, 89000)
    struct.pack_into("<H", payload, 69, 0x0003)
    return bytes(payload)


def test_velocity_frame_layout():
    frame = build_velocity_frame(9, 120, -30, -45000, True)
    parser = FrameParser()
    frames = parser.feed(frame)
    assert frames == [(0x01, struct.pack("<iii", 120, -30, -45000) + b"\x01\x00\x00\x00", 9)]


def test_parser_handles_split_and_noise():
    frame = build_velocity_frame(10, 0, 0, 0, False)
    parser = FrameParser()
    assert parser.feed(b"\x00\xff" + frame[:7]) == []
    assert parser.feed(frame[7:]) == [
        (0x01, struct.pack("<iii", 0, 0, 0) + b"\x00\x00\x00\x00", 10)
    ]


def test_parse_current_chassis_status():
    status = parse_chassis_status(status_payload())
    assert status is not None
    assert status.link_alive
    assert status.motor_ready
    assert status.ops_pose_valid
    assert status.ops_ready
    assert status.x_mm == 1234
    assert status.y_mm == -567
    assert status.yaw_mdeg == 90000
    assert status.wheel_x_mm == 1200
    assert status.odom_flags == 3


def test_parse_forwarded_ops_pose_line():
    prefix = b"X=-0.1,Y=-0.1,A=0.0,N=2551"
    payload = prefix + f",C={crc8_ops(prefix):03d}".encode()
    pose = parse_ops_pose_text(payload)
    assert pose is not None
    assert pose.x_mm == -0.1
    assert pose.y_mm == -0.1
    assert pose.yaw_deg == 0.0
    assert pose.sequence == 2551


def test_reject_bad_ops_text_checksum():
    assert parse_ops_pose_text(
        b"X=1.0,Y=2.0,A=3.0,N=4,C=000"
    ) is None


def test_arm_command_frame_layout():
    frame = build_arm_command_frame(
        21, op=16, axis=2, target_cmm=-1250, speed=500, accel=20, goal=7
    )
    message_type, payload, sequence = FrameParser().feed(frame)[0]
    assert message_type == MSG_ARM_CMD
    assert sequence == 21
    assert payload[:2] == b"\x10\x02"
    assert struct.unpack_from("<i", payload, 4)[0] == -1250
    assert struct.unpack_from("<HH", payload, 8) == (500, 20)
    assert struct.unpack_from("<i", payload, 12)[0] == 7


def test_ops_and_service_reset_frames():
    parser = FrameParser()
    ops = build_ops_command_frame(22, "STATUS")
    reset = build_service_reset_frame(23)
    assert parser.feed(ops + reset) == [
        (MSG_OPS_CMD, b"STATUS", 22),
        (MSG_SERVICE_RESET, b"\x5a\xa5", 23),
    ]
