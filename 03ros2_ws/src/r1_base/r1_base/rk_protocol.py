"""Required subset of the RK protocol shared with 02Lower."""

from dataclasses import dataclass
import re
import struct


FRAME_HEAD = b"\xa5\x5a"
PROTO_VERSION = 0x01
HEADER_LEN = 8
CRC_LEN = 2
MAX_PAYLOAD = 96

MSG_CMD_VELOCITY = 0x01
MSG_OPS_TEXT = 0x03
MSG_OPS_CMD = 0x04
MSG_ARM_CMD = 0x05
MSG_ARM_MULTI = 0x06
MSG_SERVICE_RESET = 0x07
MSG_CHASSIS_STATUS = 0x81
MSG_ARM_STATUS = 0x86
MSG_GRIPPER_STATUS = 0x87
MSG_DIAG_STATUS = 0x88
MSG_GRIPPER_CAL_STATUS = 0x89
MSG_NAV_STATUS = 0x8B

NAV_CMD_ALIGN = 0x40
NAV_CMD_BEGIN = 0x41
NAV_CMD_DATA = 0x42
NAV_CMD_COMMIT = 0x43
NAV_CMD_START = 0x44
NAV_CMD_STOP = 0x45
NAV_CMD_ACK = 0x46
NAV_CMD_ESTOP = 0x47
SEG_BEGIN, SEG_PART, SEG_COMMIT, SEG_START, SEG_PULSE = range(0x48, 0x4D)
MSG_SEGMENT_STATUS = 0x8C

NAV_STATE_IDLE = 0
NAV_STATE_RECEIVING = 1
NAV_STATE_READY = 2
NAV_STATE_RUNNING = 3
NAV_STATE_DONE = 4
NAV_STATE_STOPPED = 5
NAV_STATE_ERROR = 6
NAV_VERSION = 1
NAV_STOP_BIT = 0x8000
NAV_DWELL_BIT = 0x4000
NAV_CHUNK = 11

CMD_FLAG_ENABLE = 0x01
CMD_FLAG_ESTOP = 0x02


def crc16_ccitt(data: bytes | bytearray | memoryview) -> int:
    """CRC-16/CCITT-FALSE used by the RK V1 wire protocol."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def build_frame(message_type: int, sequence: int, payload: bytes = b"") -> bytes:
    payload = bytes(payload)
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(
            f"RK payload is too large: {len(payload)} > {MAX_PAYLOAD}"
        )
    body = (
        bytes((PROTO_VERSION, message_type & 0xFF))
        + int(sequence & 0xFFFF).to_bytes(2, "little")
        + len(payload).to_bytes(2, "little")
        + payload
    )
    return FRAME_HEAD + body + crc16_ccitt(body).to_bytes(2, "little")


def build_velocity_frame(
    sequence: int,
    vx_mm_s: int,
    vy_mm_s: int,
    yaw_mdeg_s: int,
    enabled: bool,
    emergency_stop: bool = False,
) -> bytes:
    """Build the 16-byte manual velocity payload used by current firmware."""
    values = (int(vx_mm_s), int(vy_mm_s), int(yaw_mdeg_s))
    flags = (CMD_FLAG_ENABLE if enabled else 0) | (
        CMD_FLAG_ESTOP if emergency_stop else 0
    )
    payload = (
        b"".join(value.to_bytes(4, "little", signed=True) for value in values)
        + bytes((flags, 0, 0, 0))
    )
    return build_frame(MSG_CMD_VELOCITY, sequence, payload)


def build_arm_command_frame(
    sequence: int,
    op: int,
    axis: int = 0,
    target_cmm: int = 0,
    speed: int = 0,
    accel: int = 0,
    goal: int = 0,
) -> bytes:
    payload = bytearray(16)
    payload[0] = int(op) & 0xFF
    payload[1] = int(axis) & 0xFF
    payload[4:8] = int(target_cmm).to_bytes(4, "little", signed=True)
    payload[8:10] = int(speed).to_bytes(2, "little", signed=False)
    payload[10:12] = int(accel).to_bytes(2, "little", signed=False)
    payload[12:16] = int(goal).to_bytes(4, "little", signed=True)
    return build_frame(MSG_ARM_CMD, sequence, bytes(payload))


def build_ops_command_frame(sequence: int, command: str) -> bytes:
    payload = command.encode("ascii")
    if not payload or len(payload) > 32:
        raise ValueError("OPS command must contain 1..32 ASCII bytes")
    return build_frame(MSG_OPS_CMD, sequence, payload)


def build_service_reset_frame(sequence: int) -> bytes:
    return build_frame(MSG_SERVICE_RESET, sequence, b"\x5a\xa5")


@dataclass(frozen=True)
class ChassisStatus:
    uptime_ms: int
    wheel_rpm: tuple[int, int, int, int]
    actual_rpm_x10: tuple[int, int, int, int]
    actual_valid_mask: int
    flags: int
    last_rx_seq: int
    valid_frames: int
    bad_frames: int
    safety_flags: int
    ops_flags: int
    x_mm: int | None
    y_mm: int | None
    yaw_mdeg: int | None
    wheel_x_mm: int | None
    wheel_y_mm: int | None
    wheel_yaw_mdeg: int | None
    odom_flags: int
    rx_overruns: int = 0
    uart_errors: int = 0

    @property
    def link_alive(self) -> bool:
        return bool(self.flags & 0x0001)

    @property
    def enabled(self) -> bool:
        return bool(self.flags & 0x0002)

    @property
    def emergency_stop(self) -> bool:
        return bool(self.flags & 0x0004)

    @property
    def safe_stopped(self) -> bool:
        return bool(self.flags & 0x0008)

    @property
    def motor_ready(self) -> bool:
        return bool(self.flags & 0x0010)

    @property
    def ops_pose_valid(self) -> bool:
        return bool(self.ops_flags & 0x01)

    @property
    def ops_ready(self) -> bool:
        return bool(self.ops_flags & 0x02)


@dataclass(frozen=True)
class OpsPose:
    x_mm: float
    y_mm: float
    yaw_deg: float
    sequence: int


_OPS_POSE_RE = re.compile(
    r"^X=([-+]?\d+(?:\.\d+)?),"
    r"Y=([-+]?\d+(?:\.\d+)?),"
    r"A=([-+]?\d+(?:\.\d+)?),"
    r"N=(\d+),C=(\d{3})$"
)


def crc8_ops(data: bytes) -> int:
    crc = 0xFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc >> 1) ^ (0x8C if crc & 1 else 0)) & 0xFF
    return crc


def parse_ops_pose_text(payload: bytes) -> OpsPose | None:
    """Parse the X/Y/A telemetry line forwarded in an RK 0x03 frame."""
    try:
        text = payload.decode("ascii")
    except UnicodeDecodeError:
        return None
    if not text.startswith("X="):
        return None
    match = _OPS_POSE_RE.fullmatch(text)
    if match is None:
        return None
    prefix, checksum = text.rsplit(",C=", 1)
    if crc8_ops(prefix.encode("ascii")) != int(checksum):
        return None
    return OpsPose(
        x_mm=float(match.group(1)),
        y_mm=float(match.group(2)),
        yaw_deg=float(match.group(3)),
        sequence=int(match.group(4)),
    )


def _u16(payload: bytes, offset: int) -> int:
    return int.from_bytes(payload[offset : offset + 2], "little")


def _i16(payload: bytes, offset: int) -> int:
    return int.from_bytes(payload[offset : offset + 2], "little", signed=True)


def _u32(payload: bytes, offset: int) -> int:
    return int.from_bytes(payload[offset : offset + 4], "little")


def _i32(payload: bytes, offset: int) -> int:
    return int.from_bytes(payload[offset : offset + 4], "little", signed=True)


def parse_chassis_status(payload: bytes) -> ChassisStatus | None:
    """Parse the current 0x81 payload, including its optional pose fields."""
    if payload is None or len(payload) < 49:
        return None
    x_mm = _i32(payload, 38) if len(payload) >= 53 else None
    y_mm = _i32(payload, 42) if len(payload) >= 53 else None
    yaw_mdeg = _i32(payload, 49) if len(payload) >= 53 else None
    wheel_x_mm = _i32(payload, 57) if len(payload) >= 73 else None
    wheel_y_mm = _i32(payload, 61) if len(payload) >= 73 else None
    wheel_yaw_mdeg = _i32(payload, 65) if len(payload) >= 73 else None
    odom_flags = _u16(payload, 69) if len(payload) >= 71 else 0
    return ChassisStatus(
        uptime_ms=_u32(payload, 0),
        wheel_rpm=tuple(_i16(payload, 4 + index * 2) for index in range(4)),
        actual_rpm_x10=tuple(_i16(payload, 28 + index * 2) for index in range(4)),
        actual_valid_mask=_u16(payload, 36),
        flags=_u16(payload, 12),
        last_rx_seq=_u16(payload, 14),
        valid_frames=_u32(payload, 16),
        bad_frames=_u32(payload, 20),
        safety_flags=payload[48],
        ops_flags=payload[47],
        x_mm=x_mm,
        y_mm=y_mm,
        yaw_mdeg=yaw_mdeg,
        wheel_x_mm=wheel_x_mm,
        wheel_y_mm=wheel_y_mm,
        wheel_yaw_mdeg=wheel_yaw_mdeg,
        odom_flags=odom_flags,
        rx_overruns=_u16(payload, 24),
        uart_errors=_u16(payload, 26),
    )


class FrameParser:
    """Incremental RK frame parser with CRC and version validation."""

    def __init__(self) -> None:
        self.buffer = bytearray()
        self.crc_errors = 0
        self.bad_versions = 0

    def feed(self, data: bytes) -> list[tuple[int, bytes, int]]:
        self.buffer.extend(data)
        frames: list[tuple[int, bytes, int]] = []
        while True:
            start = self.buffer.find(FRAME_HEAD)
            if start < 0:
                if self.buffer[-1:] == FRAME_HEAD[:1]:
                    del self.buffer[:-1]
                else:
                    self.buffer.clear()
                break
            if start:
                del self.buffer[:start]
            if len(self.buffer) < HEADER_LEN:
                break

            version = self.buffer[2]
            length = int.from_bytes(self.buffer[6:8], "little")
            if version != PROTO_VERSION:
                self.bad_versions += 1
                del self.buffer[0]
                continue
            if length > MAX_PAYLOAD:
                self.crc_errors += 1
                del self.buffer[0]
                continue

            total = HEADER_LEN + length + CRC_LEN
            if len(self.buffer) < total:
                break
            raw = bytes(self.buffer[:total])
            received_crc = int.from_bytes(
                raw[HEADER_LEN + length : total], "little"
            )
            if crc16_ccitt(raw[2 : HEADER_LEN + length]) != received_crc:
                self.crc_errors += 1
                del self.buffer[0]
                continue

            message_type = raw[3]
            sequence = int.from_bytes(raw[4:6], "little")
            payload = raw[HEADER_LEN : HEADER_LEN + length]
            frames.append((message_type, payload, sequence))
            del self.buffer[:total]
        return frames


_NAV_STATUS = struct.Struct("<BBBBHHHiiiI")


@dataclass(frozen=True)
class NavStatus:
    state: int
    error: int
    flags: int
    route_id: int
    index: int
    count: int
    x_mm: int
    y_mm: int
    yaw_deg: float
    uptime_ms: int

    @property
    def pose_valid(self) -> bool:
        return bool(self.flags & 0x02)


def parse_nav_status(payload: bytes) -> NavStatus | None:
    if payload is None or len(payload) < _NAV_STATUS.size:
        return None
    if payload[0] != NAV_VERSION:
        return None
    version, state, error, flags, rid, index, count, x, y, yaw, uptime = (
        _NAV_STATUS.unpack_from(payload, 0)
    )
    return NavStatus(
        state=state,
        error=error,
        flags=flags,
        route_id=rid,
        index=index,
        count=count,
        x_mm=x,
        y_mm=y,
        yaw_deg=yaw / 1000.0,
        uptime_ms=uptime,
    )


def encode_nav_route(points) -> bytes:
    payload = bytearray()
    for x_mm, y_mm, yaw_deg, speed, stop, dwell in points:
        flags = (int(speed) & 0x3FFF)
        if stop:
            flags |= NAV_STOP_BIT
        if dwell:
            flags |= NAV_DWELL_BIT
        payload += struct.pack(
            "<HHhH",
            int(round(x_mm)),
            int(round(y_mm)),
            int(round(yaw_deg * 100.0)),
            flags,
        )
    return bytes(payload)


def build_nav_align_frame(sequence: int, x_mm: int, y_mm: int, yaw_deg: float) -> bytes:
    payload = struct.pack(
        "<HHi", int(round(x_mm)), int(round(y_mm)), int(round(yaw_deg * 1000.0))
    )
    return build_frame(NAV_CMD_ALIGN, sequence, payload)


def build_nav_begin_frame(
    sequence: int, route_id: int, count: int, route_crc: int
) -> bytes:
    payload = struct.pack(
        "<BHHH", NAV_VERSION, route_id & 0xFFFF, count, route_crc & 0xFFFF
    )
    return build_frame(NAV_CMD_BEGIN, sequence, payload)


def build_nav_data_frame(
    sequence: int, route_id: int, index: int, chunk: bytes
) -> bytes:
    payload = struct.pack("<HH", route_id & 0xFFFF, index) + bytes(chunk)
    return build_frame(NAV_CMD_DATA, sequence, payload)


def build_nav_commit_frame(sequence: int, route_id: int) -> bytes:
    return build_frame(
        NAV_CMD_COMMIT, sequence, struct.pack("<H", route_id & 0xFFFF)
    )


def build_nav_start_frame(sequence: int, route_id: int) -> bytes:
    return build_frame(
        NAV_CMD_START, sequence, struct.pack("<H", route_id & 0xFFFF)
    )


def build_nav_stop_frame(sequence: int) -> bytes:
    return build_frame(NAV_CMD_STOP, sequence, b"")
