from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable

from .serial_protocol import Frame, crc16


#============================== 轨迹协议固定值 ================================
TRAJECTORY_PROTOCOL_VERSION = 1
TRAJ_BEGIN = 0x39
TRAJ_CHUNK = 0x3A
TRAJ_COMMIT = 0x3B
TRAJ_START = 0x3C
TRAJ_CANCEL = 0x3D
TRAJ_STATUS_REQUEST = 0x3E
TRAJ_ACK = 0x3F
TRAJ_STATUS = 0x40
TRAJECTORY_SAMPLE_WIRE_SIZE = 28
TRAJECTORY_MAX_SAMPLES = 64
TRAJECTORY_MAX_PAYLOAD = 192
TRAJECTORY_MAX_LINEAR_MM_S = 1900
TRAJECTORY_MAX_YAW_MRAD_S = 1200


class RouteTrajectoryError(ValueError):
    pass


@dataclass(frozen=True)
class TrajectorySample:
    t_ms: int
    x_mm: float
    y_mm: float
    yaw_deg: float
    vx_mm_s: float
    vy_mm_s: float
    vw_mrad_s: float


@dataclass(frozen=True)
class DecodedTrajectory:
    session_id: int
    samples: list[TrajectorySample]


def _check_int_range(value: int, low: int, high: int, name: str) -> int:
    if not low <= value <= high:
        raise RouteTrajectoryError(f"{name} out of range")
    return value


def _check_number(value: float, name: str) -> float:
    if not isinstance(value, (int, float)) or not math.isfinite(float(value)):
        raise RouteTrajectoryError(f"{name} must be finite")
    return float(value)


def _pack_i32(value: int, name: str) -> bytes:
    _check_int_range(value, -0x80000000, 0x7FFFFFFF, name)
    return value.to_bytes(4, "little", signed=True)


def _pack_u32(value: int, name: str) -> bytes:
    _check_int_range(value, 0, 0xFFFFFFFF, name)
    return value.to_bytes(4, "little")


def encode_sample(sample: TrajectorySample) -> bytes:
    t_ms = _check_int_range(int(sample.t_ms), 0, 0xFFFFFFFF, "t_ms")
    x_mm = _check_number(sample.x_mm, "x_mm")
    y_mm = _check_number(sample.y_mm, "y_mm")
    yaw_deg = _check_number(sample.yaw_deg, "yaw_deg")
    vx_mm_s = _check_number(sample.vx_mm_s, "vx_mm_s")
    vy_mm_s = _check_number(sample.vy_mm_s, "vy_mm_s")
    vw_mrad_s = _check_number(sample.vw_mrad_s, "vw_mrad_s")
    if abs(vx_mm_s) > TRAJECTORY_MAX_LINEAR_MM_S:
        raise RouteTrajectoryError("vx_mm_s exceeds lower-controller limit")
    if abs(vy_mm_s) > TRAJECTORY_MAX_LINEAR_MM_S:
        raise RouteTrajectoryError("vy_mm_s exceeds lower-controller limit")
    if abs(vw_mrad_s) > TRAJECTORY_MAX_YAW_MRAD_S:
        raise RouteTrajectoryError("vw_mrad_s exceeds lower-controller limit")
    return b"".join((
        _pack_u32(t_ms, "t_ms"),
        _pack_i32(round(x_mm), "x_mm"),
        _pack_i32(round(y_mm), "y_mm"),
        _pack_i32(round(yaw_deg * 100.0), "yaw_cdeg"),
        _pack_i32(round(vx_mm_s), "vx_mm_s"),
        _pack_i32(round(vy_mm_s), "vy_mm_s"),
        _pack_i32(round(vw_mrad_s), "vw_mrad_s"),
    ))


def decode_sample(payload: bytes, index: int) -> TrajectorySample:
    if len(payload) != TRAJECTORY_SAMPLE_WIRE_SIZE:
        raise RouteTrajectoryError("invalid trajectory sample size")
    return TrajectorySample(
        t_ms=int.from_bytes(payload[0:4], "little"),
        x_mm=float(int.from_bytes(payload[4:8], "little", signed=True)),
        y_mm=float(int.from_bytes(payload[8:12], "little", signed=True)),
        yaw_deg=int.from_bytes(payload[12:16], "little", signed=True) / 100.0,
        vx_mm_s=float(int.from_bytes(payload[16:20], "little", signed=True)),
        vy_mm_s=float(int.from_bytes(payload[20:24], "little", signed=True)),
        vw_mrad_s=float(int.from_bytes(payload[24:28], "little", signed=True)),
    )


def _validate_samples(samples: list[TrajectorySample]) -> list[bytes]:
    if not samples or len(samples) > TRAJECTORY_MAX_SAMPLES:
        raise RouteTrajectoryError("trajectory sample count out of range")
    encoded: list[bytes] = []
    previous_t = -1
    for index, sample in enumerate(samples):
        wire = encode_sample(sample)
        if sample.t_ms <= previous_t:
            raise RouteTrajectoryError(f"trajectory timestamp is not increasing at {index}")
        previous_t = sample.t_ms
        encoded.append(wire)
    return encoded


def encode_trajectory_frames(
    samples: Iterable[TrajectorySample],
    *,
    session_id: int,
    samples_per_chunk: int = 5,
) -> list[Frame]:
    _check_int_range(int(session_id), 1, 0xFFFF, "session_id")
    if not 1 <= samples_per_chunk <= 5:
        raise RouteTrajectoryError("samples_per_chunk must be between 1 and 5")
    sample_list = list(samples)
    encoded = _validate_samples(sample_list)
    wire = b"".join(encoded)
    trajectory_crc = crc16(wire)
    begin = b"".join((
        bytes((TRAJECTORY_PROTOCOL_VERSION,)),
        int(session_id).to_bytes(2, "little"),
        len(sample_list).to_bytes(2, "little"),
        sample_list[-1].t_ms.to_bytes(4, "little"),
        trajectory_crc.to_bytes(2, "little"),
    ))
    frames = [Frame(TRAJ_BEGIN, begin)]
    for start in range(0, len(encoded), samples_per_chunk):
        chunk = encoded[start:start + samples_per_chunk]
        payload = b"".join((
            int(session_id).to_bytes(2, "little"),
            start.to_bytes(2, "little"),
            bytes((len(chunk),)),
            b"".join(chunk),
        ))
        if len(payload) > TRAJECTORY_MAX_PAYLOAD:
            raise RouteTrajectoryError("trajectory chunk exceeds USART1 payload")
        frames.append(Frame(TRAJ_CHUNK, payload))
    frames.append(Frame(
        TRAJ_COMMIT,
        int(session_id).to_bytes(2, "little") + trajectory_crc.to_bytes(2, "little"),
    ))
    return frames


def decode_trajectory_frames(frames: Iterable[Frame]) -> DecodedTrajectory:
    frame_list = list(frames)
    if len(frame_list) < 3 or frame_list[0].message_type != TRAJ_BEGIN:
        raise RouteTrajectoryError("trajectory transaction must start with BEGIN")
    begin = frame_list[0].payload
    if len(begin) != 11 or begin[0] != TRAJECTORY_PROTOCOL_VERSION:
        raise RouteTrajectoryError("invalid trajectory BEGIN")
    session_id = int.from_bytes(begin[1:3], "little")
    sample_count = int.from_bytes(begin[3:5], "little")
    duration_ms = int.from_bytes(begin[5:9], "little")
    expected_crc = int.from_bytes(begin[9:11], "little")
    if not 1 <= session_id <= 0xFFFF or not 0 < sample_count <= TRAJECTORY_MAX_SAMPLES:
        raise RouteTrajectoryError("invalid trajectory session or sample count")
    if frame_list[-1].message_type != TRAJ_COMMIT or len(frame_list[-1].payload) != 4:
        raise RouteTrajectoryError("trajectory transaction is missing COMMIT")
    commit_session = int.from_bytes(frame_list[-1].payload[0:2], "little")
    commit_crc = int.from_bytes(frame_list[-1].payload[2:4], "little")
    if commit_session != session_id or commit_crc != expected_crc:
        raise RouteTrajectoryError("trajectory COMMIT does not match BEGIN")

    encoded_samples: list[bytes] = []
    expected_start = 0
    for frame in frame_list[1:-1]:
        if frame.message_type != TRAJ_CHUNK or len(frame.payload) < 5:
            raise RouteTrajectoryError("invalid trajectory CHUNK")
        chunk_session = int.from_bytes(frame.payload[0:2], "little")
        start = int.from_bytes(frame.payload[2:4], "little")
        count = frame.payload[4]
        if chunk_session != session_id or start != expected_start or count == 0:
            raise RouteTrajectoryError("trajectory chunks are not contiguous")
        raw = frame.payload[5:]
        if len(raw) != count * TRAJECTORY_SAMPLE_WIRE_SIZE:
            raise RouteTrajectoryError("trajectory CHUNK sample count mismatch")
        encoded_samples.extend(
            raw[offset:offset + TRAJECTORY_SAMPLE_WIRE_SIZE]
            for offset in range(0, len(raw), TRAJECTORY_SAMPLE_WIRE_SIZE)
        )
        expected_start += count
    if expected_start != sample_count:
        raise RouteTrajectoryError("trajectory sample count is incomplete")
    wire = b"".join(encoded_samples)
    if crc16(wire) != expected_crc:
        raise RouteTrajectoryError("trajectory CRC mismatch")
    samples = [decode_sample(raw, index) for index, raw in enumerate(encoded_samples)]
    if samples[-1].t_ms != duration_ms:
        raise RouteTrajectoryError("trajectory duration does not match final sample")
    _validate_samples(samples)
    return DecodedTrajectory(session_id, samples)


def build_trajectory_control_frame(message_type: int, session_id: int) -> Frame:
    if message_type not in (TRAJ_START, TRAJ_CANCEL, TRAJ_STATUS_REQUEST):
        raise RouteTrajectoryError("invalid trajectory control message type")
    _check_int_range(int(session_id), 1, 0xFFFF, "session_id")
    return Frame(message_type, int(session_id).to_bytes(2, "little"))
