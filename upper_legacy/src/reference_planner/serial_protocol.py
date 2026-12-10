from __future__ import annotations

from dataclasses import dataclass
from collections.abc import Callable

FRAME_HEAD = b"\xAA\x55"
FRAME_MIN_SIZE = 2 + 1 + 2 + 2


@dataclass(frozen=True)
class Frame:
    message_type: int
    payload: bytes


def crc16(data: bytes) -> int:
    value = 0xFFFF
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ 0xA001 if value & 1 else value >> 1
    return value & 0xFFFF


def encode_frame(message_type: int, payload: bytes = b"") -> bytes:
    if not 0 <= message_type <= 0xFF:
        raise ValueError("message type must fit in uint8")
    if len(payload) > 0xFFFF:
        raise ValueError("payload is too large")
    body = bytes((message_type,)) + len(payload).to_bytes(2, "little") + payload
    checksum = crc16(body).to_bytes(2, "little")
    return FRAME_HEAD + body + checksum


def decode_frames(
    buffer: bytearray,
    *,
    text_callback: Callable[[bytes], None] | None = None,
    max_payload_length: int = 0xFFFF,
) -> list[Frame]:
    """Decode binary frames, optionally forwarding only out-of-frame bytes.

    A trailing AA is retained across reads so a split AA/55 header is safe.
    UART1 firmware sends payloads of at most 192 bytes; the transport supplies
    that limit to avoid getting stuck behind a damaged length field.
    """
    frames: list[Frame] = []
    while True:
        head_index = buffer.find(FRAME_HEAD)
        if head_index < 0:
            count = len(buffer) - (1 if buffer.endswith(FRAME_HEAD[:1]) else 0)
            if count and text_callback is not None:
                text_callback(bytes(buffer[:count]))
            del buffer[:count]
            break
        if head_index:
            if text_callback is not None:
                text_callback(bytes(buffer[:head_index]))
            del buffer[:head_index]
        if len(buffer) < FRAME_MIN_SIZE:
            break
        payload_length = int.from_bytes(buffer[3:5], "little")
        if payload_length > max_payload_length:
            # Reject the whole binary header, not just AA/55. Otherwise length
            # bytes contaminate the next text line and can hide a real error.
            del buffer[:5]
            continue
        frame_length = 2 + 1 + 2 + payload_length + 2
        if len(buffer) < frame_length:
            break
        body = bytes(buffer[2:5 + payload_length])
        received_crc = int.from_bytes(buffer[5 + payload_length:frame_length], "little")
        if crc16(body) != received_crc:
            # Rejected binary payload must never be displayed as a log. Keep
            # resynchronizing at a nested header if length itself was damaged.
            next_head = buffer.find(FRAME_HEAD, 2)
            discard = min(frame_length, next_head) if next_head >= 0 else frame_length
            del buffer[:discard]
            continue
        frames.append(Frame(body[0], body[3:]))
        del buffer[:frame_length]
    return frames
