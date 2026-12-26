"""Bounded transmit buffer for the RK serial connection."""

from collections import deque

from .rk_protocol import (CRC_LEN, HEADER_LEN, NAV_CMD_ALIGN, NAV_CMD_START,
                          SEG_BEGIN, SEG_PULSE, build_frame)


class SerialTx:
    """Keep recent velocity and finish any frame whose bytes are on the wire.

    The bridge serializes access to this object. Sequence numbers are assigned
    in wire order, including when a stop overtakes a queued request.
    """

    def __init__(self, capacity: int = 32):
        self.capacity = capacity
        self.requests: deque[bytes] = deque()
        self.velocity: tuple[bytes, float] | None = None
        self.stop: tuple[bytes, bool] | None = None
        self.active: bytes | None = None
        self.offset = 0
        self.started_at = 0.0
        self.sequence = 0
        self.last_sent: int | None = None
        self.last_frame = None
        self.drops = 0
        self.short_writes = 0
        self.would_block = 0

    def reset(self) -> None:
        self.requests.clear()
        self.velocity = self.stop = self.active = None
        self.offset = 0
        self.last_sent = None
        self.last_frame = None

    def put_request(self, frame: bytes) -> bool:
        if len(self.requests) >= self.capacity:
            self.drops += 1
            return False
        self.requests.append(frame)
        return True

    def put_velocity(self, frame: bytes, expires_at: float) -> None:
        self.velocity = (frame, expires_at)

    def put_stop(self, frame: bytes, emergency: bool = False) -> None:
        self.velocity = None
        if emergency:
            self.requests.clear()
        elif self.requests:
            self.requests = deque(
                frame for frame in self.requests
                if not NAV_CMD_ALIGN <= frame[3] <= NAV_CMD_START
                and not SEG_BEGIN <= frame[3] <= SEG_PULSE
            )
        if self.stop is None or emergency or not self.stop[1]:
            self.stop = (frame, emergency)

    def pump(self, write, now: float) -> bool:
        """Try one write. Return true when a complete frame was sent."""
        if self.active is not None:
            # The MCU discards incomplete frames after 50 ms. Do not resume a
            # truncated frame near or beyond that deadline.
            if now - self.started_at >= 0.04:
                raise TimeoutError("partial RK frame could not finish in 40 ms")
            frame = self.active
            source = None
        else:
            if self.velocity is not None and now >= self.velocity[1]:
                self.velocity = None
            if self.stop is not None:
                candidate, source = self.stop[0], "stop"
            elif self.velocity is not None:
                candidate, source = self.velocity[0], "velocity"
            elif self.requests:
                candidate, source = self.requests[0], "request"
            else:
                return False
            frame = build_frame(
                candidate[3], self.sequence, candidate[HEADER_LEN:-CRC_LEN]
            )
        try:
            written = write(frame[self.offset:])
        except BlockingIOError:
            self.would_block += 1
            return False
        if written == 0:
            self.would_block += 1
            return False

        if source == "stop":
            self.stop = None
        elif source == "velocity":
            self.velocity = None
        elif source == "request":
            self.requests.popleft()
        if source is not None:
            self.started_at = now
        self.offset += written
        if self.offset < len(frame):
            self.active = frame
            self.short_writes += 1
            return False
        self.active = None
        self.offset = 0
        self.last_sent = self.sequence
        self.last_frame = frame
        self.sequence = (self.sequence + 1) & 0xFFFF
        return True
