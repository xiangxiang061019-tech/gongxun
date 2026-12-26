"""V2 motion segments. The base serial timer is the only writer to the MCU."""
from collections import deque
import math
import struct

from .rk_protocol import (
    SEG_BEGIN, SEG_PART, SEG_COMMIT, SEG_START, SEG_PULSE,
    NAV_STATE_READY, NAV_STATE_RUNNING, NAV_STATE_DONE,
    build_frame, crc16_ccitt,
)

REPORT = struct.Struct("<IIBBBB13fHH")
VERSION = 2
MAX_PARTS = 24


def upload_frames(req, base):
    """Keep signed sweeps (including +/- pi) and full float precision at junctions."""
    if not 1 <= len(req.parts) <= MAX_PARTS or not req.token or not 100 <= req.timeout_ms <= 600000:
        raise ValueError("运动段数量、编号或超时无效")
    values = (*req.map_from_odom, base.ops_x_sign, base.ops_y_sign, base.ops_yaw_sign,
              math.radians(base.ops_yaw_offset_deg), base.odom_x_offset_m, base.odom_y_offset_m,
              base.command_y_sign, base.command_yaw_sign, base.max_vx_m_s, base.max_vy_m_s,
              base.max_wz_rad_s)
    if not all(math.isfinite(x) and abs(x) <= 20 for x in values):
        raise ValueError("无效的定位变换或底盘增益")
    if not (base.command_y_sign == -1.45 and base.command_yaw_sign == .78 and
            0 < base.max_vx_m_s <= 1.00 and 0 < base.max_vy_m_s <= .50 and
            0 < base.max_wz_rad_s <= 3.20):
        raise ValueError("F429 运动段轴限值或增益不匹配")
    begin = struct.pack("<IBBI14f", req.token, VERSION, len(req.parts), req.timeout_ms, *values)
    content = bytearray(begin)
    frames = [build_frame(SEG_BEGIN, 0, begin)]
    for index, seg in enumerate(req.parts):
        values = (*seg.start, *seg.end, seg.initial, seg.peak, seg.final_speed,
                  seg.acceleration, seg.sweep)
        if seg.kind not in range(6) or not all(math.isfinite(x) and abs(x) <= 10 for x in values):
            raise ValueError(f"运动段 {index} 不合法")
        # MotionSegment data may already be rounded to IEEE binary32.
        rate = 3.20 if seg.kind == 3 else 1.00
        accel = 6.00 if seg.kind == 3 else 2.00
        if not (0 < seg.peak <= struct.unpack("<f",struct.pack("<f",rate))[0] and
                0 < seg.acceleration <= accel and 0 <= seg.initial <= seg.peak
                and 0 <= seg.final_speed <= seg.peak):
            raise ValueError(f"运动段 {index} 超出 F429 速度或加速度包络")
        payload = struct.pack("<IBB11f", req.token, index, seg.kind, *values)
        content.extend(payload)
        frames.append(build_frame(SEG_PART, 0, payload))
    commit = struct.pack("<IH", req.token, crc16_ccitt(content))
    frames.append(build_frame(SEG_COMMIT, 0, commit))
    return frames


def parse_report(payload, message_type):
    if len(payload) != REPORT.size:
        return None
    token, tick, state, error, index, count, *v = REPORT.unpack(payload)
    if (not token or not 1 <= state <= 6 or not 0 <= index < count <= MAX_PARTS
            or not all(map(math.isfinite, v))):
        return None
    return message_type(token=token, tick_ms=tick, state=state, error=error,
                        index=index, count=count, progress=v[0], cross_track=v[1],
                        heading_error=v[2], pose=v[3:6], velocity=v[6:9], command=v[9:12],
                        predicted_cross=v[12], limit_flags=v[13], ops_age_ms=v[14])


class SegmentSession:
    """One route at a time. Only mission pulses can renew a running lease."""

    def __init__(self, req, now):
        self.token = req.token
        self.count = len(req.parts)
        self.last_request = now
        self.ready = False
        self.started = False
        self.last_tick = None
        self.sent = deque(maxlen=32)

    def transmitted(self, frame):
        # The serializer assigns sequence numbers in actual wire order.
        if (SEG_BEGIN <= frame[3] <= SEG_PULSE and
                int.from_bytes(frame[8:12], 'little') == self.token):
            self.sent.append((int.from_bytes(frame[4:6], 'little'), frame[3]))

    def rejection(self, payload):
        if len(payload) != 4:
            return 0
        sequence, op, code = struct.unpack('<HBB', payload)
        return code if (sequence, op) in self.sent else 0

    def report(self, msg):
        if msg.token != self.token or msg.count != self.count:
            return False
        if msg.state in (NAV_STATE_RUNNING, NAV_STATE_DONE) and not self.started:
            return False
        if (msg.state < NAV_STATE_DONE and self.last_tick is not None
                and not 0 < (msg.tick_ms-self.last_tick) % (1 << 32) < 1 << 31):
            return False
        if msg.state == NAV_STATE_READY:
            self.ready = True
        self.last_tick = msg.tick_ms
        return True

    def control(self, req, now):
        if req.token != self.token or now-self.last_request > .18:
            return None
        if req.action == req.START and self.ready and not self.started:
            self.started = True
            op = SEG_START
        elif req.action == req.PULSE:
            self.last_request = now
            if not self.started:
                return None
            op = SEG_PULSE
        else:
            return None
        self.last_request = now
        return build_frame(op, 0, struct.pack("<I", self.token))
