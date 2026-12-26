"""Transport invariants. These tests require neither ROS nor a serial port."""
from types import SimpleNamespace as NS
import math
import struct

import pytest

from r1_base import rk_protocol as wire
from r1_base.segment_link import REPORT, SegmentSession, parse_report, upload_frames
from r1_base.serial_tx import SerialTx


def request():
    part = NS(kind=3, start=(1., 2., 0.), end=(1., 2., -math.pi), initial=0.,
              peak=1.2, final_speed=0., acceleration=2.2, sweep=-math.pi)
    return NS(parts=[part], token=4097, timeout_ms=30000, map_from_odom=(1., 2., .03),
              action=2, START=2, PULSE=3)


def config():
    return NS(ops_x_sign=-1., ops_y_sign=-1., ops_yaw_sign=1., ops_yaw_offset_deg=90.,
              odom_x_offset_m=0., odom_y_offset_m=0., command_y_sign=-1.45,
              command_yaw_sign=.78, max_vx_m_s=.6, max_vy_m_s=.5, max_wz_rad_s=2.7)


def test_route_crc_signed_sweep_and_capacity():
    req = request()
    frames = upload_frames(req, config())
    parsed = wire.FrameParser().feed(b''.join(frames))
    assert [op for op, _, _ in parsed] == [0x48, 0x49, 0x4a]
    first, part, commit = [row[1] for row in parsed]
    assert len(first) == 66 and len(part) == 50
    assert struct.unpack_from('<f', part, 46)[0] == pytest.approx(-math.pi)
    assert struct.unpack('<IH', commit) == (req.token, wire.crc16_ccitt(first+part))
    req.parts *= 24
    assert len(upload_frames(req, config())) == 26
    req.parts.append(req.parts[0])
    with pytest.raises(ValueError):
        upload_frames(req, config())


def test_f429_limits_accept_binary32_endpoints_and_reject_overflow():
    req, base = request(), config()
    base.max_vx_m_s, base.max_wz_rad_s = 1., 3.2
    req.parts[0].peak = struct.unpack('<f', struct.pack('<f', 3.2))[0]
    req.parts[0].acceleration = 6.
    assert len(upload_frames(req, base)) == 3
    for name, value in (('peak', 3.201), ('acceleration', 6.001)):
        orig = getattr(req.parts[0], name)
        setattr(req.parts[0], name, value)
        with pytest.raises(ValueError):
            upload_frames(req, base)
        setattr(req.parts[0], name, orig)
    for name, value in (('command_y_sign', 1.45), ('command_yaw_sign', 1.),
                        ('max_vx_m_s', 1.001), ('max_wz_rad_s', 3.21)):
        bad = config()
        setattr(bad, name, value)
        with pytest.raises(ValueError):
            upload_frames(req, bad)


def test_stop_drops_queued_route_and_preserves_arm():
    tx, req = SerialTx(), request()
    for frame in upload_frames(req, config()):
        assert tx.put_request(frame)
    assert tx.put_request(wire.build_frame(5, 0, bytes(16)))
    tx.put_stop(wire.build_velocity_frame(0, 0, 0, 0, False))
    output = bytearray()
    while tx.pump(lambda buf: output.extend(buf) or len(buf), 2.):
        pass
    assert [op for op, _, _ in wire.FrameParser().feed(output)] == [1, 5]


def test_session_does_not_restart_or_accept_another_owner():
    req = request()
    session = SegmentSession(req, 0.)
    assert session.control(req, .01) is None
    report = NS(count=1, tick_ms=0xfffffffe, state=2, token=888)
    assert not session.report(report)
    report.token = req.token
    assert session.report(report)
    assert not session.report(report)
    assert session.control(req, .02)[3] == wire.SEG_START
    assert session.control(req, .03) is None
    report.state, report.tick_ms = 3, 20
    assert session.report(report)
    report.tick_ms = 19
    assert not session.report(report)
    req.action = 3
    assert session.control(req, .04)[3] == wire.SEG_PULSE
    assert session.control(req, .23) is None
    assert session.last_request == .04


def test_only_the_current_wire_sequence_can_reject_an_upload():
    req, tx = request(), SerialTx()
    tx.sequence = 65535
    session = SegmentSession(req, 0.)
    tx.put_request(upload_frames(req, config())[0])
    assert tx.pump(len, 0.)
    session.transmitted(tx.last_frame)
    assert session.rejection(struct.pack('<HBB', 0, 0x48, 1)) == 0
    assert session.rejection(struct.pack('<HBB', 65535, 0x49, 1)) == 0
    assert session.rejection(struct.pack('<HBB', 65535, 0x48, 10)) == 10


def test_report_validity_and_diagnostics():
    def packet(index=0, cte=.001):
        return REPORT.pack(3, 10, 3, 0, index, 1, .1, cte, .01,
                           *range(9), .002, 12, 9)
    msg = parse_report(packet(), NS)
    assert msg.velocity == [3., 4., 5.] and msg.command == [6., 7., 8.]
    assert msg.predicted_cross == pytest.approx(.002)
    assert msg.limit_flags == 12 and msg.ops_age_ms == 9
    for bad in [packet(index=1), packet(cte=math.nan), packet()[:-1]]:
        assert parse_report(bad, NS) is None
