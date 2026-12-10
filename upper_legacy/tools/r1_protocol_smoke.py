#!/usr/bin/env python3
"""R1 UART smoke test for the existing A5/5A RK chassis protocol.

The tool is intentionally headless and uses only rk_protocol plus pyserial.
By default it listens without sending commands.  ``--send-zero`` sends a
disabled, zero-speed 0x01 heartbeat, which exercises the link without enabling
the chassis.
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / 'src'
VENDOR = SRC / 'vendor'
for path in (SRC, VENDOR):
    if path.is_dir() and str(path) not in sys.path:
        sys.path.insert(0, str(path))

from rk.rk_protocol import FrameParser, build_velocity_frame  # noqa: E402

MSG_CHASSIS_STATUS = 0x81
MSG_NAV_STATUS = 0x8B
MSG_OPS_TEXT = 0x03
TYPE_NAMES = {
    MSG_CHASSIS_STATUS: '0x81 chassis',
    MSG_NAV_STATUS: '0x8B nav',
    MSG_OPS_TEXT: '0x03 OPS',
    0x86: '0x86 arm',
    0x87: '0x87 gripper',
    0x88: '0x88 diagnostics',
}


def status_summary(payload: bytes) -> str:
    if len(payload) < 28:
        return ''
    uptime_ms = int.from_bytes(payload[0:4], 'little')
    flags = int.from_bytes(payload[12:14], 'little')
    parts = ['uptime=%.1fs' % (uptime_ms / 1000.0),
             'flags=0x%04X' % flags,
             'frames=%d' % int.from_bytes(payload[16:20], 'little'),
             'bad=%d' % int.from_bytes(payload[20:24], 'little')]
    if len(payload) >= 46:
        x = int.from_bytes(payload[38:42], 'little', signed=True)
        y = int.from_bytes(payload[42:46], 'little', signed=True)
        parts.extend(('x=%dmm' % x, 'y=%dmm' % y))
    if len(payload) >= 53:
        yaw = int.from_bytes(payload[49:53], 'little', signed=True) / 1000.0
        parts.append('yaw=%.2fdeg' % yaw)
    if len(payload) >= 48:
        parts.append('ops=0x%02X' % payload[47])
    return ' '.join(parts)


def selftest() -> int:
    frame = build_velocity_frame(0x1234, 0, 0, 0, False, False)
    parser = FrameParser()
    parsed = parser.feed(frame, include_seq=True)
    assert len(parsed) == 1
    msg_type, payload, seq = parsed[0]
    assert msg_type == 0x01 and len(payload) == 16 and seq == 0x1234
    assert parser.crc_errors == 0 and parser.bad_versions == 0
    print('PASS RK A5/5A frame + CRC + parser selftest')
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description='R1 chassis protocol smoke test')
    ap.add_argument('--port', default='/dev/ttyS7')
    ap.add_argument('--baud', type=int, default=460800)
    ap.add_argument('--seconds', type=float, default=5.0)
    ap.add_argument('--max-print', type=int, default=12,
                    help='maximum valid frames to print')
    ap.add_argument('--send-zero', action='store_true',
                    help='send disabled zero-speed 0x01 heartbeat at 20 Hz')
    ap.add_argument('--selftest', action='store_true')
    args = ap.parse_args(argv)
    if args.selftest:
        return selftest()

    try:
        import serial
    except ImportError:
        print('ERROR: pyserial unavailable', file=sys.stderr)
        return 2

    try:
        port = serial.Serial(args.port, args.baud, timeout=0, write_timeout=0.5)
    except Exception as exc:
        print('ERROR: open %s: %s' % (args.port, exc), file=sys.stderr)
        return 2

    parser = FrameParser()
    sequence = 0
    deadline = time.monotonic() + max(0.1, args.seconds)
    next_send = time.monotonic()
    got_link_frame = False
    frames = 0
    printed = 0
    print('OPEN %s %d 8N1 mode=%s'
          % (args.port, args.baud, 'listen+zero' if args.send_zero else 'listen'))
    try:
        if hasattr(port, 'reset_input_buffer'):
            port.reset_input_buffer()
        while time.monotonic() < deadline:
            now = time.monotonic()
            if args.send_zero and now >= next_send:
                frame = build_velocity_frame(sequence, 0, 0, 0, False, False)
                sequence = (sequence + 1) & 0xFFFF
                port.write(frame)
                next_send = now + 0.05
            waiting = port.in_waiting
            data = port.read(waiting) if waiting else b''
            for msg_type, payload, seq in parser.feed(data, include_seq=True):
                frames += 1
                name = TYPE_NAMES.get(msg_type, '0x%02X' % msg_type)
                extra = status_summary(payload) if msg_type == MSG_CHASSIS_STATUS else ''
                if printed < max(0, args.max_print):
                    print('RX %-14s seq=%5d len=%3d %s'
                          % (name, seq, len(payload), extra))
                    printed += 1
                if msg_type in (MSG_CHASSIS_STATUS, MSG_NAV_STATUS):
                    got_link_frame = True
            if not data:
                time.sleep(0.005)
    finally:
        if args.send_zero:
            try:
                port.write(build_velocity_frame(sequence, 0, 0, 0, False, False))
                port.flush()
            except Exception:
                pass
        port.close()

    print('RESULT frames=%d crc_errors=%d bad_versions=%d link=%s'
          % (frames, parser.crc_errors, parser.bad_versions,
             'OK' if got_link_frame else 'NO_VALID_STATUS'))
    return 0 if got_link_frame else 1


if __name__ == '__main__':
    raise SystemExit(main())
