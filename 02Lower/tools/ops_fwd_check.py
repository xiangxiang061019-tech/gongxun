# -*- coding: utf-8 -*-
"""检查“OPS 报文经底盘串口转发”是否生效。

用法:
    python tools/ops_fwd_check.py --port COM12 [--seconds 6]

只看不发：统计 0x81 状态帧与 0x03 OPS 文本帧，并打印前若干行 OPS 原文。
判定标准：能看到 0x03 帧且内容是 X=.../STATE=... 即转发正常。
"""

from __future__ import annotations

import argparse
import importlib.util
import struct
import sys
import time
from pathlib import Path

BASE_DIR = Path(__file__).resolve().parent
VENDOR_DIR = BASE_DIR / "vendor"
if VENDOR_DIR.is_dir():
    sys.path.insert(0, str(VENDOR_DIR))

try:
    import serial
except ImportError:                       # pragma: no cover
    print("缺少 pyserial：请把 pyserial 放到 tools/vendor 或 pip install pyserial")
    raise SystemExit(2)


def _load(name, filename):
    spec = importlib.util.spec_from_file_location(name, BASE_DIR / filename)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


rk = _load("ops_fwd_check_rk", "rk_upper_gui.py")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM12")
    parser.add_argument("--baud", type=int, default=460800)
    parser.add_argument("--seconds", type=float, default=6.0)
    parser.add_argument("--send-status", action="store_true",
                        help="每秒透传一条 STATUS 命令，验证 OPS 是否还应答")
    args = parser.parse_args()

    with serial.Serial(args.port, args.baud, timeout=0.05, write_timeout=0.5) as port:
        frame_parser = rk.FrameParser()
        status_count = 0
        ops_count = 0
        ops_samples = []
        last_status = None
        timing = None
        seq = 0
        next_probe = time.monotonic() + 1.0
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline:
            now = time.monotonic()
            if args.send_status and now >= next_probe:
                frame = rk._build_frame(rk.MSG_OPS_CMD, seq, b"STATUS")
                seq = (seq + 1) & 0xFFFF
                port.write(frame)
                print("  -> 透传 STATUS")
                next_probe = now + 1.0
            chunk = port.read(256)
            if not chunk:
                continue
            for frame_type, payload in frame_parser.feed(chunk):
                if frame_type == rk.MSG_CHASSIS_STATUS:
                    status_count += 1
                    last_status = rk.parse_status(payload)
                elif frame_type == rk.MSG_OPS_TEXT:
                    ops_count += 1
                    if len(ops_samples) < 8:
                        ops_samples.append(payload.decode("ascii", "replace"))
                elif frame_type == 0x88 and len(payload) >= 50:
                    timing = (struct.unpack_from("<H", payload, 14)[0],
                              *struct.unpack_from("<II", payload, 42))

    print(f"状态帧 0x81: {status_count}    OPS 文本帧 0x03: {ops_count}"
          f"    CRC错: {frame_parser.crc_errors}")
    if last_status:
        print(f"  底盘 flags=0x{last_status['flags']:04X}"
              f"  ops_flags=0x{last_status.get('ops_flags', 0):02X}"
              f"  轮速反馈掩码=0x{last_status.get('actual_valid_mask', 0):04X}"
              f"  位置=({last_status.get('x_mm')}, {last_status.get('y_mm')})")
        print(f"  固件计数: 有效={last_status.get('valid')} 坏帧={last_status.get('bad')}"
              f"  回显序号={last_status.get('last_seq')}")
    for line in ops_samples:
        print("  OPS:", line)
    if timing and timing[1]:
        period_ms, iteration_us, missed = timing
        print(f"  底盘最长周期间隔 {period_ms} ms，单轮最长耗时 {iteration_us} µs，错过周期 {missed} 次")
    if ops_count == 0:
        print("未收到 0x03 帧：检查 OPS 是否已接到下位机 USART2 且固件为含转发的版本。")
        return 1
    print("OK：OPS 报文已能从底盘串口转发上来")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
