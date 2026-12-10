"""Read-only RK serial probe for USART1 / UART4 bring-up."""
from __future__ import annotations

import argparse
import collections
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
VENDOR = ROOT / 'src/vendor'
for path in (ROOT / 'src', VENDOR, ROOT / '_packages'):
    if path.is_dir() and str(path) not in sys.path:
        sys.path.insert(0, str(path))

import serial  # noqa: E402
from rk import rk_protocol as R  # noqa: E402


def main(argv=None):
    parser = argparse.ArgumentParser(description='Read-only RK UART probe')
    parser.add_argument('port')
    parser.add_argument('--baud', type=int, default=460800)
    parser.add_argument('--seconds', type=float, default=2.0)
    args = parser.parse_args(argv)

    frames = R.FrameParser()
    counts = collections.Counter()
    samples = {}
    latest = {}
    total = 0
    with serial.Serial(args.port, args.baud, timeout=0.10) as port:
        deadline = time.monotonic() + max(0.2, args.seconds)
        while time.monotonic() < deadline:
            raw = port.read(4096)
            if not raw:
                continue
            total += len(raw)
            for op, payload, sequence in frames.feed(raw, include_seq=True):
                counts[op] += 1
                samples.setdefault(f'0x{op:02X}', {
                    'length': len(payload),
                    'sequence': sequence,
                })
                if op == R.MSG_CHASSIS_STATUS:
                    parsed = R.parse_chassis_status(payload)
                    if parsed:
                        latest['chassis'] = parsed
                elif op == R.MSG_DIAG_STATUS:
                    parsed = R.parse_diag_status(payload)
                    if parsed:
                        latest['diag'] = parsed

    result = {
        'ok': sum(counts.values()) > 0,
        'port': args.port,
        'baud': args.baud,
        'bytes': total,
        'frames': sum(counts.values()),
        'types': {f'0x{op:02X}': count
                  for op, count in sorted(counts.items())},
        'samples': samples,
        'latest': latest,
        'crc_errors': frames.crc_errors,
        'bad_versions': frames.bad_versions,
    }
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0 if result['ok'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
