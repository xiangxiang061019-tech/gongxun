"""The same wire description is installed into share/r1_base by setup.py."""

from __future__ import annotations

import binascii
from collections import OrderedDict
from dataclasses import dataclass
import json
import math
from pathlib import Path
import struct
import time


def manifest(filename):
    path = Path(__file__).resolve().parents[4] / filename
    if not path.is_file():
        from ament_index_python.packages import get_package_share_directory

        path = Path(get_package_share_directory("r1_base")) / filename
    return json.loads(path.read_text("utf8"))


SPEC = manifest("r1_proto_v2.json")
OPS = manifest("protocol_v2.json")
if (
    OPS["name"] != "OPS-LINK"
    or OPS["version"] != SPEC["version"]
    or bytes(OPS["header"]["sync"]).hex() != SPEC["sof"]
    or OPS["header"]["struct"] != SPEC["header"]
    or OPS["transport"]["baud_bps"] != SPEC["baud"]
    or OPS["flags"] != {k: 1 << i for i, k in enumerate(SPEC["ops_flags"])}
    or set(OPS["frames"]) != set(SPEC["links"]["OPS-LINK"])
):
    raise RuntimeError("OPS-LINK header or flag mismatch")
for _kind, _def in OPS["frames"].items():
    _spec = SPEC["links"]["OPS-LINK"][_kind]
    if (_def["type"], _def["payload_struct"], _def["payload_bytes"]) != (
        _spec["type"],
        _spec["format"],
        _spec["length"],
    ) or SPEC["golden"][_kind] != OPS["golden_frames"][_kind]["hex"]:
        raise RuntimeError("OPS-LINK payload mismatch")
SOF = bytes.fromhex(SPEC["sof"])
HEADER = struct.Struct(SPEC["header"])
VERSION = SPEC["version"]
LINK = SPEC["links"]["R1-LINK"]
KINDS = {(d["type"], d.get("sub")): name for name, d in LINK.items()}
LAYOUT = {k: struct.Struct(v["format"]) for k, v in LINK.items()}
LENGTHS = {(d["type"], d["length"]) for d in LINK.values()}
ACK = SPEC["ack_codes"]
if (
    SOF != b"\xa5\x5a"
    or VERSION != 2
    or HEADER.size != 8
    or len(KINDS) != 12
    or len({t for t, _ in KINDS}) != 10
    or SPEC["schema"] != 514
    or LAYOUT["TRAJ_SEG"].size != 88
    or LAYOUT["DIAG_SNAPSHOT"].size != 68
    or any(
        s.size != LINK[k]["length"]
        or not s.format.startswith("<")
        or len(s.unpack(bytes(s.size))) != len(LINK[k]["fields"])
        for k, s in LAYOUT.items()
    )
):
    raise RuntimeError("inconsistent R1-LINK v2 schema")


def crc(data):
    return binascii.crc_hqx(data, 65535)


def pack(name, *values, **fields):
    """Construct a payload. Reject misspelled fields and nonfinite binary32."""
    d = LINK[name]
    if fields:
        if values or set(fields) - set(d["fields"]):
            raise ValueError(f"unknown {name} field")
        values = tuple(fields.get(k, bytes(24) if k == "arg" else 0) for k in d["fields"])
    if any(isinstance(x, float) and not math.isfinite(x) for x in values):
        raise ValueError("nonfinite payload")
    if name == "OPS_CTRL" and len(values[-1]) != 24:
        raise ValueError("OPS argument size")
    if "sub" in d and values[0] != d["sub"]:
        raise ValueError("trajectory subcommand")
    return LAYOUT[name].pack(*values)


@dataclass(frozen=True)
class Frame:
    name: str
    seq: int
    payload: bytes

    @property
    def kind(self):
        return LINK[self.name]["type"]

    def fields(self):
        return dict(zip(LINK[self.name]["fields"], LAYOUT[self.name].unpack(self.payload)))

    def encode(self):
        d = LINK[self.name]
        if len(self.payload) != d["length"] or ("sub" in d and self.payload[0] != d["sub"]):
            raise ValueError("payload type/length")
        body = HEADER.pack(SOF, VERSION, self.kind, self.seq, len(self.payload)) + self.payload
        return body + struct.pack("<H", crc(body[2:]))


class Stream:
    """Incremental, bounded resynchronization. Do not resync inside a valid payload."""

    def __init__(self):
        self.buffer = bytearray()
        self.bad_crc = self.bad_length = self.discarded = 0
        self.last_ns = 0

    def feed(self, data, now_ns=None):
        now = time.monotonic_ns() if now_ns is None else now_ns
        if now - self.last_ns > 50_000_000 and self.buffer:
            self.discarded += len(self.buffer)
            self.buffer.clear()
        self.last_ns = now
        buf = self.buffer
        buf.extend(data)
        frames = []
        while len(buf) >= 2:
            at = buf.find(SOF)
            if at < 0:
                at = len(buf) - (buf[-1] == SOF[0])
            if at:
                self.discarded += at
                del buf[:at]
            if len(buf) < 8:
                break
            _, ver, kind, seq, n = HEADER.unpack_from(buf)
            if ver != VERSION or (kind, n) not in LENGTHS:
                self.bad_length += 1
                del buf[0]
                continue
            if len(buf) < n + 10:
                break
            if crc(buf[2 : 8 + n]) != int.from_bytes(buf[8 + n : 10 + n], "little"):
                self.bad_crc += 1
                del buf[0]
                continue
            name = KINDS.get((kind, buf[8] if kind == 17 else None))
            if name and LINK[name]["length"] == n:
                frames.append(Frame(name, seq, bytes(buf[8 : 8 + n])))
            else:
                self.bad_length += 1
            del buf[: n + 10]
        return frames


def forward(current, last, bits=16):
    return 0 < ((current - last) & ((1 << bits) - 1)) < (1 << (bits - 1))


class Window:
    """One 32-entry reception window per logical sequence source."""

    def __init__(self):
        self.items = OrderedDict()
        self.head = None

    def accept(self, f, now_ns):
        while self.items and now_ns - next(iter(self.items.values()))[0] >= 600_000_000:
            self.items.popitem(last=False)
        old = self.items.get(f.seq)
        if old:
            return "duplicate" if old[1] == f else "conflict"
        if self.items and not forward(f.seq, self.head):
            return "stale"
        self.head = f.seq
        self.items[f.seq] = now_ns, f
        if len(self.items) > 32:
            self.items.popitem(last=False)
        return "new"


def ops(cmd, *, scale_x=1.0, scale_y=1.0, yaw_offset=0.0, pose=(0, 0, 0), cal=(), save=False):
    if cmd not in range(1, 7) or (save and cmd != 3):
        raise ValueError("OPS command")
    arg = bytes(24)
    if cmd == 6:
        if not all(0.90 <= x <= 1.10 for x in (scale_x, scale_y)):
            raise ValueError("OPS 双轴倍率应在 0.90 至 1.10 内")
        if not math.isfinite(yaw_offset) or abs(yaw_offset) > math.radians(8.0):
            raise ValueError("OPS 安装偏角超出范围")
        arg = struct.pack("<3f12x", scale_x, scale_y, yaw_offset)
    if cmd == 2:
        arg = struct.pack("<3i12x", *pose)
    if cmd == 3:
        if len(cal) != 6 or not all(map(math.isfinite, cal)):
            raise ValueError("OPS calibration")
        arg = struct.pack("<6f", *cal)
    return pack("OPS_CTRL", cmd, int(save), 0, arg)


TRAJ_FLAG_FAST_DOCK = 1
ARM_ARCH_WAIT_TRAY = 16


def bundle(token, timeout_ms, transform, segments, max_v=1.0, max_w=3.2, *, flags=0):
    """Return payloads in transaction order. CRC covers BEGIN and all SEGs."""
    if not 1 <= len(segments) <= 24 or not token or len(transform) != 9:
        raise ValueError("invalid upload dimensions")
    if type(flags) is not int or flags & ~TRAJ_FLAG_FAST_DOCK:
        raise ValueError("TRAJ_BEGIN flags")
    first = pack("TRAJ_BEGIN", 0, len(segments), flags, token, timeout_ms, *transform, max_v, max_w)
    parts = [("TRAJ_BEGIN", first)]
    for idx, (flags, *profile) in enumerate(segments):
        parts.append(("TRAJ_SEG", pack("TRAJ_SEG", 1, idx, flags, 0, token, *profile)))
    parts.append(
        ("TRAJ_COMMIT", pack("TRAJ_COMMIT", 2, 0, crc(b"".join(p for _, p in parts)), token))
    )
    return parts
