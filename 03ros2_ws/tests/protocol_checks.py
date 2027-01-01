"""Independent C encoders, incremental parsers, sequence handling and IDL layout."""

import ctypes as C
import hashlib
import json
import math
from pathlib import Path
import random
import struct
from zipfile import ZipFile

from r1_base.protocol import crc, pack, Frame, Stream, Window, HEADER, LAYOUT, LINK, SPEC, OPS, ops
from r1_base.link import Link, Rejected, bits
from r1_base.node import compile_request
from link_replay import lib, Plant

ROOT = Path(__file__).resolve().parents[1]
VECTORS = {
    "OPS_CTRL": (7, ops(1)),
    "CMD_ACK": (1, pack("CMD_ACK", 7, 48, 0, 3)),
    "ARM_CMD": (
        65535,
        pack(
            "ARM_CMD",
            2,
            0,
            15,
            0,
            10000,
            13800,
            1800,
            1200,
            3000,
            600,
            7200,
            12000,
            4000,
            1500,
            3000,
            800,
            4500,
            1000,
            2059,
            500,
            0,
        ),
    ),
    "TRAJ_SEG": (
        2,
        pack(
            "TRAJ_SEG",
            1,
            0,
            8,
            0,
            124,
            0.15,
            0.15,
            math.pi / 2,
            0.0,
            0.5,
            0.15,
            0.65,
            math.pi / 2,
            0.0,
            0.5,
            0.0,
            0.5,
            0.0,
            0.60,
            0.0,
            1.20,
            0.125,
            -0.125,
            15000,
            25000,
            400,
            1800,
        ),
    ),
}
U, H, B, I, P = C.c_uint, C.c_uint16, C.c_uint8, C.c_uint32, C.c_void_p
CALLBACK = C.CFUNCTYPE(None, U, B, H, P, H, I, B)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def manifests(peers=None):
    path = ROOT / "tests/fixtures"
    rows = json.loads((path / "peers.json").read_text("utf8"))
    for k, sha in rows.items():
        assert digest(path / k) == sha, k
    docs = {name: digest(ROOT / name) for name in ("protocol_v2.json", "r1_proto_v2.json")}
    external = {}
    if peers:
        assert len(peers) == 2
        for label, p in zip(("01OPS-V3.1", "F429-V6.2"), map(Path, peers)):
            # The local fixture directory names the wire family. Released
            # firmware archives are pinned to the exact tested revision.
            release = "F429-V6.2.2" if label == "F429-V6.2" else label
            folder = "App" if label == "01OPS-V3.1" else "02Lower"
            expected = {
                folder + "/" + k.split("/", 1)[1]: v
                for k, v in rows.items()
                if k.startswith(label + "/")
            }
            expected["protocol_v2.json"] = docs["protocol_v2.json"]
            if label == "F429-V6.2":
                expected.update(docs)
            if p.is_dir():
                for k, sha in expected.items():
                    assert digest(p / k) == sha, k
                external[release] = dict(checked=len(expected))
            else:
                with ZipFile(p) as z:
                    names = z.namelist()
                    for k, sha in expected.items():
                        key = release + "/" + k
                        assert (
                            names.count(key) == 1 and hashlib.sha256(z.read(key)).hexdigest() == sha
                        ), k
                external[release] = dict(checked=len(expected), sha256=digest(p))
    return dict(documents=docs, peer_sources=len(rows), external=external)


def corruptions(packet):
    for i in range(8 * len(packet)):
        bad = bytearray(packet)
        bad[i // 8] ^= 1 << (i % 8)
        yield bytes(bad)


def decoder(board):
    board.r1_encode.argtypes = [P, B, H, P, H]
    board.r1_encode.restype = H
    board.r1_feed.argtypes = [P, U, B, I, CALLBACK]
    board.r1_feed.restype = None
    board.Ops_pack.argtypes = [P, B, H, P]
    board.Ops_pack.restype = B
    board.board_decode.argtypes = [P, C.c_int, P]
    out = C.create_string_buffer(128)
    hits = []

    @CALLBACK
    def rx(port, kind, seq, p, n, ms, ok):
        if ok:
            hits.append((kind, seq, C.string_at(p, n)))

    def test(kind, seq, payload, expected):
        n = board.r1_encode(out, kind, seq, payload, len(payload))
        assert bytes(out[:n]) == expected
        hits.clear()
        parser = C.create_string_buffer(256)
        for b in expected:
            board.r1_feed(parser, 0, b, 123, rx)
        assert hits == [(kind, seq, payload)]

    return test, out


def ops_vectors(board, test, out):
    count = 0
    for key, info in OPS["golden_frames"].items():
        d = OPS["frames"][key]
        seq = info["seq"]
        values = [bytes.fromhex(v) if isinstance(v, str) else v for v in info["payload"]]
        payload = struct.pack(d["payload_struct"], *values)
        header = HEADER.pack(bytes.fromhex("a55a"), 2, d["type"], seq, len(payload))
        full = header + payload + struct.pack("<H", crc(header[2:] + payload))
        assert full.hex() == info["hex"] == SPEC["golden"][key]
        n = board.Ops_pack(out, d["type"], seq, payload)
        assert out[:n] == full
        test(d["type"], seq, payload, full)
        if key == "OPS_CMD":
            assert board.board_decode(full, len(full), out) == seq and out[:28] == payload == ops(1)
            for packet in corruptions(full):
                assert board.board_decode(packet, len(packet), out) < 0
                count += 1
    return count


def window_test(kind, payload):
    # Stream commands are not acknowledged. The local window is a reference
    # policy for accepted sequenced frames, not a reason to retransmit streams.
    f = Frame(kind, 65535, payload)
    w = Window()
    assert w.accept(f, 1) == "new"
    assert w.accept(f, 2) == "duplicate"
    assert w.accept(Frame(kind, 65535, payload[:-1] + bytes([payload[-1] ^ 1])), 3) == "conflict"
    assert w.accept(Frame(kind, 0, payload), 4) == "new"
    assert w.accept(Frame(kind, 65534, payload), 5) == "stale"
    for seq in range(1, 36):
        assert w.accept(Frame(kind, seq, payload), 6 + seq) == "new"
    assert len(w.items) == 32
    assert w.accept(f, 43) == "stale"
    assert w.accept(f, 600000041) == "new"


def rx_cases():
    stamp = 10**15
    uart = Link()

    def state(tick, seq, flags=0, schema=514):
        return Frame(
            "ROBOT_STATE",
            seq,
            pack("ROBOT_STATE", tick_ms=tick, pd1_seq=seq, sys_flags=flags, proto_schema=schema),
        ).encode()

    start = 0xFFFFFFF0
    uart.receive(state(start, 255, bits("PD1_SHORT")), stamp)
    assert not uart.events
    uart.receive(state(4, 0, bits("PD1_SHORT")), stamp + 20000000)
    uart.receive(state(4, 0, bits("PD1_SHORT")), stamp + 20000001)
    uart.receive(state(24, 0, bits("PD1_SHORT")), stamp + 40000000)
    assert len(uart.events) == 1 and uart.events[0][0] == "PD1_SHORT"
    assert uart.clock.tick_at(uart.clock.aligned_ns(7)) == 7
    uart.receive(state(44, 0, bits("PD1_LONG")), stamp + 60000000)
    uart.receive(state(64, 0, bits("PD1_LONG")), stamp + 80000000)
    assert len(uart.events) == 2 and uart.events[-1][0] == "PD1_LONG"
    uart.receive(state(84, 1, schema=512), stamp + 100000000)
    assert uart.error and uart.state["tick_ms"] == 64
    uart.receive(state(20, 1, bits("PD1_SHORT")), stamp + 800000000)
    assert uart.session and not uart.events and len(uart.history) == 1
    for code in range(10):

        def write(data):
            f = Stream().feed(data)[0]
            for key, req in ((31, f.seq), (f.kind, f.seq - 1), (f.kind, f.seq)):
                uart.receive(
                    Frame("CMD_ACK", 13, pack("CMD_ACK", req & 65535, key, code, -9)).encode()
                )

        uart = Link(writer=write)
        uart.seq = 65535
        try:
            assert uart.request("OPS_CTRL", ops(1)) == -9
            assert code == 0
        except Rejected as e:
            assert e.code == code and code and e.detail == -9
        assert uart.unmatched == 2 and not uart.pending and uart.seq == 0


def serial_conflict():
    with Plant(heartbeat=False) as p:
        p.step(416)
        p.link.seq = 65534
        cmd = pack("SYS_CTRL", cmd=4)
        assert p.link.request("SYS_CTRL", cmd) == 0
        p.link.seq = 65534
        assert p.link.request("SYS_CTRL", cmd) == 0
        p.link.seq = 65534
        try:
            p.link.request("SYS_CTRL", pack("SYS_CTRL", cmd=5))
        except Rejected as e:
            assert e.code == 9
        else:
            raise AssertionError("controller admitted conflicting sequence")
        assert p.link.request("SYS_CTRL", cmd) == 0 and p.link.seq == 0


def typed():
    root = ROOT / "03ros2_ws/src/r1_interfaces"
    for kind, name in (("ROBOT_STATE", "RobotState"), ("DIAG_SNAPSHOT", "DiagSnapshot")):
        assert [
            line.split()[1] for line in (root / f"msg/{name}.msg").read_text().splitlines()
        ] == [
            "received_ns",
            "seq",
            *LINK[kind]["fields"],
        ]
    tf = (0.15, 0.15, 1.57, 1.0, 1.0, 1.0, 0.0, 0.0, 0.0)
    sample = Frame("TRAJ_SEG", 2, VECTORS["TRAJ_SEG"][1]).fields()
    req = dict(zip(LINK["TRAJ_BEGIN"]["fields"][5:], (*tf, 1.0, 3.2)), token=124, timeout_ms=15000)
    for k in ("seg_flags", *LINK["TRAJ_SEG"]["fields"][5:]):
        req[k] = [sample[k]]
    parts = compile_request("TRAJ_UPLOAD", req)
    assert parts[1][1] == VECTORS["TRAJ_SEG"][1]
    assert (
        crc(parts[0][1] + parts[1][1])
        == Frame("TRAJ_COMMIT", 9, parts[2][1]).fields()["content_crc16"]
    )
    for name, key in [
        ("TRAJ_CTRL", "TrajCtrl"),
        ("ARM_CMD", "ArmCmd"),
        ("SERVO_CMD", "ServoCmd"),
        ("SYS_CTRL", "SysCtrl"),
    ]:
        keys = [
            row.split()[1]
            for row in (root / f"srv/{key}.srv").read_text().split("---")[0].splitlines()
        ]
        assert keys == [k for k in LINK[name]["fields"] if not k.startswith("res")]
        assert len(compile_request(name, dict.fromkeys(keys, 0))[0][1]) == LINK[name]["length"]


def run(peers=None):
    result = manifests(peers)
    board = lib()
    test, out = decoder(board)
    count = ops_vectors(board, test, out)
    rng = random.Random(0x201)
    assert crc(b"123456789") == 0x29B1
    packets = []
    for name, layout in LAYOUT.items():
        raw = bytearray(rng.randrange(0, 120) for _ in range(layout.size))
        if "sub" in LINK[name]:
            raw[0] = LINK[name]["sub"]
        seq, payload = VECTORS.get(name, (65535, bytes(raw)))
        f = Frame(name, seq, payload)
        assert pack(name, **f.fields()) == payload
        full = f.encode()
        if name in VECTORS:
            assert full.hex() == SPEC["golden"][name]
        test(f.kind, seq, payload, full)
        for cut in range(len(full) + 1):
            stream = Stream()
            assert stream.feed(b"junk\xa5" + full[:cut], 1) + stream.feed(full[cut:], 1000) == [f]
        window_test(name, payload)
        for bad in corruptions(full):
            assert not Stream().feed(bad)
            count += 1
        packets.append(f)
    stream = Stream()
    assert stream.feed(b"".join(p.encode() for p in packets)) == packets
    assert len({f.kind for f in packets}) == 10
    stream.feed(packets[-1].encode()[:8], 1)
    assert stream.feed(packets[0].encode(), 52000000) == packets[:1]
    rx_cases()
    serial_conflict()
    typed()
    return dict(
        **result,
        wire_types=10,
        layouts=len(LAYOUT),
        golden=7,
        one_bit_rejections=count,
        idl_mapping=True,
        pd1=True,
        cache_conflict_wrap=True,
        ack_codes=10,
    )
