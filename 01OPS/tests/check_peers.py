"""Optional integration replay. Only local project sources are used.

Supply F429-V6 and RK3588-V3 directories. The default release check does not
need either checkout. GCC products stay in a private temporary directory.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import runpy
import subprocess
import sys
import tempfile
import uuid

sys.dont_write_bytecode = True
from rebuild import ROOT, require, sha, source_hash, source_inputs

PEER_FILES = ("rk/rk_protocol.c", "ops/ops_link.c", "include/ops/ops_link.h",
              "include/rk/rk_link.h", "include/rk/rk_protocol.h", "include/config/config_app.h")
RK_MODULE = "03ros2_ws/src/r1_base/r1_base/protocol.py"


def read(path):
    return json.loads(path.read_bytes())


def check_schema(single, multi):
    a, b = read(single), read(multi)
    require(a["name"] == "OPS-LINK" and a["version"] == b["version"] == 2 and
            a["endianness"] == b["byte_order"] == "little" and
            a["transport"]["baud_bps"] == b["baud"] == 460800 and b["uart"] == "8N1" and
            bytes(a["header"]["sync"]).hex() == b["sof"] and
            a["header"]["struct"] == b["header"], "wire format disagreement")
    for name in ("name", "poly", "init", "xorout", "refin", "refout"):
        require(a["crc"][name] == b["crc"][name], "CRC "+name)
    require(a["crc"]["struct"] == b["crc"]["format"] and b["crc"]["coverage"] == "ver..payload",
            "CRC convention")
    require(a["flags"] == {name: 1 << i for i, name in enumerate(b["ops_flags"])} and
            a["commands"] == b["commands"]["OPS_CMD"], "flags/commands")
    link = b["links"][a["name"]]
    require(set(a["frames"]) == set(link), "frame types")
    for name, info in a["frames"].items():
        f = link[name]
        fields = [x["name"] for x in info["fields"]]
        if fields[-1] == "cal":
            fields = fields[:-1]+a["cal"]["fields"]
        require((info["type"], info["payload_struct"], info["payload_bytes"], fields) ==
                (f["type"], f["format"], f["length"], f["fields"]), name+" layout")
        require(a["golden_frames"][name]["hex"] == b["golden"][name], name+" golden")
    require(a["transport"]["pose_hz"] == link["OPS_POSE"]["hz"] == 100, "rate")
    require(link["OPS_CMD"]["format"] == b["links"]["R1-LINK"]["OPS_CTRL"]["format"], "forwarding")


def evidence(f429, rk, cc, temp):
    single = ROOT/"protocol_v2.json"
    public = rk/"r1_proto_v2.json"
    peer = f429/"02Lower/APP"
    require(single.read_bytes() == (f429/"protocol_v2.json").read_bytes() ==
            (rk/"protocol_v2.json").read_bytes(), "OPS JSON bytes differ")
    require(public.read_bytes() == (f429/"r1_proto_v2.json").read_bytes(), "common R1 JSON bytes differ")
    check_schema(single, public)
    files = {"F429-V6/02Lower/APP/"+p: peer/p for p in PEER_FILES}
    files["RK3588-V3/"+RK_MODULE] = rk/RK_MODULE
    hashes = {k: sha(v) for k, v in files.items()}
    runtime = runpy.run_path(str(rk/RK_MODULE))
    commands = [5, 2, 1, 3, 5, 4]
    stream = b""
    for i, cmd in enumerate(commands):
        args = runtime["ops"](cmd, pose=(12345, -6789, 450123), save=cmd == 3,
                              cal=(1, 1, 0.7853982, 2.3561945, 0.125, -0.0625))
        frame = runtime["Frame"]("OPS_CTRL", (65534+i) & 65535, args).encode()
        require(len(frame) == 38, "RK command")
        stream += frame
    packet_path = temp/"rk_frames.bin"
    packet_path.write_bytes(stream)
    def arg(path):
        return str(path) if str(path).isascii() else os.path.relpath(path, ROOT)
    exe = temp/"ops_interop.exe"
    subprocess.run([cc, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-DOPS_HOST",
                    "-Itests/interop/mocks", "-Itests/mocks", "-IApp", "-ICore/Inc",
                    "-I"+arg(peer/"include"), "tests/interop/ops_side.c", "tests/interop/f429_side.c",
                    arg(peer/"rk/rk_protocol.c"), arg(peer/"ops/ops_link.c"), "-lm", "-o", arg(exe)],
                   cwd=ROOT, check=True)
    output = subprocess.check_output([str(exe)], cwd=temp).decode("utf-8").splitlines()
    require(len(output) == 2 and "196608 exact frames" in output[0] and
            "6 RK requests" in output[1], "incomplete cross-project run")
    require(hashes == {k: sha(v) for k, v in files.items()}, "peer drift during replay")
    print("PASS byte-identical OPS JSON across all three projects, shared R1 JSON and OPS layouts")
    print(*output, sep="\n")
    return {"ops_source_hash": source_hash(ROOT, source_inputs(ROOT)),
            "ops_f429_rk_json_sha256": sha(single), "f429_rk_json_sha256": sha(public),
            "peer_source_sha256": hashes, "rk_commands": commands, "rk_frames_sha256": sha(packet_path),
            "codec_frames": 196608, "result": output,
            "simulated": ["transport", "RTOS", "chassis pose commit", "F103 peripherals"]}


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--f429", type=Path, required=True)
    cli.add_argument("--rk", type=Path, required=True)
    cli.add_argument("--temp-root", type=Path)
    cli.add_argument("--cc", default=os.environ.get("CC", "gcc"))
    cli.add_argument("--out", type=Path)
    cli.add_argument("--compare", type=Path)
    args = cli.parse_args()
    parent = (args.temp_root or Path(tempfile.gettempdir())).resolve()
    temp = parent/("ops-peer-"+uuid.uuid4().hex)
    temp.mkdir(mode=0o755, parents=True)
    try:
        data = evidence(args.f429.resolve(), args.rk.resolve(), args.cc, temp)
        if args.compare:
            require(read(args.compare) == data, "peer input or replay changed")
        if args.out:
            args.out.write_text(json.dumps(data, indent=2)+"\n", encoding="utf-8", newline="\n")
    finally:
        if temp.resolve().parent == parent:
            for name in ("rk_frames.bin", "ops_interop.exe"):
                (temp/name).unlink(missing_ok=True)
            temp.rmdir()


if __name__ == "__main__":
    main()
