"""Offline OPS release verification. Run from any working directory."""
import argparse
import binascii
import hashlib
import json
import math
import os
from pathlib import Path, PurePosixPath
import re
import stat
import struct
import subprocess
import sys
import xml.etree.ElementTree as ET
import zipfile

sys.dont_write_bytecode = True
from rebuild import ROOT, NAME, PARENT, SUFFIXES, parse_build, require, sha, source_hash, source_inputs
from image_check import check_images, FLASH, CAL
from run_gcc import CASES, check_m3_data

VAL = ROOT/"validation"
GOLD = {
    "OPS_POSE": "a55a020164001c00393000000200bb00393000007be5ffff905f010083ff0f00ecff0800cb0e",
    "OPS_CMD": "a55a021007001c0001000000000000000000000000000000000000000000000000000000089a",
    "OPS_ACK": "a55a020265002000070001000300bb000000803f0000803fdb0f493fe4cb164000000000000000004e76"
}


def text(path):
    return path.read_text(encoding="utf-8", errors="replace")


def manifest(data):
    found = {}
    folded = set()
    for line in data.decode("utf-8").splitlines():
        match = re.fullmatch(r"([0-9a-f]{64})  (.+)", line)
        require(match, "checksum line")
        digest, name = match.groups()
        p = PurePosixPath(name)
        require(not p.is_absolute() and p.as_posix() == name and ".." not in p.parts and
                "\\" not in name and ":" not in name and name.casefold() not in folded and
                name != "SHA256SUMS", "unsafe or duplicate path "+name)
        found[name] = digest
        folded.add(name.casefold())
    return found


def inventory():
    expected = manifest((ROOT/"SHA256SUMS").read_bytes())
    paths = set()
    for path in ROOT.rglob("*"):
        require(not path.is_symlink() and not (hasattr(path, "is_junction") and path.is_junction()),
                f"linked file {path}")
        if path.is_file():
            name = path.relative_to(ROOT).as_posix()
            paths.add(name)
            if name != "SHA256SUMS":
                require(expected.get(name) == sha(path), "missing or incorrect hash "+name)
    require(paths == set(expected) | {"SHA256SUMS"}, f"missing files: {set(expected)-paths}")
    require(all(not p.endswith((".o", ".obj", ".uvoptx", ".d", ".exe", ".dll", ".pyc", ".zip"))
                and "__pycache__/" not in p for p in paths), "generated file in release")
    require({p for p in paths if p.startswith("firmware/")} ==
            {"firmware/"+NAME+ext for ext in SUFFIXES}, "firmware directory")
    report = text(ROOT/"REPORT.md")
    links = re.findall(r"\]\(([^)]+)\)", report)
    require(links and all(p.split("#")[0] in paths for p in links), "broken report link")
    print(f"PASS manifest {len(expected)} files, {len(links)} report links")
    return paths


def archive(path, files):
    with zipfile.ZipFile(path) as z:
        expected = {NAME+"/"+name for name in files}
        require(len(z.infolist()) == len(expected) and set(z.namelist()) == expected, "ZIP inventory")
        for info in z.infolist():
            require(not stat.S_ISLNK(info.external_attr >> 16), "ZIP symlink")
            local = ROOT/info.filename.split("/", 1)[1]
            require(info.file_size == local.stat().st_size and z.read(info) == local.read_bytes(),
                    "ZIP data "+info.filename)
    h = sha(path)
    sidecar = path.with_suffix(path.suffix+".sha256")
    if sidecar.exists():
        require(text(sidecar).strip() == h+"  "+path.name, "ZIP sidecar")
    print(f"PASS ZIP {len(files)} exact entries SHA256 {h}")


def baseline(path):
    require(sha(path) == PARENT, "wrong baseline")
    with zipfile.ZipFile(path) as z:
        prefix = "01OPS-R2/"
        records = manifest(z.read(prefix+"SHA256SUMS"))
        require(len(records) == 139 and len(z.namelist()) == 140, "parent inventory")
        for name, h in records.items():
            require(hashlib.sha256(z.read(prefix+name)).hexdigest() == h, "parent "+name)
        driver = [p for p in source_inputs(ROOT) if p.startswith("Drivers/")]
        require(len(driver) == 37 and all(records[p] == sha(ROOT/p) for p in driver),
                "vendor file changed")
    print("PASS parent ZIP identity, 139 original checksums and 37 unchanged vendor files")


def protocol():
    doc = json.loads((ROOT/"protocol_v2.json").read_bytes())
    require((doc["name"], doc["version"], doc["endianness"], doc["float"]) ==
            ("OPS-LINK", 2, "little", "IEEE 754 binary32"), "version")
    t = doc["transport"]
    require(t == dict(interface="USART2", baud_bps=460800, data_bits=8, parity="none", stop_bits=1,
                      flow_control="none", duplex="full", pose_hz=100), "transport")
    h = doc["header"]
    require(h["sync"] == [165, 90] and h["struct"] == "<2sBBHH" and h["bytes"] == 8 and
            h["seq_modulus"] == 65536 and h["offsets"] ==
            dict(sync=0, ver=2, type=3, seq=4, len=6), "header")
    require(doc["crc"] == dict(name="CRC-16/CCITT-FALSE", poly=0x1021, init=65535, refin=False,
                                refout=False, xorout=0, start_inclusive=2, end_exclusive="8+len",
                                struct="<H", check_123456789=binascii.crc_hqx(b"123456789", 65535)),
            "CRC parameters")
    flags = "POSE_VALID ZUPT_LOCKED DEGRADED GYRO_VALID IMU_VALID CAL_LOADED_FLASH IMUCAL_BUSY ENCODER_QUIET"
    cmds = "ZERO_ORIGIN SET_POSE SET_CAL_SAVE IMU_BIAS_CAL GET_CAL".split()
    status = "OK BAD_PARAM BUSY NOT_READY FLASH_FAIL MOVING".split()
    require(doc["flags"] == {k: 1 << i for i, k in enumerate(flags.split())} and
            doc["commands"] == {k: i for i, k in enumerate(cmds, 1)} and
            doc["status"] == {k: i for i, k in enumerate(status)}, "wire enums")
    cal = doc["cal"]
    require(cal["struct"] == "<6f" and cal["defaults"] == [1, 1, math.pi/4, 3*math.pi/4, 0, 0] and
            cal["fields"] == "scale0 scale1 alpha0_rad alpha1_rad lx_m ly_m".split(), "calibration")
    args = doc["command_args"]
    require(args["reserved"] == args["default_subflags"] == args["padding_byte"] == 0 and
            args["SET_CAL_SAVE"]["subflags"] == {"persist_flash": 1} and
            args["SET_CAL_SAVE"]["persist_requires_stationary"] and
            [args[n]["struct"] for n in cmds] == ["<24x","<iii12x","<6f","<24x","<24x"], "cmd args")
    require(doc["pose_rules"] == dict(epoch_first=1, epoch_modulus=65536, epoch_skip=[0],
                                      epoch_commands=[1, 2, 3], gz_cdps_bounds=[-32767, 32767],
                                      imu_age_ms_max=65535, yaw_continuous=True), "pose rules")
    formats = {
        "OPS_POSE": (1, "<IHHiiihhhH", "tick_ms epoch_id flags x_cmm y_cmm yaw_mdeg gz_cdps b53_mdps b52_mdps imu_age_ms",
                     "u32 u16 u16 i32 i32 i32 i16 i16 i16 u16"),
        "OPS_ACK": (2, "<HBBHH6f", "req_seq cmd status epoch_id flags cal", "u16 u8 u8 u16 u16 f32[6]"),
        "OPS_CMD": (16, "<BBH24s", "cmd subflags reserved arg", "u8 u8 u16 u8[24]")
    }
    widths = {"u8": 1, "u16": 2, "i16": 2, "u32": 4, "i32": 4, "u8[24]": 24, "f32[6]": 24}
    require(set(doc["frames"]) == set(doc["golden_frames"]) == set(GOLD), "frame inventory")
    for name, (kind, fmt, fields, types) in formats.items():
        f = doc["frames"][name]
        size = struct.calcsize(fmt)
        require((f["type"], f["payload_struct"], f["payload_bytes"], f["frame_bytes"]) ==
                (kind, fmt, size, size+10), name+" layout")
        endpoints = ("F429", "01OPS") if kind == 16 else ("01OPS", "F429")
        require((f["source"], f["destination"]) == endpoints and
                [e["name"] for e in f["fields"]] == fields.split() and
                [e["type"] for e in f["fields"]] == types.split(), name+" direction/fields")
        offset = 0
        for e in f["fields"]:
            require(e["offset"] == offset and e["bytes"] == widths[e["type"]], name+" offset")
            offset += e["bytes"]
        require(offset == size, name+" length")
        g = doc["golden_frames"][name]
        payload = struct.pack(fmt, *(bytes.fromhex(x) if isinstance(x, str) else x for x in g["payload"]))
        data = struct.pack(h["struct"], bytes(h["sync"]), doc["version"], kind, g["seq"], size)+payload
        packet = data+struct.pack("<H", binascii.crc_hqx(data[2:], 65535))
        require(packet.hex() == g["hex"] == GOLD[name] and GOLD[name] in text(ROOT/"tests/test_link.h"),
                "golden mismatch "+name)
    print("PASS exact OPS-LINK v2 schema, three independent Python struct/CRC goldens")


def project(paths):
    project_file = ROOT/"MDK-ARM/ops9.uvprojx"
    xml = ET.parse(project_file)
    targets = xml.findall(".//Target")
    require(len(targets) == 1, "multi-target project")
    t = targets[0]
    for key, value in dict(TargetName="ops9", Device="STM32F103C8", uAC6="1",
                           pCCUsed="6240000::V6.24::ARMCLANG", umfTarg="1",
                           CreateExecutable="1", CreateHexFile="1").items():
        require(t.findtext(".//"+key) == value, "target "+key)
    require(not t.findtext(".//ScatterFile") and
            all(x.text == "0" for x in t.iter() if x.tag.startswith("RunUserProg")),
            "custom scatter or external build action")
    for key in ("IROM", "OCR_RVCT4", "IRAM"):
        part = t.find(".//"+key)
        span = tuple(int(part.findtext(x), 0) for x in ("StartAddress", "Size"))
        require(span == ((0x20000000, 20480) if key == "IRAM" else (FLASH, CAL-FLASH)),
                "project memory "+key)
    base = project_file.parent
    sources = set()
    for f in t.findall(".//File"):
        p = (base/f.findtext("FilePath").replace("\\", "/")).resolve()
        require(p.is_file() and ROOT in p.parents and p.name == f.findtext("FileName"),
                "missing or external Keil input "+str(p))
        if p.suffix.lower() in (".c", ".s"):
            name = p.relative_to(ROOT).as_posix()
            require(name not in sources, "duplicate unit "+name)
            sources.add(name)
    for x in t.findall(".//IncludePath"):
        for folder in (x.text or "").split(";"):
            if folder:
                inc = (base/folder.replace("\\", "/")).resolve()
                require(inc.is_dir() and ROOT in inc.parents, "missing include "+folder)
    require(sources == {p for p in paths if p.endswith((".c", ".s"))}, "Keil translation unit set")
    require(not any(re.search(r"(^|/)(Bsp|Syetem|examples|i2c\.|delay\.|stm32f1xx_hal_(i2c|uart))",
                              p, re.I) for p in paths), "obsolete path")
    scan = "\n".join(text(ROOT/p) for p in paths if p.startswith(("App/", "Core/")))
    banned = (r"OPS9_TX_ASCII|ascii_scaled|write_ascii|Robot_com_|parse_values|configure_command|"
              r"Robot_TX_data|write_float_le|ROBOT_CMD_HEADER|OPS9_ENCODER_ENABLED|CRC8|htim3|"
              r"MX_TIM3|wit_c_sdk|Encoder_stop|HAL_UART|HAL_I2C|wheel_para|chassis_line|"
              r"HAL_Delay|#if\s+0\b|\bdouble\b|\b0x(?:5C|C5)U?\b")
    match = re.search(banned, scan, re.I)
    require(not match, "obsolete runtime reference "+(match[0] if match else ""))
    startup = text(base/"startup_stm32f103xb.s")
    for k, n in (("Heap_Size", 0), ("Stack_Size", 2048)):
        require(int(re.search(k+r"\s+EQU\s+(\w+)", startup)[1], 0) == n, k)
    timers = text(ROOT/"Core/Src/tim.c")
    require(all(timers.count(s) == 2 for s in ("TriggerFilter = 6;", "TIM_TS_TI1FP1",
             "TIM_SLAVEMODE_EXTERNAL1", "TIM_COUNTERMODE_UP", "Period = 65535;")), "timers")
    require("0x0800F800UL" in scan and "0x0800FC00UL" in scan and
            "__set_BASEPRI_MAX" in scan and "__set_BASEPRI(" in scan, "pages/basepri")
    for p in ("App/imu.c", "App/ops_link.c", "Core/Src/usart.c", "App/ops9_control.c"):
        require("__disable_irq" not in text(ROOT/p), "PRIMASK blocks encoder in "+p)
    reset = text(ROOT/"App/encoder.c").split("void Encoder_reset_accum(void)")[1].split("}")[0]
    require(reset.count("->CNT") == 2 and "activity" not in reset, "zero counter snapshot")
    ioc = dict(l.split("=", 1) for l in text(ROOT/"ops9.ioc").splitlines() if "=" in l)
    for key, value in {"Mcu.CPN":"STM32F103C8T6", "RCC.HCLKFreq_Value":"72000000",
                       "RCC.APB1Freq_Value":"36000000", "RCC.APB2Freq_Value":"72000000",
                       "USART1.BaudRate":"115200", "USART2.BaudRate":"460800",
                       "TIM1.Slave_TriggerFilter":"6", "TIM2.Slave_TriggerFilter":"6",
                       "PB14.Signal":"GPIO_Input", "PB15.Signal":"GPIO_Input"}.items():
        require(ioc[key] == value, "IOC "+key)
    for part, ch in (("USART1_RX.0",5), ("USART2_TX.1",7), ("USART1_TX.2",4), ("USART2_RX.3",6)):
        prefix = "Dma."+part+"."
        require(ioc[prefix+"Instance"] == "DMA1_Channel"+str(ch) and
                ioc[prefix+"Mode"] == ("DMA_CIRCULAR" if "_RX" in part else "DMA_NORMAL"),
                "IOC DMA "+part)
    print(f"PASS {len(sources)} Keil units, 62 KiB target, heap 0, timers, DMA and old-code exclusions")
    return {PurePosixPath(name).name for name in sources}


def evidence(paths, units):
    meta = json.loads((VAL/"builds.json").read_bytes())
    require(meta["parent_sha256"] == PARENT and meta["target"] == "ops9" and
            meta["source_count"] == len(paths) and meta["source_hash"] == source_hash(ROOT, paths) and
            meta["compiler"] == "Arm Compiler 6.24", "wrong firmware inputs")
    hashes = {s[1:]: sha(ROOT/"firmware"/(NAME+s)) for s in SUFFIXES}
    records = meta["builds"]
    require([r["directory"] for r in records] == ["build_A","second_build_B"], "two distinct builds")
    n, ro, ram = check_images()
    graph = text(VAL/"ops9.htm")
    stack = int(re.search(r"Maximum Stack Usage\s*=\s*(\d+) bytes", graph)[1])
    for row in records:
        path = VAL/("keil_"+row["directory"]+".log")
        log = text(path)
        require(sha(path) == row["log_sha256"] and row["images"] == hashes and
                row["load_bytes"] == n and row["known_stack_bytes"] == stack < 2048,
                "Keil log or image digest")
        compiled = re.findall(r"^(?:compiling|assembling) (.+?)\.\.\.", log, re.M)
        require(len(compiled) == len(units) and set(compiled) == units, "incomplete build")
        mem = parse_build(log)
        require(mem == row["memory"] == records[0]["memory"] and
                ro == mem["code"]+mem["ro"] and mem["rom"] <= n and ram == mem["ram"],
                "Keil size disagreement")
    scatter = text(VAL/"ops9.sct")
    for region in ("LR_IROM1", "ER_IROM1"):
        require(re.search(region+r"\s+0x08000000\s+0x0000F800\s*\{", scatter, re.I), region)
    lnp = text(VAL/"ops9.lnp")
    require('--scatter "ops9\\ops9.sct"' in lnp and "--cpu Cortex-M3" in lnp, "linker arguments")
    for name in units:
        require('"ops9\\'+PurePosixPath(name).stem+'.o"' in lnp, "unlinked "+name)
    mapfile = text(VAL/"ops9.map")
    for tag, size, limit in [("LR_IROM1", n, CAL-FLASH), ("ER_IROM1", ro, CAL-FLASH),
                              ("RW_IRAM1", ram, 0x5000)]:
        require(re.search(r"Region "+tag+rf" \(.*?Size: 0x{size:08x}, Max: 0x{limit:08x},",
                          mapfile, re.I), "map "+tag)
    require(not re.search(r"^\s*imu\.o\(.*for __aeabi_u?l2f", mapfile, re.M),
            "unnecessary 64-bit IMU conversion")
    for label, size in (("ROM", mem["rom"]), ("RO", ro), ("RW", ram)):
        require(re.search(r"Total "+label+r"\s+Size [^\n]+\)\s+"+str(size)+r"\s", mapfile),
                "map total "+label)
    print(f"PASS both AC6.24 clean logs, HEX/BIN/AXF hashes, ROM {mem['rom']} B RAM {ram} B, "
          f"known stack {stack} B plus unknown paths")
    peer = json.loads((VAL/"peer.json").read_bytes())
    require(peer["ops_source_hash"] == meta["source_hash"] and
            peer["ops_f429_rk_json_sha256"] == sha(ROOT/"protocol_v2.json") and
            peer["codec_frames"] == 3*65536 and peer["rk_commands"] == [5,2,1,3,5,4] and
            all(s.startswith("PASS peer ") for s in peer["result"]) and len(peer["result"]) == 2 and
            len(peer["peer_source_sha256"]) == 7, "peer evidence")
    print("PASS recorded peer evidence, 196608 codec frames and 6 requests")
    log = text(VAL/"gcc.log")
    counts = re.findall(r"PASS OPS-LINK v2 complete: (\d+) assertions", log)
    require(len(counts) == 2 and counts[0] == counts[1] and int(counts[0]) >= 23000000 and
            "Running optimized" in log and "Running UBSan trap" in log and
            "PASS AXF from reset vector" in log and "PASS GCC and Cortex-M3 budgets" in log,
            "GCC log incomplete")
    for case in CASES:
        require(log.count("PASS "+case) == 2, "GCC evidence "+case)
    lines = [s for s in text(VAL/"asan.log").splitlines() if s]
    require(len(lines) >= 32 and all(s.startswith("PASS ") and
            (s.startswith("PASS host ZERO mean") or log.count(s) == 2) for s in lines), "ASan evidence")
    print("PASS recorded GCC, UBSan and MSVC ASan, "+counts[0]+" assertions each")
    negative = json.loads((VAL/"negative.json").read_bytes())
    probe = negative["link_rejection"]
    diagnostics = " ".join(probe["result"])
    require(negative["source_hash"] == meta["source_hash"] and probe["probe_bytes"] == 36864 and
            probe["scatter_sha256"] == sha(VAL/"ops9.sct") and "L6406E" in diagnostics and
            "L6407E" in diagnostics and "Target not created" in diagnostics, "negative link probe")
    rejected = negative["rejected_regressions"]
    require(len({r["change"] for r in rejected}) == 9 and
            all(r["source"] in paths and r["detected_by"].startswith("FAIL tests/") for r in rejected),
            "negative C tests")
    print("PASS recorded over-limit link rejection and detection of 9 isolated regressions")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--parent", type=Path, help="also check the original 01OPS-R2.zip")
    ap.add_argument("--zip", type=Path, help="also check packaged bytes against this tree")
    ap.add_argument("--cc", default=os.environ.get("CC", "gcc"))
    ap.add_argument("--temp-root", type=Path)
    ap.add_argument("--f429", type=Path, help="F429-V6 source tree, with --rk")
    ap.add_argument("--rk", type=Path, help="RK3588-V3 source tree, with --f429")
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--static-only", action="store_true", help="stdlib checks and recorded evidence only")
    mode.add_argument("--m3", action="store_true", help="require fresh Cortex-M3 replay")
    args = ap.parse_args()
    if bool(args.f429) != bool(args.rk) or (args.static_only and args.f429):
        ap.error("fresh peer verification needs --f429 and --rk, without --static-only")
    files = inventory()
    if args.parent:
        baseline(args.parent)
    if args.zip:
        archive(args.zip, files)
    protocol()
    paths = source_inputs(ROOT)
    evidence(paths, project(paths))
    if args.static_only:
        check_m3_data()
        print("PASS 01OPS-V3 static verification (recorded runtime results only)")
        return
    sys.stdout.flush()
    common = ["--cc", args.cc]
    if args.temp_root:
        common.extend(("--temp-root", str(args.temp_root.resolve())))
    subprocess.run([sys.executable, "-B", str(ROOT/"tests/run_gcc.py"), *common] +
                   (["--m3"] if args.m3 else []), check=True)
    if args.f429:
        subprocess.run([sys.executable, "-B", str(ROOT/"tests/check_peers.py"), *common,
                        "--f429", str(args.f429.resolve()), "--rk", str(args.rk.resolve()),
                        "--compare", str(VAL/"peer.json")], check=True)
    require(inventory() == files, "verification changed the source tree")
    print("PASS 01OPS-V3 release verification (offline)")


if __name__ == "__main__":
    main()
