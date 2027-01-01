"""Optional destructive test inputs are confined to fresh, external copies.
Run with --link for Keil, or without it for the GCC mutation checks.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

sys.dont_write_bytecode = True
from rebuild import ROOT, require, sha, source_hash, source_inputs

CTRL = "App/ops9_control.c"
IMU = "App/imu.c"
STORE = "App/calibration.c"
CASES = (
    ("mirrored lever X", CTRL, "d.x = c * lever.x - s * lever.y;", "d.x = -(c * lever.x - s * lever.y);"),
    ("zero marks motion", "App/encoder.c", "void Encoder_reset_accum(void)\n{",
     "void Encoder_reset_accum(void)\n{\n    activity = 1U;"),
    ("allow epoch zero", CTRL, "if (++epoch_id == 0U) epoch_id = 1U;", "++epoch_id;"),
    ("omit record CRC", STORE, "r->crc == Ops_crc16(r, offsetof(record_t, crc)) && ", ""),
    ("truncate Q30", CTRL, "(p + (1LL << 29)) >> 30", "p >> 30"),
    ("enable RX TC interrupts", "Core/Src/usart.c", "h->rx->CCR = RX_IRQ | DMA_CCR_EN;",
     "h->rx->CCR = RX_IRQ | DMA_CCR_EN | DMA_CCR_TCIE;"),
    ("undersized 48 slot FIFO", "App/ops_link.c", "#define REQ_SLOTS 80U", "#define REQ_SLOTS 48U"),
    ("early release of ZUPT", IMU, "if (!wheels_quiet) leave_zupt();",
     "if (!wheels_quiet || now % 1000U == 0) leave_zupt();"),
    ("ignore gyro unwrap at 100 ms", CTRL, "pending >= 90U", "pending > OPS9_DEGRADED_MS"),
    ("V3 world reflection", CTRL, "p.x += dx * c - dy * s;", "p.x -= dx * c - dy * s;"),
    ("body X sign", CTRL, "    ax = -ax;\n    bx = -bx;\n", ""),
    ("require ZUPT for calibration", "App/ops9_session.c", "!imu->still_pp", "!imu->zupt"),
    ("omit p11 reopening", IMU, "if (filter.p11 < OPS9_P0_BIAS) filter.p11 = OPS9_P0_BIAS;", ""),
    ("omit p52 reopening", IMU, "            filter.p52 = OPS9_R_GZ;", ""),
    ("unbounded TX retries", IMU, "cal_retries >= CAL_RETRY_LIMIT", "cal_retries > 250U"),
    ("retain sticky Flash flags", STORE,
     "__HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPERR);", ""),
    ("restore PP early", IMU, "now - pp_since >= OPS9_ZUPT_ENTER_MS", "now - pp_since >= 499U"),
)


def change(path, old, new):
    src = path.read_text(encoding="utf-8")
    require(src.count(old) == 1, "probe pattern "+old)
    path.write_text(src.replace(old,new), encoding="utf-8", newline="\n")


def mutation(out, index, cc):
    folder = out/("check%02d" % index)
    label, rel, old, new = CASES[index]
    for sub in ("App","Core","tests"):
        shutil.copytree(ROOT/sub, folder/sub)
    change(folder/rel, old, new)
    subprocess.run([cc, "-std=c11", "-O1", "-DOPS_HOST", "-Itests/mocks", "-ICore/Inc", "-IApp",
                    "tests/test_app.c", "-lm", "-o", "mutant.exe"], cwd=folder, check=True, timeout=120)
    p = subprocess.run([str(folder/"mutant.exe")], cwd=folder, capture_output=True, timeout=60)
    msg = p.stderr.decode("utf-8","replace").strip().replace("\\","/")
    require(p.returncode == 1 and msg.startswith("FAIL tests/"), f"undetected mutation {label}: {msg}")
    print(f"Rejected {label}: {msg}", flush=True)
    return {"change": label, "source": rel, "detected_by": msg}


def limit(out, keil, paths):
    for name in paths:
        dest = out/name
        dest.parent.mkdir(exist_ok=True,parents=True)
        shutil.copyfile(ROOT/name,dest)
    change(out/"Core/Src/main.c", "    HAL_Init();",
           "    extern const uint8_t link_limit_probe[36864];\n    HAL_Init();\n"
           "    if (link_limit_probe[HAL_GetTick() & 7U] == 42U) Error_Handler();")
    with (out/"App/protocol.c").open("ab") as stream:
        stream.write(b"\nconst uint8_t link_limit_probe[36864] = {1U};\n")
    start = subprocess.STARTUPINFO()
    start.dwFlags |= subprocess.STARTF_USESHOWWINDOW
    start.wShowWindow = subprocess.SW_HIDE
    path = out/"limit.log"
    project = out/"MDK-ARM/ops9.uvprojx"
    p = subprocess.run([str(keil/"UV4/UV4.exe"), "-cr", str(project), "-j0",
                        "-o", str(path), "-t", "ops9"], cwd=project.parent, timeout=300,
                       creationflags=subprocess.CREATE_NO_WINDOW, startupinfo=start)
    lines = path.read_text(encoding="utf-8",errors="replace").splitlines()
    result = [next(s for s in lines if key in s) for key in ("L6406E", "L6407E", "Target not created")]
    sct = sha(out/"MDK-ARM/ops9/ops9.sct")
    require(p.returncode != 0 and not (out/"MDK-ARM/ops9/ops9.axf").exists()
            and sct == sha(ROOT/"validation/ops9.sct"), "oversize image accepted or scatter changed")
    print("PASS reserved boundary link rejection", *result, sep="\n")
    return dict(probe_bytes=36864, scatter_sha256=sct, probe_log_sha256=sha(path), result=result)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out",required=True,type=Path)
    ap.add_argument("--cc",default="gcc")
    ap.add_argument("--link",action="store_true")
    ap.add_argument("--keil",type=Path,default=Path(os.environ.get("LOCALAPPDATA","."))/"Keil_v5")
    args = ap.parse_args()
    out = args.out.resolve()
    require(ROOT != out and ROOT not in out.parents and not out.exists(),"use a new external --out")
    out.mkdir(parents=True)
    paths = source_inputs(ROOT)
    data = dict(source_hash=source_hash(ROOT,paths))
    if args.link:
        data["link_rejection"] = limit(out,args.keil.resolve(),paths)
    else:
        with ThreadPoolExecutor(max_workers=3) as pool:
            rows = list(pool.map(lambda i: mutation(out,i,args.cc),range(len(CASES))))
        data.update(rejected_regressions=rows[:9],patch_rejections=rows[9:])
        print(f"PASS {len(rows)} isolated regressions caught")
    require(data["source_hash"] == source_hash(ROOT,paths),"source drift")
    (out/"result.json").write_text(json.dumps(data,indent=2)+"\n", encoding="utf-8",newline="\n")


if __name__ == "__main__":
    main()
