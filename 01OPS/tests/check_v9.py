"""Optional comparison against the original, hash-checked local V9 archive.
Compile its solver, chord and world transform alongside the present code.
Neither the reference project nor the release tree is modified.
"""
import argparse
import hashlib
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import uuid
import zipfile

sys.dont_write_bytecode = True
from rebuild import ROOT, require

CODE = "179e5ac0fa4b8ffd9d7ef5d8207f4f84e4010cb24a0191167566ec5af5d95717"
CONFIG = "134f8ef028bd80283e6f1e1d5edd05ca5f3a336c3ef39adb67c30a625a07674b"
C_MAIN = r"""
static unsigned seed_v9 = 0x19001U;
static int pick_v9(unsigned width)
{
    seed_v9 = seed_v9*1664525U + 1013904223U;
    return (int)(seed_v9 % (2*width+1)) - (int)width;
}
int main(void)
{
    for (unsigned m=0; m<4; ++m) {
        geometry = defaults;
        ops9_direction = (uint8_t)m;
        configure_solver();
        double peak = 0;
        for (int path=0; path<64; ++path) {
            gyro_run_t g = {0};
            reset_run(&g);
            yaw_left = (float)pick_v9(3141592)*0.000001f;
            yaw_origin = 0;
            double psi = yaw_left, x = 0, y = 0;
            for (int k=0; k<350; ++k) {
                int u = pick_v9(32), v = pick_v9(32);
                interval_t w = {u*256,v*256,pick_v9(37000000)};
                const float pulse = 2.0f*OPS9_PI*OPS9_WHEEL_RADIUS_M/OPS9_ENCODER_PULSES;
                float delta_yaw = w.rate*INV_ONE;
                float heading = (float)(psi+0.5*delta_yaw);
                float dx,dy,world_dx,world_dy;
                CHECK(solve_body_displacement((uint8_t)m,u*pulse,v*pulse,delta_yaw,&dx,&dy));
                @WORLD@
                x += world_dx;
                y += world_dy;
                psi += delta_yaw;
                gyro_step(&g,&w,w.rate);
                xy_t p = displacement(&g.sum,0.0f);
                double error = 1000*hypot(x-p.x,y-p.y);
                CHECK(error < 0.005);
                peak = fmax(peak,error);
            }
        }
        printf("PASS V9 direction %u, 64 x 350 signed samples, peak %.8f mm\n",m,peak);
    }
    return 0;
}
"""


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("archive",type=Path)
    cli.add_argument("--temp-root",type=Path)
    cli.add_argument("--cc",default="gcc")
    args = cli.parse_args()
    with zipfile.ZipFile(args.archive) as z:
        code, header = (z.read("OPS9-V9/01OPS/App/"+p) for p in ("ops9_control.c","app_config.h"))
    require(hashlib.sha256(code).hexdigest() == CODE and hashlib.sha256(header).hexdigest() == CONFIG,
            "unknown V9 source")
    lines = code.decode("utf-8").splitlines()

    def take(first,last):
        return "\n".join(lines[first-1:last])+"\n"

    macros = [line for line in header.decode().splitlines() if line.startswith("#define OPS9_ENCODER")
              and ("ROT_COEFF_M" in line or "_SCALE" in line)]
    require(len(macros)==4,"V9 scale parameters")
    src = '#define main regression_entry\n#include "tests/test_app.c"\n#undef main\n'
    src += "\n".join(macros)+"\n"+take(36,39)+take(41,41)+take(53,61)+take(140,194)
    src += C_MAIN.replace("@WORLD@",take(276,282))
    parent = (args.temp_root or Path(tempfile.gettempdir())).resolve()
    tmp = parent/("ops-v9-"+uuid.uuid4().hex)
    tmp.mkdir(mode=0o755,parents=True)
    exe = tmp/"v9.exe"
    try:
        out = str(exe) if str(exe).isascii() else os.path.relpath(exe,ROOT)
        subprocess.run([args.cc,"-std=c11","-O2","-Wall","-Werror","-DOPS_HOST",
                        "-Itests/mocks","-ICore/Inc","-IApp","-x","c","-","-lm","-o",out],
                       input=src.encode(),cwd=ROOT,check=True)
        subprocess.run([str(exe)],cwd=tmp,check=True)
    finally:
        if tmp.resolve().parent == parent:
            exe.unlink(missing_ok=True)
            tmp.rmdir()
    print("PASS V9 default geometry, 89600 intermediate positions, reference SHA256",CODE)


if __name__ == "__main__":
    main()
