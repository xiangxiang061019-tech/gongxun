"""Build only in a caller-owned scratch directory. Never search a system DLL path."""

from pathlib import Path
import os
import platform
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "03ros2_ws/src"
TEST = ROOT / "tests"
V = SRC / "r1_vision/r1_vision"
M = SRC / "r1_mission/r1_mission"
PEER = TEST / "fixtures/F429-V6.2/APP"
OPS = TEST / "fixtures/01OPS-V3.1"


def task_harness(out):
    """Reuse the peer's UART and timer mocks. Production translation units stay pinned."""
    fixtures = PEER.parent / "tests"

    def read(name):
        return (fixtures / name).read_text(encoding="utf-8")

    def change(text, before, after):
        if text.count(before) != 1:
            raise RuntimeError(f"Peer harness mismatch: {before}")
        return text.replace(before, after)

    hx = change(read("hx_test.h"), "r[15]=hx.moving;", "r[15]=id==2 ? hx.moving:lab_jaw;")
    hx = change(hx, "hx.pos[1]==1200", "hx.pos[1]==1150")
    hx = change(hx, "hx.pos[1]=1312", "hx.pos[1]=1262")
    link = change(read("link_test.c"), '#include "hx_test.h"', hx)
    loop = read("loop_test.c")
    loop = change(loop[: loop.index("static void recovery(void)")], '#include "link_test.c"', link)
    step = "unsigned n=peer_step(tick,input,size,bytes);"
    loop = change(loop, step, step + "\n    n=deliver_pose(cmd,bytes,n);")
    loop = change(
        loop,
        "assert(wire_pose.tick_ms==tick);",
        "assert(wire_pose.tick_ms+(ops_phase_ms!=0)==tick);",
    )
    ride = read("ride_test.c")
    ride = ride[ride.index("static uint32_t us3") : ride.index("static void move62(")]
    ride = change(ride, "x_sample,first_fe,", "first_fe,")
    ride = change(ride, "unsigned turn=50;", "unsigned turn=lab_turn;")
    check = "assert(p[7] && n==9 && !stop_mask);"
    ride = change(
        ride,
        check,
        "if(stop_mask==15 && zero_token && zero_token==traj_frame(&drive.path)->token && "
        "drive.active && drive.path.state==T_RUNNING && !ctl.kill && !safety_is_estop() && "
        "us3-zero_us<300000u && be16(p+5)<50u){stop_mask=0; zero_token=0; ++zero_resumes;} "
        'if(!p[7] || n!=9 || stop_mask){fprintf(stderr,"late wheel TX: t=%u mask=%u id=%u '
        'rpm=%u path=%u seq=%u\\n",us3,stop_mask,id,be16(p+5),drive.path.state,seq62);'
        " lab_fault=19;return;}",
    )
    # Explicit axis FE after an optical veto brakes towards rest, retaining
    # torque. Never count an unsolicited stop as a successful arrival.
    step = "} else if(fn==X42S_READ_POSITION) {"
    ride = change(
        ride,
        step,
        "} else if(fn==X42S_STOP) { m->aim=0; m->locked=0; m->accel=a==0 ? 2600. : 850.; " + step,
    )
    ride = (
        ride[: ride.index("    if(us3%1000) return;")]
        + "}\n"
        + ride[ride.index("static void send62(") :]
    )
    (out / "task_support.h").write_text(
        "#define TEST_TIMED_MOTOR\n" + loop + "\n" + ride, encoding="utf-8"
    )


ALL = ("field", "rig", "vision", "serial", "gate", "chain")


def compile_to(directory, which=ALL):
    out = Path(directory).resolve()
    out.mkdir(parents=True, exist_ok=True)
    cc = os.environ.get("CC") or shutil.which("gcc") or shutil.which("cc")
    if not cc:
        raise RuntimeError("需要 C11 编译器")
    env = os.environ.copy()
    env["PATH"] = str(Path(cc).parent) + os.pathsep + env["PATH"]
    flags = ["-std=c11", "-O3", "-Wall", "-Wextra", "-Werror", "-shared"]
    if os.name != "nt":
        flags += ["-fPIC"]
    if platform.machine().lower() in ("aarch64", "arm64") and platform.system() == "Linux":
        flags += ["-march=armv8-a+simd"]

    def build(name, files, variable, includes=(), more=(), libraries=()):
        if name not in which:
            return
        lib = out / (name + (".dll" if os.name == "nt" else ".so"))

        def rel(p):
            try:
                return os.path.relpath(p, ROOT)
            except ValueError:
                return str(p)

        if os.name == "nt":
            # Some GNU assemblers use the ANSI code page for absolute paths.
            tmp = Path(os.environ["LOCALAPPDATA"]) / "Temp"
            if str(tmp).isascii() and tmp.is_dir():
                env.update(TMP=str(tmp), TEMP=str(tmp), TMPDIR=str(tmp))
        cmd = [
            cc,
            *flags,
            *(["-O2"] if name in ("rig", "serial", "gate") else []),
            *more,
            *["-I" + rel(p) for p in includes],
            *map(rel, files),
            "-o",
            rel(lib),
            *libraries,
            "-lm",
        ]
        subprocess.run(cmd, cwd=ROOT, check=True, env=env)
        os.environ[variable] = str(lib)

    build(
        "field",
        [M / "field_kernel.c", M / "elastic.c", M / "reach.c", M / "jerk.c"],
        "R1_FIELD_LIB",
    )
    build(
        "rig",
        [
            TEST / "closed_loop.c",
            M / "field_kernel.c",
            TEST / "motor_rig.c",
            PEER / "arm/arm_scurve.c",
            *(
                PEER / k
                for k in (
                    "chassis/drive.c",
                    "chassis/chassis_ladrc.c",
                    "chassis/wheel_rls.c",
                    "rk/rk_protocol.c",
                )
            ),
            *sorted((PEER / "nav").glob("*.c")),
            OPS / "protocol.c",
        ],
        "RK_RIG_LIB",
        [PEER / "include", PEER / "arm", PEER.parent / "tests/mock"],
    )

    def serial(name, peer, plant, variable):
        build(
            name,
            [
                plant,
                TEST / "servo_plant.c",
                TEST / "ops_plant.c",
                OPS / "protocol.c",
                peer / "rk/rk_protocol.c",
                *(
                    peer / k
                    for k in ("chassis/drive.c", "chassis/chassis_ladrc.c", "chassis/wheel_rls.c")
                ),
                *(
                    p
                    for k in ("arm", "ops", "system", "safety", "nav")
                    for p in sorted((peer / k).glob("*.c"))
                ),
            ],
            variable,
            [peer / "include", peer / "arm", peer.parent / "tests/mock"],
            ["-DTEST_BUS_DMA", "-DTEST_CHECK_LOCKS", "-DSAFETY_IWDG_ENABLE=0"]
            + (["-DMOTOR_BUS_UART_BAUDRATE=921600U"] if name == "gate" else []),
        )

    serial("serial", PEER, TEST / "serial_plant.c", "RK_SERIAL_LIB")
    # The readback fix is native in V6.2. The second fixture exercises the
    # alternate motor baud with the same unmodified application sources.
    serial("gate", PEER, TEST / "serial_plant.c", "RK_GATE_LIB")
    if "chain" in which:
        task_harness(out)
        fixtures = PEER.parent / "tests"
        build(
            "chain",
            [
                TEST / "live_plant.c",
                TEST / "chain_tx.c",
                M / "field_kernel.c",
                PEER / "rk/rk_protocol.c",
                *(
                    PEER / k
                    for k in ("chassis/drive.c", "chassis/chassis_ladrc.c", "chassis/wheel_rls.c")
                ),
                *(
                    p
                    for k in ("arm", "ops", "system", "safety", "nav", "servo")
                    for p in sorted((PEER / k).glob("*.c"))
                ),
                *sorted((fixtures / "peer").glob("*.c")),
            ],
            "RK_CHAIN_LIB",
            [PEER / "include", PEER / "arm", fixtures, fixtures / "mock", out],
            [
                "-DTEST_BUS_DMA",
                "-DTEST_CHECK_LOCKS",
                "-DSAFETY_IWDG_ENABLE=0",
                "-DOPS_HOST",
                "-DMOTOR_BUS_UART_BAUDRATE=512000U",
            ],
        )
    build("cost", [TEST / "kernel_cost.c"], "RK_COST_LIB")
    build(
        "narrow31",
        [ROOT / "integration/RK3588-V3.1/top_motion_kernel.c"],
        "RK_NARROW31_LIB",
        more=["-fno-math-errno", "-ffp-contract=off"],
    )
    if "vision" in which:
        files = [
            V / "frst_bins.c",
            V / "cap_fit.c",
            V / "top_motion_kernel.c",
            V / "lab_lut_kernel.c",
        ]
        includes = []
        libraries = []
        extra = ["-fno-math-errno", "-ffp-contract=off"]
        if os.environ.get("R1_TEST_JPEG_SDK"):
            jpeg = Path(os.environ["R1_TEST_JPEG_SDK"]).resolve(strict=True)
            includes.append(jpeg / "include")
            files.extend((V / "jpeg_window.c", jpeg / "lib/libjpeg.a"))
        elif os.name != "nt":
            files.append(V / "jpeg_window.c")
            # Under --as-needed, -ljpeg must follow the objects using it.
            libraries.append("-ljpeg")
        if platform.system() == "Linux":
            extra.append("-Wl,-z,defs")
        build("vision", files, "R1_VISION_LIB", includes, extra, libraries)


if __name__ == "__main__":
    import sys

    compile_to(sys.argv[1], tuple(sys.argv[2:]) or ALL)
