"""Execute our unmodified AArch64 C kernels, including ASIMD, on non-ARM hosts.

A CPU emulator verifies instructions, ABI and numeric results only. Its wall
clock cannot provide a latency bound on a Cortex-A76.
"""

from __future__ import annotations
from collections import Counter
import ctypes as ct
import hashlib
import os
from pathlib import Path
import shutil
import struct
import subprocess

import numpy as np

SOURCES = ("top_motion_kernel", "lab_lut_kernel")
VISION = Path(__file__).resolve().parents[1] / "03ros2_ws/src/r1_vision/r1_vision"
DATA, RETURN = 0x41000000, 0x41FFF000
A, B, C, D = DATA + 0x800000, DATA + 0x810000, DATA + 0x830000, DATA + 0x840000


def build(folder, compiler=None):
    """Separate -c and link so the target's real math and intrinsic headers are used."""
    folder = Path(folder).resolve()
    folder.mkdir(parents=True, exist_ok=True)
    cc = (
        compiler or os.environ.get("ZIG") or shutil.which("zig") or shutil.which("aarch64-linux-gnu-gcc")
    )
    if not cc:
        raise RuntimeError("请指定 Zig 0.13 或 aarch64-linux-gnu-gcc")
    cmd = [cc]
    if "zig" in Path(cc).name:
        cmd += ["cc", "-target", "aarch64-linux-gnu"]
    else:
        cmd += ["-march=armv8-a+simd"]
    cmd += [
        "-std=c11",
        "-O3",
        "-fno-sanitize=undefined",
        "-fno-math-errno",
        "-fno-stack-protector",
        "-ffp-contract=off",
    ]
    for stem in SOURCES:
        shutil.copyfile(VISION / (stem + ".c"), folder / (stem + ".c"))
        subprocess.run(cmd + ["-c", stem + ".c", "-o", stem + ".o"], cwd=folder, check=True)
    elf = folder / "neon.elf"
    subprocess.run(
        cmd
        + [
            "-nostdlib",
            "-static",
            "-Wl,-e,r1_narrow",
            "-Wl,--no-gc-sections",
            *(s + ".o" for s in SOURCES),
            "-o",
            elf.name,
        ],
        cwd=folder,
        check=True,
    )
    return elf


class Runner:
    def __init__(self, path):
        from elftools.elf.elffile import ELFFile
        from capstone import Cs, CS_ARCH_ARM64, CS_MODE_ARM
        from unicorn import Uc, UC_ARCH_ARM64, UC_MODE_ARM
        from unicorn import arm64_const as reg

        self.cpu = cpu = Uc(UC_ARCH_ARM64, UC_MODE_ARM)
        self.reg = reg
        self.entry = {}
        self.opcodes = {}
        with Path(path).open("rb") as stream:
            elf = ELFFile(stream)
            assert elf.little_endian and elf["e_machine"] == "EM_AARCH64"
            loads = [s for s in elf.iter_segments() if s["p_type"] == "PT_LOAD" and s["p_memsz"]]
            base = min(s["p_vaddr"] for s in loads) & ~4095
            top = max(s["p_vaddr"] + s["p_memsz"] for s in loads)
            assert 0 < top - base < 16 << 20
            cpu.mem_map(base, (top - base + 4095) & ~4095)
            for segment in loads:
                cpu.mem_write(segment["p_vaddr"], segment.data())
            cs = Cs(CS_ARCH_ARM64, CS_MODE_ARM)
            for s in elf.get_section_by_name(".symtab").iter_symbols():
                if s.name in ("r1_narrow", "r1_chord", "r1_lab565"):
                    ptr = s["st_value"]
                    self.entry[s.name] = ptr
                    ops = Counter(
                        i.mnemonic for i in cs.disasm(bytes(cpu.mem_read(ptr, s["st_size"])), ptr)
                    )
                    self.opcodes[s.name] = {k: ops[k] for k in ("ld3", "ld4", "fmla", "fmul", "fsub")}
        assert self.opcodes["r1_narrow"]["fmla"] and self.opcodes["r1_narrow"]["ld4"]
        assert self.opcodes["r1_lab565"]["ld3"]
        cpu.mem_map(DATA, 16 << 20)
        cpu.reg_write(reg.UC_ARM64_REG_CPACR_EL1, 3 << 20)
        self.image = None

    def call(self, name, args, pair=()):
        cpu, r = self.cpu, self.reg
        for i, value in enumerate(args):
            cpu.reg_write(r.UC_ARM64_REG_X0 + i, int(value))
        for i, value in enumerate(pair):
            cpu.reg_write(r.UC_ARM64_REG_D0 + i, struct.unpack("<Q", struct.pack("<d", value))[0])
        cpu.reg_write(r.UC_ARM64_REG_SP, RETURN - 16)
        cpu.reg_write(r.UC_ARM64_REG_LR, RETURN)
        cpu.emu_start(self.entry[name], RETURN)
        assert cpu.reg_read(r.UC_ARM64_REG_PC) == RETURN
        return ct.c_int(cpu.reg_read(r.UC_ARM64_REG_X0)).value

    def args(self, ptr, w, h, pitch, lens, state, repeat=False):
        assert 0 < 3 * w <= pitch and pitch * h <= A - DATA
        if not repeat or self.image != (ptr, w, h, pitch):
            self.cpu.mem_write(DATA, ct.string_at(ptr, pitch * (h - 1) + w * 3))
            self.image = (ptr, w, h, pitch)
        self.cpu.mem_write(C, ct.string_at(state, 64))
        if lens is not None:
            self.cpu.mem_write(B, ct.string_at(lens, 200))
        return DATA, w, h, pitch, B if lens is not None else 0, C

    def narrow(self, ptr, w, h, pitch, normals, lens, state, out):
        src = self.args(ptr, w, h, pitch, lens, state)
        self.cpu.mem_write(A, ct.string_at(normals, 192 * 16))
        rc = self.call("r1_narrow", (*src[:4], A, *src[4:], D))
        if rc:
            ct.memmove(out, bytes(self.cpu.mem_read(D, 24)), 24)
        return rc

    def chord(self, ptr, w, h, pitch, lens, state, tx, ty, out):
        src = self.args(ptr, w, h, pitch, lens, state, True)
        rc = self.call("r1_chord", (*src, D), (tx, ty))
        self.image = None
        if rc:
            ct.memmove(out, bytes(self.cpu.mem_read(D, 16)), 16)
        return rc


def install(path):
    # Used only in the process pool. The parent stays on native host code.
    from r1_vision import top_motion

    emu = Runner(path)
    top_motion._narrow = emu.narrow
    top_motion._chord = emu.chord


def verify(path):
    import unicorn
    from indexed_sensor import fixture, IDS
    from r1_vision.optics_undistort import Optics
    from r1_vision import top_motion as tm
    from onset_replay import camera, decode

    emu = Runner(path)
    rng = np.random.default_rng(3588)
    # Random calibrated channel quantisers. Cover both the vector and tail loops.
    lut = rng.integers(0, 7, 65536, np.uint8)
    idx = rng.integers(0, 256, (3, 256), np.uint16)
    idx[0] >>= 3
    idx[1] = (idx[1] >> 2) << 5
    idx[2] = (idx[2] >> 3) << 11
    emu.cpu.mem_write(A, idx.tobytes())
    emu.cpu.mem_write(B, lut.tobytes())
    n = 0
    for w in (1, 15, 16, 17, 31, 32, 127, 129, 1280):
        src = rng.integers(0, 256, (11, w + 7, 3), np.uint8)
        b, g, r = src[:, :w].transpose(2, 0, 1)
        expected = lut[idx[0, b] | idx[1, g] | idx[2, r]]
        emu.cpu.mem_write(DATA, src.tobytes())
        assert emu.call("r1_lab565", (DATA, w, 11, src.strides[0], A, B, C)) == 0
        assert bytes(emu.cpu.mem_read(C, w * 11)) == expected.tobytes()
        n += w * 11
    peak = 0.0
    for cid in IDS:
        s = fixture(37, cid, 1, 40.0)
        bgr = decode(s.jpeg(0.0, 58.0), np.empty((720, 1280, 3), np.uint8))
        m = camera(s, 40.0)
        lens = Optics(
            [[710, 0, s.u], [0, 710, s.v], [0, 0, 1]], [-0.02, 0.02, 0.0, 0.0, 0.0], size=(1280, 720)
        )
        q = tm.TopMotion(lens, complex(s.u, s.v), complex(*m.p), m.radius, 1 + 0j, 60, 203.62)
        assert q.sample(bgr) is not None
        x = (ct.c_double * 3)()
        params = (bgr.ctypes.data, 1280, 720, bgr.strides[0], tm._NPTR, q.model, m.state, x)
        assert emu.narrow(*params) == q.support
        peak = max(peak, max(abs(u - v) for u, v in zip(q.out, x)))
        assert peak < 0.0001
        y = (ct.c_double * 2)()
        q.chord(bgr)
        assert emu.chord(*params[:4], q.model, q.state, 1.0, 0.0, y) == q.chords > 0
        assert max(abs(u - v) for u, v in zip(q.base_out, y)) < 0.0001

    def sha(p):
        return hashlib.sha256(Path(p).read_bytes()).hexdigest()

    return dict(
        machine="AArch64",
        unicorn=unicorn.__version__,
        instructions=emu.opcodes,
        sha256=sha(path),
        sources={n: sha(VISION / (n + ".c")) for n in SOURCES},
        lab_pixels=n,
        brown_pairs=len(IDS),
        max_diff_px=peak,
    )
