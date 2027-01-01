"""Two clean, build-only Keil AC6.24 runs. Does not program a device."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import uuid

ROOT = Path(__file__).resolve().parents[1]
INPUTS = ("App", "Core", "Drivers", "MDK-ARM")
NAME = "01OPS-V3.1"
# Keep the upstream R2 check used by the byte-identical V3 verifier.
PATCH_PARENT = "0331340c59b2efac5c4baed146891be4462a9d12507aabdd12eb42f70f47d0e8"
PARENT = "c5b001fca23aacee18322186dc61d56a7e177a2845878b05c9fe149d191c70ba"
SUFFIXES = (".axf", ".bin", ".hex")


def require(ok, why):
    if not ok:
        raise RuntimeError(why)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def source_inputs(root):
    paths = [root/"ops9.ioc"]
    for part in INPUTS:
        paths += [p for p in (root/part).rglob("*") if p.is_file()]
    return sorted(p.relative_to(root).as_posix() for p in paths)


def source_hash(root, paths):
    manifest = "".join(f"{sha(root/name)}  {name}\n" for name in paths)
    return hashlib.sha256(manifest.encode("utf-8")).hexdigest()


def parse_build(log):
    require("Clean done" in log and "Rebuild target 'ops9'" in log and
            "Using Compiler 'V6.24'" in log and "0 Error(s), 0 Warning(s)" in log, "unclean build log")
    fields = re.search(r"Code=(\d+) RO-data=(\d+) RW-data=(\d+) ZI-data=(\d+)", log)
    require(fields, "missing program size")
    code, ro, rw, zi = map(int, fields.groups())
    require(0 < code+ro+rw <= 38*1024 and 0 < rw+zi <= 11*1024, "memory limit")
    return {"code": code, "ro": ro, "rw": rw, "zi": zi, "rom": code+ro+rw, "ram": rw+zi}


def invoke(tools, out, tag, paths, input_hash):
    target = out/tag
    target.mkdir()
    for name in paths:
        dest = target/name
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(ROOT/name, dest)
    require(source_hash(target, paths) == input_hash, "staging drift")
    project = target/"MDK-ARM/ops9.uvprojx"
    log = out/f"keil_{tag}.log"
    no_window = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    startup = subprocess.STARTUPINFO()
    startup.dwFlags |= subprocess.STARTF_USESHOWWINDOW
    startup.wShowWindow = subprocess.SW_HIDE
    # The same clean rebuild switches as the build-only Keil skill.
    result = subprocess.run([str(tools[0]), "-cr", str(project), "-j0", "-o", str(log),
                             "-t", "ops9"], cwd=project.parent, timeout=300,
                            startupinfo=startup, creationflags=no_window)
    require(result.returncode == 0, f"Keil exit {result.returncode}, see {log}")
    text = log.read_text(encoding="utf-8", errors="replace")
    require(source_hash(target, paths) == input_hash, "compiler modified a source input")
    mem = parse_build(text)
    folder = project.parent/"ops9"
    raw = folder/"ops9.bin"
    subprocess.run([str(tools[1]), "--bin", "--output", raw.name, "ops9.axf"],
                   cwd=folder, check=True, timeout=60, creationflags=no_window)
    require(0 < raw.stat().st_size < 0xF800, "calibration overlap")
    stack = (folder/"ops9.htm").read_text(encoding="utf-8", errors="replace")
    known = re.search(r"Maximum Stack Usage\s*=\s*(\d+) bytes", stack)
    require(known and 0 < int(known[1]) < 2048, "known stack path")
    images = {ext[1:]: sha(folder/("ops9"+ext)) for ext in SUFFIXES}
    print(tag, "clean", mem, images, flush=True)
    return {"directory": tag, "log_sha256": sha(log), "images": images, "memory": mem,
            "known_stack_bytes": int(known[1]), "load_bytes": raw.stat().st_size}


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--keil", type=Path, help="Keil_v5 installation directory")
    cli.add_argument("--out", type=Path, help="new directory outside the source tree")
    cli.add_argument("--compare", action="store_true", help="also require equality with released images")
    args = cli.parse_args()
    keil = args.keil or Path(os.environ.get("LOCALAPPDATA", "."))/"Keil_v5"
    tools = [(keil/n).resolve() for n in ("UV4/UV4.exe", "ARM/ARMCLANG/bin/fromelf.exe")]
    require(os.name == "nt" and all(t.is_file() for t in tools), "specify the Keil root with --keil")
    out = (args.out or ROOT.parent/("rebuild-"+uuid.uuid4().hex[:12])).resolve()
    require(ROOT != out and ROOT not in out.parents and not out.exists(), "use a new external --out path")
    paths = source_inputs(ROOT)
    require(not any(p.endswith((".o", ".axf", ".hex", ".uvoptx", ".map")) for p in paths),
            "start with a clean source tree")
    out.mkdir(parents=True)
    h = source_hash(ROOT, paths)
    builds = [invoke(tools, out, name, paths, h) for name in ("build_A", "second_build_B")]
    require(builds[0]["images"] == builds[1]["images"] and
            builds[0]["memory"] == builds[1]["memory"], "independent clean builds differ")
    a, b = [out/r["directory"]/"MDK-ARM/ops9" for r in builds]
    for ext in SUFFIXES:
        binary = (a/("ops9"+ext)).read_bytes()
        require(binary == (b/("ops9"+ext)).read_bytes(), "byte mismatch "+ext)
        if args.compare:
            require(binary == (ROOT/"firmware"/(NAME+ext)).read_bytes(), "release mismatch "+ext)
    for ext in (".sct", ".map", ".lnp", ".htm"):
        shutil.copyfile(a/("ops9"+ext), out/("ops9"+ext))
    details = {"parent_sha256": PARENT, "patch_parent_sha256": PATCH_PARENT,
               "compiler": "Arm Compiler 6.24", "target": "ops9",
               "project": "MDK-ARM/ops9.uvprojx", "source_hash": h, "source_count": len(paths),
               "command": "UV4.exe -cr MDK-ARM/ops9.uvprojx -j0 -o LOG -t ops9",
               "export": "fromelf --bin --output ops9.bin ops9.axf", "builds": builds}
    (out/"builds.json").write_text(json.dumps(details, indent=2)+"\n", encoding="utf-8", newline="\n")
    print(f"PASS byte-identical HEX, BIN and AXF, results in {out}")


if __name__ == "__main__":
    main()
