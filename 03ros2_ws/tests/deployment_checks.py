"""Rootless rehearsal of deployment, its rollback journal and the installed package shape."""

from __future__ import annotations
from pathlib import Path
import os
import sys
import shutil
import subprocess
import xml.etree.ElementTree as ET
from configparser import ConfigParser
import manage
from manage import Manager, System, NEW, LEGACY, ROOT, atomic


class ServiceDouble(System):
    """Only the systemctl subprocess and HTTP responses are stubbed."""

    def __init__(self):
        self.rows = {
            name: dict(active=i % 3 != 0, mode="enabled" if i % 2 else "disabled")
            for i, name in enumerate((*LEGACY, NEW[1]))
        }
        self.fail = False
        self.interrupt = False
        self.calls = []

    def call(self, *args, optional=False):
        self.calls.append(args)
        cmd, *units = args
        if cmd == "daemon-reload":
            if self.interrupt:
                self.interrupt = False
                raise InterruptedError("power loss")
            return ""
        if cmd in ("show", "is-enabled", "is-active"):
            row = self.rows.get(units[0])
            if not row:
                return "not-found"
            return {
                "show": "loaded",
                "is-enabled": row["mode"],
                "is-active": "active" if row["active"] else "inactive",
            }[cmd]
        for n in units:
            assert n in (*NEW, *LEGACY) or n in self.rows
            row = self.rows.setdefault(n, dict(active=False, mode="disabled"))
            if cmd in ("enable", "disable"):
                row["mode"] = cmd + "d"
            elif cmd in ("start", "stop"):
                row["active"] = cmd == "start"
            else:
                raise AssertionError(args)
        return ""

    def check_resources(self):
        assert all(not self.rows[n]["active"] for n in LEGACY)

    def health(self):
        assert all(self.rows[n] == dict(active=True, mode="enabled") for n in NEW)
        assert all(self.rows[n] == dict(active=False, mode="disabled") for n in LEGACY)
        if self.fail:
            raise RuntimeError("health probe")


class WindowsCopy(Manager):
    """The sandbox has no symlink privilege on Windows. Only the target name is modeled."""

    def pointer(self):
        return self.read(self.current)

    def switch(self, target):
        atomic(self.current, target)


def rehearsal(folder):
    system = ServiceDouble()
    mgr = (WindowsCopy if os.name == "nt" else Manager)(system, prefix=folder)
    for d in (mgr.home, mgr.units, mgr.data):
        d.mkdir(parents=True)
    original = {k: v.copy() for k, v in system.rows.items()}
    for name in original:
        (mgr.units / name).write_bytes(b"original " + name.encode())
    conf = mgr.units / (NEW[1] + ".d")
    conf.mkdir()
    (conf / "old.conf").write_bytes(b"old ExecStart")
    untouched = mgr.units / "local-unrelated.service"
    untouched.write_bytes(b"untouched")

    def tree():
        return {
            p.relative_to(mgr.units): p.read_bytes() for p in mgr.units.rglob("*") if p.is_file()
        }

    orig = tree()

    def deploy(name):
        release = mgr.home / "releases" / name
        release.mkdir(parents=True)
        shutil.copytree(ROOT / "systemd", release / "systemd")
        mgr.install(name, release)
        assert mgr.pointer() == str(release)
        assert not conf.exists()
        assert all((mgr.units / k).read_bytes() == (ROOT / "systemd" / k).read_bytes() for k in NEW)
        assert untouched.read_bytes() == b"untouched"

    deploy("A")
    before = tree()
    system.fail = True
    try:
        deploy("B")
    except RuntimeError as exc:
        assert str(exc) == "health probe"
    else:
        raise AssertionError("failed health check was ignored")
    assert tree() == before and mgr.read(mgr.head) == "A" and not mgr.read(mgr.pending)
    system.fail = False
    deploy("C")
    mgr.rollback()
    assert mgr.pointer().endswith("A") and tree() == before
    system.interrupt = True
    try:
        mgr.rollback()
    except InterruptedError:
        pass
    else:
        raise AssertionError("injected interruption did not fire")
    assert mgr.read(mgr.pending) == "A"
    try:
        mgr.begin("bad")
    except RuntimeError:
        pass
    else:
        raise AssertionError("overwrote uncommitted transaction")
    mgr.rollback()
    assert not mgr.pointer() and not mgr.read(mgr.head) and not mgr.read(mgr.pending)
    assert tree() == orig and all(system.rows[k] == v for k, v in original.items())
    return dict(
        service_calls=len(system.calls),
        health_rollback=True,
        nested_upgrade=True,
        interruption_recovered=True,
        original_files=len(orig),
        symlink_emulated=os.name == "nt",
    )


def scan():
    packages = {"r1_interfaces", "r1_base", "r1_vision", "r1_mission", "r1_ui"}
    src = ROOT / "03ros2_ws/src"
    assert {x.name for x in src.iterdir()} == packages
    services = ROOT / "systemd"
    assert {p.name for p in services.iterdir()} == set(NEW)
    for service in NEW:
        cp = ConfigParser(interpolation=None, strict=False)
        cp.read(services / service, encoding="utf8")
        assert cp["Service"]["User"] == manage.USER
        assert cp["Service"]["ExecStart"].endswith("start.bash " + service[3:-8])
    banned = (
        "nav2",
        "navigation2",
        "getcostmap",
        "clearentirecostmap",
        "costmap",
        "teb",
        "lslidar",
        "laserscan",
        "swap_xy",
        "station_qr",
        "ops-stations-95",
        "canonical_routes",
        "move_to_pose",
        "segmentstatus",
        "motionsegment",
        "motor_debug",
        "dropins932",
        "lidar",
        "odom_replay_node",
    )
    scanned = 0
    for pkg in sorted(packages):
        root = src / pkg
        xml = ET.parse(root / "package.xml").getroot()
        assert xml.findtext("name") == pkg and xml.findtext("version") == "3.2.2"
        assert xml.findtext("export/build_type") == (
            "ament_cmake" if pkg == "r1_interfaces" else "ament_python"
        )
        assert (
            not {e.text for e in xml if "depend" in e.tag and e.text.startswith("r1_")} - packages
        )
        if pkg != "r1_interfaces":
            assert (root / "resource" / pkg).is_file()
        for p in root.rglob("*"):
            if (
                not p.is_file()
                or "__pycache__" in p.parts
                or any(k.endswith(".egg-info") for k in p.parts)
            ):
                continue
            s = p.read_text("utf8")
            data = (str(p.relative_to(src)) + "\n" + s).lower()
            for word in banned:
                if word == "teb":
                    import re

                    forbidden = re.search(r"(?<![a-z0-9])teb(?:_|[^a-z0-9]|$)", data)
                else:
                    forbidden = word in data
                assert not forbidden, (p, word)
            if p.suffix == ".py":
                compile(s, str(p), "exec")
            scanned += 1
    cmake = (src / "r1_interfaces/CMakeLists.txt").read_text("utf8")
    for p in (src / "r1_interfaces").rglob("*"):
        if p.suffix in (".action", ".srv", ".msg"):
            assert cmake.count('"' + p.parent.name + "/" + p.name + '"') == 1
    return dict(packages=sorted(packages), services=list(NEW), scanned=scanned, banned=0)


def build_copy(folder):
    src = folder / "03ros2_ws/src"
    src.mkdir(parents=True)
    for name in ("protocol_v2.json", "r1_proto_v2.json"):
        shutil.copyfile(ROOT / name, folder / name)
    for name in ("r1_base", "r1_vision", "r1_mission", "r1_ui"):
        path = src / name
        shutil.copytree(
            ROOT / "03ros2_ws/src" / name,
            path,
            ignore=shutil.ignore_patterns("*.egg-info", "__pycache__"),
        )
        cmd = [
            sys.executable,
            "-B",
            "setup.py",
            "--quiet",
            "egg_info",
            "build_py",
            "--build-lib",
            "pkg",
            "install_data",
            "--install-dir",
            "payload",
        ]
        if sys.platform.startswith("linux") and name in ("r1_vision", "r1_mission"):
            cmd += ["build_ext", "--build-lib", "pkg"]
        with (folder / (name + ".log")).open("wb") as stream:
            subprocess.run(cmd, cwd=path, stdout=stream, stderr=subprocess.STDOUT, check=True)
        assert (path / "payload/share/ament_index/resource_index/packages" / name).is_file()
        assert (path / "payload/share" / name / "package.xml").is_file()
        assert (path / "pkg" / name / "__init__.py").is_file()
        if sys.platform.startswith("linux") and name in ("r1_vision", "r1_mission"):
            assert len(list((path / "pkg" / name).glob("*.so"))) == 1
    for name in ("protocol_v2.json", "r1_proto_v2.json"):
        assert (src / "r1_base/payload/share/r1_base" / name).read_bytes() == (
            ROOT / name
        ).read_bytes()
    assert (src / "r1_ui/pkg/r1_ui/static/index.html").is_file()
    assert (src / "r1_mission/payload/share/r1_mission/config/competition_field.json").is_file()
    assert (src / "r1_mission/payload/share/r1_mission/launch/core.launch.py").is_file()
    return dict(python_packages=4, manifests=2, native_setuptools=sys.platform.startswith("linux"))


def run(folder):
    report = scan()
    scripts = list(ROOT.glob("*.bash")) + list((ROOT / "deploy").glob("*.bash"))
    bash = os.environ.get("BASH_EXE") or (
        str(Path(os.environ["ProgramFiles"]) / "Git/bin/bash.exe") if os.name == "nt" else "bash"
    )
    for p in scripts:
        subprocess.run([bash, "-n", str(p)], check=True)
    folder = Path(folder).resolve()
    report.update(
        bash=len(scripts),
        transactions=rehearsal(folder / "sandbox"),
        install=build_copy(folder / "pkg"),
    )
    return report
