"""Transactional installation on the target only. Does not alter user calibration."""

from __future__ import annotations
import argparse
import json
import os
from pathlib import Path
from http.client import HTTPConnection
import shutil
import socket
import stat
import subprocess
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parents[1]
NEW = ("r1-core.service", "r1-ui.service", "r1-kiosk.service")
# Include packaged services even when /etc/systemd/system has no local copy.
LEGACY = tuple(
    "r1-" + k + ".service"
    for k in (
        "base",
        "map-test",
        "competition",
        "watchdog",
        "record",
        "stream",
        "vision",
        "qr",
        "camera",
        "board",
        "lidar",
        "upper-web",
    )
)
USER = "youyeetoo"


def exists(path):
    return path.is_symlink() or path.exists()


def copy(source, dest):
    if source.is_symlink():
        dest.symlink_to(os.readlink(source))
    elif source.is_dir():
        shutil.copytree(source, dest, symlinks=True)
    else:
        shutil.copy2(source, dest)


def atomic(path, text):
    tmp = path.with_name("." + path.name + "-" + uuid.uuid4().hex)
    with tmp.open("x", encoding="utf8", newline="\n") as f:
        f.write(text + "\n")
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)
    if sys.platform.startswith("linux"):
        fd = os.open(path.parent, os.O_DIRECTORY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)


def local(endpoint):
    conn = HTTPConnection("127.0.0.1", 80, timeout=2.0)
    try:
        conn.request("GET", "/api/" + endpoint)
        with conn.getresponse() as r:
            if r.status != 200:
                raise OSError("HTTP " + str(r.status))
            return json.load(r)
    finally:
        conn.close()


def connected_display(drm=Path("/sys/class/drm")):
    for status in drm.glob("card*-*/status"):
        try:
            if status.read_text("ascii").strip() == "connected":
                return True
        except OSError:
            continue  # A connector can disappear during the enumeration.
    return False


def check_resources(device=Path("/dev/ttyS7"), proc=Path("/proc")):
    # Check the device ID, including aliases, without opening or resetting UART.
    try:
        port = device.stat()
    except OSError as exc:
        raise RuntimeError(f"无法检查串口 {device}，请确认设备节点和权限") from exc
    if not stat.S_ISCHR(port.st_mode):
        raise RuntimeError(f"{device} 不是串口字符设备")
    for handle in proc.glob("[0-9]*/fd/*"):
        try:
            info = handle.stat()
        except (FileNotFoundError, ProcessLookupError):
            continue
        except OSError as exc:
            raise RuntimeError(f"无法核验 {device} 占用，无法检查 {handle}") from exc
        if stat.S_ISCHR(info.st_mode) and info.st_rdev == port.st_rdev:
            raise RuntimeError(f"串口 {device} 仍被进程 PID {handle.parent.parent.name} 占用，请先停止占用程序")
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(("0.0.0.0", 80))
    except OSError as exc:
        raise RuntimeError("TCP :80 已被占用或无绑定权限，请先检查 Web 服务") from exc


class System:
    def __init__(self, *, headless=False):
        self.headless = headless

    def check_resources(self):
        check_resources()

    def call(self, *args, optional=False):
        proc = subprocess.run(
            ["/usr/bin/systemctl", *args],
            text=True,
            timeout=60,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        if proc.returncode and not optional:
            raise RuntimeError(proc.stderr or str(args))
        return proc.stdout.strip()

    def status(self, name):
        mode = self.call("is-enabled", name, optional=True)
        load = self.call("show", name, "--property=LoadState", "--value")
        if load == "not-found":
            return None
        return dict(
            active=self.call("is-active", name, optional=True) in ("active", "activating"), mode=mode
        )

    def stop(self, name):
        row = self.status(name)
        if not row:
            return
        if row["active"]:
            self.call("stop", name)
        if row["mode"] in ("enabled", "enabled-runtime"):
            option = ["--runtime"] if row["mode"] == "enabled-runtime" else []
            self.call(*option, "disable", name)

    def restore(self, rows):
        for name, row in rows.items():
            if row and row["mode"] in ("enabled", "enabled-runtime"):
                option = ["--runtime"] if row["mode"] == "enabled-runtime" else []
                self.call(*option, "enable", name)
        for name, row in rows.items():
            if row and row["active"]:
                self.call("start", name)

    def health(self):
        until = time.monotonic() + 45.0
        ok = 0
        while time.monotonic() < until:
            try:
                status = local("status")
                if (
                    status.get("connected")
                    and status.get("mission")
                    and local("config").get("ok")
                    and all(self.call("is-active", name, optional=True) == "active" for name in NEW[:2])
                    and (
                        self.headless
                        or not connected_display()
                        or self.call("is-active", NEW[2], optional=True) == "active"
                    )
                ):
                    ok += 1
                    if ok >= 5:
                        return
                else:
                    ok = 0
            except (OSError, ValueError):
                ok = 0
            time.sleep(1.0)
        raise RuntimeError("未能持续确认核心、网页、私有通道、ROS 比赛状态或已连接屏幕的显示服务")


class Manager:
    def __init__(self, system, *, prefix=Path("/")):
        self.system = system
        self.home = prefix / "opt/r1-v3"
        self.units = prefix / "etc/systemd/system"
        self.data = prefix / "etc/r1-v3/transactions"
        self.head = self.data / "current"
        self.pending = self.data / "pending"
        self.current = self.home / "current"

    def pointer(self):
        if self.current.is_symlink():
            return os.readlink(self.current)
        if exists(self.current):
            raise RuntimeError("current 已存在且不是软链接，停止部署")
        return ""

    def switch(self, target):
        if target:
            tmp = self.home / ("next-" + uuid.uuid4().hex)
            tmp.symlink_to(target, target_is_directory=True)
            os.replace(tmp, self.current)
        elif self.current.is_symlink():
            self.current.unlink()

    @staticmethod
    def read(path):
        return path.read_text("utf8").strip() if path.is_file() else ""

    def begin(self, label):
        if self.read(self.pending):
            raise RuntimeError("上次切换未完成，请先运行 rollback.bash")
        prev = self.read(self.head)
        folder = self.data / label
        before = folder / "before"
        before.mkdir(parents=True)
        discovered = sorted(
            p.name for p in self.units.glob("r1-*.service")
            if p.name not in NEW and (p.is_file() or p.is_symlink())
        )
        names = NEW + tuple(dict.fromkeys((*LEGACY, *discovered)))
        rows = {name: self.system.status(name) for name in names}
        filenames = [n + s for n in names for s in ("", ".d")]
        for name in filenames:
            path = self.units / name
            if exists(path):
                copy(path, before / name)
        info = dict(rows=rows, files=filenames, previous=prev, target=self.pointer())
        atomic(folder / "plan.json", json.dumps(info, ensure_ascii=False, indent=2))
        atomic(self.pending, label)
        return folder

    def displace(self, folder, name):
        path = self.units / name
        if exists(path):
            dst = folder / ("saved-" + uuid.uuid4().hex)
            dst.mkdir()
            os.replace(path, dst / name)

    def install(self, label, release):
        folder = self.begin(label)
        try:
            plan = json.loads((folder / "plan.json").read_bytes())
            legacy = [name for name in plan["rows"] if name not in NEW]
            for name in (*reversed(NEW), *legacy):
                self.system.stop(name)
            # Old R1 owners have released their leases. Any remaining owner
            # is not ours to stop. Abort before installing or switching files.
            self.system.check_resources()
            for name in NEW:
                self.displace(folder, name)
                self.displace(folder, name + ".d")
                copy(release / "systemd" / name, self.units / name)
                (self.units / name).chmod(0o644)
            self.switch(str(release))
            self.system.call("daemon-reload")
            self.system.call("enable", *NEW)
            self.system.call("start", *NEW[:2])
            # Always start the hotplug listener. Health decides whether it is required.
            self.system.call("start", NEW[2], optional=True)
            self.system.health()
            atomic(self.head, label)
            atomic(self.pending, "")
        except BaseException:
            self.rollback()
            raise

    def rollback(self):
        label = self.read(self.pending) or self.read(self.head)
        if not label or Path(label).name != label or label.startswith("."):
            raise RuntimeError("没有可回滚的部署记录")
        folder = self.data / label
        info = json.loads((folder / "plan.json").read_bytes())
        atomic(self.pending, label)
        for name in reversed(NEW):
            self.system.stop(name)
        for name in info["files"]:
            prior = folder / "before" / name
            self.displace(folder, name)
            if exists(prior):
                copy(prior, self.units / name)
        self.switch(info["target"])
        self.system.call("daemon-reload")
        self.system.restore(info["rows"])
        atomic(self.head, info["previous"])
        atomic(self.pending, "")
        print("恢复完成", label)

    def stage(self, label):
        import pwd

        account = pwd.getpwnam(USER)
        release = self.home / "releases" / label
        release.mkdir(parents=True)
        names = [line.split("  ", 1)[1] for line in (ROOT / "SHA256SUMS").read_text("utf8").splitlines()]
        for name in [*names, "SHA256SUMS"]:
            if Path(name).is_absolute() or ".." in Path(name).parts or (ROOT / name).is_symlink():
                raise ValueError(name)
            dest = release / name
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / name, dest)
            dest.chmod(0o755 if dest.suffix == ".bash" else 0o644)
        ws = release / "03ros2_ws"
        for path in (ws, *ws.rglob("*")):
            os.chown(path, account.pw_uid, account.pw_gid)
        subprocess.run(
            [
                "runuser",
                "-u",
                USER,
                "--",
                "env",
                "-i",
                "HOME=" + account.pw_dir,
                "USER=" + USER,
                "LANG=C.UTF-8",
                "PATH=/usr/local/bin:/usr/bin:/bin",
                "/bin/bash",
                "build.bash",
            ],
            cwd=release,
            check=True,
        )
        return release


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=["deploy", "rollback"])
    parser.add_argument(
        "--plan", action="store_true", help="Print the operations without contacting any service"
    )
    parser.add_argument("--headless", action="store_true", help="无屏部署，仍启动显示热插拔等待进程")
    args = parser.parse_args()
    if args.plan:
        print(args.command, NEW, "/opt/r1-v3/current", "/etc/r1-v3/transactions")
        return
    if not sys.platform.startswith("linux") or os.geteuid() != 0:
        raise SystemExit("仅在已停稳的目标机上执行 sudo bash " + args.command + ".bash")
    import fcntl

    os.umask(0o022)
    manager = Manager(System(headless=args.headless))
    manager.data.mkdir(mode=0o700, parents=True, exist_ok=True)
    manager.home.mkdir(parents=True, exist_ok=True)
    with (manager.data / "lock").open("ab") as lock:
        fcntl.flock(lock, fcntl.LOCK_NB | fcntl.LOCK_EX)
        if args.command == "deploy":
            label = time.strftime("%Y%m%d-%H%M%S") + "-" + uuid.uuid4().hex[:8]
            release = manager.stage(label)
        current = manager.system.status(NEW[0])
        if current and current["active"]:
            try:
                busy = local("status").get("mission", {}).get("running") or local("config").get(
                    "activity"
                )
            except (OSError, ValueError):
                if args.command == "deploy":
                    raise RuntimeError("无法核验当前 V3 活动状态")
            else:
                if busy:
                    raise RuntimeError("有动作正在执行，请先停稳")
        if args.command == "rollback":
            manager.rollback()
        else:
            manager.install(label, release)
            print("V3 服务就绪，请完成赛前体检", label)


if __name__ == "__main__":
    main()
