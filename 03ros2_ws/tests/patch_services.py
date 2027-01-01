"""V3.1 offline checks. No systemctl, live camera, display or port 80 access."""

from concurrent.futures import Future
from contextlib import nullcontext
import io
import json
import os
import shutil
import signal
import stat
import subprocess
import sys
import time
from types import SimpleNamespace as NS
from unittest.mock import patch
from urllib.error import HTTPError

import manage
from deployment_checks import LEGACY, NEW, ROOT, Manager, WindowsCopy, ServiceDouble
from patch_motion import reject
from ros_host import Node, done
from r1_ui import kiosk_screen as kiosk
from r1_ui.bridge import Bridge


def deploy(folder):
    assert {"r1-base.service", "r1-map-test.service"}.issubset(LEGACY)
    assert "PartOf=r1-core.service" in (ROOT / "systemd/r1-ui.service").read_text("utf8")
    peer = "r1-old-serial-recorder.service"
    system = ServiceDouble()
    system.rows[peer] = dict(active=True, mode="enabled")
    mgr = (WindowsCopy if os.name == "nt" else Manager)(system, prefix=folder)
    for path in (mgr.home, mgr.units, mgr.data):
        path.mkdir(parents=True)
    release = mgr.home / "releases/first"
    shutil.copytree(ROOT / "systemd", release / "systemd")
    unit = mgr.units / peer
    unit.write_bytes(b"legacy")
    conf = mgr.units / (peer + ".d/override.conf")
    conf.parent.mkdir()
    conf.write_bytes(b"override")
    (mgr.units / "other.service").write_bytes(b"unrelated")
    original = {k: v.copy() for k, v in system.rows.items()}

    def busy():
        assert not any(row["active"] for row in system.rows.values())
        assert not mgr.pointer()
        raise RuntimeError("串口 /dev/ttyS7 占用")

    with patch.object(system, "check_resources", busy):
        reject(lambda: mgr.install("busy", release), "ttyS7", RuntimeError)
    assert all(system.rows[k] == v for k, v in original.items())
    assert not mgr.pointer() and not mgr.read(mgr.pending)
    mgr.install("ready", release)
    plan = json.loads((mgr.data / "ready/plan.json").read_bytes())
    assert plan["rows"][peer] == original[peer] and "other.service" not in plan["rows"]
    assert set(plan["rows"]) == set((*NEW, *LEGACY, peer))
    assert peer + ".d" in plan["files"] and system.rows[peer] == dict(active=False, mode="disabled")
    mgr.rollback()
    assert conf.read_bytes() == b"override" and unit.read_bytes() == b"legacy"
    assert all(system.rows[key] == row for key, row in original.items())
    return dict(
        legacy=len(LEGACY),
        discovered=peer,
        plan=len(plan["rows"]),
        early_rollback=True,
        dropin_restored=True,
        unrelated_unchanged=True,
    )


def ports():
    node = NS(st_mode=stat.S_IFCHR, st_rdev=7001)
    owner = NS(stat=lambda: node, parent=NS(parent=NS(name="118")))
    device = NS(stat=lambda: node)
    proc = NS(glob=lambda _: [owner])
    reject(lambda: manage.check_resources(device, proc), "PID 118", RuntimeError)
    proc.glob = lambda _: []
    checked = []

    def bind(addr):
        checked.append(addr)
        raise OSError(98, "busy")

    sock = NS(setsockopt=lambda *args: None, bind=bind)
    with patch.object(manage.socket, "socket", return_value=nullcontext(sock)):
        reject(lambda: manage.check_resources(device, proc), "TCP :80", RuntimeError)
        sock.bind = checked.append
        manage.check_resources(device, proc)
    assert checked == [("0.0.0.0", 80)] * 2
    return dict(uart=True, tcp=True, free=True)


def health(folder):
    drm = folder / "sys/class/drm"
    node = drm / "card0-HDMI-A-1/status"
    node.parent.mkdir(parents=True)
    simulate = manage.connected_display
    rows = []
    for plug, headless, fault, want in (
        (False, False, NEW[2], True),
        (True, True, NEW[2], True),
        (True, False, NEW[2], False),
        (True, False, "", True),
        (False, True, NEW[0], False),
        (False, True, NEW[1], False),
        (False, True, "rpc", False),
    ):
        node.write_text("connected" if plug else "disconnected", "ascii")
        system = manage.System(headless=headless)
        system.call = lambda cmd, name, **kwargs: "failed" if name == fault else "active"
        stamp = NS(now=0)
        stamp.monotonic = lambda: stamp.now
        stamp.sleep = lambda sec: setattr(stamp, "now", stamp.now + sec)
        with (
            patch.object(manage, "time", stamp),
            patch.object(
                manage,
                "local",
                lambda path: dict(ok=fault != "rpc", connected=True, mission={"run_id": 1}),
            ),
            patch.object(manage, "connected_display", lambda: simulate(drm)),
        ):
            if want:
                system.health()
                assert stamp.now == 4
            else:
                reject(system.health, "未能持续确认", RuntimeError)
                assert stamp.now == 45
        rows.append(dict(plug=plug, headless=headless, offline=fault, accepted=want))
    return rows


def screen_layout():
    outputs = []
    with patch.dict(os.environ, {"DISPLAY": ":99"}):
        for width in (1024, 1280):

            def respond(args, **kw):
                if args[1] == "--query":
                    return NS(
                        stdout=(
                            f"DSI-1 connected primary {width}x600+0+0 normal\n"
                            "HDMI-1 connected 1024x600+0+0 normal\n"
                            "HDMI-2 disconnected"
                        )
                    )
                outputs.append(args)

            with patch.object(kiosk.subprocess, "run", respond):
                assert kiosk.arrange_displays()
            assert outputs[-1] == [
                "xrandr",
                "--output",
                "DSI-1",
                "--auto",
                "--pos",
                "0x0",
                "--output",
                "HDMI-1",
                "--mode",
                "1024x600",
                "--pos",
                f"{width}x0",
            ]
        for text, value in (
            ("DSI-1 disconnected\nHDMI-1 disconnected", False),
            ("DSI-1 connected 1024x600+0+0\nHDMI-1 connected 1024x600+1024+0", True),
            ("screen connected 1024x600+0+0", True),
        ):
            with patch.object(kiosk.subprocess, "run", return_value=NS(stdout=text)) as call:
                assert kiosk.arrange_displays() is value and call.call_count == 1
    assert kiosk.choose_monitor(NS(get_n_monitors=lambda: 0)) is None
    return [a[-1] for a in outputs]


def zero_monitors():
    """Start X successfully but keep GDK at zero monitors for two full retries."""
    callbacks, waits = {}, []
    screen = NS(get_n_monitors=lambda: 0)
    modules = {
        "gi": NS(require_version=lambda *args: None),
        "gi.repository": NS(
            Gtk=NS(init_check=lambda: (True, [])),
            Gdk=NS(Screen=NS(get_default=lambda: screen)),
            GLib=NS(),
        ),
    }

    class Stop:
        stopped = False

        def set(self):
            self.stopped = True

        def is_set(self):
            return self.stopped

        def wait(self, delay):
            waits.append(delay)
            if len(waits) == 2:
                callbacks[signal.SIGTERM](signal.SIGTERM, None)
            assert len(waits) <= 2

    with (
        patch.dict(sys.modules, modules),
        patch.object(kiosk, "threading", NS(Event=Stop)),
        patch.object(kiosk, "arrange_displays", return_value=True),
        patch.object(kiosk.signal, "signal", callbacks.__setitem__),
    ):
        kiosk.main()
    assert waits == [2.0, 2.0] and set(callbacks) == {signal.SIGINT, signal.SIGTERM}
    return waits


def headless():
    env = dict(os.environ, DISPLAY=":65530", PYTHONPATH=os.pathsep.join(map(str, sys.path)))
    # Keep Windows off the real desktop even if X utilities happen to be installed.
    if os.name == "nt":
        env.pop("DISPLAY")
    report = []
    for signame in ("SIGINT", "SIGTERM"):
        if os.name == "nt":
            # Console processes cannot receive Unix signals on Windows. Invoke
            # the installed handler after the second attempt on this host.
            code = """import signal,time
from r1_ui import kiosk_screen as k
first = time.monotonic()
original = k.arrange_displays
def absent():
    assert not original()
    if time.monotonic()-first >= 1.95:
        sig=getattr(signal,'SIGNAL')
        signal.getsignal(sig)(sig,None)
    return False
k.arrange_displays=absent
k.main()
"""
            args = ["-c", code.replace("SIGNAL", signame)]
        else:
            args = ["-m", "r1_ui.kiosk_screen"]
        start = time.monotonic()
        with subprocess.Popen(
            [sys.executable, "-B", *args], env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE
        ) as child:
            try:
                if os.name != "nt":
                    time.sleep(2.3)
                    assert child.poll() is None
                    child.send_signal(getattr(signal, signame))
                stdout, stderr = child.communicate(timeout=10)
                assert child.returncode == 0 and not stdout and not stderr, (
                    child.returncode,
                    stdout,
                    stderr,
                )
            finally:
                if child.poll() is None:
                    child.kill()
                    child.wait()
        elapsed = time.monotonic() - start
        assert elapsed >= 1.95
        report.append(dict(signal=signame, elapsed_s=round(elapsed, 3), native=os.name != "nt"))
    return report


def bridge():
    node = Node()
    with node.install():
        client = Bridge(node)
    results = []

    def submit(goal):
        future = Future()
        results.append(future)
        return done(NS(accepted=True, status=1, get_result_async=lambda: future))

    client.action = NS(server_is_ready=lambda: True, send_goal_async=submit)
    body = dict(zone=1, speed_scale=0.95, route_revision="preview", origin="web", requested_ns=43000)

    def publish(running):
        client.feed.put("mission", dict(run_id=5, running=running, detail="受理"))

    publish(False)
    assert client.start(body)["ok"]
    handle = client.active
    publish(False)
    assert client.active is handle
    reject(lambda: client.start(body), "执行中", RuntimeError)
    publish(True)
    handle.status = 2
    publish(False)
    assert client.active is handle
    client.feed.last -= 650_000_000
    client.observe_link()
    assert client.active is None
    reject(lambda: client.start(body), "未连接", ConnectionError)
    publish(False)
    client.start(body)
    second = client.active
    results[0].set_result(NS(result=NS(message="迟到")))
    assert client.active is second
    second.status = 6
    publish(False)
    assert client.active is None
    client.start(body)
    client.feed.last -= 650_000_000
    publish(False)
    assert client.active is None
    client.start(body)
    client.active.is_active = False
    client.start(body)
    assert len(results) == 5 and client.active
    current = client.active
    # A late error from a goal that has already been retired cannot escape
    # the callback into the ROS executor, or retire a newer goal.
    results[1].set_exception(ConnectionError("server restarted"))
    assert client.active is current and "server restarted" in node.log[-1]
    assert results[-1].cancel()
    assert client.active is None and "比赛结果" in node.log[-1]
    client.start(body)
    results[-1].set_result(NS(result=NS(message="完成")))
    assert client.active is None and node.log[-1] == "完成"

    def conflict(req, timeout):
        assert timeout == 18.0
        msg = json.dumps(dict(ok=False, message="请先完成回零并收回机械臂")).encode()
        raise HTTPError(req.full_url, 409, "Conflict", {}, io.BytesIO(msg))

    with patch.object(kiosk.HTTP, "open", conflict):
        reject(lambda: kiosk.api("zone", {"zone": 1}), "请先完成回零", RuntimeError)
    return dict(
        accepted=len(results),
        late_callback_safe=True,
        disconnect_recovered=True,
        cancelled_result=True,
        failed_result=True,
        duplicate_rejected=True,
        kiosk_409=True,
        timeout_s=18,
    )


def run(folder):
    return dict(
        upgrade=deploy(folder / "plan"),
        ports=ports(),
        health=health(folder),
        xrandr=screen_layout(),
        zero_monitors=zero_monitors(),
        signals=headless(),
        bridge=bridge(),
    )
