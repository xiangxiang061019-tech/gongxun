"""Clock-controlled overlap, blocked disk, atomic save, retention and both real HTTP handlers."""

from contextlib import contextmanager
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
import json
import threading
import time
from types import SimpleNamespace as NS
from unittest.mock import patch
import cv2
import numpy as np
from r1_mission.recorder import Writer, Run, STAGES
from r1_vision.camera import Camera
from r1_base.local_api import LocalHandler
from r1_ui.web_server import Web


def browser(logs, key, jpg):
    core = ThreadingHTTPServer(("127.0.0.1", 0), LocalHandler)
    core.owner = NS(logs=logs)
    worker = threading.Thread(target=core.serve_forever, daemon=True)
    worker.start()

    @contextmanager
    def media(endpoint, params=None, timeout=4.0):
        client = HTTPConnection(*core.server_address, timeout=timeout)
        try:
            client.request("GET", endpoint)
            with client.getresponse() as response:
                yield response
        finally:
            client.close()

    def rpc(endpoint):
        with media(endpoint) as response:
            assert response.status == 200
            return json.load(response)

    web = Web(None, ("127.0.0.1", 0), request=rpc, media=media)
    web.serve()

    def query(path, code=200):
        client = HTTPConnection(*web.server_address, timeout=4.0)
        try:
            client.request("GET", path)
            with client.getresponse() as response:
                assert response.status == code, (response.status, response.reason, path)
                return response.read()
        finally:
            client.close()

    try:
        feed = json.loads(query("/api/runs"))
        assert feed["ok"] and len(feed["runs"]) == 30 and feed["runs"][0]["id"] == key
        assert query("/api/runs/" + key + "/last.jpg") == jpg
        for bad in ("..", "..%2fother", "100002"):
            query("/api/runs/" + bad + "/last.jpg", 404)
    finally:
        web.close()
        core.shutdown()
        core.server_close()
        worker.join(2.0)


def run(folder):
    archive = folder / "archive"
    protected = archive / "run_17"
    protected.mkdir(parents=True)
    (protected / "note.txt").write_text("foreign", encoding="utf-8")
    writer = Writer(archive)
    entered, release = threading.Event(), threading.Event()
    real = writer._write

    def blocked(*args):
        entered.set()
        if not release.wait(5.0):
            raise TimeoutError("disk barrier")
        real(*args)

    tick = 10**12
    clock = lambda: tick
    second = 10**9
    # Camera._offer sees the immutable compressed packet even while the
    # priority wrist consumer preempts publication into the normal ring.
    image = np.full((48, 64, 3), 104, np.uint8)
    jpg = cv2.imencode(".jpg", image)[1].tobytes()
    camera = NS(priority=NS(offer=lambda a: None), clients=0, condition=threading.Condition())
    Camera._offer(camera, jpg, tick, tick + 10, "soe")
    assert camera.last_jpeg == (jpg, tick)
    try:
        with patch.object(writer, "_write", blocked):
            one = Run(writer, "1-stop", tick, clock=clock)
            tick += second
            one.finish(True, "ok")
            assert entered.wait(1.0)
            start = time.perf_counter()
            for i in range(35):
                temp = Run(writer, "2-fly", tick, clock=clock)
                temp.run_id = i + 1
                tick += second
                temp.finish(True, "ok")
            last = Run(writer, "2-fly", tick, clock=clock)
            last.run_id = 36
            origin = tick
            last.interval("drive", origin, origin + 3 * second)
            last.interval("axes", origin + second, origin + 4 * second)
            last.interval("axes", origin + 2 * second, origin + 3 * second)
            last.interval("grip", origin + second, origin + 2 * second)
            tick += 2 * second
            last.stage(STAGES[1])
            tick += 100
            last.event("table", action="window")
            last.event("table", action="onset")
            tick = origin + 4 * second
            for name in STAGES[2:]:
                last.stage(name)
                tick += 100
                last.event("vision", rms_px=0.1, occluded=False, max_mm=0.9)
                last.event("ops", dx_mm=1.0, dy_mm=0.2, dyaw_deg=0.05)
                tick += second - 100
            last.finish(False, "aborted", camera.last_jpeg)
            elapsed = time.perf_counter() - start
            assert not release.is_set() and writer.tasks.qsize() >= 36 and not writer.error
            release.set()
            writer.tasks.join()
        assert writer.dropped == 0 and writer.error == "", writer.error
        docs = writer.recent()["runs"]
        assert len(docs) == 30 and docs[-1]["run_id"] == 7
        assert len(list(archive.glob("run_*/summary.json"))) == 30
        assert (protected / "note.txt").read_text(encoding="utf-8") == "foreign"
        summary = docs[0]
        assert summary["totals"] == dict(
            total_s=10.0,
            drive_s=3.0,
            axes_s=3.0,
            grip_s=1.0,
            wait_s=0.0,
            overlap_s=3.0,
            other_s=6.0,
        )
        assert summary["status"] == "aborted" and summary["jpeg"] and len(summary["stages"]) == 8
        a, b = summary["stages"][:2]
        assert (
            a["overlap_s"] == 2.0
            and b["overlap_s"] == 1.0
            and b["windows"] == 1
            and b["onsets"] == 1
        )
        assert summary["stages"][2]["ops"][0]["dx_mm"] == 1.0
        key = summary["id"]
        assert writer.image(key) == jpg and writer.image("..") is None
        browser(writer, key, jpg)
        return dict(
            total_runs=37,
            retained=len(docs),
            under_stall_ms=elapsed * 1000,
            stages=len(summary["stages"]),
            totals=summary["totals"],
            jpeg_bytes=len(jpg),
            api=True,
            preserved_foreign=True,
            queue_blocked=False,
        )
    finally:
        release.set()
        writer.close()
