"""Exercise the real preview HTTP handler, including updates from other clients."""

from concurrent.futures import ThreadPoolExecutor
from http.client import HTTPConnection
import json
from threading import Event
from types import SimpleNamespace
from unittest.mock import patch

from r1_ui.web_server import Feed, Web
from r1_mission.route import preview
from r1_mission.field_layout import default_layout


def check():
    layout = default_layout()
    layout["obstacles"].append(
        dict(id="trial", shape="rect", x_mm=760, y_mm=700, width_mm=50, height_mm=90)
    )
    route = preview(default_layout(), 2, 0.95).document
    feed = Feed()
    state = dict(
        zone=2, speed_scale=0.95, running=False, run_id=9, route_revision=route["route_revision"]
    )
    draft = dict(layout=layout, route_revision=state["route_revision"], flyby_qr=True)
    calls = []

    def rpc(path, body):
        calls.append((path, body))
        return dict(ok=True)

    web = Web(SimpleNamespace(feed=feed), ("127.0.0.1", 0), request=rpc)
    web.serve()

    def post(data, status=200, *, origin=None, endpoint="route/preview"):
        conn = HTTPConnection(*web.server_address, timeout=8)
        try:
            headers = {"Content-Type": "application/json", "X-R1-Client": "web"}
            if origin:
                headers["Origin"] = origin
            conn.request("POST", "/api/" + endpoint, json.dumps(data), headers)
            with conn.getresponse() as res:
                row = json.load(res)
                assert res.status == status and row["ok"] == (status == 200), row
                return row
        finally:
            conn.close()

    entered, finish = Event(), Event()

    def blocked(*args, **kw):
        entered.set()
        assert finish.wait(5)
        return preview(*args, **kw)

    try:
        post(draft, 400)
        feed.put("mission", state)
        post(draft, 400, origin="http://foreign.invalid")
        post(dict(draft, zone=1), 400)
        post(dict(draft, route_revision="expired"), 400)
        post(dict(draft, flyby_qr=False), 400)
        post(dict(draft, layout={}), 400)
        feed.put("mission", dict(state, running=True))
        post(draft, 400)
        feed.put("mission", state)
        result = post(draft)
        expected = preview(layout, 2, 0.95).document
        doc = result["preview"]
        assert set(doc) == {"legs", "points", "flyby", "qr_fallback", "solids"}
        assert (
            doc == json.loads(json.dumps({k: expected[k] for k in doc})) and result["plan_ms"] > 0
        )
        with patch("r1_mission.route.preview", blocked), ThreadPoolExecutor(max_workers=1) as pool:
            feed.put("mission", state)
            pending = pool.submit(post, draft, 400)
            try:
                assert entered.wait(2)
                post(draft, 400)
                post({}, endpoint="stop")
                # Even a complete race between before/after checks invalidates a request.
                feed.put("mission", dict(state, run_id=10))
            finally:
                finish.set()
            pending.result(5)
        assert calls == [("/stop", {})] and feed.snapshot()[1]["mission"]["run_id"] == 10
        feed.put("mission", dict(state, run_id=10, zone=0, route_revision=""))
        recovered = post(dict(draft, route_revision="", flyby_qr=False))["preview"]
        assert recovered["flyby"] is None and len(recovered["legs"]) == 8
        return dict(success=2, rejected=9, commands=0, parallel_stop=True, late_rejected=True)
    finally:
        finish.set()
        web.close()
