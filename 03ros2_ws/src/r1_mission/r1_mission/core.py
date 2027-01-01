"""One ROS executor with a single physical link, two cameras and one action owner."""

from __future__ import annotations
from dataclasses import asdict
import json
import threading
import time
from urllib.request import Request, build_opener, ProxyHandler
from urllib.error import HTTPError

from r1_base.link import Link
from r1_base.node import BaseNode
from r1_base.local_api import open_rpc, encode
from r1_base.topics import publish
from r1_vision.node import VisionNode
from .supervisor import Supervisor
from .service_gate import ServiceGate


class Button:
    """F429 classifies the debounced hold at 2000 ms. Never time it twice."""

    RESPONSE_S = 2.0

    def __init__(self, owner, origin="http://127.0.0.1"):
        self.owner = owner
        self.url = origin + "/api/mission/start"
        self.http = build_opener(ProxyHandler({}))

    def handle(self, event):
        name, seq, ns = event
        core = self.owner
        if name == "PD1_LONG":
            # V6 performs its own service-reset attempt for the long press.
            if not core.running:
                core.ready_session = None
                core.detail = "PD1 长按 · 等待下位机复机反馈"
            return False
        if (
            name != "PD1_SHORT"
            or core.owner.locked()
            or not core.route
            or not 0 <= time.monotonic_ns() - ns < 350_000_000
        ):
            return False
        r = core.route
        request = Request(
            self.url,
            data=encode(
                dict(
                    origin="pd1", requested_ns=ns, route_revision=r.key, zone=r.zone, speed_scale=r.scale
                )
            ),
            headers={"Content-Type": "application/json", "X-R1-Client": "pd1"},
        )
        try:
            with self.http.open(request, timeout=self.RESPONSE_S) as response:
                return bool(json.load(response)["ok"])
        except HTTPError as exc:
            with exc:
                if not core.running:
                    core.detail = "PD1 · " + json.load(exc).get("message", "发车被拒绝")
        except Exception as exc:
            if not core.running:
                core.detail = "PD1 · " + str(exc)
        return False

    def run(self):
        link = self.owner.link
        while not self.owner.halt.is_set():
            with link.cv:
                if not link.cv.wait_for(lambda: bool(link.events), 0.25):
                    continue
                event = link.events.popleft()
            self.handle(event)


class MissionNode:
    def __init__(self, node, owner, group):
        from rclpy.action import ActionServer, GoalResponse, CancelResponse
        from r1_interfaces.action import RunMission
        from r1_interfaces.srv import SelectStartZone

        self.core = owner

        def goal(request):
            try:
                owner.reserve(
                    request.zone,
                    request.speed_scale,
                    request.route_revision,
                    request.origin,
                    request.requested_ns,
                )
                return GoalResponse.ACCEPT
            except Exception as exc:
                node.get_logger().warning(str(exc))
                return GoalResponse.REJECT

        def cancel(handle):
            try:
                owner.stop("Action 已取消")
            except OSError as exc:
                node.get_logger().error(str(exc))
            return CancelResponse.ACCEPT

        def execute(handle):
            def progress(row):
                if handle.is_cancel_requested:
                    owner.cancel.set()
                    raise InterruptedError("取消比赛")
                handle.publish_feedback(
                    RunMission.Feedback(
                        run_id=row["run_id"],
                        stage=row["stage"],
                        completed=row["completed"],
                        elapsed_s=owner.status()["elapsed_s"],
                    )
                )

            success, message = owner.race(progress)
            if handle.is_cancel_requested:
                handle.canceled()
                success = False
            elif success:
                handle.succeed()
            else:
                handle.abort()
            return RunMission.Result(run_id=owner.run_id, success=success, message=message)

        def select(request, response):
            try:
                response.route_revision = owner.select(request.zone, request.speed_scale)
                response.ok, response.message = True, "路线预览已生成"
            except Exception as exc:
                response.ok, response.message = False, str(exc)
            return response

        self.service = node.create_service(
            SelectStartZone, "/r1/select_start_zone", select, callback_group=group
        )
        self.action = ActionServer(
            node,
            RunMission,
            "/r1/run_mission",
            execute_callback=execute,
            goal_callback=goal,
            cancel_callback=cancel,
            callback_group=group,
        )
        self.timer = node.create_timer(0.050, self.tick)
        self.age = node.create_timer(0.5, self.update_age)
        self.button = Button(owner)
        self.thread = threading.Thread(target=self.button.run, daemon=True, name="pd1")
        self.thread.start()

    def tick(self):
        self.core.emit("mission", self.core.status())

    def update_age(self):
        qr = self.core.qr
        with qr.lock:
            self.core.emit("task_code", asdict(qr.code.aged(time.monotonic_ns())))


def main(args=None):
    import cv2
    import rclpy
    from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
    from rclpy.callback_groups import ReentrantCallbackGroup

    cv2.setNumThreads(1)
    rclpy.init(args=args)
    executor = MultiThreadedExecutor(num_threads=5)
    base, vision, mission = nodes = [rclpy.create_node("r1_" + k) for k in ("base", "vision", "mission")]
    for node in nodes:
        executor.add_node(node)
    cameras = VisionNode(vision)
    broadcast = publish(mission, "mission", "progress")

    def emit(key, row):
        (broadcast if key in ("mission", "progress") else cameras.emit)(key, row)

    owner = Supervisor(Link(), cameras.cameras, emit)
    group = ReentrantCallbackGroup()
    _driver = BaseNode(base, owner.link, ServiceGate(owner), group)
    action = MissionNode(mission, owner, group)
    server = open_rpc(owner)
    try:
        owner.open()
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        owner.close()
        server.shutdown()
        server.server_close()
        executor.shutdown(timeout_sec=2.0)
        action.action.destroy()
        for node in nodes:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
