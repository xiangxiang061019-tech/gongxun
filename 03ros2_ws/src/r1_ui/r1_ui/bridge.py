"""The HTTP path is a ROS action client. It never sends UART traffic."""

from __future__ import annotations
import threading
from r1_base.topics import TOPICS, channel, record
from .web_server import Web, Feed


def finish(future, timeout):
    ready = threading.Event()
    future.add_done_callback(lambda _: ready.set())
    if not ready.wait(timeout):
        raise TimeoutError("等待应答超时，请检查状态，勿重复点击")
    return future.result()


class Bridge:
    def __init__(self, node):
        from rclpy.action import ActionClient
        from r1_interfaces.action import RunMission
        from r1_interfaces.srv import SelectStartZone

        self.node = node
        self.lock = threading.Lock()
        # Do not block the ROS executor on the HTTP thread waiting for an ACK.
        self.goals = threading.Lock()
        self.active = None
        self.result = None
        self.running_seen = False
        self.feed = Feed(self.reconcile)
        self.action = ActionClient(node, RunMission, "/r1/run_mission")
        self.select = node.create_client(SelectStartZone, "/r1/select_start_zone")
        self.Goal, self.Request = RunMission.Goal, SelectStartZone.Request
        self.subs = []
        self.watchdog = node.create_timer(0.25, self.observe_link)
        for key in TOPICS:
            kind, path, qos = channel(key)
            self.subs.append(node.create_subscription(kind, path, self.receiver(key), qos))

    def receiver(self, key):
        def update(msg):
            self.feed.put(key, record(msg))

        return update

    def observe_link(self):
        if self.active is not None:
            self.feed.snapshot()

    def reconcile(self, connected, mission):
        with self.goals:
            handle = self.active
            if handle is None:
                return
            running = mission.get("running")
            if running:
                self.running_seen = True
            # ACCEPTED can precede the first running publication. A cached
            # idle state alone must never re-enable the start button.
            inactive = (
                getattr(handle, "status", None) in (4, 5, 6)
                or getattr(handle, "is_active", None) is False
                or (self.result is not None and self.result.done())
                or (self.running_seen and getattr(handle, "status", None) in (None, 0)
                    and getattr(handle, "is_active", None) is not True)
                or not self.action.server_is_ready()
            )
            if not connected or (running is False and inactive):
                self.active = self.result = None
                self.running_seen = False

    def start(self, body):
        if not self.lock.acquire(False):
            raise RuntimeError("已有发车请求")
        try:
            _, view = self.feed.snapshot()
            if not view["connected"]:
                raise ConnectionError("未连接比赛节点")
            if view.get("mission", {}).get("running") or self.active or not self.action.server_is_ready():
                raise RuntimeError("比赛执行中或 Action 未上线")
            handle = finish(self.action.send_goal_async(self.Goal(**body)), 1.5)
            if not handle.accepted:
                _, view = self.feed.snapshot()
                raise RuntimeError("发车被拒绝 · " + view["mission"]["detail"])
            result = handle.get_result_async()
            with self.goals:
                self.active, self.result = handle, result
                self.running_seen = False
            result.add_done_callback(lambda future: self.ended(handle, future))
            return dict(ok=True, message="已受理，等待清零与回读")
        finally:
            self.lock.release()

    def ended(self, handle, future):
        try:
            reply = future.result()
            if reply is None:
                self.node.get_logger().warning("比赛结果请求已取消，请核对核心状态")
            else:
                self.node.get_logger().info(reply.result.message)
        except Exception as exc:
            # A cancelled or failed result must not terminate the ROS executor.
            self.node.get_logger().warning(f"比赛结果未收到，请核对核心状态 · {exc}")
        finally:
            # A delayed result from the old core must not clear the next goal.
            with self.goals:
                if self.active is handle:
                    self.active = self.result = None
                    self.running_seen = False

    def zone(self, body):
        if (
            type(body["zone"]) != int
            or body["zone"] not in (1, 2)
            or type(body["speed_scale"]) not in (float, int)
            or not 0.5 <= body["speed_scale"] <= 1.0
        ):
            raise ValueError("请选择启停区及速度")
        if not self.select.service_is_ready():
            raise RuntimeError("路线服务未上线")
        msg = self.Request(zone=body["zone"], speed_scale=float(body["speed_scale"]))
        answer = finish(self.select.call_async(msg), 15.0)
        if not answer.ok:
            raise RuntimeError(answer.message)
        return dict(ok=True, message=answer.message, route_revision=answer.route_revision)


def main(args=None):
    import rclpy
    from rclpy.executors import ExternalShutdownException

    rclpy.init(args=args)
    node = rclpy.create_node("r1_ui")
    web = Web(Bridge(node))
    web.serve()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        web.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
