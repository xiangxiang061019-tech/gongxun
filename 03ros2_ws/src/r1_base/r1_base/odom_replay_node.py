#!/usr/bin/env python3
"""Publish recorded OPS poses as ROS2 /odom without touching the board."""

from __future__ import annotations

import json
import math
import time

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from .conversions import (
    Pose2D,
    Twist2D,
    odom_delta_to_body_velocity,
    ops_pose_to_odom,
)


def load_ops_samples(filename: str) -> list[dict]:
    with open(filename, "r", encoding="utf-8") as stream:
        first = stream.read(1)
        stream.seek(0)
        if first == "[":
            samples = json.load(stream)
        else:
            samples = [
                json.loads(line)
                for line in stream
                if line.strip()
            ]
    if not isinstance(samples, list) or len(samples) < 2:
        raise ValueError("OPS replay file must contain at least two samples")
    return samples


class OdomReplay(Node):
    def __init__(self) -> None:
        super().__init__("r1_odom_replay")
        self.declare_parameter(
            "input_file",
            "/home/youyeetoo/route_sim_20261121/ops_pose_50hz.jsonl",
        )
        self.declare_parameter("speed_scale", 1.0)
        self.declare_parameter("loop", False)
        self.declare_parameter("publish_rate_hz", 50.0)
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("path_topic", "/replay/path")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("ops_yaw_offset_deg", 90.0)
        self.declare_parameter("twist_filter_alpha", 0.35)
        self.declare_parameter("wait_for_start", False)
        self.declare_parameter("start_service", "/replay/start")

        p = self.get_parameter
        self.input_file = str(p("input_file").value)
        self.speed_scale = float(p("speed_scale").value)
        self.loop = bool(p("loop").value)
        self.publish_rate_hz = float(p("publish_rate_hz").value)
        self.odom_frame = str(p("odom_frame").value)
        self.base_frame = str(p("base_frame").value)
        self.ops_yaw_offset_deg = float(p("ops_yaw_offset_deg").value)
        self.twist_filter_alpha = float(p("twist_filter_alpha").value)
        self.playing = not bool(p("wait_for_start").value)

        self.samples = load_ops_samples(self.input_file)
        self.index = 0
        self.simulation_time = 0.0
        self.wall_time = time.monotonic()
        self.finished = False
        self.last_path_index = -1
        self.previous_pose: Pose2D | None = None
        self.previous_sample_time: float | None = None
        self.twist = Twist2D(0.0, 0.0, 0.0)

        self.odom_pub = self.create_publisher(
            Odometry, str(p("odom_topic").value), 20
        )
        self.path_pub = self.create_publisher(
            Path, str(p("path_topic").value), 10
        )
        self.pose_valid_pub = self.create_publisher(
            Bool, "/r1/base/pose_valid", 10
        )
        self.start_srv = self.create_service(
            Trigger,
            str(p("start_service").value),
            self._start_replay,
        )
        self.tf_broadcaster = TransformBroadcaster(self)
        self.path = Path()
        self.path.header.frame_id = self.odom_frame
        self.create_timer(
            1.0 / max(self.publish_rate_hz, 1.0), self._tick
        )
        self.get_logger().info(
            f"loaded {len(self.samples)} OPS samples from {self.input_file}"
        )

    @staticmethod
    def _wrap(value: float) -> float:
        return math.atan2(math.sin(value), math.cos(value))

    def _sample_pose(self, sample: dict) -> Pose2D:
        return ops_pose_to_odom(
            float(sample["x"]),
            float(sample["y"]),
            round(float(sample["yaw"]) * 1000.0),
            x_sign=1.0,
            y_sign=1.0,
            yaw_sign=1.0,
            yaw_offset_deg=self.ops_yaw_offset_deg,
            x_offset_m=0.0,
            y_offset_m=0.0,
        )

    def _reset_replay(self) -> None:
        self.index = 0
        self.simulation_time = 0.0
        self.wall_time = time.monotonic()
        self.finished = False
        self.last_path_index = -1
        self.previous_pose = None
        self.previous_sample_time = None
        self.twist = Twist2D(0.0, 0.0, 0.0)
        self.path = Path()
        self.path.header.frame_id = self.odom_frame

    def _start_replay(self, _request, response):
        if not self.playing or self.finished:
            self._reset_replay()
            self.playing = True
            response.success = True
            response.message = "OPS replay started"
            self.get_logger().info(response.message)
        else:
            response.success = True
            response.message = "OPS replay is already running"
        return response

    def _tick(self) -> None:
        wall_now = time.monotonic()
        if self.playing and not self.finished:
            self.simulation_time += (
                wall_now - self.wall_time
            ) * self.speed_scale
        self.wall_time = wall_now

        while (
            self.index + 1 < len(self.samples)
            and float(self.samples[self.index + 1]["t"])
            <= self.simulation_time
        ):
            self.index += 1

        sample = self.samples[self.index]
        pose = self._sample_pose(sample)
        sample_time = float(sample["t"])
        if self.previous_pose is not None and self.previous_sample_time is not None:
            dt = sample_time - self.previous_sample_time
            if dt > 0.0 and dt <= 0.5:
                raw = odom_delta_to_body_velocity(
                    self.previous_pose, pose, dt
                )
                alpha = max(0.0, min(1.0, self.twist_filter_alpha))
                self.twist = Twist2D(
                    alpha * raw.vx + (1.0 - alpha) * self.twist.vx,
                    alpha * raw.vy + (1.0 - alpha) * self.twist.vy,
                    alpha * raw.wz + (1.0 - alpha) * self.twist.wz,
                )
            else:
                self.twist = Twist2D(0.0, 0.0, 0.0)
        else:
            self.twist = Twist2D(0.0, 0.0, 0.0)
        self.previous_pose = pose
        self.previous_sample_time = sample_time

        stamp = self.get_clock().now().to_msg()
        message = Odometry()
        message.header.stamp = stamp
        message.header.frame_id = self.odom_frame
        message.child_frame_id = self.base_frame
        message.pose.pose.position.x = pose.x
        message.pose.pose.position.y = pose.y
        message.pose.pose.orientation.z = math.sin(pose.yaw / 2.0)
        message.pose.pose.orientation.w = math.cos(pose.yaw / 2.0)
        message.twist.twist.linear.x = self.twist.vx
        message.twist.twist.linear.y = self.twist.vy
        message.twist.twist.angular.z = self.twist.wz
        message.pose.covariance[0] = 0.0004
        message.pose.covariance[7] = 0.0004
        message.pose.covariance[35] = 0.0009
        message.twist.covariance[0] = 0.01
        message.twist.covariance[7] = 0.01
        message.twist.covariance[35] = 0.01
        self.odom_pub.publish(message)
        valid = Bool()
        valid.data = True
        self.pose_valid_pub.publish(valid)

        transform = TransformStamped()
        transform.header = message.header
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x = pose.x
        transform.transform.translation.y = pose.y
        transform.transform.rotation = message.pose.pose.orientation
        self.tf_broadcaster.sendTransform(transform)

        if self.last_path_index != self.index:
            path_pose = PoseStamped()
            path_pose.header = message.header
            path_pose.pose = message.pose.pose
            self.path.poses.append(path_pose)
            self.path_pub.publish(self.path)
            self.last_path_index = self.index

        if self.index == len(self.samples) - 1 and not self.finished:
            if self.loop:
                self._reset_replay()
            else:
                self.finished = True
                self.get_logger().info("OPS /odom replay finished")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OdomReplay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
