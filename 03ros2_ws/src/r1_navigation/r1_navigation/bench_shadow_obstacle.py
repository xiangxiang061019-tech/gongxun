"""ROS2 bench detector for low-reflectivity obstacles."""

from __future__ import annotations

from copy import copy
import json
import math
import struct

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2, PointField

from .shadow_detector import (
    align_profile_to_reference,
    build_angle_profile,
    detect_direct_obstacles,
    detect_shadow_obstacles,
    profile_from_dict,
)


class BenchShadowObstacleNode(Node):
    def __init__(self) -> None:
        super().__init__("r1_bench_shadow_obstacle")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("output_topic", "/r1/bench/shadow_obstacles")
        self.declare_parameter("background_profile_file", "")
        self.declare_parameter("scan_duration_s", 4.0)
        self.declare_parameter("obstacle_diameter_m", 0.050)

        profile_path = str(
            self.get_parameter("background_profile_file").value
        )
        if not profile_path:
            raise ValueError("background_profile_file is required")
        with open(profile_path, encoding="utf-8") as stream:
            self.background = profile_from_dict(json.load(stream))
        self.scan_duration_s = float(
            self.get_parameter("scan_duration_s").value
        )
        self.obstacle_diameter_m = float(
            self.get_parameter("obstacle_diameter_m").value
        )
        self.scans: list[LaserScan] = []
        self.cloud_pub = self.create_publisher(
            PointCloud2, str(self.get_parameter("output_topic").value), 10
        )
        self.create_subscription(
            LaserScan,
            str(self.get_parameter("scan_topic").value),
            self._on_scan,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            f"loaded background profile: {profile_path}"
        )

    def _on_scan(self, scan: LaserScan) -> None:
        self.scans.append(scan)
        if len(self.scans) < 3:
            return
        duration = (
            self.scans[-1].header.stamp.sec
            - self.scans[0].header.stamp.sec
            + (
                self.scans[-1].header.stamp.nanosec
                - self.scans[0].header.stamp.nanosec
            )
            * 1e-9
        )
        if duration < self.scan_duration_s:
            return
        current = build_angle_profile(self.scans)
        _aligned_current, alignment_shift, alignment_score = (
            align_profile_to_reference(self.background, current)
        )
        aligned_scans = []
        for scan in self.scans:
            aligned_scan = copy(scan)
            aligned_scan.angle_min = scan.angle_min - alignment_shift
            aligned_scans.append(aligned_scan)
        direct_obstacles = detect_direct_obstacles(
            aligned_scans,
            background=self.background,
        )
        shadow_obstacles = detect_shadow_obstacles(
            self.background,
            current,
            obstacle_diameter_m=self.obstacle_diameter_m,
            align_rotation=True,
        )
        self.get_logger().info(
            "scan registration "
            f"shift={math.degrees(alignment_shift):.2f}deg "
            f"score={alignment_score:.4f}"
        )
        points = []
        for obstacle in direct_obstacles:
            points.append(
                (
                    obstacle.distance * math.cos(obstacle.center_angle),
                    obstacle.distance * math.sin(obstacle.center_angle),
                    0.05,
                    obstacle.confidence,
                    0.0,
                )
            )
            self.get_logger().info(
                "direct obstacle "
                f"angle={math.degrees(obstacle.center_angle):.2f}deg "
                f"range={obstacle.distance:.3f}m "
                f"intensity={obstacle.intensity:.1f} "
                f"points={obstacle.point_count} "
                f"frames={obstacle.frame_count} "
                f"confidence={obstacle.confidence:.3f}"
            )
        for obstacle in shadow_obstacles:
            distance = obstacle.estimated_range
            x = distance * math.cos(obstacle.center_angle)
            y = distance * math.sin(obstacle.center_angle)
            points.append(
                (
                    x,
                    y,
                    0.05,
                    obstacle.confidence,
                    math.degrees(obstacle.angular_width),
                )
            )
            self.get_logger().info(
                "shadow obstacle "
                f"angle={math.degrees(obstacle.center_angle):.2f}deg "
                f"width={math.degrees(obstacle.angular_width):.2f}deg "
                f"estimated_range={distance:.3f}m "
                f"background={obstacle.background_range_left:.3f}/"
                f"{obstacle.background_range_right:.3f}m "
                f"confidence={obstacle.confidence:.3f}"
            )
        if not direct_obstacles and not shadow_obstacles:
            self.get_logger().info("no stable obstacle")
        self.cloud_pub.publish(
            self._cloud(
                points,
                self.scans[-1].header.frame_id,
                self.get_clock().now().to_msg(),
            )
        )
        self.scans.clear()

    @staticmethod
    def _cloud(
        points: list[tuple[float, float, float, float, float]],
        frame_id: str,
        stamp,
    ) -> PointCloud2:
        cloud = PointCloud2()
        cloud.header.stamp = stamp
        cloud.header.frame_id = frame_id
        cloud.height = 1
        cloud.width = len(points)
        cloud.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(
                name="confidence",
                offset=12,
                datatype=PointField.FLOAT32,
                count=1,
            ),
            PointField(
                name="width_deg",
                offset=16,
                datatype=PointField.FLOAT32,
                count=1,
            ),
        ]
        cloud.point_step = 20
        cloud.row_step = cloud.point_step * cloud.width
        cloud.is_bigendian = False
        cloud.is_dense = True
        cloud.data = b"".join(
            struct.pack("<fffff", *point) for point in points
        )
        return cloud


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BenchShadowObstacleNode()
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
