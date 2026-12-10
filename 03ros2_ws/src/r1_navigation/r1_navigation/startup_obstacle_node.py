#!/usr/bin/env python3
"""Capture compact obstacles at mission start and publish map-frame points."""

from __future__ import annotations

import math
import struct
import threading
import time

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from .obstacle_utils import (
    cluster_centroid,
    cluster_extent,
    cluster_points,
    obstacle_ring,
)
from .map_shadow_detector import (
    MapGrid,
    detect_map_shadow_obstacles,
)
from .shadow_detector import build_angle_profile


class StartupObstacleNode(Node):
    def __init__(self) -> None:
        super().__init__("r1_startup_obstacle")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("output_topic", "/r1/startup_obstacles")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("scan_duration_s", 4.0)
        self.declare_parameter("cluster_distance_m", 0.08)
        self.declare_parameter("minimum_cluster_points", 4)
        self.declare_parameter("minimum_cluster_frame_count", 2)
        self.declare_parameter("maximum_obstacle_diameter_m", 0.20)
        self.declare_parameter("maximum_obstacle_intensity", 80.0)
        self.declare_parameter("point_voxel_size_m", 0.03)
        self.declare_parameter("robot_filter_radius_m", 0.35)
        self.declare_parameter("marker_radius_m", 0.04)
        self.declare_parameter("field_min_x", -0.15)
        self.declare_parameter("field_max_x", 2.55)
        self.declare_parameter("field_min_y", -0.15)
        self.declare_parameter("field_max_y", 2.55)
        self.declare_parameter("use_map_shadow_detection", True)
        self.declare_parameter("map_shadow_confidence", 0.60)

        self.scan_topic = str(self.get_parameter("scan_topic").value)
        self.map_topic = str(self.get_parameter("map_topic").value)
        self.map_frame = str(self.get_parameter("map_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.scan_duration_s = float(
            self.get_parameter("scan_duration_s").value
        )
        self.cluster_distance_m = float(
            self.get_parameter("cluster_distance_m").value
        )
        self.minimum_cluster_points = int(
            self.get_parameter("minimum_cluster_points").value
        )
        self.minimum_cluster_frame_count = int(
            self.get_parameter("minimum_cluster_frame_count").value
        )
        self.maximum_obstacle_diameter_m = float(
            self.get_parameter("maximum_obstacle_diameter_m").value
        )
        self.maximum_obstacle_intensity = float(
            self.get_parameter("maximum_obstacle_intensity").value
        )
        self.point_voxel_size_m = float(
            self.get_parameter("point_voxel_size_m").value
        )
        self.robot_filter_radius_m = float(
            self.get_parameter("robot_filter_radius_m").value
        )
        self.marker_radius_m = float(
            self.get_parameter("marker_radius_m").value
        )
        self.field_min_x = float(self.get_parameter("field_min_x").value)
        self.field_max_x = float(self.get_parameter("field_max_x").value)
        self.field_min_y = float(self.get_parameter("field_min_y").value)
        self.field_max_y = float(self.get_parameter("field_max_y").value)
        self.use_map_shadow_detection = bool(
            self.get_parameter("use_map_shadow_detection").value
        )
        self.map_shadow_confidence = float(
            self.get_parameter("map_shadow_confidence").value
        )

        self.group = ReentrantCallbackGroup()
        self.scan_service_group = MutuallyExclusiveCallbackGroup()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self._map: OccupancyGrid | None = None
        self.scan_pub = self.create_publisher(
            PointCloud2, str(self.get_parameter("output_topic").value), 10
        )
        self.create_subscription(
            LaserScan,
            self.scan_topic,
            self._on_scan,
            10,
            callback_group=self.group,
        )
        self.create_subscription(
            OccupancyGrid,
            self.map_topic,
            self._on_map,
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
            callback_group=self.group,
        )
        self.create_service(
            Trigger,
            "/r1/startup_scan",
            self._capture,
            callback_group=self.scan_service_group,
        )
        self.create_service(
            Trigger,
            "/r1/clear_startup_scan",
            self._clear,
            callback_group=self.scan_service_group,
        )
        self._scan_lock = threading.Lock()
        self._scans: list[LaserScan] = []
        self._collecting = False
        self.get_logger().info(
            f"startup obstacle capture ready on {self.scan_topic}"
        )

    def _on_scan(self, scan: LaserScan) -> None:
        if not self._collecting:
            return
        with self._scan_lock:
            self._scans.append(scan)
            if len(self._scans) > 100:
                del self._scans[:-100]

    def _on_map(self, message: OccupancyGrid) -> None:
        self._map = message

    def _clear(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        self.scan_pub.publish(self._cloud([]))
        response.success = True
        response.message = "previous scan cleared"
        return response

    def _capture(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        with self._scan_lock:
            self._scans.clear()
            self._collecting = True
        try:
            deadline = time.monotonic() + self.scan_duration_s + 2.0
            start = time.monotonic()
            while (
                time.monotonic() - start < self.scan_duration_s
                and time.monotonic() < deadline
            ):
                time.sleep(0.02)
            with self._scan_lock:
                scans = list(self._scans)
        finally:
            self._collecting = False

        if not scans:
            response.success = False
            response.message = "no LaserScan received"
            return response
        if self._map is None:
            response.success = False
            response.message = "static navigation map is unavailable"
            return response

        points = self._map_points(scans)
        clusters = cluster_points(
            points,
            self.cluster_distance_m,
            self.minimum_cluster_points,
        )
        compact = [
            cluster
            for cluster in clusters
            if (
                0.0 < cluster_extent(cluster) <= self.maximum_obstacle_diameter_m
                and self._is_free_map_point(cluster_centroid(cluster))
                and self._is_dark_obstacle(cluster)
                and len({point[3] for point in cluster})
                >= self.minimum_cluster_frame_count
            )
        ]
        marker_points = []
        for cluster in compact:
            center = cluster_centroid(cluster)
            self.get_logger().info(
                "accepted startup obstacle "
                f"center=({center[0]:.3f},{center[1]:.3f}) "
                f"extent={cluster_extent(cluster):.3f} "
                f"points={len(cluster)} "
                f"frames={len({point[3] for point in cluster})} "
                f"intensity={self._mean_intensity(cluster):.1f}"
            )
            marker_points.extend(
                obstacle_ring(center, self.marker_radius_m)
            )
        map_shadows = (
            self._detect_map_shadows(scans)
            if self.use_map_shadow_detection
            else []
        )
        for center, shadow in map_shadows:
            self.get_logger().info(
                "accepted map-shadow obstacle "
                f"center=({center[0]:.3f},{center[1]:.3f}) "
                f"bearing={math.degrees(shadow.center_angle):.2f}deg "
                f"width={math.degrees(shadow.angular_width):.2f}deg "
                f"estimated_range={shadow.estimated_range:.3f} "
                f"confidence={shadow.confidence:.3f}"
            )
            marker_points.extend(
                obstacle_ring(center, self.marker_radius_m)
            )
        self.scan_pub.publish(self._cloud(marker_points))
        response.success = True
        response.message = (
            f"map_points={len(points)} clusters={len(clusters)} "
            f"compact_clusters={len(compact)} "
            f"map_shadows={len(map_shadows)} "
            f"marker_points={len(marker_points)}"
        )
        self.get_logger().info(response.message)
        return response

    def _is_free_map_point(self, point: tuple[float, float]) -> bool:
        if self._map is None:
            return False
        info = self._map.info
        local_x = point[0] - info.origin.position.x
        local_y = point[1] - info.origin.position.y
        q = info.origin.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        c, s = math.cos(yaw), math.sin(yaw)
        map_x = c * local_x + s * local_y
        map_y = -s * local_x + c * local_y
        column = math.floor(map_x / info.resolution)
        row = math.floor(map_y / info.resolution)
        if (
            column < 0
            or row < 0
            or column >= info.width
            or row >= info.height
        ):
            return False
        return self._map.data[row * info.width + column] == 0

    def _detect_map_shadows(self, scans: list[LaserScan]):
        if self._map is None or not scans:
            return []
        try:
            laser_transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                scans[-1].header.frame_id,
                Time(),
                timeout=Duration(seconds=0.2),
            )
            robot_transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                Time(),
                timeout=Duration(seconds=0.2),
            )
        except Exception as error:
            self.get_logger().warn(f"map-shadow TF unavailable: {error}")
            return []
        info = self._map.info
        q = info.origin.orientation
        map_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        grid = MapGrid(
            width=info.width,
            height=info.height,
            resolution=info.resolution,
            origin_x=info.origin.position.x,
            origin_y=info.origin.position.y,
            origin_yaw=map_yaw,
            data=tuple(self._map.data),
        )
        rotation = laser_transform.transform.rotation
        laser_yaw = math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z),
        )
        translation = laser_transform.transform.translation
        robot = robot_transform.transform.translation
        detected = detect_map_shadow_obstacles(
            build_angle_profile(scans),
            grid,
            sensor_x=translation.x,
            sensor_y=translation.y,
            sensor_yaw=laser_yaw,
            minimum_confidence=self.map_shadow_confidence,
        )
        accepted = []
        for shadow in detected:
            local_x = shadow.estimated_range * math.cos(shadow.center_angle)
            local_y = shadow.estimated_range * math.sin(shadow.center_angle)
            cosine = math.cos(laser_yaw)
            sine = math.sin(laser_yaw)
            point_x = translation.x + cosine * local_x - sine * local_y
            point_y = translation.y + sine * local_x + cosine * local_y
            if not (
                self.field_min_x <= point_x <= self.field_max_x
                and self.field_min_y <= point_y <= self.field_max_y
            ):
                continue
            if math.hypot(point_x - robot.x, point_y - robot.y) < (
                self.robot_filter_radius_m
            ):
                continue
            if not self._is_free_map_point((point_x, point_y)):
                continue
            accepted.append(((point_x, point_y), shadow))
        return accepted

    @staticmethod
    def _mean_intensity(
        cluster: list[tuple[float, float, float, int]],
    ) -> float:
        intensities = [
            point[2]
            for point in cluster
            if len(point) >= 3 and math.isfinite(point[2])
        ]
        if not intensities:
            return math.nan
        return sum(intensities) / len(intensities)

    def _is_dark_obstacle(
        self, cluster: list[tuple[float, float, float, int]]
    ) -> bool:
        intensity = self._mean_intensity(cluster)
        return (
            math.isfinite(intensity)
            and intensity <= self.maximum_obstacle_intensity
        )

    def _map_points(
        self, scans: list[LaserScan]
    ) -> list[tuple[float, float, float, int]]:
        try:
            robot = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, Time()
            )
        except Exception:
            robot = None
        robot_x = robot.transform.translation.x if robot else 0.0
        robot_y = robot.transform.translation.y if robot else 0.0

        result = []
        sample_step = max(1, math.ceil(len(scans) / 60))
        for scan_index, scan in enumerate(scans[::sample_step]):
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.map_frame,
                    scan.header.frame_id,
                    Time.from_msg(scan.header.stamp),
                    timeout=Duration(seconds=0.05),
                )
            except Exception:
                continue
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            yaw = math.atan2(
                2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
                1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z),
            )
            c, s = math.cos(yaw), math.sin(yaw)
            frame_voxels: dict[tuple[int, int], list[float]] = {}
            for index, distance in enumerate(scan.ranges):
                if (
                    not math.isfinite(distance)
                    or distance < scan.range_min
                    or distance > min(scan.range_max, 6.0)
                ):
                    continue
                angle = scan.angle_min + index * scan.angle_increment
                local_x = distance * math.cos(angle)
                local_y = distance * math.sin(angle)
                x = translation.x + c * local_x - s * local_y
                y = translation.y + s * local_x + c * local_y
                if not (
                    self.field_min_x <= x <= self.field_max_x
                    and self.field_min_y <= y <= self.field_max_y
                ):
                    continue
                if math.hypot(x - robot_x, y - robot_y) < self.robot_filter_radius_m:
                    continue
                intensity = (
                    float(scan.intensities[index])
                    if index < len(scan.intensities)
                    and math.isfinite(scan.intensities[index])
                    else math.nan
                )
                key = (
                    math.floor(x / self.point_voxel_size_m),
                    math.floor(y / self.point_voxel_size_m),
                )
                frame_voxels.setdefault(key, []).append(intensity)
            for (column, row), values in frame_voxels.items():
                valid_intensities = [
                    value for value in values if math.isfinite(value)
                ]
                mean_intensity = (
                    sum(valid_intensities) / len(valid_intensities)
                    if valid_intensities
                    else math.nan
                )
                result.append(
                    (
                        (column + 0.5) * self.point_voxel_size_m,
                        (row + 0.5) * self.point_voxel_size_m,
                        mean_intensity,
                        scan_index,
                    )
                )
        return result

    def _cloud(self, points: list[tuple[float, float]]) -> PointCloud2:
        cloud = PointCloud2()
        cloud.header.stamp = self.get_clock().now().to_msg()
        cloud.header.frame_id = self.map_frame
        cloud.height = 1
        cloud.width = len(points)
        cloud.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        cloud.is_bigendian = False
        cloud.point_step = 12
        cloud.row_step = cloud.point_step * cloud.width
        cloud.is_dense = True
        cloud.data = b"".join(
            struct.pack("<fff", x, y, 0.05) for x, y in points
        )
        return cloud


def main(args=None) -> None:
    rclpy.init(args=args)
    node = StartupObstacleNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
