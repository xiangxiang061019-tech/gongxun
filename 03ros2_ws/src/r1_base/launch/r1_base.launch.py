import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory("r1_base"), "config", "r1_base.yaml"
    )
    return LaunchDescription(
        [
            Node(
                package="r1_base",
                executable="base_node",
                name="r1_base",
                output="screen",
                parameters=[config],
            )
        ]
    )
