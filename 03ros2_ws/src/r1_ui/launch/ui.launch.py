import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_dir = get_package_share_directory("r1_ui")
    return LaunchDescription(
        [
            Node(
                package="r1_ui",
                executable="ui_bridge",
                name="r1_ui_bridge",
                output="screen",
                parameters=[
                    os.path.join(
                        package_dir, "config", "r1_ui.yaml"
                    )
                ],
            )
        ]
    )
