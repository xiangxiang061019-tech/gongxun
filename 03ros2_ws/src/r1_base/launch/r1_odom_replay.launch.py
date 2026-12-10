import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    replay_file = os.path.join(
        os.path.expanduser("~"),
        "route_sim_20261121",
        "ops_pose_50hz.jsonl",
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "input_file", default_value=replay_file
            ),
            DeclareLaunchArgument("speed_scale", default_value="1.0"),
            DeclareLaunchArgument("loop", default_value="false"),
            DeclareLaunchArgument(
                "wait_for_start", default_value="false"
            ),
            Node(
                package="r1_base",
                executable="odom_replay",
                name="r1_odom_replay",
                output="screen",
                parameters=[
                    {
                        "input_file": LaunchConfiguration("input_file"),
                        "speed_scale": ParameterValue(
                            LaunchConfiguration("speed_scale"),
                            value_type=float,
                        ),
                        "loop": ParameterValue(
                            LaunchConfiguration("loop"),
                            value_type=bool,
                        ),
                        "wait_for_start": ParameterValue(
                            LaunchConfiguration("wait_for_start"),
                            value_type=bool,
                        ),
                    }
                ],
            ),
        ]
    )
