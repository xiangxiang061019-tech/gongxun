import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory("r1_mission"), "config", "mission.yaml"
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "publish_map_to_odom", default_value="false"
            ),
            DeclareLaunchArgument(
                "enable_motion_on_start", default_value="false"
            ),
            DeclareLaunchArgument(
                "ops_local_origin", default_value="true"
            ),
            DeclareLaunchArgument(
                "ops_reset_ros_yaw_deg", default_value="0.0"
            ),
            DeclareLaunchArgument(
                "ops_straight", default_value="false",
                description="Select OPS stop-turn-straight controller.",
            ),
            DeclareLaunchArgument(
                "profile_tracking",
                default_value="false",
                description="Use the experimental profile tracker instead of Nav2 MPPI.",
            ),
            DeclareLaunchArgument(
                "use_canonical_routes", default_value="true",
                description="Legacy launch argument; missions use Smac Lattice.",
            ),
            DeclareLaunchArgument(
                "run_log_dir",
                default_value=os.path.expanduser("~/r1_run_logs"),
                description="Directory where per-run telemetry JSON/CSV logs are saved.",
            ),
            DeclareLaunchArgument(
                "run_log_file",
                default_value="",
                description="Optional fixed file path (.json, .jsonl, or .csv) for run logs.",
            ),
            DeclareLaunchArgument(
                "record_trajectory",
                default_value="true",
                description="Record 10 Hz pose, velocity, command and clearance samples.",
            ),
            DeclareLaunchArgument(
                "enable_station_ops",
                default_value="false",
                description="Enable station visual alignment & arm workcell execution.",
            ),
            DeclareLaunchArgument(
                "enable_visual_align",
                default_value="true",
                description="Enable turntable & ring chassis visual fine-alignment.",
            ),
            DeclareLaunchArgument(
                "enable_ops_drift_update",
                default_value="true",
                description="Clear OPS map->odom drift after fixed-station visual precision alignment.",
            ),
            Node(
                package="r1_mission",
                executable="mission_node",
                name="r1_mission",
                output="screen",
                parameters=[
                    {
                        "mission_file": config,
                        "publish_map_to_odom": ParameterValue(
                            LaunchConfiguration("publish_map_to_odom"),
                            value_type=bool,
                        ),
                        "enable_motion_on_start": ParameterValue(
                            LaunchConfiguration("enable_motion_on_start"),
                            value_type=bool,
                        ),
                        "ops_local_origin": ParameterValue(
                            LaunchConfiguration("ops_local_origin"),
                            value_type=bool,
                        ),
                        "ops_reset_ros_yaw_deg": ParameterValue(
                            LaunchConfiguration("ops_reset_ros_yaw_deg"),
                            value_type=float,
                        ),
                        "ops_straight": ParameterValue(
                            LaunchConfiguration("ops_straight"), value_type=bool,
                        ),
                        "profile_tracking": ParameterValue(
                            LaunchConfiguration("profile_tracking"),
                            value_type=bool,
                        ),
                        "run_log_dir": ParameterValue(
                            LaunchConfiguration("run_log_dir"),
                            value_type=str,
                        ),
                        "run_log_file": ParameterValue(
                            LaunchConfiguration("run_log_file"),
                            value_type=str,
                        ),
                        "record_trajectory": ParameterValue(
                            LaunchConfiguration("record_trajectory"),
                            value_type=bool,
                        ),
                        "enable_station_ops": ParameterValue(
                            LaunchConfiguration("enable_station_ops"),
                            value_type=bool,
                        ),
                        "enable_visual_align": ParameterValue(
                            LaunchConfiguration("enable_visual_align"),
                            value_type=bool,
                        ),
                        "enable_ops_drift_update": ParameterValue(
                            LaunchConfiguration("enable_ops_drift_update"),
                            value_type=bool,
                        ),
                    }
                ],
            )
        ]
    )
