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
                "profile_tracking",
                default_value="false",
                description="Use the experimental profile tracker instead of Nav2 MPPI.",
            ),
            DeclareLaunchArgument(
                "corridor_controller", default_value="mppi", choices=["ops", "mppi"],
                description="Corridor controller. profile_tracking=true takes priority.",
            ),
            DeclareLaunchArgument(
                "use_canonical_routes", default_value="true",
                description="Legacy launch argument; missions use Smac Lattice.",
            ),
            DeclareLaunchArgument("ops_center_arcs", default_value="false"),
            DeclareLaunchArgument("ops_fast_route", default_value="false"),
            DeclareLaunchArgument("fast_executor", default_value="f429", choices=["f429","rk"]),
            DeclareLaunchArgument("f429_speed_scale", default_value="0.75", choices=["0.75","0.85","0.90","0.95","1.0"]),
            DeclareLaunchArgument("ops_qr_reverse_speed", default_value="0.0"),
            DeclareLaunchArgument("ops_transport_length_m", default_value="0.0"),
            DeclareLaunchArgument("ops_transport_width_m", default_value="0.0"),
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
                        "profile_tracking": ParameterValue(
                            LaunchConfiguration("profile_tracking"),
                            value_type=bool,
                        ),
                        "corridor_controller": ParameterValue(
                            LaunchConfiguration("corridor_controller"),
                            value_type=str,
                        ),
                        "ops_center_arcs": ParameterValue(
                            LaunchConfiguration("ops_center_arcs"), value_type=bool,
                        ),
                        "ops_fast_route": ParameterValue(LaunchConfiguration("ops_fast_route"), value_type=bool),
                        "fast_executor": ParameterValue(LaunchConfiguration("fast_executor"), value_type=str),
                        "f429_speed_scale": ParameterValue(LaunchConfiguration("f429_speed_scale"), value_type=float),
                        "ops_qr_reverse_speed": ParameterValue(
                            LaunchConfiguration("ops_qr_reverse_speed"), value_type=float,
                        ),
                        "ops_transport_length_m": ParameterValue(
                            LaunchConfiguration("ops_transport_length_m"), value_type=float,
                        ),
                        "ops_transport_width_m": ParameterValue(
                            LaunchConfiguration("ops_transport_width_m"), value_type=float,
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
