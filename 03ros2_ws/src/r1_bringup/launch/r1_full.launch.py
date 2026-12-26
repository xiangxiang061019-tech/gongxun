from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_replay = LaunchConfiguration("use_replay")
    start_lidar = LaunchConfiguration("start_lidar")
    start_navigation = LaunchConfiguration("start_navigation")
    start_mission = LaunchConfiguration("start_mission")
    publish_static_map_odom = LaunchConfiguration(
        "publish_static_map_odom"
    )
    publish_map_to_odom = LaunchConfiguration("publish_map_to_odom")
    replay_file = LaunchConfiguration("replay_file")
    replay_speed = LaunchConfiguration("replay_speed")
    replay_wait_for_start = LaunchConfiguration(
        "replay_wait_for_start"
    )
    motion_enabled = LaunchConfiguration("motion_enabled")
    manage_base_motion = LaunchConfiguration("manage_base_motion")
    ops_local_origin = LaunchConfiguration("ops_local_origin")
    ops_reset_ros_yaw_deg = LaunchConfiguration(
        "ops_reset_ros_yaw_deg"
    )
    run_log_dir = LaunchConfiguration("run_log_dir")
    run_log_file = LaunchConfiguration("run_log_file")
    record_trajectory = LaunchConfiguration("record_trajectory")
    corridor_controller = LaunchConfiguration("corridor_controller")
    profile_tracking = LaunchConfiguration("profile_tracking")
    enable_station_ops = LaunchConfiguration("enable_station_ops")
    enable_visual_align = LaunchConfiguration("enable_visual_align")

    # planner_server and controller_server own the global and local costmaps.
    # The action-only nodes can stay down when F429 owns the complete route.
    minimal_stack = [
        "'", LaunchConfiguration("fast_executor"), "' == 'f429' and '",
        LaunchConfiguration("ops_fast_route"), "' in ('true','True','1') and '",
        corridor_controller, "' == 'ops' and '", profile_tracking,
        "' not in ('true','True','1') and '", use_replay, "' not in ('true','True','1')",
    ]

    def enabled(name):
        return IfCondition(
            PythonExpression(
                ["'", LaunchConfiguration(name), "' in ('true', 'True', '1')"]
            )
        )

    def disabled(name):
        return UnlessCondition(
            PythonExpression(
                ["'", LaunchConfiguration(name), "' in ('true', 'True', '1')"]
            )
        )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_replay", default_value="false"),
            DeclareLaunchArgument("start_lidar", default_value="false"),
            DeclareLaunchArgument("start_navigation", default_value="true"),
            DeclareLaunchArgument("start_mission", default_value="true"),
            DeclareLaunchArgument(
                "publish_static_map_odom", default_value="false"
            ),
            DeclareLaunchArgument(
                "publish_map_to_odom", default_value="true"
            ),
            DeclareLaunchArgument(
                "replay_file",
                default_value="/home/youyeetoo/route_sim_20261121/ops_pose_50hz.jsonl",
            ),
            DeclareLaunchArgument("replay_speed", default_value="1.0"),
            DeclareLaunchArgument(
                "replay_wait_for_start", default_value="false"
            ),
            DeclareLaunchArgument("motion_enabled", default_value="false"),
            DeclareLaunchArgument(
                "manage_base_motion", default_value="true"
            ),
            DeclareLaunchArgument(
                "ops_local_origin", default_value="true"
            ),
            DeclareLaunchArgument(
                "ops_reset_ros_yaw_deg",
                # Live OPS position already uses the field axes at the start zone.
                default_value=PythonExpression(
                    ["'0.0' if '", use_replay, "' in ('true', 'True', '1') else '90.0'"]
                ),
            ),
            DeclareLaunchArgument(
                "use_canonical_routes", default_value="true",
                description="Legacy launch argument; missions use Smac Lattice.",
            ),
            DeclareLaunchArgument(
                "run_log_dir", default_value="~/r1_run_logs"
            ),
            DeclareLaunchArgument("run_log_file", default_value=""),
            DeclareLaunchArgument("record_trajectory", default_value="true"),
            DeclareLaunchArgument(
                "corridor_controller", default_value="mppi", choices=["ops", "mppi"],
                description="Corridor controller. profile_tracking=true takes priority.",
            ),
            DeclareLaunchArgument("profile_tracking", default_value="false"),
            DeclareLaunchArgument("ops_center_arcs", default_value="false"),
            DeclareLaunchArgument("ops_fast_route", default_value="false"),
            DeclareLaunchArgument("fast_executor", default_value="f429", choices=["f429","rk"]),
            DeclareLaunchArgument("f429_speed_scale", default_value="0.75", choices=["0.75","0.85","0.90","1.0"]),
            DeclareLaunchArgument("ops_qr_reverse_speed", default_value="0.0"),
            DeclareLaunchArgument("ops_transport_length_m", default_value="0.0"),
            DeclareLaunchArgument("ops_transport_width_m", default_value="0.0"),
            DeclareLaunchArgument("enable_station_ops", default_value="false"),
            DeclareLaunchArgument("enable_visual_align", default_value="true"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("lslidar_driver"),
                            "launch",
                            "r1_n10p.launch.py",
                        ]
                    )
                ),
                condition=enabled("start_lidar"),
            ),
            Node(
                package="r1_base",
                executable="base_node",
                name="r1_base",
                output="screen",
                condition=disabled("use_replay"),
                parameters=[
                    PathJoinSubstitution(
                        [
                            FindPackageShare("r1_base"),
                            "config",
                            "r1_base.yaml",
                        ]
                    ),
                    {
                        "motion_enabled": ParameterValue(
                            motion_enabled, value_type=bool
                        ),
                        "max_vx_m_s": ParameterValue(PythonExpression([
                            "1.0 if ('", LaunchConfiguration("fast_executor"), "' == 'f429' and '",
                            LaunchConfiguration("ops_fast_route"), "' in ('true','True','1')) else 0.60",
                        ]), value_type=float),
                        "max_wz_rad_s": ParameterValue(
                            PythonExpression([
                                "3.2 if ('", LaunchConfiguration("fast_executor"), "' == 'f429' and '",
                                LaunchConfiguration("ops_fast_route"), "' in ('true','True','1')) else ",
                                "2.7 if ('", corridor_controller, "' == 'ops' and '",
                                profile_tracking, "' not in ('true', 'True', '1')) else 1.57",
                            ]),
                            value_type=float,
                        ),
                    },
                ],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("r1_base"),
                            "launch",
                            "r1_odom_replay.launch.py",
                        ]
                    )
                ),
                condition=enabled("use_replay"),
                launch_arguments={
                    "input_file": replay_file,
                    "speed_scale": replay_speed,
                    "loop": "false",
                    "wait_for_start": replay_wait_for_start,
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare(PythonExpression([
                                "'r1_bringup' if ", *minimal_stack, " else 'r1_navigation'"])),
                            "launch",
                            PythonExpression(["'f429_costmaps.launch.py' if ", *minimal_stack,
                                              " else 'navigation.launch.py'"]),
                        ]
                    )
                ),
                condition=enabled("start_navigation"),
                launch_arguments={
                    "publish_static_map_odom": publish_static_map_odom,
                    "corridor_controller": corridor_controller,
                    "profile_tracking": profile_tracking,
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("r1_mission"),
                            "launch",
                            "mission.launch.py",
                        ]
                    )
                ),
                condition=enabled("start_mission"),
                launch_arguments={
                    "publish_map_to_odom": publish_map_to_odom,
                    "ops_local_origin": ops_local_origin,
                    "ops_reset_ros_yaw_deg": ops_reset_ros_yaw_deg,
                    "run_log_dir": run_log_dir,
                    "run_log_file": run_log_file,
                    "record_trajectory": record_trajectory,
                    "corridor_controller": corridor_controller,
                    "ops_center_arcs": LaunchConfiguration("ops_center_arcs"),
                    "ops_fast_route": LaunchConfiguration("ops_fast_route"),
                    "fast_executor": LaunchConfiguration("fast_executor"),
                    "f429_speed_scale": LaunchConfiguration("f429_speed_scale"),
                    "ops_qr_reverse_speed": LaunchConfiguration("ops_qr_reverse_speed"),
                    "ops_transport_length_m": LaunchConfiguration("ops_transport_length_m"),
                    "ops_transport_width_m": LaunchConfiguration("ops_transport_width_m"),
                    "profile_tracking": profile_tracking,
                    "enable_station_ops": enable_station_ops,
                    "enable_visual_align": enable_visual_align,
                    "enable_motion_on_start": PythonExpression(
                        [
                            "'",
                            manage_base_motion,
                            "' in ('true', 'True', '1') and '",
                            use_replay,
                            "' not in ('true', 'True', '1')",
                        ]
                    ),
                }.items(),
            ),
        ]
    )
