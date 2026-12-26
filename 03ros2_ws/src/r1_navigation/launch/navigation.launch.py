import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def _velocity_smoother(context, remappings):
    controller = LaunchConfiguration("corridor_controller").perform(context)
    profile_tracking = LaunchConfiguration("profile_tracking").perform(context)
    parameters = [LaunchConfiguration("params_file")]
    if controller == "ops" and profile_tracking not in ("true", "True", "1"):
        parameters.append({
            "max_velocity": [0.60, 0.10, 2.70],
            "min_velocity": [-0.60, -0.10, -2.70],
            "max_accel": [1.20, 0.50, 4.00],
            "max_decel": [-1.50, -0.50, -4.50],
        })
    return [Node(
        package="nav2_velocity_smoother",
        executable="velocity_smoother",
        name="velocity_smoother",
        output="screen",
        parameters=parameters,
        remappings=remappings + [
            ("cmd_vel", "cmd_vel_nav"),
            ("cmd_vel_smoothed", "cmd_vel"),
        ],
    )]


def generate_launch_description():
    package_dir = get_package_share_directory("r1_navigation")
    params_file = os.path.join(package_dir, "config", "nav2.yaml")
    lattice_file = os.path.join(package_dir, "config", "omni_5mm.json")
    map_file = os.path.join(
        package_dir, "maps", "competition_nominal.yaml"
    )
    plan_once_bt = os.path.join(
        package_dir, "behavior_trees", "plan_once.xml"
    )
    autostart = LaunchConfiguration("autostart")
    publish_static_map_odom = LaunchConfiguration(
        "publish_static_map_odom"
    )
    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]

    lifecycle_nodes = [
        "map_server",
        "controller_server",
        "smoother_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
        "waypoint_follower",
        "velocity_smoother",
    ]

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file", default_value=params_file
            ),
            DeclareLaunchArgument("lattice_file", default_value=lattice_file),
            DeclareLaunchArgument(
                "map", default_value=map_file
            ),
            DeclareLaunchArgument(
                "publish_static_map_odom", default_value="true"
            ),
            DeclareLaunchArgument("autostart", default_value="true"),
            DeclareLaunchArgument(
                "corridor_controller", default_value="mppi", choices=["ops", "mppi"],
            ),
            DeclareLaunchArgument("profile_tracking", default_value="false"),
            # One manager owns the complete stack. In particular, this avoids
            # the independent map lifecycle manager hanging before it can
            # configure map_server on the R1.
            Node(
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                output="screen",
                parameters=[
                    {
                        "yaml_filename": LaunchConfiguration("map"),
                        "use_sim_time": False,
                    }
                ],
                remappings=remappings,
            ),
            Node(
                package="nav2_controller",
                executable="controller_server",
                name="controller_server",
                output="screen",
                parameters=[LaunchConfiguration("params_file")],
                remappings=remappings + [("cmd_vel", "/r1/nav2_cmd_vel")],
            ),
            Node(
                package="nav2_smoother",
                executable="smoother_server",
                name="smoother_server",
                output="screen",
                parameters=[LaunchConfiguration("params_file")],
                remappings=remappings,
            ),
            Node(
                package="nav2_planner",
                executable="planner_server",
                name="planner_server",
                output="screen",
                parameters=[
                    LaunchConfiguration("params_file"),
                    {"GridBased.lattice_filepath": LaunchConfiguration("lattice_file")},
                ],
                remappings=remappings,
            ),
            Node(
                package="nav2_behaviors",
                executable="behavior_server",
                name="behavior_server",
                output="screen",
                parameters=[LaunchConfiguration("params_file")],
                remappings=remappings + [("cmd_vel", "/r1/behavior_cmd_vel")],
            ),
            Node(
                package="nav2_bt_navigator",
                executable="bt_navigator",
                name="bt_navigator",
                output="screen",
                parameters=[
                    LaunchConfiguration("params_file"),
                    {
                        "default_nav_to_pose_bt_xml": plan_once_bt,
                    },
                ],
                remappings=remappings,
            ),
            Node(
                package="nav2_waypoint_follower",
                executable="waypoint_follower",
                name="waypoint_follower",
                output="screen",
                parameters=[LaunchConfiguration("params_file")],
                remappings=remappings,
            ),
            OpaqueFunction(
                function=_velocity_smoother, kwargs={"remappings": remappings},
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_navigation",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": False,
                        "autostart": autostart,
                        "node_names": lifecycle_nodes,
                    }
                ],
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="map_to_odom",
                condition=IfCondition(
                    PythonExpression(
                        [
                            "'",
                            publish_static_map_odom,
                            "' in ('true', 'True', '1')",
                        ]
                    )
                ),
                arguments=[
                    "--x",
                    "0",
                    "--y",
                    "0",
                    "--z",
                    "0",
                    "--roll",
                    "0",
                    "--pitch",
                    "0",
                    "--yaw",
                    "0",
                    "--frame-id",
                    "map",
                    "--child-frame-id",
                    "odom",
                ],
            ),
            Node(
                package="r1_navigation",
                executable="startup_obstacle_node",
                name="r1_startup_obstacle",
                output="screen",
            ),
        ]
    )
