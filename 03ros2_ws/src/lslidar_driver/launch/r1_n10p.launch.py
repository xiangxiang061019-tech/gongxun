import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # OPS display/map: +Y is forward, +X is right, yaw 0 points toward +Y.
    # base_link follows ROS REP-103: +X is forward and +Y is left.
    # Therefore, when converting a point measured in OPS axes:
    #   base_link.x = OPS.y
    #   base_link.y = -OPS.x
    # The launch arguments below are in the base_link frame and use metres
    # and radians. A target directly ahead should appear at 0 rad in /scan.
    shared_dir = get_package_share_directory("lslidar_driver")
    driver_launch = os.path.join(shared_dir, "launch", "lsn10p_launch.py")

    return LaunchDescription(
        [
            DeclareLaunchArgument("laser_x", default_value="0.0"),
            # Lidar centre is 130 mm to the left of the vehicle rotation centre.
            DeclareLaunchArgument("laser_y", default_value="0.130"),
            DeclareLaunchArgument("laser_z", default_value="0.0"),
            DeclareLaunchArgument("laser_roll", default_value="0.0"),
            DeclareLaunchArgument("laser_pitch", default_value="0.0"),
            # Mounted on the vehicle's left side with the lidar 0-degree axis
            # pointing to vehicle-left, which is +90 degrees in ROS.
            DeclareLaunchArgument("laser_yaw", default_value="1.570796"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(driver_launch),
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="base_to_laser_tf",
                arguments=[
                    "--x",
                    LaunchConfiguration("laser_x"),
                    "--y",
                    LaunchConfiguration("laser_y"),
                    "--z",
                    LaunchConfiguration("laser_z"),
                    "--roll",
                    LaunchConfiguration("laser_roll"),
                    "--pitch",
                    LaunchConfiguration("laser_pitch"),
                    "--yaw",
                    LaunchConfiguration("laser_yaw"),
                    "--frame-id",
                    "base_link",
                    "--child-frame-id",
                    "laser",
                ],
                output="screen",
            ),
        ]
    )
