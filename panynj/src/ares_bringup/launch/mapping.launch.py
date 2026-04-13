#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    slam_params_file = LaunchConfiguration("slam_params_file")
    center_lidar_port = LaunchConfiguration("center_lidar_port")
    front_lidar_port = LaunchConfiguration("front_lidar_port")
    rear_lidar_port = LaunchConfiguration("rear_lidar_port")

    bringup_pkg = get_package_share_directory("ares_bringup")
    navigation_pkg = get_package_share_directory("ares_navigation")
    slam_toolbox_pkg = get_package_share_directory("slam_toolbox")

    default_slam_params = os.path.join(
        navigation_pkg, "config", "mapper_params_online_async.yaml"
    )
    rviz_config = os.path.join(navigation_pkg, "config", "ares_mapping.rviz")

    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_pkg, "launch", "rsp.launch.py")
        ),
        launch_arguments={"use_sim_time": use_sim_time}.items(),
    )

    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[os.path.join(navigation_pkg, "config", "ekf.yaml")],
    )

    rplidar_launch = TimerAction(
        period=2.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(bringup_pkg, "launch", "multi_lidar.launch.py")
                ),
                launch_arguments={
                    "enable_front_lidar": "true",
                    "enable_rear_lidar": "true",
                    "center_lidar_port": center_lidar_port,
                    "front_lidar_port": front_lidar_port,
                    "rear_lidar_port": rear_lidar_port,
                }.items(),
            )
        ],
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox_pkg, "launch", "online_async_launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "slam_params_file": slam_params_file,
        }.items(),
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use simulation time if true.",
            ),
            DeclareLaunchArgument(
                "slam_params_file",
                default_value=default_slam_params,
                description="Full path to the SLAM Toolbox parameters file.",
            ),
            DeclareLaunchArgument(
                "center_lidar_port",
                default_value="/dev/center_rplidar",
                description="Serial device for the center lidar.",
            ),
            DeclareLaunchArgument(
                "front_lidar_port",
                default_value="/dev/front_rplidar",
                description="Serial device for the front lidar.",
            ),
            DeclareLaunchArgument(
                "rear_lidar_port",
                default_value="/dev/rear_rplidar",
                description="Serial device for the rear lidar.",
            ),
            rsp,
            ekf_node,
            rplidar_launch,
            slam,
            rviz,
        ]
    )
