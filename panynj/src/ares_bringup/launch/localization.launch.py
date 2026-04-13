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
    map_file = LaunchConfiguration("map")
    params_file = LaunchConfiguration("params_file")
    center_lidar_port = LaunchConfiguration("center_lidar_port")
    front_lidar_port = LaunchConfiguration("front_lidar_port")
    rear_lidar_port = LaunchConfiguration("rear_lidar_port")

    bringup_pkg = get_package_share_directory("ares_bringup")
    navigation_pkg = get_package_share_directory("ares_navigation")

    default_map = os.path.join(navigation_pkg, "maps", "03.16map.yaml")
    default_params = os.path.join(navigation_pkg, "config", "nav2_params.yaml")
    ekf_config = os.path.join(navigation_pkg, "config", "ekf.yaml")
    rviz_config = os.path.join(navigation_pkg, "config", "ares_navigation.rviz")
    twist_mux_config = os.path.join(navigation_pkg, "config", "twist_mux.yaml")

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
        parameters=[ekf_config],
    )

    twist_mux = Node(
        package="twist_mux",
        executable="twist_mux",
        name="twist_mux",
        output="screen",
        parameters=[twist_mux_config],
        remappings=[("cmd_vel_out", "cmd_vel_mux")],
    )

    obstacle_monitor = Node(
        package="ares_safety",
        executable="obstacle_monitor",
        name="obstacle_monitor",
        output="screen",
        parameters=[
            {
                "front_scan_topics": ["/scan_front"],
                "rear_scan_topics": ["/scan_rear"],
                "front_arc_degrees": 120.0,
                "rear_arc_degrees": 120.0,
                "corridor_half_width": 0.18,
                "reverse_speed_threshold": -0.05,
            }
        ],
        remappings=[("cmd_vel", "cmd_vel_mux"), ("cmd_vel_safe", "cmd_vel")],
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

    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[params_file, {"yaml_filename": map_file, "use_sim_time": use_sim_time}],
    )

    amcl = Node(
        package="nav2_amcl",
        executable="amcl",
        name="amcl",
        output="screen",
        parameters=[params_file, {"use_sim_time": use_sim_time}],
    )

    lifecycle_manager_localization = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_localization",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "autostart": True,
                "node_names": ["map_server", "amcl"],
            }
        ],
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
                "map",
                default_value=default_map,
                description="Full path to the map yaml file.",
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params,
                description="Full path to the Nav2 parameters file.",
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
            twist_mux,
            obstacle_monitor,
            rplidar_launch,
            map_server,
            amcl,
            lifecycle_manager_localization,
            rviz,
        ]
    )
