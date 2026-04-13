#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    description_pkg = get_package_share_directory("ares_description")
    navigation_pkg = get_package_share_directory("ares_navigation")

    urdf_file = os.path.join(description_pkg, "urdf", "ares.urdf.xacro")
    nav2_params = os.path.join(navigation_pkg, "config", "nav2_params.yaml")
    ekf_params = os.path.join(navigation_pkg, "config", "ekf.yaml")

    cartographer_config_dir = os.path.expanduser("~/cartographer_config")

    robot_description = ParameterValue(
        Command(["xacro ", urdf_file]),
        value_type=str
    )

    return LaunchDescription([

        # Robot State Publisher (FIXED)
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
            output="screen"
        ),

        Node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            name="joint_state_publisher",
            parameters=[{"use_sim_time": False}],
            output="screen"
        ),

        # RPLidar
        Node(
            package="rplidar_ros",
            executable="rplidar_node",
            name="rplidar_node",
            parameters=[{
                "serial_port": "/dev/ttyUSB0",
                "serial_baudrate": 115200,
                "frame_id": "laser",
                "angle_compensate": True,
                "scan_mode": "Sensitivity"
            }],
            output="screen"
        ),

        # EKF
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            parameters=[ekf_params],
            output="screen"
        ),

        # Cartographer SLAM
        Node(
            package="cartographer_ros",
            executable="cartographer_node",
            name="cartographer_node",
            parameters=[{"use_sim_time": False}],
            arguments=[
                "-configuration_directory", cartographer_config_dir,
                "-configuration_basename", "ares_2d.lua"
            ],
            remappings=[
                ("/odom", "/odometry/filtered"),
                ("/imu/data", "/imu/data")
            ],
            output="screen"
        ),

        # Map publisher (IMPORTANT)
        Node(
            package="cartographer_ros",
            executable="cartographer_occupancy_grid_node",
            name="cartographer_occupancy_grid_node",
            parameters=[{"resolution": 0.05}],
            output="screen"
        ),

        # Nav2 Planner
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            parameters=[nav2_params],
            output="screen"
        ),

        # Nav2 Controller
        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            parameters=[nav2_params],
            output="screen"
        ),

        # Nav2 Smoother
        Node(
            package="nav2_smoother",
            executable="smoother_server",
            name="smoother_server",
            parameters=[nav2_params],
            output="screen"
        ),

        # Nav2 Behavior Server
        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            parameters=[nav2_params],
            output="screen"
        ),

        # Nav2 BT Navigator
        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            parameters=[nav2_params],
            output="screen"
        ),

        # Lifecycle manager
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            parameters=[nav2_params],
            output="screen"
        ),

        # RViz
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen"
        ),
    ])
