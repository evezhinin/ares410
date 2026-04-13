#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _lidar_node(*, name, enable_cfg, serial_port_cfg, frame_id_cfg, scan_topic):
    # Each lidar publishes to its own scan topic so Nav2 can use them as separate obstacle sources.
    return Node(
        package="rplidar_ros",
        executable="rplidar_node",
        name=name,
        output="screen",
        condition=IfCondition(enable_cfg),
        parameters=[
            {
                "channel_type": "serial",
                "serial_port": serial_port_cfg,
                "serial_baudrate": 115200,
                "frame_id": frame_id_cfg,
                "inverted": False,
                "angle_compensate": True,
            }
        ],
        remappings=[("scan", scan_topic)],
    )


def generate_launch_description():
    # Keep the center lidar as the default always-on localization/mapping sensor.
    enable_center = LaunchConfiguration("enable_center_lidar")
    enable_front = LaunchConfiguration("enable_front_lidar")
    enable_rear = LaunchConfiguration("enable_rear_lidar")

    center_port = LaunchConfiguration("center_lidar_port")
    front_port = LaunchConfiguration("front_lidar_port")
    rear_port = LaunchConfiguration("rear_lidar_port")

    center_frame = LaunchConfiguration("center_lidar_frame")
    front_frame = LaunchConfiguration("front_lidar_frame")
    rear_frame = LaunchConfiguration("rear_lidar_frame")

    return LaunchDescription(
        [
            DeclareLaunchArgument("enable_center_lidar", default_value="true"),
            DeclareLaunchArgument("enable_front_lidar", default_value="false"),
            DeclareLaunchArgument("enable_rear_lidar", default_value="false"),
            DeclareLaunchArgument("center_lidar_port", default_value="/dev/center_rplidar"),
            DeclareLaunchArgument("front_lidar_port", default_value="/dev/front_rplidar"),
            DeclareLaunchArgument("rear_lidar_port", default_value="/dev/rear_rplidar"),
            DeclareLaunchArgument("center_lidar_frame", default_value="laser"),
            DeclareLaunchArgument("front_lidar_frame", default_value="front_low_laser"),
            DeclareLaunchArgument("rear_lidar_frame", default_value="rear_low_laser"),
            _lidar_node(
                name="center_rplidar",
                enable_cfg=enable_center,
                serial_port_cfg=center_port,
                frame_id_cfg=center_frame,
                scan_topic="/scan",
            ),
            TimerAction(
                period=2.0,
                actions=[
                    _lidar_node(
                        name="front_rplidar",
                        enable_cfg=enable_front,
                        serial_port_cfg=front_port,
                        frame_id_cfg=front_frame,
                        scan_topic="/scan_front",
                    ),
                ],
            ),
            TimerAction(
                period=4.0,
                actions=[
                    _lidar_node(
                        name="rear_rplidar",
                        enable_cfg=enable_rear,
                        serial_port_cfg=rear_port,
                        frame_id_cfg=rear_frame,
                        scan_topic="/scan_rear",
                    ),
                ],
            ),
        ]
    )
