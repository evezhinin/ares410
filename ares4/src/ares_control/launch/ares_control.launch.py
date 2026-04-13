#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    # ---------------------------
    # IMU
    # ---------------------------
    imu_node = Node(
        package='ares_control',
        executable='imu_spi',
        name='berryimu_spi_node',
        output='screen'
    )

    return LaunchDescription([
        imu_node
    ])
