#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    terminal_prefix = LaunchConfiguration("terminal_prefix")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "terminal_prefix",
                default_value="gnome-terminal --",
                description="Terminal prefix used to open interactive keyboard teleop.",
            ),
            Node(
                package="teleop_twist_keyboard",
                executable="teleop_twist_keyboard",
                name="keyboard_teleop",
                prefix=terminal_prefix,
                output="screen",
                remappings=[("cmd_vel", "cmd_vel_manual")],
            )
        ]
    )
