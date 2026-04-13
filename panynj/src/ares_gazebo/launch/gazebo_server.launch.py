#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.substitutions import EnvironmentVariable, LaunchConfiguration


def generate_launch_description():
    package_share = get_package_share_directory("ares_gazebo")
    default_world = os.path.join(package_share, "worlds", "lincoln_tunnel.world.sdf")
    models_path = os.path.join(package_share, "models")

    world = LaunchConfiguration("world")

    return LaunchDescription(
        [
            SetEnvironmentVariable(
                name="GZ_SIM_RESOURCE_PATH",
                value=[
                    models_path,
                    os.pathsep,
                    EnvironmentVariable("GZ_SIM_RESOURCE_PATH", default_value=""),
                ],
            ),
            SetEnvironmentVariable(
                name="SDF_PATH",
                value=[
                    models_path,
                    os.pathsep,
                    EnvironmentVariable("SDF_PATH", default_value=""),
                ],
            ),
            SetEnvironmentVariable(
                name="GAZEBO_MODEL_PATH",
                value=[
                    models_path,
                    os.pathsep,
                    EnvironmentVariable("GAZEBO_MODEL_PATH", default_value=""),
                ],
            ),
            DeclareLaunchArgument(
                "world",
                default_value=default_world,
                description="Full path to the Gazebo world file.",
            ),
            ExecuteProcess(
                cmd=["gz", "sim", "-s", world],
                output="screen",
            ),
        ]
    )
