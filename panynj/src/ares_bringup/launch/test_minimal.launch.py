#!/usr/bin/env python3
"""
Localization-only launch: map_server + AMCL + sensors. No Nav2 stack.
Use this to verify the map loads and AMCL localizes correctly.

After launch:
  1. RViz: set Fixed Frame to 'map'
  2. Add display: Map → topic /map
  3. Click '2D Pose Estimate' and click the robot's location on the map
  4. AMCL publishes map->odom TF and the fixed frame resolves
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    ares_description_pkg = get_package_share_directory('ares_description')
    ares_navigation_pkg = get_package_share_directory('ares_navigation')

    urdf_file = os.path.join(ares_description_pkg, 'urdf', 'ares.urdf.xacro')
    nav2_params_file = os.path.join(ares_navigation_pkg, 'config', 'nav2_params.yaml')
    ekf_config_file = os.path.join(ares_navigation_pkg, 'config', 'ekf.yaml')
    map_file = os.path.join(ares_navigation_pkg, 'maps', 'ares_mapog.yaml')

    robot_description_content = ParameterValue(
        Command(['xacro ', urdf_file]),
        value_type=str
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': robot_description_content}],
        output='screen'
    )

    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen'
    )

    # EKF — publishes odom->base_footprint TF from /wheel/odom + /imu/data
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[ekf_config_file],
        output='screen'
    )

    # RPLidar — delayed 2s for USB initialization
    rplidar_launch = TimerAction(
        period=2.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    PathJoinSubstitution([
                        FindPackageShare('rplidar_ros'), 'launch', 'rplidar_a1_launch.py'
                    ])
                ])
            )
        ]
    )

    # map_server — loads the saved map and publishes /map
    # yaml_filename passed directly to avoid RewrittenYaml substitution issues
    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        parameters=[
            nav2_params_file,
            {'yaml_filename': map_file},
        ],
        output='screen'
    )

    # AMCL — particle filter localization using /scan + /odometry/filtered
    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        parameters=[nav2_params_file],
        output='screen'
    )

    # Lifecycle manager for map_server + amcl
    lifecycle_manager_localization = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'node_names': ['map_server', 'amcl'],
        }],
        output='screen'
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen'
    )

    return LaunchDescription([
        robot_state_publisher,
        joint_state_publisher,
        ekf_node,
        rplidar_launch,
        map_server,
        amcl,
        lifecycle_manager_localization,
        rviz,
    ])
