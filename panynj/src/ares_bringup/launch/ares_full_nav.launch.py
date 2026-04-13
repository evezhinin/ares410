#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import TimerAction
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    ares_description_pkg = get_package_share_directory('ares_description')
    ares_navigation_pkg = get_package_share_directory('ares_navigation')

    # EKF — fuses /wheel/odom from ARES-1, publishes /odometry/filtered
    # NOTE: encoder_odometry runs on ARES-1, not here
    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[
            os.path.join(ares_navigation_pkg, "config", "ekf.yaml")
        ],
    )

    urdf_file = os.path.join(ares_description_pkg, 'urdf', 'ares.urdf.xacro')
    nav2_params_file = os.path.join(ares_navigation_pkg, 'config', 'nav2_params.yaml')
    cartographer_config_dir = os.path.join(os.path.expanduser('~'), 'cartographer_config')

    robot_description_content = ParameterValue(
        Command(['xacro ', urdf_file]),
        value_type=str
    )

    return LaunchDescription([
        # Robot State Publisher
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description_content}]
        ),

        # EKF — receives /wheel/odom from ARES-1, publishes /odometry/filtered
        ekf_node,

        # Cartographer SLAM
        TimerAction(
            period=5.0,
            actions=[
                Node(
                    package='cartographer_ros',
                    executable='cartographer_node',
                    name='cartographer_node',
                    parameters=[{'use_sim_time': False, 'resolution': 0.05}],
                    arguments=[
                        '-configuration_directory', cartographer_config_dir,
                        '-configuration_basename', 'ares_2d.lua'
                    ],
                    remappings=[
                        ('/odom', '/odometry/filtered'),
                        ('/imu/data', '/imu/data') # added imu
                    ],
                ),
                Node(
                   package='cartographer_ros',
                   executable='cartographer_occupancy_grid_node',
                   name='cartographer_occupancy_grid_node',
                   parameters=[{'use_sim_time': False, 'resolution': 0.05}],
               ),

            ]
        ),

        # RPLidar with delay
        TimerAction(
            period=1.0,
            actions=[
                Node(
                    package='rplidar_ros',
                    executable='rplidar_node',
                    name='rplidar_node',
                    parameters=[{
                        'serial_port': '/dev/ttyUSB0',
                        'serial_baudrate': 115200,
                        'frame_id': 'laser',
                        'angle_compensate': True,
                        'scan_mode': 'Sensitivity'
                    }]
                )
            ]
        ),

        # Nav2 Controller
        TimerAction(
            period=7.0,
            actions=[
                Node(
                    package='nav2_controller',
                    executable='controller_server',
                    name='controller_server',
                    parameters=[nav2_params_file],
                    remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]
                )
            ]
        ),

        # Nav2 Smoother
        TimerAction(
            period=7.0,
            actions=[
                Node(
                    package='nav2_smoother',
                    executable='smoother_server',
                    name='smoother_server',
                    parameters=[nav2_params_file]
                )
            ]
        ),

        # Nav2 Planner
        TimerAction(
            period=7.0,
            actions=[
                Node(
                    package='nav2_planner',
                    executable='planner_server',
                    name='planner_server',
                    parameters=[nav2_params_file],
                    remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]
                )
            ]
        ),

        # Nav2 Route Server
        TimerAction(
            period=7.0,
            actions=[
                Node(
                    package='nav2_route',
                    executable='route_server',
                    name='route_server',
                    parameters=[nav2_params_file]
                )
            ]
        ),

        # Nav2 Behavior
        TimerAction(
            period=7.0,
            actions=[
                Node(
                    package='nav2_behaviors',
                    executable='behavior_server',
                    name='behavior_server',
                    parameters=[nav2_params_file]
                )
            ]
        ),

        # Nav2 BT Navigator
        TimerAction(
            period=7.0,
            actions=[
                Node(
                    package='nav2_bt_navigator',
                    executable='bt_navigator',
                    name='bt_navigator',
                    parameters=[nav2_params_file]
                )
            ]
        ),

        # Nav2 Waypoint Follower
        TimerAction(
            period=7.0,
            actions=[
                Node(
                    package='nav2_waypoint_follower',
                    executable='waypoint_follower',
                    name='waypoint_follower',
                    parameters=[nav2_params_file]
                )
            ]
        ),

        # Nav2 Lifecycle Manager
        TimerAction(
            period=8.0,
            actions=[
                Node(
                    package='nav2_lifecycle_manager',
                    executable='lifecycle_manager',
                    name='lifecycle_manager_navigation',
                    parameters=[nav2_params_file]
                )
            ]
        ),

        # RViz
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2'
        )
    ])
