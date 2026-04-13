import os
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        SetEnvironmentVariable(
            name='PYTHONPATH',
            value=os.path.expanduser('~/ares_ws/venv/lib/python3.12/site-packages') + ':' + os.environ.get('PYTHONPATH', ''),
        ),
        Node(
            package='external',
            executable='scd41',
            name='scd41',
            output='screen',
        ),
        Node(
            package='external',
            executable='adc_manager',
            name='adc_manager',
            output='screen'
        ),
        Node(
            package='external',
            executable='gas_sensor_node',
            name='gas_sensor_node',
            output='screen',
        ),
        Node(
            package='external',
            executable='sound_detector',
            name='sound_detector',
            output='screen'
        ),
    ])


