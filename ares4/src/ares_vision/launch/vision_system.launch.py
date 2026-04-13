#!/usr/bin/env python3
"""
ARES Vision System - Complete Launch
Launches all cameras + vision processor + behavior coordinator
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():

    # Toggle this to True  to debug detections visually
    # View with: ros2 run rqt_image_view rqt_image_view /camera/front/debug/compressed
    debug_stream = LaunchConfiguration('debug_stream', default='false')

    return LaunchDescription([

        DeclareLaunchArgument(
            'debug_stream',
            default_value='false',
            description='Enable compressed debug image stream on all cameras',
        ),

        # FRONT Camera (Camera 0)
        Node(
            package='ares_vision',
            executable='camera_front_node',
            name='camera_front',
            parameters=[{
                'camera_device': '/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920_AC61DDCF-video-index0',
                'frame_rate': 10,
                'width': 1280,
                'height': 720,
                'conf_threshold': 0.65,    # slightly raised for tighter person gate
                'enable_detection': True,
                'infer_every_n_frames': 6,
                'min_bbox_area': 2000,     # reject tiny detections (reflections etc.)
                'enable_debug_stream': debug_stream,
                'debug_jpeg_quality': 60,
            }],
            output='screen',
        ),

        # REAR Camera (Camera 2) 
        Node(
            package='ares_vision',
            executable='camera_rear_node',
            name='camera_rear',
            parameters=[{
                'camera_device': '/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920_AB96F95F-video-index0',
                'frame_rate': 10,
                'width': 1280,
                'height': 720,
                'conf_threshold': 0.65,
                'enable_detection': True,
                'infer_every_n_frames': 6,
                'min_bbox_area': 2000,
                'enable_debug_stream': debug_stream,
                'debug_jpeg_quality': 60,
            }],
            output='screen',
        ),

        # SIDE Camera (Camera 4)
        # 170° fisheye, physically mounted at:
        #   84"  = 42" platform + 42" railing 
        #   20° downward tilt (fixed mount), 1.25" gap to railing inner face
        # Detects: car (COCO 2), bus (COCO 5) — person detection DISABLED
        # No LIDAR gating — camera faces perpendicular to robot travel axis
        # Full frame detection — no ROI crop, uses complete 170° fisheye FOV
        Node(
            package='ares_vision',
            executable='camera_side_node',
            name='camera_side',
            parameters=[{
                'camera_device': '/dev/v4l/by-id/usb-H264_USB_Camera_H264_USB_Camera_2020032801-video-index0',
                'frame_rate': 10,
                'width': 1280,
                'height': 720,

                # Confirmed by geometry: 0.70 holds at all useful distances
                # (0.74 at 5ft, 0.83 at 10ft, 0.91 at 20ft at 20deg tilt)
                'conf_threshold_vehicle': 0.55,

                # Matches front/rear camera person threshold
                'conf_threshold_person': 0.65,

                'enable_detection': True,
                'infer_every_n_frames': 6,

                # 2500px^2 confirmed: accounts for foreshortening at 5ft
                'min_bbox_area_vehicle': 2500,
                
                # 2000px^2 matches front/rear: rejects reflections/distant noise
                'min_bbox_area_person': 2000,

                'enable_debug_stream': debug_stream,
                'debug_jpeg_quality': 60,
            }],
            output='screen',
        ),

        # Vision Processor (Fusion) 
        Node(
            package='ares_vision',
            executable='vision_processor_node',
            name='vision_processor',
            parameters=[{
                'stale_timeout_sec': 0.5,
            }],
            output='screen',
        ),

        # Behavior Coordinator 
        Node(
            package='ares_vision',
            executable='behavior_coordinator_node',
            name='behavior_coordinator',
            output='screen',
        ),

        Node(
            package='rosbridge_server',
            executable='rosbridge_websocket',
            name='rosbridge_websocket',
        ),
        Node(
            package='web_video_server',
            executable='web_video_server',
            name='web_video_server',
        ),
        
        # Obstruction Detector 
        # Monitors /scan_front and /scan_rear for static catwalk obstructions
        # Fires /behavior/obstruction_alert once an
        # object persists in the corridor for >= persistence_seconds.
        # NOTE: obstacle_monitor (panynj) handles the motor-layer stop at 1m;
        # this node classifies and alerts while the robot is still approaching.
        Node(
            package='ares_vision',
            executable='obstruction_detector_node',
            name='obstruction_detector',
            parameters=[{
                'detection_range_min':  0.5,   # m — ignore returns very close to sensor
                'detection_range_max':  4.0,   # m — early warning before 1.5m slowdown
                'corridor_half_width':  0.18,  # m — catwalk corridor width (matches obstacle_monitor)
                'persistence_seconds':  3.0,   # s — must be static this long to confirm
                'min_patrol_speed':     0.05,  # m/s — gate: skip alert if robot already stopped
                'scan_timeout':         0.5,   # s — stale scan cutoff
                'alert_clear_seconds':  2.0,   # s — no detection window before clearing alert
            }],
            output='screen',
        ),

        # Stopped Vehicle Detector
        # DEPENDENCY: /odometry/filtered must be live before this node starts.
        # Published by ekf_filter_node (panynj pkg) fusing wheel/odom + IMU.
        # Verify before launch: ros2 topic hz /odometry/filtered
        # If absent, robot_theta stays 0.0 and all vehicles track to origin.
        Node(
            package='ares_vision',
            executable='stopped_vehicle_detector',
            name='stopped_vehicle_detector',
            parameters=[{
                # Geometry — locked from physical measurements
                # 84" = 42" platform + 42" camera above catwalk
                'camera_height_m':    2.13,
                'tilt_angle_deg':     20.0,
                'vertical_fov_deg':   120.0,
                'frame_width':        1280,
                'frame_height':       720,

                # Stationarity thresholds
                # 6.0s = ~60 samples at 10fps — rejects slow-movers
                'min_stopped_duration':      6.0,
                # 0.5m drift budget — covers trig approx jitter
                'max_position_drift':        0.5,
                # 3.0s without detection before track is pruned
                'track_timeout':             3.0,
                'camera_to_robot_offset_x':  0.2,
            }],
            output='screen',
        ),

    ])
