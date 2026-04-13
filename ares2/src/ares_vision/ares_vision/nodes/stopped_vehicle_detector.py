#!/usr/bin/env python3
"""
Stopped Vehicle Detector — ROS2 node for detecting stopped vehicles from side camera detections.
Subscribes to:
  - camera/side/detections   (from camera_side_node — publishes side:car, side:bus)
  - /odometry/filtered       (from ekf_filter_node in panynj pkg —
                               fuses wheel/odom + IMU, outputs IMU-corrected yaw)
Publishes:
  - /vision/stopped_vehicle          (std_msgs/Bool)   — simple flag for behavior coordinator
  - /vision/stopped_vehicle/details  (std_msgs/String) — JSON with track id, position,
                                                          duration, class, confidence

Physical geometry (locked — matches camera_side_node):
  Camera height : 2.13 m (84") above road level
  Tilt          : 20° below horizontal (physically fixed)
  Frame size    : 1280 × 720 px
  Vertical FOV  : ~120° (170° diagonal fisheye at 16:9 crop)
  Gap           : 1.25" robot-to-railing — railing not visible in frame
  Sweet spot    : 5–20 ft (1.5–6.1 m) from railing

Depth estimation:
  Uses tilt-compensated trigonometry — NOT pixel-Y heuristics.
  For each detection bbox center (px, py):
    pixel_angle  = (py - frame_cy) / frame_h * vertical_fov_rad
    ray_angle    = tilt_rad + pixel_angle        (positive = downward)
    ground_dist  = camera_height / tan(ray_angle)  (metres from camera base)
  This is exact geometry given known H and θ. Fisheye distortion is
  handled implicitly by the vertical_fov parameter — tune in the field
  with enable_debug_stream on camera_side_node if depth feels off.

Lateral estimation:
  horizontal_fov_rad = vertical_fov_rad * (frame_w / frame_h)
  pixel_h_angle = (px - frame_cx) / frame_w * horizontal_fov_rad
  lateral_dist  = ground_dist * tan(pixel_h_angle)   (metres, ±)
  Also approximate — improves significantly after camera calibration,
  but adequate for stopped-vehicle stationarity detection.

"""

import json
import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from vision_msgs.msg import Detection2DArray
from std_msgs.msg import Bool, String

# Valid class IDs published by camera_side_node
VALID_CLASSES = {'side:car', 'side:bus'}

# TrackedVehicle
class TrackedVehicle:
    """
    Tracks a single detected vehicle in world frame across time.

    Stores a rolling 10-second window of (world_x, world_y, timestamp)
    observations. Determines stationarity by measuring the spatial spread
    of all stored positions — if spread stays below max_drift for at least
    min_duration seconds the vehicle is considered stopped.
    """

    def __init__(self, world_x, world_y, timestamp, vehicle_class, confidence):
        self.world_positions = [(world_x, world_y, timestamp)]
        self.last_seen       = timestamp
        self.vehicle_class   = vehicle_class   # 'side:car' or 'side:bus'
        self.confidence      = confidence      # most recent YOLO confidence score
        self.first_seen      = timestamp

    def update(self, world_x, world_y, timestamp, confidence):
        self.world_positions.append((world_x, world_y, timestamp))
        self.last_seen  = timestamp
        self.confidence = confidence   # keep most recent

        # Rolling 10-second window — prevents unbounded memory growth
        cutoff = timestamp - 10.0
        self.world_positions = [
            p for p in self.world_positions if p[2] > cutoff
        ]

    def is_stopped(self, min_duration=6.0, max_drift=0.5):
        """
        Returns True if this vehicle has stayed within max_drift metres
        of the same world-frame position for at least min_duration seconds.

        Parameters
        ----------
        min_duration : float
            Minimum seconds the vehicle must be observed as stationary.
            Default 6.0 s = ~60 samples at 10 fps — enough to distinguish
            a stopped vehicle from a slow-moving one.
        max_drift : float
            Maximum allowed position spread in metres across all stored
            observations. 0.5 m accounts for trig approximation jitter
            and robot vibration without letting moving vehicles through.
        """
        if len(self.world_positions) < 3:
            return False

        oldest = self.world_positions[0][2]
        newest = self.world_positions[-1][2]
        if (newest - oldest) < min_duration:
            return False

        xs = [p[0] for p in self.world_positions]
        ys = [p[1] for p in self.world_positions]
        spread = math.sqrt(
            (max(xs) - min(xs)) ** 2 + (max(ys) - min(ys)) ** 2
        )
        return spread < max_drift

    def duration_stopped(self):
        """Seconds between first and last observation in current window."""
        if len(self.world_positions) < 2:
            return 0.0
        return self.world_positions[-1][2] - self.world_positions[0][2]

    def centroid(self):
        """Mean world position across all stored observations."""
        xs = [p[0] for p in self.world_positions]
        ys = [p[1] for p in self.world_positions]
        return sum(xs) / len(xs), sum(ys) / len(ys)


# StoppedVehicleDetector node
class StoppedVehicleDetector(Node):
    def __init__(self):
        super().__init__('stopped_vehicle_detector')

        # ── Stationarity parameters ──────────────────────────────────────────
        # Min seconds a vehicle must be observed stationary before alerting.
        # 6.0 s ≈ 60 samples at 10 fps — enough to reject slow-movers.
        self.declare_parameter('min_stopped_duration', 6.0)

        # Max allowed position spread (metres) across all track observations.
        # 0.5 m accounts for trig approximation jitter and robot vibration.
        self.declare_parameter('max_position_drift', 0.5)

        # Seconds without a detection before a track is pruned.
        self.declare_parameter('track_timeout', 3.0)

        # ── Camera geometry parameters (locked from physical measurements) ───
        # Camera height above road level (tunnel lane surface) in metres.
        # 84" = 42" catwalk platform above road
        #      + 42" camera above catwalk (robot height 1060.5mm - 70.926mm from top + 76mm wheel radius)
        self.declare_parameter('camera_height_m', 2.13)

        # Physical downward tilt of the camera from horizontal, degrees.
        # Confirmed: 20° below horizontal, physically fixed mount.
        self.declare_parameter('tilt_angle_deg', 20.0)

        # Vertical field of view of the camera in degrees.
        # 170° fisheye diagonal at 1280×720 → ~120° vertical.
        # Tune this if depth estimates feel consistently too far/close.
        self.declare_parameter('vertical_fov_deg', 120.0)

        # Frame dimensions — must match camera_side_node resolution.
        self.declare_parameter('frame_width',  1280)
        self.declare_parameter('frame_height',  720)

        # Camera-to-robot-centre X offset in metres (along robot forward axis).
        self.declare_parameter('camera_to_robot_offset_x', 0.2)

        # ── Read all parameters ──────────────────────────────────────────────
        self.min_duration  = float(self.get_parameter('min_stopped_duration').value)
        self.max_drift     = float(self.get_parameter('max_position_drift').value)
        self.track_timeout = float(self.get_parameter('track_timeout').value)

        self.cam_height    = float(self.get_parameter('camera_height_m').value)
        self.tilt_rad      = math.radians(
            float(self.get_parameter('tilt_angle_deg').value)
        )
        self.vfov_rad      = math.radians(
            float(self.get_parameter('vertical_fov_deg').value)
        )
        self.frame_w       = int(self.get_parameter('frame_width').value)
        self.frame_h       = int(self.get_parameter('frame_height').value)
        self.cam_offset_x  = float(self.get_parameter('camera_to_robot_offset_x').value)

        # Derived: horizontal FOV from vertical FOV + aspect ratio
        self.hfov_rad = self.vfov_rad * (self.frame_w / self.frame_h)

        # Frame centre pixels
        self.frame_cx = self.frame_w / 2.0
        self.frame_cy = self.frame_h / 2.0

        # ── Robot pose (updated by odom_callback) ────────────────────────────
        self.robot_x     = 0.0
        self.robot_y     = 0.0
        self.robot_theta = 0.0
        self._has_odom   = False

        # ── Active vehicle tracks {track_id: TrackedVehicle} ────────────────
        self.tracks       = {}
        self.next_track_id = 0

        # ── Subscriptions ────────────────────────────────────────────────────
        # /odometry/filtered published by ekf_filter_node (robot_localization,
        # panynj package). Fuses wheel/odom + /imu/data via EKF with
        # two_d_mode:true → full nav_msgs/Odometry with IMU-corrected yaw.
        #
        # NOTE: ekf_filter_node must be running before this node.
        # If /odometry/filtered is absent, odom_callback never fires and
        # robot_theta stays 0.0 — all vehicles project to the same world
        # location, triggering false stopped-vehicle alerts.
        # Verify before launch: ros2 topic hz /odometry/filtered
        self.create_subscription(
            Odometry, '/odometry/filtered', self.odom_callback, 10
        )
        # Detections from camera_side_node — publishes side:car, side:bus
        self.create_subscription(
            Detection2DArray, '/camera/side/detections',
            self.detection_callback, 10
        )

        # ── Publishers ───────────────────────────────────────────────────────
        # Simple Bool — used by behavior_coordinator
        self.stopped_pub = self.create_publisher(
            Bool, '/vision/stopped_vehicle', 10
        )
        # JSON details — used by dashboard and behavior_coordinator
        self.details_pub = self.create_publisher(
            String, '/vision/stopped_vehicle/details', 10
        )

        # Periodic cleanup of stale tracks
        self.create_timer(1.0, self.cleanup_tracks)

        self.get_logger().info('Stopped vehicle detector ready')
        self.get_logger().info('  Subscribing: /odometry/filtered, /camera/side/detections')
        self.get_logger().info(f'  Valid classes     : {sorted(VALID_CLASSES)}')
        self.get_logger().info(f'  Camera height     : {self.cam_height:.2f} m (84" above road)')
        self.get_logger().info(
            f'  Tilt angle        : '
            f'{math.degrees(self.tilt_rad):.1f}° below horizontal'
        )
        self.get_logger().info(
            f'  Vertical FOV      : {math.degrees(self.vfov_rad):.1f}°'
        )
        self.get_logger().info(
            f'  Horizontal FOV    : {math.degrees(self.hfov_rad):.1f}°'
        )
        self.get_logger().info(f'  Min stopped dur   : {self.min_duration:.1f} s')
        self.get_logger().info(f'  Max position drift: {self.max_drift:.2f} m')
        self.get_logger().info(f'  Track timeout     : {self.track_timeout:.1f} s')

    # Odometry callback — ego-motion source

    def odom_callback(self, msg):
        """Update robot pose from wheel odometry."""
        self._has_odom = True
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        # Extract yaw from quaternion
        q     = msg.pose.pose.orientation
        siny  = 2.0 * (q.w * q.z + q.x * q.y)
        cosy  = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.robot_theta = math.atan2(siny, cosy)


    # Tilt-compensated projection — pixel → camera-frame position

    def _pixel_to_camera_frame(self, px, py):
        """
        Convert a detection bbox centre (px, py) in full-frame pixel space
        to a (cam_forward, cam_lateral) position in metres using the physical geometry.

        Returns
        -------
        ground_dist : float
            Estimated ground distance in metres from camera base along the
            road surface (i.e. how far the vehicle is from the catwalk).
            Returns None if the ray angle is non-positive (looking up/flat)
            which would produce an invalid or infinite distance.
        lateral_dist : float
            Estimated lateral offset in metres. Positive = away from robot
            in the horizontal plane, negative = toward robot.
        """
        # Vertical angle of this pixel from the optical axis centre.
        # Positive = below optical axis (deeper into frame = looking more down).
        pixel_v_angle = (py - self.frame_cy) / self.frame_h * self.vfov_rad

        # Absolute ray angle below horizontal.
        # tilt_rad is the downward tilt of the optical axis from horizontal.
        # Pixels below frame centre increase the downward angle further.
        ray_angle = self.tilt_rad + pixel_v_angle

        # Safety guard — ray must point downward to hit the road
        # If ray_angle ≤ 0 the camera is looking at or above the horizon
        # for this pixel — no valid ground intersection
        if ray_angle <= 0.005:   # ~0.3° margin above horizontal
            return None, None

        # Ground distance using basic trigonometry:
        #   tan(ray_angle) = camera_height / ground_distance
        #   ground_distance = camera_height / tan(ray_angle)
        ground_dist = self.cam_height / math.tan(ray_angle)

        # Horizontal angle of this pixel from frame centre
        pixel_h_angle = (px - self.frame_cx) / self.frame_w * self.hfov_rad

        # Lateral offset at the estimated ground distance
        lateral_dist = ground_dist * math.tan(pixel_h_angle)

        return ground_dist, lateral_dist


    # Detection callback — main processing loop

    def detection_callback(self, msg):
        now = self.get_clock().now().nanoseconds / 1e9

        if not self._has_odom:
            # Do not process detections with uninitialized ego-pose.
            self.stopped_pub.publish(Bool(data=False))
            self._publish_details([])
            self.get_logger().warn(
                'Waiting for /odometry/filtered before processing detections',
                throttle_duration_sec=5.0,
            )
            return

        # Filter to only classes published by camera_side_node (side:car, side:bus)
        vehicle_detections = [
            d for d in msg.detections
            if d.results
            and d.results[0].hypothesis.class_id in VALID_CLASSES
        ]

        if not vehicle_detections:
            # Publish clear state — no vehicles visible
            self.stopped_pub.publish(Bool(data=False))
            self._publish_details([])
            return

        for det in vehicle_detections:
            # Bbox centre in full-frame pixel space (1280×720)
            # These coordinates are already in full-frame space — camera_side_node
            # applies the roi_y_offset correction before publishing
            px   = det.bbox.center.position.x
            py   = det.bbox.center.position.y
            conf = float(det.results[0].hypothesis.score)
            cls  = det.results[0].hypothesis.class_id   # 'side:car' or 'side:bus'

            # ── Step 1: Pixel → camera-frame position ─────────────────────
            # Tilt-compensated trigonometry using locked physical parameters:
            #   camera_height = 2.21 m (87")
            #   tilt_angle    = 20° below horizontal
            #   vertical_fov  = 120°
            ground_dist, lateral_dist = self._pixel_to_camera_frame(px, py)

            # Skip detections where the ray doesn't hit the road
            # (e.g. detections near the top of frame above horizon)
            if ground_dist is None:
                self.get_logger().debug(
                    f'Skipping detection at py={py:.0f} — ray above horizon',
                    throttle_duration_sec=2.0,
                )
                continue

            # Clamp to realistic tunnel range (1.5 m – 10 m from catwalk)
            # Anything beyond 10 m is too far for reliable stationarity tracking
            if not (1.5 <= ground_dist <= 10.0):
                continue

            # ── Step 2: Camera frame → world frame ────────────────────────
            # ground_dist  = distance along camera's forward axis (into road)
            # lateral_dist = distance along camera's lateral axis (along tunnel)
            #
            # The side camera faces perpendicular to the robot's travel direction.
            # Robot travel = along tunnel (theta direction in world frame).
            # Camera forward = perpendicular to tunnel = across the lane.
            #
            # In robot frame:
            #   cam_forward (ground_dist) → lateral in world (perpendicular to theta)
            #   cam_lateral (lateral_dist) → along tunnel in world (parallel to theta)
            #
            # World frame transform:
            world_x = (
                self.robot_x
                + ground_dist  * math.sin(self.robot_theta)           # across lane
                + lateral_dist * math.cos(self.robot_theta)           # along tunnel
                + self.cam_offset_x * math.cos(self.robot_theta)      # forward offset, rotated
            )
            world_y = (
                self.robot_y
                - ground_dist  * math.cos(self.robot_theta)           # across lane
                + lateral_dist * math.sin(self.robot_theta)           # along tunnel
                + self.cam_offset_x * math.sin(self.robot_theta)      # forward offset, rotated
            )

            # ── Step 3: Match to existing track or create new ─────────────
            matched_id = self._match_track(world_x, world_y, cls)
            if matched_id is not None:
                self.tracks[matched_id].update(world_x, world_y, now, conf)
            else:
                self.tracks[self.next_track_id] = TrackedVehicle(
                    world_x, world_y, now, cls, conf
                )
                self.next_track_id += 1

        # ── Step 4: Check stationarity across all tracks ──────────────────
        stopped_tracks = [
            (tid, t) for tid, t in self.tracks.items()
            if t.is_stopped(self.min_duration, self.max_drift)
        ]
        is_stopped = len(stopped_tracks) > 0

        # ── Step 5: Publish Bool flag ─────────────────────────────────────
        self.stopped_pub.publish(Bool(data=is_stopped))

        # ── Step 6: Publish rich details JSON ────────────────────────────
        self._publish_details(stopped_tracks)

        # ── Step 7: Log on new stopped detections ────────────────────────
        if is_stopped:
            for tid, t in stopped_tracks:
                cx, cy = t.centroid()
                self.get_logger().warn(
                    f'STOPPED VEHICLE — '
                    f'track={tid} class={t.vehicle_class} '
                    f'conf={t.confidence:.2f} '
                    f'pos=({cx:.1f},{cy:.1f})m '
                    f'duration={t.duration_stopped():.1f}s',
                    throttle_duration_sec=5.0,
                )


    # Details publisher

    def _publish_details(self, stopped_tracks):
        """
        Publish JSON details for all confirmed stopped vehicle tracks.
        Consumed by the dashboard and behavior_coordinator for rich alerts.

        Schema:
        {
          "active": bool,
          "stopped_vehicles": [
            {
              "track_id": int,
              "class": "side:car" | "side:bus",
              "confidence": float,
              "world_x": float,
              "world_y": float,
              "duration_s": float
            },
            ...
          ]
        }
        """
        vehicles = []
        for tid, t in stopped_tracks:
            cx, cy = t.centroid()
            vehicles.append({
                'track_id':   tid,
                'class':      t.vehicle_class,
                'confidence': round(t.confidence, 3),
                'world_x':    round(cx, 2),
                'world_y':    round(cy, 2),
                'duration_s': round(t.duration_stopped(), 1),
            })

        payload = {
            'active':           len(vehicles) > 0,
            'stopped_vehicles': vehicles,
        }
        msg      = String()
        msg.data = json.dumps(payload)
        self.details_pub.publish(msg)


    # Track matching

    def _match_track(self, world_x, world_y, vehicle_class, max_dist=2.0):
        """
        Associate a new detection with the nearest existing track.

        max_dist increased to 2.0 m (was 1.5 m) to account for the wider
        position spread introduced by the trig-based depth estimate vs the
        old linear heuristic. Still tight enough to prevent cross-track merging.
        """
        best_id   = None
        best_dist = max_dist
        for tid, track in self.tracks.items():
            if track.vehicle_class != vehicle_class:
                continue
            last = track.world_positions[-1]
            d = math.sqrt(
                (world_x - last[0]) ** 2 + (world_y - last[1]) ** 2
            )
            if d < best_dist:
                best_dist = d
                best_id   = tid
        return best_id


    # Stale track cleanup
    def cleanup_tracks(self):
        """Remove tracks not seen within track_timeout seconds."""
        now   = self.get_clock().now().nanoseconds / 1e9
        stale = [
            tid for tid, t in self.tracks.items()
            if (now - t.last_seen) > self.track_timeout
        ]
        for tid in stale:
            self.get_logger().debug(f'Pruned stale track {tid}')
            del self.tracks[tid]


# Entry point

def main(args=None):
    rclpy.init(args=args)
    node = StoppedVehicleDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
