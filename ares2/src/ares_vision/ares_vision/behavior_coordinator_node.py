import json
import math

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan
from vision_msgs.msg import Detection2DArray
from std_msgs.msg import String, Bool


# Camera constants

# Front / rear cameras: Logitech C920x horizontal FOV
_HFOV_FRONT_REAR_RAD = math.radians(78.0)
_IMAGE_WIDTH          = 1280

# Angular window around the projected LIDAR angle to search for returns
_LIDAR_ARC_RAD  = math.radians(10.0)

# How old a scan can be before treating it as stale
_MAX_SCAN_AGE_SEC = 0.5


class BehaviorCoordinator(Node):
    def __init__(self):
        super().__init__('behavior_coordinator')

        # LIDAR state 
        # Only used for front/rear camera person gating — NOT for side camera
        self.detection_distance_m = 2.4384   # 8 feet
        self._latest_front_scan: LaserScan = None
        self._latest_front_scan_time       = None
        self._latest_rear_scan: LaserScan = None
        self._latest_rear_scan_time       = None

        # Obstruction state 
        # Set by /behavior/obstruction_alert callback from obstruction_detector_node
        self._obstruction_active  = False
        self._obstruction_details = None   # raw JSON string from detector
        self._obs_alert_active    = False

        #  Stopped vehicle state 
        # Set by /vision/stopped_vehicle callback, consumed in detection_callback
        self._stopped_vehicle_active  = False
        self._stopped_vehicle_details = None   # raw JSON string from detector
        self._sv_alert_active         = False

        # Safety / command state 
        self.safety_active          = False
        self.current_command        = 'PATROL'
        self.command_count          = 0
        self.last_command_change_time = self.get_clock().now()
        self._alert_active          = False

        #  Person debounce parameters 
        self.person_frames_required     = 5
        self.person_hold_seconds        = 2.0
        self.no_person_frames_to_clear  = 8
        self.min_person_conf            = 0.70

        self._person_streak      = 0
        self._no_person_streak   = 0
        self._person_hold_until  = None

        # Subscriptions 
        self.create_subscription(
            Detection2DArray,
            'vision/detected_objects',
            self.detection_callback,
            10,
        )
        self.create_subscription(
            LaserScan,
            '/scan_front',
            self._scan_front_cb,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            LaserScan,
            '/scan_rear',
            self._scan_rear_cb,
            qos_profile_sensor_data,
        )
        # Obstruction alert — from obstruction_detector_node
        self.create_subscription(
            String,
            '/behavior/obstruction_alert',
            self._obstruction_alert_cb,
            10,
        )
        # Confirmed stopped vehicle — from stopped_vehicle_detector
        self.create_subscription(
            Bool,
            '/vision/stopped_vehicle',
            self._stopped_vehicle_cb,
            10,
        )
        # JSON details — forwarded to dashboard via stopped_vehicle_alert
        self.create_subscription(
            String,
            '/vision/stopped_vehicle/details',
            self._stopped_vehicle_details_cb,
            10,
        )

        #  Publishers 
        self.command_pub      = self.create_publisher(String, 'behavior/command',                   10)
        self.safety_pub       = self.create_publisher(Bool,   '/safety_stop',                       10)
        self.person_alert_pub = self.create_publisher(String, '/behavior/person_alert',             10)
        self.obs_alert_pub    = self.create_publisher(String, '/behavior/obstruction_detected',     10)
        self.sv_alert_pub     = self.create_publisher(String, '/behavior/stopped_vehicle_alert',    10)

        # Republish safety stop at 10 Hz — prevents latch if subscriber restarts
        self.create_timer(0.1, self._republish_safety)

        self.get_logger().info('Behavior coordinator ready')
        self.get_logger().info(
            '  Subscribes: vision/detected_objects, /scan_front, /scan_rear, '
            '/behavior/obstruction_alert, '
            '/vision/stopped_vehicle, /vision/stopped_vehicle/details'
        )
        self.get_logger().info(
            '  Publishes : behavior/command, /safety_stop, '
            '/behavior/person_alert, /behavior/obstruction_detected, '
            '/behavior/stopped_vehicle_alert'
        )
        self.get_logger().info(
            f'  Person debounce: require {self.person_frames_required} frames, '
            f'hold {self.person_hold_seconds:.1f}s, '
            f'clear after {self.no_person_frames_to_clear} frames, '
            f'min_conf {self.min_person_conf:.2f}'
        )
        self.get_logger().info(
            '  Side camera: NO LIDAR gating (perpendicular to travel axis)'
        )
        self.get_logger().info(
            '  Front/rear : LIDAR-gated at '
            f'{self.detection_distance_m:.2f} m ({self.detection_distance_m / 0.3048:.1f} ft)'
        )


    # LIDAR callbacks — front/rear only

    def _scan_front_cb(self, msg: LaserScan):
        self._latest_front_scan      = msg
        self._latest_front_scan_time = self.get_clock().now()

    def _scan_rear_cb(self, msg: LaserScan):
        self._latest_rear_scan      = msg
        self._latest_rear_scan_time = self.get_clock().now()

    def _lidar_min_range_at(self, target_angle: float, scan: LaserScan, scan_time) -> float:
        """
        Return the minimum valid LIDAR range within ±_LIDAR_ARC_RAD of
        target_angle. Returns 0.0 when no scan is available as a fail-safe
        (allows the detection through rather than silently dropping it).
        """
        if scan is None:
            return 0.0
        age = (self.get_clock().now() - scan_time).nanoseconds * 1e-9
        if age > _MAX_SCAN_AGE_SEC:
            return 0.0   # stale — fail-safe: let detection through

        target_angle = math.atan2(math.sin(target_angle), math.cos(target_angle))

        ranges = np.array(scan.ranges,  dtype=np.float32)
        angles = scan.angle_min + np.arange(len(ranges), dtype=np.float32) * scan.angle_increment

        valid  = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
        angles = np.arctan2(np.sin(angles), np.cos(angles))
        diff   = np.abs(np.arctan2(
            np.sin(target_angle - angles),
            np.cos(target_angle - angles),
        ))
        mask = valid & (diff <= _LIDAR_ARC_RAD)
        if not np.any(mask):
            return float('inf')
        return float(np.min(ranges[mask]))

    def _is_within_range(self, det, camera_prefix: str) -> bool:
        """
        Side camera is explicitly EXCLUDED from LIDAR gating — it looks
        perpendicular to the robot travel axis into the tunnel lane, so
        LIDAR returns (which sweep the forward/rear arc) are irrelevant.
        Front and rear cameras use the Logitech C920x 78° HFOV.
        """
        # Side camera — bypass LIDAR entirely, always in range
        if camera_prefix == 'side':
            return True

        cx = det.bbox.center.position.x

        if camera_prefix == 'front':
            # Left pixel → positive (CCW/left) LIDAR angle
            target = -(cx / _IMAGE_WIDTH - 0.5) * _HFOV_FRONT_REAR_RAD
            return self._lidar_min_range_at(
                target,
                self._latest_front_scan,
                self._latest_front_scan_time,
            ) <= self.detection_distance_m

        if camera_prefix == 'rear':
            # rear_low_laser frame has 180° yaw: x=backward, y=right (flipped).
            # Camera mirror and y-axis flip cancel — same formula as front.
            target = -(cx / _IMAGE_WIDTH - 0.5) * _HFOV_FRONT_REAR_RAD
            return self._lidar_min_range_at(
                target,
                self._latest_rear_scan,
                self._latest_rear_scan_time,
            ) <= self.detection_distance_m
        return True   # unknown prefix — don't filter


    # Obstruction callback

    def _obstruction_alert_cb(self, msg: String):
        """Receive obstruction alert JSON from obstruction_detector_node."""
        try:
            payload = json.loads(msg.data)
            self._obstruction_active  = bool(payload.get('active', False))
            self._obstruction_details = msg.data
        except (json.JSONDecodeError, TypeError):
            pass

    # Stopped vehicle callbacks

    def _stopped_vehicle_cb(self, msg: Bool):
        """Receive confirmed stopped vehicle flag from stopped_vehicle_detector."""
        self._stopped_vehicle_active = bool(msg.data)

    def _stopped_vehicle_details_cb(self, msg: String):
        """Receive JSON details from stopped_vehicle_detector."""
        self._stopped_vehicle_details = msg.data


    # Safety republish timer

    def _republish_safety(self):
        msg      = Bool()
        msg.data = bool(self.safety_active)
        self.safety_pub.publish(msg)

    # Main detection callback — priority ladder

    def detection_callback(self, msg: Detection2DArray):
        now = self.get_clock().now()

        persons = []

        for det in msg.detections:
            if not det.results:
                continue
            cid       = str(det.results[0].hypothesis.class_id)
            conf      = float(det.results[0].hypothesis.score)
            cid_lower = cid.lower()

            # Person detection (front / rear cameras, LIDAR-gated)
            # Side camera vehicle detections (side:car, side:bus) are NOT
            # processed here — they feed stopped_vehicle_detector only.
            # Raw vehicle detections are never acted on directly because
            # the tunnel has constant active traffic — acting on every
            # passing car would stop the robot on every frame.
            # Only confirmed stopped vehicles (6s+ stationary) trigger
            # a command via /vision/stopped_vehicle subscription.
            if 'person' in cid_lower and conf >= self.min_person_conf:
                if (cid_lower.startswith('front:')
                        or cid_lower.startswith('rear:')
                        or cid_lower.startswith('side:')):
                    prefix = cid_lower.split(':', 1)[0]
                    if self._is_within_range(det, prefix):
                        persons.append((cid, conf))


        # PRIORITY 1 — Person → EMERGENCY_STOP


        # Person debounce — streak counter
        if persons:
            self._person_streak    += 1
            self._no_person_streak  = 0
        else:
            self._no_person_streak += 1
            if self._no_person_streak >= self.no_person_frames_to_clear:
                self._person_streak = 0

        # Hold window — keep STOP active briefly after person disappears
        if self._person_hold_until is not None and now < self._person_hold_until:
            self._set_safety(True)
            self._issue_command(
                'EMERGENCY_STOP',
                'Holding EMERGENCY_STOP (recent person detection)',
                severity='ERROR',
            )
            return

        # Trigger STOP only after N consecutive high-confidence frames
        if self._person_streak >= self.person_frames_required:
            self._person_hold_until = now + Duration(seconds=self.person_hold_seconds)
            self._set_safety(True)
            if not self._alert_active:
                self._alert_active = True
                self._publish_person_alert(persons)
            self._issue_command(
                'EMERGENCY_STOP',
                f'Person detected: {len(persons)} from '
                f'{self._get_sources(persons)} (streak={self._person_streak})',
                severity='ERROR',
            )
            return

        # Clear person safety stop
        self._set_safety(False)
        self._person_hold_until = None
        if self._alert_active:
            self._alert_active = False
            self._publish_person_alert([])


        # PRIORITY 1.5 — Static obstruction on catwalk → OBSTRUCTION_ALERT
        # Does NOT trigger a safety stop — obstacle_monitor (panynj) already
        # stops the robot at 1m. This fires an early alert to the command center
        # while the robot is still approaching, satisfying the 2-minute window.

        if self._obstruction_active:
            if not self._obs_alert_active:
                self._obs_alert_active = True
                self._publish_obstruction_alert(active=True)
            self._issue_command(
                'OBSTRUCTION_ALERT',
                'Static obstruction detected on catwalk',
                severity='WARN',
            )
            return

        # Clear obstruction alert when signal drops
        if self._obs_alert_active:
            self._obs_alert_active = False
            self._publish_obstruction_alert(active=False)


        # PRIORITY 2 — Confirmed stopped vehicle → STOPPED_VEHICLE_ALERT

        # _stopped_vehicle_active is set by the /vision/stopped_vehicle
        # subscription — a confirmed, debounced signal from stopped_vehicle_detector
        # that a vehicle has been stationary for ≥ 6 seconds in world frame.
        if self._stopped_vehicle_active:
            self._set_safety(True)
            if not self._sv_alert_active:
                self._sv_alert_active = True
                self._publish_stopped_vehicle_alert(active=True)
            self._issue_command(
                'STOPPED_VEHICLE_ALERT',
                'Confirmed stopped vehicle on roadway',
                severity='ERROR',
            )
            return

        # Clear stopped vehicle alert when signal drops
        if self._sv_alert_active:
            self._sv_alert_active = False
            self._publish_stopped_vehicle_alert(active=False)


        # PRIORITY 3 — Default patrol

        self._set_safety(False)
        self._issue_command('PATROL', 'No detections — continuing patrol', severity='INFO')


    # Helpers

    def _set_safety(self, stop_active: bool):
        self.safety_active = bool(stop_active)

    def _issue_command(self, command: str, message: str, severity: str = 'INFO'):
        if command != self.current_command:
            self.get_logger().info(f'[{severity}] → {command}: {message}')
            self.current_command          = command
            self.command_count            = 0
            self.last_command_change_time = self.get_clock().now()

        cmd      = String()
        cmd.data = command
        self.command_pub.publish(cmd)

        self.command_count += 1
        if self.command_count % 50 == 0:
            active_for = (
                self.get_clock().now() - self.last_command_change_time
            ).nanoseconds * 1e-9
            self.get_logger().info(
                f'Status: {command} (active for {active_for:.1f}s)',
                throttle_duration_sec=5.0,
            )

    def _publish_person_alert(self, persons):
        cameras = []
        for cid, conf in persons:
            cam = cid.split(':', 1)[0] if ':' in cid else 'unknown'
            cameras.append({'camera': cam, 'confidence': round(conf, 3)})
        payload  = {'active': bool(persons), 'cameras': cameras}
        msg      = String()
        msg.data = json.dumps(payload)
        self.person_alert_pub.publish(msg)

    def _publish_obstruction_alert(self, active: bool):
        """Forward obstruction details from obstruction_detector_node to dashboard."""
        if self._obstruction_details and active:
            try:
                payload = json.loads(self._obstruction_details)
                payload['active'] = active
            except (json.JSONDecodeError, TypeError):
                payload = {'active': active}
        else:
            payload = {'active': active}

        msg      = String()
        msg.data = json.dumps(payload)
        self.obs_alert_pub.publish(msg)

    def _publish_stopped_vehicle_alert(self, active: bool):
        """
        Forward the stopped vehicle details from stopped_vehicle_detector
        to the dashboard and any other subscribers.
        If details are available they are forwarded as-is with an 'active'
        override. If not available a minimal payload is sent.
        """
        if self._stopped_vehicle_details and active:
            try:
                payload = json.loads(self._stopped_vehicle_details)
                payload['active'] = active
            except (json.JSONDecodeError, TypeError):
                payload = {'active': active, 'stopped_vehicles': []}
        else:
            payload = {'active': active, 'stopped_vehicles': []}

        msg      = String()
        msg.data = json.dumps(payload)
        self.sv_alert_pub.publish(msg)

    def _get_sources(self, detections):
        sources = set()
        for cid, _ in detections:
            if ':' in cid:
                sources.add(cid.split(':', 1)[0])
        return ', '.join(sorted(sources)) if sources else 'unknown'


# Entry point

def main(args=None):
    rclpy.init(args=args)
    node = BehaviorCoordinator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
