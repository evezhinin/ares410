#!/usr/bin/env python3
"""

Monitors both front and rear LIDAR scans for static obstructions on the
catwalk corridor (cones, drums, debris, etc.) and publishes a confirmed alert
once an object has persisted in the path for a minimum duration.

  - obstacle_monitor will still stop the robot at ~1m; this node fires the
    alert at 0.5–4.0m, before that hard stop
 
  - Tracks front and rear independently; each direction has its own
    persistence timer and alert state.

Topics:
  Subscribes:
    /scan_front        (sensor_msgs/LaserScan)
    /scan_rear         (sensor_msgs/LaserScan)
    /odometry/filtered (nav_msgs/Odometry) — velocity gate

  Publishes:
    /behavior/obstruction_alert (std_msgs/String, JSON)
      {
        "active":      bool,
        "direction":   "front" | "rear",
        "distance_m":  float,
        "angle_deg":   float,
        "duration_sec": float
      }
"""

import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import String


class ObstructionDetectorNode(Node):

    def __init__(self):
        super().__init__('obstruction_detector')

        # ── Parameters ───────────────────────────────────────────────────────
        self.declare_parameter('detection_range_min',  0.5)   # m — ignore wall returns very close
        self.declare_parameter('detection_range_max',  4.0)   # m — alert window ahead of obstacle_monitor
        self.declare_parameter('corridor_half_width',  0.18)  # m — matches obstacle_monitor
        self.declare_parameter('persistence_seconds',  3.0)   # s — must be static this long to confirm
        self.declare_parameter('min_patrol_speed',     0.05)  # m/s — below this → robot considered stopped
        self.declare_parameter('scan_timeout',         0.5)   # s — stale scan age cutoff
        self.declare_parameter('alert_clear_seconds',  2.0)   # s — no detection before clearing alert

        self._range_min      = float(self.get_parameter('detection_range_min').value)
        self._range_max      = float(self.get_parameter('detection_range_max').value)
        self._corridor_hw    = float(self.get_parameter('corridor_half_width').value)
        self._persist_sec    = float(self.get_parameter('persistence_seconds').value)
        self._min_patrol_spd = float(self.get_parameter('min_patrol_speed').value)
        self._scan_timeout   = float(self.get_parameter('scan_timeout').value)
        self._clear_sec      = float(self.get_parameter('alert_clear_seconds').value)

        # Per-direction state 
        # Each direction tracks: when an obstruction was first seen, last seen, current detected distance/angle, and whether an alert is active.
        self._state = {
            'front': self._new_dir_state(),
            'rear':  self._new_dir_state(),
        }

        # Latest robot speed from odometry
        self._robot_speed = 0.0

        # Subscriptions 
        self.create_subscription(
            LaserScan, '/scan_front',
            lambda msg: self._scan_cb(msg, 'front'),
            qos_profile_sensor_data,
        )
        self.create_subscription(
            LaserScan, '/scan_rear',
            lambda msg: self._scan_cb(msg, 'rear'),
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Odometry, '/odometry/filtered',
            self._odom_cb,
            10,
        )

        # Publisher 
        self._alert_pub = self.create_publisher(String, '/behavior/obstruction_alert', 10)

        # Update timer — 10 Hz
        self.create_timer(0.1, self._update)

        self.get_logger().info('Obstruction detector ready')
        self.get_logger().info(
            f'  Detection window : {self._range_min:.1f}m – {self._range_max:.1f}m'
        )
        self.get_logger().info(
            f'  Corridor width   : ±{self._corridor_hw:.2f}m'
        )
        self.get_logger().info(
            f'  Persistence gate : {self._persist_sec:.1f}s'
        )
        self.get_logger().info(
            f'  Patrol speed gate: >{self._min_patrol_spd:.2f} m/s'
        )
        self.get_logger().info(
            '  Monitors         : /scan_front  /scan_rear'
        )
        self.get_logger().info(
            '  Publishes        : /behavior/obstruction_alert'
        )

    #  State helpers 

    def _new_dir_state(self):
        return {
            'first_seen':  None,   # rclpy.Time — when obstruction first entered corridor
            'last_seen':   None,   # rclpy.Time — most recent frame with obstruction
            'distance_m':  None,   # float
            'angle_deg':   None,   # float
            'alert_active': False, # bool — True once confirmed and alert published
        }

    # Callbacks 

    def _odom_cb(self, msg: Odometry):
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        self._robot_speed = math.sqrt(vx * vx + vy * vy)

    def _scan_cb(self, msg: LaserScan, direction: str):
        """
        Extract the nearest corridor obstruction from a LIDAR scan.
        """
        nearest_dist  = float('inf')
        nearest_angle = 0.0

        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r):
                continue
            if not (msg.range_min < r < msg.range_max):
                continue
            if not (self._range_min <= r <= self._range_max):
                continue

            angle = msg.angle_min + i * msg.angle_increment
            x = r * math.cos(angle)
            y = r * math.sin(angle)

            if x <= 0.0:
                continue
            if abs(y) > self._corridor_hw:
                continue

            if r < nearest_dist:
                nearest_dist  = r
                nearest_angle = angle

        now = self.get_clock().now()
        s   = self._state[direction]

        if math.isfinite(nearest_dist):
            # Obstruction visible this frame
            if s['first_seen'] is None:
                s['first_seen'] = now
                self.get_logger().debug(
                    f'[{direction}] Obstruction first seen at {nearest_dist:.2f}m '
                    f'({math.degrees(nearest_angle):.1f}°)'
                )
            s['last_seen']  = now
            s['distance_m'] = nearest_dist
            s['angle_deg']  = math.degrees(nearest_angle)
        else:
            pass

    # Main update loop 

    def _update(self):
        now = self.get_clock().now()

        for direction, s in self._state.items():
            self._evaluate_direction(direction, s, now)

    def _evaluate_direction(self, direction: str, s: dict, now):
        """
        State machine per direction:
          IDLE       → first_seen set → WATCHING
          WATCHING   → persisted ≥ persist_sec → CONFIRMED (publish alert active=True)
          CONFIRMED  → last_seen stale ≥ clear_sec → CLEAR (publish alert active=False)
        """
        # Checks if last_seen is stale (nothing detected recently)
        if s['last_seen'] is not None:
            age_last = (now - s['last_seen']).nanoseconds * 1e-9
            if age_last > self._clear_sec:
                # Obstruction gone
                if s['alert_active']:
                    self._publish_alert(direction, active=False,
                                        distance_m=s['distance_m'],
                                        angle_deg=s['angle_deg'],
                                        duration_sec=0.0)
                    self.get_logger().info(
                        f'[{direction}] Obstruction cleared'
                    )
                self._reset_direction(s)
                return

        if s['first_seen'] is None:
            return  # Nothing detected yet

        duration = (now - s['first_seen']).nanoseconds * 1e-9

        # Alert already active — just keep publishing at low rate 
        if s['alert_active']:
            return

        # Not yet confirmed — check persistence and patrol gates 
        if duration < self._persist_sec:
            return  # Still within grace period

        # Velocity gate — only alert while robot is patrolling
        # (avoids firing alerts when the robot is already halted by obstacle_monitor)
        if self._robot_speed < self._min_patrol_spd:
            self.get_logger().debug(
                f'[{direction}] Obstruction persisted {duration:.1f}s but robot '
                f'speed {self._robot_speed:.2f} m/s < gate {self._min_patrol_spd:.2f} — holding'
            )
            return

        # Confirmed — publish alert
        s['alert_active'] = True
        self._publish_alert(
            direction,
            active=True,
            distance_m=s['distance_m'],
            angle_deg=s['angle_deg'],
            duration_sec=duration,
        )
        self.get_logger().warn(
            f'[{direction.upper()}] OBSTRUCTION CONFIRMED: '
            f'{s["distance_m"]:.2f}m at {s["angle_deg"]:.1f}° '
            f'(persisted {duration:.1f}s)'
        )

    def _reset_direction(self, s: dict):
        s['first_seen']   = None
        s['last_seen']    = None
        s['distance_m']   = None
        s['angle_deg']    = None
        s['alert_active'] = False

    def _publish_alert(self, direction: str, active: bool,
                       distance_m, angle_deg, duration_sec: float):
        payload = {
            'active':       active,
            'direction':    direction,
            'distance_m':   round(float(distance_m), 3) if distance_m is not None else None,
            'angle_deg':    round(float(angle_deg), 1)  if angle_deg  is not None else None,
            'duration_sec': round(duration_sec, 1),
        }
        msg      = String()
        msg.data = json.dumps(payload)
        self._alert_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ObstructionDetectorNode()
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
