#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
import subprocess
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class ObstacleMonitor(Node):
    def __init__(self):
        super().__init__("obstacle_monitor")

        # Use dedicated front and rear lidars only. A narrow forward corridor filter
        # keeps tunnel walls from being treated as blocking obstacles.
        self.declare_parameter("danger_distance", 1.0)
        self.declare_parameter("warning_distance", 1.5)
        self.declare_parameter("slow_speed_factor", 0.4)
        self.declare_parameter("front_arc_degrees", 120.0)
        self.declare_parameter("rear_arc_degrees", 120.0)
        self.declare_parameter("corridor_half_width", 0.18)
        self.declare_parameter("cmd_timeout", 0.6)
        self.declare_parameter("scan_timeout", 0.5)
        self.declare_parameter("reverse_speed_threshold", -0.05)
        self.declare_parameter("front_scan_topics", ["/scan_front"])
        self.declare_parameter("rear_scan_topics", ["/scan_rear"])

        self.danger_dist = float(self.get_parameter("danger_distance").value)
        self.warning_dist = float(self.get_parameter("warning_distance").value)
        self.slow_factor = float(self.get_parameter("slow_speed_factor").value)
        self.front_arc = math.radians(float(self.get_parameter("front_arc_degrees").value))
        self.rear_arc = math.radians(float(self.get_parameter("rear_arc_degrees").value))
        self.corridor_half_width = float(self.get_parameter("corridor_half_width").value)
        self.cmd_timeout = float(self.get_parameter("cmd_timeout").value)
        self.scan_timeout = float(self.get_parameter("scan_timeout").value)
        self.reverse_speed_threshold = float(
            self.get_parameter("reverse_speed_threshold").value
        )
        self.front_scan_topics = list(self.get_parameter("front_scan_topics").value)
        self.rear_scan_topics = list(self.get_parameter("rear_scan_topics").value)

        self.front_scan_state = {}
        self.rear_scan_state = {}
        self.scan_subs = []
        self.min_distance = float("inf")
        self.min_angle = 0.0
        self.active_zone = "front"

        for topic in self.front_scan_topics:
            self.scan_subs.append(
                self.create_subscription(
                    LaserScan,
                    topic,
                    lambda msg, scan_topic=topic: self.scan_callback(
                        msg, scan_topic, "front"
                    ),
                    10,
                )
            )

        for topic in self.rear_scan_topics:
            self.scan_subs.append(
                self.create_subscription(
                    LaserScan,
                    topic,
                    lambda msg, scan_topic=topic: self.scan_callback(
                        msg, scan_topic, "rear"
                    ),
                    10,
                )
            )

        self.cmd_vel_sub = self.create_subscription(
            Twist, "cmd_vel", self.cmd_vel_callback, 10
        )
        self.safe_cmd_pub = self.create_publisher(Twist, "cmd_vel_safe", 10)

        self.last_cmd = Twist()
        self.last_cmd_time = self.get_clock().now()

        self.manual_override = False
        self.create_subscription(Bool, "/manual_override", self.override_cb, 10)

        self.create_timer(0.05, self.monitor_callback)

        self.get_logger().info(
            f"Safety: DANGER<{self.danger_dist}m, WARN<{self.warning_dist}m"
        )
        self.get_logger().info(
            f"Front safety topics: {self.front_scan_topics}, rear safety topics: {self.rear_scan_topics}"
        )
        self.get_logger().info(
            f"Corridor half-width: {self.corridor_half_width:.2f} m"
        )

    def scan_callback(self, msg, topic, zone):
        min_dist = float("inf")
        min_angle = 0.0
        arc = self.front_arc if zone == "front" else self.rear_arc

        for index, measured_range in enumerate(msg.ranges):
            angle = msg.angle_min + index * msg.angle_increment
            if abs(angle) > arc / 2:
                continue

            if not (msg.range_min < measured_range < msg.range_max):
                continue

            x = measured_range * math.cos(angle)
            y = measured_range * math.sin(angle)

            # Only consider points directly ahead of the active lidar and close to
            # the robot centerline so tunnel walls do not trigger unnecessary stops.
            if x <= 0.0:
                continue
            if abs(y) > self.corridor_half_width:
                continue

            if measured_range < min_dist:
                min_dist = measured_range
                min_angle = angle

        state_bucket = self.front_scan_state if zone == "front" else self.rear_scan_state
        state_bucket[topic] = {
            "distance": min_dist,
            "angle": min_angle,
            "stamp": self.get_clock().now(),
        }

    def cmd_vel_callback(self, msg):
        self.last_cmd = msg
        self.last_cmd_time = self.get_clock().now()

    def override_cb(self, msg):
        if msg.data != self.manual_override:
            self.get_logger().info(
                f"Manual override {'ENGAGED' if msg.data else 'DISENGAGED'}"
            )
            if msg.data:
                self._set_nav2_active(False)
            else:
                self._set_nav2_active(True)
        self.manual_override = msg.data

    def _set_nav2_active(self, active):
        import threading
        action = "activate" if active else "deactivate"
        # Deactivate controller first (stops commands), then bt_navigator
        # Activate in reverse order
        nodes = ["/controller_server", "/bt_navigator"] if not active else ["/bt_navigator", "/controller_server"]
        env = {**__import__("os").environ, "ROS_DOMAIN_ID": "42"}

        def _run():
            for node_name in nodes:
                try:
                    subprocess.run(
                        ["ros2", "lifecycle", "set", node_name, action],
                        env=env,
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        timeout=5,
                    )
                    self.get_logger().info(f"Nav2 {node_name} -> {action}")
                except Exception as e:
                    self.get_logger().warn(f"Failed to {action} {node_name}: {e}")

        threading.Thread(target=_run, daemon=True).start()

    def _best_scan(self, scan_state):
        now = self.get_clock().now()
        best_distance = float("inf")
        best_angle = 0.0

        for state in scan_state.values():
            age = (now - state["stamp"]).nanoseconds / 1e9
            if age > self.scan_timeout:
                continue
            if state["distance"] < best_distance:
                best_distance = state["distance"]
                best_angle = state["angle"]

        return best_distance, best_angle

    def monitor_callback(self):
        if self.manual_override:
            return
        safe_cmd = Twist()
        cmd_age = (self.get_clock().now() - self.last_cmd_time).nanoseconds / 1e9

        if cmd_age > self.cmd_timeout:
            self.safe_cmd_pub.publish(safe_cmd)
            return

        if self.last_cmd.linear.x < self.reverse_speed_threshold:
            self.active_zone = "rear"
            self.min_distance, self.min_angle = self._best_scan(self.rear_scan_state)
        else:
            self.active_zone = "front"
            self.min_distance, self.min_angle = self._best_scan(self.front_scan_state)

        if self.min_distance < self.danger_dist:
            safe_cmd.linear.x = 0.0
            safe_cmd.linear.y = 0.0
            safe_cmd.angular.z = 0.0
            self.get_logger().error(
                f"DANGER: {self.active_zone} obstacle at {self.min_distance:.2f}m "
                f"({math.degrees(self.min_angle):.0f} deg) - stopped",
                throttle_duration_sec=0.5,
            )
        elif self.min_distance < self.warning_dist:
            safe_cmd.linear.x = self.last_cmd.linear.x * self.slow_factor
            safe_cmd.linear.y = self.last_cmd.linear.y * self.slow_factor
            safe_cmd.angular.z = self.last_cmd.angular.z
            self.get_logger().warn(
                f"Warning: {self.active_zone} obstacle at {self.min_distance:.2f}m "
                f"({math.degrees(self.min_angle):.0f} deg) - slowed to "
                f"{self.slow_factor * 100:.0f}%",
                throttle_duration_sec=1.0,
            )
        else:
            safe_cmd = self.last_cmd

        self.safe_cmd_pub.publish(safe_cmd)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleMonitor()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
