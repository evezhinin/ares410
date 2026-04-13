#!/usr/bin/env python3

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateThroughPoses
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from tf2_ros import Buffer, TransformException, TransformListener


class InterpolatedWaypointFollower(Node):
    def __init__(self):
        super().__init__("interpolated_waypoint_follower")

        self.declare_parameter("goal_topic", "/goal_pose")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("global_frame", "map")
        self.declare_parameter("spacing_m", 0.6096)
        self.declare_parameter("tf_timeout_sec", 0.5)
        self.declare_parameter("poses_per_batch", 2)
        self.declare_parameter("pause_between_batches_sec", 1.5)

        self.goal_topic = str(self.get_parameter("goal_topic").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.global_frame = str(self.get_parameter("global_frame").value)
        self.spacing_m = float(self.get_parameter("spacing_m").value)
        self.tf_timeout_sec = float(self.get_parameter("tf_timeout_sec").value)
        self.poses_per_batch = int(self.get_parameter("poses_per_batch").value)
        self.pause_between_batches_sec = float(
            self.get_parameter("pause_between_batches_sec").value
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(self, NavigateThroughPoses, "navigate_through_poses")
        self.goal_sub = self.create_subscription(PoseStamped, self.goal_topic, self._goal_cb, 10)

        self._active_goal_handle = None
        self._pending_batches = []
        self._pause_timer = None

        self.get_logger().info(
            "Interpolating /goal_pose into NavigateThroughPoses "
            f"at {self.spacing_m:.4f} m spacing, "
            f"{self.poses_per_batch} poses per batch, "
            f"{self.pause_between_batches_sec:.1f}s pause"
        )

    def _goal_cb(self, msg: PoseStamped):
        if msg.header.frame_id and msg.header.frame_id != self.global_frame:
            self.get_logger().warn(
                f"Ignoring goal in frame '{msg.header.frame_id}', expected '{self.global_frame}'"
            )
            return

        start_pose = self._lookup_current_pose()
        if start_pose is None:
            return

        goal_poses = self._interpolate_poses(start_pose, msg)
        if not goal_poses:
            self.get_logger().warn("No interpolated poses were generated for the requested goal")
            return

        if not self.nav_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error("navigate_through_poses action server is not available")
            return

        self.get_logger().info(
            f"Prepared {len(goal_poses)} poses toward ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f})"
        )
        self._pending_batches = self._chunk_poses(goal_poses)
        self._send_next_batch()

    def _goal_response_cb(self, future):
        goal_handle = future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().warn("Interpolated NavigateThroughPoses batch was rejected")
            self._pending_batches = []
            return

        self._active_goal_handle = goal_handle
        self.get_logger().info("Interpolated NavigateThroughPoses batch accepted")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._batch_result_cb)

    def _batch_result_cb(self, future):
        try:
            result = future.result()
        except Exception as exc:  # pragma: no cover - defensive logging
            self.get_logger().warn(f"Failed to get NavigateThroughPoses batch result: {exc}")
            self._pending_batches = []
            return

        self._active_goal_handle = None
        status = result.status
        if status != 4:
            self.get_logger().warn(f"NavigateThroughPoses batch ended with status {status}")
            self._pending_batches = []
            return

        if not self._pending_batches:
            self.get_logger().info("Interpolated waypoint mission completed")
            return

        self.get_logger().info(
            f"Batch complete, pausing {self.pause_between_batches_sec:.1f}s for localization catch-up"
        )
        self._pause_timer = self.create_timer(
            self.pause_between_batches_sec, self._pause_timer_cb
        )

    def _pause_timer_cb(self):
        if self._pause_timer is not None:
            self._pause_timer.cancel()
            self.destroy_timer(self._pause_timer)
            self._pause_timer = None
        self._send_next_batch()

    def _send_next_batch(self):
        if not self._pending_batches:
            return

        batch = self._pending_batches.pop(0)
        goal_msg = NavigateThroughPoses.Goal()
        goal_msg.poses = batch

        self.get_logger().info(f"Sending batch of {len(batch)} poses")
        send_future = self.nav_client.send_goal_async(goal_msg)
        send_future.add_done_callback(self._goal_response_cb)

    def _lookup_current_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.global_frame,
                self.base_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=self.tf_timeout_sec),
            )
        except TransformException as exc:
            self.get_logger().warn(f"Could not get current robot pose: {exc}")
            return None

        pose = PoseStamped()
        pose.header.stamp = transform.header.stamp
        pose.header.frame_id = self.global_frame
        pose.pose.position.x = transform.transform.translation.x
        pose.pose.position.y = transform.transform.translation.y
        pose.pose.position.z = transform.transform.translation.z
        pose.pose.orientation = transform.transform.rotation
        return pose

    def _interpolate_poses(self, start_pose: PoseStamped, goal_pose: PoseStamped):
        start_x = start_pose.pose.position.x
        start_y = start_pose.pose.position.y
        goal_x = goal_pose.pose.position.x
        goal_y = goal_pose.pose.position.y

        dx = goal_x - start_x
        dy = goal_y - start_y
        distance = math.hypot(dx, dy)

        if distance < 1e-6:
            single_goal = PoseStamped()
            single_goal.header = goal_pose.header
            single_goal.pose = goal_pose.pose
            return [single_goal]

        num_segments = max(1, math.ceil(distance / self.spacing_m))
        heading = math.atan2(dy, dx)
        heading_qz = math.sin(heading / 2.0)
        heading_qw = math.cos(heading / 2.0)

        poses = []
        for index in range(1, num_segments):
            t = index / num_segments
            pose = PoseStamped()
            pose.header = goal_pose.header
            pose.pose.position.x = start_x + dx * t
            pose.pose.position.y = start_y + dy * t
            pose.pose.position.z = goal_pose.pose.position.z
            pose.pose.orientation.x = 0.0
            pose.pose.orientation.y = 0.0
            pose.pose.orientation.z = heading_qz
            pose.pose.orientation.w = heading_qw
            poses.append(pose)

        final_pose = PoseStamped()
        final_pose.header = goal_pose.header
        final_pose.pose = goal_pose.pose
        poses.append(final_pose)
        return poses

    def _chunk_poses(self, poses):
        batch_size = max(1, self.poses_per_batch)
        return [poses[index:index + batch_size] for index in range(0, len(poses), batch_size)]


def main(args=None):
    rclpy.init(args=args)
    node = InterpolatedWaypointFollower()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
