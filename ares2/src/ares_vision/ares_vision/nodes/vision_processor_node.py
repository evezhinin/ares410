#!/usr/bin/env python3
"""
Vision Processor Node - Enhanced Fusion with Source Tracking

Fixes:
- Always publishes unified detections at 10Hz (even if empty)
- Adds stale-timeout so old detections cannot persist forever
- Avoids double-prefixing class_id if camera already tags it
"""

import rclpy
from rclpy.node import Node
from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose


class VisionProcessorNode(Node):
    def __init__(self):
        super().__init__("vision_processor_node")

        self.declare_parameter("stale_timeout_sec", 0.5)
        self.stale_timeout = float(self.get_parameter("stale_timeout_sec").value)

        self.front_detections = Detection2DArray()
        self.rear_detections = Detection2DArray()
        self.side_detections = Detection2DArray()

        self.front_time = None
        self.rear_time = None
        self.side_time = None

        self.create_subscription(Detection2DArray, "camera/front/detections", self.front_callback, 10)
        self.create_subscription(Detection2DArray, "camera/rear/detections", self.rear_callback, 10)
        self.create_subscription(Detection2DArray, "camera/side/detections", self.side_callback, 10)

        self.unified_pub = self.create_publisher(Detection2DArray, "vision/detected_objects", 10)
        self.create_timer(0.1, self.publish_unified)

        self.get_logger().info("Vision processor ready (enhanced fusion mode)")
        self.get_logger().info("  Publishes: vision/detected_objects (10Hz, always)")
        self.get_logger().info(f"  Stale timeout: {self.stale_timeout:.2f}s")

    def front_callback(self, msg: Detection2DArray):
        self.front_detections = msg
        self.front_time = self.get_clock().now()

    def rear_callback(self, msg: Detection2DArray):
        self.rear_detections = msg
        self.rear_time = self.get_clock().now()

    def side_callback(self, msg: Detection2DArray):
        self.side_detections = msg
        self.side_time = self.get_clock().now()

    def publish_unified(self):
        now = self.get_clock().now()

        unified = Detection2DArray()
        unified.header.stamp = now.to_msg()
        unified.header.frame_id = "base_link"

        if self._fresh(self.front_time, now):
            for det in self.front_detections.detections:
                unified.detections.append(self._tag_detection(det, "front"))

        if self._fresh(self.rear_time, now):
            for det in self.rear_detections.detections:
                unified.detections.append(self._tag_detection(det, "rear"))

        if self._fresh(self.side_time, now):
            for det in self.side_detections.detections:
                unified.detections.append(self._tag_detection(det, "side"))

        self.unified_pub.publish(unified)

        self.get_logger().info(
            f"Unified: "
            f"{len(self.front_detections.detections) if self._fresh(self.front_time, now) else 0} front, "
            f"{len(self.rear_detections.detections) if self._fresh(self.rear_time, now) else 0} rear, "
            f"{len(self.side_detections.detections) if self._fresh(self.side_time, now) else 0} side | "
            f"Total: {len(unified.detections)}",
            throttle_duration_sec=2.0
        )

    def _fresh(self, last_time, now) -> bool:
        if last_time is None:
            return False
        age = (now - last_time).nanoseconds * 1e-9
        return age <= self.stale_timeout

    def _tag_detection(self, detection: Detection2D, source: str) -> Detection2D:
        tagged = Detection2D()
        tagged.header = detection.header
        tagged.bbox = detection.bbox

        if detection.results:
            original = detection.results[0]
            new_h = ObjectHypothesisWithPose()
            cid = str(original.hypothesis.class_id)

            # If already has prefix like "rear:person#0", keep it
            if ":" in cid:
                new_h.hypothesis.class_id = cid
            else:
                new_h.hypothesis.class_id = f"{source}:{cid}"

            new_h.hypothesis.score = float(original.hypothesis.score)
            tagged.results.append(new_h)

        return tagged


def main(args=None):
    rclpy.init(args=args)
    node = VisionProcessorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
