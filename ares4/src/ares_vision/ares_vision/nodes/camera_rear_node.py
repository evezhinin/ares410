#!/usr/bin/env python3
"""
Rear Camera Node (Livestream-friendly)
Detects: Persons ONLY
Publishes:
  - camera/rear/image_raw
  - camera/rear/camera_info
  - camera/rear/detections
  - camera/rear/debug/compressed (optional debug stream)

"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo, CompressedImage
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
from cv_bridge import CvBridge
from ultralytics import YOLO
import cv2
import numpy as np
from collections import deque
from ares_vision.camera_utils import open_camera


class BoundingBoxSmoother:
    def __init__(self, window_size=3):
        self.history = deque(maxlen=window_size)

    def smooth(self, bbox):
        if bbox is None:
            return None
        self.history.append(bbox)
        if len(self.history) < 2:
            return bbox
        return np.mean(self.history, axis=0)


class ObjectTracker:
    def __init__(self, max_distance=100, max_age=10):
        self.next_id = 0
        self.tracked_objects = {}
        self.max_distance = max_distance
        self.max_age = max_age

    def update(self, detections):
        if not detections:
            self._age_out()
            return []

        new_centers = np.array(
            [self._get_center(bbox) for bbox, _ in detections], dtype=np.float32
        )

        if self.tracked_objects:
            track_ids = list(self.tracked_objects.keys())
            track_centers = np.array(
                [self._get_center(self.tracked_objects[tid]['bbox']) for tid in track_ids],
                dtype=np.float32,
            )

            distances = np.sqrt(
                ((new_centers[:, None] - track_centers[None, :]) ** 2).sum(axis=2)
            )

            results = []
            matched_tracks = set()

            for det_idx, (bbox, conf) in enumerate(detections):
                min_dist_idx = int(np.argmin(distances[det_idx]))
                min_dist = float(distances[det_idx][min_dist_idx])

                if min_dist < self.max_distance and min_dist_idx not in matched_tracks:
                    track_id = track_ids[min_dist_idx]
                    matched_tracks.add(min_dist_idx)

                    track = self.tracked_objects[track_id]
                    smooth_bbox = track['smoother'].smooth(bbox)
                    track['bbox'] = smooth_bbox
                    track['age'] = 0
                    track['conf'] = conf

                    results.append((smooth_bbox, track_id, conf))
                else:
                    new_id = self.next_id
                    self.next_id += 1
                    smoother = BoundingBoxSmoother()
                    smooth_bbox = smoother.smooth(bbox)
                    self.tracked_objects[new_id] = {
                        'bbox': smooth_bbox,
                        'smoother': smoother,
                        'age': 0,
                        'conf': conf,
                    }
                    results.append((smooth_bbox, new_id, conf))

            self._age_out()
            return results

        results = []
        for bbox, conf in detections:
            new_id = self.next_id
            self.next_id += 1
            smoother = BoundingBoxSmoother()
            smooth_bbox = smoother.smooth(bbox)
            self.tracked_objects[new_id] = {
                'bbox': smooth_bbox,
                'smoother': smoother,
                'age': 0,
                'conf': conf,
            }
            results.append((smooth_bbox, new_id, conf))

        return results

    def _get_center(self, bbox):
        return np.array(
            [(bbox[0] + bbox[2]) / 2.0, (bbox[1] + bbox[3]) / 2.0], dtype=np.float32
        )

    def _age_out(self):
        to_remove = [
            tid for tid, track in self.tracked_objects.items()
            if track['age'] >= self.max_age
        ]
        for tid in to_remove:
            del self.tracked_objects[tid]
        for track in self.tracked_objects.values():
            track['age'] += 1


class CameraRearNode(Node):
    def __init__(self):
        super().__init__('camera_rear_node')

        # Camera parameters
        self.declare_parameter('camera_device', '/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920_AB96F95F-video-index0')
        self.declare_parameter('frame_rate', 10)
        self.declare_parameter('width', 1280)
        self.declare_parameter('height', 720)
        self.declare_parameter('flip_horizontal', False)
        self.declare_parameter('flip_vertical', False)

        # Detection parameters
        self.declare_parameter('coco_model_path', 'yolov8n.pt')
        self.declare_parameter('conf_threshold', 0.65)
        self.declare_parameter('enable_detection', True)
        self.declare_parameter('infer_every_n_frames', 1)

        # Min bbox area filter
        self.declare_parameter('min_bbox_area', 2000)

        # Debug compressed stream
        self.declare_parameter('enable_debug_stream', False)
        self.declare_parameter('debug_jpeg_quality', 60)

        camera_device = str(self.get_parameter('camera_device').value)
        fps = float(self.get_parameter('frame_rate').value)
        width = int(self.get_parameter('width').value)
        height = int(self.get_parameter('height').value)

        self.flip_h = bool(self.get_parameter('flip_horizontal').value)
        self.flip_v = bool(self.get_parameter('flip_vertical').value)

        coco_model = str(self.get_parameter('coco_model_path').value)
        self.conf_threshold = float(self.get_parameter('conf_threshold').value)
        self.enable_detection = bool(self.get_parameter('enable_detection').value)
        self.infer_every_n = max(1, int(self.get_parameter('infer_every_n_frames').value))
        self.min_bbox_area = int(self.get_parameter('min_bbox_area').value)
        self.enable_debug = bool(self.get_parameter('enable_debug_stream').value)
        self.debug_quality = int(self.get_parameter('debug_jpeg_quality').value)

        self.bridge = CvBridge()
        self.frame_id = 'camera_rear'
        self.frame_counter = 0

        if self.enable_detection:
            self.get_logger().info('Loading YOLO COCO model for rear camera (PERSON ONLY)...')
            self.coco_model = YOLO(coco_model)
            self.PERSON_CLASS_ID = 0
            self.tracker = ObjectTracker(max_distance=100, max_age=10)
            self.get_logger().info('rear camera detection model loaded')
            # self.get_logger().info('  Door detection: DISABLED')
            self.get_logger().info(f'  infer_every_n_frames: {self.infer_every_n}')
            self.get_logger().info(f'  min_bbox_area filter: {self.min_bbox_area}px²')

        # Publishers
        self.image_pub = self.create_publisher(Image, 'camera/rear/image_raw', 1)
        self.info_pub = self.create_publisher(CameraInfo, 'camera/rear/camera_info', 10)
        self.detection_pub = self.create_publisher(Detection2DArray, 'camera/rear/detections', 10) #added host for debugging

        if self.enable_debug:
            self.debug_pub = self.create_publisher(
                CompressedImage, 'camera/rear/debug/compressed', 10
            )
            self.get_logger().info(
                f'  Debug stream: ENABLED → camera/rear/debug/compressed '
                f'(JPEG q={self.debug_quality})'
            )
        else:
            self.debug_pub = None

        # Open camera (with retry for boot scenarios)
        self.get_logger().info(f'Opening camera {camera_device}...')
        self.cap = open_camera(camera_device, width, height, fps, logger=self.get_logger())

        period = 1.0 / fps if fps > 0 else 0.1
        self.timer = self.create_timer(period, self.timer_callback)

        self.get_logger().info(f'rear camera ready: {camera_device}')
        self.get_logger().info('  Publishing RAW images: camera/rear/image_raw')
        self.get_logger().info('  Publishing detections: camera/rear/detections')

    def timer_callback(self):
        for _ in range(2):
            self.cap.grab()

        ret, frame = self.cap.retrieve()
        if not ret or frame is None:
            self.get_logger().warn('Failed to read frame', throttle_duration_sec=5.0)
            return

        if self.flip_h and self.flip_v:
            frame = cv2.flip(frame, -1)
        elif self.flip_h:
            frame = cv2.flip(frame, 1)
        elif self.flip_v:
            frame = cv2.flip(frame, 0)

        timestamp = self.get_clock().now().to_msg()

        # Publish raw images for livestream
        stream_frame = cv2.resize(frame, (640, 360))
        img_msg = self.bridge.cv2_to_imgmsg(stream_frame, encoding='bgr8')
        img_msg.header.stamp = timestamp
        img_msg.header.frame_id = self.frame_id
        self.image_pub.publish(img_msg)

        info_msg = CameraInfo()
        info_msg.header.stamp = timestamp
        info_msg.header.frame_id = self.frame_id
        info_msg.height = stream_frame.shape[0]
        info_msg.width = stream_frame.shape[1]
        self.info_pub.publish(info_msg)

        if not self.enable_detection:
            return

        self.frame_counter += 1
        if (self.frame_counter % self.infer_every_n) != 0:
            return

        self.run_person_detection(frame, timestamp)

    def run_person_detection(self, frame, timestamp):
        detections_msg = Detection2DArray()
        detections_msg.header.stamp = timestamp
        detections_msg.header.frame_id = self.frame_id

        results = self.coco_model.predict(
            frame,
            conf=self.conf_threshold,
            classes=[self.PERSON_CLASS_ID],
            verbose=False,
        )

        person_detections = []
        if results and len(results) > 0:
            r0 = results[0]
            if r0.boxes is not None:
                for box in r0.boxes:
                    bbox = box.xyxy[0].cpu().numpy()
                    conf = float(box.conf[0])
                    w = float(bbox[2] - bbox[0])
                    h = float(bbox[3] - bbox[1])
                    if w * h < self.min_bbox_area:
                        continue
                    person_detections.append((bbox, conf))

        tracked = self.tracker.update(person_detections)

        debug_frame = frame.copy() if self.enable_debug else None

        for smooth_bbox, track_id, conf in tracked:
            det = self.create_detection(smooth_bbox, conf, track_id, timestamp)
            detections_msg.detections.append(det)

            if debug_frame is not None:
                x1, y1, x2, y2 = smooth_bbox.astype(int)
                cv2.rectangle(debug_frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.putText(
                    debug_frame, f'person#{track_id} {conf:.2f}',
                    (x1, max(y1 - 8, 0)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2,
                )

        self.detection_pub.publish(detections_msg)

        if self.enable_debug and debug_frame is not None and self.debug_pub is not None:
            self._publish_debug(debug_frame, timestamp)

    def _publish_debug(self, frame, timestamp):
        msg = CompressedImage()
        msg.header.stamp = timestamp
        msg.header.frame_id = self.frame_id
        msg.format = 'jpeg'
        _, buf = cv2.imencode(
            '.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, self.debug_quality]
        )
        msg.data = buf.tobytes()
        self.debug_pub.publish(msg)

    def create_detection(self, bbox, conf, track_id, timestamp):
        x1, y1, x2, y2 = bbox.astype(float)
        detection = Detection2D()
        detection.header.stamp = timestamp
        detection.header.frame_id = self.frame_id
        detection.bbox.center.position.x = (x1 + x2) / 2.0
        detection.bbox.center.position.y = (y1 + y2) / 2.0
        detection.bbox.size_x = float(x2 - x1)
        detection.bbox.size_y = float(y2 - y1)

        hypothesis = ObjectHypothesisWithPose()
        hypothesis.hypothesis.class_id = f'rear:person#{track_id}'
        hypothesis.hypothesis.score = float(conf)
        detection.results.append(hypothesis)
        return detection

    def destroy_node(self):
        try:
            if self.cap and self.cap.isOpened():
                self.cap.release()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraRearNode()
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
