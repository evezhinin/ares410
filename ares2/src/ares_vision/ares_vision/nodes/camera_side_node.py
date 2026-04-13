#!/usr/bin/env python3
"""
Side Camera Node — Patrol's the roadway
Detects: Cars, buses, and persons
Publishes:
  - camera/side/image_raw
  - camera/side/camera_info
  - camera/side/detections
  - camera/side/debug/compressed (optional debug stream)

Confirmed physical geometry (locked):
  Camera  : 170° fisheye, USB, CMOS 1/2.9", f/2.8 autofocus
  Height  : 84" above road level
            = 42" catwalk platform + 42" railing 
  Tilt    : 20° below horizontal (physically fixed mount)
  Gap     : 1.25" between robot body and railing inner face
  Detection Spot: 5-20ft from railing — side-profile perspective,
              YOLO confidence 0.74-0.91 across that range

Detection zone:
  Full 1280x720 frame
  YOLO runs on the complete frame to capture all objects
  across the full 170° fisheye field of view.

Detection:
  Classes : person (COCO 0), car (COCO 2), bus (COCO 5)
  Conf    : 0.65 for persons, 0.70 for vehicles — tuned per class
  Area    : 2000px^2 minimum for persons, 2500px^2 for vehicles
  No LIDAR gating — camera faces perpendicular to robot travel axis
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



# COCO class definitions for tunnel detection

PERSON_CLASS_ID   = 0
VEHICLE_CLASS_IDS = [2, 5]             # car, bus
ALL_CLASS_IDS     = [0, 2, 5]          # person, car, bus

CLASS_LABEL = {
    0: 'person',
    2: 'car',
    5: 'bus',
}

# BGR colors for debug overlay rectangles
CLASS_COLOR = {
    0: (0,   255,   0),   # person -> green
    2: (0,   0,   255),   # car -> red
    5: (0,   165, 255),   # bus -> orange
}


class BoundingBoxSmoother:
    """Smooth a single object's bounding box over time."""
    def __init__(self, window_size=5):
        self.history = deque(maxlen=window_size)

    def smooth(self, bbox):
        if bbox is None:
            return None
        self.history.append(bbox)
        if len(self.history) < 2:
            return bbox
        return np.mean(self.history, axis=0)


class ObjectTracker:
    """
    Per-object tracker with one-to-one frame-level matching.

    Uses the same greedy nearest-centroid association as camera_front_node
    and camera_rear_node — consistent across the codebase.

    Key properties:
      - One match per detection per frame (matched_tracks set prevents
        two detections claiming the same existing track)
      - _age_tracks() called once per frame after all detections are
        processed — not once per detection (fixes VehicleSmoother bug)
      - Each track has its own BoundingBoxSmoother so histories cannot
        cross-contaminate between vehicles
    """

    def __init__(self, max_distance=100, max_age=10, window_size=5):
        self.next_id        = 0
        self.tracked_objects = {}
        self.max_distance   = max_distance
        self.max_age        = max_age
        self.window_size    = window_size

    def update(self, detections):
        """
        Parameters
        ----------
        detections : list of (bbox np.ndarray [x1,y1,x2,y2], conf float)

        Returns
        -------
        list of (smoothed_bbox np.ndarray, track_id int, conf float)
        """
        if not detections:
            self._age_tracks()
            return []

        new_centers = np.array(
            [self._centroid(bbox) for bbox, _ in detections], dtype=np.float32
        )

        results = []

        if self.tracked_objects:
            track_ids    = list(self.tracked_objects.keys())
            track_centers = np.array(
                [self._centroid(self.tracked_objects[tid]['bbox']) for tid in track_ids],
                dtype=np.float32,
            )
            distances = np.sqrt(
                ((new_centers[:, None] - track_centers[None, :]) ** 2).sum(axis=2)
            )

            matched_tracks = set()
            for det_idx, (bbox, conf) in enumerate(detections):
                min_dist_idx = int(np.argmin(distances[det_idx]))
                min_dist     = float(distances[det_idx][min_dist_idx])

                if min_dist < self.max_distance and min_dist_idx not in matched_tracks:
                    # Associate with existing track
                    tid          = track_ids[min_dist_idx]
                    matched_tracks.add(min_dist_idx)
                    track        = self.tracked_objects[tid]
                    smooth_bbox  = track['smoother'].smooth(bbox)
                    track['bbox'] = smooth_bbox
                    track['age']  = 0
                    track['conf'] = conf
                    results.append((smooth_bbox, tid, conf))
                else:
                    # New track
                    results.append(self._new_track(bbox, conf))
        else:
            for bbox, conf in detections:
                results.append(self._new_track(bbox, conf))

        # Age out once per frame — after all detections processed
        self._age_tracks()
        return results

    def _new_track(self, bbox, conf):
        tid      = self.next_id
        self.next_id += 1
        smoother = BoundingBoxSmoother(window_size=self.window_size)
        smooth_bbox = smoother.smooth(bbox)
        self.tracked_objects[tid] = {
            'bbox':    smooth_bbox,
            'smoother': smoother,
            'age':     0,
            'conf':    conf,
        }
        return (smooth_bbox, tid, conf)

    def _centroid(self, bbox):
        return np.array(
            [(bbox[0] + bbox[2]) / 2.0, (bbox[1] + bbox[3]) / 2.0],
            dtype=np.float32,
        )

    def _age_tracks(self):
        stale = [tid for tid, t in self.tracked_objects.items()
                 if t['age'] >= self.max_age]
        for tid in stale:
            del self.tracked_objects[tid]
        for t in self.tracked_objects.values():
            t['age'] += 1


class CameraSideNode(Node):
    def __init__(self):
        super().__init__('camera_side_node')

        # Camera parameters
        self.declare_parameter('camera_device', '/dev/v4l/by-id/usb-H264_USB_Camera_H264_USB_Camera_2020032801-video-index0')
        self.declare_parameter('frame_rate', 10)
        self.declare_parameter('width', 1280)
        self.declare_parameter('height', 720)
        self.declare_parameter('flip_horizontal', False)
        self.declare_parameter('flip_vertical', False)

        # Detection parameters
        self.declare_parameter('coco_model_path', 'yolov8n.pt')
        # Vehicle threshold (car, bus)
        self.declare_parameter('conf_threshold_vehicle', 0.70)
        # Person threshold — matches front/rear camera default
        self.declare_parameter('conf_threshold_person', 0.65)

        self.declare_parameter('enable_detection', True)
        self.declare_parameter('infer_every_n_frames', 1)

        # Min bbox area filter (pixels^2)
        # 2500 confirmed by geometry: at 20° tilt vehicles at 5-20ft appear
        # in side-profile perspective. At 5ft (tightest case) the visible bbox
        # is slightly smaller due to 27° depression foreshortening but still
        # well above 2500px^2. Rejects tiny false positives from tunnel fixtures.
        self.declare_parameter('min_bbox_area_vehicle', 2500)
        # 2000px^2 matches front/rear: rejects reflections and distant noise
        self.declare_parameter('min_bbox_area_person', 2000)

        # Debug compressed stream
        self.declare_parameter('enable_debug_stream', False)
        self.declare_parameter('debug_jpeg_quality', 60)

        # Read all parameters
        camera_device = str(self.get_parameter('camera_device').value)
        fps        = float(self.get_parameter('frame_rate').value)
        width      = int(self.get_parameter('width').value)
        height     = int(self.get_parameter('height').value)
        coco_model = str(self.get_parameter('coco_model_path').value)

        self.flip_h = bool(self.get_parameter('flip_horizontal').value)
        self.flip_v = bool(self.get_parameter('flip_vertical').value)

        self.conf_vehicle = float(self.get_parameter('conf_threshold_vehicle').value)
        self.conf_person  = float(self.get_parameter('conf_threshold_person').value)

        self.enable_detection = bool(self.get_parameter('enable_detection').value)
        self.infer_every_n    = max(1, int(self.get_parameter('infer_every_n_frames').value))

        self.min_area_vehicle = int(self.get_parameter('min_bbox_area_vehicle').value)
        self.min_area_person  = int(self.get_parameter('min_bbox_area_person').value)

        self.enable_debug  = bool(self.get_parameter('enable_debug_stream').value)
        self.debug_quality = int(self.get_parameter('debug_jpeg_quality').value)

        self.bridge        = CvBridge()
        self.frame_id      = 'camera_side'
        self.frame_counter = 0

        # YOLO model
        if self.enable_detection:
            self.get_logger().info('Loading YOLO COCO model for side camera...')
            self.coco_model = YOLO(coco_model)

            # Detect person (0), car (2), bus (5) in a single inference pass.
            # Using min of both thresholds as the YOLO gate; per-class filtering
            # applied afterward so each class keeps its own threshold.
            self.all_classes   = ALL_CLASS_IDS
            self.infer_conf    = min(self.conf_vehicle, self.conf_person)

            # Separate trackers: persons are faster-moving than vehicles and
            # use a shorter smoothing window to stay responsive.
            self.vehicle_tracker = ObjectTracker(
                max_distance=100,   # px — max centroid shift to match existing track
                max_age=10,         # frames before an idle track is pruned
                window_size=5,      # bbox smoothing window (vehicles move slowly)
            )
            self.person_tracker = ObjectTracker(
                max_distance=100,
                max_age=10,
                window_size=3,      # shorter window — persons move faster
            )

            self.get_logger().info('Side camera detection model loaded')
            self.get_logger().info('  Classes         : person(0), car(2), bus(5)')
            self.get_logger().info(f'  Conf threshold  : vehicle={self.conf_vehicle}, person={self.conf_person}')
            self.get_logger().info(f'  Min bbox area   : vehicle={self.min_area_vehicle}px^2, person={self.min_area_person}px^2')
            self.get_logger().info(f'  infer_every_n   : {self.infer_every_n}')
            self.get_logger().info('  LIDAR gating    : DISABLED (perpendicular to travel axis)')

        # Publishers
        self.image_pub     = self.create_publisher(Image,            'camera/side/image_raw',   1)
        self.info_pub      = self.create_publisher(CameraInfo,       'camera/side/camera_info', 10)
        self.detection_pub = self.create_publisher(Detection2DArray, 'camera/side/detections',  10)

        if self.enable_debug:
            self.debug_pub = self.create_publisher(
                CompressedImage, 'camera/side/debug/compressed', 10
            )
            self.get_logger().info(
                f'  Debug stream: ENABLED -> camera/side/debug/compressed '
                f'(JPEG q={self.debug_quality})'
            )
        else:
            self.debug_pub = None

        # Open camera (with retry for boot scenarios)
        self.get_logger().info(f'Opening camera {camera_device}...')
        self.cap = open_camera(camera_device, width, height, fps, logger=self.get_logger())

        period = 1.0 / fps if fps > 0 else 0.1
        self.timer = self.create_timer(period, self.timer_callback)

        self.get_logger().info(f'Side camera ready: {camera_device}')
        self.get_logger().info('  Publishing RAW    : camera/side/image_raw')
        self.get_logger().info('  Publishing detects: camera/side/detections')
        self.get_logger().info('  Detecting         : person, car, bus')


    # Timer callback

    def timer_callback(self):
        # Flush stale buffered frames to minimize latency — read two frames and discard the first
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

        # Publish RAW image (downsampled for bandwidth)
        stream_frame = cv2.resize(frame, (640, 360))
        img_msg = self.bridge.cv2_to_imgmsg(stream_frame, encoding='bgr8')
        img_msg.header.stamp    = timestamp
        img_msg.header.frame_id = self.frame_id
        self.image_pub.publish(img_msg)

        # Camera info — must match the published image dimensions (640x360)
        info_msg = CameraInfo()
        info_msg.header.stamp    = timestamp
        info_msg.header.frame_id = self.frame_id
        info_msg.height = stream_frame.shape[0]   
        info_msg.width  = stream_frame.shape[1]   
        self.info_pub.publish(info_msg)

        if not self.enable_detection:
            return

        self.frame_counter += 1
        if (self.frame_counter % self.infer_every_n) != 0:
            return

        self.run_detection(frame, timestamp)


    # Detection

    def run_detection(self, frame, timestamp):
        """
        Multi-class detection (person, car, bus) on the full frame.
        YOLO runs on the complete 1280x720 frame to use
        the full 170° fisheye field of view.

        Pipeline:
          1. Run YOLO on full frame with all classes
          2. Split by class; filter each class by its own conf + area threshold
          3. Track persons and vehicles through separate trackers
          4. Build and publish Detection2DArray (persons: side:person#id,
             vehicles: side:car / side:bus)
          5. (Optional) draw debug overlay
        """
        detections_msg = Detection2DArray()
        detections_msg.header.stamp    = timestamp
        detections_msg.header.frame_id = self.frame_id

        # Step 1 — Single YOLO inference covering all three classes.
        # Use the lower of the two thresholds as the YOLO gate so neither
        # class is pre-filtered; per-class thresholds applied in Step 2.
        results = self.coco_model.predict(
            frame,
            conf=self.infer_conf,
            classes=self.all_classes,
            verbose=False,
        )

        debug_frame = frame.copy() if self.enable_debug else None

        # Step 2 — Split raw detections by class, apply per-class filters
        raw_persons  = []   # [(bbox, conf), ...]
        raw_vehicles = []   # [(bbox, conf), ...]
        cls_map_v    = {}   # index in raw_vehicles → cls_id

        if results and len(results) > 0:
            r0 = results[0]
            if r0.boxes is not None:
                for box in r0.boxes:
                    cls_id = int(box.cls[0])
                    conf   = float(box.conf[0])
                    bbox   = box.xyxy[0].cpu().numpy()
                    w      = float(bbox[2] - bbox[0])
                    h      = float(bbox[3] - bbox[1])

                    if cls_id == PERSON_CLASS_ID:
                        if conf >= self.conf_person and w * h >= self.min_area_person:
                            raw_persons.append((bbox, conf))
                    elif cls_id in VEHICLE_CLASS_IDS:
                        if conf >= self.conf_vehicle and w * h >= self.min_area_vehicle:
                            cls_map_v[len(raw_vehicles)] = cls_id
                            raw_vehicles.append((bbox, conf))

        # Step 3 — Track persons and vehicles through their separate trackers
        tracked_persons  = self.person_tracker.update(raw_persons)
        tracked_vehicles = self.vehicle_tracker.update(raw_vehicles)

        # Step 4a — Person detections → side:person#<id>
        for smooth_bbox, track_id, conf in tracked_persons:
            det = self.make_detection(
                smooth_bbox, conf, f'person#{track_id}', timestamp
            )
            detections_msg.detections.append(det)

            if debug_frame is not None:
                x1, y1, x2, y2 = smooth_bbox.astype(int)
                color = CLASS_COLOR[PERSON_CLASS_ID]
                cv2.rectangle(debug_frame, (x1, y1), (x2, y2), color, 2)
                cv2.putText(
                    debug_frame,
                    f'person#{track_id} {conf:.2f}',
                    (x1, max(y1 - 8, 0)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2,
                )

        # Step 4b — Vehicle detections → side:car / side:bus
        for idx, (smooth_bbox, track_id, conf) in enumerate(tracked_vehicles):
            cls_id = cls_map_v.get(idx, 2)
            label  = CLASS_LABEL.get(cls_id, 'car')
            color  = CLASS_COLOR.get(cls_id, (0, 0, 255))

            det = self.make_detection(smooth_bbox, conf, label, timestamp)
            detections_msg.detections.append(det)

            if debug_frame is not None:
                x1, y1, x2, y2 = smooth_bbox.astype(int)
                cv2.rectangle(debug_frame, (x1, y1), (x2, y2), color, 2)
                cv2.putText(
                    debug_frame,
                    f'{label} {conf:.2f}',
                    (x1, max(y1 - 8, 0)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2,
                )

        # Publish always — empty msg clears downstream state
        self.detection_pub.publish(detections_msg)

        if debug_frame is not None and self.debug_pub is not None:
            self._publish_debug(debug_frame, timestamp)


    # Detection message builder

    def make_detection(self, bbox, conf, label, timestamp):
        """
        Builds a Detection2D from an already-smoothed full-frame bbox.
        Smoothing is handled upstream by ObjectTracker.update().
        bbox must already be in full-frame coordinates.
        """
        x1, y1, x2, y2 = bbox.astype(float)

        detection = Detection2D()
        detection.header.stamp    = timestamp
        detection.header.frame_id = self.frame_id

        detection.bbox.center.position.x = (x1 + x2) / 2.0
        detection.bbox.center.position.y = (y1 + y2) / 2.0
        detection.bbox.size_x = float(x2 - x1)
        detection.bbox.size_y = float(y2 - y1)

        hypothesis = ObjectHypothesisWithPose()
        hypothesis.hypothesis.class_id = f'side:{label}'   # e.g. 'side:person#0', 'side:car', 'side:bus'
        hypothesis.hypothesis.score    = float(conf)
        detection.results.append(hypothesis)

        return detection

    # Debug stream publisher

    def _publish_debug(self, frame, timestamp):
        msg = CompressedImage()
        msg.header.stamp    = timestamp
        msg.header.frame_id = self.frame_id
        msg.format = 'jpeg'
        _, buf = cv2.imencode(
            '.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, self.debug_quality]
        )
        msg.data = buf.tobytes()
        self.debug_pub.publish(msg)

    # Cleanup

    def destroy_node(self):
        try:
            if self.cap and self.cap.isOpened():
                self.cap.release()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraSideNode()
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
