#!/usr/bin/env python3
"""
Dual KY-038 Sound Sensor Node
------------------------------
Subscribes to raw ADC readings from the ADC manager node and converts
them to estimated dB levels with honking detection.

Subscribed topics (from adc_manager_node):
  /adc/ch6  Int32  — KY-038 front
  /adc/ch7  Int32  — KY-038 back

Published topics:
  /sound/front/db_level          Float32  — estimated dB
  /sound/front/honking_detected  Bool     — true if honking detected
  /sound/back/db_level           Float32  — estimated dB
  /sound/back/honking_detected   Bool     — true if honking detected

Honking logic: 5+ spikes above baseline within a 5 second rolling window.
On startup, the node calibrates a baseline from the first CALIBRATION_SAMPLES
readings on each channel before starting detection.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Bool, Int32
import math
import time
from collections import deque

# ── Tuning ────────────────────────────────────────────────────────────────────
CALIBRATION_SAMPLES = 50        # number of samples to build baseline
SPIKE_MULTIPLIER    = 1.5       # spike = raw > baseline * this
HONK_SPIKE_COUNT    = 5         # spikes needed to trigger honking
HONK_WINDOW_SECS    = 5.0       # rolling window duration (seconds)
PUBLISH_HZ          = 10.0      # publish rate


def raw_to_db(raw: int) -> float:
    """Map 0–255 raw ADC value to estimated dB (30–120 scale)."""
    if raw <= 0:
        return 30.0
    return 30.0 + 90.0 * math.log10(raw + 1) / math.log10(256)


class SensorChannel:
    """Tracks state for one KY-038 channel."""

    def __init__(self, location: str):
        self.location    = location
        self.baseline    = 0.0
        self.calibrated  = False
        self._cal_samples: list = []
        self.spike_times: deque = deque()

    def add_calibration_sample(self, raw: int):
        """Collect samples until baseline is established."""
        self._cal_samples.append(raw)
        if len(self._cal_samples) >= CALIBRATION_SAMPLES:
            self.baseline   = max(1.0, sum(self._cal_samples) / len(self._cal_samples))
            self.calibrated = True

    def is_spike(self, raw: int) -> bool:
        return self.calibrated and raw > self.baseline * SPIKE_MULTIPLIER

    def record_spike(self):
        now = time.time()
        self.spike_times.append(now)
        # drop spikes outside rolling window
        while self.spike_times and self.spike_times[0] < now - HONK_WINDOW_SECS:
            self.spike_times.popleft()

    def is_honking(self) -> bool:
        return len(self.spike_times) >= HONK_SPIKE_COUNT


class DualSoundSensorNode(Node):
    def __init__(self):
        super().__init__('dual_sound_sensor')

        self.front = SensorChannel('front')
        self.back  = SensorChannel('back')

        # ── Subscribers ───────────────────────────────────────────────────────
        self.create_subscription(Int32, '/adc/ch6', self._cb_front, 10)
        self.create_subscription(Int32, '/adc/ch7', self._cb_back,  10)

        # ── Publishers ────────────────────────────────────────────────────────
        self.pub_front_db   = self.create_publisher(Float32, '/sound/front/db_level',         10)
        self.pub_front_honk = self.create_publisher(Bool,    '/sound/front/honking_detected',  10)
        self.pub_back_db    = self.create_publisher(Float32, '/sound/back/db_level',           10)
        self.pub_back_honk  = self.create_publisher(Bool,    '/sound/back/honking_detected',   10)

        self.get_logger().info(
            f'Sound sensor node started — calibrating over {CALIBRATION_SAMPLES} samples, '
            f'keep tunnel quiet...'
        )

    # ── Callbacks ─────────────────────────────────────────────────────────────
    def _cb_front(self, msg: Int32):
        self._process(self.front, msg.data,
                      self.pub_front_db, self.pub_front_honk)

    def _cb_back(self, msg: Int32):
        self._process(self.back, msg.data,
                      self.pub_back_db, self.pub_back_honk)

    def _process(self, sensor: SensorChannel, raw: int, pub_db, pub_honk):
        # Still calibrating — collect samples silently
        if not sensor.calibrated:
            sensor.add_calibration_sample(raw)
            if sensor.calibrated:
                self.get_logger().info(
                    f'[{sensor.location}] baseline calibrated: {sensor.baseline:.1f}'
                )
            return

        # Spike detection
        if sensor.is_spike(raw):
            sensor.record_spike()

        db      = raw_to_db(raw)
        honking = sensor.is_honking()

        pub_db.publish(Float32(data=float(db)))
        pub_honk.publish(Bool(data=honking))

        self.get_logger().info(
            f'[{sensor.location}] raw={raw:3d}  db={db:5.1f}  '
            f'spikes={len(sensor.spike_times)}  honking={honking}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = DualSoundSensorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
