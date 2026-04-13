#!/usr/bin/env python3
"""
ARES Web — Unified Sensor Uploader Node
-----------------------------------------
Subscribes to all environmental sensor ROS topics on Ares 2 and pushes
batch readings to the ARES Web dashboard API every 30 seconds.

Sensors covered:
  - 2x SCD41 (CO2, temperature, humidity) — NY and NJ sides
  - 2x MiCS-6814 (CO, NH3, NO2) — NY and NJ sides

ROS topics subscribed (all std_msgs/Float32):
  /external/ny/co2, /external/ny/temperature, /external/ny/humidity
  /external/nj/co2, /external/nj/temperature, /external/nj/humidity
  /internal/gas_sensor_1/co, /internal/gas_sensor_1/nh3, /internal/gas_sensor_1/no2
  /internal/gas_sensor_2/co, /internal/gas_sensor_2/nh3, /internal/gas_sensor_2/no2

Environment variables:
  ARES_WEB_URL   — Dashboard URL (e.g. https://ares-web-bay.vercel.app)
  ROBOT_API_KEY  — API key for sensor ingestion

Run:
  export ARES_WEB_URL="https://ares-web-bay.vercel.app"
  export ROBOT_API_KEY="your-key-here"
  ros2 run external sensor_uploader

Or standalone:
  python3 sensor_uploader.py
"""

import os
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32

try:
    import requests
    REQUESTS_AVAILABLE = True
except ImportError:
    REQUESTS_AVAILABLE = False

# ── Configuration ─────────────────────────────────────────────────────────────

ARES_WEB_URL = os.environ.get("ARES_WEB_URL", "")
ROBOT_API_KEY = os.environ.get("ROBOT_API_KEY", "")

HEADERS = {
    "Content-Type": "application/json",
    "Authorization": f"Bearer {ROBOT_API_KEY}",
}

# Map ROS topics to (sensorType, sensorId, unit) for the web API.
# sensorType must be one of: temperature, humidity, co2, co, nh3, no2
# sensorId must be: "ny" or "nj"
TOPIC_MAP = {
    # SCD41 Sensor 1 (NY side) — via scd41.py through TCA9548A mux on bus 4
    "/external/ny/temperature": ("temperature", "ny", "°C"),
    "/external/ny/humidity":    ("humidity",    "ny", "%"),
    "/external/ny/co2":         ("co2",         "ny", "ppm"),

    # SCD41 Sensor 2 (NJ side) — via scd41.py through TCA9548A mux on bus 4
    "/external/nj/temperature": ("temperature", "nj", "°C"),
    "/external/nj/humidity":    ("humidity",    "nj", "%"),
    "/external/nj/co2":         ("co2",         "nj", "ppm"),

    # MiCS-6814 Gas Sensor 1 (NY side) — via gas_sensor.py through ADS7830 ADC
    "/internal/gas_sensor_1/co":  ("co",  "ny", "ppm"),
    "/internal/gas_sensor_1/nh3": ("nh3", "ny", "ppm"),
    "/internal/gas_sensor_1/no2": ("no2", "ny", "ppm"),

    # MiCS-6814 Gas Sensor 2 (NJ side) — via gas_sensor.py through ADS7830 ADC
    "/internal/gas_sensor_2/co":  ("co",  "nj", "ppm"),
    "/internal/gas_sensor_2/nh3": ("nh3", "nj", "ppm"),
    "/internal/gas_sensor_2/no2": ("no2", "nj", "ppm"),
}

# Upload interval in seconds
UPLOAD_INTERVAL = 30.0


# ── ROS 2 Node ────────────────────────────────────────────────────────────────

class SensorUploader(Node):
    def __init__(self):
        super().__init__("sensor_uploader")

        # Validate config
        if not ARES_WEB_URL:
            self.get_logger().error("ARES_WEB_URL environment variable not set")
            raise RuntimeError("ARES_WEB_URL not set")
        if not ROBOT_API_KEY:
            self.get_logger().error("ROBOT_API_KEY environment variable not set")
            raise RuntimeError("ROBOT_API_KEY not set")
        if not REQUESTS_AVAILABLE:
            self.get_logger().error("requests library not installed: pip install requests")
            raise RuntimeError("Missing requests library")

        # Store latest values from each topic
        self.latest: dict[str, float] = {}
        self.lock = threading.Lock()

        # Subscribe to all sensor topics
        for topic in TOPIC_MAP:
            self.create_subscription(
                Float32, topic, self._make_callback(topic), 10
            )

        # Upload timer
        self.create_timer(UPLOAD_INTERVAL, self._upload)

        self.get_logger().info(
            f"Sensor uploader started\n"
            f"  URL:      {ARES_WEB_URL}\n"
            f"  Interval: {UPLOAD_INTERVAL}s\n"
            f"  Topics:   {len(TOPIC_MAP)}"
        )

    def _make_callback(self, topic: str):
        def callback(msg: Float32):
            with self.lock:
                self.latest[topic] = msg.data
        return callback

    def _upload(self):
        with self.lock:
            if not self.latest:
                self.get_logger().debug("No readings to upload yet")
                return
            snapshot = dict(self.latest)

        readings = []
        for topic, value in snapshot.items():
            sensor_type, sensor_id, unit = TOPIC_MAP[topic]
            readings.append({
                "sensorType": sensor_type,
                "sensorId": sensor_id,
                "value": round(value, 3),
                "unit": unit,
            })

        if not readings:
            return

        # Upload in background thread to avoid blocking the ROS executor
        threading.Thread(
            target=self._send_batch,
            args=(readings,),
            daemon=True,
        ).start()

    def _send_batch(self, readings: list[dict]):
        try:
            resp = requests.post(
                f"{ARES_WEB_URL}/api/trpc/sensors.addReadings",
                json={"json": {"readings": readings}},
                headers=HEADERS,
                timeout=15,
            )
            resp.raise_for_status()
            data = resp.json()
            inserted = data.get("result", {}).get("data", {}).get("json", {}).get("inserted", "?")
            self.get_logger().info(f"Uploaded {inserted} readings")
        except requests.RequestException as exc:
            self.get_logger().warning(f"Upload failed: {exc}")


# ── Entry point ───────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = SensorUploader()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
