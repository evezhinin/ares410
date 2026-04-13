#!/usr/bin/env python3
"""
SCD41 External Sensor Node (TCA9548A I2C multiplexer)
------------------------------------------------------
Reads 2 SCD41 sensors through a TCA9548A multiplexer and publishes:

  /external/ny/co2          Float32
  /external/ny/temperature  Float32
  /external/ny/humidity     Float32

  /external/nj/co2          Float32
  /external/nj/temperature  Float32
  /external/nj/humidity     Float32

TCA9548A wiring:
  VCC → 3.3V
  GND → GND
  SDA → Pi SDA (GPIO 2)
  SCL → Pi SCL (GPIO 3)
  A0/A1/A2 → GND  (multiplexer I2C address = 0x70)

  NY sensor → channel 0
  NJ sensor → channel 1

Verify multiplexer is visible:
  i2cdetect -y 1   →  should show 0x70

Run:
  ros2 run internal scd41_external
"""

import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32


try:
    from adafruit_extended_bus import ExtendedI2C
    import adafruit_scd4x
    ADAFRUIT_AVAILABLE = True
except ImportError:
    ADAFRUIT_AVAILABLE = False

# ── Terminal colours ──────────────────────────────────────────────────────────
_GREEN  = "\033[92m"
_YELLOW = "\033[93m"
_RED    = "\033[91m"
_RESET  = "\033[0m"

def _co2_colour(ppm: float) -> str:
    if ppm < 1000:  return _GREEN
    if ppm < 1500:  return _YELLOW
    return _RED


# ── Sensor config ─────────────────────────────────────────────────────────────
SENSORS = [
    {'name': 'NY', 'slug': 'ny', 'channel': 0},
    {'name': 'NJ', 'slug': 'nj', 'channel': 1},
]


# ── TCA9548A multiplexer helper ───────────────────────────────────────────────

class TCA9548A:
    def __init__(self, i2c, address: int = 0x70):
        self._i2c             = i2c
        self._address         = address
        self._current_channel = None

    def select_channel(self, channel: int):
        if channel < 0 or channel > 7:
            raise ValueError(f"Invalid channel {s["channel"]} — must be 0–7")
        if channel == self._current_channel:
            return
        self._i2c.writeto(self._address, bytes([1 << channel]))
        self._current_channel = channel

    def disable_all(self):
        self._i2c.writeto(self._address, bytes([0x00]))
        self._current_channel = None


# ── ROS 2 Node ────────────────────────────────────────────────────────────────

class SCD41ExternalNode(Node):

    def __init__(self):
        super().__init__('scd41')

        # ── Parameters ───────────────────────────────────────────────────────
        self.declare_parameter('i2c_bus',           4)
        self.declare_parameter('mux_address',       0x70)
        self.declare_parameter('poll_interval_sec', 5.0)

        bus_num            = self.get_parameter('i2c_bus').value
        self.mux_address   = self.get_parameter('mux_address').value
        self.poll_interval = self.get_parameter('poll_interval_sec').value

        self.get_logger().info(
            f"SCD41 external sensor node starting:\n"
            f"  Sensors       : NY (ch 0), NJ (ch 1)\n"
            f"  Mux address   : 0x{self.mux_address:02X}\n"
            f"  Poll interval : {self.poll_interval}s"
        )

        # ── Publishers ────────────────────────────────────────────────────────
        self.pubs = []
        for s in SENSORS:
            self.pubs.append({
                'co2':  self.create_publisher(Float32, f'/external/{s["slug"]}/co2',         10),
                'temp': self.create_publisher(Float32, f'/external/{s["slug"]}/temperature', 10),
                'hum':  self.create_publisher(Float32, f'/external/{s["slug"]}/humidity',    10),
            })

        # ── Sensor state ──────────────────────────────────────────────────────
        self.readings = [None] * len(SENSORS)
        self.mux      = None
        self.sensors  = [None] * len(SENSORS)
        self.i2c      = None

        if not ADAFRUIT_AVAILABLE:
            self.get_logger().error(
                "Adafruit libraries not found — cannot read sensors.\n"
                "  Fix: pip install adafruit-circuitpython-scd4x "
                "adafruit-extended-bus adafruit-blinka"
            )
            raise RuntimeError("Missing Adafruit libraries.")

        self._init_hardware(bus_num)
        self.create_timer(self.poll_interval, self._tick)

    # ── Hardware initialisation ───────────────────────────────────────────────

    def _init_hardware(self, bus_num: int):
        try:
            self.i2c = ExtendedI2C(bus_num)
            self.mux = TCA9548A(self.i2c, address=self.mux_address)
            self.get_logger().info(
                f"TCA9548A multiplexer found at 0x{self.mux_address:02X} on /dev/i2c-{bus_num}"
            )
        except Exception as exc:
            self.get_logger().error(f"Could not connect to TCA9548A: {exc}")
            raise

        active = 0
        self.sensors = [None] * len(SENSORS)
        for i, s in enumerate(SENSORS):
            try:
                self.mux.select_channel(s['channel'])
                time.sleep(0.3)
                sensor = adafruit_scd4x.SCD4X(self.i2c)
                sensor.stop_periodic_measurement()
                time.sleep(0.5)
                sensor.start_periodic_measurement()

                self.sensors[i] = sensor

                active += 1
                self.get_logger().info(f"  {s['name']} ready on mux channel {s['channel']}")
            except Exception as exc:
                self.get_logger().error(f"  {s['name']} (ch {s['channel']}) failed to init: {exc}")
                self.sensors[i] = None

        self.mux.disable_all()
        # Remove self.sensors entirely — no longer needed
        self.get_logger().info(
            f"{active}/{len(SENSORS)} sensors initialised. First readings arrive in ~10s."
        )
        if active == 0:
            raise RuntimeError("No sensors initialised — check wiring and i2cdetect.")

    # ── Poll tick ─────────────────────────────────────────────────────────────

    def _tick(self):
        self._read_hardware()
        self._publish_all()

    # ── Hardware read ─────────────────────────────────────────────────────────

    def _read_hardware(self):

        for i, s in enumerate(SENSORS):
            sensor = self.sensors[i]

            if sensor is None:
                continue

            try:
                self.mux.select_channel(s['channel'])
                time.sleep(0.1)

                if not sensor.data_ready:
                    self.get_logger().debug(
                        f"{s["name"]} (ch {s["channel"]}): data not ready yet."
                    )
                    continue

                self.readings[i] = (
                    float(sensor.CO2),
                    float(sensor.temperature),
                    float(sensor.relative_humidity),
                )

            except Exception as exc:
                self.get_logger().error(f"{s['name']} read error: {exc}")
                self.readings[i] = None

        self.mux.disable_all()

    # ── Publish ───────────────────────────────────────────────────────────────

    def _publish_all(self):
        for i, s in enumerate(SENSORS):
            if self.readings[i] is None:
                self.get_logger().warn(f"{s['name']}: no reading available.")
                continue

            co2, temp, hum = self.readings[i]
            self.pubs[i]["co2"].publish( Float32(data=co2))
            self.pubs[i]['temp'].publish(Float32(data=temp))
            self.pubs[i]["hum"].publish( Float32(data=hum))


            colour = _co2_colour(co2)
            self.get_logger().info(
                f"{s['name']}: "
                f"CO2={colour}{co2:.0f} ppm{_RESET}  "
                f"Temp={temp:.2f} °C  "
                f"Hum={hum:.2f} %"
            )
    # ── Cleanup ───────────────────────────────────────────────────────────────

    def destroy_node(self):
        if self.mux is not None:
            for i, s in enumerate(SENSORS):
                if self.sensors[i] is None:
                    continue
                try:
                    self.mux.select_channel(s['channel'])
                    self.sensors[i].stop_periodic_measurement()
                    self.get_logger().info(f"{s['name']} stopped cleanly.")
                except Exception:
                    pass
            try:
                self.mux.disable_all()
            except Exception:
                pass
        super().destroy_node()


# ── Entry point ───────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = SCD41ExternalNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
