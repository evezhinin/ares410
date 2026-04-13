import os
#!/usr/bin/env python3
"""
ADS7830 Dual MiCS-6814 Gas Sensor ROS 2 Node
----------------------------------------------
Reads 2x MiCS-6814 sensors (CO, NH3, NO2) through a single ADS7830
8-channel I2C ADC. Converts raw ADC readings to PPM using the MiCS-6814
datasheet resistance curve, and publishes alerts when dangerous levels
are detected (fire detection / tunnel safety).

MiCS-6814 has 3 analog outputs:
  RED  → CO   (carbon monoxide)
  NOX  → NO2  (nitrogen dioxide)
  NH3  → NH3  (ammonia)

ADS7830 wiring:
  VCC  → 3.3V
  GND  → GND
  SDA  → Pi SDA (GPIO 2)
  SCL  → Pi SCL (GPIO 3)
  ADDR → GND = 0x48

Voltage divider required on each analog channel (5V sensor → 3.3V ADC):
  Sensor pin → 10kΩ → ADC channel pin → 15kΩ → GND
  vref = 3.0V to match divided voltage

Default channel mapping:
  CH0 → Sensor 1 CO
  CH1 → Sensor 1 NH3
  CH2 → Sensor 1 NO2
  CH3 → Sensor 2 CO
  CH4 → Sensor 2 NH3
  CH5 → Sensor 2 NO2

Published topics:
  INDIVIDUAL (per sensor):
    /internal/gas_sensor_N/co          Float32  — PPM
    /internal/gas_sensor_N/nh3         Float32  — PPM
    /internal/gas_sensor_N/no2         Float32  — PPM
    /internal/gas_sensor_N/co_voltage  Float32  — raw voltage (V)
    /internal/gas_sensor_N/nh3_voltage Float32  — raw voltage (V)
    /internal/gas_sensor_N/no2_voltage Float32  — raw voltage (V)

  ALERTS:
    /internal/gas/alert   String  — warning message when thresholds exceeded

Danger thresholds (tunnel / fire detection):
  CO  : WARNING >50 ppm  | DANGER >200 ppm
  NO2 : WARNING >1 ppm   | DANGER >5 ppm
  NH3 : WARNING >25 ppm  | DANGER >100 ppm

Install dependencies:
  pip install smbus2

Verify ADC is visible:
  i2cdetect -y 1   →  should show 0x48

Run:
  ros2 run internal ads7830_gas_node
  ros2 run internal ads7830_gas_node --ros-args \\
    -p adc_address:=0x48 \\
    -p i2c_bus:=1 \\
    -p vref:=3.0 \\
    -p poll_interval_sec:=1.0
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String

try:
    import smbus2
    SMBUS_AVAILABLE = True
except ImportError:
    SMBUS_AVAILABLE = False

import time
import math
import requests
import threading

ARES_WEB_URL = os.environ.get("ARES_WEB_URL", "")
API_KEY = os.environ.get("ROBOT_API_KEY", "")
HEADERS = {
    "Content-Type": "application/json",
    "Authorization": f"Bearer {API_KEY}",
}

def send_reading(sensor_type: str, sensor_id: str, value: float, unit: str):
    """Send a single sensor reading to the ARES Web API."""
    resp = requests.post(
        f"{ARES_WEB_URL}/api/trpc/sensors.addReading",
        json={"json": {"sensorType": sensor_type, "sensorId": sensor_id, "value": value, "unit": unit}},
        headers=HEADERS,
        timeout=10,
    )
    resp.raise_for_status()
    return resp.json()

# ── Terminal colours ──────────────────────────────────────────────────────────
_GREEN  = "\033[92m"
_YELLOW = "\033[93m"
_RED    = "\033[91m"
_RESET  = "\033[0m"

def _gas_colour(ppm: float, warning: float, danger: float) -> str:
    if ppm < warning:  return _GREEN
    if ppm < danger:   return _YELLOW
    return _RED


# ── MiCS-6814 PPM conversion ──────────────────────────────────────────────────
#
# The MiCS-6814 works by measuring resistance change (Rs) relative to a
# clean-air baseline resistance (R0). The datasheet provides a log-log
# curve for each gas: PPM = a * (Rs/R0)^b
#
# R0 values below are typical datasheet values in clean air (kΩ).
# Rs is calculated from the measured voltage using a load resistor (RL).
#
# Circuit: VCC (5V) → MiCS-6814 sensor element → Rs → RL → GND
# Voltage measured at junction of Rs and RL:
#   Vout = VCC * RL / (Rs + RL)
#   Rs   = RL * (VCC - Vout) / Vout
#
# After voltage divider (5V → 3.3V ADC):
#   Actual sensor Vout = measured_voltage * (5.0 / 3.0)  [10k/15k divider]

# Sensor supply voltage (before voltage divider)
SENSOR_VCC = 5.0    # V

# Load resistor value on each channel (check your board — typically 10kΩ)
LOAD_RESISTOR = 10.0  # kΩ

# R0 baseline resistances in clean air (kΩ) — from MiCS-6814 datasheet typical
# CO  channel: ~100 kΩ in clean air
# NH3 channel: ~30 kΩ in clean air
# NO2 channel: ~2.2 kΩ in clean air
R0_CO  = 100.0   # kΩ
R0_NH3 =  30.0   # kΩ
R0_NO2 =   2.2   # kΩ

# MiCS-6814 datasheet curve coefficients: PPM = a * (Rs/R0)^b
# These are derived from the log-log sensitivity curves in the datasheet.
# CO  curve: valid ~1–1000 ppm
# NH3 curve: valid ~1–300 ppm
# NO2 curve: valid ~0.05–10 ppm
CURVE_CO  = {'a': 526.0,  'b': -1.750}
CURVE_NH3 = {'a': 102.7,  'b': -2.160}
CURVE_NO2 = {'a':   0.1,  'b': -2.210}

# Alert thresholds — tuned for tunnel / fire detection
THRESHOLD_CO  = {'warning':  50.0, 'danger': 200.0}  # ppm
THRESHOLD_NH3 = {'warning':  25.0, 'danger': 100.0}  # ppm
THRESHOLD_NO2 = {'warning':   1.0, 'danger':   5.0}  # ppm


def voltage_to_rs(vout_measured: float, vref: float) -> float:
    """
    Convert measured ADC voltage back to sensor resistance (Rs) in kΩ.

    The voltage divider scales 5V sensor output down to ~3V for the ADC.
    We reverse this to get the actual sensor output voltage, then compute Rs.

    Args:
        vout_measured: voltage read by ADC (after divider), in V
        vref: ADC reference voltage (3.0V for 10k/15k divider)

    Returns:
        Rs in kΩ, or None if voltage is zero (avoid divide-by-zero)
    """
    # Reverse the voltage divider to get actual sensor output
    # Divider ratio = 15k / (10k + 15k) = 0.6
    # actual_vout = measured / 0.6
    actual_vout = vout_measured / 0.6

    # Clamp to valid range — avoid divide by zero or negative resistance
    if actual_vout <= 0.0 or actual_vout >= SENSOR_VCC:
        return None

    # Rs = RL * (VCC - Vout) / Vout
    rs = LOAD_RESISTOR * (SENSOR_VCC - actual_vout) / actual_vout
    return rs


def rs_to_ppm(rs: float, r0: float, curve: dict) -> float:
    """
    Convert sensor resistance ratio (Rs/R0) to PPM using the MiCS-6814
    datasheet log-log sensitivity curve: PPM = a * (Rs/R0)^b

    Args:
        rs:    measured sensor resistance in kΩ
        r0:    baseline (clean air) resistance in kΩ
        curve: dict with 'a' and 'b' coefficients from datasheet curve

    Returns:
        PPM value, clamped to 0. Returns 0 if calculation fails.
    """
    if rs is None or rs <= 0.0 or r0 <= 0.0:
        return 0.0

    ratio = rs / r0

    # Guard against math domain errors — ratio must be positive
    if ratio <= 0.0:
        return 0.0

    try:
        ppm = curve['a'] * math.pow(ratio, curve['b'])
        return max(0.0, ppm)
    except (ValueError, OverflowError):
        return 0.0


# ── ADS7830 driver ────────────────────────────────────────────────────────────
#
# ADS7830 command byte format:
#   SD  = 1 (single-ended mode, not differential)
#   C2/C1/C0 = channel select bits (see table below)
#   PD1/PD0  = 1,0 = internal reference OFF, ADC ON (low power between reads)
#
# Channel command bytes (single-ended, PD=10):
_CHANNEL_CMD = {
    0: 0x84,   # CH0
    1: 0xC4,   # CH1
    2: 0x94,   # CH2
    3: 0xD4,   # CH3
    4: 0xA4,   # CH4
    5: 0xE4,   # CH5
    6: 0xB4,   # CH6
    7: 0xF4,   # CH7
}

class ADS7830:
    """
    Minimal ADS7830 8-channel 8-bit ADC driver using smbus2.
    Returns raw 8-bit value (0–255) for a given channel.
    """

    def __init__(self, bus, address: int = 0x4B):
        self._bus     = bus
        self._address = address

    def read_channel(self, channel: int) -> int:
        """Read a single channel. Returns 0–255."""
        if channel not in _CHANNEL_CMD:
            raise ValueError(f"Invalid channel {channel} — must be 0–7")
        # Write command byte to select channel
        self._bus.write_byte(self._address, _CHANNEL_CMD[channel])
        # Short settle time for ADC conversion
        time.sleep(0.002)
        # Read back the 8-bit result
        return self._bus.read_byte(self._address)


# ── ROS 2 Node ────────────────────────────────────────────────────────────────

class ADS7830GasNode(Node):

    NUM_SENSORS = 2

    def __init__(self):
        super().__init__('ads7830_gas_node')

        # ── Parameters ───────────────────────────────────────────────────────
        self.declare_parameter('i2c_bus',           4)
        self.declare_parameter('adc_address',       0x4B)
        self.declare_parameter('vref',              3.0)    # V after divider
        self.declare_parameter('poll_interval_sec', 1.0)

        # Channel mapping — which ADC channel each gas is wired to
        self.declare_parameter('ch_s1_co',  0)
        self.declare_parameter('ch_s1_nh3', 1)
        self.declare_parameter('ch_s1_no2', 2)
        self.declare_parameter('ch_s2_co',  3)
        self.declare_parameter('ch_s2_nh3', 4)
        self.declare_parameter('ch_s2_no2', 5)

        bus_num            = self.get_parameter('i2c_bus').value
        self.adc_address   = self.get_parameter('adc_address').value
        self.vref          = self.get_parameter('vref').value
        self.poll_interval = self.get_parameter('poll_interval_sec').value

        # Build channel map — list of dicts, one per sensor
        self.channel_map = [
            {
                'co':  self.get_parameter('ch_s1_co').value,
                'nh3': self.get_parameter('ch_s1_nh3').value,
                'no2': self.get_parameter('ch_s1_no2').value,
            },
            {
                'co':  self.get_parameter('ch_s2_co').value,
                'nh3': self.get_parameter('ch_s2_nh3').value,
                'no2': self.get_parameter('ch_s2_no2').value,
            },
        ]

        self.get_logger().info(
            f"ADS7830 gas sensor node starting:\n"
            f"  ADC address   : 0x{self.adc_address:02X}\n"
            f"  Vref          : {self.vref}V\n"
            f"  Poll interval : {self.poll_interval}s\n"
            f"  R0 baseline   : CO={R0_CO}kΩ  NH3={R0_NH3}kΩ  NO2={R0_NO2}kΩ\n"
            f"  Channel map   :\n"
            f"    Sensor 1 — CO:{self.channel_map[0]['co']}  "
            f"NH3:{self.channel_map[0]['nh3']}  NO2:{self.channel_map[0]['no2']}\n"
            f"    Sensor 2 — CO:{self.channel_map[1]['co']}  "
            f"NH3:{self.channel_map[1]['nh3']}  NO2:{self.channel_map[1]['no2']}"
        )

        # ── Individual publishers — one set per sensor ────────────────────────
        self.ind_pubs = []
        for n in range(1, self.NUM_SENSORS + 1):
            self.ind_pubs.append({
                # PPM readings
                'co':          self.create_publisher(Float32, f'/internal/gas_sensor_{n}/co',          10),
                'nh3':         self.create_publisher(Float32, f'/internal/gas_sensor_{n}/nh3',         10),
                'no2':         self.create_publisher(Float32, f'/internal/gas_sensor_{n}/no2',         10),
                # Raw voltage readings (useful for debugging / tuning R0)
                'co_voltage':  self.create_publisher(Float32, f'/internal/gas_sensor_{n}/co_voltage',  10),
                'nh3_voltage': self.create_publisher(Float32, f'/internal/gas_sensor_{n}/nh3_voltage', 10),
                'no2_voltage': self.create_publisher(Float32, f'/internal/gas_sensor_{n}/no2_voltage', 10),
            })

        # ── Alert publisher ───────────────────────────────────────────────────
        # Publishes a warning string when any gas exceeds danger thresholds.
        # Another node (e.g. alarm, display, shutdown) can subscribe to this.
        self.alert_pub = self.create_publisher(String, '/internal/gas/alert', 10)

        # ── Sensor state ──────────────────────────────────────────────────────
        self.readings = [None] * self.NUM_SENSORS
        self.adc      = None
        self.bus      = None

        # ── Hardware init ─────────────────────────────────────────────────────
        if not SMBUS_AVAILABLE:
            self.get_logger().error(
                "smbus2 not found — cannot read sensors.\n"
                "  Fix: pip install smbus2"
            )
            raise RuntimeError("Missing smbus2 library.")

        self._init_hardware(bus_num)

        # ── Poll timer ────────────────────────────────────────────────────────
        self.create_timer(self.poll_interval, self._tick)

    # ── Hardware initialisation ───────────────────────────────────────────────

    def _init_hardware(self, bus_num: int):
        """Connect to ADS7830 and verify it responds."""
        try:
            self.bus = smbus2.SMBus(bus_num)
            self.adc = ADS7830(self.bus, address=self.adc_address)

            # Probe channel 0 to confirm the device is present
            self.adc.read_channel(0)

            self.get_logger().info(
                f"ADS7830 found at 0x{self.adc_address:02X} on /dev/i2c-{bus_num}"
            )
        except Exception as exc:
            self.get_logger().error(
                f"Could not connect to ADS7830: {exc}\n"
                f"  Check: i2cdetect -y {bus_num}  "
                f"(should show 0x{self.adc_address:02X})"
            )
            raise

    # ── Poll tick ─────────────────────────────────────────────────────────────

    def _tick(self):
        """Called every poll_interval seconds — read sensors and publish."""
        self._read_hardware()
        self._publish_all()

    # ── Hardware read ─────────────────────────────────────────────────────────

    def _read_hardware(self):
        """
        Read all 6 ADC channels (3 gases × 2 sensors).
        Converts raw 8-bit value → voltage → Rs → PPM.
        Stores result in self.readings[i] as dict with ppm and voltage values.
        """
        for i, ch_map in enumerate(self.channel_map):
            try:
                # Read raw 8-bit ADC values (0–255)
                raw_co  = self.adc.read_channel(ch_map['co'])
                raw_nh3 = self.adc.read_channel(ch_map['nh3'])
                raw_no2 = self.adc.read_channel(ch_map['no2'])

                # Convert raw ADC value to voltage
                # ADC is 8-bit: voltage = (raw / 255) * vref
                v_co  = (raw_co  / 255.0) * self.vref
                v_nh3 = (raw_nh3 / 255.0) * self.vref
                v_no2 = (raw_no2 / 255.0) * self.vref

                # Convert voltage → sensor resistance (Rs) in kΩ
                rs_co  = voltage_to_rs(v_co,  self.vref)
                rs_nh3 = voltage_to_rs(v_nh3, self.vref)
                rs_no2 = voltage_to_rs(v_no2, self.vref)

                # Convert Rs → PPM using MiCS-6814 datasheet curve
                ppm_co  = rs_to_ppm(rs_co,  R0_CO,  CURVE_CO)
                ppm_nh3 = rs_to_ppm(rs_nh3, R0_NH3, CURVE_NH3)
                ppm_no2 = rs_to_ppm(rs_no2, R0_NO2, CURVE_NO2)

                self.readings[i] = {
                    'ppm_co':  ppm_co,
                    'ppm_nh3': ppm_nh3,
                    'ppm_no2': ppm_no2,
                    'v_co':    v_co,
                    'v_nh3':   v_nh3,
                    'v_no2':   v_no2,
                }

            except Exception as exc:
                self.get_logger().error(f"Sensor {i + 1} read error: {exc}")
                self.readings[i] = None

    # ── Publish ───────────────────────────────────────────────────────────────
    def _send_async(self, sensor_num: int, reading: dict):
        try:
            sensor_id = "ny" if sensor_num == 1 else "nj"
            send_reading("co",  sensor_id, reading['ppm_co'],  "ppm")
            send_reading("nh3", sensor_id, reading['ppm_nh3'], "ppm")
            send_reading("no2", sensor_id, reading['ppm_no2'], "ppm")
        except requests.RequestException as exc:
            self.get_logger().warn(f"Sensor {sensor_num}: web skipped ({exc})")
    
    def _publish_all(self):
        """Publish PPM and voltage readings, and check alert thresholds."""
        for i, reading in enumerate(self.readings):
            if reading is None:
                self.get_logger().warn(f"Sensor {i + 1}: no reading available.")
                continue

            pubs = self.ind_pubs[i]

            # Publish PPM values
            pubs['co'].publish( Float32(data=float(reading['ppm_co'])))
            pubs['nh3'].publish(Float32(data=float(reading['ppm_nh3'])))
            pubs['no2'].publish(Float32(data=float(reading['ppm_no2'])))

            # Publish raw voltages (useful for debugging and R0 tuning)
            pubs['co_voltage'].publish( Float32(data=float(reading['v_co'])))
            pubs['nh3_voltage'].publish(Float32(data=float(reading['v_nh3'])))
            pubs['no2_voltage'].publish(Float32(data=float(reading['v_no2'])))

            # Log with colour coding
            self.get_logger().info(
                f"Sensor {i + 1}:\n"
                f"  CO:  {_gas_colour(reading['ppm_co'],  **THRESHOLD_CO)}"
                f"{reading['ppm_co']:.1f} ppm  ({reading['v_co']:.3f}V){_RESET}\n"
                f"  NH3: {_gas_colour(reading['ppm_nh3'], **THRESHOLD_NH3)}"
                f"{reading['ppm_nh3']:.1f} ppm  ({reading['v_nh3']:.3f}V){_RESET}\n"
                f"  NO2: {_gas_colour(reading['ppm_no2'], **THRESHOLD_NO2)}"
                f"{reading['ppm_no2']:.1f} ppm  ({reading['v_no2']:.3f}V){_RESET}"
            )

            threading.Thread(
                target=self._send_async,
                args=(i + 1, reading),
                daemon=True
            ).start()


            # Check alert thresholds and publish warning if exceeded
            self._check_alerts(i + 1, reading)

    def _check_alerts(self, sensor_num: int, reading: dict):
        """
        Check if any gas exceeds warning or danger thresholds.
        Publishes to /internal/gas/alert with sensor number, gas, level, and PPM.
        Format: "DANGER|Sensor 1|CO|250.3 ppm"
        """
        alerts = []

        gases = [
            ('CO',  reading['ppm_co'],  THRESHOLD_CO),
            ('NH3', reading['ppm_nh3'], THRESHOLD_NH3),
            ('NO2', reading['ppm_no2'], THRESHOLD_NO2),
        ]

        for gas_name, ppm, thresholds in gases:
            if ppm >= thresholds['danger']:
                level = 'DANGER'
                colour = _RED
            elif ppm >= thresholds['warning']:
                level = 'WARNING'
                colour = _YELLOW
            else:
                continue  # within safe range, no alert needed

            alert_msg = f"{level}|Sensor {sensor_num}|{gas_name}|{ppm:.1f} ppm"
            alerts.append(alert_msg)

            self.get_logger().warn(
                f"{colour}[{level}] Sensor {sensor_num} {gas_name}: "
                f"{ppm:.1f} ppm (threshold: {thresholds['warning']} / "
                f"{thresholds['danger']} ppm){_RESET}"
            )

        # Publish each alert as a separate message
        for alert in alerts:
            self.alert_pub.publish(String(data=alert))

    # ── Cleanup ───────────────────────────────────────────────────────────────

    def destroy_node(self):
        """Close I2C bus cleanly on shutdown."""
        if self.bus is not None:
            try:
                self.bus.close()
                self.get_logger().info("I2C bus closed cleanly.")
            except Exception:
                pass
        super().destroy_node()


# ── Entry point ───────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = ADS7830GasNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
