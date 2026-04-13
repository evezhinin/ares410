#!/usr/bin/env python3
"""
CJMCU-6814 Gas Sensor Node
---------------------------
Subscribes to raw ADC readings from the ADC manager node and converts
them to PPM values using the MiCS-6814 resistance curve.

Subscribed topics (from adc_manager_node):
  /adc/ch0  Int32  — Sensor 1 CO
  /adc/ch1  Int32  — Sensor 1 NH3
  /adc/ch2  Int32  — Sensor 1 NO2
  /adc/ch3  Int32  — Sensor 2 CO
  /adc/ch4  Int32  — Sensor 2 NH3
  /adc/ch5  Int32  — Sensor 2 NO2

Published topics:
  /internal/gas_sensor_1/co          Float32  — PPM
  /internal/gas_sensor_1/nh3         Float32  — PPM
  /internal/gas_sensor_1/no2         Float32  — PPM
  /internal/gas_sensor_1/co_voltage  Float32  — V
  /internal/gas_sensor_1/nh3_voltage Float32  — V
  /internal/gas_sensor_1/no2_voltage Float32  — V
  /internal/gas_sensor_2/co          Float32  — PPM
  /internal/gas_sensor_2/nh3         Float32  — PPM
  /internal/gas_sensor_2/no2         Float32  — PPM
  /internal/gas_sensor_2/co_voltage  Float32  — V
  /internal/gas_sensor_2/nh3_voltage Float32  — V
  /internal/gas_sensor_2/no2_voltage Float32  — V
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, Int32
import math

# ── Electrical constants ──────────────────────────────────────────────────────
VREF          = 3.0    # ADC reference voltage after voltage divider (V)
SENSOR_VCC    = 5.0    # sensor supply voltage (V)
LOAD_RESISTOR = 10.0   # load resistor (kΩ)

# ── MiCS-6814 R0 baseline resistances in clean air (kΩ) ──────────────────────
R0_CO  = 100.0
R0_NH3 =  30.0
R0_NO2 =   2.2

# ── MiCS-6814 datasheet curve coefficients: PPM = a * (Rs/R0)^b ──────────────
CURVE_CO  = {'a': 526.0, 'b': -1.750}
CURVE_NH3 = {'a': 102.7, 'b': -2.160}
CURVE_NO2 = {'a':   0.1, 'b': -2.210}


def raw_to_voltage(raw: int) -> float:
    """Convert 8-bit ADC raw value (0–255) to voltage."""
    return (raw / 255.0) * VREF


def voltage_to_rs(vout: float) -> float | None:
    """Convert measured voltage to sensor resistance Rs (kΩ). Returns None if invalid."""
    actual_vout = vout / 0.6   # reverse the 10k/15k voltage divider
    if actual_vout <= 0.0 or actual_vout >= SENSOR_VCC:
        return None
    return LOAD_RESISTOR * (SENSOR_VCC - actual_vout) / actual_vout


def rs_to_ppm(rs: float | None, r0: float, curve: dict) -> float:
    """Convert Rs to PPM using MiCS-6814 log-log curve."""
    if rs is None or rs <= 0.0:
        return 0.0
    try:
        return max(0.0, curve['a'] * math.pow(rs / r0, curve['b']))
    except (ValueError, OverflowError):
        return 0.0


class GasSensorNode(Node):
    def __init__(self):
        super().__init__('gas_sensor_node')

        # ── Per-sensor state: store latest raw values ─────────────────────────
        # Each sensor has 3 channels: co, nh3, no2
        self.raw = [
            {'co': 0, 'nh3': 0, 'no2': 0},  # sensor 1
            {'co': 0, 'nh3': 0, 'no2': 0},  # sensor 2
        ]

        # ── Subscribers ───────────────────────────────────────────────────────
        self.create_subscription(Int32, '/adc/ch0', lambda m: self._store(0, 'co',  m.data), 10)
        self.create_subscription(Int32, '/adc/ch1', lambda m: self._store(0, 'nh3', m.data), 10)
        self.create_subscription(Int32, '/adc/ch2', lambda m: self._store(0, 'no2', m.data), 10)
        self.create_subscription(Int32, '/adc/ch3', lambda m: self._store(1, 'co',  m.data), 10)
        self.create_subscription(Int32, '/adc/ch4', lambda m: self._store(1, 'nh3', m.data), 10)
        self.create_subscription(Int32, '/adc/ch5', lambda m: self._store(1, 'no2', m.data), 10)

        # ── Publishers ────────────────────────────────────────────────────────
        self.pubs = []
        for n in range(1, 3):
            self.pubs.append({
                'co':          self.create_publisher(Float32, f'/internal/gas_sensor_{n}/co',          10),
                'nh3':         self.create_publisher(Float32, f'/internal/gas_sensor_{n}/nh3',         10),
                'no2':         self.create_publisher(Float32, f'/internal/gas_sensor_{n}/no2',         10),
                'co_voltage':  self.create_publisher(Float32, f'/internal/gas_sensor_{n}/co_voltage',  10),
                'nh3_voltage': self.create_publisher(Float32, f'/internal/gas_sensor_{n}/nh3_voltage', 10),
                'no2_voltage': self.create_publisher(Float32, f'/internal/gas_sensor_{n}/no2_voltage', 10),
            })

        # ── Publish timer ─────────────────────────────────────────────────────
        self.create_timer(1.0, self._publish)

        self.get_logger().info('Gas sensor node started — subscribing to /adc/ch0–ch5')

    def _store(self, sensor_idx: int, gas: str, raw: int):
        """Store latest raw ADC value for a channel."""
        self.raw[sensor_idx][gas] = raw

    def _publish(self):
        """Convert latest raw values and publish PPM + voltage for both sensors."""
        for i in range(2):
            raw  = self.raw[i]
            pubs = self.pubs[i]

            # raw → voltage
            v_co  = raw_to_voltage(raw['co'])
            v_nh3 = raw_to_voltage(raw['nh3'])
            v_no2 = raw_to_voltage(raw['no2'])

            # voltage → Rs → PPM
            ppm_co  = rs_to_ppm(voltage_to_rs(v_co),  R0_CO,  CURVE_CO)
            ppm_nh3 = rs_to_ppm(voltage_to_rs(v_nh3), R0_NH3, CURVE_NH3)
            ppm_no2 = rs_to_ppm(voltage_to_rs(v_no2), R0_NO2, CURVE_NO2)

            # Publish PPM
            pubs['co'].publish(Float32(data=float(ppm_co)))
            pubs['nh3'].publish(Float32(data=float(ppm_nh3)))
            pubs['no2'].publish(Float32(data=float(ppm_no2)))

            # Publish voltage
            pubs['co_voltage'].publish(Float32(data=float(v_co)))
            pubs['nh3_voltage'].publish(Float32(data=float(v_nh3)))
            pubs['no2_voltage'].publish(Float32(data=float(v_no2)))

            self.get_logger().info(
                f'Sensor {i + 1} — '
                f'CO: {ppm_co:.1f} ppm  '
                f'NH3: {ppm_nh3:.1f} ppm  '
                f'NO2: {ppm_no2:.1f} ppm'
            )


def main(args=None):
    rclpy.init(args=args)
    node = GasSensorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
