#!/usr/bin/env python3
"""
BerryIMU v3 (LSM6DSL) SPI -> ROS2 sensor_msgs/Imu publisher for ROS2 Jazzy.

Publishes:
  /imu/data  (sensor_msgs/msg/Imu)

Notes:
- This node publishes angular velocity + linear acceleration.
- Orientation is marked "not provided" (covariance = -1) because we are not doing sensor fusion here.
  robot_localization EKF can still use gyro (vyaw) and accel (ax/ay/az) measurements.

Wiring reminder (Pi header physical pins):
  3V3: 1
  GND: 6 or 9
  MOSI: 19
  MISO: 21
  SCLK: 23
  CS:   24 (CE0) or 26 (CE1)
"""

import math
import time
import spidev

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu


# ---------------- LSM6DSL Registers ----------------
WHO_AM_I      = 0x0F  # expected 0x6A
CTRL1_XL      = 0x10
CTRL2_G       = 0x11
CTRL3_C       = 0x12
STATUS_REG    = 0x1E

OUTX_L_G      = 0x22  # gyro 6 bytes from 0x22..0x27
OUTX_L_XL     = 0x28  # accel 6 bytes from 0x28..0x2D

# SPI flags for LSM6DSL:
# bit7 = 1 read, bit6 = 1 auto-increment for multi-byte read
SPI_READ      = 0x80
SPI_AUTOINC   = 0x40


def _to_int16(lo: int, hi: int) -> int:
    """Little-endian signed int16 from two bytes."""
    val = (hi << 8) | lo
    return val - 65536 if val & 0x8000 else val


class BerryImuSpiNode(Node):
    def __init__(self):
        super().__init__("berryimu_spi_node")

        # ---- Parameters ----
        self.declare_parameter("spi_bus", 0)
        self.declare_parameter("spi_device", 0)  # 0=CE0 (pin24), 1=CE1 (pin26)
        self.declare_parameter("spi_speed_hz", 100000)
        self.declare_parameter("spi_mode", 0) #changed from 0 to 3
        self.declare_parameter("publish_hz", 104.0)
        self.declare_parameter("frame_id", "imu_link")
        self.declare_parameter("gyro_stationary_deadband_rad_s", 0.02)

        # Full-scale settings (keep at defaults unless you change CTRL regs)
        self.declare_parameter("gyro_fs_dps", 245)   # ±245 dps
        self.declare_parameter("accel_fs_g", 2)      # ±2g

        bus = int(self.get_parameter("spi_bus").value)
        dev = int(self.get_parameter("spi_device").value)
        speed = int(self.get_parameter("spi_speed_hz").value)
        mode = int(self.get_parameter("spi_mode").value)
        self.publish_hz = float(self.get_parameter("publish_hz").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.gyro_stationary_deadband = float(
            self.get_parameter("gyro_stationary_deadband_rad_s").value
        )

        gyro_fs_dps = int(self.get_parameter("gyro_fs_dps").value)
        accel_fs_g = int(self.get_parameter("accel_fs_g").value)

        # Sensitivities for LSM6DSL (typical)
        # Gyro: 245 dps -> 8.75 mdps/LSB
        # Accel: 2g -> 0.061 mg/LSB
        # If you change full-scale, you must change these.
        if gyro_fs_dps != 245:
            self.get_logger().warn("gyro_fs_dps != 245 set, but code assumes 8.75 mdps/LSB. Update sensitivity if you change FS.")
        if accel_fs_g != 2:
            self.get_logger().warn("accel_fs_g != 2 set, but code assumes 0.061 mg/LSB. Update sensitivity if you change FS.")

        self.gyro_dps_per_lsb = 0.00875  # dps/LSB
        self.accel_g_per_lsb = 0.000061 # g/LSB

        # ---- SPI open ----
        self.spi = spidev.SpiDev()
        self.spi.open(bus, dev)
        self.spi.max_speed_hz = speed
        self.spi.mode = mode

        time.sleep(0.05)

        # ---- Verify WHO_AM_I ----
        who = self.read_u8(WHO_AM_I)
        if who != 0x6A:
            self.get_logger().error(f"LSM6DSL WHO_AM_I mismatch: got 0x{who:02X}, expected 0x6A. Check wiring/CS.")
        else:
            self.get_logger().info("LSM6DSL detected (WHO_AM_I = 0x6A).")

        # ---- Configure IMU ----

        # Resets device
        self.write_u8(CTRL3_C, 0x01)
        time.sleep(0.1)

        # CTRL3_C:
        #  - IF_INC (0x04) enable auto-increment in register address for I2C, also ok here
        #  - BDU (0x40) block data update
        self.write_u8(CTRL3_C, 0x44)
        time.sleep(0.05)

        # CTRL2_G: ODR_G = 104 Hz (0x40), FS_G = 245 dps (00)
        self.write_u8(CTRL2_G, 0x40)

        # CTRL1_XL: ODR_XL = 104 Hz (0x40), FS_XL = 2g (00)
        self.write_u8(CTRL1_XL, 0x40)
        #added new line sensor stabilize
        time.sleep(1.0)

# added in if SPI are not writing prints 0x00
        ctrl1 = self.read_u8(CTRL1_XL)
        ctrl2 = self.read_u8(CTRL2_G)
        self.get_logger().info(f"CTRL1_XL: 0x{ctrl1:02X}")
        self.get_logger().info(f"CTRL2_G: 0x{ctrl2:02X}")

# added to remove static bias (bias creates yaw drifts, nav2 frame spins, and robot rotates slowly when stopped)
        self.get_logger().info("Calibrating gyro bias... keep robot still.")
        samples = 500
        gx_sum = 0.0
        gy_sum = 0.0
        gz_sum = 0.0

        for _ in range(samples):
            g = self.read_bytes(OUTX_L_G, 6)
            gx_raw = _to_int16(g[0], g[1])
            gy_raw = _to_int16(g[2], g[3])
            gz_raw = _to_int16(g[4], g[5])

            gx_sum += gx_raw
            gy_sum += gy_raw
            gz_sum += gz_raw
            time.sleep(0.002)

        self.gx_bias = gx_sum / samples
        self.gy_bias = gy_sum / samples
        self.gz_bias = gz_sum / samples

        self.get_logger().info("Gyro bias calibration complete.")

        # ---- ROS publisher ----# 
        # self.pub_raw = self.create_publisher(Imu, "/imu/data_raw", 10)
        # Optional compatibility publisher (keep if something still expects /imu/data directly)
        self.pub = self.create_publisher(Imu, "/imu/data", 10)

        period = 1.0 / max(self.publish_hz, 1.0)
        self.timer = self.create_timer(period, self.timer_cb)

        self.get_logger().info(
            f"Publishing /imu/data at ~{self.publish_hz:.1f} Hz on SPI bus={bus} dev={dev} speed={speed} mode={mode}"
            # f"Publishing /imu/data_raw (and /imu/data compat) at ~{self.publish_hz:.1f} Hz on SPI bus={bus} dev={dev} speed={speed} mode={mode}"
        )

    # ------------- SPI helpers -------------
    def read_u8(self, reg: int) -> int:
        resp = self.spi.xfer2([reg | SPI_READ, 0x00])
        return resp[1] & 0xFF

    def write_u8(self, reg: int, val: int) -> None:
        self.spi.xfer2([reg & 0x7F, val & 0xFF])

    def read_bytes(self, start_reg: int, n: int) -> bytes:
        # addr = (start_reg & 0x3F) | 0x80 | 0x40
        addr = start_reg | SPI_READ
        resp = self.spi.xfer2([addr] + [0x00] * n)
        return bytes(resp[1:])  # strip the first dummy byte

    # ------------- Publish loop -------------
    def timer_cb(self):
        try:
            status = self.read_u8(STATUS_REG)
            self.get_logger().info(f"STATUS: 0x{status:02X}")
            
            g = self.read_bytes(0x22, 6)
            a = self.read_bytes(0x28, 6)

            print("GYRO BYTES:", list(g))
            print("ACCEL BYTES:", list(a))
            
            # Read gyro (6 bytes) + accel (6 bytes)
            g = self.read_bytes(OUTX_L_G, 6)
            a = self.read_bytes(OUTX_L_XL, 6)

            gx_raw = _to_int16(g[0], g[1]) - self.gx_bias
            gy_raw = _to_int16(g[2], g[3]) - self.gy_bias
            gz_raw = _to_int16(g[4], g[5]) - self.gz_bias

            ax_raw = _to_int16(a[0], a[1])
            ay_raw = _to_int16(a[2], a[3])
            az_raw = _to_int16(a[4], a[5])

            # Convert gyro raw -> rad/s
            gx_dps = gx_raw * self.gyro_dps_per_lsb
            gy_dps = gy_raw * self.gyro_dps_per_lsb
            gz_dps = gz_raw * self.gyro_dps_per_lsb

            gx = math.radians(gx_dps)
            gy = math.radians(gy_dps)
            gz = math.radians(gz_dps)

            # Convert accel raw -> m/s^2
            ax_g = ax_raw * self.accel_g_per_lsb
            ay_g = ay_raw * self.accel_g_per_lsb
            az_g = az_raw * self.accel_g_per_lsb

            ax = ax_g * 9.80665
            ay = ay_g * 9.80665
            az = az_g * 9.80665

            msg = Imu()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id

            # Orientation unknown (let EKF estimate)
            msg.orientation_covariance[0] = -1.0

            # msg.angular_velocity.x = gx
            # msg.angular_velocity.y = gy
            # msg.angular_velocity.z = gz
            # Clamp tiny gyro readings to zero so the EKF does not integrate
            # stationary IMU noise into slow yaw drift while the robot is still.
            if abs(gx) < self.gyro_stationary_deadband:
                gx = 0.0
            if abs(gy) < self.gyro_stationary_deadband:
                gy = 0.0
            if abs(gz) < self.gyro_stationary_deadband:
                gz = 0.0

            msg.angular_velocity.x = gx
            msg.angular_velocity.y = gy
            msg.angular_velocity.z = gz

            msg.linear_acceleration.x = ax
            msg.linear_acceleration.y = ay
            msg.linear_acceleration.z = az

            # Reasonable starter covariances (tune later)
            # gyro variance (rad/s)^2
            msg.angular_velocity_covariance = [
                0.0044, 0.0, 0.0,
                0.0, 0.0044, 0.0,
                0.0, 0.0, 0.0044
            ]

            # accel variance (m/s^2)^2
            msg.linear_acceleration_covariance = [
                0.042, 0.0, 0.0,
                0.0, 0.042, 0.0,
                0.0, 0.0, 0.042
            ]
            # accel variance (m/s^2)^2
            
            #accel_magnitude = math.sqrt(ax**2 + ay**2 + az**2)
            #if accel_magnitude < 0.5:
            #    self.get_logger().warn('IMU accel near zero, skipping', once=True)
            #    return

            #self.pub_raw.publish(msg)   # raw IMU for imu_filter_madgwick
            self.pub.publish(msg)       # optional direct compatibility output

           # self.get_logger().info(f"gyro raw: {gx_raw}, {gy_raw}, {gz_raw}")

        except Exception as e:
            self.get_logger().error(f"IMU read/publish failed: {e}")

    def destroy_node(self):
        try:
            self.spi.close()
        except Exception:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = BerryImuSpiNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
