#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, MagneticField
import spidev
import math
import time
import numpy as np

# -------------------------
# Registers
# -------------------------
# LSM6DSL (Accel/Gyro)
LSM6DSL_CTRL1_XL   = 0x10
LSM6DSL_CTRL2_G    = 0x11
LSM6DSL_OUTX_L_G   = 0x22
LSM6DSL_OUTX_L_XL  = 0x28

# LIS3MDL (Mag)
LIS3MDL_CTRL_REG1  = 0x20
LIS3MDL_CTRL_REG2  = 0x21
LIS3MDL_CTRL_REG3  = 0x22
LIS3MDL_OUT_X_L    = 0x28

# -------------------------
# Helpers
# -------------------------
def wrap_pi(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a

def euler_to_quat(roll, pitch, yaw):
    cr = math.cos(roll * 0.5); sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5); sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5); sy = math.sin(yaw * 0.5)

    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return (qx, qy, qz, qw)

class LowPass:
    """Simple 1st-order IIR low-pass filter: y = a*y + (1-a)*x"""
    def __init__(self, alpha, dim=1):
        who = self.read_word(self.spi_imu, 0x0F)
        self.get_logger().info(f"IMU WHOAMI: {who}")
        self.alpha = float(alpha)
        self.y = np.zeros(dim, dtype=float)
        self.init = False

    def reset(self):
        self.init = False

    def step(self, x):
        x = np.array(x, dtype=float)
        if not self.init:
            self.y = x.copy()
            self.init = True
            return self.y
        self.y = self.alpha * self.y + (1.0 - self.alpha) * x
        return self.y

# -------------------------
# Node
# -------------------------
class BerryIMUSPI(Node):
    def __init__(self):
        super().__init__("berryimu_spi_fused")

        # Publishers
        self.imu_raw_pub = self.create_publisher(Imu, "/imu/data_raw", 10)
        self.imu_pub     = self.create_publisher(Imu, "/imu/data", 10)     # fused orientation
        self.mag_pub     = self.create_publisher(MagneticField, "/imu/mag", 10)

        # Params (tweakable)
        self.declare_parameter("frame_id", "imu_link")
        self.declare_parameter("rate_hz", 100.0)

        # Filtering
        self.declare_parameter("acc_lpf_alpha", 0.85)   # closer to 1 = more smoothing
        self.declare_parameter("gyro_lpf_alpha", 0.70)
        self.declare_parameter("mag_lpf_alpha", 0.90)

        # Complementary filter
        self.declare_parameter("comp_alpha_rollpitch", 0.98)  # trust gyro more
        self.declare_parameter("comp_alpha_yaw", 0.995)        # trust gyro more, mag slowly corrects

        # Gyro bias estimation (when stationary)
        self.declare_parameter("bias_enable", True)
        self.declare_parameter("bias_window_sec", 3.0)
        self.declare_parameter("stationary_acc_tol", 0.35)   # m/s^2 around 9.81
        self.declare_parameter("stationary_gyro_tol", 0.15)  # rad/s magnitude threshold
        self.declare_parameter("bias_learn_rate", 0.01)

        # Mag calibration (hard-iron offsets + soft-iron scale)
        # You will fill these after running calibration.
        self.declare_parameter("mag_offset", [0.0, 0.0, 0.0])   # in raw-units AFTER scaling? (we apply in microTesla-like units below)
        self.declare_parameter("mag_scale",  [1.0, 1.0, 1.0])

        # Gravity compensation
        self.declare_parameter("publish_linear_accel", True)  # remove gravity using roll/pitch

        # Mag calibration capture mode
        self.declare_parameter("calibrate_mag", False)

        # SPI
        self.spi_imu = spidev.SpiDev()
        self.spi_mag = spidev.SpiDev()
        self.spi_imu.open(0, 0)  # CE0
        self.spi_mag.open(0, 1)  # CE1
        self.spi_imu.max_speed_hz = 10_000_000
        self.spi_mag.max_speed_hz = 10_000_000
        self.spi_imu.mode = 0b11
        self.spi_mag.mode = 0b11

        self.init_sensors()

        # Filters
        self.acc_lpf  = LowPass(self.get_parameter("acc_lpf_alpha").value, dim=3)
        self.gyro_lpf = LowPass(self.get_parameter("gyro_lpf_alpha").value, dim=3)
        self.mag_lpf  = LowPass(self.get_parameter("mag_lpf_alpha").value, dim=3)

        # State (roll, pitch, yaw)
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0

        # Gyro bias
        self.gyro_bias = np.zeros(3, dtype=float)
        self.stationary_time = 0.0

        # Mag calib capture
        self.mag_min = np.array([ 1e9,  1e9,  1e9], dtype=float)
        self.mag_max = np.array([-1e9, -1e9, -1e9], dtype=float)
        self.last_calib_log = time.time()

        self.last_t = time.time()

        rate_hz = float(self.get_parameter("rate_hz").value)
        self.timer = self.create_timer(1.0 / rate_hz, self.tick)

        self.get_logger().info("BerryIMU v3 SPI fused node started (/imu/data_raw + /imu/data + /imu/mag)")

    # ---------- SPI helpers ----------
    def write_reg(self, spi, reg, value):
        spi.xfer2([reg & 0x7F, value & 0xFF])

    def read_word(self, spi, reg):
        # multi-byte read: set bit7=1 (read), bit6=1 (auto-increment)
        resp = spi.xfer2([reg | 0xC0, 0x00, 0x00])
        low = resp[1]
        high = resp[2]
        val = (high << 8) | low
        if val & 0x8000:
            val = -((~val & 0xFFFF) + 1)
        return val

    def init_sensors(self):
        # LSM6DSL: 416 Hz, 2g and 245 dps
        self.write_reg(self.spi_imu, LSM6DSL_CTRL1_XL, 0b01100000)
        self.write_reg(self.spi_imu, LSM6DSL_CTRL2_G,  0b01100000)

        # LIS3MDL: continuous-conversion, high performance-ish
        self.write_reg(self.spi_mag, LIS3MDL_CTRL_REG1, 0b11011100)
        self.write_reg(self.spi_mag, LIS3MDL_CTRL_REG2, 0b00000000)
        self.write_reg(self.spi_mag, LIS3MDL_CTRL_REG3, 0b00000000)
        time.sleep(0.1)

    def tick(self):
        now = time.time()
        dt = now - self.last_t
        if dt <= 0.0:
            dt = 1e-3
        self.last_t = now

        frame_id = self.get_parameter("frame_id").value

        # -------- read raw --------
        # Accel mg/LSB @ +/-2g = 0.061 mg/LSB
        ax = self.read_word(self.spi_imu, LSM6DSL_OUTX_L_XL) * 0.061e-3 * 9.80665
        ay = self.read_word(self.spi_imu, LSM6DSL_OUTX_L_XL + 2) * 0.061e-3 * 9.80665
        az = self.read_word(self.spi_imu, LSM6DSL_OUTX_L_XL + 4) * 0.061e-3 * 9.80665

        # Gyro mdps/LSB @ 245 dps = 8.75 mdps/LSB
        gx = self.read_word(self.spi_imu, LSM6DSL_OUTX_L_G) * 8.75e-3 * (math.pi / 180.0)
        gy = self.read_word(self.spi_imu, LSM6DSL_OUTX_L_G + 2) * 8.75e-3 * (math.pi / 180.0)
        gz = self.read_word(self.spi_imu, LSM6DSL_OUTX_L_G + 4) * 8.75e-3 * (math.pi / 180.0)

        # Mag: your prior scale constant was 0.00014 (unknown unit mix).
        # We'll keep it consistent with your old approach, then calibrate in that same unit.
        mx = self.read_word(self.spi_mag, LIS3MDL_OUT_X_L) * 0.00014
        my = self.read_word(self.spi_mag, LIS3MDL_OUT_X_L + 2) * 0.00014
        mz = self.read_word(self.spi_mag, LIS3MDL_OUT_X_L + 4) * 0.00014

        # -------- filter --------
        acc  = self.acc_lpf.step([ax, ay, az])
        gyro = self.gyro_lpf.step([gx, gy, gz])
        mag  = self.mag_lpf.step([mx, my, mz])

        # -------- mag calibration (apply offsets/scales) --------
        mag_offset = np.array(self.get_parameter("mag_offset").value, dtype=float)
        mag_scale  = np.array(self.get_parameter("mag_scale").value, dtype=float)
        mag_cal = (mag - mag_offset) * mag_scale

        # -------- optional mag calibration capture mode --------
        if bool(self.get_parameter("calibrate_mag").value):
            self.mag_min = np.minimum(self.mag_min, mag)
            self.mag_max = np.maximum(self.mag_max, mag)

            if time.time() - self.last_calib_log > 1.0:
                self.last_calib_log = time.time()
                self.get_logger().info(
                    f"[MAG CAL] min={self.mag_min.round(6)} max={self.mag_max.round(6)} "
                    f"(rotate sensor slowly in ALL directions)"
                )

        # -------- gyro bias learning (stationary detection) --------
        if bool(self.get_parameter("bias_enable").value):
            acc_norm = float(np.linalg.norm(acc))
            gyro_norm = float(np.linalg.norm(gyro))

            acc_tol = float(self.get_parameter("stationary_acc_tol").value)
            gyro_tol = float(self.get_parameter("stationary_gyro_tol").value)

            # stationary if accel near gravity and gyro small
            if abs(acc_norm - 9.80665) < acc_tol and gyro_norm < gyro_tol:
                self.stationary_time += dt
                if self.stationary_time >= float(self.get_parameter("bias_window_sec").value):
                    lr = float(self.get_parameter("bias_learn_rate").value)
                    self.gyro_bias = (1.0 - lr) * self.gyro_bias + lr * gyro
            else:
                self.stationary_time = 0.0

        gyro_unbiased = gyro - self.gyro_bias

        # -------- attitude estimation --------
        # Roll/pitch from accel
        # NOTE: sign conventions depend on your mounting orientation.
        roll_acc  = math.atan2(acc[1], acc[2])
        pitch_acc = math.atan2(-acc[0], math.sqrt(acc[1]**2 + acc[2]**2))

        a_rp = float(self.get_parameter("comp_alpha_rollpitch").value)
        self.roll  = a_rp * (self.roll  + gyro_unbiased[0] * dt) + (1.0 - a_rp) * roll_acc
        self.pitch = a_rp * (self.pitch + gyro_unbiased[1] * dt) + (1.0 - a_rp) * pitch_acc

        # Yaw: gyro integrate + tilt-compensated mag correction
        # Tilt compensation
        cr = math.cos(self.roll);  sr = math.sin(self.roll)
        cp = math.cos(self.pitch); sp = math.sin(self.pitch)

        # Rotate mag into horizontal plane (basic)
        mx2 = mag_cal[0] * cp + mag_cal[2] * sp
        my2 = mag_cal[0] * sr * sp + mag_cal[1] * cr - mag_cal[2] * sr * cp

        yaw_mag = math.atan2(-my2, mx2)  # may need sign flip depending on axes
        a_yaw = float(self.get_parameter("comp_alpha_yaw").value)
        yaw_gyro = self.yaw + gyro_unbiased[2] * dt
        self.yaw = wrap_pi(a_yaw * wrap_pi(yaw_gyro) + (1.0 - a_yaw) * wrap_pi(yaw_mag))

        # Quaternion
        qx, qy, qz, qw = euler_to_quat(self.roll, self.pitch, self.yaw)

        # -------- gravity compensation (optional) --------
        publish_lin = bool(self.get_parameter("publish_linear_accel").value)
        if publish_lin:
            # Gravity vector in body frame from roll/pitch (yaw doesn't affect gravity)
            gx_b = -9.80665 * sp
            gy_b =  9.80665 * sr * cp
            gz_b =  9.80665 * cr * cp
            lin_acc = acc - np.array([gx_b, gy_b, gz_b], dtype=float)
        else:
            lin_acc = acc

        # -------- publish messages --------
        stamp = self.get_clock().now().to_msg()

        # /imu/data_raw (no orientation)
        imu_raw = Imu()
        imu_raw.header.stamp = stamp
        imu_raw.header.frame_id = frame_id
        imu_raw.linear_acceleration.x = float(acc[0])
        imu_raw.linear_acceleration.y = float(acc[1])
        imu_raw.linear_acceleration.z = float(acc[2])
        imu_raw.angular_velocity.x = float(gyro_unbiased[0])
        imu_raw.angular_velocity.y = float(gyro_unbiased[1])
        imu_raw.angular_velocity.z = float(gyro_unbiased[2])
        imu_raw.linear_acceleration_covariance = [0.04,0,0,0,0.04,0,0,0,0.04]
        imu_raw.angular_velocity_covariance = [0.02,0,0,0,0.02,0,0,0,0.02]
        imu_raw.orientation_covariance[0] = -1.0  # "unknown orientation"
        self.imu_raw_pub.publish(imu_raw)

        # /imu/data (fused orientation + optionally linear accel)
        imu = Imu()
        imu.header = imu_raw.header
        imu.orientation.x = qx
        imu.orientation.y = qy
        imu.orientation.z = qz
        imu.orientation.w = qw
        imu.angular_velocity.x = imu_raw.angular_velocity.x
        imu.angular_velocity.y = imu_raw.angular_velocity.y
        imu.angular_velocity.z = imu_raw.angular_velocity.z
        imu.linear_acceleration.x = float(lin_acc[0])
        imu.linear_acceleration.y = float(lin_acc[1])
        imu.linear_acceleration.z = float(lin_acc[2])

        # Covariances (rough defaults; tune later)
        imu.orientation_covariance = [0.05,0,0,0,0.05,0,0,0,0.10]  # yaw less confident than roll/pitch
        imu.angular_velocity_covariance = imu_raw.angular_velocity_covariance
        imu.linear_acceleration_covariance = imu_raw.linear_acceleration_covariance
        self.imu_pub.publish(imu)

        # /imu/mag
        mag_msg = MagneticField()
        mag_msg.header = imu_raw.header
        mag_msg.magnetic_field.x = float(mag_cal[0])
        mag_msg.magnetic_field.y = float(mag_cal[1])
        mag_msg.magnetic_field.z = float(mag_cal[2])
        self.mag_pub.publish(mag_msg)


def main(args=None):
    rclpy.init(args=args)
    node = BerryIMUSPI()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
