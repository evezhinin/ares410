#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
import spidev
import time
import math

class LSM6DSLReader(Node):
    def __init__(self):
        super().__init__('imu_spi_publisher')
        
        # SPI setup
        self.spi = spidev.SpiDev()
        self.spi.open(0, 0)  # Bus 0, Device 0
        self.spi.max_speed_hz = 500000  # Lower speed: 500kHz
        self.spi.mode = 0b00  # Mode 0
        self.spi.bits_per_word = 8
        
        # Add small delay for chip to wake up
        time.sleep(0.5)
        
        # LSM6DSL registers
        self.WHO_AM_I = 0x0F
        self.CTRL1_XL = 0x10
        self.CTRL2_G = 0x11
        self.CTRL3_C = 0x12  # Control register 3
        self.OUTX_L_G = 0x22
        self.OUTX_L_XL = 0x28
        
        # Initialize sensor
        self.init_sensor()
        
        # ROS2 publisher
        self.imu_pub = self.create_publisher(Imu, 'imu/data_raw', 10)
        self.timer = self.create_timer(0.01, self.publish_imu)
        
        self.get_logger().info('LSM6DSL IMU Publisher started on SPI')
        
    def spi_read_reg(self, reg):
        """Read single register"""
        msg = [reg | 0x80, 0x00]  # Read bit set
        response = self.spi.xfer2(msg)
        return response[1]
    
    def spi_write_reg(self, reg, value):
        """Write single register"""
        msg = [reg & 0x7F, value]  # Write bit clear
        self.spi.xfer2(msg)
    
    def spi_read_bytes(self, reg, length):
        """Read multiple bytes"""
        msg = [reg | 0x80] + [0x00] * length
        response = self.spi.xfer2(msg)
        return response[1:]
    
    def init_sensor(self):
        """Initialize LSM6DSL"""
        # Soft reset
        self.spi_write_reg(self.CTRL3_C, 0x01)
        time.sleep(0.1)
        
        # Check WHO_AM_I (should be 0x6A)
        who_am_i = self.spi_read_reg(self.WHO_AM_I)
        self.get_logger().info(f'WHO_AM_I: 0x{who_am_i:02X} (expected 0x6A)')
        
        if who_am_i != 0x6A:
            self.get_logger().error('LSM6DSL not detected! Check wiring and SPI mode.')
            return
        
        # Configure accelerometer: 416Hz, ±2g
        self.spi_write_reg(self.CTRL1_XL, 0x60)
        
        # Configure gyroscope: 416Hz, 2000dps
        self.spi_write_reg(self.CTRL2_G, 0x6C)
        
        time.sleep(0.1)
        self.get_logger().info('LSM6DSL initialized successfully')
    
    def read_gyro(self):
        """Read gyroscope data"""
        data = self.spi_read_bytes(self.OUTX_L_G, 6)
        
        # Combine bytes (little endian, signed 16-bit)
        gx = self.bytes_to_int16(data[0], data[1])
        gy = self.bytes_to_int16(data[2], data[3])
        gz = self.bytes_to_int16(data[4], data[5])
        
        # Convert to rad/s (2000dps range, sensitivity 70 mdps/LSB)
        scale = (2000.0 / 32768.0) * (math.pi / 180.0)
        return gx * scale, gy * scale, gz * scale
    
    def read_accel(self):
        """Read accelerometer data"""
        data = self.spi_read_bytes(self.OUTX_L_XL, 6)
        
        # Combine bytes
        ax = self.bytes_to_int16(data[0], data[1])
        ay = self.bytes_to_int16(data[2], data[3])
        az = self.bytes_to_int16(data[4], data[5])
        
        # Convert to m/s² (±2g range, sensitivity 0.061 mg/LSB)
        scale = (2.0 / 32768.0) * 9.81
        return ax * scale, ay * scale, az * scale
    
    def bytes_to_int16(self, lsb, msb):
        """Convert two bytes to signed 16-bit integer"""
        value = (msb << 8) | lsb
        if value >= 32768:
            value -= 65536
        return value
    
    def publish_imu(self):
        """Publish IMU data"""
        try:
            gx, gy, gz = self.read_gyro()
            ax, ay, az = self.read_accel()
            
            msg = Imu()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'imu_link'
            
            # Angular velocity (rad/s)
            msg.angular_velocity.x = gx
            msg.angular_velocity.y = gy
            msg.angular_velocity.z = gz
            msg.angular_velocity_covariance[0] = 0.01
            msg.angular_velocity_covariance[4] = 0.01
            msg.angular_velocity_covariance[8] = 0.01
            
            # Linear acceleration (m/s²)
            msg.linear_acceleration.x = ax
            msg.linear_acceleration.y = ay
            msg.linear_acceleration.z = az
            msg.linear_acceleration_covariance[0] = 0.01
            msg.linear_acceleration_covariance[4] = 0.01
            msg.linear_acceleration_covariance[8] = 0.01
            
            # No orientation
            msg.orientation_covariance[0] = -1
            
            self.imu_pub.publish(msg)
            
        except Exception as e:
            self.get_logger().error(f'IMU read error: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = LSM6DSLReader()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

