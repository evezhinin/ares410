#!/usr/bin/env python3
"""
KY-038 Sound Sensor — simple test node
ADS7830 I2C ADC, channel 7
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
import smbus2
import math

ADS7830_ADDR = 0x4B
I2C_BUS      = 4
# Command byte for CH7 single-ended: SD=1, C2C1C0=111, PD1PD0=11
CH7_CMD      = 0xF4


class SoundSensorNode(Node):
    def __init__(self):
        super().__init__('sound_sensor')
        self.bus = smbus2.SMBus(I2C_BUS)
        self.pub = self.create_publisher(Float32, '/sound/db_level', 10)
        self.create_timer(0.1, self.timer_callback)  # 10 Hz
        self.get_logger().info('Sound sensor node started on ADS7830 CH7')

    def timer_callback(self):
        self.bus.write_byte(ADS7830_ADDR, CH7_CMD)
        raw = self.bus.read_byte(ADS7830_ADDR)

        # Simple log scale: 0-255 raw -> 30-120 dB estimate
        db = 30.0 + 90.0 * math.log10(raw + 1) / math.log10(256)

        msg = Float32()
        msg.data = float(db)
        self.pub.publish(msg)
        self.get_logger().info(f'raw={raw}  db={db:.1f}')

    def destroy_node(self):
        self.bus.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SoundSensorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
