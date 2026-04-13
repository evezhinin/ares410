#!/usr/bin/env python3
"""
ADS7830 ADC Manager Node
Owns the I2C bus and publishes all 8 channels as raw values.

Topics published:
  /adc/ch0  std_msgs/Int32
  /adc/ch1  std_msgs/Int32
  /adc/ch2  std_msgs/Int32
  /adc/ch3  std_msgs/Int32
  /adc/ch4  std_msgs/Int32
  /adc/ch5  std_msgs/Int32
  /adc/ch6  std_msgs/Int32
  /adc/ch7  std_msgs/Int32

Channel map:
  CH0–CH2  → CJMCU-6814 sensor 1
  CH3–CH5  → CJMCU-6814 sensor 2
  CH6      → KY-038 front
  CH7      → KY-038 back
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
import smbus2

# ── ADS7830 config ────────────────────────────────────────────────────────────
ADS7830_ADDR = 0x4B
I2C_BUS      = 4
PUBLISH_HZ   = 10.0

# Command bytes: single-ended, internal ref on, ADC on
CHANNEL_CMD = {
    0: 0x84, 1: 0xC4, 2: 0x94, 3: 0xD4,
    4: 0xA4, 5: 0xE4, 6: 0xB4, 7: 0xF4,
}


class ADCManagerNode(Node):
    def __init__(self):
        super().__init__('adc_manager')

        self.bus = smbus2.SMBus(I2C_BUS)

        # One publisher per channel
        self.pub_map = {
            ch: self.create_publisher(Int32, f'/adc/ch{ch}', 10)
            for ch in range(8)
        }

        self.create_timer(1.0 / PUBLISH_HZ, self.timer_callback)
        self.get_logger().info('ADC manager started — publishing CH0–CH7 at 10 Hz')

    def timer_callback(self):
        for ch in range(8):
            self.bus.write_byte(ADS7830_ADDR, CHANNEL_CMD[ch])
            raw = self.bus.read_byte(ADS7830_ADDR)

            msg = Int32()
            msg.data = raw
            self.pub_map[ch].publish(msg)

        self.get_logger().debug('Published all 8 channels')

    def destroy_node(self):
        self.bus.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ADCManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
