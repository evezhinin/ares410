#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan, Range
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
import math

class MotorController(Node):
    def __init__(self):
        super().__init__('motor_controller')
        
        # Safety parameters
        self.emergency_stop = False
        self.min_safe_distance = 0.3  # 30cm emergency
        self.slow_distance = 0.5      # 50cm slow down
        
        # Robot state
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.vx = 0.0
        self.vtheta = 0.0
        self.last_time = self.get_clock().now()
        
        # Sensor data
        self.lidar_min_distance = 10.0
        self.ultrasonic_distances = {
            'front': 4.0,
            'front_left': 4.0,
            'front_right': 4.0,
            'left': 4.0,
            'right': 4.0,
            'rear': 4.0
        }
        
        # Subscribers
        self.create_subscription(LaserScan, '/scan', self.lidar_callback, 10)
        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        
        # Subscribe to ultrasonics (when implemented)
        for sensor_name in self.ultrasonic_distances.keys():
            self.create_subscription(
                Range,
                f'/ultrasonic/{sensor_name}',
                lambda msg, name=sensor_name: self.ultrasonic_callback(msg, name),
                10
            )
        
        # Publishers
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # Timers
        self.create_timer(0.02, self.update_odometry)  # 50Hz
        self.create_timer(0.1, self.safety_check)      # 10Hz
        
        self.get_logger().info('Motor controller initialized')
        self.get_logger().warn('GPIO motor control not implemented - simulation mode')
    
    def lidar_callback(self, msg):
        """Process lidar data"""
        valid_ranges = [r for r in msg.ranges if r > msg.range_min and r < msg.range_max]
        if valid_ranges:
            # Check front 60 degrees
            n = len(msg.ranges)
            front_angles = n // 6
            front_readings = (
                msg.ranges[:front_angles] + 
                msg.ranges[-front_angles:]
            )
            valid_front = [r for r in front_readings if r > msg.range_min and r < msg.range_max]
            if valid_front:
                self.lidar_min_distance = min(valid_front)
    
    def ultrasonic_callback(self, msg, sensor_name):
        """Process ultrasonic data"""
        if msg.range < msg.max_range and msg.range > msg.min_range:
            self.ultrasonic_distances[sensor_name] = msg.range
    
    def safety_check(self):
        """Check all sensors for obstacles"""
        min_ultrasonic = min(self.ultrasonic_distances.values())
        min_distance = min(min_ultrasonic, self.lidar_min_distance)
        
        if min_distance < self.min_safe_distance:
            if not self.emergency_stop:
                self.emergency_stop = True
                self.get_logger().warn(
                    f'EMERGENCY STOP: Obstacle at {min_distance:.2f}m'
                )
        elif min_distance > self.slow_distance:
            self.emergency_stop = False
    
    def cmd_vel_callback(self, msg):
        """Process velocity commands"""
        if self.emergency_stop:
            self.get_logger().warn('Emergency stop active - ignoring command')
            return
        
        # Store commanded velocities
        linear_vel = msg.linear.x
        angular_vel = msg.angular.z
        
        # Slow down if obstacle detected
        min_distance = min(
            min(self.ultrasonic_distances.values()),
            self.lidar_min_distance
        )
        
        if min_distance < self.slow_distance:
            speed_factor = min_distance / self.slow_distance
            linear_vel *= speed_factor
            self.get_logger().info(f'Slowing down: {speed_factor:.2f}x')
        
        self.vx = linear_vel
        self.vtheta = angular_vel
        
        # TODO: Send to actual motors via GPIO
        # For now, just use for odometry
    
    def update_odometry(self):
        """Update and publish odometry"""
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9
        self.last_time = current_time
        
        # Update position (dead reckoning)
        delta_x = self.vx * math.cos(self.theta) * dt
        delta_y = self.vx * math.sin(self.theta) * dt
        delta_theta = self.vtheta * dt
        
        self.x += delta_x
        self.y += delta_y
        self.theta += delta_theta
        
        # Publish TF transform
        t = TransformStamped()
        t.header.stamp = current_time.to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation.z = math.sin(self.theta / 2.0)
        t.transform.rotation.w = math.cos(self.theta / 2.0)
        
        self.tf_broadcaster.sendTransform(t)
        
        # Publish odometry
        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.theta / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.theta / 2.0)
        odom.twist.twist.linear.x = self.vx
        odom.twist.twist.angular.z = self.vtheta
        
        self.odom_pub.publish(odom)

def main(args=None):
    rclpy.init(args=args)
    controller = MotorController()
    
    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:
        controller.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
