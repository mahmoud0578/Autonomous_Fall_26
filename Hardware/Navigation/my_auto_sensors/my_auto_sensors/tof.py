#!/usr/bin/env python3
"""Standalone VL53L0X ToF LiDAR test node."""

import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32

import board
import busio
import adafruit_vl53l0x


class VL53L0XNode(Node):
    def __init__(self):
        super().__init__('vl53l0x_node')

        self.declare_parameter('offset_mm', 70)
        self.declare_parameter('i2c_address', 0x29)
        self.declare_parameter('threshold_mm', 450)

        self.publisher_ = self.create_publisher(Bool, '/obstacle_detected', 10)
        self.dist_pub = self.create_publisher(Float32, '/obstacle_distance', 10)
        target_address = int(self.get_parameter('i2c_address').value)

        self.sensor = None
        try:
            self.i2c = busio.I2C(board.SCL, board.SDA)
            self.initialize_sensor(target_address)
        except Exception as e:
            self.get_logger().error(f'VL53L0X Initialization Error: {e}')
            return

        self.timer = self.create_timer(0.1, self.timer_callback)

    def initialize_sensor(self, target_address):
        default_address = 0x29
        for attempt in range(3):
            try:
                if target_address == default_address:
                    self.sensor = adafruit_vl53l0x.VL53L0X(self.i2c, address=default_address)
                    self.get_logger().info(f'VL53L0X initialized at {hex(default_address)}.')
                    return
                try:
                    self.sensor = adafruit_vl53l0x.VL53L0X(self.i2c, address=target_address)
                    self.get_logger().info(f'VL53L0X already at {hex(target_address)}.')
                    return
                except Exception:
                    pass
                self.sensor = adafruit_vl53l0x.VL53L0X(self.i2c, address=default_address)
                self.sensor.set_address(target_address)
                self.get_logger().info(f'Changed VL53L0X address to {hex(target_address)}.')
                return
            except Exception as e:
                self.get_logger().warn(f'Init attempt {attempt + 1} failed: {e}')
                time.sleep(0.5)
        raise RuntimeError('Could not initialize VL53L0X sensor.')

    def timer_callback(self):
        if self.sensor is None:
            return
        try:
            offset = int(self.get_parameter('offset_mm').value)
            threshold = int(self.get_parameter('threshold_mm').value)
            raw_distance = self.sensor.range
            corrected_distance = max(0, raw_distance - offset)
            self.dist_pub.publish(Float32(data=corrected_distance / 1000.0))
            self.publisher_.publish(Bool(data=(0 < raw_distance < 8000 and corrected_distance < threshold)))
        except Exception as e:
            self.get_logger().error(f'Error reading sensor: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = VL53L0XNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
