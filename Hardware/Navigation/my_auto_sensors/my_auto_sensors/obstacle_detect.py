#!/usr/bin/env python3
"""
MCT443s Obstacle Detector Node (VL53L0X ToF LiDAR + optional IR obstacle proximity).

Complies with Sections 3.3 & 4.2:
  - Uses VL53L0X ToF LiDAR on I2C Bus 1 (0x29) for front obstacle distance.
  - Optionally fuses 4x IR proximity sensors on BCM GPIO [4, 14, 15, 17] for
    obstacle proximity ONLY (never line following).
  - Publishes debounced Bool on /obstacle_detected and distance (m) on /obstacle_distance.
"""

import math
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32

import board
import busio
import adafruit_vl53l0x
from gpiozero import DigitalInputDevice


class ObstacleDetectorNode(Node):
    def __init__(self):
        super().__init__('obstacle_detector_node')

        self.declare_parameter('offset_mm', 70)
        self.declare_parameter('i2c_address', 0x29)
        self.declare_parameter('threshold_mm', 450)      # 45 cm gives room to stop and switch lanes
        self.declare_parameter('debounce_hits', 2)       # Consecutive hits needed to trigger
        self.declare_parameter('use_ir_sensors', True)
        self.declare_parameter('ir_active_low', True)    # True for standard LOW-on-detect IR modules
        self.declare_parameter('ir_pins', [4, 14, 15, 17])

        # ToF Setup
        self.tof_sensor = None
        self.last_err_log = 0.0
        target_address = int(self.get_parameter('i2c_address').value)

        try:
            self.i2c = busio.I2C(board.SCL, board.SDA)
            self.initialize_tof_sensor(target_address)
        except Exception as e:
            self.get_logger().error(
                f'VL53L0X ToF not detected ({e}). '
                'Check wiring: SDA->GPIO2(Pin3), SCL->GPIO3(Pin5), VIN->3.3V, GND->GND.'
            )

        # IR Obstacle Proximity Setup
        self.ir_sensors = {}
        use_ir = bool(self.get_parameter('use_ir_sensors').value)
        ir_active_low = bool(self.get_parameter('ir_active_low').value)
        ir_pins = list(self.get_parameter('ir_pins').value)

        if use_ir:
            for pin in ir_pins:
                try:
                    self.ir_sensors[pin] = DigitalInputDevice(pin, pull_up=ir_active_low)
                    mode = 'Active-Low (pull-up)' if ir_active_low else 'Active-High (pull-down)'
                    self.get_logger().info(f'Initialized {mode} IR proximity sensor on GPIO {pin}')
                except Exception as e:
                    self.get_logger().error(f'Failed to init IR sensor on GPIO {pin}: {e}')

        self.hit_count = 0
        self.publisher_ = self.create_publisher(Bool, '/obstacle_detected', 10)
        self.dist_pub = self.create_publisher(Float32, '/obstacle_distance', 10)
        self.timer = self.create_timer(0.05, self.timer_callback)  # 20 Hz

    def initialize_tof_sensor(self, target_address):
        default_address = 0x29
        if target_address == default_address:
            self.tof_sensor = adafruit_vl53l0x.VL53L0X(self.i2c, address=default_address)
            self.get_logger().info(f'VL53L0X initialized at default address {hex(default_address)}.')
            return

        try:
            self.tof_sensor = adafruit_vl53l0x.VL53L0X(self.i2c, address=target_address)
            self.get_logger().info(f'VL53L0X already at target address {hex(target_address)}.')
            return
        except Exception:
            pass

        self.tof_sensor = adafruit_vl53l0x.VL53L0X(self.i2c, address=default_address)
        self.tof_sensor.set_address(target_address)
        self.get_logger().info(f'Changed VL53L0X I2C address to {hex(target_address)}.')

    def timer_callback(self):
        raw_hit = False
        distance_m = math.inf

        if self.tof_sensor is not None:
            try:
                offset = int(self.get_parameter('offset_mm').value)
                threshold = int(self.get_parameter('threshold_mm').value)

                raw_distance = self.tof_sensor.range
                if 0 < raw_distance < 8000:
                    corrected_distance = max(0, raw_distance - offset)
                    distance_m = corrected_distance / 1000.0
                    if corrected_distance < threshold:
                        raw_hit = True
            except Exception as e:
                now_s = time.time()
                if now_s - self.last_err_log > 2.0:
                    self.get_logger().error(f'Error reading ToF sensor: {e}')
                    self.last_err_log = now_s

        for pin, sensor in self.ir_sensors.items():
            if sensor.is_active:
                raw_hit = True
                self.get_logger().debug(f'IR proximity sensor GPIO {pin} triggered')

        required_hits = max(1, int(self.get_parameter('debounce_hits').value))
        if raw_hit:
            self.hit_count = min(self.hit_count + 1, required_hits)
        else:
            self.hit_count = 0

        self.dist_pub.publish(Float32(data=float(distance_m)))
        self.publisher_.publish(Bool(data=(self.hit_count >= required_hits)))


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for sensor in node.ir_sensors.values():
            sensor.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
