#!/usr/bin/env python3
"""
MCT443s Multi-ToF Obstacle Detector Node (3x VL53L0X LiDAR + optional IR proximity).

Complies with Sections 3.3 & 4.2:
  - Sequences 3x VL53L0X ToF sensors on shared I2C Bus 1 (GPIO 2 SDA / GPIO 3 SCL)
    using XSHUT pins [27, 22, 23] (Physical Pins 13, 15, 16) and assigns unique
    I2C addresses [0x30, 0x31, 0x32] for (Left, Center, Right).
  - Optionally fuses 4x IR proximity sensors on BCM GPIO [4, 14, 15, 17] for
    obstacle proximity ONLY (never line following).
  - Publishes:
      /obstacle_detected (std_msgs/Bool, debounced)
      /obstacle_distance (std_msgs/Float32, min distance in meters)
      /tof_front_left, /tof_front_center, /tof_front_right (std_msgs/Float32, meters)
"""

import math
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, Float32

import board
import busio
import adafruit_vl53l0x
from gpiozero import DigitalInputDevice, OutputDevice


class ObstacleDetectorNode(Node):
    def __init__(self):
        super().__init__('obstacle_detector_node')

        self.declare_parameter('offset_mm', 0)
        self.declare_parameter('min_valid_mm', 40)        # Reject <4 cm housing/wire glare
        self.declare_parameter('threshold_mm', 130)       # 13 cm trigger (safely below 150-205 mm floor reflection)
        self.declare_parameter('debounce_hits', 1)        # Instant trigger once 2+ sensors agree simultaneously
        self.declare_parameter('min_sensors_hit', 2)      # Require 2+ ToF sensors below threshold (rejects single-sensor floor glare)
        self.declare_parameter('enabled_sensors', ['left', 'center', 'right'])
        self.declare_parameter('xshut_pins', [27, 22, 23])
        self.declare_parameter('tof_addresses', [0x30, 0x31, 0x32])
        self.declare_parameter('tof_names', ['left', 'center', 'right'])
        self.declare_parameter('use_ir_sensors', False)
        self.declare_parameter('ir_active_low', True)     # True for LOW-on-detect IR modules
        self.declare_parameter('ir_pins', [4, 14, 15, 17])

        self.xshut_devices = []
        self.tof_sensors = {}       # name -> VL53L0X instance
        self.tof_pubs = {}          # name -> Publisher(Float32)
        self.tof_names = [str(n) for n in self.get_parameter('tof_names').value]
        self.xshut_pins = [int(p) for p in self.get_parameter('xshut_pins').value]
        self.tof_addresses = [int(a) for a in self.get_parameter('tof_addresses').value]
        self.consec_errors = 0
        self.last_err_log = 0.0
        self.last_hit_log = 0.0

        for name in self.tof_names:
            self.tof_pubs[name] = self.create_publisher(Float32, f'/tof_front_{name}', 10)

        # --- 1. Multi-VL53L0X XSHUT Address Assignment ---
        try:
            self.i2c = busio.I2C(board.SCL, board.SDA)
            self.initialize_multi_tof(self.tof_names, self.xshut_pins, self.tof_addresses)
        except Exception as e:
            self.get_logger().error(
                f'I2C / ToF initialization failed ({e}). '
                'Check wiring: SDA->GPIO2(Pin3), SCL->GPIO3(Pin5), VIN->3.3V, GND->GND, '
                f'XSHUT->{self.xshut_pins}.'
            )

        # --- 2. Optional IR Obstacle Proximity Setup ---
        self.ir_sensors = {}
        use_ir = bool(self.get_parameter('use_ir_sensors').value)
        ir_active_low = bool(self.get_parameter('ir_active_low').value)
        ir_pins = [int(p) for p in self.get_parameter('ir_pins').value]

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
        self.range_pub = self.create_publisher(Range, '/ultrasonic/range', 10)
        self.timer = self.create_timer(0.067, self.timer_callback)  # 15 Hz fast stop reaction without I2C saturation

    def initialize_multi_tof(self, names, xshut_pins, addresses):
        """Hold all XSHUT pins LOW to reset all VL53L0X sensors, then wake and address one by one."""
        count = min(len(names), len(xshut_pins), len(addresses))
        if count == 0:
            self.get_logger().warn('No VL53L0X sensors configured.')
            return

        # Step 1: Pull ALL XSHUT pins LOW (puts every VL53L0X into hardware shutdown/reset)
        if not self.xshut_devices:
            for pin in xshut_pins[:count]:
                dev = OutputDevice(pin, active_high=True, initial_value=False)
                self.xshut_devices.append(dev)
        else:
            for dev in self.xshut_devices:
                dev.off()
        self.tof_sensors.clear()
        time.sleep(0.1)

        # Step 2: Wake each sensor one at a time with XSHUT reset pulse and non-blocking I2C timeout
        default_addr = 0x29
        for idx in range(count):
            name = names[idx]
            pin = xshut_pins[idx]
            target_addr = addresses[idx]
            dev = self.xshut_devices[idx]

            initialized = False
            for attempt in range(3):
                dev.off()
                time.sleep(0.08)
                dev.on()
                time.sleep(0.10)
                try:
                    sensor = adafruit_vl53l0x.VL53L0X(self.i2c, address=default_addr, io_timeout_s=0.6)
                    if target_addr != default_addr:
                        sensor.set_address(target_addr)
                    sensor.io_timeout_s = 0.20
                    self.tof_sensors[name] = sensor
                    self.get_logger().info(
                        f'VL53L0X [{name}] (XSHUT GPIO {pin}) initialized at {hex(target_addr)}'
                    )
                    initialized = True
                    break
                except Exception as e:
                    if attempt == 2:
                        self.get_logger().error(
                            f'VL53L0X [{name}] (XSHUT GPIO {pin}) failed at {hex(default_addr)}: {e}'
                        )

            if not initialized:
                # Keep failed sensor off so it cannot conflict with subsequent sensors on 0x29
                dev.off()

    def timer_callback(self):
        raw_hit = False
        tof_hits = []
        min_distance_m = math.inf
        offset = int(self.get_parameter('offset_mm').value)
        min_valid = int(self.get_parameter('min_valid_mm').value)
        threshold = int(self.get_parameter('threshold_mm').value)
        min_sensors_hit = max(1, int(self.get_parameter('min_sensors_hit').value))
        enabled = set(str(s) for s in self.get_parameter('enabled_sensors').value)
        any_error = False

        for name, pub in self.tof_pubs.items():
            dist_m = math.inf
            sensor = self.tof_sensors.get(name)
            if sensor is not None:
                try:
                    raw_distance = sensor.range
                    if min_valid <= raw_distance < 8000:
                        corrected_mm = max(0, raw_distance - offset)
                        dist_m = corrected_mm / 1000.0
                        if name in enabled:
                            if dist_m < min_distance_m:
                                min_distance_m = dist_m
                            if corrected_mm < threshold:
                                tof_hits.append(f'{name}={corrected_mm}mm')
                except Exception as e:
                    any_error = True
                    now_s = time.time()
                    if now_s - self.last_err_log > 2.0:
                        self.get_logger().error(f'Error reading VL53L0X [{name}]: {e}')
                        self.last_err_log = now_s
            pub.publish(Float32(data=float(dist_m)))

        if len(tof_hits) >= min_sensors_hit:
            raw_hit = True
        hit_source = ', '.join(tof_hits)

        if any_error:
            self.consec_errors += 1
            if self.consec_errors >= 3:
                self.get_logger().warn('Repeated VL53L0X I2C errors — re-initializing ToF array...')
                self.consec_errors = 0
                try:
                    self.initialize_multi_tof(self.tof_names, self.xshut_pins, self.tof_addresses)
                except Exception as e:
                    self.get_logger().error(f'ToF re-init failed: {e}')
        else:
            self.consec_errors = 0

        for pin, sensor in self.ir_sensors.items():
            if sensor.is_active:
                raw_hit = True
                hit_source = f'IR_GPIO_{pin}'
                self.get_logger().debug(f'IR proximity sensor GPIO {pin} triggered')

        required_hits = max(1, int(self.get_parameter('debounce_hits').value))
        if raw_hit:
            self.hit_count = min(self.hit_count + 1, required_hits)
            now_s = time.time()
            if self.hit_count >= required_hits and now_s - self.last_hit_log > 1.5:
                self.get_logger().info(f'Obstacle detected ({hit_source}, threshold={threshold}mm)')
                self.last_hit_log = now_s
        else:
            self.hit_count = 0

        self.dist_pub.publish(Float32(data=float(min_distance_m)))
        range_msg = Range()
        range_msg.header.stamp = self.get_clock().now().to_msg()
        range_msg.header.frame_id = 'tof_front_link'
        range_msg.radiation_type = Range.INFRARED
        range_msg.field_of_view = 0.44
        range_msg.min_range = 0.03
        range_msg.max_range = 2.0
        range_msg.range = float(min_distance_m)
        self.range_pub.publish(range_msg)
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
        for dev in node.xshut_devices:
            dev.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
