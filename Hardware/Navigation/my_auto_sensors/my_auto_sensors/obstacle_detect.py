#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool

# ToF imports
import board
import busio
import adafruit_vl53l0x

# IR import
from gpiozero import DigitalInputDevice


class ObstacleDetectorNode(Node):
    def __init__(self):
        super().__init__('obstacle_detector_node')

        # --- 1. Parameters ---
        self.declare_parameter('offset_mm', 70)
        self.declare_parameter('i2c_address', 0x29)
        self.declare_parameter('threshold_mm', 450)      # 45 cm gives room to stop and turn
        self.declare_parameter('debounce_hits', 2)       # Consecutive hits needed to trigger
        self.declare_parameter('use_ir_sensors', True)
        self.declare_parameter('ir_active_low', True)    # True for standard LOW-on-detect IR modules
        self.declare_parameter('ir_pins', [4, 14, 15, 17])

        # --- 2. ToF Setup ---
        self.tof_sensor = None
        target_address = self.get_parameter('i2c_address').get_parameter_value().integer_value

        try:
            self.i2c = busio.I2C(board.SCL, board.SDA)
            self.initialize_tof_sensor(target_address)
        except Exception as e:
            self.get_logger().error(f'ToF Initialization Error: {e}')

        # --- 3. IR Sensor Setup ---
        self.ir_sensors = {}
        use_ir = self.get_parameter('use_ir_sensors').get_parameter_value().bool_value
        ir_active_low = self.get_parameter('ir_active_low').get_parameter_value().bool_value
        ir_pins = self.get_parameter('ir_pins').get_parameter_value().integer_array_value

        if use_ir:
            for pin in ir_pins:
                # pull_up=True  -> active_state=False (is_active is True when pin goes LOW)
                # pull_up=False -> active_state=True  (is_active is True when pin goes HIGH)
                self.ir_sensors[pin] = DigitalInputDevice(pin, pull_up=ir_active_low)
                mode = 'Active-Low (pull-up)' if ir_active_low else 'Active-High (pull-down)'
                self.get_logger().info(f'Initialized {mode} IR sensor on GPIO {pin}')

        # --- 4. Publisher, Debounce State & Timer ---
        self.hit_count = 0
        self.publisher_ = self.create_publisher(Bool, '/obstacle_detected', 10)
        self.timer = self.create_timer(0.05, self.timer_callback)  # 20 Hz

    def initialize_tof_sensor(self, target_address):
        """Safely connects to the VL53L0X sensor and updates its I2C address if requested."""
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

        # Check ToF sensor (ignore invalid 0 mm and >= 8000 mm out-of-range readings)
        if self.tof_sensor is not None:
            try:
                offset = self.get_parameter('offset_mm').get_parameter_value().integer_value
                threshold = self.get_parameter('threshold_mm').get_parameter_value().integer_value

                raw_distance = self.tof_sensor.range
                if 0 < raw_distance < 8000:
                    corrected_distance = max(0, raw_distance - offset)
                    if corrected_distance < threshold:
                        raw_hit = True
            except Exception as e:
                self.get_logger().error(f'Error reading ToF sensor: {e}')

        # Check IR obstacle proximity sensors
        for pin, sensor in self.ir_sensors.items():
            if sensor.is_active:
                raw_hit = True
                self.get_logger().debug(f'IR sensor GPIO {pin} triggered')

        # Debounce: require N consecutive readings before publishing True
        required_hits = max(1, self.get_parameter('debounce_hits').get_parameter_value().integer_value)
        if raw_hit:
            self.hit_count = min(self.hit_count + 1, required_hits)
        else:
            self.hit_count = 0

        msg = Bool()
        msg.data = (self.hit_count >= required_hits)
        self.publisher_.publish(msg)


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