#!/usr/bin/env python3
"""Standalone IR obstacle proximity test node (BCM GPIO 4, 14, 15, 17)."""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from gpiozero import DigitalInputDevice


class MultiIRSensorNode(Node):
    def __init__(self):
        super().__init__('multi_ir_node')

        self.declare_parameter('ir_pins', [4, 14, 15, 17])
        self.declare_parameter('ir_active_low', True)

        self.ir_pins = list(self.get_parameter('ir_pins').value)
        ir_active_low = bool(self.get_parameter('ir_active_low').value)

        self.sensors = {}
        self.publishers_ = {}

        for pin in self.ir_pins:
            self.sensors[pin] = DigitalInputDevice(pin, pull_up=ir_active_low)
            topic_name = f'ir_sensor_{pin}'
            self.publishers_[pin] = self.create_publisher(Bool, topic_name, 10)
            self.get_logger().info(f'Initialized IR proximity sensor on GPIO {pin} -> /{topic_name}')

        self.timer = self.create_timer(0.1, self.timer_callback)

    def timer_callback(self):
        for pin, sensor in self.sensors.items():
            self.publishers_[pin].publish(Bool(data=bool(sensor.is_active)))


def main(args=None):
    rclpy.init(args=args)
    node = MultiIRSensorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for sensor in node.sensors.values():
            sensor.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
