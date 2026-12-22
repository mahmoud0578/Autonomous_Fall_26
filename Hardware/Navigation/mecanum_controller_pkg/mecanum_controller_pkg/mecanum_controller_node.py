#!/usr/bin/env python3
"""
MCT443s Rear-Wheel Differential-Drive Controller Node.

Complies with Section 3.1: two DC motors for rear-wheel differential drive.
Publishes [0, 0, cmd_left, cmd_right] to /wheel_cmds (BEST_EFFORT QoS for ESP).
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Int16MultiArray


class DiffDriveControllerNode(Node):
    def __init__(self):
        super().__init__('mecanum_controller_node')

        self.declare_parameter('wheel_radius', 0.04)   # Rear wheel radius (m)
        self.declare_parameter('track_width', 0.20)    # Center-to-center rear wheel spacing (m)
        self.declare_parameter('rpm_gain', 4.0)
        self.declare_parameter('max_cmd', 100)
        self.declare_parameter('watchdog_sec', 0.5)

        self.wheel_radius = float(self.get_parameter('wheel_radius').value)
        self.track_width = float(self.get_parameter('track_width').value)
        self.rpm_gain = float(self.get_parameter('rpm_gain').value)
        self.max_cmd = int(self.get_parameter('max_cmd').value)
        self.watchdog_sec = float(self.get_parameter('watchdog_sec').value)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        estop_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.vx = 0.0
        self.wz = 0.0
        self.estop = False
        self.last_cmd_time = self.get_clock().now()

        self.cmd_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10
        )
        self.estop_sub = self.create_subscription(
            Bool, '/amr/estop', self.estop_callback, estop_qos
        )
        self.wheel_cmds_pub = self.create_publisher(
            Int16MultiArray, '/wheel_cmds', qos
        )

        self.timer = self.create_timer(0.05, self.publish_wheel_cmds)  # 20 Hz
        self.get_logger().info(
            f'Differential-drive controller running at 20 Hz '
            f'(r={self.wheel_radius:.3f} m, track={self.track_width:.3f} m)'
        )

    def clamp(self, value):
        return max(min(int(round(value)), self.max_cmd), -self.max_cmd)

    def estop_callback(self, msg):
        self.estop = bool(msg.data)
        if self.estop:
            self.vx = 0.0
            self.wz = 0.0
            out = Int16MultiArray()
            out.data = [0, 0, 0, 0]
            self.wheel_cmds_pub.publish(out)
            self.get_logger().warn('EMERGENCY STOP engaged — wheel commands zeroed.')
        else:
            self.get_logger().info('Emergency stop released.')

    def cmd_vel_callback(self, msg):
        # Strictly differential drive: ignore linear.y
        if self.estop:
            self.vx = 0.0
            self.wz = 0.0
            return
        self.vx = msg.linear.x
        self.wz = msg.angular.z
        self.last_cmd_time = self.get_clock().now()

    def rad_s_to_rpm(self, w):
        return w * 60.0 / (2.0 * math.pi)

    def publish_wheel_cmds(self):
        now = self.get_clock().now()
        dt = (now - self.last_cmd_time).nanoseconds / 1e9

        if self.estop or dt > self.watchdog_sec:
            vx = 0.0
            wz = 0.0
        else:
            vx = self.vx
            wz = self.wz

        half_track = self.track_width / 2.0
        r = self.wheel_radius

        w_left = (vx - half_track * wz) / r
        w_right = (vx + half_track * wz) / r

        cmd_left = self.clamp(self.rad_s_to_rpm(w_left) * self.rpm_gain)
        cmd_right = self.clamp(self.rad_s_to_rpm(w_right) * self.rpm_gain)

        out = Int16MultiArray()
        out.data = [0, 0, cmd_left, cmd_right]
        self.wheel_cmds_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = DiffDriveControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
