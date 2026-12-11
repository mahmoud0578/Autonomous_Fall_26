#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import Int16MultiArray


class DiffDriveControllerNode(Node):
    def __init__(self):
        super().__init__('mecanum_controller_node')  # Keep node name to match launch/setup

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

        # Measure these on your physical robot (meters)
        self.wheel_radius = 0.04   # Rear wheel radius
        self.track_width = 0.20    # Center-to-center distance between left & right rear wheels

        self.rpm_gain = 4.0
        self.max_cmd = 100

        self.vx = 0.0
        self.wz = 0.0
        self.last_cmd_time = self.get_clock().now()

        self.cmd_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10
        )
        self.wheel_cmds_pub = self.create_publisher(
            Int16MultiArray, '/wheel_cmds', qos
        )

        self.timer = self.create_timer(0.05, self.publish_wheel_cmds)  # 20 Hz
        self.get_logger().info('Differential-drive controller running at 20 Hz')

    def clamp(self, value):
        return max(min(int(round(value)), self.max_cmd), -self.max_cmd)

    def cmd_vel_callback(self, msg):
        # Explicitly ignore msg.linear.y (no mecanum strafing)
        self.vx = msg.linear.x
        self.wz = msg.angular.z
        self.last_cmd_time = self.get_clock().now()

    def rad_s_to_rpm(self, w):
        return w * 60.0 / (2.0 * math.pi)

    def publish_wheel_cmds(self):
        now = self.get_clock().now()
        dt = (now - self.last_cmd_time).nanoseconds / 1e9

        # Safety watchdog: stop motors if no command arrives for 0.5 s
        if dt > 0.5:
            vx = 0.0
            wz = 0.0
        else:
            vx = self.vx
            wz = self.wz

        half_track = self.track_width / 2.0
        r = self.wheel_radius

        # Differential-drive inverse kinematics (rad/s)
        w_left = (vx - half_track * wz) / r
        w_right = (vx + half_track * wz) / r

        cmd_left = self.clamp(self.rad_s_to_rpm(w_left) * self.rpm_gain)
        cmd_right = self.clamp(self.rad_s_to_rpm(w_right) * self.rpm_gain)

        # Keep 4-int format [FL, FR, RL, RR] with front motors disabled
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