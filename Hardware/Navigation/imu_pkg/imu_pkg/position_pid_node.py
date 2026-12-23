#!/usr/bin/env python3
"""
MCT443s Differential-Drive Position & Heading PID Node.

Executes Pose2D goals published on /target_pose during Task 2 lane-switching
using pure differential-drive commands (linear.y = 0).
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from geometry_msgs.msg import Pose2D, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String


class PositionPIDNode(Node):
    def __init__(self):
        super().__init__('position_pid_node')

        self.declare_parameter('kp_dist', 1.0)
        self.declare_parameter('kp_steer', 1.6)
        self.declare_parameter('kp_final_yaw', 1.8)
        self.declare_parameter('max_v', 0.10)
        self.declare_parameter('min_v', 0.09)
        self.declare_parameter('max_w', 1.20)
        self.declare_parameter('min_w', 0.70)
        self.declare_parameter('pos_tolerance', 0.04)
        self.declare_parameter('yaw_tolerance_deg', 4.0)
        self.declare_parameter('align_angle_deg', 25.0)

        self.kp_dist = float(self.get_parameter('kp_dist').value)
        self.kp_steer = float(self.get_parameter('kp_steer').value)
        self.kp_final_yaw = float(self.get_parameter('kp_final_yaw').value)
        self.max_v = float(self.get_parameter('max_v').value)
        self.min_v = float(self.get_parameter('min_v').value)
        self.max_w = float(self.get_parameter('max_w').value)
        self.min_w = float(self.get_parameter('min_w').value)
        self.pos_tolerance = float(self.get_parameter('pos_tolerance').value)
        self.yaw_tolerance = math.radians(float(self.get_parameter('yaw_tolerance_deg').value))
        self.align_angle = math.radians(float(self.get_parameter('align_angle_deg').value))

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        self.target_x = 0.0
        self.target_y = 0.0
        self.target_yaw = 0.0
        self.dir_x = 1.0
        self.dir_y = 0.0
        self.has_target = False
        self.phase = 'TURN'

        self.estop = False
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(Bool, '/goal_reached', 10)

        estop_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.target_sub = self.create_subscription(Pose2D, '/target_pose', self.target_callback, 10)
        self.gui_sub = self.create_subscription(String, '/gui_command', self.gui_callback, 10)
        self.amr_cmd_sub = self.create_subscription(String, '/amr/command', self.gui_callback, 10)
        self.estop_sub = self.create_subscription(Bool, '/amr/estop', self.estop_callback, estop_qos)

        self.timer = self.create_timer(0.05, self.control_loop)  # 20 Hz
        self.get_logger().info('Differential-Drive Position PID Node Started')

    def normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    def clamp_with_min(self, value, min_val, max_val):
        if abs(value) < min_val:
            return math.copysign(min_val, value)
        return max(min(value, max_val), -max_val)

    def estop_callback(self, msg):
        self.estop = bool(msg.data)
        if self.estop:
            self.has_target = False
            self.stop_robot()
            self.status_pub.publish(Bool(data=True))
            self.get_logger().warn('Position PID halted by EMERGENCY STOP.')

    def gui_callback(self, msg):
        cmd = msg.data.strip().lower()
        if cmd in ('stop', 'start_task1', 'start_task2'):
            self.has_target = False
            if cmd == 'stop':
                self.stop_robot()
            self.status_pub.publish(Bool(data=True))
            self.get_logger().info(f'Position PID cleared by "{cmd}" command.')

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w
        self.yaw = math.atan2(2.0 * qw * qz, 1.0 - 2.0 * qz * qz)

    def target_callback(self, msg):
        if self.estop:
            return
        self.target_x = msg.x
        self.target_y = msg.y
        self.target_yaw = self.normalize_angle(msg.theta)
        self.has_target = True

        dx = self.target_x - self.x
        dy = self.target_y - self.y
        start_dist = math.hypot(dx, dy)

        if start_dist <= self.pos_tolerance:
            self.phase = 'TURN'
        else:
            self.dir_x = dx / start_dist
            self.dir_y = dy / start_dist
            self.phase = 'DRIVE'

        self.status_pub.publish(Bool(data=False))
        self.get_logger().info(
            f'New target [{self.phase}]: x={self.target_x:.2f}, '
            f'y={self.target_y:.2f}, yaw={math.degrees(self.target_yaw):.1f} deg'
        )

    def stop_robot(self):
        self.cmd_pub.publish(Twist())

    def control_loop(self):
        if self.estop or not self.has_target:
            return

        dx_world = self.target_x - self.x
        dy_world = self.target_y - self.y
        distance = math.hypot(dx_world, dy_world)
        final_yaw_error = self.normalize_angle(self.target_yaw - self.yaw)

        cmd = Twist()
        cmd.linear.y = 0.0  # Strictly differential drive

        if self.phase == 'DRIVE':
            remaining_along_path = dx_world * self.dir_x + dy_world * self.dir_y

            if distance <= self.pos_tolerance or remaining_along_path <= 0.03:
                self.phase = 'TURN'
                self.get_logger().info('Arrived at XY, locking into final rotation...')
            else:
                # Hold exact constant diagonal heading (prevents atan2 swerve near endpoint
                # and keeps RIGHT->LEFT and LEFT->RIGHT crossings 100% symmetric!)
                heading_err = self.normalize_angle(self.target_yaw - self.yaw)

                if abs(heading_err) > self.align_angle:
                    cmd.linear.x = 0.0
                    cmd.angular.z = self.clamp_with_min(
                        self.kp_steer * heading_err, self.min_w, self.max_w
                    )
                else:
                    vx = max(self.min_v, min(self.kp_dist * remaining_along_path, self.max_v))
                    wz = max(-0.65, min(self.kp_steer * heading_err, 0.65))
                    cmd.linear.x = vx
                    cmd.angular.z = wz

                self.cmd_pub.publish(cmd)
                return

        if self.phase == 'TURN':
            if abs(final_yaw_error) > self.yaw_tolerance:
                cmd.linear.x = 0.0
                cmd.angular.z = self.clamp_with_min(
                    self.kp_final_yaw * final_yaw_error, self.min_w, self.max_w
                )
                self.cmd_pub.publish(cmd)
            else:
                self.stop_robot()
                self.has_target = False
                self.get_logger().info('Target reached completely.')
                self.status_pub.publish(Bool(data=True))


def main(args=None):
    rclpy.init(args=args)
    node = PositionPIDNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.stop_robot()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
