#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Pose2D, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String


class PositionPIDNode(Node):
    def __init__(self):
        super().__init__('position_pid_node')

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

        # --- TUNABLE GAINS & LIMITS (Differential Drive) ---
        self.kp_dist = 0.8
        self.kp_steer = 1.8
        self.kp_final_yaw = 1.2

        self.max_v = 0.10
        self.min_v = 0.025               # Prevents stalling before reaching pos_tolerance
        self.max_w = 0.60
        self.min_w = 0.15                # Prevents stalling before reaching yaw_tolerance

        # Tight tolerances for 40 cm lanes
        self.pos_tolerance = 0.04        # 4 cm
        self.yaw_tolerance = math.radians(3.0)
        self.align_angle = math.radians(25.0)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(Bool, '/goal_reached', 10)

        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.target_sub = self.create_subscription(Pose2D, '/target_pose', self.target_callback, 10)
        self.gui_sub = self.create_subscription(String, '/gui_command', self.gui_callback, 10)

        self.timer = self.create_timer(0.05, self.control_loop)  # 20 Hz
        self.get_logger().info('Differential-Drive Position PID Node Started')

    def normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    def clamp_with_min(self, value, min_val, max_val):
        if abs(value) < min_val:
            return math.copysign(min_val, value)
        return max(min(value, max_val), -max_val)

    def gui_callback(self, msg):
        if msg.data.strip().lower() == 'stop':
            self.has_target = False
            self.stop_robot()
            self.status_pub.publish(Bool(data=True))
            self.get_logger().info('Position PID canceled by GUI stop.')

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w
        self.yaw = math.atan2(2.0 * qw * qz, 1.0 - 2.0 * qz * qz)

    def target_callback(self, msg):
        self.target_x = msg.x
        self.target_y = msg.y
        self.target_yaw = self.normalize_angle(msg.theta)
        self.has_target = True

        dx = self.target_x - self.x
        dy = self.target_y - self.y
        start_dist = math.hypot(dx, dy)

        if start_dist <= self.pos_tolerance:
            # Pure in-place rotation goal (States 1 & 3)
            self.phase = 'TURN'
        else:
            # Straight-line travel goal (States 2 & 4)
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
        if not self.has_target:
            return

        dx_world = self.target_x - self.x
        dy_world = self.target_y - self.y
        distance = math.hypot(dx_world, dy_world)
        final_yaw_error = self.normalize_angle(self.target_yaw - self.yaw)

        cmd = Twist()
        cmd.linear.y = 0.0  # Strictly zero: differential drive only

        # PHASE 1: DRIVE FORWARD TO TARGET XY
        if self.phase == 'DRIVE':
            # Remaining distance projected along the original straight-line path
            remaining_along_path = dx_world * self.dir_x + dy_world * self.dir_y

            if distance <= self.pos_tolerance or remaining_along_path <= 0.02:
                self.phase = 'TURN'
                self.get_logger().info('Arrived at XY, locking into final rotation...')
            else:
                target_heading = math.atan2(dy_world, dx_world)
                heading_err = self.normalize_angle(target_heading - self.yaw)

                if abs(heading_err) > self.align_angle:
                    # Rotate in place first if badly misaligned
                    cmd.linear.x = 0.0
                    cmd.angular.z = self.clamp_with_min(
                        self.kp_steer * heading_err, self.min_w, self.max_w
                    )
                else:
                    vx = max(self.min_v, min(self.kp_dist * distance, self.max_v))
                    wz = max(-self.max_w, min(self.kp_steer * heading_err, self.max_w))
                    cmd.linear.x = vx
                    cmd.angular.z = wz

                self.cmd_pub.publish(cmd)
                return

        # PHASE 2: ROTATE IN PLACE TO TARGET YAW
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
    