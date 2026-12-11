#!/usr/bin/env python3
"""
MCT443s Filtered Odometry Smoothing Node.

Subscribes:
  /odometry/filtered (nav_msgs/Odometry) from robot_localization EKF
Publishes:
  /odometry/filtered_clean (nav_msgs/Odometry)
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry


class OdomFilterNode(Node):
    def __init__(self):
        super().__init__('odom_filter_node')

        self.sub = self.create_subscription(Odometry, '/odometry/filtered', self.callback, 10)
        self.pub = self.create_publisher(Odometry, '/odometry/filtered_clean', 10)

        self.threshold_pos = 0.001
        self.threshold_lin = 0.001
        self.threshold_ang = 0.001
        self.threshold_yaw = 0.001

        self.alpha_pos = 0.3
        self.alpha_vel = 0.3
        self.alpha_ang = 0.3
        self.alpha_yaw = 0.3

        self.prev_x = 0.0
        self.prev_y = 0.0
        self.prev_vx = 0.0
        self.prev_wz = 0.0
        self.prev_yaw = 0.0

        self.get_logger().info('OdomFilterNode started')

    @staticmethod
    def apply_deadband(val: float, thresh: float) -> float:
        return 0.0 if abs(val) < thresh else val

    @staticmethod
    def low_pass(curr: float, prev: float, alpha: float) -> float:
        return alpha * curr + (1.0 - alpha) * prev

    @staticmethod
    def quat_to_yaw(q) -> float:
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def yaw_to_quat(yaw: float) -> Quaternion:
        q = Quaternion()
        q.z = math.sin(yaw / 2.0)
        q.w = math.cos(yaw / 2.0)
        return q

    @staticmethod
    def normalize_angle(a: float) -> float:
        return math.atan2(math.sin(a), math.cos(a))

    def callback(self, msg: Odometry):
        x = self.low_pass(msg.pose.pose.position.x, self.prev_x, self.alpha_pos)
        y = self.low_pass(msg.pose.pose.position.y, self.prev_y, self.alpha_pos)
        x = self.apply_deadband(x, self.threshold_pos)
        y = self.apply_deadband(y, self.threshold_pos)
        self.prev_x, self.prev_y = x, y

        vx = self.low_pass(msg.twist.twist.linear.x, self.prev_vx, self.alpha_vel)
        vx = self.apply_deadband(vx, self.threshold_lin)
        self.prev_vx = vx

        wz = self.low_pass(msg.twist.twist.angular.z, self.prev_wz, self.alpha_ang)
        wz = self.apply_deadband(wz, self.threshold_ang)
        self.prev_wz = wz

        yaw = self.quat_to_yaw(msg.pose.pose.orientation)
        dyaw = self.apply_deadband(self.normalize_angle(yaw - self.prev_yaw), self.threshold_yaw)
        yaw_f = self.normalize_angle(self.prev_yaw + self.alpha_yaw * dyaw)
        self.prev_yaw = yaw_f

        msg.pose.pose.position.x = round(x, 4)
        msg.pose.pose.position.y = round(y, 4)
        msg.pose.pose.orientation = self.yaw_to_quat(yaw_f)
        msg.twist.twist.linear.x = round(vx, 4)
        msg.twist.twist.angular.z = round(wz, 4)

        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = OdomFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
