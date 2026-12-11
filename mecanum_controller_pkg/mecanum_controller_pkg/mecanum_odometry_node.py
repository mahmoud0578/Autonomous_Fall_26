#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from std_msgs.msg import Int16MultiArray
from geometry_msgs.msg import Vector3, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


class DiffDriveOdometryNode(Node):
    def __init__(self):
        super().__init__('mecanum_odometry_node')  # Keep node name to match launch/setup

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

        # Measure these on your physical robot (meters)
        self.r = 0.04
        self.track_width = 0.20  # Center-to-center distance between rear left & right wheels

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.yaw_offset = None

        self.last_time = self.get_clock().now()
        self.rl_rpm = 0.0
        self.rr_rpm = 0.0

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.enc_sub = self.create_subscription(
            Int16MultiArray, '/encoder_feedback', self.encoder_callback, qos
        )
        self.imu_sub = self.create_subscription(
            Vector3, '/imu/rpy', self.imu_callback, 10
        )

        self.timer = self.create_timer(0.02, self.update)
        self.get_logger().info('Differential-Drive Odometry Node Started')

    def normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    def imu_callback(self, msg):
        raw_yaw = math.radians(msg.z)
        if self.yaw_offset is None:
            self.yaw_offset = raw_yaw
            self.get_logger().info(f'Yaw offset set to {math.degrees(self.yaw_offset):.2f} deg')
        self.yaw = self.normalize_angle(raw_yaw - self.yaw_offset)

    def encoder_callback(self, msg):
        if len(msg.data) >= 4:
            self.rl_rpm = float(msg.data[2])
            self.rr_rpm = float(msg.data[3])
        elif len(msg.data) >= 2:
            self.rl_rpm = float(msg.data[0])
            self.rr_rpm = float(msg.data[1])

    def rpm_to_rad_s(self, rpm):
        return rpm * 2.0 * math.pi / 60.0

    def update(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now

        if dt <= 0.0 or dt > 0.2:
            return

        w_l = self.rpm_to_rad_s(self.rl_rpm)
        w_r = self.rpm_to_rad_s(self.rr_rpm)

        # Differential-drive forward kinematics (strictly zero lateral velocity)
        vx_body = (self.r / 2.0) * (w_l + w_r)
        vy_body = 0.0
        wz_enc = (self.r / self.track_width) * (w_r - w_l)

        self.x += vx_body * math.cos(self.yaw) * dt
        self.y += vx_body * math.sin(self.yaw) * dt

        qz = math.sin(self.yaw / 2.0)
        qw = math.cos(self.yaw / 2.0)

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.twist.twist.linear.x = vx_body
        odom.twist.twist.linear.y = vy_body
        odom.twist.twist.angular.z = wz_enc

        self.odom_pub.publish(odom)

        tf = TransformStamped()
        tf.header.stamp = now.to_msg()
        tf.header.frame_id = 'odom'
        tf.child_frame_id = 'base_link'
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw

        self.tf_broadcaster.sendTransform(tf)


def main(args=None):
    rclpy.init(args=args)
    node = DiffDriveOdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()