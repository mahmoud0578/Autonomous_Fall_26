#!/usr/bin/env python3
"""
MCT443s Differential-Drive IMU + Wheel-Encoder Odometry Node.

Complies with Sections 3.3 & 5.4: fuses rear-wheel encoder RPMs (/encoder_feedback)
with MPU6050 IMU heading (/imu/rpy) to publish /odom and TF odom -> base_link.
"""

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
        super().__init__('mecanum_odometry_node')

        self.declare_parameter('wheel_radius', 0.0355)  # 50 mm wheel + effective encoder PPR calibration
        self.declare_parameter('track_width', 0.20)
        self.declare_parameter('sign_left', 1.0)
        self.declare_parameter('sign_right', 1.0)
        self.declare_parameter('swap_front_encoders', False)  # Verified 1-by-1: [FL, FR, BL, BR]

        self.r = float(self.get_parameter('wheel_radius').value)
        self.track_width = float(self.get_parameter('track_width').value)
        self.sign_left = float(self.get_parameter('sign_left').value)
        self.sign_right = float(self.get_parameter('sign_right').value)
        self.swap_front_encoders = bool(self.get_parameter('swap_front_encoders').value)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.yaw_offset = None
        self.imu_ready = False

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
        self.get_logger().info(
            f'Differential-Drive Odometry Node Started '
            f'(r={self.r:.3f} m, track={self.track_width:.3f} m)'
        )

    def normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    def imu_callback(self, msg):
        raw_yaw = math.radians(msg.z)
        if self.yaw_offset is None:
            self.yaw_offset = raw_yaw
            self.get_logger().info(f'Yaw offset set to {math.degrees(self.yaw_offset):.2f} deg')
        self.yaw = self.normalize_angle(raw_yaw - self.yaw_offset)
        self.imu_ready = True

    def encoder_callback(self, msg):
        if len(msg.data) >= 4:
            if self.swap_front_encoders:
                self.rl_rpm = 0.5 * (float(msg.data[1]) + float(msg.data[2])) * self.sign_left
                self.rr_rpm = 0.5 * (float(msg.data[0]) + float(msg.data[3])) * self.sign_right
            else:
                self.rl_rpm = 0.5 * (float(msg.data[0]) + float(msg.data[2])) * self.sign_left
                self.rr_rpm = 0.5 * (float(msg.data[1]) + float(msg.data[3])) * self.sign_right
        elif len(msg.data) >= 2:
            self.rl_rpm = float(msg.data[0]) * self.sign_left
            self.rr_rpm = float(msg.data[1]) * self.sign_right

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

        vx_body = (self.r / 2.0) * (w_l + w_r)
        vy_body = 0.0
        wz_enc = (self.r / self.track_width) * (w_r - w_l)

        if not self.imu_ready:
            self.yaw = self.normalize_angle(self.yaw + wz_enc * dt)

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
