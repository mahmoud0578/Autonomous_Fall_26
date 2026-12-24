#!/usr/bin/env python3
"""
MCT443s 2D Differential-Drive Extended Kalman Filter (EKF) Node.

Complies with Sections 3.1, 3.3, & 5.4:
  - State: x = [pos_x, pos_y, yaw]^T
  - Predict: Rear-wheel differential-drive forward kinematics (/encoder_feedback, Int16MultiArray)
             + IMU gyro rate (/imu/data)
  - Update:  IMU orientation yaw (/imu/data)
  - Publishes: /odom (nav_msgs/Odometry) and TF odom -> base_link
"""

import math
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Int16MultiArray
from geometry_msgs.msg import Quaternion, TransformStamped
from tf2_ros import TransformBroadcaster


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_to_quaternion(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


def quaternion_to_yaw(q: Quaternion) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class EKFNode(Node):
    def __init__(self):
        super().__init__('ekf_node')

        self.declare_parameter('wheel_radius', 0.0355)  # 50 mm wheel + effective encoder PPR calibration (2.2/3.0 & 28.6/40.7 cm)
        self.declare_parameter('track_width', 0.20)
        self.declare_parameter('sign_left', 1.0)
        self.declare_parameter('sign_right', 1.0)
        self.declare_parameter('swap_front_encoders', False)  # Verified 1-by-1: [FL, FR, BL, BR]
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('max_dt', 0.1)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('use_imu_yaw', True)
        self.declare_parameter('use_imu_gyro_for_prediction', True)
        self.declare_parameter('gyro_deadband', 0.01)
        self.declare_parameter('q_x', 0.01)
        self.declare_parameter('q_y', 0.01)
        self.declare_parameter('q_yaw', 0.02)
        self.declare_parameter('r_yaw', 0.03)
        self.declare_parameter('zero_velocity_threshold', 0.001)

        self.r = float(self.get_parameter('wheel_radius').value)
        self.track_width = float(self.get_parameter('track_width').value)
        self.sign_left = float(self.get_parameter('sign_left').value)
        self.sign_right = float(self.get_parameter('sign_right').value)
        self.swap_front_encoders = bool(self.get_parameter('swap_front_encoders').value)
        self.publish_rate = float(self.get_parameter('publish_rate').value)
        self.max_dt = float(self.get_parameter('max_dt').value)
        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.publish_tf = bool(self.get_parameter('publish_tf').value)
        self.use_imu_yaw = bool(self.get_parameter('use_imu_yaw').value)
        self.use_imu_gyro_for_prediction = bool(
            self.get_parameter('use_imu_gyro_for_prediction').value
        )
        self.gyro_deadband = float(self.get_parameter('gyro_deadband').value)
        self.zero_velocity_threshold = float(
            self.get_parameter('zero_velocity_threshold').value
        )

        self.x_hat = np.zeros((3, 1), dtype=float)
        self.P = np.diag([0.05, 0.05, 0.1]).astype(float)
        self.Q = np.diag([
            float(self.get_parameter('q_x').value),
            float(self.get_parameter('q_y').value),
            float(self.get_parameter('q_yaw').value),
        ]).astype(float)
        self.R_yaw = np.array([[float(self.get_parameter('r_yaw').value)]], dtype=float)

        self.has_imu = False
        self.imu_yaw = 0.0
        self.imu_yaw_offset = None
        self.imu_wz = 0.0

        self.rl_rpm = 0.0
        self.rr_rpm = 0.0
        self.vx_body = 0.0
        self.wz = 0.0
        self.last_time = None

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Imu, '/imu/data', self.imu_callback, 10)
        self.create_subscription(Int16MultiArray, '/encoder_feedback', self.encoder_callback, qos)

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None
        self.timer = self.create_timer(1.0 / self.publish_rate, self.timer_callback)

        self.get_logger().info(
            f'Differential-Drive EKF node started (r={self.r:.3f} m, track={self.track_width:.3f} m)'
        )

    def imu_callback(self, msg: Imu):
        raw_yaw = quaternion_to_yaw(msg.orientation)
        if self.imu_yaw_offset is None:
            self.imu_yaw_offset = raw_yaw
        self.imu_yaw = normalize_angle(raw_yaw - self.imu_yaw_offset)
        self.imu_wz = msg.angular_velocity.z
        if abs(self.imu_wz) < self.gyro_deadband:
            self.imu_wz = 0.0
        self.has_imu = True

    def encoder_callback(self, msg: Int16MultiArray):
        if len(msg.data) >= 4:
            if self.swap_front_encoders:
                # CH0=physical FR, CH1=physical FL, CH2=physical BL, CH3=physical BR
                self.rl_rpm = 0.5 * (float(msg.data[1]) + float(msg.data[2])) * self.sign_left
                self.rr_rpm = 0.5 * (float(msg.data[0]) + float(msg.data[3])) * self.sign_right
            else:
                # Average front and rear encoders on each side [FL, FR, BL, BR]
                self.rl_rpm = 0.5 * (float(msg.data[0]) + float(msg.data[2])) * self.sign_left
                self.rr_rpm = 0.5 * (float(msg.data[1]) + float(msg.data[3])) * self.sign_right
        elif len(msg.data) >= 2:
            self.rl_rpm = float(msg.data[0]) * self.sign_left
            self.rr_rpm = float(msg.data[1]) * self.sign_right

    def predict(self, dt: float, vx_body: float, wz_input: float):
        x = float(self.x_hat[0, 0])
        y = float(self.x_hat[1, 0])
        yaw = float(self.x_hat[2, 0])

        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)

        self.x_hat[0, 0] = x + cos_yaw * vx_body * dt
        self.x_hat[1, 0] = y + sin_yaw * vx_body * dt
        self.x_hat[2, 0] = normalize_angle(yaw + wz_input * dt)

        F = np.array([
            [1.0, 0.0, -sin_yaw * vx_body * dt],
            [0.0, 1.0,  cos_yaw * vx_body * dt],
            [0.0, 0.0,  1.0],
        ], dtype=float)
        self.P = F @ self.P @ F.T + self.Q

    def update_yaw(self, yaw_meas: float):
        H = np.array([[0.0, 0.0, 1.0]], dtype=float)
        innovation = np.array([[normalize_angle(yaw_meas - float(self.x_hat[2, 0]))]], dtype=float)
        S = H @ self.P @ H.T + self.R_yaw
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x_hat = self.x_hat + K @ innovation
        self.x_hat[2, 0] = normalize_angle(float(self.x_hat[2, 0]))
        self.P = (np.eye(3, dtype=float) - K @ H) @ self.P

    def timer_callback(self):
        now = self.get_clock().now()
        if self.last_time is None:
            self.last_time = now
            return

        dt = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now
        if dt <= 0.0 or dt > self.max_dt:
            return

        w_l = self.rl_rpm * 2.0 * math.pi / 60.0
        w_r = self.rr_rpm * 2.0 * math.pi / 60.0

        vx_body = (self.r / 2.0) * (w_l + w_r)
        wz_enc = (self.r / self.track_width) * (w_r - w_l)

        if abs(vx_body) < self.zero_velocity_threshold:
            vx_body = 0.0
        if abs(wz_enc) < self.zero_velocity_threshold:
            wz_enc = 0.0

        wz_input = self.imu_wz if (self.has_imu and self.use_imu_gyro_for_prediction) else wz_enc
        self.predict(dt, vx_body, wz_input)

        if self.has_imu and self.use_imu_yaw:
            self.update_yaw(self.imu_yaw)

        self.vx_body = vx_body
        self.wz = wz_input
        self.publish_odom(now)

    def publish_odom(self, now):
        x = float(self.x_hat[0, 0])
        y = float(self.x_hat[1, 0])
        yaw = float(self.x_hat[2, 0])
        q = yaw_to_quaternion(yaw)
        stamp = now.to_msg()

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation = q
        odom.twist.twist.linear.x = self.vx_body
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.angular.z = self.wz

        odom.pose.covariance[0] = float(self.P[0, 0])
        odom.pose.covariance[7] = float(self.P[1, 1])
        odom.pose.covariance[35] = float(self.P[2, 2])
        odom.twist.covariance[0] = 0.02
        odom.twist.covariance[35] = 0.03
        self.odom_pub.publish(odom)

        if self.publish_tf and self.tf_broadcaster is not None:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self.odom_frame
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x = x
            tf.transform.translation.y = y
            tf.transform.rotation = q
            self.tf_broadcaster.sendTransform(tf)


def main(args=None):
    rclpy.init(args=args)
    node = EKFNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
