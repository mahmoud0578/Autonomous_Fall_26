#!/usr/bin/env python3
"""
MCT443s Task 1 & Task 2 Camera PID Lane Follower with IMU Heading Stabilization
and Adaptive Speed Control.

Complies with Sections 4.1, 4.2, & 5.5:
  - Camera-based lateral PID control (/lane_detection/lane_info)
  - IMU heading stabilization & tape-dropout hold (/imu/rpy)
  - Adaptive forward speed control (slower on high lateral error, faster when centered)
  - Optional 10 m track finish auto-stop via /odom
  - Cleanly yields /cmd_vel to position_pid_node during Task 2 obstacle avoidance
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry
from std_msgs.msg import String, Bool


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class LineFollower(Node):
    def __init__(self):
        super().__init__('line_follower_node')

        self.declare_parameter('auto_start', False)
        self.declare_parameter('enable_avoidance', True)
        self.declare_parameter('enable_auto_stop', False)
        self.declare_parameter('track_length_m', 10.0)
        self.declare_parameter('cruise_speed', 0.04)     # Tune upward once lane tracking is steady
        self.declare_parameter('min_speed', 0.02)
        self.declare_parameter('blind_speed', 0.02)
        self.declare_parameter('kp_lane', 0.35)
        self.declare_parameter('ki_lane', 0.02)
        self.declare_parameter('kd_lane', 0.08)
        self.declare_parameter('kp_yaw', 0.25)
        self.declare_parameter('kp_yaw_hold', 0.60)
        self.declare_parameter('max_w', 0.50)
        self.declare_parameter('max_blind_time', 2.0)

        self.start = bool(self.get_parameter('auto_start').value)
        self.enable_avoidance = bool(self.get_parameter('enable_avoidance').value)
        self.enable_auto_stop = bool(self.get_parameter('enable_auto_stop').value)
        self.track_length = float(self.get_parameter('track_length_m').value)
        self.cruise_speed = float(self.get_parameter('cruise_speed').value)
        self.min_speed = float(self.get_parameter('min_speed').value)
        self.blind_speed = float(self.get_parameter('blind_speed').value)
        self.kp_lane = float(self.get_parameter('kp_lane').value)
        self.ki_lane = float(self.get_parameter('ki_lane').value)
        self.kd_lane = float(self.get_parameter('kd_lane').value)
        self.kp_yaw = float(self.get_parameter('kp_yaw').value)
        self.kp_yaw_hold = float(self.get_parameter('kp_yaw_hold').value)
        self.max_w = float(self.get_parameter('max_w').value)
        self.max_blind_time = float(self.get_parameter('max_blind_time').value)

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.create_subscription(String, '/gui_command', self.start_stop_callback, 10)
        self.create_subscription(Vector3, '/lane_detection/lane_info', self.lane_callback, 10)
        self.create_subscription(Vector3, '/imu/rpy', self.imu_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(Bool, '/obstacle_detected', self.obstacle_detected_callback, 10)
        self.create_subscription(Bool, '/obstacle_avoidance', self.obstacle_avoidance_callback, 10)

        self.error = 0.0
        self.prev_error = 0.0
        self.integral = 0.0
        self.confidence = 0.0
        self.yaw = 0.0
        self.imu_ready = False
        self.target_yaw = None

        self.start_x = None
        self.distance_traveled = 0.0
        self.finished = False

        self.obstacle_avoidance = False
        self.obstacle_detected = False
        self.was_avoiding = False
        self.lost_lane_start = None
        self.last_tick = self.get_clock().now()

        self.timer = self.create_timer(0.05, self.control_loop)  # 20 Hz
        self.get_logger().info(
            f'PID Line Follower started (auto_start={self.start}, '
            f'avoidance={self.enable_avoidance}, cruise={self.cruise_speed:.2f} m/s)'
        )

    def clamp_w(self, w):
        return max(-self.max_w, min(self.max_w, w))

    def start_stop_callback(self, msg):
        command = msg.data.strip().lower()
        if command == 'auto':
            self.get_logger().info('Starting autonomous lane following.')
            self.start = True
            self.finished = False
            self.start_x = None
            self.distance_traveled = 0.0
            self.integral = 0.0
            self.prev_error = 0.0
            self.lost_lane_start = None
            if self.imu_ready:
                self.target_yaw = self.yaw
        elif command == 'stop':
            self.get_logger().info('Stopping autonomous lane following.')
            self.start = False
            self.target_yaw = None
            self.integral = 0.0
            self.prev_error = 0.0
            self.lost_lane_start = None
            self.pub.publish(Twist())
        else:
            self.get_logger().warn(f'Unknown /gui_command: {msg.data}')

    def imu_callback(self, msg):
        self.yaw = normalize_angle(math.radians(msg.z))
        self.imu_ready = True
        if self.start and self.target_yaw is None:
            self.target_yaw = self.yaw

    def odom_callback(self, msg):
        x = msg.pose.pose.position.x
        if self.start:
            if self.start_x is None:
                self.start_x = x
            self.distance_traveled = abs(x - self.start_x)

    def obstacle_detected_callback(self, msg):
        self.obstacle_detected = msg.data

    def obstacle_avoidance_callback(self, msg):
        self.obstacle_avoidance = msg.data

    def lane_callback(self, msg):
        self.error = msg.x
        self.confidence = msg.y

    def control_loop(self):
        now = self.get_clock().now()
        dt = (now - self.last_tick).nanoseconds / 1e9
        self.last_tick = now
        if dt <= 0.0 or dt > 0.5:
            dt = 0.05

        if not self.start:
            return

        # Optional 10 m finish-line stop
        if self.enable_auto_stop and self.distance_traveled >= self.track_length:
            if not self.finished:
                self.finished = True
                self.get_logger().info(
                    f'10 m track completed! Distance={self.distance_traveled:.2f} m'
                )
            self.pub.publish(Twist())
            return

        # Yield control to position_pid_node during Task 2 obstacle avoidance
        if self.enable_avoidance and (self.obstacle_avoidance or self.obstacle_detected):
            self.was_avoiding = True
            self.integral = 0.0
            return

        if self.was_avoiding:
            self.was_avoiding = False
            self.lost_lane_start = None
            self.integral = 0.0
            self.prev_error = 0.0
            if self.imu_ready:
                self.target_yaw = self.yaw

        cmd = Twist()

        # Normal mode: camera PID lateral control + IMU heading stabilization + adaptive speed
        if self.confidence >= 0.4:
            self.lost_lane_start = None
            err = self.error
            self.integral = max(-0.5, min(0.5, self.integral + err * dt))
            deriv = (err - self.prev_error) / dt
            self.prev_error = err

            wz = -(self.kp_lane * err + self.ki_lane * self.integral + self.kd_lane * deriv)

            if self.imu_ready:
                if self.target_yaw is None:
                    self.target_yaw = self.yaw
                if self.confidence >= 0.9 and abs(err) < 0.15:
                    diff = normalize_angle(self.yaw - self.target_yaw)
                    self.target_yaw = normalize_angle(self.target_yaw + 0.05 * diff)
                yaw_err = normalize_angle(self.target_yaw - self.yaw)
                wz += self.kp_yaw * yaw_err

            speed_scale = max(0.0, 1.0 - 0.7 * abs(err))
            cmd.linear.x = self.min_speed + (self.cruise_speed - self.min_speed) * speed_scale
            cmd.angular.z = self.clamp_w(wz)

        # Brief dropout mode: hold straight on IMU yaw
        else:
            if self.lost_lane_start is None:
                self.lost_lane_start = now
            lost_sec = (now - self.lost_lane_start).nanoseconds / 1e9

            if self.imu_ready and self.target_yaw is not None and lost_sec <= self.max_blind_time:
                yaw_err = normalize_angle(self.target_yaw - self.yaw)
                cmd.linear.x = self.blind_speed
                cmd.angular.z = self.clamp_w(self.kp_yaw_hold * yaw_err)
            else:
                cmd.linear.x = 0.0
                cmd.angular.z = 0.0

        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = LineFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.pub.publish(Twist())
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
