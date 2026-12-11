#!/usr/bin/env python3
"""
MCT443s Motion Controller Node (PID Lateral Control + IMU Heading Stabilization + Finish Stop).

Sole publisher to /diff_drive_controller/cmd_vel so lane following and obstacle avoidance
never fight over actuator commands.

Subscribes:
  /lane_detection/lane_info (geometry_msgs/Vector3)
  /imu                      (sensor_msgs/Imu)
  /odometry/filtered        (nav_msgs/Odometry)
  /avoidance_active         (std_msgs/Bool)
  /avoidance_cmd_vel        (geometry_msgs/Twist)
Publishes:
  /diff_drive_controller/cmd_vel (geometry_msgs/TwistStamped)
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped, Vector3
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool


def normalize_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def quat_to_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class MotionControllerNode(Node):
    def __init__(self):
        super().__init__('motion_controller_node')

        self.declare_parameter('track_length_m', 10.0)
        self.declare_parameter('cruise_speed', 0.45)
        self.declare_parameter('min_speed', 0.18)
        self.declare_parameter('kp_lane', 1.15)
        self.declare_parameter('ki_lane', 0.05)
        self.declare_parameter('kd_lane', 0.25)
        self.declare_parameter('kp_yaw', 0.60)
        self.declare_parameter('kp_yaw_hold', 1.20)
        self.declare_parameter('max_angular_speed', 0.90)
        self.declare_parameter('max_blind_time', 1.5)

        self.track_length = float(self.get_parameter('track_length_m').value)
        self.cruise_speed = float(self.get_parameter('cruise_speed').value)
        self.min_speed = float(self.get_parameter('min_speed').value)
        self.kp_lane = float(self.get_parameter('kp_lane').value)
        self.ki_lane = float(self.get_parameter('ki_lane').value)
        self.kd_lane = float(self.get_parameter('kd_lane').value)
        self.kp_yaw = float(self.get_parameter('kp_yaw').value)
        self.kp_yaw_hold = float(self.get_parameter('kp_yaw_hold').value)
        self.max_w = float(self.get_parameter('max_angular_speed').value)
        self.max_blind_time = float(self.get_parameter('max_blind_time').value)

        self.create_subscription(Vector3, '/lane_detection/lane_info', self.lane_cb, 10)
        self.create_subscription(Imu, '/imu', self.imu_cb, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self.odom_cb, 10)
        self.create_subscription(Bool, '/avoidance_active', self.avoid_active_cb, 10)
        self.create_subscription(Twist, '/avoidance_cmd_vel', self.avoid_cmd_cb, 10)

        self.cmd_pub = self.create_publisher(TwistStamped, '/diff_drive_controller/cmd_vel', 10)

        self.lane_error = 0.0
        self.lane_conf = 0.0
        self.prev_error = 0.0
        self.integral = 0.0

        self.yaw = 0.0
        self.imu_ready = False
        self.target_yaw = None

        self.start_x = None
        self.distance_traveled = 0.0
        self.start_time = None
        self.finished = False

        self.avoidance_active = False
        self.was_avoiding = False
        self.avoid_cmd = Twist()
        self.lost_lane_since = None

        self.last_tick = self.get_clock().now()
        self.timer = self.create_timer(0.05, self.control_loop)  # 20 Hz
        self.get_logger().info(
            f'MotionControllerNode started (track_length={self.track_length:.1f} m, cruise={self.cruise_speed:.2f} m/s)'
        )

    def lane_cb(self, msg: Vector3):
        self.lane_error = msg.x
        self.lane_conf = msg.y

    def imu_cb(self, msg: Imu):
        self.yaw = quat_to_yaw(msg.orientation)
        self.imu_ready = True
        if self.target_yaw is None:
            self.target_yaw = self.yaw

    def odom_cb(self, msg: Odometry):
        x = msg.pose.pose.position.x
        if self.start_x is None:
            self.start_x = x
        self.distance_traveled = abs(x - self.start_x)

    def avoid_active_cb(self, msg: Bool):
        self.avoidance_active = msg.data

    def avoid_cmd_cb(self, msg: Twist):
        self.avoid_cmd = msg

    def publish_twist(self, vx: float, wz: float):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(vx)
        msg.twist.angular.z = float(max(-self.max_w, min(self.max_w, wz)))
        self.cmd_pub.publish(msg)

    def control_loop(self):
        now = self.get_clock().now()
        dt = (now - self.last_tick).nanoseconds / 1e9
        self.last_tick = now
        if dt <= 0.0:
            dt = 0.05

        if self.start_time is None and self.start_x is not None:
            self.start_time = now

        # 1. Stop cleanly at the 10 m finish line
        if self.distance_traveled >= self.track_length:
            if not self.finished:
                self.finished = True
                elapsed = (now - self.start_time).nanoseconds / 1e9 if self.start_time else 0.0
                self.get_logger().info(
                    f'TRACK COMPLETE! Distance={self.distance_traveled:.2f} m | Time={elapsed:.2f} s'
                )
            self.publish_twist(0.0, 0.0)
            return

        # 2. Multiplex obstacle-avoidance commands when Task 2 lane switcher is active
        if self.avoidance_active:
            self.was_avoiding = True
            self.integral = 0.0
            self.publish_twist(self.avoid_cmd.linear.x, self.avoid_cmd.angular.z)
            return

        if self.was_avoiding:
            self.was_avoiding = False
            self.lost_lane_since = None
            self.prev_error = 0.0
            self.integral = 0.0
            if self.imu_ready:
                self.target_yaw = self.yaw

        # 3. Camera Lane-Following PID + IMU Heading Stabilization
        if self.lane_conf >= 0.4:
            self.lost_lane_since = None
            err = self.lane_error

            self.integral = max(-0.5, min(0.5, self.integral + err * dt))
            deriv = (err - self.prev_error) / dt
            self.prev_error = err

            wz = -(self.kp_lane * err + self.ki_lane * self.integral + self.kd_lane * deriv)

            if self.imu_ready and self.target_yaw is not None:
                if self.lane_conf >= 0.9 and abs(err) < 0.12:
                    diff = normalize_angle(self.yaw - self.target_yaw)
                    self.target_yaw = normalize_angle(self.target_yaw + 0.05 * diff)
                yaw_err = normalize_angle(self.target_yaw - self.yaw)
                wz += self.kp_yaw * yaw_err

            # Adaptive speed: slow down smoothly on larger lateral error
            speed_scale = max(0.0, 1.0 - 0.8 * abs(err))
            vx = self.min_speed + (self.cruise_speed - self.min_speed) * speed_scale
            self.publish_twist(vx, wz)
            return

        # 4. Brief Tape Dropout: hold straight heading using IMU
        if self.lost_lane_since is None:
            self.lost_lane_since = now
        blind_sec = (now - self.lost_lane_since).nanoseconds / 1e9

        if self.imu_ready and self.target_yaw is not None and blind_sec <= self.max_blind_time:
            yaw_err = normalize_angle(self.target_yaw - self.yaw)
            self.publish_twist(self.min_speed, self.kp_yaw_hold * yaw_err)
        else:
            self.publish_twist(0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = MotionControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_twist(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
