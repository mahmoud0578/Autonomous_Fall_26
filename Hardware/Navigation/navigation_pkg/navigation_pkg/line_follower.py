#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Vector3
from std_msgs.msg import String, Bool


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class LineFollower(Node):

    def __init__(self):
        super().__init__('line_follower_node')

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.start_stop_sub = self.create_subscription(
            String, '/gui_command', self.start_stop_callback, 10
        )
        self.lane_info_sub = self.create_subscription(
            Vector3, '/lane_detection/lane_info', self.lane_callback, 10
        )
        self.imu_sub = self.create_subscription(
            Vector3, '/imu/rpy', self.imu_callback, 10
        )
        self.obstacle_detected_sub = self.create_subscription(
            Bool, '/obstacle_detected', self.obstacle_detected_callback, 10
        )
        self.obstacle_avoidance_sub = self.create_subscription(
            Bool, '/obstacle_avoidance', self.obstacle_avoidance_callback, 10
        )

        # --- TUNABLE PARAMETERS ---
        # Kept at 0.02 to match your current controller scaling; increase slowly
        # (e.g. 0.04 -> 0.07) once lane tracking is steady.
        self.cruise_speed = 0.02
        self.blind_speed = 0.02       # Speed while holding straight on IMU alone
        self.kp_lane = 0.30           # Camera lateral steering gain
        self.kp_yaw = 0.25            # IMU heading stabilization gain (while seeing lane)
        self.kp_yaw_hold = 0.60       # IMU heading hold gain (when tape drops out)
        self.max_w = 0.50             # Clamp max angular speed (rad/s)
        self.max_blind_time = 2.0     # Stop if tape stays lost longer than 2.0 s

        # --- STATE ---
        self.error = 0.0
        self.confidence = 0.0
        self.yaw = 0.0
        self.imu_ready = False
        self.target_yaw = None

        self.start = False
        self.obstacle_avoidance = False
        self.obstacle_detected = False
        self.was_avoiding = False
        self.lost_lane_start = None

        self.timer = self.create_timer(0.05, self.control_loop)  # 20 Hz
        self.get_logger().info('Line follower with IMU heading stabilization started.')

    def clamp_w(self, w):
        return max(-self.max_w, min(self.max_w, w))

    def start_stop_callback(self, msg):
        try:
            command = msg.data.strip().lower()
            if command == 'auto':
                self.get_logger().info('Starting line following.')
                self.start = True
                self.lost_lane_start = None
                if self.imu_ready:
                    self.target_yaw = self.yaw
            elif command == 'stop':
                self.get_logger().info('Stopping line following.')
                self.start = False
                self.target_yaw = None
                self.lost_lane_start = None
                self.pub.publish(Twist())
            else:
                self.get_logger().warn(f'Unknown command received: {msg.data}')
        except Exception as e:
            self.get_logger().error(f'Error in start_stop_callback: {e}')

    def imu_callback(self, msg):
        # /imu/rpy publishes yaw in degrees in msg.z
        self.yaw = normalize_angle(math.radians(msg.z))
        self.imu_ready = True

    def obstacle_detected_callback(self, msg):
        self.obstacle_detected = msg.data

    def obstacle_avoidance_callback(self, msg):
        self.obstacle_avoidance = msg.data

    def lane_callback(self, msg):
        self.error = msg.x
        self.confidence = msg.y

    def control_loop(self):
        # 1. Yield control to position_pid_node during obstacle avoidance
        if self.obstacle_avoidance or self.obstacle_detected:
            self.was_avoiding = True
            return

        # Refresh target heading right after finishing a lane switch
        if self.was_avoiding:
            self.was_avoiding = False
            self.lost_lane_start = None
            if self.imu_ready:
                self.target_yaw = self.yaw

        if not self.start:
            return

        cmd = Twist()

        # 2. Normal mode: camera sees the lane + IMU stabilizes heading
        if self.confidence > 0.4:
            self.lost_lane_start = None
            wz = -self.kp_lane * self.error

            if self.imu_ready:
                if self.target_yaw is None:
                    self.target_yaw = self.yaw

                # Gently align target_yaw when well-centered so minor startup
                # crookedness doesn't fight the camera
                if self.confidence >= 0.9 and abs(self.error) < 0.15:
                    diff = normalize_angle(self.yaw - self.target_yaw)
                    self.target_yaw = normalize_angle(self.target_yaw + 0.05 * diff)

                yaw_err = normalize_angle(self.target_yaw - self.yaw)
                wz += self.kp_yaw * yaw_err

            cmd.linear.x = self.cruise_speed
            cmd.angular.z = self.clamp_w(wz)

        # 3. Dropout mode: tape briefly lost -> drive straight on IMU heading
        else:
            now = self.get_clock().now()
            if self.lost_lane_start is None:
                self.lost_lane_start = now

            lost_sec = (now - self.lost_lane_start).nanoseconds / 1e9

            if self.imu_ready and self.target_yaw is not None and lost_sec <= self.max_blind_time:
                yaw_err = normalize_angle(self.target_yaw - self.yaw)
                cmd.linear.x = self.blind_speed
                cmd.angular.z = self.clamp_w(self.kp_yaw_hold * yaw_err)
            else:
                # Failsafe: stop if tape stays missing longer than max_blind_time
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
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
    