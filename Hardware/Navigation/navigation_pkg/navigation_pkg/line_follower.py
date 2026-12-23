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
from rclpy.qos import DurabilityPolicy, QoSProfile
from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry
from std_msgs.msg import String, Bool, Float32


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class LineFollower(Node):
    def __init__(self):
        super().__init__('line_follower_node')

        self.declare_parameter('auto_start', False)
        self.declare_parameter('enable_avoidance', True)
        self.declare_parameter('enable_auto_stop', False)
        self.declare_parameter('track_length_m', 10.0)
        self.declare_parameter('cruise_speed', 0.10)     # Full PWM 240 straight without steering clamp deadzone
        self.declare_parameter('min_speed', 0.085)
        self.declare_parameter('task2_cruise_speed', 0.092)  # Bilateral PWM headroom + crisp obstacle stops
        self.declare_parameter('task2_min_speed', 0.080)
        self.declare_parameter('blind_speed', 0.09)
        self.declare_parameter('kp_lane', 4.20)          # Crisp lateral snap-to-center tuned for 180..240 PWM band
        self.declare_parameter('ki_lane', 0.40)          # Cancels left/right mechanical motor trim drift
        self.declare_parameter('kd_lane', 0.30)          # Fresh-frame camera derivative damping
        self.declare_parameter('kp_slope', 15.0)         # Stanley camera-heading alignment (kills S-curve weaving!)
        self.declare_parameter('kp_yaw', 0.00)           # Don't fight camera alignment; IMU holds during dropouts
        self.declare_parameter('kp_yaw_hold', 0.80)
        self.declare_parameter('max_w', 2.60)
        self.declare_parameter('max_blind_time', 2.0)

        self.start = bool(self.get_parameter('auto_start').value)
        self.enable_avoidance = bool(self.get_parameter('enable_avoidance').value)
        self.enable_auto_stop = bool(self.get_parameter('enable_auto_stop').value)
        self.track_length = float(self.get_parameter('track_length_m').value)
        self.cruise_speed = float(self.get_parameter('cruise_speed').value)
        self.min_speed = float(self.get_parameter('min_speed').value)
        self.task2_cruise_speed = float(self.get_parameter('task2_cruise_speed').value)
        self.task2_min_speed = float(self.get_parameter('task2_min_speed').value)
        self.blind_speed = float(self.get_parameter('blind_speed').value)
        self.kp_lane = float(self.get_parameter('kp_lane').value)
        self.ki_lane = float(self.get_parameter('ki_lane').value)
        self.kd_lane = float(self.get_parameter('kd_lane').value)
        self.kp_slope = float(self.get_parameter('kp_slope').value)
        self.kp_yaw = float(self.get_parameter('kp_yaw').value)
        self.kp_yaw_hold = float(self.get_parameter('kp_yaw_hold').value)
        self.max_w = float(self.get_parameter('max_w').value)
        self.max_blind_time = float(self.get_parameter('max_blind_time').value)

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/amr/state', 10)
        self.heading_err_pub = self.create_publisher(Float32, '/lane/heading_error', 10)

        estop_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/gui_command', self.start_stop_callback, 10)
        self.create_subscription(String, '/amr/command', self.start_stop_callback, 10)
        self.create_subscription(Bool, '/amr/estop', self.estop_callback, estop_qos)
        self.create_subscription(Float32, '/amr/track_length', self.track_length_callback, estop_qos)
        self.create_subscription(String, '/active_lane', self.active_lane_callback, 10)
        self.create_subscription(Vector3, '/lane_detection/lane_info', self.lane_callback, 10)
        self.create_subscription(Float32, '/lane/slope_error', self.slope_callback, 10)
        self.create_subscription(Vector3, '/imu/rpy', self.imu_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(Bool, '/obstacle_detected', self.obstacle_detected_callback, 10)
        self.create_subscription(Bool, '/obstacle_avoidance', self.obstacle_avoidance_callback, 10)

        self.estop = False
        self.active_lane = 'RIGHT'
        self.error = 0.0
        self.prev_error = 0.0
        self.err_dot = 0.0
        self.slope_error = 0.0
        self.last_lane_time = None
        self.integral = 0.0
        self.confidence = 0.0
        self.yaw = 0.0
        self.imu_ready = False
        self.idle_ref_yaw = None
        self.target_yaw = None

        self.start_x = None
        self.start_y = None
        self.start_yaw = 0.0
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

    def _begin_run(self):
        self.start = True
        self.finished = False
        self.start_x = None
        self.start_y = None
        self.start_yaw = 0.0
        self.distance_traveled = 0.0
        self.integral = 0.0
        self.prev_error = 0.0
        self.err_dot = 0.0
        self.last_lane_time = None
        self.lost_lane_start = None
        if self.imu_ready:
            self.target_yaw = self.yaw
            self.idle_ref_yaw = self.yaw

    def _stop_run(self):
        self.start = False
        self.finished = False
        self.target_yaw = None
        self.integral = 0.0
        self.prev_error = 0.0
        self.err_dot = 0.0
        self.last_lane_time = None
        self.lost_lane_start = None
        self.pub.publish(Twist())

    def estop_callback(self, msg):
        self.estop = bool(msg.data)
        if self.estop:
            self._stop_run()
            self.state_pub.publish(String(data='ESTOP'))
            self.get_logger().warn('Line follower halted by EMERGENCY STOP.')
        else:
            self.get_logger().info('Emergency stop released; waiting for start command.')

    def active_lane_callback(self, msg):
        lane = msg.data.strip().upper()
        if lane in ('LEFT', 'RIGHT'):
            self.active_lane = lane

    def start_stop_callback(self, msg):
        command = msg.data.strip().lower()
        if command in ('start_task1', 'start_task2', 'auto'):
            if self.estop:
                self.get_logger().warn(f'Ignoring "{command}" while EMERGENCY STOP is active.')
                return
            if command == 'start_task1':
                self.enable_avoidance = False
                self.get_logger().info('Starting Task 1 (lane following only).')
            elif command == 'start_task2':
                self.enable_avoidance = True
                self.get_logger().info('Starting Task 2 (lane following + obstacle avoidance).')
            else:
                self.get_logger().info('Starting autonomous lane following.')
            self._begin_run()
        elif command == 'stop':
            self.get_logger().info('Stopping autonomous lane following.')
            self._stop_run()
        else:
            self.get_logger().warn(f'Unknown command: {msg.data}')

    def imu_callback(self, msg):
        self.yaw = normalize_angle(math.radians(msg.z))
        self.imu_ready = True
        if self.idle_ref_yaw is None:
            self.idle_ref_yaw = self.yaw
        if self.start and self.target_yaw is None:
            self.target_yaw = self.yaw

    def track_length_callback(self, msg):
        val = float(msg.data)
        if math.isfinite(val) and 0.5 <= val <= 50.0:
            self.track_length = val
            self.get_logger().info(f'Track length updated from GUI: {self.track_length:.2f} m')

    def odom_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        odom_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if self.start:
            if self.start_x is None:
                self.start_x = x
                self.start_y = y
                self.start_yaw = odom_yaw
            dx = x - self.start_x
            dy = y - self.start_y
            self.distance_traveled = max(0.0, dx * math.cos(self.start_yaw) + dy * math.sin(self.start_yaw))

    def obstacle_detected_callback(self, msg):
        self.obstacle_detected = msg.data

    def obstacle_avoidance_callback(self, msg):
        self.obstacle_avoidance = msg.data

    def lane_callback(self, msg):
        now = self.get_clock().now()
        new_err = float(msg.x)
        new_conf = float(msg.y)
        if new_conf >= 0.4 and self.last_lane_time is not None:
            dt_cam = (now - self.last_lane_time).nanoseconds / 1e9
            if 0.02 <= dt_cam <= 0.4:
                raw_dot = (new_err - self.error) / dt_cam
                # Smooth fresh-frame derivative (avoids zero-hold artifacts between 10 Hz frames)
                self.err_dot = 0.6 * self.err_dot + 0.4 * max(-4.0, min(4.0, raw_dot))
            else:
                self.err_dot = 0.0
        elif new_conf < 0.4:
            self.err_dot = 0.0
        self.prev_error = self.error
        self.error = new_err
        self.confidence = new_conf
        if new_conf >= 0.4:
            self.last_lane_time = now

    def slope_callback(self, msg):
        if math.isfinite(msg.data):
            self.slope_error = float(msg.data)

    def control_loop(self):
        now = self.get_clock().now()
        dt = (now - self.last_tick).nanoseconds / 1e9
        self.last_tick = now
        if dt <= 0.0 or dt > 0.5:
            dt = 0.05

        if self.imu_ready:
            ref_yaw = self.target_yaw if self.target_yaw is not None else self.idle_ref_yaw
            if ref_yaw is not None:
                # + = robot points left of road heading
                heading_err = normalize_angle(self.yaw - ref_yaw)
                self.heading_err_pub.publish(Float32(data=float(heading_err)))

        if self.estop:
            self.state_pub.publish(String(data='ESTOP'))
            return

        if not self.start:
            self.state_pub.publish(String(data='IDLE'))
            return

        # Optional 10 m finish-line stop
        if self.enable_auto_stop and self.distance_traveled >= self.track_length:
            if not self.finished:
                self.finished = True
                self.get_logger().info(
                    f'Track completed ({self.track_length:.2f} m)! Distance={self.distance_traveled:.2f} m'
                )
            self.state_pub.publish(String(data='FINISHED'))
            self.pub.publish(Twist())
            return

        # Yield control to position_pid_node only while obstacle_avoid_node is actively maneuvering
        if self.enable_avoidance and self.obstacle_avoidance:
            switch_state = 'SWITCH_LEFT' if self.active_lane == 'RIGHT' else 'SWITCH_RIGHT'
            self.state_pub.publish(String(data=switch_state))
            self.was_avoiding = True
            self.integral = 0.0
            return

        self.state_pub.publish(String(data='LANE_FOLLOWING'))

        if self.was_avoiding:
            self.was_avoiding = False
            self.lost_lane_start = None
            self.integral = 0.0
            self.prev_error = 0.0
            self.err_dot = 0.0
            self.last_lane_time = None
            if self.imu_ready:
                self.target_yaw = self.yaw

        cmd = Twist()

        # Normal mode: camera PID lateral control + IMU heading stabilization + adaptive speed
        if self.confidence >= 0.4:
            self.lost_lane_start = None
            err = self.error
            self.integral = max(-0.35, min(0.35, self.integral + err * dt))

            # Stanley lateral + camera-heading alignment + fresh-frame derivative + drift trim
            wz = -(
                self.kp_lane * err
                + self.ki_lane * self.integral
                + self.kd_lane * self.err_dot
                + self.kp_slope * self.slope_error
            )

            if self.imu_ready:
                if self.target_yaw is None:
                    self.target_yaw = self.yaw
                if self.confidence >= 0.9 and abs(err) < 0.15:
                    diff = normalize_angle(self.yaw - self.target_yaw)
                    self.target_yaw = normalize_angle(self.target_yaw + 0.05 * diff)
                yaw_err = normalize_angle(self.target_yaw - self.yaw)
                wz += self.kp_yaw * yaw_err

            speed_scale = max(0.0, 1.0 - 0.35 * abs(err))
            v_hi = self.task2_cruise_speed if self.enable_avoidance else self.cruise_speed
            v_lo = self.task2_min_speed if self.enable_avoidance else self.min_speed
            cmd.linear.x = v_lo + (v_hi - v_lo) * speed_scale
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
