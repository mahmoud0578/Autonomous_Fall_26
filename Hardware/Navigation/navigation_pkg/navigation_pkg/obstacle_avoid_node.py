#!/usr/bin/env python3
"""
MCT443s Task 2 Sensor-Triggered Obstacle Avoidance & Lane Switching Node.

Complies with Sections 4.2, 7.2, & 8:
  - 100% sensor-triggered via /obstacle_detected (zero hardcoded obstacle distances/timers).
  - Always starts in the RIGHT lane (Obstacle 1 -> RIGHT to LEFT, Obstacle 2 -> LEFT to RIGHT).
  - Default 45 deg diagonal crossing reduces tape-touch risk inside 40 cm lanes (tunable).
  - Includes post-maneuver cooldown so the same obstacle cannot re-trigger a switch.
  - Publishes /active_lane ('RIGHT'/'LEFT'), /obstacle_avoidance (Bool), and /target_pose (Pose2D).
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Pose2D, Twist
from std_msgs.msg import Bool, Float32, String


def get_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class MotionSequence(Node):
    def __init__(self):
        super().__init__('motion_sequence_node')

        self.declare_parameter('auto_start', False)
        self.declare_parameter('lane_shift_dist', 0.40)  # Exact 40 cm center-to-center lane spacing
        self.declare_parameter('turn_angle_deg', 45.0)   # Diagonal switch avoids tape clipping in 40 cm lane
        self.declare_parameter('stop_pause_sec', 0.30)   # Dead-stop before backing up / pivoting
        self.declare_parameter('backup_dist', 0.20)      # Straight reverse (~22 cm w/ coast) clears 40 cm bumper for pure spin
        self.declare_parameter('backup_speed', 0.045)    # Smooth ~207 PWM straight reverse (both sides always negative)
        self.declare_parameter('pass_dist', 0.0)         # Hand back to camera lane-follower immediately once straight
        self.declare_parameter('cooldown_sec', 2.2)      # Prevent double-triggering on same obstacle

        self.start = bool(self.get_parameter('auto_start').value)
        self.lane_shift_dist = float(self.get_parameter('lane_shift_dist').value)
        self.turn_angle = math.radians(float(self.get_parameter('turn_angle_deg').value))
        self.stop_pause_sec = float(self.get_parameter('stop_pause_sec').value)
        self.backup_dist = float(self.get_parameter('backup_dist').value)
        self.backup_speed = float(self.get_parameter('backup_speed').value)
        self.pass_dist = float(self.get_parameter('pass_dist').value)
        self.cooldown_sec = float(self.get_parameter('cooldown_sec').value)

        estop_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(Bool, '/obstacle_detected', self.obs_callback, 10)
        self.create_subscription(Float32, '/obstacle_distance', self.obs_dist_callback, 10)
        self.create_subscription(Float32, '/lane/offset', self.lane_offset_callback, 10)
        self.create_subscription(Bool, '/goal_reached', self.status_callback, 10)
        self.create_subscription(String, '/gui_command', self.start_stop_callback, 10)
        self.create_subscription(String, '/amr/command', self.start_stop_callback, 10)
        self.create_subscription(Bool, '/amr/estop', self.estop_callback, estop_qos)

        self.estop = False

        self.target_pub = self.create_publisher(Pose2D, '/target_pose', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.obs_avoid_pub = self.create_publisher(Bool, '/obstacle_avoidance', 10)
        self.lane_pub = self.create_publisher(String, '/active_lane', 10)

        self.pose = None
        self.yaw = 0.0
        self.clean_road_yaw = None
        self.road_yaw = 0.0
        self.turn_yaw = 0.0
        self.lane_offset = 0.0
        self.obstacle_dist = math.inf

        self.obstacle_detected = False
        self.pid_goal_reached = True
        self.cooldown_until = None
        self.stop_until = None
        self.backup_start_x = 0.0
        self.backup_start_y = 0.0
        self.backup_deadline = None

        self.state = 0
        self.right_lane = True  # Task 2 always starts in the RIGHT lane

        self.timer = self.create_timer(0.05, self.sequence_loop)  # 20 Hz for crisp stop & backup
        self.get_logger().info(
            f'Task 2 Obstacle Avoidance started (lane_shift={self.lane_shift_dist:.2f} m, '
            f'turn={math.degrees(self.turn_angle):.1f} deg, backup={self.backup_dist:.2f} m, auto_start={self.start})'
        )

    def _disarm(self):
        self.start = False
        self.state = 0
        self.right_lane = True
        self.pid_goal_reached = True
        self.cooldown_until = None
        self.stop_until = None
        self.clean_road_yaw = None
        self.obs_avoid_pub.publish(Bool(data=False))

    def estop_callback(self, msg):
        self.estop = bool(msg.data)
        if self.estop:
            self._disarm()
            self.cmd_pub.publish(Twist())
            self.get_logger().warn('Obstacle avoidance halted by EMERGENCY STOP.')

    def start_stop_callback(self, msg):
        command = msg.data.strip().lower()
        if command in ('auto', 'start_task2'):
            if self.estop:
                self.get_logger().warn(f'Ignoring "{command}" while EMERGENCY STOP is active.')
                return
            self.get_logger().info('Obstacle avoidance armed (starting in RIGHT lane).')
            self.start = True
            self.state = 0
            self.right_lane = True
            self.pid_goal_reached = True
            self.cooldown_until = None
            self.stop_until = None
            self.clean_road_yaw = self.yaw if self.pose is not None else None
        elif command in ('stop', 'start_task1'):
            self.get_logger().info(f'Obstacle avoidance disarmed ({command}).')
            self._disarm()
        else:
            self.get_logger().warn(f'Unknown command: {msg.data}')

    def odom_callback(self, msg):
        self.pose = msg.pose.pose
        self.yaw = get_yaw(self.pose.orientation)

    def obs_callback(self, msg):
        self.obstacle_detected = msg.data
        if self.obstacle_detected and self.start and not self.estop and self.state == 0:
            now = self.get_clock().now()
            if self.cooldown_until is None or now >= self.cooldown_until:
                # Zero-latency dead-stop immediately on ToF hit
                self.obs_avoid_pub.publish(Bool(data=True))
                self.cmd_pub.publish(Twist())

    def obs_dist_callback(self, msg):
        self.obstacle_dist = float(msg.data) if math.isfinite(msg.data) else math.inf

    def lane_offset_callback(self, msg):
        if math.isfinite(msg.data):
            self.lane_offset = float(msg.data)

    def status_callback(self, msg):
        self.pid_goal_reached = msg.data

    def publish_target(self, x, y, yaw):
        target = Pose2D()
        target.x = x
        target.y = y
        target.theta = normalize_angle(yaw)
        self.target_pub.publish(target)
        self.pid_goal_reached = False
        self.get_logger().info(
            f'Sent PID Target: X={x:.2f}, Y={y:.2f}, Yaw={math.degrees(target.theta):.1f} deg'
        )

    def sequence_loop(self):
        lane_name = 'RIGHT' if self.right_lane else 'LEFT'
        self.lane_pub.publish(String(data=lane_name))

        if self.pose is None or not self.start or self.estop:
            self.obs_avoid_pub.publish(Bool(data=False))
            return

        now = self.get_clock().now()
        is_avoiding = (self.state != 0)
        self.obs_avoid_pub.publish(Bool(data=is_avoiding))

        # 0 -> Wait for sensor-triggered obstacle (respecting post-switch cooldown)
        if self.state == 0:
            # Track clean straight road heading while centered and clear of obstacle
            if self.clean_road_yaw is None:
                self.clean_road_yaw = self.yaw
            elif abs(self.lane_offset) < 0.04 and not self.obstacle_detected:
                diff = normalize_angle(self.yaw - self.clean_road_yaw)
                self.clean_road_yaw = normalize_angle(self.clean_road_yaw + 0.04 * diff)

            if self.cooldown_until is not None and now < self.cooldown_until:
                return
            if self.obstacle_detected:
                self.road_yaw = self.clean_road_yaw if self.clean_road_yaw is not None else self.yaw
                direction = 1.0 if self.right_lane else -1.0  # +1: RIGHT->LEFT, -1: LEFT->RIGHT
                self.turn_yaw = normalize_angle(self.road_yaw + direction * self.turn_angle)
                self.stop_until = now + rclpy.duration.Duration(seconds=self.stop_pause_sec)
                self.state = 10
                self.obs_avoid_pub.publish(Bool(data=True))
                self.cmd_pub.publish(Twist())
                target_lane = 'LEFT' if self.right_lane else 'RIGHT'
                self.get_logger().warn(
                    f'Obstacle detected! Dead-stop & switching {lane_name} -> {target_lane} '
                    f'(clean road_yaw={math.degrees(self.road_yaw):.1f} deg).'
                )

        # 10 -> Full dead-stop before backing up / turning
        elif self.state == 10:
            self.cmd_pub.publish(Twist())
            if now >= self.stop_until:
                if self.backup_dist > 0.01:
                    self.backup_start_x = self.pose.position.x
                    self.backup_start_y = self.pose.position.y
                    self.backup_deadline = now + rclpy.duration.Duration(seconds=2.2)
                    self.state = 11
                    self.get_logger().info(f'Backing up {self.backup_dist:.2f} m for turn clearance...')
                else:
                    self.pid_goal_reached = True
                    self.state = 1

        # 11 -> Straight reverse backup (gives front turning clearance in front of obstacle)
        elif self.state == 11:
            backed = math.hypot(
                self.pose.position.x - self.backup_start_x,
                self.pose.position.y - self.backup_start_y,
            )
            if backed >= self.backup_dist or now >= self.backup_deadline:
                self.cmd_pub.publish(Twist())
                self.stop_until = now + rclpy.duration.Duration(seconds=0.15)
                self.state = 12
                self.get_logger().info(f'Backup complete ({backed:.2f} m); pivoting into adjacent lane.')
            else:
                cmd = Twist()
                cmd.linear.x = -self.backup_speed
                yaw_err = normalize_angle(self.road_yaw - self.yaw)
                cmd.angular.z = max(-0.20, min(0.20, 0.8 * yaw_err))
                self.cmd_pub.publish(cmd)

        # 12 -> Brief settle after backup before starting 45 deg turn
        elif self.state == 12:
            self.cmd_pub.publish(Twist())
            if now >= self.stop_until:
                self.pid_goal_reached = True
                self.state = 1

        # 1 -> Turn out toward adjacent lane
        elif self.state == 1 and self.pid_goal_reached:
            self.publish_target(self.pose.position.x, self.pose.position.y, self.turn_yaw)
            self.state = 2

        # 2 -> Drive across into adjacent lane center (exact 0.40 m lateral shift)
        elif self.state == 2 and self.pid_goal_reached:
            cross_dist = self.lane_shift_dist / max(0.25, math.sin(self.turn_angle))
            target_x = self.pose.position.x + cross_dist * math.cos(self.turn_yaw)
            target_y = self.pose.position.y + cross_dist * math.sin(self.turn_yaw)
            self.publish_target(target_x, target_y, self.turn_yaw)
            self.state = 3

        # 3 -> Turn back parallel to original road heading
        elif self.state == 3 and self.pid_goal_reached:
            self.publish_target(self.pose.position.x, self.pose.position.y, self.road_yaw)
            self.state = 4

        # 4 -> Optional blind forward clearance (0.0 m = hand straight back to camera centering!)
        elif self.state == 4 and self.pid_goal_reached:
            if self.pass_dist > 0.02:
                target_x = self.pose.position.x + self.pass_dist * math.cos(self.road_yaw)
                target_y = self.pose.position.y + self.pass_dist * math.sin(self.road_yaw)
                self.publish_target(target_x, target_y, self.road_yaw)
            self.state = 5

        # 5 -> Flip active lane, start cooldown, and resume camera lane following
        elif self.state == 5 and self.pid_goal_reached:
            self.right_lane = not self.right_lane
            self.state = 0
            self.cooldown_until = now + rclpy.duration.Duration(seconds=self.cooldown_sec)
            new_lane = 'RIGHT' if self.right_lane else 'LEFT'
            self.get_logger().info(f'Avoidance complete! Now in {new_lane} lane.')


def main(args=None):
    rclpy.init(args=args)
    node = MotionSequence()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
