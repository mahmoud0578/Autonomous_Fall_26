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
from geometry_msgs.msg import Pose2D
from std_msgs.msg import Bool, String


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
        self.declare_parameter('pass_dist', 0.0)         # Hand back to camera lane-follower immediately once straight
        self.declare_parameter('cooldown_sec', 2.5)      # Prevent double-triggering on same obstacle

        self.start = bool(self.get_parameter('auto_start').value)
        self.lane_shift_dist = float(self.get_parameter('lane_shift_dist').value)
        self.turn_angle = math.radians(float(self.get_parameter('turn_angle_deg').value))
        self.pass_dist = float(self.get_parameter('pass_dist').value)
        self.cooldown_sec = float(self.get_parameter('cooldown_sec').value)

        estop_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(Bool, '/obstacle_detected', self.obs_callback, 10)
        self.create_subscription(Bool, '/goal_reached', self.status_callback, 10)
        self.create_subscription(String, '/gui_command', self.start_stop_callback, 10)
        self.create_subscription(String, '/amr/command', self.start_stop_callback, 10)
        self.create_subscription(Bool, '/amr/estop', self.estop_callback, estop_qos)

        self.estop = False

        self.target_pub = self.create_publisher(Pose2D, '/target_pose', 10)
        self.obs_avoid_pub = self.create_publisher(Bool, '/obstacle_avoidance', 10)
        self.lane_pub = self.create_publisher(String, '/active_lane', 10)

        self.pose = None
        self.yaw = 0.0
        self.road_yaw = 0.0
        self.turn_yaw = 0.0

        self.obstacle_detected = False
        self.pid_goal_reached = True
        self.cooldown_until = None

        self.state = 0
        self.right_lane = True  # Task 2 always starts in the RIGHT lane

        self.timer = self.create_timer(0.1, self.sequence_loop)
        self.get_logger().info(
            f'Task 2 Obstacle Avoidance started (lane_shift={self.lane_shift_dist:.2f} m, '
            f'turn={math.degrees(self.turn_angle):.1f} deg, auto_start={self.start})'
        )

    def _disarm(self):
        self.start = False
        self.state = 0
        self.right_lane = True
        self.pid_goal_reached = True
        self.cooldown_until = None
        self.obs_avoid_pub.publish(Bool(data=False))

    def estop_callback(self, msg):
        self.estop = bool(msg.data)
        if self.estop:
            self._disarm()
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
            if self.cooldown_until is not None and now < self.cooldown_until:
                return
            if self.obstacle_detected:
                self.road_yaw = self.yaw
                direction = 1.0 if self.right_lane else -1.0  # +1: RIGHT->LEFT, -1: LEFT->RIGHT
                self.turn_yaw = normalize_angle(self.road_yaw + direction * self.turn_angle)
                self.state = 1
                self.obs_avoid_pub.publish(Bool(data=True))
                target_lane = 'LEFT' if self.right_lane else 'RIGHT'
                self.get_logger().warn(
                    f'Obstacle detected! Switching {lane_name} -> {target_lane} lane.'
                )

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
