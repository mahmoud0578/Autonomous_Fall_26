#!/usr/bin/env python3
"""
MCT443s Task 2 Sensor-Triggered Lane Switcher (Closed-Loop Lateral Control).

State Machine:
  FOLLOW     -> waits for /obstacle_detected == True (sensor-triggered)
  TURN_OUT   -> pivots cleanly toward the adjacent lane by +/- switch_angle_deg
  CROSS_LANE -> drives diagonally until perpendicular lateral displacement == lane_width_m
  ALIGN      -> pivots cleanly back to road_yaw (zero lateral overshoot)
  PASS_CLEAR -> drives forward briefly to clear the obstacle before resuming camera lane-following

Subscribes:
  /obstacle_detected (std_msgs/Bool)
  /odometry/filtered (nav_msgs/Odometry)
  /imu               (sensor_msgs/Imu)
Publishes:
  /avoidance_active  (std_msgs/Bool)
  /avoidance_cmd_vel (geometry_msgs/Twist)
  /active_lane       (std_msgs/String)
"""

import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Twist


def normalize_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def quat_to_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class LaneSwitcherNode(Node):
    def __init__(self):
        super().__init__('lane_switcher_node')

        self.declare_parameter('lane_width_m', 0.50)
        self.declare_parameter('switch_angle_deg', 45.0)
        self.declare_parameter('pass_clearance_m', 0.65)
        self.declare_parameter('cross_speed', 0.32)
        self.declare_parameter('pass_speed', 0.38)
        self.declare_parameter('kp_yaw', 2.8)
        self.declare_parameter('max_angular_speed', 1.0)
        self.declare_parameter('yaw_tolerance_deg', 2.5)
        self.declare_parameter('cooldown_sec', 2.5)

        self.lane_width = float(self.get_parameter('lane_width_m').value)
        self.switch_angle = math.radians(float(self.get_parameter('switch_angle_deg').value))
        self.pass_clearance = float(self.get_parameter('pass_clearance_m').value)
        self.cross_speed = float(self.get_parameter('cross_speed').value)
        self.pass_speed = float(self.get_parameter('pass_speed').value)
        self.kp_yaw = float(self.get_parameter('kp_yaw').value)
        self.max_w = float(self.get_parameter('max_angular_speed').value)
        self.yaw_tol = math.radians(float(self.get_parameter('yaw_tolerance_deg').value))
        self.cooldown_sec = float(self.get_parameter('cooldown_sec').value)

        self.create_subscription(Bool, '/obstacle_detected', self.obs_cb, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self.odom_cb, 10)
        self.create_subscription(Imu, '/imu', self.imu_cb, 10)

        self.active_pub = self.create_publisher(Bool, '/avoidance_active', 10)
        self.cmd_pub = self.create_publisher(Twist, '/avoidance_cmd_vel', 10)
        self.lane_pub = self.create_publisher(String, '/active_lane', 10)

        self.x = 0.0
        self.y = 0.0
        self.vx_meas = 0.0
        self.odom_yaw = 0.0
        self.imu_yaw = 0.0
        self.imu_ready = False
        self.obstacle_detected = False

        # Task 2 always starts in the RIGHT lane
        self.current_lane = 'RIGHT'
        self.state = 'FOLLOW'

        self.direction = 1.0  # +1.0 for RIGHT->LEFT, -1.0 for LEFT->RIGHT
        self.road_yaw = 0.0
        self.target_yaw = 0.0
        self.lateral_accum = 0.0
        self.pass_accum = 0.0
        self.last_tick = self.get_clock().now()
        self.cooldown_until = None

        self.timer = self.create_timer(0.05, self.control_loop)  # 20 Hz
        self.get_logger().info(
            f'LaneSwitcherNode started (lane={self.current_lane}, lane_width={self.lane_width:.2f} m, '
            f'angle={math.degrees(self.switch_angle):.1f} deg)'
        )

    def obs_cb(self, msg: Bool):
        self.obstacle_detected = msg.data

    def odom_cb(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.vx_meas = msg.twist.twist.linear.x
        self.odom_yaw = quat_to_yaw(msg.pose.pose.orientation)

    def imu_cb(self, msg: Imu):
        self.imu_yaw = quat_to_yaw(msg.orientation)
        self.imu_ready = True

    @property
    def yaw(self) -> float:
        return self.imu_yaw if self.imu_ready else self.odom_yaw

    def clamp_w(self, w: float) -> float:
        return max(-self.max_w, min(self.max_w, w))

    def publish_cmd(self, vx: float, wz: float):
        cmd = Twist()
        cmd.linear.x = float(vx)
        cmd.angular.z = float(wz)
        self.cmd_pub.publish(cmd)

    def control_loop(self):
        now = self.get_clock().now()
        dt = (now - self.last_tick).nanoseconds / 1e9
        self.last_tick = now
        if dt <= 0.0 or dt > 0.5:
            dt = 0.05

        self.lane_pub.publish(String(data=self.current_lane))

        if self.state == 'FOLLOW':
            self.active_pub.publish(Bool(data=False))

            if self.cooldown_until is not None and now < self.cooldown_until:
                return

            if self.obstacle_detected:
                self.road_yaw = self.yaw
                self.lateral_accum = 0.0
                self.pass_accum = 0.0

                if self.current_lane == 'RIGHT':
                    self.direction = 1.0
                    next_lane = 'LEFT'
                else:
                    self.direction = -1.0
                    next_lane = 'RIGHT'

                self.target_yaw = normalize_angle(self.road_yaw + self.direction * self.switch_angle)
                self.get_logger().warn(
                    f'Obstacle detected! Switching {self.current_lane} -> {next_lane} '
                    f'(target lateral shift = {self.lane_width:.2f} m)'
                )
                self.current_lane = next_lane
                self.state = 'TURN_OUT'
                self.active_pub.publish(Bool(data=True))
                self.publish_cmd(0.0, 0.0)
            return

        # Avoidance is active
        self.active_pub.publish(Bool(data=True))

        if self.state == 'TURN_OUT':
            yaw_err = normalize_angle(self.target_yaw - self.yaw)
            if abs(yaw_err) <= self.yaw_tol:
                self.publish_cmd(0.0, 0.0)
                self.lateral_accum = 0.0
                self.state = 'CROSS_LANE'
                self.get_logger().info('TURN_OUT complete -> crossing to target lane center')
                return
            wz = self.clamp_w(self.kp_yaw * yaw_err)
            self.publish_cmd(0.0, wz)
            return

        if self.state == 'CROSS_LANE':
            heading_offset = abs(normalize_angle(self.yaw - self.road_yaw))
            self.lateral_accum += abs(self.vx_meas) * math.sin(heading_offset) * dt
            remaining = self.lane_width - self.lateral_accum
            if remaining <= 0.015:
                self.publish_cmd(0.0, 0.0)
                self.target_yaw = self.road_yaw
                self.state = 'ALIGN'
                self.get_logger().info(
                    f'CROSS_LANE complete (lateral={self.lateral_accum:.3f} m) -> aligning to road heading'
                )
                return
            vx = self.cross_speed if remaining > 0.10 else max(0.12, self.cross_speed * (remaining / 0.10))
            yaw_err = normalize_angle(self.target_yaw - self.yaw)
            wz = self.clamp_w(self.kp_yaw * yaw_err)
            self.publish_cmd(vx, wz)
            return

        if self.state == 'ALIGN':
            yaw_err = normalize_angle(self.road_yaw - self.yaw)
            if abs(yaw_err) <= self.yaw_tol:
                self.publish_cmd(0.0, 0.0)
                self.pass_accum = 0.0
                self.state = 'PASS_CLEAR'
                self.get_logger().info(f'ALIGN complete -> clearing obstacle ({self.pass_clearance:.2f} m)')
                return
            wz = self.clamp_w(self.kp_yaw * yaw_err)
            self.publish_cmd(0.0, wz)
            return

        if self.state == 'PASS_CLEAR':
            self.pass_accum += abs(self.vx_meas) * dt
            if self.pass_accum >= self.pass_clearance:
                self.state = 'FOLLOW'
                self.cooldown_until = now + rclpy.duration.Duration(seconds=self.cooldown_sec)
                self.active_pub.publish(Bool(data=False))
                self.get_logger().info(f'Lane switch finished -> resuming lane following in {self.current_lane} lane')
                return
            yaw_err = normalize_angle(self.road_yaw - self.yaw)
            wz = self.clamp_w(self.kp_yaw * yaw_err)
            self.publish_cmd(self.pass_speed, wz)


def main(args=None):
    rclpy.init(args=args)
    node = LaneSwitcherNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
