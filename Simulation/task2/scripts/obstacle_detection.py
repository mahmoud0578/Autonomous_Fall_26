#!/usr/bin/env python3

import math
import rclpy

from rclpy.node import Node
from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Bool


class ObstacleAvoidanceNode(Node):

    def __init__(self):
        super().__init__('obstacle_avoidance_node')

        self.cmd_pub = self.create_publisher(
            TwistStamped,
            '/diff_drive_controller/cmd_vel',
            10
        )

        self.avoidance_pub = self.create_publisher(
            Bool,
            '/avoidance_active',
            10
        )

        self.create_subscription(
            LaserScan,
            '/tof_front_left',
            self.tof_left_cb,
            10
        )

        self.create_subscription(
            LaserScan,
            '/tof_front_center',
            self.tof_center_cb,
            10
        )

        self.create_subscription(
            LaserScan,
            '/tof_front_right',
            self.tof_right_cb,
            10
        )

        self.create_subscription(
            Odometry,
            '/diff_drive_controller/odom',
            self.odom_cb,
            10
        )

        self.create_subscription(
            Imu,
            '/imu',
            self.imu_cb,
            10
        )

        self.timer = self.create_timer(0.05, self.control_loop)

        self.tof_left = math.inf
        self.tof_center = math.inf
        self.tof_right = math.inf

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.original_yaw = 0.0

        # The robot starts in the RIGHT lane
        self.current_lane = 'RIGHT'

        self.obstacle_threshold = 0.80

        self.state = 'FOLLOW'

        self.target_yaw = 0.0

        self.go_start_x = 0.0
        self.go_start_y = 0.0
        self.go_distance = 0.50

        self.kp_yaw = 1.8
        self.max_angular_speed = 0.6
        self.yaw_tolerance = 0.05

        self.go_speed = 0.10

        self.cooldown_counter = 0
        self.cooldown_limit = 30

        self.get_logger().info('Obstacle avoidance node started')

    def get_range(self, msg):
        if len(msg.ranges) == 0:
            return math.inf

        r = msg.ranges[0]

        if math.isinf(r) or math.isnan(r):
            return math.inf

        return r

    def tof_left_cb(self, msg):
        self.tof_left = self.get_range(msg)

    def tof_center_cb(self, msg):
        self.tof_center = self.get_range(msg)

    def tof_right_cb(self, msg):
        self.tof_right = self.get_range(msg)

    def odom_cb(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

    def imu_cb(self, msg):
        q = msg.orientation

        siny_cosp = 2.0 * (
            q.w * q.z + q.x * q.y
        )

        cosy_cosp = 1.0 - 2.0 * (
            q.y * q.y + q.z * q.z
        )

        self.yaw = math.atan2(siny_cosp, cosy_cosp)

    def obstacle_detected(self):
        min_range = min(
            self.tof_left,
            self.tof_center,
            self.tof_right
        )

        return min_range < self.obstacle_threshold

    def wrap_angle(self, angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi

        while angle < -math.pi:
            angle += 2.0 * math.pi

        return angle

    def publish_cmd(self, linear_x, angular_z):
        cmd = TwistStamped()

        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_link'

        cmd.twist.linear.x = float(linear_x)
        cmd.twist.angular.z = float(angular_z)

        self.cmd_pub.publish(cmd)

    def publish_avoidance(self, active):
        msg = Bool()
        msg.data = active
        self.avoidance_pub.publish(msg)

    def control_loop(self):

        if self.state == 'FOLLOW':
            self.publish_avoidance(False)

            if self.cooldown_counter > 0:
                self.cooldown_counter -= 1
                return

            if self.obstacle_detected():
                self.publish_avoidance(True)
                self.publish_cmd(0.0, 0.0)

                self.original_yaw = self.yaw

                if self.current_lane == 'RIGHT':
                    self.target_yaw = self.wrap_angle(
                        self.original_yaw + math.pi / 2.0
                    )

                    self.current_lane = 'LEFT'

                    self.get_logger().warn(
                        'Obstacle detected: switching RIGHT -> LEFT'
                    )

                else:
                    self.target_yaw = self.wrap_angle(
                        self.original_yaw - math.pi / 2.0
                    )

                    self.current_lane = 'RIGHT'

                    self.get_logger().warn(
                        'Obstacle detected: switching LEFT -> RIGHT'
                    )

                self.state = 'TURN_1'

            return

        self.publish_avoidance(True)

        if self.state == 'TURN_1':

            yaw_error = self.wrap_angle(
                self.target_yaw - self.yaw
            )

            if abs(yaw_error) < self.yaw_tolerance:
                self.publish_cmd(0.0, 0.0)

                self.go_start_x = self.x
                self.go_start_y = self.y
                self.go_distance = 0.50

                self.state = 'GO_1'

                self.get_logger().info(
                    'TURN_1 done, driving 0.50 m to next lane'
                )
                return

            angular = self.kp_yaw * yaw_error

            angular = max(
                -self.max_angular_speed,
                min(self.max_angular_speed, angular)
            )

            self.publish_cmd(0.0, angular)
            return

        if self.state == 'GO_1':

            dx = self.x - self.go_start_x
            dy = self.y - self.go_start_y

            distance_moved = math.sqrt(
                dx * dx + dy * dy
            )

            self.get_logger().info(
                f'distance_moved={distance_moved:.2f} / {self.go_distance:.2f}'
            )

            if distance_moved >= self.go_distance:
                self.publish_cmd(0.0, 0.0)

                self.target_yaw = self.original_yaw
                self.state = 'TURN_2'

                self.get_logger().info(
                    'Lane change distance reached, turning forward'
                )
                return

            self.publish_cmd(self.go_speed, 0.0)
            return

        if self.state == 'TURN_2':

            yaw_error = self.wrap_angle(
                self.target_yaw - self.yaw
            )

            if abs(yaw_error) < self.yaw_tolerance:
                self.publish_cmd(0.0, 0.0)

                self.state = 'FOLLOW'
                self.cooldown_counter = self.cooldown_limit

                self.publish_avoidance(False)

                self.get_logger().info(
                    'Avoidance done, lane detection resumed'
                )
                return

            angular = self.kp_yaw * yaw_error

            angular = max(
                -self.max_angular_speed,
                min(self.max_angular_speed, angular)
            )

            self.publish_cmd(0.0, angular)
            return


def main(args=None):
    rclpy.init(args=args)

    node = ObstacleAvoidanceNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()