#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float32
from geometry_msgs.msg import TwistStamped

import time


class MotionController(Node):

    def __init__(self):

        super().__init__('motion_controller')

        self.error_sub = self.create_subscription(
            Float32,
            '/lane_error',
            self.error_callback,
            10
        )

        self.cmd_pub = self.create_publisher(
            TwistStamped,
            '/diff_drive_controller/cmd_vel',
            10
        )

        # PID gains
        self.kp = 0.0015
        self.ki = 0.00001
        self.kd = 0.0008

        # Deadband
        self.deadband = 15

        # PID state variables
        self.previous_error = 0.0
        self.integral = 0.0
        self.previous_time = time.time()

        self.get_logger().info(
            'Motion controller started'
        )

    def error_callback(self, msg):

        error = msg.data

        current_time = time.time()

        dt = current_time - self.previous_time

        if dt <= 0.0:
            return

        # Ignore tiny errors
        if abs(error) < self.deadband:
            error = 0.0

        # Integral term
        self.integral += error * dt

        # Prevent integral windup
        self.integral = max(
            min(self.integral, 1000),
            -1000
        )

        # Derivative term
        derivative = (
            error - self.previous_error
        ) / dt

        # PID output
        steering = -(
            self.kp * error +
            self.ki * self.integral +
            self.kd * derivative
        )

        # Clamp steering
        steering = max(
            min(steering, 0.4),
            -0.4
        )

        # Save values
        self.previous_error = error
        self.previous_time = current_time

        # Velocity command
        cmd = TwistStamped()

        cmd.twist.linear.x = 0.35
        cmd.twist.angular.z = steering

        self.cmd_pub.publish(cmd)

        self.get_logger().info(
            f'Error: {error:.2f}, '
            f'Steering: {steering:.3f}'
        )


def main(args=None):

    rclpy.init(args=args)

    node = MotionController()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()