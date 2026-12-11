#!/usr/bin/env python3

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from geometry_msgs.msg import TwistStamped

from cv_bridge import CvBridge


class LaneDetectionNode(Node):

    def __init__(self):

        super().__init__('lane_detection_node')

        self.bridge = CvBridge()

        # Camera subscriber
        self.image_sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10
        )

        # Velocity publisher
        self.cmd_pub = self.create_publisher(
            TwistStamped,
            '/diff_drive_controller/cmd_vel',
            10
        )

        self.create_subscription(
            Odometry,
            '/diff_drive_controller/odom',
            self.odom_cb,
            10
        )

        # PID values
        self.kp = 0.005
        self.kd = 0.002

        self.prev_error = 0.0

        # Speed
        self.base_speed = 0.25
        self.distance = 0.0

        # Recovery
        self.lost_frames = 0
        self.max_lost_frames = 10
        self.last_error = 0.0

        self.get_logger().info(
            'Lane detection node started'
        )

    def odom_cb(self, msg):
        self.distance = msg.pose.pose.position.x


    def image_callback(self, msg):

        if self.distance >= 16.80:
            stop_cmd = TwistStamped()
            stop_cmd.header.stamp = self.get_clock().now().to_msg()
            stop_cmd.header.frame_id = "base_link"
            stop_cmd.twist.linear.x = 0.0
            stop_cmd.twist.angular.z = 0.0
            self.cmd_pub.publish(stop_cmd)

            return

        frame = self.bridge.imgmsg_to_cv2(
            msg,
            desired_encoding='bgr8'
        )

        height, width, _ = frame.shape

        # Bottom ROI
        roi = frame[int(height * 0.75):height, :]

        # Grayscale
        gray = cv2.cvtColor(
            roi,
            cv2.COLOR_BGR2GRAY
        )

        # Blur
        blur = cv2.GaussianBlur(
            gray,
            (5, 5),
            0
        )

        # Threshold
        _, thresh = cv2.threshold(
            blur,
            200,
            255,
            cv2.THRESH_BINARY
        )

        # Morphological cleanup
        kernel = np.ones((5, 5), np.uint8)

        thresh = cv2.morphologyEx(
            thresh,
            cv2.MORPH_OPEN,
            kernel
        )

        thresh = cv2.morphologyEx(
            thresh,
            cv2.MORPH_CLOSE,
            kernel
        )

        # Contours
        contours, _ = cv2.findContours(
            thresh,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )

        cmd = TwistStamped()

        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = "base_link"

        if len(contours) > 0:

            self.lost_frames = 0

            # Largest contours
            contours = sorted(
                contours,
                key=cv2.contourArea,
                reverse=True
            )[:2]

            centers = []

            for contour in contours:

                area = cv2.contourArea(contour)

                if area < 150:
                    continue

                M = cv2.moments(contour)

                if M['m00'] > 0:

                    cx = int(M['m10'] / M['m00'])

                    centers.append(cx)

            if len(centers) > 0:

                if len(centers) == 2:

                    left_x = min(centers)
                    right_x = max(centers)

                    lane_center = (
                        left_x + right_x
                    ) // 2

                else:

                    lane_center = centers[0]

                image_center = width // 2

                error = float(
                    lane_center - image_center
                )

                self.last_error = error

                # PD controller
                derivative = error - self.prev_error

                steering = -(
                    self.kp * error
                    + self.kd * derivative
                )

                self.prev_error = error

                # Adaptive speed
                speed = self.base_speed

                if abs(error) > 80:
                    speed = 0.12

                elif abs(error) > 40:
                    speed = 0.18

                # Publish motion
                cmd.twist.linear.x = speed
                cmd.twist.angular.z = float(steering)

                self.cmd_pub.publish(cmd)

                self.get_logger().info(
                    f'Error: {error:.2f} | '
                    f'Speed: {speed:.2f} | '
                    f'Steer: {steering:.2f}'
                )

                # Visualization
                cv2.line(
                    roi,
                    (lane_center, 0),
                    (lane_center, roi.shape[0]),
                    (0, 255, 0),
                    2
                )

                cv2.line(
                    roi,
                    (image_center, 0),
                    (image_center, roi.shape[0]),
                    (255, 0, 0),
                    2
                )

        else:

            # Lane lost recovery
            self.lost_frames += 1

            if self.lost_frames > self.max_lost_frames:

                cmd.twist.linear.x = 0.0

                # Spin toward last seen lane
                if self.last_error >= 0:
                    cmd.twist.angular.z = -0.4
                else:
                    cmd.twist.angular.z = 0.4

                self.get_logger().warn(
                    'Lane lost - recovery mode'
                )

            else:

                # Keep moving slowly
                cmd.twist.linear.x = 0.08
                cmd.twist.angular.z = 0.0

            self.cmd_pub.publish(cmd)

        cv2.imshow("Threshold", thresh)
        cv2.imshow("ROI", roi)

        cv2.waitKey(1)


def main(args=None):

    rclpy.init(args=args)

    node = LaneDetectionNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    cv2.destroyAllWindows()

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()