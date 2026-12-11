#!/usr/bin/env python3
"""
MCT443s Camera-Based Lane Detection Node (Black Electrical Tape).

Subscribes:
  /camera/image_raw (sensor_msgs/Image)
Publishes:
  /lane_detection/lane_info (geometry_msgs/Vector3):
      x = normalized lateral error in [-1.0, 1.0] (positive = lane center is right of image center)
      y = confidence (1.0 = both boundaries, 0.5 = single boundary, 0.0 = lost)
      z = lane_detected (1.0 or 0.0)
  /lane_detection/debug_image (sensor_msgs/Image)
"""

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Vector3
from cv_bridge import CvBridge


class LaneDetectionNode(Node):
    def __init__(self):
        super().__init__('lane_detection_node')

        self.declare_parameter('crop_ratio', 0.55)
        self.declare_parameter('black_s_max', 100)
        self.declare_parameter('black_v_max', 65)
        self.declare_parameter('min_contour_area', 120)
        self.declare_parameter('width_at_bottom', 300)
        self.declare_parameter('width_at_top', 140)
        self.declare_parameter('show_debug_window', False)

        self.crop_ratio = self.get_parameter('crop_ratio').value
        self.black_s_max = int(self.get_parameter('black_s_max').value)
        self.black_v_max = int(self.get_parameter('black_v_max').value)
        self.min_contour_area = int(self.get_parameter('min_contour_area').value)
        self.width_at_bottom = int(self.get_parameter('width_at_bottom').value)
        self.width_at_top = int(self.get_parameter('width_at_top').value)
        self.show_debug_window = bool(self.get_parameter('show_debug_window').value)

        self.lower_black = np.array([0, 0, 0], dtype=np.uint8)
        self.upper_black = np.array([180, self.black_s_max, self.black_v_max], dtype=np.uint8)

        self.bridge = CvBridge()

        self.image_sub = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, 10
        )
        self.lane_pub = self.create_publisher(
            Vector3, '/lane_detection/lane_info', 10
        )
        self.debug_pub = self.create_publisher(
            Image, '/lane_detection/debug_image', 10
        )

        self.get_logger().info(
            f'LaneDetectionNode started (black tape HSV V<={self.black_v_max}, S<={self.black_s_max})'
        )

    def estimate_lane_width_px(self, y_in_roi: int, roi_height: int) -> int:
        ratio = float(y_in_roi) / max(1, roi_height)
        return int(self.width_at_top * (1.0 - ratio) + self.width_at_bottom * ratio)

    def sample_contour_bottom(self, mask: np.ndarray, contour: np.ndarray):
        contour_mask = np.zeros_like(mask)
        cv2.drawContours(contour_mask, [contour], -1, 255, thickness=cv2.FILLED)

        pts = contour.reshape(-1, 2)
        max_y = int(np.max(pts[:, 1]))

        for offset in (20, 10, 0, 30, 50):
            sample_y = max_y - offset
            if 0 <= sample_y < contour_mask.shape[0]:
                xs = np.where(contour_mask[sample_y, :] > 0)[0]
                if len(xs) > 0:
                    cx = int((xs[0] + xs[-1]) // 2)
                    return cx, sample_y
        return None

    def image_callback(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        height, width, _ = frame.shape

        roi_start_y = int(height * (1.0 - self.crop_ratio))
        roi = frame[roi_start_y:height, :].copy()

        # Convert to HSV and threshold black electrical tape
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower_black, self.upper_black)

        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8), iterations=1)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        valid_contours = [c for c in contours if cv2.contourArea(c) >= self.min_contour_area]

        image_center_x = width / 2.0
        left_candidates = []
        right_candidates = []

        for c in valid_contours:
            sampled = self.sample_contour_bottom(mask, c)
            if sampled is None:
                continue
            cx, sy = sampled
            if cx < image_center_x:
                left_candidates.append((image_center_x - cx, cx, sy, c))
            else:
                right_candidates.append((cx - image_center_x, cx, sy, c))

        # Pick the NEAREST tape line on each side of image center
        # (prevents the 3rd outer tape on Task 2's two-lane road from skewing the lane center)
        left_pick = min(left_candidates, key=lambda t: t[0]) if left_candidates else None
        right_pick = min(right_candidates, key=lambda t: t[0]) if right_candidates else None

        lane_msg = Vector3()
        lane_detected = 0.0
        confidence = 0.0
        normalized_error = 0.0
        lane_center_x = int(image_center_x)
        lane_center_y = roi.shape[0] // 2

        if left_pick is not None:
            cv2.drawContours(roi, [left_pick[3]], -1, (0, 255, 0), 2)
            cv2.circle(roi, (left_pick[1], left_pick[2]), 7, (0, 0, 255), -1)

        if right_pick is not None:
            cv2.drawContours(roi, [right_pick[3]], -1, (0, 255, 0), 2)
            cv2.circle(roi, (right_pick[1], right_pick[2]), 7, (0, 0, 255), -1)

        if left_pick is not None and right_pick is not None:
            lane_center_x = int((left_pick[1] + right_pick[1]) // 2)
            lane_center_y = int((left_pick[2] + right_pick[2]) // 2)
            confidence = 1.0
            lane_detected = 1.0
        elif left_pick is not None:
            half_w = self.estimate_lane_width_px(left_pick[2], roi.shape[0]) // 2
            lane_center_x = left_pick[1] + half_w
            lane_center_y = left_pick[2]
            confidence = 0.5
            lane_detected = 1.0
        elif right_pick is not None:
            half_w = self.estimate_lane_width_px(right_pick[2], roi.shape[0]) // 2
            lane_center_x = right_pick[1] - half_w
            lane_center_y = right_pick[2]
            confidence = 0.5
            lane_detected = 1.0

        if lane_detected > 0.5:
            normalized_error = float(np.clip((lane_center_x - image_center_x) / image_center_x, -1.0, 1.0))
            cv2.circle(roi, (lane_center_x, lane_center_y), 10, (255, 0, 255), -1)

        cv2.line(roi, (int(image_center_x), 0), (int(image_center_x), roi.shape[0]), (255, 0, 0), 2)

        lane_msg.x = normalized_error
        lane_msg.y = confidence
        lane_msg.z = lane_detected
        self.lane_pub.publish(lane_msg)

        debug_msg = self.bridge.cv2_to_imgmsg(roi, encoding='bgr8')
        debug_msg.header = msg.header
        self.debug_pub.publish(debug_msg)

        if self.show_debug_window:
            cv2.imshow('MCT443s Lane ROI', roi)
            cv2.imshow('MCT443s Black Tape Mask', mask)
            cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = LaneDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.show_debug_window:
            cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
