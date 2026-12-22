#!/usr/bin/env python3
"""
MCT443s Camera-Based Black Electrical Tape Lane Detection Node.

Complies with Section 4.2: lane detection is 100% camera-based (no IR line-following).
Supports both Task 1 (single 40 cm lane) and Task 2 (two adjacent 40 cm lanes) by
selecting the nearest left/right tape contours relative to image center and validating
expected perspective lane width.
"""

import os
import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Vector3
from std_msgs.msg import Float32
from cv_bridge import CvBridge


class LaneDetectionNode(Node):
    def __init__(self):
        super().__init__('lane_detection_node')

        self.declare_parameter('crop_ratio', 0.60)
        self.declare_parameter('black_s_max', 100)       # Max saturation for black electrical tape
        self.declare_parameter('black_v_max', 65)        # Max brightness for black tape (tune on track)
        self.declare_parameter('min_pixels', 150)
        self.declare_parameter('width_at_bottom', 280)   # 40 cm lane width in px at bottom of ROI
        self.declare_parameter('width_at_top', 120)      # 40 cm lane width in px at top of ROI
        self.declare_parameter('lane_width_m', 0.40)     # Physical lane width (m) for /lane/offset
        self.declare_parameter('save_debug', False)      # Keep False during timed runs
        self.declare_parameter(
            'save_folder', '/home/autonomus/autonomous_ws/live_debug'
        )

        self.crop_ratio = float(self.get_parameter('crop_ratio').value)
        self.min_pixels = int(self.get_parameter('min_pixels').value)
        self.width_at_bottom = int(self.get_parameter('width_at_bottom').value)
        self.width_at_top = int(self.get_parameter('width_at_top').value)
        self.lane_width_m = float(self.get_parameter('lane_width_m').value)
        self.save_debug = bool(self.get_parameter('save_debug').value)
        self.save_folder = str(self.get_parameter('save_folder').value)

        s_max = int(self.get_parameter('black_s_max').value)
        v_max = int(self.get_parameter('black_v_max').value)
        self.lower_black = np.array([0, 0, 0])
        self.upper_black = np.array([180, s_max, v_max])

        self.bridge = CvBridge()
        self.save_counter = 0
        if self.save_debug:
            os.makedirs(self.save_folder, exist_ok=True)

        self.image_sub = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, 10
        )
        self.lane_pub = self.create_publisher(
            Vector3, '/lane_detection/lane_info', 10
        )
        self.offset_pub = self.create_publisher(
            Float32, '/lane/offset', 10
        )
        self.debug_image_pub = self.create_publisher(
            Image, '/lane_detection/debug_image', 10
        )

        self.get_logger().info('Black-Tape Lane Detection Node Started (camera-only)')

    def estimate_lane_width_px(self, y_in_roi, roi_height):
        """Expected 40 cm lane width in pixels at row y_in_roi (y=0 top, y=roi_height bottom)."""
        ratio = float(np.clip(y_in_roi / float(max(1, roi_height)), 0.0, 1.0))
        return int(self.width_at_top * (1.0 - ratio) + self.width_at_bottom * ratio)

    def image_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        height, width, _ = frame.shape

        roi_start_y = max(0, int(height * (1.0 - self.crop_ratio)) - 20)
        roi = frame[roi_start_y:height, :].copy()

        # Black electrical tape HSV mask
        blurred = cv2.GaussianBlur(roi, (5, 5), 0)
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower_black, self.upper_black)

        # Morphology: connect broken tape segments, remove tiny noise
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.dilate(mask, kernel, iterations=2)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=1)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8), iterations=1)

        lane_msg = Vector3()
        lane_detected = 0
        normalized_error = 0.0
        confidence = 0.0
        image_center_x = width / 2.0
        lane_center_x = int(image_center_x)
        lane_center_y = int(roi.shape[0] / 2)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        valid_contours = [c for c in contours if cv2.contourArea(c) > self.min_pixels]

        left_candidates = []
        right_candidates = []

        for contour in valid_contours:
            contour_mask = np.zeros_like(mask)
            cv2.drawContours(contour_mask, [contour], -1, 255, thickness=cv2.FILLED)

            points = contour.reshape(-1, 2)
            max_y = int(np.max(points[:, 1]))

            found = False
            for offset in [20, 10, 0, 30, 50]:
                sample_y = max_y - offset
                if 0 <= sample_y < contour_mask.shape[0]:
                    xs = np.where(contour_mask[sample_y, :] > 0)[0]
                    if len(xs) > 0:
                        found = True
                        break

            if not found:
                continue

            left_x = int(xs[0])
            right_x = int(xs[-1])
            line_center_x = int((left_x + right_x) / 2)

            cv2.drawContours(roi, [contour], -1, (0, 255, 255), 1)

            candidate = (line_center_x, sample_y, left_x, right_x, contour)
            if line_center_x < image_center_x:
                left_candidates.append(candidate)
            else:
                right_candidates.append(candidate)

        # Pick closest tape line on each side of image center (Task 2 two-lane safe)
        best_left = max(left_candidates, key=lambda c: c[0]) if left_candidates else None
        best_right = min(right_candidates, key=lambda c: c[0]) if right_candidates else None

        # Validate 40 cm lane width so far-outer tape is rejected
        selected = []
        if best_left is not None and best_right is not None:
            measured_width = best_right[0] - best_left[0]
            avg_y = int((best_left[1] + best_right[1]) / 2)
            expected_width = self.estimate_lane_width_px(avg_y, roi.shape[0])

            if 0.60 * expected_width <= measured_width <= 1.45 * expected_width:
                selected = [best_left, best_right]
            else:
                dist_left = abs(image_center_x - best_left[0])
                dist_right = abs(best_right[0] - image_center_x)
                selected = [best_left] if dist_left < dist_right else [best_right]
        elif best_left is not None:
            selected = [best_left]
        elif best_right is not None:
            selected = [best_right]

        for line_center_x, sample_y, left_x, right_x, contour in selected:
            cv2.drawContours(roi, [contour], -1, (0, 255, 0), 3)
            cv2.circle(roi, (left_x, sample_y), 6, (255, 0, 255), -1)
            cv2.circle(roi, (right_x, sample_y), 6, (255, 0, 255), -1)
            cv2.circle(roi, (line_center_x, sample_y), 10, (0, 0, 255), -1)

        if len(selected) == 2:
            lane_center_x = int((selected[0][0] + selected[1][0]) / 2)
            lane_center_y = int((selected[0][1] + selected[1][1]) / 2)
            confidence = 1.0
            lane_detected = 1
        elif len(selected) == 1:
            line_x, y = selected[0][0], selected[0][1]
            half_width = self.estimate_lane_width_px(y, roi.shape[0]) // 2
            lane_center_x = (line_x + half_width) if line_x < image_center_x else (line_x - half_width)
            lane_center_y = y
            confidence = 0.5
            lane_detected = 1

        if lane_detected == 1:
            normalized_error = (lane_center_x - image_center_x) / image_center_x
            if len(selected) == 2:
                lane_width_px = float(max(1, selected[1][0] - selected[0][0]))
            else:
                lane_width_px = float(max(1, self.estimate_lane_width_px(lane_center_y, roi.shape[0])))
            # + = robot is left of lane center (lane center appears right of image center)
            offset_m = ((lane_center_x - image_center_x) / lane_width_px) * self.lane_width_m
            cv2.circle(roi, (lane_center_x, lane_center_y), 14, (255, 0, 255), -1)
        else:
            offset_m = float('nan')

        cv2.line(roi, (width // 2, 0), (width // 2, roi.shape[0]), (255, 0, 0), 2)

        lane_msg.x = float(normalized_error)
        lane_msg.y = float(confidence)
        lane_msg.z = float(lane_detected)
        self.lane_pub.publish(lane_msg)
        self.offset_pub.publish(Float32(data=float(offset_m)))

        if self.save_debug and self.save_counter < 50:
            cv2.imwrite(f'{self.save_folder}/frame_{self.save_counter}.jpg', frame)
            cv2.imwrite(f'{self.save_folder}/roi_{self.save_counter}.jpg', roi)
            cv2.imwrite(f'{self.save_folder}/mask_{self.save_counter}.jpg', mask)
            self.save_counter += 1

        debug_msg = self.bridge.cv2_to_imgmsg(roi, encoding='bgr8')
        debug_msg.header = msg.header
        self.debug_image_pub.publish(debug_msg)


def main(args=None):
    rclpy.init(args=args)
    node = LaneDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
