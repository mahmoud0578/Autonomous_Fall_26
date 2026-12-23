#!/usr/bin/env python3
"""
MCT443s Camera-Based Black Electrical Tape Lane Detection Node.

Complies with Section 4.2: lane detection is 100% camera-based (no IR line-following).
Uses local adaptive dark-line thresholding + fisheye corner masking + elongation
filtering so black electrical tape is detected reliably under varied hallway lighting
while rejecting dark lens vignette corners and background wall shadows.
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

        self.declare_parameter('roi_top_ratio', 0.54)    # Exclude horizon/wall shadows above floor
        self.declare_parameter('roi_bottom_ratio', 0.88) # Exclude bottom fisheye vignette edge
        self.declare_parameter('black_s_max', 110)       # Max saturation for black electrical tape
        self.declare_parameter('black_v_max', 110)       # Max brightness for black tape under glare
        self.declare_parameter('adaptive_block', 51)     # Local neighborhood width (odd px)
        self.declare_parameter('adaptive_c', 14)         # Darkness margin below local floor mean
        self.declare_parameter('min_pixels', 150)
        self.declare_parameter('min_length_px', 35.0)    # Tape contour minimum length
        self.declare_parameter('min_aspect', 2.2)        # Tape contour elongation ratio
        self.declare_parameter('min_span_y', 22)         # Reject horizontal obstacle-box edges / tile seams
        self.declare_parameter('min_slope_ratio', 0.22)  # Require vertical span >= 22% of horizontal span
        self.declare_parameter('width_at_bottom', 927)   # Measured 40 cm lane width at bottom of ROI (163 px)
        self.declare_parameter('width_at_top', 208)      # Measured 40 cm lane width at top of ROI (y=0)
        self.declare_parameter('lane_width_m', 0.40)     # Physical lane width (m) for /lane/offset
        self.declare_parameter('save_debug', False)      # Keep False during timed runs
        self.declare_parameter(
            'save_folder', '/home/autonomus/autonomous_ws/live_debug'
        )

        self.roi_top_ratio = float(self.get_parameter('roi_top_ratio').value)
        self.roi_bottom_ratio = float(self.get_parameter('roi_bottom_ratio').value)
        self.black_s_max = int(self.get_parameter('black_s_max').value)
        self.black_v_max = int(self.get_parameter('black_v_max').value)
        block = int(self.get_parameter('adaptive_block').value)
        self.adaptive_block = block if block % 2 == 1 else block + 1
        self.adaptive_c = int(self.get_parameter('adaptive_c').value)
        self.min_pixels = int(self.get_parameter('min_pixels').value)
        self.min_length_px = float(self.get_parameter('min_length_px').value)
        self.min_aspect = float(self.get_parameter('min_aspect').value)
        self.min_span_y = int(self.get_parameter('min_span_y').value)
        self.min_slope_ratio = float(self.get_parameter('min_slope_ratio').value)
        self.width_at_bottom = int(self.get_parameter('width_at_bottom').value)
        self.width_at_top = int(self.get_parameter('width_at_top').value)
        self.lane_width_m = float(self.get_parameter('lane_width_m').value)
        self.save_debug = bool(self.get_parameter('save_debug').value)
        self.save_folder = str(self.get_parameter('save_folder').value)

        self.bridge = CvBridge()
        self.save_counter = 0
        self._zone_shape = None
        self._valid_zone = None
        self._zone_poly = None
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
        self.slope_pub = self.create_publisher(
            Float32, '/lane/slope_error', 10
        )
        self.debug_image_pub = self.create_publisher(
            Image, '/lane_detection/debug_image', 10
        )

        self.get_logger().info('Adaptive Black-Tape Lane Detection Node Started (camera-only)')

    def _get_valid_zone(self, rh: int, rw: int):
        if self._zone_shape != (rh, rw):
            poly = np.array([
                [int(rw * 0.05), 0],
                [int(rw * 0.95), 0],
                [int(rw * 0.93), int(rh * 0.65)],
                [int(rw * 0.78), rh - 1],
                [int(rw * 0.22), rh - 1],
                [int(rw * 0.07), int(rh * 0.65)],
            ], dtype=np.int32)
            zone = np.zeros((rh, rw), dtype=np.uint8)
            cv2.fillPoly(zone, [poly], 255)
            self._zone_shape = (rh, rw)
            self._valid_zone = zone
            self._zone_poly = poly
        return self._valid_zone, self._zone_poly

    def estimate_lane_width_px(self, y_in_roi, roi_height):
        """Expected 40 cm lane width in pixels at row y_in_roi (y=0 top, y=roi_height bottom)."""
        ratio = float(np.clip(y_in_roi / float(max(1, roi_height)), 0.0, 1.0))
        return int(self.width_at_top * (1.0 - ratio) + self.width_at_bottom * ratio)

    def image_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        height, width, _ = frame.shape

        roi_y0 = max(0, int(height * self.roi_top_ratio))
        roi_y1 = min(height, max(roi_y0 + 20, int(height * self.roi_bottom_ratio)))
        roi = frame[roi_y0:roi_y1, :].copy()
        rh, rw = roi.shape[:2]

        valid_zone, zone_poly = self._get_valid_zone(rh, rw)

        blurred = cv2.GaussianBlur(roi, (5, 5), 0)
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
        val = hsv[:, :, 2]
        sat = hsv[:, :, 1]

        # Local adaptive dark-line segmentation + low-saturation/darkness gate + fisheye mask
        adapt = cv2.adaptiveThreshold(
            val, 255, cv2.ADAPTIVE_THRESH_MEAN_C, cv2.THRESH_BINARY_INV,
            self.adaptive_block, self.adaptive_c
        )
        mask = cv2.bitwise_and(adapt, (val < self.black_v_max).astype(np.uint8) * 255)
        mask = cv2.bitwise_and(mask, (sat < self.black_s_max).astype(np.uint8) * 255)
        mask = cv2.bitwise_and(mask, valid_zone)

        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8), iterations=1)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8), iterations=1)

        lane_msg = Vector3()
        lane_detected = 0
        normalized_error = 0.0
        slope_error_m = 0.0
        confidence = 0.0
        image_center_x = rw / 2.0
        lane_center_x = int(image_center_x)
        lane_center_y = int(rh / 2)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.polylines(roi, [zone_poly], True, (80, 80, 80), 1)

        left_candidates = []
        right_candidates = []

        for contour in contours:
            if cv2.contourArea(contour) < self.min_pixels:
                continue

            points = contour.reshape(-1, 2)
            min_y = int(np.min(points[:, 1]))
            max_y = int(np.max(points[:, 1]))
            min_x = int(np.min(points[:, 0]))
            max_x = int(np.max(points[:, 0]))
            span_y = max_y - min_y
            span_x = max_x - min_x

            # Reject far-horizon blobs and horizontal obstacle-box edges / tile seams
            if max_y < int(rh * 0.25):
                continue
            if span_y < self.min_span_y or span_y < self.min_slope_ratio * max(1, span_x):
                continue

            (_, _), (box_w, box_h), _ = cv2.minAreaRect(contour)
            long_side = max(box_w, box_h)
            short_side = max(1.0, min(box_w, box_h))
            if long_side < self.min_length_px or (long_side / short_side) < self.min_aspect:
                continue

            contour_mask = np.zeros_like(mask)
            cv2.drawContours(contour_mask, [contour], -1, 255, thickness=cv2.FILLED)

            # Sample anchor point near bottom for left/right classification
            found = False
            for offset in [15, 8, 0, 25, 40]:
                sample_y = max_y - offset
                if 0 <= sample_y < rh:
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

            candidate = (line_center_x, sample_y, left_x, right_x, contour, contour_mask, min_y, max_y)
            if line_center_x < image_center_x:
                left_candidates.append(candidate)
            else:
                right_candidates.append(candidate)

        # Pick closest inner tape line on each side of image center (Task 2 two-lane safe)
        best_left = max(left_candidates, key=lambda c: c[0]) if left_candidates else None
        best_right = min(right_candidates, key=lambda c: c[0]) if right_candidates else None

        def row_center(cmask, y):
            xs = np.where(cmask[y, :] > 0)[0]
            if len(xs) == 0:
                return None
            return 0.5 * (float(xs[0]) + float(xs[-1]))

        selected = []
        matched_rows = []
        if best_left is not None and best_right is not None:
            l_mask, r_mask = best_left[5], best_right[5]
            y_lo = max(best_left[6], best_right[6])
            y_hi = min(best_left[7], best_right[7])
            # Sample matched horizontal rows (exact same y on both tapes -> zero perspective bias!)
            for y in range(max(2, y_lo + 2), min(rh - 1, y_hi - 2), 4):
                cL = row_center(l_mask, y)
                cR = row_center(r_mask, y)
                if cL is not None and cR is not None:
                    w_px = cR - cL
                    exp_w = self.estimate_lane_width_px(y, rh)
                    if 0.55 * exp_w <= w_px <= 1.50 * exp_w:
                        matched_rows.append((y, cL, cR, w_px))
            if matched_rows:
                selected = [best_left, best_right]
            else:
                dist_left = abs(image_center_x - best_left[0])
                dist_right = abs(best_right[0] - image_center_x)
                selected = [best_left] if dist_left < dist_right else [best_right]
        elif best_left is not None:
            selected = [best_left]
        elif best_right is not None:
            selected = [best_right]

        for cand in selected:
            cv2.drawContours(roi, [cand[4]], -1, (0, 255, 0), 3)

        offset_m = float('nan')
        if len(selected) == 2 and matched_rows:
            # Near band = lowest 3 matched rows; far band = highest 3 matched rows
            near_band = matched_rows[-3:]
            far_band = matched_rows[:3]

            near_y = int(np.median([r[0] for r in near_band]))
            near_cL = float(np.median([r[1] for r in near_band]))
            near_cR = float(np.median([r[2] for r in near_band]))
            near_w = max(1.0, near_cR - near_cL)
            near_mid = 0.5 * (near_cL + near_cR)

            far_y = int(np.median([r[0] for r in far_band]))
            far_cL = float(np.median([r[1] for r in far_band]))
            far_cR = float(np.median([r[2] for r in far_band]))
            far_w = max(1.0, far_cR - far_cL)
            far_mid = 0.5 * (far_cL + far_cR)

            offset_m = ((near_mid - image_center_x) / near_w) * self.lane_width_m
            far_offset_m = ((far_mid - image_center_x) / far_w) * self.lane_width_m
            # Pure camera heading slope (meters lateral drift over ROI lookahead; 0 when parallel)
            if near_y - far_y >= 16:
                slope_error_m = float(np.clip(far_offset_m - offset_m, -0.25, 0.25))

            normalized_error = float(np.clip(offset_m / (0.5 * self.lane_width_m), -1.5, 1.5))
            lane_center_x = int(round(near_mid))
            lane_center_y = near_y
            confidence = 1.0
            lane_detected = 1

            cv2.circle(roi, (int(round(near_cL)), near_y), 7, (0, 0, 255), -1)
            cv2.circle(roi, (int(round(near_cR)), near_y), 7, (0, 0, 255), -1)
            cv2.line(roi, (lane_center_x, near_y), (int(round(far_mid)), far_y), (255, 255, 0), 3)
            cv2.circle(roi, (lane_center_x, lane_center_y), 10, (255, 0, 255), -1)

        elif len(selected) == 1:
            cand = selected[0]
            cmask, y_lo, y_hi = cand[5], cand[6], cand[7]
            is_left = cand[0] < image_center_x
            single_rows = []
            for y in range(max(2, y_lo + 2), min(rh - 1, y_hi - 2), 4):
                c = row_center(cmask, y)
                if c is not None:
                    w_px = float(max(1, self.estimate_lane_width_px(y, rh)))
                    mid = (c + 0.5 * w_px) if is_left else (c - 0.5 * w_px)
                    single_rows.append((y, c, mid, w_px))
            if single_rows:
                near_band = single_rows[-3:]
                far_band = single_rows[:3]
                near_y = int(np.median([r[0] for r in near_band]))
                near_c = float(np.median([r[1] for r in near_band]))
                near_mid = float(np.median([r[2] for r in near_band]))
                near_w = float(np.median([r[3] for r in near_band]))
                far_y = int(np.median([r[0] for r in far_band]))
                far_mid = float(np.median([r[2] for r in far_band]))
                far_w = float(np.median([r[3] for r in far_band]))

                offset_m = ((near_mid - image_center_x) / near_w) * self.lane_width_m
                far_offset_m = ((far_mid - image_center_x) / far_w) * self.lane_width_m
                if near_y - far_y >= 16:
                    slope_error_m = float(np.clip(far_offset_m - offset_m, -0.25, 0.25))
                normalized_error = float(np.clip(offset_m / (0.5 * self.lane_width_m), -1.5, 1.5))
                lane_center_x = int(round(near_mid))
                lane_center_y = near_y
                confidence = 0.5
                lane_detected = 1

                cv2.circle(roi, (int(round(near_c)), near_y), 7, (0, 0, 255), -1)
                cv2.line(roi, (lane_center_x, near_y), (int(round(far_mid)), far_y), (255, 255, 0), 3)
                cv2.circle(roi, (lane_center_x, lane_center_y), 10, (255, 0, 255), -1)

        cv2.line(roi, (rw // 2, 0), (rw // 2, rh), (255, 0, 0), 2)

        lane_msg.x = float(normalized_error)
        lane_msg.y = float(confidence)
        lane_msg.z = float(lane_detected)
        self.lane_pub.publish(lane_msg)
        self.offset_pub.publish(Float32(data=float(offset_m)))
        self.slope_pub.publish(Float32(data=float(slope_error_m)))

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
