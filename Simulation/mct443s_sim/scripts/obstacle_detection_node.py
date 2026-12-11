#!/usr/bin/env python3
"""
MCT443s Obstacle Detection Node (Simulated Front LiDAR / ToF Array).

Subscribes:
  /tof_front_left   (sensor_msgs/LaserScan)
  /tof_front_center (sensor_msgs/LaserScan)
  /tof_front_right  (sensor_msgs/LaserScan)
Publishes:
  /obstacle_detected (std_msgs/Bool)    — debounced obstacle trigger
  /obstacle_distance (std_msgs/Float32) — minimum valid obstacle distance (m)
"""

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32


class ObstacleDetectionNode(Node):
    def __init__(self):
        super().__init__('obstacle_detection_node')

        self.declare_parameter('threshold_m', 0.85)
        self.declare_parameter('debounce_hits', 2)

        self.threshold_m = float(self.get_parameter('threshold_m').value)
        self.debounce_hits = max(1, int(self.get_parameter('debounce_hits').value))

        self.left_min = math.inf
        self.center_min = math.inf
        self.right_min = math.inf
        self.hit_count = 0

        self.create_subscription(LaserScan, '/tof_front_left', self.left_cb, 10)
        self.create_subscription(LaserScan, '/tof_front_center', self.center_cb, 10)
        self.create_subscription(LaserScan, '/tof_front_right', self.right_cb, 10)

        self.detected_pub = self.create_publisher(Bool, '/obstacle_detected', 10)
        self.distance_pub = self.create_publisher(Float32, '/obstacle_distance', 10)

        self.timer = self.create_timer(0.05, self.publish_state)  # 20 Hz
        self.get_logger().info(
            f'ObstacleDetectionNode started (threshold={self.threshold_m:.2f} m, debounce={self.debounce_hits})'
        )

    @staticmethod
    def min_valid_range(msg: LaserScan) -> float:
        valid = [
            r for r in msg.ranges
            if not math.isinf(r) and not math.isnan(r) and msg.range_min <= r <= msg.range_max
        ]
        return min(valid) if valid else math.inf

    def left_cb(self, msg: LaserScan):
        self.left_min = self.min_valid_range(msg)

    def center_cb(self, msg: LaserScan):
        self.center_min = self.min_valid_range(msg)

    def right_cb(self, msg: LaserScan):
        self.right_min = self.min_valid_range(msg)

    def publish_state(self):
        min_dist = min(self.left_min, self.center_min, self.right_min)

        if min_dist < self.threshold_m:
            self.hit_count = min(self.hit_count + 1, self.debounce_hits)
        else:
            self.hit_count = 0

        detected = self.hit_count >= self.debounce_hits
        self.detected_pub.publish(Bool(data=detected))
        self.distance_pub.publish(Float32(data=float(min_dist if math.isfinite(min_dist) else 99.0)))


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
