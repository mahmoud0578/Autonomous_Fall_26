#!/usr/bin/env python3

import subprocess
import threading
import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class CameraPublisherNode(Node):
    def __init__(self):
        super().__init__('camera_publisher_node')

        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('framerate', 15)

        width = self.get_parameter('width').get_parameter_value().integer_value
        height = self.get_parameter('height').get_parameter_value().integer_value
        fps = self.get_parameter('framerate').get_parameter_value().integer_value

        self.publisher = self.create_publisher(Image, '/camera/image_raw', 10)
        self.bridge = CvBridge()
        self.running = True

        self.get_logger().info(f'Starting rpicam-vid stream ({width}x{height} @ {fps} fps)...')

        self.process = subprocess.Popen(
            [
                'rpicam-vid',
                '-t', '0',
                '--width', str(width),
                '--height', str(height),
                '--framerate', str(fps),
                '--codec', 'mjpeg',
                '--nopreview',
                '-o', '-'
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            bufsize=0
        )

        self.buffer = bytearray()
        self.reader_thread = threading.Thread(target=self.read_loop, daemon=True)
        self.reader_thread.start()

    def read_loop(self):
        while self.running and self.process.poll() is None:
            chunk = self.process.stdout.read(16384)
            if not chunk:
                break

            self.buffer.extend(chunk)

            # Extract all complete JPEG frames and keep only the newest one to avoid lag
            latest_jpg = None
            while True:
                start = self.buffer.find(b'\xff\xd8')
                if start == -1:
                    self.buffer.clear()
                    break

                if start > 0:
                    del self.buffer[:start]

                end = self.buffer.find(b'\xff\xd9', 2)
                if end == -1:
                    # Cap buffer size in case of a corrupted stream
                    if len(self.buffer) > 500_000:
                        self.buffer.clear()
                    break

                latest_jpg = bytes(self.buffer[:end + 2])
                del self.buffer[:end + 2]

            if latest_jpg is not None:
                np_arr = np.frombuffer(latest_jpg, np.uint8)
                frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
                if frame is not None and self.running:
                    msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.header.frame_id = 'camera_frame'
                    self.publisher.publish(msg)

    def destroy_node(self):
        self.running = False
        if self.process and self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                self.process.kill()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraPublisherNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()