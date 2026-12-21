#!/usr/bin/env python3
"""
MCT443s Camera Publisher Node.

Supports three modes via the `source` parameter:
  - 'auto'   : uses local `rpicam-vid` if present, else connects to host TCP MJPEG bridge
  - 'rpicam' : spawns `rpicam-vid` directly (native Raspberry Pi OS)
  - 'tcp'    : connects to host `pi-camera-bridge` (127.0.0.1:8554, for Docker on Pi 5)
  - 'v4l2'   : captures from OpenCV V4L2 USB webcam (`device_index`)
"""

import shutil
import socket
import subprocess
import threading
import time
import cv2
import numpy as np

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
        self.declare_parameter('source', 'auto')
        self.declare_parameter('tcp_host', '127.0.0.1')
        self.declare_parameter('tcp_port', 8554)
        self.declare_parameter('device_index', 0)

        self.width = int(self.get_parameter('width').value)
        self.height = int(self.get_parameter('height').value)
        self.fps = int(self.get_parameter('framerate').value)
        self.source = str(self.get_parameter('source').value).lower()
        self.tcp_host = str(self.get_parameter('tcp_host').value)
        self.tcp_port = int(self.get_parameter('tcp_port').value)
        self.device_index = int(self.get_parameter('device_index').value)

        if self.source == 'auto':
            self.source = 'rpicam' if shutil.which('rpicam-vid') else 'tcp'

        self.publisher = self.create_publisher(Image, '/camera/image_raw', 10)
        self.bridge = CvBridge()
        self.running = True
        self.process = None
        self.sock = None
        self.buffer = bytearray()

        self.get_logger().info(
            f'Camera publisher starting in "{self.source}" mode '
            f'({self.width}x{self.height} @ {self.fps} fps)...'
        )

        if self.source == 'rpicam':
            self.reader_thread = threading.Thread(target=self._rpicam_loop, daemon=True)
        elif self.source == 'tcp':
            self.reader_thread = threading.Thread(target=self._tcp_loop, daemon=True)
        else:
            self.reader_thread = threading.Thread(target=self._v4l2_loop, daemon=True)
        self.reader_thread.start()

    def _publish_frame(self, frame):
        if frame is not None and self.running:
            msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'camera_frame'
            self.publisher.publish(msg)

    def _consume_mjpeg_chunk(self, chunk: bytes):
        self.buffer.extend(chunk)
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
                if len(self.buffer) > 500_000:
                    self.buffer.clear()
                break

            latest_jpg = bytes(self.buffer[:end + 2])
            del self.buffer[:end + 2]

        if latest_jpg is not None:
            np_arr = np.frombuffer(latest_jpg, np.uint8)
            frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
            self._publish_frame(frame)

    def _rpicam_loop(self):
        self.process = subprocess.Popen(
            [
                'rpicam-vid',
                '-t', '0',
                '--width', str(self.width),
                '--height', str(self.height),
                '--framerate', str(self.fps),
                '--codec', 'mjpeg',
                '--nopreview',
                '-o', '-',
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            bufsize=0,
        )
        while self.running and self.process.poll() is None:
            chunk = self.process.stdout.read(16384)
            if not chunk:
                break
            self._consume_mjpeg_chunk(chunk)

    def _tcp_loop(self):
        warned = False
        while self.running:
            try:
                sock = socket.create_connection((self.tcp_host, self.tcp_port), timeout=3.0)
                sock.settimeout(2.0)
                self.sock = sock
                self.buffer.clear()
                warned = False
                self.get_logger().info(
                    f'Connected to host Pi camera bridge at {self.tcp_host}:{self.tcp_port}'
                )
                while self.running:
                    try:
                        chunk = sock.recv(16384)
                    except socket.timeout:
                        continue
                    if not chunk:
                        break
                    self._consume_mjpeg_chunk(chunk)
            except Exception as e:
                if not warned:
                    self.get_logger().warn(
                        f'Waiting for host Pi camera bridge at {self.tcp_host}:{self.tcp_port} ({e}). '
                        'Ensure pi-camera-bridge is running on the Pi host with the CSI camera attached.'
                    )
                    warned = True
                time.sleep(2.0)
            finally:
                if self.sock is not None:
                    try:
                        self.sock.close()
                    except Exception:
                        pass
                    self.sock = None

    def _v4l2_loop(self):
        cap = cv2.VideoCapture(self.device_index)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        cap.set(cv2.CAP_PROP_FPS, self.fps)
        period = 1.0 / max(1, self.fps)
        while self.running:
            ok, frame = cap.read()
            if ok:
                self._publish_frame(frame)
            else:
                time.sleep(0.5)
                continue
            time.sleep(period)
        cap.release()

    def destroy_node(self):
        self.running = False
        if self.sock is not None:
            try:
                self.sock.close()
            except Exception:
                pass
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
