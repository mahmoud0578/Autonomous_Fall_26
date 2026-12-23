"""ROS 2 link: subscribes to the robot's topics and publishes commands."""
import math
import threading

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from PyQt5.QtGui import QImage
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image, Imu, LaserScan, Range
from std_msgs.msg import Bool, Float32, String


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def to_qimage(msg):
    """Image/CompressedImage to QImage, without cv_bridge (avoids the OpenCV/Qt plugin clash)."""
    if isinstance(msg, CompressedImage):
        img = QImage.fromData(bytes(msg.data))
        return None if img.isNull() else img
    fmt = {'rgb8': QImage.Format_RGB888, 'bgr8': QImage.Format_RGB888,
           'mono8': QImage.Format_Grayscale8, '8UC1': QImage.Format_Grayscale8,
           '8UC3': QImage.Format_RGB888, 'rgba8': QImage.Format_RGBA8888,
           'bgra8': QImage.Format_RGB32}.get(msg.encoding)
    if fmt is None:
        return None
    img = QImage(bytes(msg.data), msg.width, msg.height, msg.step, fmt)
    return img.rgbSwapped() if msg.encoding in ('bgr8', '8UC3') else img.copy()


def range_from_scan(msg, half_angle):
    """Nearest valid reading within half_angle (rad) of straight ahead."""
    best = None
    for i, r in enumerate(msg.ranges):
        a = msg.angle_min + i * msg.angle_increment
        if abs(math.atan2(math.sin(a), math.cos(a))) <= half_angle \
                and msg.range_min <= r <= msg.range_max:
            best = r if best is None else min(best, r)
    return msg.range_max if best is None else best


class RosLink:
    label = 'ROS 2'

    def __init__(self, cfg, telemetry):
        self.tel = telemetry
        self.estop_on = False
        self._estop_lock = threading.Lock()  # a late repeat must never follow a release
        t = cfg['topics']
        half = math.radians(cfg['robot']['scan_half_angle'])
        rclpy.init()
        self.node = rclpy.create_node('amr_gui')

        def listen(key, kind, convert):
            if t.get(key):
                def callback(msg):
                    value = convert(msg)
                    if value is not None:
                        telemetry.put(key, value)
                self.node.create_subscription(kind, t[key], callback, qos_profile_sensor_data)

        # Pictures are stored as messages and decoded in the GUI thread, only when shown.
        for key in ('camera', 'lane_view'):
            compressed = (t.get(key) or '').endswith('/compressed')
            listen(key, CompressedImage if compressed else Image, lambda m: m)
        listen('lane_offset', Float32, lambda m: float(m.data) if math.isfinite(m.data) else None)
        listen('heading_error', Float32, lambda m: float(m.data) if math.isfinite(m.data) else None)
        listen('imu', Imu, lambda m: (yaw_of(m.orientation), m.angular_velocity.z))
        listen('odom', Odometry, lambda m: (
            m.pose.pose.position.x, m.pose.pose.position.y,
            yaw_of(m.pose.pose.orientation), m.twist.twist.linear.x))
        if (t.get('range') or '').endswith('/scan'):
            listen('range', LaserScan, lambda m: range_from_scan(m, half))
        else:
            # A sensor with nothing in view may report inf; show that as its maximum range.
            listen('range', Range, lambda m: float(m.range) if math.isfinite(m.range)
                   else float(m.max_range))
        listen('state', String, lambda m: m.data.strip())

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_command = self.node.create_publisher(String, t['command'], 10)
        self.pub_estop = self.node.create_publisher(Bool, t['estop'], latched)
        self.pub_track_length = self.node.create_publisher(
            Float32, t.get('track_length', '/amr/track_length'), latched)
        self.pub_vel = self.node.create_publisher(Twist, t['cmd_vel'], 10) if t.get('cmd_vel') else None
        self.pub_track_length.publish(Float32(data=float(cfg['track']['length'])))
        self.node.create_timer(0.05, self._repeat_estop)

        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _spin(self):
        try:
            self.executor.spin()
        except ExternalShutdownException:
            pass

    def _repeat_estop(self):
        with self._estop_lock:
            if self.estop_on:
                self.pub_estop.publish(Bool(data=True))
                if self.pub_vel:
                    self.pub_vel.publish(Twist())

    def poll(self):
        pass

    def command(self, text):
        self.pub_command.publish(String(data=text))

    def set_track_length(self, meters):
        self.pub_track_length.publish(Float32(data=float(meters)))

    def set_estop(self, on):
        with self._estop_lock:
            self.estop_on = on
            self.pub_estop.publish(Bool(data=on))
            if on and self.pub_vel:
                self.pub_vel.publish(Twist())

    def command_listeners(self):
        return self.pub_command.get_subscription_count()

    def estop_listeners(self):
        return self.pub_estop.get_subscription_count()

    def close(self):
        self.executor.shutdown(timeout_sec=1.0)
        self.thread.join(timeout=1.0)
        self.node.destroy_node()
        rclpy.try_shutdown()
