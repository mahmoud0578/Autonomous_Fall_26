"""Publishes a simulated robot on the real topics, to test the GUI's ROS side without hardware."""
import argparse
import math
import sys

import rclpy
from nav_msgs.msg import Odometry
from PyQt5.QtGui import QImage
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Image, Imu, Range
from std_msgs.msg import Bool, Float32, String

from .core import load_config
from .main import default_config
from .sim import SimRobot


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default=default_config())
    args = ap.parse_args(remove_ros_args(sys.argv)[1:])
    cfg = load_config(args.config)
    t = cfg['topics']
    rclpy.init()
    node = rclpy.create_node('fake_robot')
    sim = SimRobot(cfg)
    pub = {k: node.create_publisher(kind, t[k], qos_profile_sensor_data) for k, kind in (
        ('camera', Image), ('lane_view', Image), ('lane_offset', Float32),
        ('heading_error', Float32), ('imu', Imu), ('odom', Odometry), ('range', Range),
        ('state', String))}
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, t['command'], lambda m: sim.command(m.data), 10)
    node.create_subscription(Bool, t['estop'], lambda m: sim.set_estop(m.data), latched)

    def tick():
        for _ in range(5):
            sim.step(0.01)
        qz, qw = math.sin(sim.yaw / 2), math.cos(sim.yaw / 2)
        o = Odometry()
        o.pose.pose.position.x, o.pose.pose.position.y = sim.x, sim.y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = qz, qw
        o.twist.twist.linear.x = sim.v
        i = Imu()
        i.orientation.z, i.orientation.w, i.angular_velocity.z = qz, qw, sim.w
        pub['odom'].publish(o)
        pub['imu'].publish(i)
        pub['lane_offset'].publish(Float32(data=sim.offset))
        pub['heading_error'].publish(Float32(data=sim.yaw))
        pub['range'].publish(Range(range=sim.range(), min_range=0.03, max_range=3.0))
        pub['state'].publish(String(data=sim.state))

    def pictures():
        for key, lanes in (('camera', False), ('lane_view', True)):
            img = sim.picture(lanes).convertToFormat(QImage.Format_RGB888)
            bits = img.constBits()
            bits.setsize(img.byteCount())
            pub[key].publish(Image(width=img.width(), height=img.height(), encoding='rgb8',
                                   step=img.bytesPerLine(), data=bytes(bits)))

    node.create_timer(0.05, tick)
    node.create_timer(0.1, pictures)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
