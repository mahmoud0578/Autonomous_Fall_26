#!/usr/bin/env python3
"""
MCT443s Differential-Drive Motor Controller Node.

Maps /cmd_vel (vx, wz) to wheel commands on /wheel_cmds (BEST_EFFORT QoS for ESP32-S3).
Supports direct PWM mode (default, max_pwm=230 via ESP32 'P' command) or RPM mode ('W'),
and 4-wheel differential skid-steer [left, right, left, right] so all 4 geared motors drive.
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Int16MultiArray


class DiffDriveControllerNode(Node):
    def __init__(self):
        super().__init__('mecanum_controller_node')

        self.declare_parameter('wheel_radius', 0.0355)   # 50 mm wheel + effective encoder PPR calibration (m)
        self.declare_parameter('track_width', 0.20)      # Center-to-center wheel spacing (m)
        self.declare_parameter('use_raw_pwm', True)      # True -> output PWM (-max_pwm..max_pwm)
        self.declare_parameter('four_wheel_drive', True) # Drive all 4 wheels [L, R, L, R]
        self.declare_parameter('swap_front_wheels', False) # Verified 1-by-1: CH0=FL, CH1=FR, CH2=BL, CH3=BR (all fwd)
        self.declare_parameter('max_pwm', 240)           # Peak PWM (matches ESP32 PWM_MAX=240)
        self.declare_parameter('min_pwm', 180)           # Minimum active motor PWM (180..240, never stalls/hums)
        self.declare_parameter('spin_pwm', 240)          # Full symmetric +/-240 tank-turn PWM for crisp 4WD in-place spins
        self.declare_parameter('ref_wheel_speed', 0.10)  # Wheel linear speed (m/s) that maps to max_pwm
        self.declare_parameter('rpm_gain', 4.0)
        self.declare_parameter('max_cmd', 240)
        self.declare_parameter('watchdog_sec', 0.5)

        self.wheel_radius = float(self.get_parameter('wheel_radius').value)
        self.track_width = float(self.get_parameter('track_width').value)
        self.use_raw_pwm = bool(self.get_parameter('use_raw_pwm').value)
        self.four_wheel_drive = bool(self.get_parameter('four_wheel_drive').value)
        self.swap_front_wheels = bool(self.get_parameter('swap_front_wheels').value)
        self.max_pwm = int(self.get_parameter('max_pwm').value)
        self.min_pwm = int(self.get_parameter('min_pwm').value)
        self.spin_pwm = int(self.get_parameter('spin_pwm').value)
        self.ref_wheel_speed = float(self.get_parameter('ref_wheel_speed').value)
        self.rpm_gain = float(self.get_parameter('rpm_gain').value)
        self.max_cmd = int(self.get_parameter('max_cmd').value)
        self.watchdog_sec = float(self.get_parameter('watchdog_sec').value)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        estop_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.vx = 0.0
        self.wz = 0.0
        self.estop = False
        self.last_cmd_time = self.get_clock().now()

        self.cmd_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10
        )
        self.estop_sub = self.create_subscription(
            Bool, '/amr/estop', self.estop_callback, estop_qos
        )
        self.wheel_cmds_pub = self.create_publisher(
            Int16MultiArray, '/wheel_cmds', qos
        )

        self.timer = self.create_timer(0.05, self.publish_wheel_cmds)  # 20 Hz
        mode_str = f'PWM (min={self.min_pwm}, max={self.max_pwm})' if self.use_raw_pwm else 'RPM'
        drive_str = '4WD' if self.four_wheel_drive else '2WD-rear'
        self.get_logger().info(
            f'Differential-drive controller running at 20 Hz '
            f'({drive_str}, {mode_str}, r={self.wheel_radius:.3f} m, track={self.track_width:.3f} m)'
        )

    def clamp(self, value):
        return max(min(int(round(value)), self.max_cmd), -self.max_cmd)

    def estop_callback(self, msg):
        self.estop = bool(msg.data)
        if self.estop:
            self.vx = 0.0
            self.wz = 0.0
            out = Int16MultiArray()
            out.data = [0, 0, 0, 0]
            self.wheel_cmds_pub.publish(out)
            self.get_logger().warn('EMERGENCY STOP engaged — wheel commands zeroed.')
        else:
            self.get_logger().info('Emergency stop released.')

    def cmd_vel_callback(self, msg):
        # Strictly differential drive: ignore linear.y
        if self.estop:
            self.vx = 0.0
            self.wz = 0.0
            return
        self.vx = msg.linear.x
        self.wz = msg.angular.z
        self.last_cmd_time = self.get_clock().now()
        if abs(self.vx) < 1e-4 and abs(self.wz) < 1e-4:
            out = Int16MultiArray()
            out.data = [0, 0, 0, 0]
            self.wheel_cmds_pub.publish(out)

    def rad_s_to_rpm(self, w):
        return w * 60.0 / (2.0 * math.pi)

    def speed_to_pwm(self, v_mps, in_place_spin=False):
        if abs(v_mps) < 0.005:
            return 0
        if in_place_spin:
            # Pure 4WD skid-steer rotation in place: symmetric +/-spin_pwm so neither side stalls
            return self.clamp(math.copysign(self.spin_pwm, v_mps))
        norm = min(1.0, abs(v_mps) / max(0.01, self.ref_wheel_speed))
        # Every active motor command stays strictly in [min_pwm (180) .. max_pwm (240)]
        mag = self.min_pwm + (self.max_pwm - self.min_pwm) * norm
        return self.clamp(math.copysign(mag, v_mps))

    def publish_wheel_cmds(self):
        now = self.get_clock().now()
        dt = (now - self.last_cmd_time).nanoseconds / 1e9

        if self.estop or dt > self.watchdog_sec:
            vx = 0.0
            wz = 0.0
        else:
            vx = self.vx
            wz = self.wz

        half_track = self.track_width / 2.0
        r = self.wheel_radius

        v_left = vx - half_track * wz
        v_right = vx + half_track * wz

        if self.use_raw_pwm:
            in_place = abs(vx) < 0.01 and abs(wz) >= 0.05
            cmd_left = self.speed_to_pwm(v_left, in_place_spin=in_place)
            cmd_right = self.speed_to_pwm(v_right, in_place_spin=in_place)
        else:
            w_left = v_left / r
            w_right = v_right / r
            cmd_left = self.clamp(self.rad_s_to_rpm(w_left) * self.rpm_gain)
            cmd_right = self.clamp(self.rad_s_to_rpm(w_right) * self.rpm_gain)

        out = Int16MultiArray()
        if self.four_wheel_drive:
            if self.swap_front_wheels:
                # CH0=physical FR, CH1=physical FL, CH2=physical BL, CH3=physical BR
                # -> Both left wheels (CH1, CH2) get cmd_left; both right wheels (CH0, CH3) get cmd_right!
                out.data = [cmd_right, cmd_left, cmd_left, cmd_right]
            else:
                out.data = [cmd_left, cmd_right, cmd_left, cmd_right]
        else:
            out.data = [0, 0, cmd_left, cmd_right]
        self.wheel_cmds_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = DiffDriveControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
