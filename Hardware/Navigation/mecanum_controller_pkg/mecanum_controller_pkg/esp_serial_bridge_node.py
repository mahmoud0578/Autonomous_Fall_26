#!/usr/bin/env python3
"""
MCT443s ESP32-S3 USB-Serial ROS 2 Bridge Node.

Drop-in replacement for micro-ROS serial agent using the ESP-IDF v6.1 firmware
protocol (115200 8N1 on /dev/ttyACM* or /dev/ttyUSB*):
  - Subscribes: /wheel_cmds       (std_msgs/Int16MultiArray, BEST_EFFORT) -> "W fl fr bl br\n"
  - Publishes:  /encoder_feedback (std_msgs/Int16MultiArray, BEST_EFFORT) <- "E fl fr bl br ..."
"""

import glob
import threading
import time
import serial

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Int16MultiArray


class EspSerialBridgeNode(Node):
    def __init__(self):
        super().__init__('esp_serial_bridge_node')

        self.declare_parameter('port', 'auto')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('command_mode', 'pwm')  # 'pwm' -> 'P fl fr bl br', 'rpm' -> 'W fl fr bl br'

        self.port_param = str(self.get_parameter('port').value)
        self.baud = int(self.get_parameter('baud').value)
        self.command_mode = str(self.get_parameter('command_mode').value).strip().lower()

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        estop_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.estop = False
        self.enc_pub = self.create_publisher(Int16MultiArray, '/encoder_feedback', qos)
        self.cmd_sub = self.create_subscription(
            Int16MultiArray, '/wheel_cmds', self.wheel_cmds_cb, qos
        )
        self.estop_sub = self.create_subscription(
            Bool, '/amr/estop', self.estop_cb, estop_qos
        )

        self.ser = None
        self.ser_lock = threading.Lock()
        self.running = True
        self.active_port = None

        self.io_thread = threading.Thread(target=self._serial_loop, daemon=True)
        self.io_thread.start()
        self.get_logger().info(
            f'ESP32-S3 serial bridge started (port={self.port_param}, baud={self.baud}, mode={self.command_mode})'
        )

    def _find_port(self):
        if self.port_param != 'auto':
            return self.port_param
        candidates = sorted(glob.glob('/dev/ttyACM*') + glob.glob('/dev/ttyUSB*'))
        return candidates[0] if candidates else None

    def _close_serial(self):
        with self.ser_lock:
            if self.ser is not None:
                try:
                    self.ser.write(b'S\n')
                except Exception:
                    pass
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
                self.active_port = None

    def estop_cb(self, msg: Bool):
        self.estop = bool(msg.data)
        if self.estop:
            with self.ser_lock:
                if self.ser is not None:
                    try:
                        self.ser.write(b'S\n')
                    except Exception:
                        pass
            self.get_logger().warn('EMERGENCY STOP engaged — sent S to ESP32-S3.')
        else:
            self.get_logger().info('Emergency stop released on ESP32-S3 bridge.')

    def wheel_cmds_cb(self, msg: Int16MultiArray):
        if len(msg.data) < 4:
            return
        if self.estop:
            line = 'S\n'
        else:
            d0, d1, d2, d3 = int(msg.data[0]), int(msg.data[1]), int(msg.data[2]), int(msg.data[3])
            if d0 == 0 and d1 == 0 and d2 == 0 and d3 == 0:
                line = 'S\n'
            else:
                prefix = 'P' if self.command_mode == 'pwm' else 'W'
                line = f'{prefix} {d0} {d1} {d2} {d3}\n'
        with self.ser_lock:
            if self.ser is not None:
                try:
                    self.ser.write(line.encode('ascii'))
                except Exception:
                    pass

    def _serial_loop(self):
        warned = False
        while self.running:
            port = self._find_port()
            if not port:
                if not warned:
                    self.get_logger().warn(
                        'Waiting for ESP32-S3 USB serial port (/dev/ttyACM* or /dev/ttyUSB*)...'
                    )
                    warned = True
                time.sleep(1.5)
                continue

            try:
                ser = serial.Serial(port, self.baud, timeout=0.2)
                ser.reset_input_buffer()
                with self.ser_lock:
                    self.ser = ser
                    self.active_port = port
                warned = False
                self.get_logger().info(f'Connected to ESP32-S3 on {port} @ {self.baud} baud')

                while self.running:
                    raw = ser.readline()
                    if not raw:
                        continue
                    text = raw.decode('ascii', errors='ignore').strip()
                    if not text.startswith('E '):
                        continue
                    parts = text.split()
                    if len(parts) >= 5:
                        try:
                            out = Int16MultiArray()
                            out.data = [
                                int(parts[1]),
                                int(parts[2]),
                                int(parts[3]),
                                int(parts[4]),
                            ]
                            self.enc_pub.publish(out)
                        except ValueError:
                            pass
            except Exception as e:
                self.get_logger().warn(f'ESP32-S3 serial disconnected ({port}): {e}')
                self._close_serial()
                time.sleep(1.5)

    def destroy_node(self):
        self.running = False
        self._close_serial()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = EspSerialBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
