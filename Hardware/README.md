# MCT443s Hardware Packages (Raspberry Pi 5 + ROS 2 Jazzy)

## Packages
- `camera_pkg`: `camera_publisher` (Pi 5 CSI via `rpicam-vid` / Docker TCP bridge or V4L2 USB fallback) and `lane_detection_node` (camera-only black electrical tape detection).
- `imu_pkg`: `imu_node` (MPU6050 on I2C Bus 1, `0x68`), `ekf_node` (2D Differential-Drive EKF), and `position_pid_node`.
- `mecanum_controller_pkg`: `mecanum_controller_node` (rear-wheel differential-drive `/cmd_vel` -> `/wheel_cmds`) and `mecanum_odometry_node` (encoder + IMU yaw odometry -> `/odom` + TF).
- `my_auto_sensors`: `obstacle_detect.py` (VL53L0X ToF LiDAR on I2C `0x29` + optional 4x IR obstacle proximity on BCM GPIO `4, 14, 15, 17`), plus `tof.py` and `multi_ir.py` test utilities.
- `navigation_pkg`: `line_follower` (PID lateral control + IMU heading stabilization + adaptive speed), `obstacle_avoid_node` (sensor-triggered Task 2 lane switching), and launch files (`task1.launch.py`, `task2.launch.py`, `full_robot.launch.py`).

## Raspberry Pi 5 Wiring (40-Pin Header)
| Device | Signal | BCM GPIO | Physical Pin | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **MPU6050 (IMU)** | `SDA` / `SCL` | GPIO 2 / GPIO 3 | Pin 3 / Pin 5 | I2C Bus 1 (`0x68`), `VCC` -> 3.3V (Pin 1), `GND` -> Pin 6 |
| **VL53L0X ×3 (Left / Center / Right)** | `SDA` / `SCL` + `XSHUT` | GPIO 2 / GPIO 3; `XSHUT` = GPIO 27, 22, 23 | Pin 3 / Pin 5; `XSHUT` = Pins 13, 15, 16 | Shared I2C Bus 1 (`0x30`, `0x31`, `0x32` via `XSHUT`), `VIN` -> 3.3V, `GND` -> GND |
| **IR Proximity 1..4** *(obstacle only)* | `OUT` | GPIO 4, 14, 15, 17 | Pins 7, 8, 10, 11 | Active-LOW, 3.3V logic; UART serial console disabled on GPIO 14/15 |
| **Pi Camera** | Ribbon | MIPI CSI-2 | CAM/DISP port | Streamed into Docker by `pi-camera-bridge.service` (`127.0.0.1:8554`) |
| **ESP (Motors & Encoders)** | USB / Wi-Fi | *(USB port)* | Pi USB port | ROS 2 `/wheel_cmds` & `/encoder_feedback` (`BEST_EFFORT` QoS) |

## Build & Run (Ubuntu 24.04 / ROS 2 Jazzy)
```bash
cd ~/autonomous_ws
colcon build --symlink-install
source install/setup.bash

# Task 1 (Single-lane 40 cm x 10 m lane following)
ros2 launch navigation_pkg task1.launch.py

# Task 2 (Two-lane 40 cm obstacle avoidance with lane switching)
ros2 launch navigation_pkg task2.launch.py

# Start / stop autonomous motion:
ros2 topic pub --once /gui_command std_msgs/msg/String "{data: auto}"
ros2 topic pub --once /gui_command std_msgs/msg/String "{data: stop}"
```
