# MCT443s Design of Autonomous Systems — Autonomous Mobile Robot (AMR)

Complete **ROS 2 Jazzy** simulation and **Raspberry Pi 5** hardware repository for the **MCT443s Autonomous Mobile Robot** course project (**Task 1: Lane Following** and **Task 2: Sensor-Triggered Obstacle Avoidance with Lane Switching**).

---

## Repository Structure

```text
Autonomous_Fall_26/
├── README.md                              # Project overview & quick start (this file)
├── Simulation/
│   └── mct443s_sim/                       # Main ROS 2 Jazzy + Gazebo simulation package
│       ├── config/                        # ekf.yaml (robot_localization EKF) & joint_controller.yaml
│       ├── launch/                        # task1_sim.launch.py, task2_sim.launch.py, display_rviz.launch.py
│       ├── scripts/                       # lane_detection, obstacle_detection, lane_switcher, motion_controller, odom_filter
│       ├── urdf/ & meshes/                # Differential-drive robot URDF + STL meshes (with Gaussian sensor noise)
│       ├── world/                         # task1_world.sdf (10 m single lane) & task2_world.sdf (10 m two-lane + obstacles)
│       ├── DISCUSSION_CHEAT_SHEET.md      # TA discussion reference (motion model, Q/R noise, EKF, Task 1 & 2)
│       └── README.md                      # Simulation build & run instructions
└── Hardware/                              # Raspberry Pi 5 (Ubuntu 24.04 + ROS 2 Jazzy) deployment packages
    ├── camera_pkg/                        # Pi 5 CSI camera publisher + OpenCV black-tape lane detection
    ├── Navigation/
    │   ├── imu_pkg/                       # MPU6050 I2C driver, 2D Differential-Drive EKF, and Position PID
    │   ├── mecanum_controller_pkg/        # Rear-wheel differential-drive controller (/wheel_cmds) & odometry
    │   ├── my_auto_sensors/               # VL53L0X ToF LiDAR + optional IR obstacle proximity detector
    │   └── navigation_pkg/                # PID lane follower, Task 2 lane switcher, and task1/task2 launch files
    ├── docker/                            # Ubuntu 24.04 + ROS 2 Jazzy Dockerfile & launcher for Raspberry Pi 5
    └── README.md                          # Pi 5 wiring diagram, build steps, and hardware run commands
```

---

## Quick Start — Simulation (ROS 2 Jazzy + Gazebo)

```bash
# Build simulation package in your ROS 2 workspace
cd ~/ros2_ws
colcon build --packages-select mct443s_sim --symlink-install
source install/setup.bash

# Task 1: 10 m x 40 cm single-lane camera + IMU lane following
ros2 launch mct443s_sim task1_sim.launch.py

# Task 2: 10 m two-lane obstacle avoidance (Right @ 4 m, Left @ 8 m)
ros2 launch mct443s_sim task2_sim.launch.py

# Inspect ROS 2 node/topic graph & live camera overlay
rqt_graph
ros2 run rqt_image_view rqt_image_view   # select /lane_detection/debug_image
```

See [Simulation/mct443s_sim/README.md](Simulation/mct443s_sim/README.md) and [Simulation/mct443s_sim/DISCUSSION_CHEAT_SHEET.md](Simulation/mct443s_sim/DISCUSSION_CHEAT_SHEET.md) for full details.

---

## Quick Start — Physical Robot (Raspberry Pi 5 + ROS 2 Jazzy)

All hardware launch files run the **2D Differential-Drive EKF (`imu_pkg/ekf_node`)** by default (`use_ekf:=true`).

```bash
# On the Pi 5 (inside Ubuntu 24.04 + ROS 2 Jazzy container)
ubuntu-ros2
cd ~/autonomous_ws
colcon build --symlink-install
source install/setup.bash

# Task 1 (Lane Following)
ros2 launch navigation_pkg task1.launch.py

# Task 2 (Obstacle Avoidance with Lane Switching)
ros2 launch navigation_pkg task2.launch.py

# Start / stop autonomous driving
ros2 topic pub --once /gui_command std_msgs/msg/String "{data: auto}"
ros2 topic pub --once /gui_command std_msgs/msg/String "{data: stop}"
```

See [Hardware/README.md](Hardware/README.md) for the complete 40-pin Raspberry Pi 5 wiring table (MPU6050 `0x68`, 3× VL53L0X `0x30/0x31/0x32` with `XSHUT` on GPIO `27/22/23`, 4× IR proximity GPIO `4/14/15/17`, CSI camera, and ESP USB bridge).
