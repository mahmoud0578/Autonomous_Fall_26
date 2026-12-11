# MCT443s Autonomous Mobile Robot — ROS2 + Gazebo Simulation

Complete ROS2 (Jazzy) + Gazebo (`ros_gz_sim`) simulation package (`mct443s_sim`) implementing **Task 1 (Lane Following)** and **Task 2 (Obstacle Avoidance with Lane Switching)** according to the **MCT443s Design of Autonomous Systems** specification.

## Track & Robot Specifications Implemented
- **Robot:** Differential-drive AMR (`wheel_separation = 0.2773 m`, ≤ 30 cm max width) with simulated **Camera** (downward-pitched 640×480), **IMU** (50 Hz), **3-beam Front LiDAR/ToF Obstacle Array** (20 Hz), and **Wheel Encoders** (`diff_drive_controller`). IR line-following sensors are removed per project rules.
- **Task 1 (`task1_world.sdf`):** 10 m straight single lane, **40 cm wide**, **black electrical tape** boundaries on light floor.
- **Task 2 (`task2_world.sdf`):** 10 m straight two-lane road (**40 cm each**), black electrical tape boundaries, **Obstacle 1** in the right lane at **4.0 m**, **Obstacle 2** in the left lane at **8.0 m**.

## ROS2 Node Architecture
| Node | Subscribes | Publishes | Role |
| :--- | :--- | :--- | :--- |
| `lane_detection_node` | `/camera/image_raw` | `/lane_detection/lane_info`, `/lane_detection/debug_image` | OpenCV black-tape detection (nearest left/right contours) |
| `obstacle_detection_node` | `/tof_front_{left,center,right}` | `/obstacle_detected`, `/obstacle_distance` | Debounced front obstacle detection |
| `ekf_filter_node` (`robot_localization`) | `/diff_drive_controller/odom`, `/imu` | `/odometry/filtered`, TF `odom -> base_link` | Wheel odometry + IMU sensor fusion |
| `odom_filter_node` | `/odometry/filtered` | `/odometry/filtered_clean` | Low-pass + deadband smoothing |
| `lane_switcher_node` (Task 2) | `/obstacle_detected`, `/odometry/filtered`, `/imu` | `/avoidance_active`, `/avoidance_cmd_vel`, `/active_lane` | Sensor-triggered diagonal 40 cm lane switch (`FOLLOW → TURN_OUT → CROSS_LANE → ALIGN → PASS_CLEAR`) |
| `motion_controller_node` | `/lane_detection/lane_info`, `/imu`, `/odometry/filtered`, `/avoidance_*` | `/diff_drive_controller/cmd_vel` | PID lateral control + IMU heading stabilization + 10 m auto-stop |

## Build & Run (Ubuntu 24.04 / ROS2 Jazzy)

```bash
# 1. Install ROS2 dependencies (if not already installed)
sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-robot-localization \
  ros-jazzy-cv-bridge \
  python3-opencv

# 2. Build the workspace
cd ros2_ws
colcon build --symlink-install
source install/setup.bash

# 3. Run Task 1 (Lane Following)
ros2 launch mct443s_sim task1_sim.launch.py

# 4. Run Task 2 (Obstacle Avoidance with Lane Switching)
ros2 launch mct443s_sim task2_sim.launch.py

# Optional: show OpenCV lane-mask debug windows
ros2 launch mct443s_sim task2_sim.launch.py show_debug:=true
```

## Useful Commands for Project Discussion (Section 8)
```bash
# Visualize the live ROS2 node & topic graph
rqt_graph

# Inspect live topics
ros2 topic echo /lane_detection/lane_info
ros2 topic echo /obstacle_detected
ros2 topic echo /active_lane
ros2 topic echo /odometry/filtered
```
