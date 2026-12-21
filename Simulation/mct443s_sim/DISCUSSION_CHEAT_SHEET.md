# MCT443s Discussion Cheat Sheet (Avoiding the 50% Conceptual Penalty)

This sheet maps every rubric item and every question raised by the TA directly to the exact files and parameters in `mct443s_sim`.

---

## 1. Motion Model (Differential Drive / Skid-Steer)
- **State vector:** $\mathbf{x} = [x, y, \theta]^T$ (plus velocities $v_x, \omega_z$ in the EKF's 15-state vector, constrained to 2D by `two_d_mode: true`).
- **Control inputs:** Linear velocity $v$ and angular velocity $\omega$ (or left/right wheel speeds $`\omega_L, \omega_R`$):

  $$v = \frac{r}{2}(\omega_R + \omega_L), \qquad \omega = \frac{r}{b}(\omega_R - \omega_L)$$

  where wheel radius $r = 0.0439\text{ m}$ and wheel separation $b = 0.2773\text{ m}$ (`config/joint_controller.yaml`).
- **Discrete-time kinematics:**

  $$x_{k+1} = x_k + v_k \cos(\theta_k)\,\Delta t$$
  $$y_{k+1} = y_k + v_k \sin(\theta_k)\,\Delta t$$
  $$\theta_{k+1} = \theta_k + \omega_k\,\Delta t$$

- **Outputs:** Filtered pose $`(x, y, \theta)`$ and body twist $`(v_x, \omega_z)`$ published on `/odometry/filtered` (and smoothed on `/odometry/filtered_clean`).

---

## 2. Probabilistic Noise & Uncertainty Modeling
Where noise enters the real system and our simulation (`urdf/robot.urdf` + `config/joint_controller.yaml`):

| Source | Type | Value in Our Simulation | Why It Matters |
| :--- | :--- | :--- | :--- |
| **IMU Gyroscope** | Gaussian + bias | $\sigma = 0.005\text{ rad/s}$, bias $0.0005$ | Causes heading drift if integrated alone |
| **IMU Accelerometer** | Gaussian + bias | $\sigma = 0.02\text{ m/s}^2$, bias $0.01$ | Noisy linear accel measurement |
| **Front LiDAR / ToF (×3)** | Gaussian range | $\sigma = 0.015\text{ m}$ (±1.5 cm) | Justifies **2-hit debouncing** in `obstacle_detection_node.py` |
| **Camera** | Gaussian pixel | $\sigma = 0.007$ | Justifies morphological open/close filtering in `lane_detection_node.py` |
| **Wheel Odometry ($R_\text{odom}$)** | Covariance diagonal | Pose `[1e-3, 1e-3, ..., 1e-2]`, Twist `[1e-3, ..., 1e-2]` | Wheel slip & quantization during turns |
| **Motion Model ($Q$)** | Process noise (15×15) | Explicit `process_noise_covariance` in `config/ekf.yaml` | Models slip & discretization error per step |

---

## 3. State Estimation: Extended Kalman Filter (`ekf_filter_node`)
- **Why EKF?** Raw wheel odometry drifts badly during 4-wheel skid-steer turns (wheel slip overestimates yaw and corrupts $`(x, y)`$). The IMU has gyro noise/drift. EKF fuses both probabilistically using a **Predict → Update** cycle:
  1. **Predict:** Propagate state $`\hat{\mathbf{x}}_{k|k-1} = f(\hat{\mathbf{x}}_{k-1}, \mathbf{u}_k)`$ and covariance $`P_{k|k-1} = F_k P_{k-1} F_k^T + Q`$.
  2. **Update:** Compute Kalman gain $`K_k = P_{k|k-1} H_k^T (H_k P_{k|k-1} H_k^T + R)^{-1}`$, then correct $`\hat{\mathbf{x}}_k`$ and $`P_k`$.
- **Key parameters in `config/ekf.yaml`:**
  - `odom0_config`: Fuses **ONLY $v_x$** (forward body velocity). We intentionally exclude wheel-odom `x, y, yaw` so skid-steer turn slip never corrupts position or heading.
  - `imu0_config`: Fuses **`yaw` and `vyaw` ($\omega_z$)** with `imu0_relative: true` to zero initial heading offset.
  - `process_noise_covariance` ($Q$): Higher $Q$ = trust sensors more; lower $Q$ = trust motion model / smooth more.
  - `initial_estimate_covariance` ($P_0$): Small diagonal (`1e-3` to `1e-4`) because spawn pose is known.
  - `two_d_mode: true`: Constrains the AMR to planar motion ($z = \text{roll} = \text{pitch} = 0$).
  - `publish_tf: true` (and `enable_odom_tf: false` in `joint_controller.yaml`): Ensures EKF is the **single authority** publishing `odom -> base_link`.

---

## 4. Camera Lane Detection (`lane_detection_node.py`)
- Crops bottom 55% ROI → converts BGR to HSV → thresholds black electrical tape (`S <= 100`, `V <= 65`).
- Morphological close + open removes camera noise and gaps.
- Picks the **nearest** left contour and **nearest** right contour relative to image center (so the 3rd outer tape on Task 2's 2-lane road never pulls the lane center).
- If only one boundary is visible, estimates the lane center using a perspective-scaled half-lane width (`confidence = 0.5`).
- Publishes normalized lateral error $e \in [-1, 1]$ on `/lane_detection/lane_info` and annotated overlay on `/lane_detection/debug_image`.

---

## 5. Control + State Estimation Integration
- **Task 1 (`motion_controller_node.py`):**
  - Combines **PID lateral control** on camera error $e$ with **IMU heading stabilization**:

    $$\omega_z = -\left(K_p e + K_i \int e\,dt + K_d \dot{e}\right) + K_\psi (\psi_\text{ref} - \psi_\text{IMU})$$

  - Adaptive forward speed slows down smoothly when $`|e|`$ grows.
  - If tape is briefly lost, holds straight on IMU yaw (`kp_yaw_hold`) for up to `1.5 s`.
  - Sole publisher to `/diff_drive_controller/cmd_vel` (clean actuator multiplexing).
- **Task 2 (`lane_switcher_node.py`):**
  - **100% sensor-triggered** (zero hardcoded distances/timers for obstacles).
  - Triggered by debounced `/obstacle_detected` from the narrow-beam front LiDAR/ToF array (`±0.05 rad` prevents false triggers from the adjacent lane).
  - State machine: `FOLLOW → TURN_OUT → CROSS_LANE → ALIGN → PASS_CLEAR → FOLLOW`.
  - Uses **state estimation** directly: during `CROSS_LANE`, integrates perpendicular lateral displacement using EKF-estimated forward speed and IMU yaw:

    $$\Delta y_\text{lat} = \sum |v_x| \sin(|\psi_\text{IMU} - \psi_\text{road}|)\,\Delta t$$

    pivots back to $`\psi_\text{road}`$ once the target lane center is reached, clears the obstacle, and hands control back to camera PID lane following.

---

## 6. Live Demo Checklist (20/20 Rubric)
1. **Task 1:** `ros2 launch mct443s_sim task1_sim.launch.py`
2. **Task 2:** `ros2 launch mct443s_sim task2_sim.launch.py`
3. **Camera & lane detection view:** `ros2 run rqt_image_view rqt_image_view` → select `/lane_detection/debug_image` (or launch with `show_debug:=true`).
4. **Nodes & topics graph:** `rqt_graph` (verify clean, readable topic connections with no dead/duplicate publishers).
5. **Show noise & EKF live:**
   ```bash
   ros2 topic echo /imu --field angular_velocity
   ros2 topic echo /odometry/filtered --field pose.pose.position
   ros2 topic echo /lane_detection/lane_info
   ros2 topic echo /obstacle_detected
   ```

---

## 7. Hardware Mapping (Thursday Pi 5 Demo — Same 6 TA Questions)
Our physical Raspberry Pi 5 stack (`Hardware/`) mirrors the exact same probabilistic architecture as the simulation:

| TA Question | Physical Hardware Implementation (`Hardware/`) |
| :--- | :--- |
| **1. Motion Model (Inputs & Outputs)** | Differential-drive rear wheels (`mecanum_controller_pkg/mecanum_controller_node.py` & `imu_pkg/ekf_node.py`): inputs $\omega_L, \omega_R$ from rear wheel encoders (`/encoder_feedback`, $r = 0.04\text{ m}$, track $= 0.20\text{ m}$), state $[x, y, \theta]^T$ with $v_y \equiv 0$. |
| **2. Motion Model Noise ($Q$)** | `imu_pkg/ekf_node.py`: explicit process noise $Q = \operatorname{diag}(q_x, q_y, q_\psi) = \operatorname{diag}(0.01, 0.01, 0.02)$ modeling rear-wheel slip and discrete-time integration error. |
| **3. Sensor Noise ($R$)** | MPU6050 gyro bias calibrated over 200 stationary samples + low-pass ($\alpha = 0.8$) and complementary filter ($\alpha = 0.98$) in `imu_pkg/imu_node.py`; EKF yaw measurement noise $R = [r_\psi] = [0.03]$ in `ekf_node.py`; VL53L0X ToF + IR obstacle 2-hit debouncing in `my_auto_sensors/obstacle_detect.py`; OpenCV morphological open/close filtering in `camera_pkg/lane_detection_node.py`. |
| **4. State Estimation (2D EKF)** | `imu_pkg/ekf_node.py` (enabled by default in `task1.launch.py` and `task2.launch.py` via `use_ekf:=true`): **Predict** propagates $[x, y, \theta]^T$ and $P = F P F^T + Q$ using encoder $v_x$ + IMU gyro $\omega_z$; **Update** computes Kalman gain $K = P H^T (H P H^T + R)^{-1}$ to correct yaw from `/imu/data` and publishes `/odom` + `odom -> base_link` TF. |
| **5. Tuning $Q$ vs. $R$** | Increasing `q_x, q_y, q_yaw` trusts IMU measurements more; increasing `r_yaw` trusts the wheel-odometry/gyro prediction more and smooths noisy heading spikes. Initial covariance $P_0 = \operatorname{diag}(0.05, 0.05, 0.10)$. |
| **6. Control + State Estimation (Task 1 & Task 2)** | **Task 1 (`navigation_pkg/line_follower.py`):** Camera PID lateral control + IMU heading stabilization + adaptive speed control + IMU heading hold on brief tape dropout. **Task 2 (`obstacle_avoid_node.py` + `position_pid_node.py`):** 100% sensor-triggered (`/obstacle_detected` from VL53L0X/IR) closed-loop 45° diagonal 40 cm lane switch driven directly by EKF `/odom` pose and yaw (zero hardcoded obstacle timers/distances). |
