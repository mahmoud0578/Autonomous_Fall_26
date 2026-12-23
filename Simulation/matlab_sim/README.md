# MATLAB/Simulink simulation (optional part, Section 5.7)

Simulates Task 1 (lane following) and Task 2 (obstacle avoidance) with a differential-drive robot.
Needs MATLAB R2024b or newer with Simulink and Stateflow.

## Run it
- **Both tasks + plots:** open this folder in MATLAB and run `run_sim`
- **One task by hand:** type `task = 1` or `task = 2`, open `amr_sim.slx`, press Run

## Files
| File | What it is |
|---|---|
| `params.m` | Every number used by the model |
| `amr_sim.slx` | The model |
| `run_sim.m` | Runs both tasks and saves `task1_results.png`, `task2_results.png` |

## How to trace the model
Double-click any block to read it. Matching tags such as `[est]` are the same signal.

| Order | Block | Job |
|---|---|---|
| 1 | Sensors | True motion + noise -> encoder speed, gyro, IMU heading, lane error, obstacle distance |
| 2 | EKF | Predicts with encoder speed + gyro, corrects with IMU heading -> `est = [x; y; heading]` |
| 3 | Lane follower | PID on lane error + heading correction -> `[v; w]` |
| 4 | Lane switcher | Stateflow: FOLLOW -> TURN_OUT -> CROSS_LANE -> ALIGN -> PASS_CLEAR |
| 5 | Motion controller | Picks the command (stop / lane switch / lane follow) -> wheel speeds |
| 6 | Robot kinematics + Integrate | Wheel speeds -> new position |

Lane changes are triggered only by the obstacle sensor (two readings in a row under 0.95 m).

## Simplifications
- No camera images: the lane error is calculated from the robot's position, plus noise.
- No wheel slip or motor dynamics, only a one-step (0.05 s) delay.
- The EKF gets no direct position measurement, so x and y can drift slowly.

## Differences from the ROS/Gazebo package
- Lanes are 0.40 m (project brief); the Gazebo worlds use 0.50 m. Change `p.lane_width` in `params.m`.
- The lane switch uses 20 degrees instead of 45, so the wheels do not cross the outer tape in a 0.40 m lane.
- Lane error is in metres, not pixels, so the PID gains are different.
