% params.m - every number used by the model, in one struct "p".
% Runs automatically when you press Run in amr_sim.slx.
% Pick the task first:  task = 1  (lane following)  or  task = 2  (obstacles)

if ~exist('task', 'var'), task = 1; end

dt = 0.05;                      % time step [s] (20 Hz, same as the ROS nodes)
p = struct();
p.dt = dt;
p.task = task;

% Track (from the project brief)
p.lane_width   = 0.40;          % [m] use 0.50 to match the Gazebo worlds
p.track_length = 10;            % [m]
p.box_x = [4 8];                % obstacle distances from start [m]
p.box_y = [-1 1]*p.lane_width/2;% box 1 in right lane, box 2 in left lane
p.box_size = 0.24;              % [m]

% Robot (same values as joint_controller.yaml)
p.r = 0.0439;                   % wheel radius [m]
p.b = 0.2773;                   % wheel separation [m]
p.front = 0.20;                 % robot centre to obstacle sensor [m]

% Sensor noise (standard deviations)
p.std_v    = 0.01;              % encoder speed [m/s]
p.std_gyro = 0.005;             % gyro [rad/s]
p.bias_gyro = 0.01;             % gyro bias [rad/s] (makes gyro-only heading drift)
p.std_yaw  = 0.02;              % IMU yaw [rad]
p.std_lane = 0.003;             % camera lane error [m]
p.std_dist = 0.015;             % obstacle sensor [m]
p.noise_mean = [0 p.bias_gyro 0 0 0];
p.noise_var  = [p.std_v p.std_gyro p.std_yaw p.std_lane p.std_dist].^2;

% EKF
p.Q = diag([1e-6 1e-6 1e-6]);   % motion model noise (bigger = trust sensors more)
p.R = p.std_yaw^2;              % IMU yaw noise      (bigger = trust model more)

% Lane following: PID on lane error + heading correction
p.look_ahead = 0.30;            % camera looks this far ahead [m]
p.Kp = 2.5;  p.Ki = 0.1;  p.Kd = 0.3;
p.K_yaw = 1.0;
p.v_max = 0.45;  p.v_min = 0.18;% [m/s]
p.K_slow = 5;                   % slow down when the lane error grows
p.w_max = 1.0;                  % turn rate limit [rad/s]

% Lane switching (Task 2)
p.trigger    = 0.95;            % switch when an obstacle is closer than this [m]
p.turn_angle = deg2rad(20);     % gentle, so the wheels stay off the outer tape
p.stop_early = 0.02;            % stop crossing 2 cm early to avoid overshoot [m]
p.angle_tol  = 0.04;            % [rad]
p.K_turn     = 2.8;
p.v_cross    = 0.32;            % speed while crossing [m/s]
p.v_pass     = 0.38;            % speed while passing [m/s]
p.pass_dist  = 0.65;            % drive this far before following the lane again [m]

% Start: robot placed slightly off centre and slightly rotated
if task == 1, y_lane = 0; else, y_lane = -p.lane_width/2; end
p.start_guess = [0; y_lane; 0];                 % what the EKF believes
p.start_true  = p.start_guess + [0; 0.03; 0.05];% where the robot really is
clear y_lane
