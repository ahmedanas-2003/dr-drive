function P = amr_params(error_mode, speed_mode)
% AMR_PARAMS  Single-Source-of-Truth (SSOT) parameters for AMR-LNS (dr-drive).
%
%   P = amr_params()                         % defaults: 'realistic', 'race'
%   P = amr_params('ideal', 'safe')
%   P = amr_params('realistic', 'adaptive')
%   P = amr_params('stress', 'race')
%
% Physical, geometry, localization, and control parameters mirror:
%   - config/robot_params.yaml
%   - config/lane_geometry.yaml
%   - config/control_gains.yaml
%   - config/localization.yaml
%   - config/obstacle_detection.yaml
%   - ros2_ws/src/amr_description/urdf/dr-drive.urdf
%
% Error modes:
%   'ideal'     - Zero initial offset, zero sensor noise/bias, ideal motors
%   'realistic' - Representative hardware non-idealities (initial offset,
%                 camera/IMU/encoder/ultrasonic noise + latency, gyro bias,
%                 wheel slip, L/R motor mismatch, motor lag, floor bump)
%   'stress'    - Worst-case robustness test (1.5x realistic disturbances)
%
% Speed modes:
%   'safe'      - 0.60 m/s baseline (Run 1 guaranteed pass)
%   'race'      - 1.00 m/s constant target (matches config/control_gains.yaml)
%   'adaptive'  - 1.30 m/s straight cruise, 0.85 m/s during lane changes (Run 2/3)

if nargin < 1 || isempty(error_mode)
    error_mode = 'realistic';
end
if nargin < 2 || isempty(speed_mode)
    speed_mode = 'race';
end

%% 1. Physical Robot Parameters (from dr-drive.urdf & config/robot_params.yaml)
P.L          = 0.2168;      % Wheelbase / wheel separation (m)
P.r          = 0.0443;      % Measured JetBot STL wheel radius (m)
P.M_base     = 1.5374;      % Chassis mass (kg)
P.M_wheel    = 0.095008;    % Single drive wheel mass (kg)
P.M_caster   = 0.005;       % Front caster ball mass (kg)
P.M          = P.M_base + 2 * P.M_wheel + P.M_caster; % Total mass = 1.7324 kg
P.Izz        = 0.0079618;   % Yaw moment of inertia (kg*m^2)

% Robot footprint (matches dr-drive.urdf, run_checker.py, fake_world.py)
P.half_width = 0.1234;      % Wheel outer face from centerline (m)
P.front_ext  = 0.212;       % Body extent ahead of rear axle (m)
P.rear_ext   = 0.047;       % Body extent behind rear axle (m)
P.half_len   = 0.130;       % Half chassis length for bounding box check (m)
P.sensor_x   = 0.120;       % Ultrasonic/camera mounting ahead of base_link (m)
P.ticks_rev  = 1024;        % Wheel encoder resolution (ticks/rev)

% Actuator limits (config/robot_params.yaml & config/control_gains.yaml)
P.v_max      = 2.10;        % Max linear velocity (m/s)
P.omega_max  = 2.00;        % Max angular velocity (rad/s)
P.a_max      = 1.50;        % Max longitudinal acceleration (m/s^2)
P.wheel_wmax = (P.v_max + 0.5 * P.L * P.omega_max) / P.r; % rad/s

%% 2. Track & Obstacle Geometry (config/lane_geometry.yaml — canonical rules)
P.lane_width    = 0.40;     % Single lane width (m)
P.track_length  = 10.0;     % Track length (m)
P.finish_margin = 0.80;     % Margin past 10 m to guarantee clearing finish line even under 6% wheel slip
P.finish_dist   = P.track_length + P.finish_margin;
P.tape_half     = 0.01;     % 2 cm black electrical tape (half-width = 1 cm)
P.max_offset    = P.lane_width / 2 - P.tape_half - P.half_width; % 0.0666 m (6.66 cm)

% Task 2 fixed obstacles: [x_center, y_center] (right lane y=0, left lane y=+0.40)
P.obs_positions = [4.0, 0.0;
                   8.0, 0.40];
P.obs_box_size  = 0.25;     % Gazebo world obstacle box size (m)
P.obs_safety_box = 0.30;    % Conservative collision envelope (m)

%% 3. Controller Parameters (mirrors config/control_gains.yaml & amr_control)
% Stanley lateral control: omega = k_heading * (e_psi + atan2(k_ct * e_y, k_soft + |v|))
P.k_cross_track = 2.6;      % Cross-track gain (fast convergence from initial offset & bumps)
P.k_heading     = 2.2;      % Heading damping gain
P.k_soft        = 0.40;     % Softening constant (m/s)

% Longitudinal speed PI with anti-windup (amr_control/control_law.py)
P.kp_v          = 0.45;
P.ki_v          = 1.00;

% Inner-loop yaw-rate stabilization PI (uses EKF/IMU omega_est to reject
% L/R motor mismatch, asymmetric wheel slip, and floor bump yaw kicks)
P.kp_w          = 0.85;
P.ki_w          = 5.00;
P.w_int_max     = 0.80;      % Anti-windup clamp (rad/s)

% Speed schedule mode
P.speed_mode = speed_mode;
switch lower(speed_mode)
    case 'safe'
        P.v_target      = 0.60;   % Straight cruise speed (m/s)
        P.v_lane_change = 0.55;   % Lane-change speed (m/s)
        P.adaptive_speed = false;
    case 'race'
        P.v_target      = 1.00;   % Mirrors config/control_gains.yaml
        P.v_lane_change = 0.80;   % Smooth controlled lane-change speed
        P.adaptive_speed = false;
    case 'adaptive'
        P.v_target      = 1.30;   % High-speed straight cruise (Run 2/3)
        P.v_lane_change = 0.75;   % Controlled lane-change speed for 0 tape touches
        P.adaptive_speed = true;
    otherwise
        error('amr_params:InvalidSpeedMode', 'Unknown speed_mode: %s', speed_mode);
end
P.v_err_slowdown_gain = 4.0; % Reduces v smoothly when |e_y| > 2.5 cm in adaptive mode

% Quintic lane-change parameters (config/control_gains.yaml & config_loader.py)
P.lc_length_min     = 1.05;  % Minimum S-curve forward length (m)
P.lc_trigger_min    = 1.25;  % Minimum obstacle trigger distance (m)
P.lc_max_yaw_rate   = 2.00;  % rad/s
P.lc_clearance      = 0.25;  % Clearance before obstacle at end of lane change (m)
P.lc_settle_tol     = 0.035; % Accepted lateral offset to finish change (m)
P.lc_settle_extra   = 0.45;  % Max extra travel to settle (m)
P.obs_confirm_hits  = 3;     % Ultrasonic debounce hits (config/obstacle_detection.yaml)
P.obs_clear_misses  = 3;
P.obs_filter_win    = 5;     % Median filter window (samples)
P.obs_period        = 0.10;  % 10 Hz ultrasonic rate (s)
P.obs_detect_delay  = 0.20;  % Median filter effective delay (s)
P.obs_stop_dist     = 0.30;  % Emergency stop distance (m)
P.obs_max_range     = 4.00;  % HC-SR04 max range (m)
P.obs_min_range     = 0.05;  % HC-SR04 min valid range (m)
P.us_half_angle     = deg2rad(15); % HC-SR04 beam half-angle

% Compute speed-scaled lane-change length and trigger distance (exact match to config_loader.py)
v_lc_design = P.v_lane_change;
if ~P.adaptive_speed
    v_lc_design = P.v_target;
end
quintic_peak_bend = 10 * sqrt(3) / 3; % ~5.7735
P.change_length = max(P.lc_length_min, ...
    sqrt(v_lc_design * P.lane_width * quintic_peak_bend / (0.8 * P.lc_max_yaw_rate)));
reaction_s = P.obs_confirm_hits * P.obs_period + P.obs_detect_delay;
P.trigger_distance = max(P.lc_trigger_min, ...
    P.change_length + P.v_target * reaction_s + P.lc_clearance);
P.obs_detect_dist = max(2.50, P.trigger_distance + 0.35);

%% 4. 5-State 2D EKF Parameters (mirrors config/localization.yaml)
% State: x = [px, py, theta, v, omega]'
P.ekf.p0_diag      = [0.01, 0.01, 0.01, 0.05, 0.05];
P.ekf.q_diag       = [0.005, 0.005, 0.002, 0.10, 0.10];
P.ekf.r_odom_v     = 0.02;   % Wheel odometry linear speed variance (m/s)^2
P.ekf.r_odom_omega = 0.15;   % Wheel odometry yaw-rate variance (rad/s)^2 (trust gyro more)
P.ekf.r_imu_omega  = 0.005;  % IMU gyro-Z variance (rad/s)^2
P.ekf.r_cam_y      = 0.0004; % Optional camera lateral measurement variance (m^2)
P.ekf.r_cam_theta  = 0.0025; % Optional camera heading measurement variance (rad^2)
P.ekf.bias_cal_time = 1.0;   % Stationary gyro-Z bias calibration time (s)

%% 5. Simulation Timing (matches Simulink ode4 Fixed-Step 0.02 s = 50 Hz)
P.dt        = 0.02;          % Plant & EKF simulation step (50 Hz)
P.dt_ctrl   = 0.02;          % Controller step (50 Hz in Simulink; 20 Hz option)
P.dt_cam    = 1 / 30;        % Camera frame rate (30 Hz)
P.dt_us     = 0.10;          % Ultrasonic rate (10 Hz)
P.t_max     = 35.0;          % Max simulation duration (s)

%% 6. Non-Ideal Error & Disturbance Model (Addresses Discussion #1 Feedback)
P.error_mode = error_mode;
E = struct();
switch lower(error_mode)
    case 'ideal'
        % Initial pose error
        E.init_y            = 0.0;
        E.init_theta        = 0.0;
        % Sensor errors (Camera, IMU, Wheel Encoders, Ultrasonic)
        E.cam_y_sigma       = 0.0;
        E.cam_theta_sigma   = 0.0;
        E.cam_delay_s       = 0.0;
        E.cam_dropout_prob  = 0.0;
        E.imu_gyro_bias     = 0.0;
        E.imu_gyro_drift    = 0.0;
        E.imu_gyro_sigma    = 0.0;
        E.enc_vel_sigma     = 0.0;
        E.enc_quantize      = false;
        E.us_range_sigma    = 0.0;
        E.us_dropout_prob   = 0.0;
        % Plant / actuator errors
        E.motor_tau         = 0.0;      % Instantaneous motor response
        E.motor_gain_L      = 1.0;
        E.motor_gain_R      = 1.0;
        E.wheel_slip_L      = 0.0;      % Longitudinal slip fraction
        E.wheel_slip_R      = 0.0;
        E.motor_deadzone    = 0.0;      % rad/s deadzone
        % External floor bump disturbance
        E.bump_enabled      = false;
        E.bump_x            = [2.2, 6.0];
        E.bump_width        = 0.18;
        E.bump_yaw_kick     = [0.0, 0.0]; % rad/s transient yaw disturbance
        E.bump_lat_vel      = [0.0, 0.0]; % m/s lateral skid impulse

    case 'realistic'
        % Non-zero initial misalignment (proves Task 1 transient convergence!)
        E.init_y            = 0.032;          % +3.2 cm initial lateral error
        E.init_theta        = deg2rad(3.0);   % +3.0 deg initial heading error
        % Camera lane-detection errors
        E.cam_y_sigma       = 0.007;          % 7 mm lateral std dev
        E.cam_theta_sigma   = deg2rad(1.2);   % 1.2 deg heading std dev
        E.cam_delay_s       = 0.06;           % ~2 frames processing latency (60 ms)
        E.cam_dropout_prob  = 0.02;           % 2% missed frame rate
        % IMU gyroscope errors (typical MPU6050/MPU9250)
        E.imu_gyro_bias     = 0.035;          % +2.0 deg/s turn-on bias (removed by startup cal)
        E.imu_gyro_drift    = 0.0015;         % Slow random walk bias drift (rad/s/sqrt(s))
        E.imu_gyro_sigma    = 0.015;          % White noise std dev (rad/s)
        % Wheel encoders & slip
        E.enc_vel_sigma     = 0.03;           % Wheel angular velocity measurement noise (rad/s)
        E.enc_quantize      = true;           % 1024 ticks/rev quantization
        E.wheel_slip_L      = 0.040;          % 4.0% left wheel slip (creates odom yaw drift!)
        E.wheel_slip_R      = 0.010;          % 1.0% right wheel slip
        % Ultrasonic HC-SR04 errors
        E.us_range_sigma    = 0.025;          % 2.5 cm range noise
        E.us_dropout_prob   = 0.03;           % 3% bad echo dropout
        % DC motor dynamics & L/R mismatch
        E.motor_tau         = 0.12;           % 120 ms first-order electromechanical lag
        E.motor_gain_L      = 0.97;           % -3% weaker left motor
        E.motor_gain_R      = 1.02;           % +2% stronger right motor (5% total imbalance)
        E.motor_deadzone    = 0.25;           % rad/s stiction deadzone
        % Floor bump / uneven tile disturbances
        E.bump_enabled      = true;
        E.bump_x            = [2.2, 6.0];     % Two bumps along track (m)
        E.bump_width        = 0.18;           % Bump spatial extent (m)
        E.bump_yaw_kick     = [0.35, -0.30];  % rad/s transient yaw perturbation
        E.bump_lat_vel      = [0.035, -0.030]; % m/s lateral skid impulse

    case 'stress'
        % Heavy worst-case disturbances (1.5x realistic)
        E.init_y            = 0.045;          % +4.5 cm (only 2.16 cm from tape!)
        E.init_theta        = deg2rad(5.0);   % +5.0 deg
        E.cam_y_sigma       = 0.011;
        E.cam_theta_sigma   = deg2rad(1.8);
        E.cam_delay_s       = 0.10;           % 100 ms camera latency
        E.cam_dropout_prob  = 0.05;
        E.imu_gyro_bias     = 0.055;
        E.imu_gyro_drift    = 0.0025;
        E.imu_gyro_sigma    = 0.022;
        E.enc_vel_sigma     = 0.05;
        E.enc_quantize      = true;
        E.wheel_slip_L      = 0.070;          % 7% asymmetric slip
        E.wheel_slip_R      = 0.015;
        E.us_range_sigma    = 0.040;
        E.us_dropout_prob   = 0.05;
        E.motor_tau         = 0.15;
        E.motor_gain_L      = 0.94;           % 10% total L/R imbalance
        E.motor_gain_R      = 1.04;
        E.motor_deadzone    = 0.35;
        E.bump_enabled      = true;
        E.bump_x            = [2.2, 6.0];
        E.bump_width        = 0.20;
        E.bump_yaw_kick     = [0.50, -0.45];
        E.bump_lat_vel      = [0.06, -0.05];

    otherwise
        error('amr_params:InvalidErrorMode', 'Unknown error_mode: %s', error_mode);
end
P.err = E;
end
