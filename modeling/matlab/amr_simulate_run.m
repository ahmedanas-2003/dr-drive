function res = amr_simulate_run(task_id, P, use_ekf, seed)
% AMR_SIMULATE_RUN  Simulate AMR-LNS Task 1 or Task 2 with realistic error models.
%
%   res = amr_simulate_run(task_id, P, use_ekf, seed)
%
%   Inputs:
%       task_id - 1 (single-lane 10 m) or 2 (two-lane + 2 obstacles)
%       P       - parameter struct from amr_params(error_mode, speed_mode)
%       use_ekf - true: fuse Encoders + IMU gyro (+ gyro bias cal) in 5-state EKF
%                 false: use raw wheel odometry directly (shows slip/drift error)
%       seed    - RNG seed for deterministic reproducibility (default: 42)
%
%   Non-ideal plant & sensor effects simulated when P.err is non-zero:
%     1. Initial pose error (y0, theta0)
%     2. First-order DC motor lag (tau_m) + stiction deadzone + L/R gain mismatch
%     3. Asymmetric wheel slip (creates systematic raw-odometry yaw drift)
%     4. Wheel encoder quantization (1024 ticks/rev) + speed noise
%     5. IMU gyroscope turn-on bias + slow random walk drift + white noise
%     6. Camera Gaussian lateral/heading noise + frame rate + latency + dropouts
%     7. Ultrasonic 10 Hz range noise + dropout + median filter + 3-hit debounce
%     8. Floor bump transient yaw/lateral disturbance impulses

if nargin < 3 || isempty(use_ekf)
    use_ekf = true;
end
if nargin < 4 || isempty(seed)
    seed = 42;
end

% Deterministic RNG seeding (compatible with both MATLAB and GNU Octave)
if exist('rng', 'file') || exist('rng', 'builtin')
    rng(seed, 'twister');
else
    randn('state', seed);
    rand('state', seed);
end

E  = P.err;
dt = P.dt;
N_max = floor(P.t_max / dt);

%% 1. Startup Stationary Gyro-Z Bias Calibration (mirrors localization_node.py)
gyro_bias_true = E.imu_gyro_bias;
if use_ekf && P.ekf.bias_cal_time > 0 && (E.imu_gyro_bias ~= 0 || E.imu_gyro_sigma > 0)
    n_cal = max(1, round(P.ekf.bias_cal_time / 0.01)); % 100 Hz IMU samples
    cal_samples = gyro_bias_true + E.imu_gyro_sigma * randn(n_cal, 1);
    gyro_bias_est = mean(cal_samples);
else
    gyro_bias_est = 0.0;
end

%% 2. Initialize True State, Raw Odometry, EKF, and Controller
x_true     = 0.0;
y_true     = E.init_y;
theta_true = E.init_theta;
wL_act     = 0.0;   % Actual left wheel speed (rad/s)
wR_act     = 0.0;   % Actual right wheel speed (rad/s)
enc_L_rad  = 0.0;   % Accumulated encoder wheel angle (rad)
enc_R_rad  = 0.0;
prev_qL    = 0.0;
prev_qR    = 0.0;
tick_rad   = 2 * pi / P.ticks_rev;

% Raw wheel odometry (starts at origin [0, 0, 0] in odom frame)
odom_x = 0.0; odom_y = 0.0; odom_theta = 0.0;

% 5-state 2D EKF (starts at [0, 0, 0, 0, 0] in odom frame)
ekf = amr_ekf_step([], dt, 0, 0, 0, P);

% Controller + Mission FSM state
ctrl_state = [];

% Camera latency buffer: stores structs of delayed camera readings
cam_delay_steps = max(0, round(E.cam_delay_s / dt));
cam_queue = cell(1, cam_delay_steps + 1);
for i = 1:numel(cam_queue)
    cam_queue{i} = struct('valid', true, 'e_y', -y_true, 'e_psi', -theta_true, ...
                          'confidence', 0.95, 'lane_center_y', 0.0);
end
last_cam_t = -1.0;
last_us_t  = -1.0;
latest_cam = cam_queue{1};

%% 3. Preallocate History Arrays
t_log         = zeros(N_max, 1);
x_log         = zeros(N_max, 1);
y_log         = zeros(N_max, 1);
theta_log     = zeros(N_max, 1);
v_log         = zeros(N_max, 1);
omega_log     = zeros(N_max, 1);
x_est_log     = zeros(N_max, 1);
y_est_log     = zeros(N_max, 1);
theta_est_log = zeros(N_max, 1);
x_odom_log    = zeros(N_max, 1);
y_odom_log    = zeros(N_max, 1);
theta_odom_log = zeros(N_max, 1);
ey_true_log   = zeros(N_max, 1);
y_ref_log     = zeros(N_max, 1);
v_cmd_log     = zeros(N_max, 1);
w_cmd_log     = zeros(N_max, 1);
fsm_log       = zeros(N_max, 1);

% KPI trackers (exact match to run_checker.py & benchmark_metrics.py)
t10              = NaN;
t_start_move     = NaN;
tape_touches     = 0;
touching_now     = false;
collided         = false;
min_outer_margin = Inf;
max_ey_follow    = 0.0;
ey_follow_sq_sum = 0.0;
ey_follow_count  = 0;

%% 4. Closed-Loop Simulation Loop
k_end = N_max;
for k = 1:N_max
    t = (k - 1) * dt;

    % --- A. Generate Camera Measurement (30 Hz + Noise + Latency + Dropouts) ---
    if (t - last_cam_t) >= (P.dt_cam - 1e-9)
        last_cam_t = t;
        if task_id == 1
            lane_c = 0.0;
        else
            % Camera locks onto whichever lane center the robot is closer to
            if abs(y_true - P.lane_width) < abs(y_true - 0.0)
                lane_c = P.lane_width;
            else
                lane_c = 0.0;
            end
        end

        % Control sign convention:
        %   e_y   = lane_c - y_true  (+ when robot is RIGHT of lane center)
        %   e_psi = 0 - theta_true   (+ when lane points LEFT of nose)
        ey_meas   = (lane_c - y_true) + E.cam_y_sigma * randn();
        epsi_meas = wrap_ang(-theta_true) + E.cam_theta_sigma * randn();
        conf = 0.95;
        valid = true;

        % Middle tape occlusion during Task 2 lane crossing (matches fake_world.py)
        if task_id == 2 && abs(y_true - P.lane_width / 2) < 0.075
            conf = 0.20;
            valid = false;
        end
        % Random frame dropout
        if E.cam_dropout_prob > 0 && rand() < E.cam_dropout_prob
            conf = 0.0;
            valid = false;
        end
        latest_cam = struct('valid', valid, 'e_y', ey_meas, 'e_psi', epsi_meas, ...
                            'confidence', conf, 'lane_center_y', lane_c);
    end
    % Shift camera latency queue
    cam_queue = [cam_queue(2:end), {latest_cam}];
    cam_delayed = cam_queue{1};

    % --- B. Generate Ultrasonic Measurement (10 Hz + Noise + Beam Cone + Dropouts) ---
    obs_range_meas = NaN;
    if (t - last_us_t) >= (P.dt_us - 1e-9)
        last_us_t = t;
        if task_id == 2
            sx = x_true + P.sensor_x * cos(theta_true);
            sy = y_true + P.sensor_x * sin(theta_true);
            best_d = Inf;
            for oi = 1:size(P.obs_positions, 1)
                bx = P.obs_positions(oi, 1);
                by = P.obs_positions(oi, 2);
                d_face = (bx - P.obs_box_size / 2) - sx;
                if d_face > P.obs_min_range && d_face <= P.obs_max_range
                    beam_y = sy + d_face * tan(theta_true);
                    beam_half = 0.015 + d_face * tan(P.us_half_angle);
                    if abs(beam_y - by) < (beam_half + P.obs_box_size / 2)
                        if d_face < best_d
                            best_d = d_face;
                        end
                    end
                end
            end
            if isfinite(best_d)
                if E.us_dropout_prob > 0 && rand() < E.us_dropout_prob
                    obs_range_meas = Inf; % Missed echo
                else
                    obs_range_meas = max(0.02, best_d + E.us_range_sigma * randn());
                end
            else
                obs_range_meas = Inf; % Clear ahead
            end
        else
            obs_range_meas = Inf;
        end
    end

    % --- C. Select Pose Estimate for Controller (EKF vs Raw Odometry) ---
    if use_ekf
        pose_est  = ekf.x(1:3);
        v_est     = ekf.x(4);
        omega_est = ekf.x(5);
    else
        pose_est  = [odom_x; odom_y; odom_theta];
        omega_est = NaN; % Raw odometry mode: no IMU yaw-rate stabilization
        if k > 1
            v_est = v_log(k - 1);
        else
            v_est = 0.0;
        end
    end

    % --- D. Controller Step (Stanley + Quintic + Speed PI + IMU Yaw Stabilization) ---
    [v_cmd, omega_cmd, ctrl_state, y_ref, ~] = amr_step_controller( ...
        pose_est, v_est, cam_delayed, obs_range_meas, task_id, dt, P, ctrl_state, omega_est);

    % --- E. Inverse Kinematics + DC Motor Dynamics + L/R Mismatch + Deadzone ---
    wR_cmd = (v_cmd + 0.5 * P.L * omega_cmd) / P.r;
    wL_cmd = (v_cmd - 0.5 * P.L * omega_cmd) / P.r;

    % Apply stiction deadzone and L/R motor gain mismatch
    wL_eff = apply_deadzone(wL_cmd, E.motor_deadzone) * E.motor_gain_L;
    wR_eff = apply_deadzone(wR_cmd, E.motor_deadzone) * E.motor_gain_R;

    % Saturate wheel angular speeds
    wL_eff = min(max(wL_eff, -P.wheel_wmax), P.wheel_wmax);
    wR_eff = min(max(wR_eff, -P.wheel_wmax), P.wheel_wmax);

    % First-order motor lag
    if E.motor_tau > 0
        alpha = min(1.0, dt / E.motor_tau);
        wL_act = wL_act + alpha * (wL_eff - wL_act);
        wR_act = wR_act + alpha * (wR_eff - wR_act);
    else
        wL_act = wL_eff;
        wR_act = wR_eff;
    end

    % --- F. True Ground Kinematics (with Wheel Slip + Floor Bump Disturbances) ---
    % Actual ground wheel linear speeds are reduced by wheel slip
    vL_ground = P.r * wL_act * (1.0 - E.wheel_slip_L);
    vR_ground = P.r * wR_act * (1.0 - E.wheel_slip_R);

    v_true     = 0.5 * (vR_ground + vL_ground);
    omega_true = (vR_ground - vL_ground) / P.L;

    % Floor bump disturbance (Gaussian spatial impulse along track)
    lat_dist = 0.0;
    if E.bump_enabled
        for bi = 1:numel(E.bump_x)
            bump_profile = exp(-0.5 * ((x_true - E.bump_x(bi)) / (E.bump_width / 2))^2);
            if bump_profile > 1e-3 && v_true > 0.1
                omega_true = omega_true + E.bump_yaw_kick(bi) * bump_profile;
                lat_dist   = lat_dist   + E.bump_lat_vel(bi)  * bump_profile;
            end
        end
    end

    % Midpoint RK2 integration of true robot pose
    mid_th     = theta_true + 0.5 * omega_true * dt;
    x_true     = x_true + (v_true * cos(mid_th) - lat_dist * sin(mid_th)) * dt;
    y_true     = y_true + (v_true * sin(mid_th) + lat_dist * cos(mid_th)) * dt;
    theta_true = wrap_ang(theta_true + omega_true * dt);

    % --- G. Simulated Sensors: Wheel Encoders (Un-slipped shaft) + IMU Gyro ---
    % Encoders measure shaft rotation (wL_act, wR_act), NOT ground slip!
    enc_L_rad = enc_L_rad + (wL_act + E.enc_vel_sigma * randn()) * dt;
    enc_R_rad = enc_R_rad + (wR_act + E.enc_vel_sigma * randn()) * dt;
    if E.enc_quantize
        qL = round(enc_L_rad / tick_rad) * tick_rad;
        qR = round(enc_R_rad / tick_rad) * tick_rad;
    else
        qL = enc_L_rad;
        qR = enc_R_rad;
    end
    dL_enc = (qL - prev_qL) * P.r;
    dR_enc = (qR - prev_qR) * P.r;
    prev_qL = qL;
    prev_qR = qR;

    d_center   = 0.5 * (dL_enc + dR_enc);
    d_theta    = (dR_enc - dL_enc) / P.L;
    v_odom     = d_center / dt;
    omega_odom = d_theta  / dt;

    % Raw wheel odometry dead-reckoning
    mid_od     = odom_theta + 0.5 * d_theta;
    odom_x     = odom_x + d_center * cos(mid_od);
    odom_y     = odom_y + d_center * sin(mid_od);
    odom_theta = wrap_ang(odom_theta + d_theta);

    % IMU Gyro-Z measurement (true yaw rate + drifting bias + white noise)
    gyro_bias_true = gyro_bias_true + E.imu_gyro_drift * sqrt(dt) * randn();
    omega_imu_raw  = omega_true + gyro_bias_true + E.imu_gyro_sigma * randn();
    omega_imu_corr = omega_imu_raw - gyro_bias_est;

    % --- H. 5-State 2D EKF Update (fuses Wheel Odom + IMU Gyro + Camera during Following) ---
    if use_ekf
        if (ctrl_state.fsm == 1 || ctrl_state.fsm == 2) && cam_delayed.valid
            cam_for_ekf = cam_delayed;
            cam_for_ekf.lane_center_y = (ctrl_state.fsm == 2) * P.lane_width;
            ekf = amr_ekf_step(ekf, dt, v_odom, omega_odom, omega_imu_corr, P, cam_for_ekf);
        else
            ekf = amr_ekf_step(ekf, dt, v_odom, omega_odom, omega_imu_corr, P);
        end
    end

    % --- I. Log Telemetry & Evaluate Grading KPIs (Exact Match to run_checker.py) ---
    t_log(k)          = t;
    x_log(k)          = x_true;
    y_log(k)          = y_true;
    theta_log(k)      = theta_true;
    v_log(k)          = v_true;
    omega_log(k)      = omega_true;
    x_est_log(k)      = ekf.x(1);
    y_est_log(k)      = ekf.x(2);
    theta_est_log(k)  = ekf.x(3);
    x_odom_log(k)     = odom_x;
    y_odom_log(k)     = odom_y;
    theta_odom_log(k) = odom_theta;
    y_ref_log(k)      = y_ref;
    v_cmd_log(k)      = v_cmd;
    w_cmd_log(k)      = omega_cmd;
    fsm_log(k)        = ctrl_state.fsm;

    % Timing (first movement v > 0.02 m/s until x >= 10.0 m)
    if isnan(t_start_move) && v_true > 0.02
        t_start_move = t;
    end
    if isnan(t10) && x_true >= P.track_length && ~isnan(t_start_move)
        t10 = t - t_start_move;
    end

    % Cross-track error & Tape-touch check
    if x_true < P.track_length
        touching = false;
        if ctrl_state.fsm == 1 || ctrl_state.fsm == 2
            lane_center = (ctrl_state.fsm == 2) * P.lane_width;
            ey_cur = lane_center - y_true;
            ey_true_log(k) = ey_cur;
            % Ignore first 0.25 m initial transient only for steady-state RMS, track ALL for max
            max_ey_follow    = max(max_ey_follow, abs(ey_cur));
            ey_follow_sq_sum = ey_follow_sq_sum + ey_cur^2;
            ey_follow_count  = ey_follow_count + 1;
            touching = abs(ey_cur) > P.max_offset;
        elseif ctrl_state.fsm == 3 || ctrl_state.fsm == 4
            ey_true_log(k) = y_ref - y_true;
            half_proj = P.half_width * abs(cos(theta_true)) + P.half_len * abs(sin(theta_true));
            left_margin  = (1.5 * P.lane_width - P.tape_half) - (y_true + half_proj);
            right_margin = (y_true - half_proj) - (-0.5 * P.lane_width + P.tape_half);
            min_outer_margin = min([min_outer_margin, left_margin, right_margin]);
            touching = min(left_margin, right_margin) < 0.0;
        end
        if touching && ~touching_now
            tape_touches = tape_touches + 1;
        end
        touching_now = touching;
    end

    % Obstacle collision check (Task 2, conservative envelope)
    if task_id == 2
        for oi = 1:size(P.obs_positions, 1)
            bx = P.obs_positions(oi, 1);
            by = P.obs_positions(oi, 2);
            b_half = P.obs_box_size / 2;
            if (x_true + P.front_ext >= bx - b_half) && ...
               (x_true - P.rear_ext  <= bx + b_half) && ...
               (abs(y_true - by)     <= P.half_width + b_half)
                collided = true;
            end
        end
    end

    % Stop when FINISHED
    if ctrl_state.fsm == 6
        k_end = k;
        break;
    end
end

%% 5. Trim Logs & Compute Summary KPIs
idx = 1:k_end;
res.t          = t_log(idx);
res.x          = x_log(idx);
res.y          = y_log(idx);
res.theta      = theta_log(idx);
res.v          = v_log(idx);
res.omega      = omega_log(idx);
res.x_est      = x_est_log(idx);
res.y_est      = y_est_log(idx);
res.theta_est  = theta_est_log(idx);
res.x_odom     = x_odom_log(idx);
res.y_odom     = y_odom_log(idx);
res.theta_odom = theta_odom_log(idx);
res.ey_true    = ey_true_log(idx);
res.y_ref      = y_ref_log(idx);
res.v_cmd      = v_cmd_log(idx);
res.w_cmd      = w_cmd_log(idx);
res.fsm        = fsm_log(idx);

% Raw odometry starts at [0,0,0] so compare relative to start; EKF fuses camera so compare directly to true world pose
y_true_rel     = res.y - res.y(1);
theta_true_rel = arrayfun(@wrap_ang, res.theta - res.theta(1));

res.kpi.task_id          = task_id;
res.kpi.error_mode       = P.error_mode;
res.kpi.speed_mode       = P.speed_mode;
res.kpi.use_ekf          = use_ekf;
res.kpi.completed        = (ctrl_state.fsm == 6) && ~isnan(t10);
res.kpi.time_10m_s       = t10;
res.kpi.max_ey_cm        = max_ey_follow * 100.0;
res.kpi.rms_ey_cm        = sqrt(ey_follow_sq_sum / max(ey_follow_count, 1)) * 100.0;
res.kpi.tape_touches     = tape_touches;
res.kpi.collided         = collided;
res.kpi.min_outer_cm     = min_outer_margin * 100.0;
res.kpi.raw_odom_y_rmse  = sqrt(mean((res.y_odom - y_true_rel).^2)) * 100.0;
res.kpi.ekf_y_rmse       = sqrt(mean((res.y_est  - res.y).^2)) * 100.0;
res.kpi.raw_odom_th_rmse = rad2deg(sqrt(mean(arrayfun(@wrap_ang, res.theta_odom - theta_true_rel).^2)));
res.kpi.ekf_th_rmse      = rad2deg(sqrt(mean(arrayfun(@wrap_ang, res.theta_est  - res.theta).^2)));
res.kpi.pass             = res.kpi.completed && (~collided) && (tape_touches == 0);
end

% -------------------------------------------------------------------------
function w_out = apply_deadzone(w_in, dz)
if abs(w_in) < dz
    w_out = 0.0;
else
    w_out = w_in - sign(w_in) * dz * 0.25;
end
end

function a = wrap_ang(a)
a = atan2(sin(a), cos(a));
end
