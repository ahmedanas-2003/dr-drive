function [v_cmd, omega_cmd, ctrl_state, y_ref, theta_ref] = amr_step_controller( ...
    pose_est, v_est, cam_meas, obs_range, task_id, dt, P, ctrl_state, omega_est)
% AMR_STEP_CONTROLLER  Closed-loop Mission FSM + Stanley + Quintic + Speed & Yaw-Rate PI.
%
%   Mirrors ros2_ws/src/amr_control (mission_logic.py, control_law.py, controller.py):
%     - Mission FSM states (HANDBOOK.md §10.2):
%         0=IDLE, 1=LANE_FOLLOW_RIGHT, 2=LANE_FOLLOW_LEFT,
%         3=LANE_CHANGE_LEFT, 4=LANE_CHANGE_RIGHT,
%         5=OBSTACLE_STOP, 6=FINISHED, 7=FAULT
%     - Lane Following : Stanley law on camera (e_y, e_psi)
%     - Lane Changing  : Smooth quintic S-curve + curvature feed-forward + Stanley on pose_est
%     - Speed Control  : PI with anti-windup + optional adaptive speed profile
%     - Heading Stab.  : Optional inner-loop yaw-rate PI using EKF/IMU omega_est
%                        (rejects L/R motor mismatch, wheel slip, and floor bumps)
%
%   Inputs:
%       pose_est   - [x; y; theta] estimated pose (from EKF or raw odometry)
%       v_est      - estimated forward velocity (m/s)
%       cam_meas   - struct(.valid, .e_y, .e_psi, .confidence)
%       obs_range  - filtered obstacle distance ahead (m), or NaN if none
%       task_id    - 1 (single-lane follow) or 2 (two-lane obstacle avoidance)
%       dt         - timestep (s)
%       P          - parameter struct from amr_params()
%       ctrl_state - persistent controller/FSM struct (pass [] to initialize)
%       omega_est  - optional EKF/IMU yaw-rate estimate (rad/s); NaN disables inner loop

if nargin < 9 || isempty(omega_est)
    omega_est = NaN;
end

if isempty(ctrl_state)
    ctrl_state.fsm          = 1;     % Start directly in LANE_FOLLOW_RIGHT after cal
    ctrl_state.resume_fsm   = 1;
    ctrl_state.v_integral   = 0.0;
    ctrl_state.w_integral   = 0.0;
    ctrl_state.change_x0    = 0.0;
    ctrl_state.change_y0    = 0.0;
    ctrl_state.change_shift = 0.0;
    ctrl_state.near_count   = 0;
    ctrl_state.close_count  = 0;
    ctrl_state.clear_count  = 0;
    ctrl_state.lane_lost_t  = 0.0;
    ctrl_state.last_us_t    = -1.0;
    ctrl_state.t            = 0.0;
    ctrl_state.us_buf       = [];
    ctrl_state.us_hits      = 0;
    ctrl_state.us_misses    = 0;
    ctrl_state.us_active    = false;
    ctrl_state.us_filtered  = NaN;
end

ctrl_state.t = ctrl_state.t + dt;
x     = pose_est(1);
y     = pose_est(2);
theta = pose_est(3);

%% 1. Ultrasonic Median Filter + Debounce (mirrors obstacle_detection_node.py)
if ~isnan(obs_range)
    if obs_range >= P.obs_min_range && obs_range <= P.obs_max_range
        ctrl_state.us_buf = [ctrl_state.us_buf, obs_range];
        if numel(ctrl_state.us_buf) > P.obs_filter_win
            ctrl_state.us_buf = ctrl_state.us_buf(end - P.obs_filter_win + 1:end);
        end
        med_r = median(ctrl_state.us_buf);
        in_zone = (med_r <= P.obs_detect_dist);
    else
        med_r = NaN;
        in_zone = false;
    end

    if in_zone
        ctrl_state.us_hits = ctrl_state.us_hits + 1;
        ctrl_state.us_misses = 0;
        if ctrl_state.us_hits >= P.obs_confirm_hits
            ctrl_state.us_active = true;
            ctrl_state.us_filtered = med_r;
        end
    else
        ctrl_state.us_misses = ctrl_state.us_misses + 1;
        ctrl_state.us_hits = 0;
        if ctrl_state.us_misses >= P.obs_clear_misses
            ctrl_state.us_active = false;
            ctrl_state.us_buf = [];
            ctrl_state.us_filtered = NaN;
        end
    end
end

eff_obs = NaN;
if ctrl_state.us_active
    eff_obs = ctrl_state.us_filtered;
end

%% 2. Mission FSM Transitions (HANDBOOK.md §10.2)
fsm = ctrl_state.fsm;
lane_ok = cam_meas.valid && (cam_meas.confidence >= 0.5);
if lane_ok
    ctrl_state.lane_lost_t = 0.0;
else
    ctrl_state.lane_lost_t = ctrl_state.lane_lost_t + dt;
end

% Obstacle proximity checks (Task 2 only triggers lane switches)
if ~isnan(eff_obs) && eff_obs <= P.obs_stop_dist
    ctrl_state.close_count = ctrl_state.close_count + 1;
    ctrl_state.clear_count = 0;
else
    ctrl_state.close_count = 0;
    ctrl_state.clear_count = ctrl_state.clear_count + 1;
end

if fsm == 6
    % FINISHED
elseif fsm == 5
    % OBSTACLE_STOP -> resume when clear
    if ctrl_state.clear_count >= 3
        fsm = ctrl_state.resume_fsm;
    end
elseif (fsm == 1 || fsm == 2)
    % FOLLOWING states
    if x >= P.finish_dist
        fsm = 6; % FINISHED
    elseif task_id == 2 && ~isnan(eff_obs) && eff_obs <= P.trigger_distance
        % Sensor-triggered lane switch (never hardcoded to 4m/8m!)
        ctrl_state.change_x0   = x;
        ctrl_state.change_y0   = y;
        ctrl_state.change_yaw0 = theta;
        if fsm == 1
            ctrl_state.change_shift = +P.lane_width; % Right (0.0) -> Left (+0.40)
            fsm = 3; % LANE_CHANGE_LEFT
        else
            ctrl_state.change_shift = -P.lane_width; % Left (+0.40) -> Right (0.0)
            fsm = 4; % LANE_CHANGE_RIGHT
        end
        % Reset ultrasonic filter so same obstacle does not re-trigger immediately
        ctrl_state.us_active = false;
        ctrl_state.us_buf    = [];
        ctrl_state.us_hits   = 0;
        ctrl_state.us_filtered = NaN;
    elseif ~isnan(eff_obs) && eff_obs <= P.obs_stop_dist && task_id == 2
        ctrl_state.resume_fsm = fsm;
        fsm = 5; % OBSTACLE_STOP
    end
elseif (fsm == 3 || fsm == 4)
    % CHANGING states
    travelled = x - ctrl_state.change_x0;
    settled = lane_ok && (abs(cam_meas.e_y) <= P.lc_settle_tol);
    done = (travelled >= P.change_length) && ...
           (settled || (lane_ok && travelled >= P.change_length + P.lc_settle_extra) || ...
            travelled >= P.change_length + P.lc_settle_extra + 0.15);
    if done
        if fsm == 3
            fsm = 2; % LANE_FOLLOW_LEFT
        else
            fsm = 1; % LANE_FOLLOW_RIGHT
        end
        ctrl_state.us_active = false;
        ctrl_state.us_buf    = [];
        ctrl_state.us_hits   = 0;
        ctrl_state.us_filtered = NaN;
    end
end
ctrl_state.fsm = fsm;

%% 3. Adaptive Speed Reference + Speed PI with Anti-Windup
if fsm == 6 || fsm == 5 || fsm == 0 || fsm == 7
    v_cmd     = 0.0;
    omega_cmd = 0.0;
    ctrl_state.v_integral = 0.0;
    ctrl_state.w_integral = 0.0;
    y_ref     = (fsm == 2) * P.lane_width;
    theta_ref = 0.0;
    return;
end

if fsm == 3 || fsm == 4
    v_ref = P.v_lane_change;
else
    v_ref = P.v_target;
    if P.adaptive_speed && lane_ok
        % Smoothly slow down if cross-track error grows to protect tape margin
        ey_excess = max(0.0, abs(cam_meas.e_y) - 0.025);
        v_ref = max(P.v_lane_change, P.v_target / (1.0 + P.v_err_slowdown_gain * ey_excess));
    end
end

% Speed PI: v_cmd = v_ref + kp*e + ki*integral(e) with anti-windup
v_err     = v_ref - v_est;
cand_int  = ctrl_state.v_integral + v_err * dt;
v_cmd_raw = v_ref + P.kp_v * v_err + P.ki_v * cand_int;
if v_cmd_raw >= 0.0 && v_cmd_raw <= P.v_max
    ctrl_state.v_integral = cand_int;
else
    v_cmd_raw = v_ref + P.kp_v * v_err + P.ki_v * ctrl_state.v_integral;
end
v_cmd = min(max(v_cmd_raw, 0.0), P.v_max);

%% 4. Lateral Control (Stanley for Following, Quintic + Curvature FF + Stanley for Lane Change)
if fsm == 1 || fsm == 2
    y_ref     = (fsm == 2) * P.lane_width;
    theta_ref = 0.0;
    if lane_ok
        e_y   = cam_meas.e_y;
        e_psi = cam_meas.e_psi;
    else
        % Fallback to EKF pose estimate during brief camera dropout
        e_y   = y_ref - y;
        e_psi = atan2(sin(theta_ref - theta), cos(theta_ref - theta));
    end
    omega_ref = stanley_law(e_y, e_psi, v_est, P);
    omega_lim = P.omega_max;
else
    % Quintic S-curve trajectory aligned with lane entry pose (immune to odom yaw offset!)
    yaw0  = 0.0;
    if isfield(ctrl_state, 'change_yaw0'), yaw0 = ctrl_state.change_yaw0; end
    dx_w  = x - ctrl_state.change_x0;
    dy_w  = y - ctrl_state.change_y0;
    x_loc =  dx_w * cos(yaw0) + dy_w * sin(yaw0);
    y_loc = -dx_w * sin(yaw0) + dy_w * cos(yaw0);
    th_loc = atan2(sin(theta - yaw0), cos(theta - yaw0));

    xi  = min(max(x_loc / P.change_length, 0.0), 1.0);
    s   = 10*xi^3 - 15*xi^4 +  6*xi^5;
    ds  = 30*xi^2 - 60*xi^3 + 30*xi^4;
    dds = 60*xi   - 180*xi^2 + 120*xi^3;

    shift       = ctrl_state.change_shift;
    y_ref_loc   = shift * s;
    y_ref       = ctrl_state.change_y0 + y_ref_loc;
    slope       = shift * ds  / P.change_length;
    slope2      = shift * dds / (P.change_length^2);
    theta_ref   = atan(slope);
    kappa_ref   = slope2 / (1 + slope^2)^1.5;

    e_y   = y_ref_loc - y_loc;
    e_psi = atan2(sin(theta_ref - th_loc), cos(theta_ref - th_loc));

    % Curvature feed-forward + Stanley feedback
    omega_ff  = max(v_est, 0.1) * kappa_ref;
    omega_fb  = stanley_law(e_y, e_psi, v_est, P);
    omega_lim = min(P.lc_max_yaw_rate, P.omega_max);
    omega_ref = min(max(omega_ff + omega_fb, -omega_lim), omega_lim);
end

%% 5. Inner-Loop Heading / Yaw-Rate Stabilization (uses EKF/IMU omega_est)
if ~isnan(omega_est)
    w_err     = omega_ref - omega_est;
    cand_wint = min(max(ctrl_state.w_integral + w_err * dt, -P.w_int_max), P.w_int_max);
    w_out     = omega_ref + P.kp_w * w_err + P.ki_w * cand_wint;
    if abs(w_out) <= omega_lim
        ctrl_state.w_integral = cand_wint;
    else
        w_out = omega_ref + P.kp_w * w_err + P.ki_w * ctrl_state.w_integral;
    end
    omega_cmd = min(max(w_out, -omega_lim), omega_lim);
else
    omega_cmd = min(max(omega_ref, -omega_lim), omega_lim);
end
end

% -------------------------------------------------------------------------
function omega = stanley_law(e_y, e_psi, v, P)
correction = atan2(P.k_cross_track * e_y, P.k_soft + abs(v));
omega = P.k_heading * (e_psi + correction);
end
