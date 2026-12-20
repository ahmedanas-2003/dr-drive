function out = amr_simulink_controller(u)
% AMR_SIMULINK_CONTROLLER  Simulink-compatible wrapper around amr_step_controller.
%
%   Input vector u (12 x 1):
%     u(1)  = t            (simulation clock, s; resets persistent state at t <= 1e-6)
%     u(2)  = x_est        (EKF x estimate, m)
%     u(3)  = y_est        (EKF y estimate, m)
%     u(4)  = theta_est    (EKF heading estimate, rad)
%     u(5)  = v_est        (EKF linear velocity estimate, m/s)
%     u(6)  = omega_est    (EKF yaw-rate estimate, rad/s)
%     u(7)  = x_true       (true x for camera/ultrasonic geometry, m)
%     u(8)  = y_true       (true y for camera/ultrasonic geometry, m)
%     u(9)  = theta_true   (true theta for camera/ultrasonic geometry, rad)
%     u(10) = cam_ey_noise (injected camera lateral noise, m)
%     u(11) = cam_th_noise (injected camera heading noise, rad)
%     u(12) = us_noise     (injected ultrasonic range noise, m)
%
%   Output vector out (5 x 1):
%     out = [v_cmd; omega_cmd; y_ref; ey_true_cm; fsm_state]
%
%   Workspace variables read (set automatically by build_simulink_model.m):
%     AMR_P    - parameter struct from amr_params()
%     AMR_TASK - 1 (single lane) or 2 (two-lane obstacle avoidance)

persistent ctrl_state P task_id last_us_t

t = u(1);
if isempty(ctrl_state) || t <= 1e-6
    if evalin('base', 'exist(''AMR_P'', ''var'')')
        P = evalin('base', 'AMR_P');
    else
        P = amr_params('realistic', 'adaptive');
    end
    if evalin('base', 'exist(''AMR_TASK'', ''var'')')
        task_id = evalin('base', 'AMR_TASK');
    else
        task_id = 2;
    end
    ctrl_state = [];
    last_us_t  = -1.0;
end

pose_est   = [u(2); u(3); u(4)];
v_est      = u(5);
omega_est  = u(6);
x_true     = u(7);
y_true     = u(8);
theta_true = u(9);
cam_ey_n   = u(10);
cam_th_n   = u(11);
us_n       = u(12);

% Camera measurement in control convention (+e_y = robot right of lane center)
if task_id == 1
    lane_c = 0.0;
else
    if abs(y_true - P.lane_width) < abs(y_true - 0.0)
        lane_c = P.lane_width;
    else
        lane_c = 0.0;
    end
end
ey_meas   = (lane_c - y_true) + cam_ey_n;
epsi_meas = atan2(sin(-theta_true), cos(-theta_true)) + cam_th_n;
conf = 0.95;
valid = true;
if task_id == 2 && abs(y_true - P.lane_width / 2) < 0.075
    conf = 0.20;
    valid = false;
end
cam_meas = struct('valid', valid, 'e_y', ey_meas, 'e_psi', epsi_meas, ...
                  'confidence', conf, 'lane_center_y', lane_c);

% Ultrasonic measurement at 10 Hz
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
                    best_d = min(best_d, d_face);
                end
            end
        end
        if isfinite(best_d)
            obs_range_meas = max(0.02, best_d + us_n);
        else
            obs_range_meas = Inf;
        end
    else
        obs_range_meas = Inf;
    end
end

[v_cmd, omega_cmd, ctrl_state, y_ref, ~] = amr_step_controller( ...
    pose_est, v_est, cam_meas, obs_range_meas, task_id, P.dt, P, ctrl_state, omega_est);

ey_true_cm = (y_ref - y_true) * 100.0;
out = [v_cmd; omega_cmd; y_ref; ey_true_cm; ctrl_state.fsm];
end
