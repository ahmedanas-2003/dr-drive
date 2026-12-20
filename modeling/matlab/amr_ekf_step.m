function ekf = amr_ekf_step(ekf, dt, v_odom, omega_odom, omega_imu, P, cam_meas)
% AMR_EKF_STEP  5-state 2D Extended Kalman Filter mirroring amr_localization.
%
%   State vector:
%       ekf.x = [px; py; theta; v; omega]
%
%   Inputs:
%       ekf        - struct with fields .x (5x1), .P (5x5), .Q (5x5),
%                    .R_odom (2x2), .R_imu (1x1), .R_cam (2x2)
%                    Pass [] on first call to initialize from P.
%       dt         - timestep (s)
%       v_odom     - wheel odometry linear velocity (m/s)
%       omega_odom - wheel odometry yaw rate (rad/s)
%       omega_imu  - bias-corrected IMU gyro-Z rate (rad/s)
%       P          - parameter struct from amr_params()
%       cam_meas   - optional struct (.valid, .lane_center_y, .e_y, .e_psi)
%                    for optional camera-assisted y/theta correction
%
%   Mirrors ros2_ws/src/amr_localization/amr_localization/localization_node.py:
%     - Constant-velocity unicycle prediction + Jacobian F
%     - Joseph-form covariance update for numerical stability
%     - High R_odom_omega vs low R_imu_omega so IMU rejects wheel-slip yaw drift

if isempty(ekf)
    ekf.x      = zeros(5, 1);
    ekf.P      = diag(P.ekf.p0_diag);
    ekf.Q      = diag(P.ekf.q_diag);
    ekf.R_odom = diag([P.ekf.r_odom_v, P.ekf.r_odom_omega]);
    ekf.R_imu  = P.ekf.r_imu_omega;
    ekf.R_cam  = diag([P.ekf.r_cam_y, P.ekf.r_cam_theta]);
    return;
end

%% 1. Predict Step (Nonlinear Unicycle Model + Jacobian F)
if dt > 0
    px    = ekf.x(1);
    py    = ekf.x(2);
    theta = ekf.x(3);
    v     = ekf.x(4);
    omega = ekf.x(5);

    ekf.x(1) = px + v * cos(theta) * dt;
    ekf.x(2) = py + v * sin(theta) * dt;
    ekf.x(3) = wrap_angle_local(theta + omega * dt);

    F = eye(5);
    F(1, 3) = -v * sin(theta) * dt;
    F(1, 4) =  cos(theta) * dt;
    F(2, 3) =  v * cos(theta) * dt;
    F(2, 4) =  sin(theta) * dt;
    F(3, 5) =  dt;

    ekf.P = F * ekf.P * F' + ekf.Q * dt;
end

%% 2. Wheel Odometry Update: z = [v_odom; omega_odom]
if ~isnan(v_odom) && ~isnan(omega_odom)
    H_odom = [0, 0, 0, 1, 0;
              0, 0, 0, 0, 1];
    z_odom = [v_odom; omega_odom];
    ekf = kalman_update_joseph(ekf, H_odom, z_odom, ekf.R_odom, false);
end

%% 3. IMU Gyro-Z Update: z = [omega_imu] (rejects wheel-slip yaw drift)
if ~isnan(omega_imu)
    H_imu = [0, 0, 0, 0, 1];
    ekf = kalman_update_joseph(ekf, H_imu, omega_imu, ekf.R_imu, false);
end

%% 4. Optional Camera Lane Update (when lane is confidently visible during following)
if nargin >= 7 && ~isempty(cam_meas) && cam_meas.valid
    % Camera provides lateral position relative to known lane center & heading error
    y_meas     = cam_meas.lane_center_y - cam_meas.e_y;
    theta_meas = -cam_meas.e_psi;
    H_cam = [0, 1, 0, 0, 0;
             0, 0, 1, 0, 0];
    z_cam = [y_meas; theta_meas];
    ekf = kalman_update_joseph(ekf, H_cam, z_cam, ekf.R_cam, true);
end
end

% -------------------------------------------------------------------------
function ekf = kalman_update_joseph(ekf, H, z, R, has_angle_at_2)
y = z - H * ekf.x;
if has_angle_at_2
    y(2) = wrap_angle_local(y(2));
end
S = H * ekf.P * H' + R;
K = (ekf.P * H') / S;

ekf.x    = ekf.x + K * y;
ekf.x(3) = wrap_angle_local(ekf.x(3));

I_KH  = eye(5) - K * H;
ekf.P = I_KH * ekf.P * I_KH' + K * R * K';
end

function a = wrap_angle_local(a)
a = atan2(sin(a), cos(a));
end
