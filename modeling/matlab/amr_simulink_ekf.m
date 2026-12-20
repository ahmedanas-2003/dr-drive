function x_hat = amr_simulink_ekf(u)
% AMR_SIMULINK_EKF  Simulink-compatible wrapper around amr_ekf_step.
%
%   Input vector u (4 x 1):
%     u(1) = t               (simulation clock, s; resets EKF at t <= 1e-6)
%     u(2) = v_odom          (wheel odometry linear speed, m/s)
%     u(3) = omega_odom      (wheel odometry yaw rate, rad/s)
%     u(4) = omega_imu_corr  (bias-corrected IMU gyro-Z rate, rad/s)
%
%   Output vector x_hat (5 x 1):
%     x_hat = [x_est; y_est; theta_est; v_est; omega_est]

persistent ekf P

t = u(1);
if isempty(ekf) || t <= 1e-6
    if evalin('base', 'exist(''AMR_P'', ''var'')')
        P = evalin('base', 'AMR_P');
    else
        P = amr_params('realistic', 'adaptive');
    end
    ekf = amr_ekf_step([], P.dt, 0, 0, 0, P);
end

ekf = amr_ekf_step(ekf, P.dt, u(2), u(3), u(4), P);
x_hat = ekf.x;
end
