function build_simulink_model(task_id, error_mode, speed_mode)
% BUILD_SIMULINK_MODEL  Programmatically generates amr_closed_loop.slx.
%
%   Usage in MATLAB Online or Desktop MATLAB:
%     >> build_simulink_model()                          % Task 2, realistic, adaptive
%     >> build_simulink_model(1, 'realistic', 'race')    % Task 1, realistic, race
%     >> build_simulink_model(2, 'ideal',     'race')    % Task 2, ideal baseline
%
%   Features:
%     - Clean, wire-crossing-free layout using From/Goto tags & smart autorouting
%     - Fixed-step ode4 solver at Ts = 0.02 s (50 Hz)
%     - Explicit Non-Ideal Error Injection blocks visible in diagram:
%         * Initial Pose Offset (y0, theta0) in Kinematics Integrators
%         * Camera & Ultrasonic Gaussian Noise blocks
%         * L/R Motor Gain Mismatch + First-Order Motor Lag Transfer Functions
%         * Asymmetric Wheel Slip Gains (creates raw-odom yaw drift)
%         * Floor Bump Yaw Disturbance Pulse
%         * Encoder Noise + IMU Gyro White Noise & Residual Bias
%     - 5-State 2D EKF Estimator block fusing Wheel Odometry + IMU Gyro
%     - 4 Verification Scopes: Trajectory_XY, CrossTrack_Error_Scope,
%       EKF_vs_True_Scope, Velocity_Yaw_Scope

if nargin < 1 || isempty(task_id),    task_id    = 2;           end
if nargin < 2 || isempty(error_mode), error_mode = 'realistic'; end
if nargin < 3 || isempty(speed_mode), speed_mode = 'adaptive';  end

P = amr_params(error_mode, speed_mode);
assignin('base', 'AMR_P',    P);
assignin('base', 'AMR_TASK', task_id);

mdl = 'amr_closed_loop';
if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
if exist([mdl '.slx'], 'file')
    delete([mdl '.slx']);
end

new_system(mdl);
open_system(mdl);

% Solver setup (matches project spec: ode4, Fixed-Step 0.02 s)
set_param(mdl, ...
    'SolverType', 'Fixed-step', ...
    'Solver',     'ode4', ...
    'FixedStep',  num2str(P.dt), ...
    'StopTime',   '18.0');

E  = P.err;
Ts = P.dt;

%% ==================== ROW 1: CONTROLLER + SENSOR NOISE ====================
add_block('simulink/Sources/Clock', [mdl '/Sim_Clock'], 'Position', [40, 40, 80, 70]);
add_block('simulink/Signal Routing/Goto', [mdl '/Goto_Clock'], ...
    'GotoTag', 'T_sig', 'Position', [120, 42, 185, 68]);
add_line(mdl, 'Sim_Clock/1', 'Goto_Clock/1', 'autorouting', 'smart');

% Controller Inputs via clean From tags
add_block('simulink/Signal Routing/From', [mdl '/From_T_ctrl'], ...
    'GotoTag', 'T_sig',       'Position', [40, 110, 120, 130]);
add_block('simulink/Signal Routing/From', [mdl '/From_EKF_ctrl'], ...
    'GotoTag', 'EKF_sig',     'Position', [40, 140, 120, 160]);
add_block('simulink/Signal Routing/From', [mdl '/From_Pose_true'], ...
    'GotoTag', 'TruePose_sig','Position', [40, 170, 120, 190]);

% Camera & Ultrasonic Noise Sources (visible error injection!)
add_block('simulink/Sources/Band-Limited White Noise', [mdl '/Cam_Ey_Noise'], ...
    'Cov', num2str(E.cam_y_sigma^2 * Ts), 'Ts', num2str(Ts), 'seed', '101', ...
    'Position', [40, 200, 115, 225]);
add_block('simulink/Sources/Band-Limited White Noise', [mdl '/Cam_Th_Noise'], ...
    'Cov', num2str(E.cam_theta_sigma^2 * Ts), 'Ts', num2str(Ts), 'seed', '102', ...
    'Position', [40, 235, 115, 260]);
add_block('simulink/Sources/Band-Limited White Noise', [mdl '/US_Range_Noise'], ...
    'Cov', num2str(E.us_range_sigma^2 * Ts), 'Ts', num2str(Ts), 'seed', '103', ...
    'Position', [40, 270, 115, 295]);

add_block('simulink/Signal Routing/Mux', [mdl '/Ctrl_Mux'], ...
    'Inputs', '6', 'Position', [240, 110, 250, 295]);

add_block('simulink/User-Defined Functions/Interpreted MATLAB Fcn', [mdl '/Stanley_FSM_Controller'], ...
    'MATLABFcn', 'amr_simulink_controller(u)', 'OutputDimensions', '5', ...
    'Position', [290, 170, 440, 235]);
add_block('simulink/Discrete/Zero-Order Hold', [mdl '/Ctrl_ZOH'], ...
    'SampleTime', num2str(Ts), 'Position', [475, 185, 515, 220]);
add_block('simulink/Signal Routing/Demux', [mdl '/Ctrl_Demux'], ...
    'Outputs', '5', 'Position', [550, 130, 560, 275]);

% Goto tags for controller outputs
goto_names = {'Vcmd_sig', 'Wcmd_sig', 'Yref_sig', 'Ey_cm_sig', 'FSM_sig'};
for i = 1:5
    y0 = 135 + (i - 1) * 28;
    add_block('simulink/Signal Routing/Goto', [mdl '/Goto_' goto_names{i}], ...
        'GotoTag', goto_names{i}, 'Position', [600, y0, 685, y0 + 20]);
    add_line(mdl, sprintf('Ctrl_Demux/%d', i), ['Goto_' goto_names{i} '/1'], 'autorouting', 'smart');
end

add_line(mdl, 'From_T_ctrl/1',       'Ctrl_Mux/1', 'autorouting', 'smart');
add_line(mdl, 'From_EKF_ctrl/1',     'Ctrl_Mux/2', 'autorouting', 'smart');
add_line(mdl, 'From_Pose_true/1',    'Ctrl_Mux/3', 'autorouting', 'smart');
add_line(mdl, 'Cam_Ey_Noise/1',      'Ctrl_Mux/4', 'autorouting', 'smart');
add_line(mdl, 'Cam_Th_Noise/1',      'Ctrl_Mux/5', 'autorouting', 'smart');
add_line(mdl, 'US_Range_Noise/1',    'Ctrl_Mux/6', 'autorouting', 'smart');
add_line(mdl, 'Ctrl_Mux/1',          'Stanley_FSM_Controller/1', 'autorouting', 'smart');
add_line(mdl, 'Stanley_FSM_Controller/1', 'Ctrl_ZOH/1', 'autorouting', 'smart');
add_line(mdl, 'Ctrl_ZOH/1',          'Ctrl_Demux/1', 'autorouting', 'smart');

%% ==================== ROW 2: NON-IDEAL PLANT & ACTUATOR ERRORS ====================
add_block('simulink/Signal Routing/From', [mdl '/From_Vcmd'], ...
    'GotoTag', 'Vcmd_sig', 'Position', [40, 380, 120, 400]);
add_block('simulink/Signal Routing/From', [mdl '/From_Wcmd'], ...
    'GotoTag', 'Wcmd_sig', 'Position', [40, 430, 120, 450]);

% Inverse Kinematics: wR = (v + L/2*w)/r, wL = (v - L/2*w)/r
add_block('simulink/Math Operations/Gain', [mdl '/Half_L'], ...
    'Gain', num2str(P.L / 2), 'Position', [150, 425, 200, 455]);
add_block('simulink/Math Operations/Sum', [mdl '/Sum_wR'], ...
    'Inputs', '++', 'Position', [235, 375, 260, 405]);
add_block('simulink/Math Operations/Sum', [mdl '/Sum_wL'], ...
    'Inputs', '+-', 'Position', [235, 435, 260, 465]);
add_block('simulink/Math Operations/Gain', [mdl '/Inv_r_R'], ...
    'Gain', num2str(1 / P.r), 'Position', [285, 375, 335, 405]);
add_block('simulink/Math Operations/Gain', [mdl '/Inv_r_L'], ...
    'Gain', num2str(1 / P.r), 'Position', [285, 435, 335, 465]);

% L/R DC Motor Gain Mismatch + Saturation + First-Order Lag
add_block('simulink/Math Operations/Gain', [mdl '/Motor_Mismatch_R'], ...
    'Gain', num2str(E.motor_gain_R), 'Position', [360, 375, 415, 405]);
add_block('simulink/Math Operations/Gain', [mdl '/Motor_Mismatch_L'], ...
    'Gain', num2str(E.motor_gain_L), 'Position', [360, 435, 415, 465]);

tau = max(E.motor_tau, 1e-4); % avoid 0 denominator in Transfer Fcn
add_block('simulink/Continuous/Transfer Fcn', [mdl '/Motor_Lag_R'], ...
    'Numerator', '[1]', 'Denominator', sprintf('[%.4f 1]', tau), ...
    'Position', [445, 372, 515, 408]);
add_block('simulink/Continuous/Transfer Fcn', [mdl '/Motor_Lag_L'], ...
    'Numerator', '[1]', 'Denominator', sprintf('[%.4f 1]', tau), ...
    'Position', [445, 432, 515, 468]);

% Tap actual shaft speeds for wheel encoders (before ground slip!)
add_block('simulink/Signal Routing/Goto', [mdl '/Goto_wR_shaft'], ...
    'GotoTag', 'wR_shaft', 'Position', [540, 335, 615, 355]);
add_block('simulink/Signal Routing/Goto', [mdl '/Goto_wL_shaft'], ...
    'GotoTag', 'wL_shaft', 'Position', [540, 485, 615, 505]);

% Asymmetric Wheel Slip (ground traction loss)
add_block('simulink/Math Operations/Gain', [mdl '/Wheel_Slip_R'], ...
    'Gain', num2str(P.r * (1 - E.wheel_slip_R)), 'Position', [545, 375, 615, 405]);
add_block('simulink/Math Operations/Gain', [mdl '/Wheel_Slip_L'], ...
    'Gain', num2str(P.r * (1 - E.wheel_slip_L)), 'Position', [545, 435, 615, 465]);

% Forward Kinematics: v = 0.5*(vR + vL), omega = (vR - vL)/L + Floor Bump
add_block('simulink/Math Operations/Sum', [mdl '/Sum_v'], ...
    'Inputs', '++', 'Position', [645, 375, 670, 405]);
add_block('simulink/Math Operations/Gain', [mdl '/Half_v'], ...
    'Gain', '0.5', 'Position', [695, 375, 735, 405]);

add_block('simulink/Math Operations/Sum', [mdl '/Sum_w'], ...
    'Inputs', '+-', 'Position', [645, 435, 670, 465]);
add_block('simulink/Math Operations/Gain', [mdl '/Inv_L'], ...
    'Gain', num2str(1 / P.L), 'Position', [695, 435, 735, 465]);

% Floor Bump Disturbance (yaw kick at t ~ 2.2 s)
bump_amp = 0.0;
if E.bump_enabled
    bump_amp = E.bump_yaw_kick(1);
end
add_block('simulink/Sources/Pulse Generator', [mdl '/Floor_Bump_Dist'], ...
    'Amplitude', num2str(bump_amp), 'Period', '20', 'PulseWidth', '1.5', ...
    'PhaseDelay', '2.5', 'Position', [680, 495, 735, 525]);
add_block('simulink/Math Operations/Sum', [mdl '/Sum_w_dist'], ...
    'Inputs', '++', 'Position', [760, 435, 785, 465]);

% Unicycle Kinematics Integrators WITH Initial Pose Offset (y0, theta0)
add_block('simulink/Continuous/Integrator', [mdl '/Int_Theta'], ...
    'InitialCondition', num2str(E.init_theta), 'Position', [825, 435, 860, 465]);
add_block('simulink/Math Operations/Trigonometric Function', [mdl '/Cos_Th'], ...
    'Operator', 'cos', 'Position', [895, 365, 930, 395]);
add_block('simulink/Math Operations/Trigonometric Function', [mdl '/Sin_Th'], ...
    'Operator', 'sin', 'Position', [895, 415, 930, 445]);
add_block('simulink/Math Operations/Product', [mdl '/Prod_xdot'], ...
    'Position', [960, 355, 990, 385]);
add_block('simulink/Math Operations/Product', [mdl '/Prod_ydot'], ...
    'Position', [960, 405, 990, 435]);
add_block('simulink/Continuous/Integrator', [mdl '/Int_X'], ...
    'InitialCondition', '0.0', 'Position', [1025, 355, 1060, 385]);
add_block('simulink/Continuous/Integrator', [mdl '/Int_Y'], ...
    'InitialCondition', num2str(E.init_y), 'Position', [1025, 405, 1060, 435]);

% Bundle True Pose [x, y, theta] + Goto tags
add_block('simulink/Signal Routing/Mux', [mdl '/TruePose_Mux'], ...
    'Inputs', '3', 'Position', [1100, 355, 1110, 465]);
add_block('simulink/Signal Routing/Goto', [mdl '/Goto_TruePose'], ...
    'GotoTag', 'TruePose_sig', 'Position', [1135, 400, 1225, 420]);
add_block('simulink/Signal Routing/Goto', [mdl '/Goto_X_true'], ...
    'GotoTag', 'X_true', 'Position', [1135, 355, 1210, 375]);
add_block('simulink/Signal Routing/Goto', [mdl '/Goto_Y_true'], ...
    'GotoTag', 'Y_true', 'Position', [1135, 435, 1210, 455]);
add_block('simulink/Signal Routing/Goto', [mdl '/Goto_V_true'], ...
    'GotoTag', 'V_true', 'Position', [770, 340, 840, 360]);
add_block('simulink/Signal Routing/Goto', [mdl '/Goto_W_true'], ...
    'GotoTag', 'W_true', 'Position', [825, 495, 895, 515]);

% Wire Row 2
add_line(mdl, 'From_Vcmd/1', 'Sum_wR/1', 'autorouting', 'smart');
add_line(mdl, 'From_Vcmd/1', 'Sum_wL/1', 'autorouting', 'smart');
add_line(mdl, 'From_Wcmd/1', 'Half_L/1', 'autorouting', 'smart');
add_line(mdl, 'Half_L/1',    'Sum_wR/2', 'autorouting', 'smart');
add_line(mdl, 'Half_L/1',    'Sum_wL/2', 'autorouting', 'smart');
add_line(mdl, 'Sum_wR/1',    'Inv_r_R/1', 'autorouting', 'smart');
add_line(mdl, 'Sum_wL/1',    'Inv_r_L/1', 'autorouting', 'smart');
add_line(mdl, 'Inv_r_R/1',   'Motor_Mismatch_R/1', 'autorouting', 'smart');
add_line(mdl, 'Inv_r_L/1',   'Motor_Mismatch_L/1', 'autorouting', 'smart');
add_line(mdl, 'Motor_Mismatch_R/1', 'Motor_Lag_R/1', 'autorouting', 'smart');
add_line(mdl, 'Motor_Mismatch_L/1', 'Motor_Lag_L/1', 'autorouting', 'smart');
add_line(mdl, 'Motor_Lag_R/1', 'Goto_wR_shaft/1', 'autorouting', 'smart');
add_line(mdl, 'Motor_Lag_L/1', 'Goto_wL_shaft/1', 'autorouting', 'smart');
add_line(mdl, 'Motor_Lag_R/1', 'Wheel_Slip_R/1', 'autorouting', 'smart');
add_line(mdl, 'Motor_Lag_L/1', 'Wheel_Slip_L/1', 'autorouting', 'smart');
add_line(mdl, 'Wheel_Slip_R/1', 'Sum_v/1', 'autorouting', 'smart');
add_line(mdl, 'Wheel_Slip_L/1', 'Sum_v/2', 'autorouting', 'smart');
add_line(mdl, 'Wheel_Slip_R/1', 'Sum_w/1', 'autorouting', 'smart');
add_line(mdl, 'Wheel_Slip_L/1', 'Sum_w/2', 'autorouting', 'smart');
add_line(mdl, 'Sum_v/1',        'Half_v/1', 'autorouting', 'smart');
add_line(mdl, 'Sum_w/1',        'Inv_L/1', 'autorouting', 'smart');
add_line(mdl, 'Inv_L/1',        'Sum_w_dist/1', 'autorouting', 'smart');
add_line(mdl, 'Floor_Bump_Dist/1', 'Sum_w_dist/2', 'autorouting', 'smart');
add_line(mdl, 'Half_v/1',       'Goto_V_true/1', 'autorouting', 'smart');
add_line(mdl, 'Sum_w_dist/1',   'Goto_W_true/1', 'autorouting', 'smart');
add_line(mdl, 'Sum_w_dist/1',   'Int_Theta/1', 'autorouting', 'smart');
add_line(mdl, 'Int_Theta/1',    'Cos_Th/1', 'autorouting', 'smart');
add_line(mdl, 'Int_Theta/1',    'Sin_Th/1', 'autorouting', 'smart');
add_line(mdl, 'Half_v/1',       'Prod_xdot/1', 'autorouting', 'smart');
add_line(mdl, 'Cos_Th/1',       'Prod_xdot/2', 'autorouting', 'smart');
add_line(mdl, 'Half_v/1',       'Prod_ydot/1', 'autorouting', 'smart');
add_line(mdl, 'Sin_Th/1',       'Prod_ydot/2', 'autorouting', 'smart');
add_line(mdl, 'Prod_xdot/1',    'Int_X/1', 'autorouting', 'smart');
add_line(mdl, 'Prod_ydot/1',    'Int_Y/1', 'autorouting', 'smart');
add_line(mdl, 'Int_X/1',        'TruePose_Mux/1', 'autorouting', 'smart');
add_line(mdl, 'Int_Y/1',        'TruePose_Mux/2', 'autorouting', 'smart');
add_line(mdl, 'Int_Theta/1',    'TruePose_Mux/3', 'autorouting', 'smart');
add_line(mdl, 'TruePose_Mux/1', 'Goto_TruePose/1', 'autorouting', 'smart');
add_line(mdl, 'Int_X/1',        'Goto_X_true/1', 'autorouting', 'smart');
add_line(mdl, 'Int_Y/1',        'Goto_Y_true/1', 'autorouting', 'smart');

%% ==================== ROW 3: NOISY SENSORS + 5-STATE 2D EKF ====================
add_block('simulink/Signal Routing/From', [mdl '/From_T_ekf'], ...
    'GotoTag', 'T_sig',    'Position', [40, 580, 120, 600]);
add_block('simulink/Signal Routing/From', [mdl '/From_wR_enc'], ...
    'GotoTag', 'wR_shaft', 'Position', [40, 615, 120, 635]);
add_block('simulink/Signal Routing/From', [mdl '/From_wL_enc'], ...
    'GotoTag', 'wL_shaft', 'Position', [40, 650, 120, 670]);
add_block('simulink/Signal Routing/From', [mdl '/From_W_imu'], ...
    'GotoTag', 'W_true',   'Position', [40, 710, 120, 730]);

% Encoder Noise + Odometry Velocity Computation
add_block('simulink/Sources/Band-Limited White Noise', [mdl '/Enc_Noise_R'], ...
    'Cov', num2str(E.enc_vel_sigma^2 * Ts), 'Ts', num2str(Ts), 'seed', '201', ...
    'Position', [145, 595, 200, 615]);
add_block('simulink/Sources/Band-Limited White Noise', [mdl '/Enc_Noise_L'], ...
    'Cov', num2str(E.enc_vel_sigma^2 * Ts), 'Ts', num2str(Ts), 'seed', '202', ...
    'Position', [145, 675, 200, 695]);
add_block('simulink/Math Operations/Sum', [mdl '/Sum_encR'], ...
    'Inputs', '++', 'Position', [225, 610, 245, 635]);
add_block('simulink/Math Operations/Sum', [mdl '/Sum_encL'], ...
    'Inputs', '++', 'Position', [225, 650, 245, 675]);

add_block('simulink/Math Operations/Sum', [mdl '/Sum_v_odom'], ...
    'Inputs', '++', 'Position', [285, 605, 310, 635]);
add_block('simulink/Math Operations/Gain', [mdl '/Gain_v_odom'], ...
    'Gain', num2str(P.r / 2), 'Position', [335, 605, 385, 635]);
add_block('simulink/Math Operations/Sum', [mdl '/Sum_w_odom'], ...
    'Inputs', '+-', 'Position', [285, 650, 310, 680]);
add_block('simulink/Math Operations/Gain', [mdl '/Gain_w_odom'], ...
    'Gain', num2str(P.r / P.L), 'Position', [335, 650, 385, 680]);

% IMU Gyro Noise + Residual Post-Calibration Drift
add_block('simulink/Sources/Band-Limited White Noise', [mdl '/IMU_Gyro_Noise'], ...
    'Cov', num2str(E.imu_gyro_sigma^2 * Ts), 'Ts', num2str(Ts), 'seed', '301', ...
    'Position', [145, 745, 200, 770]);
add_block('simulink/Sources/Constant', [mdl '/IMU_Residual_Bias'], ...
    'Value', num2str(E.imu_gyro_drift * 0.5), 'Position', [145, 785, 200, 805]);
add_block('simulink/Math Operations/Sum', [mdl '/Sum_imu'], ...
    'Inputs', '+++', 'Position', [255, 710, 280, 765]);

% EKF Input Mux + 5-State EKF Block + Unit Delay (breaks algebraic loop cleanly!)
add_block('simulink/Signal Routing/Mux', [mdl '/EKF_Mux'], ...
    'Inputs', '4', 'Position', [430, 580, 440, 745]);
add_block('simulink/User-Defined Functions/Interpreted MATLAB Fcn', [mdl '/EKF_2D_Estimator'], ...
    'MATLABFcn', 'amr_simulink_ekf(u)', 'OutputDimensions', '5', ...
    'Position', [480, 630, 625, 695]);
add_block('simulink/Discrete/Unit Delay', [mdl '/EKF_Delay'], ...
    'InitialCondition', '[0; 0; 0; 0; 0]', 'SampleTime', num2str(Ts), ...
    'Position', [665, 645, 705, 680]);
add_block('simulink/Signal Routing/Goto', [mdl '/Goto_EKF'], ...
    'GotoTag', 'EKF_sig', 'Position', [745, 652, 825, 672]);

% Wire Row 3
add_line(mdl, 'From_wR_enc/1', 'Sum_encR/1', 'autorouting', 'smart');
add_line(mdl, 'Enc_Noise_R/1', 'Sum_encR/2', 'autorouting', 'smart');
add_line(mdl, 'From_wL_enc/1', 'Sum_encL/1', 'autorouting', 'smart');
add_line(mdl, 'Enc_Noise_L/1', 'Sum_encL/2', 'autorouting', 'smart');
add_line(mdl, 'Sum_encR/1',    'Sum_v_odom/1', 'autorouting', 'smart');
add_line(mdl, 'Sum_encL/1',    'Sum_v_odom/2', 'autorouting', 'smart');
add_line(mdl, 'Sum_encR/1',    'Sum_w_odom/1', 'autorouting', 'smart');
add_line(mdl, 'Sum_encL/1',    'Sum_w_odom/2', 'autorouting', 'smart');
add_line(mdl, 'Sum_v_odom/1',  'Gain_v_odom/1', 'autorouting', 'smart');
add_line(mdl, 'Sum_w_odom/1',  'Gain_w_odom/1', 'autorouting', 'smart');
add_line(mdl, 'From_W_imu/1',  'Sum_imu/1', 'autorouting', 'smart');
add_line(mdl, 'IMU_Gyro_Noise/1', 'Sum_imu/2', 'autorouting', 'smart');
add_line(mdl, 'IMU_Residual_Bias/1', 'Sum_imu/3', 'autorouting', 'smart');
add_line(mdl, 'From_T_ekf/1',  'EKF_Mux/1', 'autorouting', 'smart');
add_line(mdl, 'Gain_v_odom/1', 'EKF_Mux/2', 'autorouting', 'smart');
add_line(mdl, 'Gain_w_odom/1', 'EKF_Mux/3', 'autorouting', 'smart');
add_line(mdl, 'Sum_imu/1',     'EKF_Mux/4', 'autorouting', 'smart');
add_line(mdl, 'EKF_Mux/1',     'EKF_2D_Estimator/1', 'autorouting', 'smart');
add_line(mdl, 'EKF_2D_Estimator/1', 'EKF_Delay/1', 'autorouting', 'smart');
add_line(mdl, 'EKF_Delay/1',   'Goto_EKF/1', 'autorouting', 'smart');

%% ==================== ROW 4 (RIGHT): VERIFICATION SCOPES ====================
% 1. Trajectory_XY
add_block('simulink/Signal Routing/From', [mdl '/From_X_xy'], ...
    'GotoTag', 'X_true', 'Position', [820, 40, 890, 60]);
add_block('simulink/Signal Routing/From', [mdl '/From_Y_xy'], ...
    'GotoTag', 'Y_true', 'Position', [820, 75, 890, 95]);
add_block('simulink/Sinks/XY Graph', [mdl '/Trajectory_XY'], ...
    'xmin', '0', 'xmax', '11', 'ymin', '-0.30', 'ymax', '0.70', ...
    'Position', [940, 45, 995, 95]);
add_line(mdl, 'From_X_xy/1', 'Trajectory_XY/1', 'autorouting', 'smart');
add_line(mdl, 'From_Y_xy/1', 'Trajectory_XY/2', 'autorouting', 'smart');

% 2. CrossTrack_Error_Scope (e_y in cm)
add_block('simulink/Signal Routing/From', [mdl '/From_Ey_sc'], ...
    'GotoTag', 'Ey_cm_sig', 'Position', [820, 140, 900, 160]);
add_block('simulink/Sinks/Scope', [mdl '/CrossTrack_Error_Scope'], ...
    'Position', [945, 135, 995, 165]);
add_line(mdl, 'From_Ey_sc/1', 'CrossTrack_Error_Scope/1', 'autorouting', 'smart');

% 3. Velocity_Yaw_Scope (v_true, v_cmd, omega_true)
add_block('simulink/Signal Routing/From', [mdl '/From_Vt_sc'], ...
    'GotoTag', 'V_true',   'Position', [820, 195, 890, 215]);
add_block('simulink/Signal Routing/From', [mdl '/From_Vc_sc'], ...
    'GotoTag', 'Vcmd_sig', 'Position', [820, 220, 890, 240]);
add_block('simulink/Signal Routing/From', [mdl '/From_Wt_sc'], ...
    'GotoTag', 'W_true',   'Position', [820, 245, 890, 265]);
add_block('simulink/Signal Routing/Mux', [mdl '/Vel_Mux'], ...
    'Inputs', '3', 'Position', [915, 195, 922, 265]);
add_block('simulink/Sinks/Scope', [mdl '/Velocity_Yaw_Scope'], ...
    'Position', [950, 215, 995, 245]);
add_line(mdl, 'From_Vt_sc/1', 'Vel_Mux/1', 'autorouting', 'smart');
add_line(mdl, 'From_Vc_sc/1', 'Vel_Mux/2', 'autorouting', 'smart');
add_line(mdl, 'From_Wt_sc/1', 'Vel_Mux/3', 'autorouting', 'smart');
add_line(mdl, 'Vel_Mux/1',    'Velocity_Yaw_Scope/1', 'autorouting', 'smart');

% 4. EKF_vs_True_Scope (True Pose vs EKF Estimate)
add_block('simulink/Signal Routing/From', [mdl '/From_TP_sc'], ...
    'GotoTag', 'TruePose_sig', 'Position', [880, 615, 965, 635]);
add_block('simulink/Signal Routing/From', [mdl '/From_EKF_sc'], ...
    'GotoTag', 'EKF_sig', 'Position', [880, 660, 965, 680]);
add_block('simulink/Signal Routing/Selector', [mdl '/Sel_EKF_3'], ...
    'InputPortWidth', '5', 'Indices', '[1 2 3]', 'Position', [995, 658, 1040, 682]);
add_block('simulink/Signal Routing/Mux', [mdl '/EKF_Cmp_Mux'], ...
    'Inputs', '2', 'Position', [1070, 620, 1078, 680]);
add_block('simulink/Sinks/Scope', [mdl '/EKF_vs_True_Scope'], ...
    'Position', [1110, 635, 1155, 665]);
add_line(mdl, 'From_TP_sc/1',  'EKF_Cmp_Mux/1', 'autorouting', 'smart');
add_line(mdl, 'From_EKF_sc/1', 'Sel_EKF_3/1', 'autorouting', 'smart');
add_line(mdl, 'Sel_EKF_3/1',   'EKF_Cmp_Mux/2', 'autorouting', 'smart');
add_line(mdl, 'EKF_Cmp_Mux/1', 'EKF_vs_True_Scope/1', 'autorouting', 'smart');

save_system(mdl);
fprintf('Successfully generated %s.slx (Task %d | Error: %s | Speed: %s)\n', ...
    mdl, task_id, error_mode, speed_mode);
fprintf('Press Run in Simulink or run: sim(''%s'')\n', mdl);
end
