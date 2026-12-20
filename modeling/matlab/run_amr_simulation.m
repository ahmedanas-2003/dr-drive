function run_amr_simulation()
% RUN_AMR_SIMULATION  Main MATLAB/Simulink Bonus Verification Script (AMR-LNS)
%
% Compares Ideal vs Realistic (Raw Odometry) vs Realistic (2D EKF Sensor Fusion)
% across both Task 1 (Single-Lane Follow) and Task 2 (Two-Lane Obstacle Avoidance),
% plus Safe / Race / Adaptive speed profiles for competition optimization.
%
% Usage in MATLAB Online or Desktop MATLAB (or GNU Octave):
%   >> cd modeling/matlab
%   >> run_amr_simulation
%
% Outputs:
%   - Formatted KPI comparison tables in the Command Window
%   - Publication-ready figures saved in modeling/matlab/figures/:
%       fig1_task1_ideal_vs_realistic.png
%       fig2_task2_ideal_vs_realistic.png
%       fig3_ekf_vs_raw_odom_errors.png
%       fig4_competition_speed_profiles.png

close all;

out_dir = fullfile(fileparts(mfilename('fullpath')), 'figures');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

fprintf('================================================================================\n');
fprintf('  AMR-LNS (dr-drive) — Non-Ideal Error Injection, 2D EKF & Speed Study\n');
fprintf('  Parameters synced with repo SSOT (config/*.yaml & dr-drive.urdf)\n');
fprintf('================================================================================\n\n');

%% 1. Run Task 1 & Task 2 Comparison: Ideal vs Realistic Raw vs Realistic + EKF
P_ideal = amr_params('ideal',     'race');
P_real  = amr_params('realistic', 'race');

t1_ideal = amr_simulate_run(1, P_ideal, true,  42);
t1_raw   = amr_simulate_run(1, P_real,  false, 42);
t1_ekf   = amr_simulate_run(1, P_real,  true,  42);

t2_ideal = amr_simulate_run(2, P_ideal, true,  42);
t2_raw   = amr_simulate_run(2, P_real,  false, 42);
t2_ekf   = amr_simulate_run(2, P_real,  true,  42);

%% 2. Run Competition Speed Profiles under Full Realistic Errors + EKF
P_safe  = amr_params('realistic', 'safe');
P_race  = amr_params('realistic', 'race');
P_adapt = amr_params('realistic', 'adaptive');

sp_t1_safe  = amr_simulate_run(1, P_safe,  true, 42);
sp_t1_race  = amr_simulate_run(1, P_race,  true, 42);
sp_t1_adapt = amr_simulate_run(1, P_adapt, true, 42);

sp_t2_safe  = amr_simulate_run(2, P_safe,  true, 42);
sp_t2_race  = amr_simulate_run(2, P_race,  true, 42);
sp_t2_adapt = amr_simulate_run(2, P_adapt, true, 42);

%% 3. Print Summary Tables
fprintf('--- TABLE 1: Ideal vs Realistic (Raw Odom) vs Realistic (2D EKF) [Race 1.0 m/s] ---\n');
fprintf('%-28s | %7s | %8s | %8s | %7s | %6s | %s\n', ...
    'Scenario', 'Time(s)', 'Max|ey|', 'RMS ey', 'Touches', 'Coll?', 'Status');
fprintf('%s\n', repmat('-', 1, 86));
print_row('Task 1 — Ideal',              t1_ideal.kpi);
print_row('Task 1 — Realistic (Raw)',    t1_raw.kpi);
print_row('Task 1 — Realistic (2D EKF)', t1_ekf.kpi);
fprintf('%s\n', repmat('-', 1, 86));
print_row('Task 2 — Ideal',              t2_ideal.kpi);
print_row('Task 2 — Realistic (Raw)',    t2_raw.kpi);
print_row('Task 2 — Realistic (2D EKF)', t2_ekf.kpi);
fprintf('\n');

fprintf('--- TABLE 2: EKF Sensor Fusion Impact (Task 2 Realistic Errors) ---\n');
fprintf('  Raw Wheel Odometry Lateral RMSE  : %5.2f cm   (Wheel Slip + Encoder Noise)\n', t2_ekf.kpi.raw_odom_y_rmse);
fprintf('  2D EKF Lateral RMSE              : %5.2f cm   (Odom + Bias-Calibrated IMU)\n', t2_ekf.kpi.ekf_y_rmse);
fprintf('  Raw Wheel Odometry Heading RMSE  : %5.2f deg\n', t2_ekf.kpi.raw_odom_th_rmse);
fprintf('  2D EKF Heading RMSE              : %5.2f deg\n\n', t2_ekf.kpi.ekf_th_rmse);

fprintf('--- TABLE 3: Competition Speed Profiles (Realistic Errors + 2D EKF) ---\n');
fprintf('%-26s | %8s | %8s | %9s | %7s | %s\n', ...
    'Profile (Task 1 + Task 2)', 'T1 (s)', 'T2 (s)', 'Total (s)', 'Touches', 'Status');
fprintf('%s\n', repmat('-', 1, 82));
print_speed_row('Run 1: Safe (0.60 m/s)',       sp_t1_safe.kpi,  sp_t2_safe.kpi);
print_speed_row('Run 2: Race (1.00 m/s)',       sp_t1_race.kpi,  sp_t2_race.kpi);
print_speed_row('Run 3: Adaptive (1.30/0.75)',  sp_t1_adapt.kpi, sp_t2_adapt.kpi);
fprintf('\n');

%% 4. Generate Figures (Compatible with MATLAB Online & GNU Octave)
is_octave = (exist('OCTAVE_VERSION', 'builtin') ~= 0);
vis_flag = 'on';
if is_octave
    vis_flag = 'off';
end

% --- Figure 1: Task 1 Ideal vs Realistic ---
f1 = figure('Visible', vis_flag, 'Position', [100, 100, 1050, 580], 'Color', 'w');
subplot(2, 1, 1); hold on; grid on;
h_t  = plot([0, 10.5], [ 0.20,  0.20], 'k-',  'LineWidth', 2.0);
plot([0, 10.5], [-0.20, -0.20], 'k-',  'LineWidth', 2.0);
h_l  = plot([0, 10.5], [ P_real.max_offset,  P_real.max_offset], 'r--', 'LineWidth', 1.1);
plot([0, 10.5], [-P_real.max_offset, -P_real.max_offset], 'r--', 'LineWidth', 1.1);
h_id = plot(t1_ideal.x, t1_ideal.y, 'b--', 'LineWidth', 1.6);
h_rw = plot(t1_raw.x,   t1_raw.y,   'm:',  'LineWidth', 1.8);
h_ek = plot(t1_ekf.x,   t1_ekf.y,   'g-',  'LineWidth', 2.2);
xlim([0, 10.2]); ylim([-0.24, 0.24]);
xlabel('x along track (m)'); ylabel('y lateral (m)');
title('Task 1 Trajectory: Ideal vs Realistic Non-Ideal Simulation (Init Offset + Noise + Slip + Bumps)');
legend([h_t, h_l, h_id, h_rw, h_ek], ...
       {'Lane Tape', 'Wheel-Touch Limit (+/-6.66 cm)', 'Ideal (0 cm init)', ...
        'Realistic Raw Odom', 'Realistic + 2D EKF'}, ...
       'Location', 'southeast');

subplot(2, 1, 2); hold on; grid on;
h_l2  = plot([0, 10.5], [ P_real.max_offset*100,  P_real.max_offset*100], 'r--', 'LineWidth', 1.2);
plot([0, 10.5], [-P_real.max_offset*100, -P_real.max_offset*100], 'r--', 'LineWidth', 1.2);
h_id2 = plot(t1_ideal.x, t1_ideal.ey_true*100, 'b--', 'LineWidth', 1.5);
h_rw2 = plot(t1_raw.x,   t1_raw.ey_true*100,   'm:',  'LineWidth', 1.8);
h_ek2 = plot(t1_ekf.x,   t1_ekf.ey_true*100,   'g-',  'LineWidth', 2.2);
xlim([0, 10.0]); ylim([-8, 8]);
xlabel('x along track (m)'); ylabel('Cross-Track Error e_y (cm)');
title('Task 1 Cross-Track Error Rejection (Floor Bumps at x = 2.2 m and 6.0 m)');
legend([h_l2, h_id2, h_rw2, h_ek2], ...
       {'Tape Limit (+/-6.66 cm)', 'Ideal', 'Realistic Raw', 'Realistic + 2D EKF'}, ...
       'Location', 'northeast');
save_fig(f1, fullfile(out_dir, 'fig1_task1_ideal_vs_realistic.png'));

% --- Figure 2: Task 2 Ideal vs Realistic ---
f2 = figure('Visible', vis_flag, 'Position', [120, 120, 1050, 620], 'Color', 'w');
subplot(2, 1, 1); hold on; grid on;
h_o2 = plot([0, 10.5], [-0.20, -0.20], 'k-',  'LineWidth', 2.0);
h_c2 = plot([0, 10.5], [ 0.20,  0.20], 'k--', 'LineWidth', 1.5);
plot([0, 10.5], [ 0.60,  0.60], 'k-',  'LineWidth', 2.0);
for oi = 1:size(P_real.obs_positions, 1)
    bx = P_real.obs_positions(oi, 1); by = P_real.obs_positions(oi, 2);
    bs = P_real.obs_box_size;
    rectangle('Position', [bx - bs/2, by - bs/2, bs, bs], ...
              'FaceColor', [0.85, 0.45, 0.15], 'EdgeColor', 'k', 'LineWidth', 1.2);
end
h_t2_id = plot(t2_ideal.x, t2_ideal.y, 'b--', 'LineWidth', 1.6);
h_t2_rw = plot(t2_raw.x,   t2_raw.y,   'm:',  'LineWidth', 1.8);
h_t2_ek = plot(t2_ekf.x,   t2_ekf.y,   'g-',  'LineWidth', 2.2);
xlim([0, 10.5]); ylim([-0.28, 0.68]);
xlabel('x along track (m)'); ylabel('y lateral (m)');
title('Task 2 Two-Lane Obstacle Avoidance: Ideal vs Realistic Raw Odom vs Realistic + 2D EKF');
legend([h_o2, h_c2, h_t2_id, h_t2_rw, h_t2_ek], ...
       {'Outer Tape', 'Center Divider', 'Ideal', 'Realistic (Raw Odom)', 'Realistic (2D EKF)'}, ...
       'Location', 'northwest');

subplot(2, 1, 2); hold on; grid on;
h_v1 = plot(t2_ideal.t, t2_ideal.v, 'b--', 'LineWidth', 1.4);
h_v2 = plot(t2_ekf.t,   t2_ekf.v,   'g-',  'LineWidth', 1.8);
h_w2 = plot(t2_ekf.t,   t2_ekf.omega, 'r-', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('v (m/s) & \omega (rad/s)');
title('Task 2 Velocity & Yaw-Rate Response (Motor Lag + L/R Mismatch + Curvature Feed-Forward)');
legend([h_v1, h_v2, h_w2], ...
       {'v_{ideal} (m/s)', 'v_{realistic+EKF} (m/s)', '\omega_{realistic+EKF} (rad/s)'}, ...
       'Location', 'southeast');
save_fig(f2, fullfile(out_dir, 'fig2_task2_ideal_vs_realistic.png'));

% --- Figure 3: EKF vs Raw Odometry Localization Error (Task 2) ---
f3 = figure('Visible', vis_flag, 'Position', [140, 140, 1050, 560], 'Color', 'w');
y_true_rel  = t2_ekf.y - t2_ekf.y(1);
th_true_rel = atan2(sin(t2_ekf.theta - t2_ekf.theta(1)), cos(t2_ekf.theta - t2_ekf.theta(1)));
err_y_raw   = (t2_ekf.y_odom - y_true_rel) * 100;
err_y_ekf   = (t2_ekf.y_est  - t2_ekf.y)   * 100;
err_th_raw  = rad2deg(atan2(sin(t2_ekf.theta_odom - th_true_rel), cos(t2_ekf.theta_odom - th_true_rel)));
err_th_ekf  = rad2deg(atan2(sin(t2_ekf.theta_est  - t2_ekf.theta), cos(t2_ekf.theta_est  - t2_ekf.theta)));

subplot(2, 1, 1); hold on; grid on;
h_ey1 = plot(t2_ekf.t, err_y_raw, 'r--', 'LineWidth', 1.8);
h_ey2 = plot(t2_ekf.t, err_y_ekf, 'b-',  'LineWidth', 2.2);
xlabel('Time (s)'); ylabel('Lateral Estimation Error (cm)');
title('State Estimation Error: Raw Wheel Odometry vs 5-State 2D EKF (Asymmetric Slip)');
legend([h_ey1, h_ey2], ...
       {sprintf('Raw Wheel Odometry (RMSE = %.2f cm)', t2_ekf.kpi.raw_odom_y_rmse), ...
        sprintf('2D EKF Odom+IMU+Cam (RMSE = %.2f cm)', t2_ekf.kpi.ekf_y_rmse)}, ...
       'Location', 'southwest');

subplot(2, 1, 2); hold on; grid on;
h_th1 = plot(t2_ekf.t, err_th_raw, 'r--', 'LineWidth', 1.8);
h_th2 = plot(t2_ekf.t, err_th_ekf, 'b-',  'LineWidth', 2.2);
xlabel('Time (s)'); ylabel('Heading Estimation Error (deg)');
title('Heading Drift Rejection: Bias-Calibrated IMU Fusion vs Wheel Odometry');
legend([h_th1, h_th2], ...
       {sprintf('Raw Wheel Odometry (RMSE = %.2f deg)', t2_ekf.kpi.raw_odom_th_rmse), ...
        sprintf('2D EKF Odom+IMU+Cam (RMSE = %.2f deg)', t2_ekf.kpi.ekf_th_rmse)}, ...
       'Location', 'southwest');
save_fig(f3, fullfile(out_dir, 'fig3_ekf_vs_raw_odom_errors.png'));

% --- Figure 4: Competition Speed Profiles (Task 2 under Realistic Errors) ---
f4 = figure('Visible', vis_flag, 'Position', [160, 160, 1050, 580], 'Color', 'w');
subplot(2, 1, 1); hold on; grid on;
h_o4 = plot([0, 10.5], [-0.20, -0.20], 'k-',  'LineWidth', 2.0);
h_c4 = plot([0, 10.5], [ 0.20,  0.20], 'k--', 'LineWidth', 1.2);
plot([0, 10.5], [ 0.60,  0.60], 'k-',  'LineWidth', 2.0);
for oi = 1:size(P_real.obs_positions, 1)
    bx = P_real.obs_positions(oi, 1); by = P_real.obs_positions(oi, 2);
    bs = P_real.obs_box_size;
    rectangle('Position', [bx - bs/2, by - bs/2, bs, bs], ...
              'FaceColor', [0.85, 0.45, 0.15], 'EdgeColor', 'k');
end
h_s1 = plot(sp_t2_safe.x,  sp_t2_safe.y,  'b-',  'LineWidth', 1.8);
h_s2 = plot(sp_t2_race.x,  sp_t2_race.y,  'g-',  'LineWidth', 1.8);
h_s3 = plot(sp_t2_adapt.x, sp_t2_adapt.y, 'r-',  'LineWidth', 2.2);
xlim([0, 10.5]); ylim([-0.28, 0.68]);
xlabel('x along track (m)'); ylabel('y lateral (m)');
title('Task 2 Trajectories Across 3 Competition Speed Profiles (Full Realistic Errors)');
legend([h_o4, h_c4, h_s1, h_s2, h_s3], ...
       {'Outer Tape', 'Center Divider', ...
        sprintf('Run 1 Safe 0.60 m/s (%.2f s)',          sp_t2_safe.kpi.time_10m_s), ...
        sprintf('Run 2 Race 1.00 m/s (%.2f s)',          sp_t2_race.kpi.time_10m_s), ...
        sprintf('Run 3 Adaptive 1.30/0.75 m/s (%.2f s)', sp_t2_adapt.kpi.time_10m_s)}, ...
       'Location', 'northwest');

subplot(2, 1, 2); hold on; grid on;
h_vs1 = plot(sp_t2_safe.x,  sp_t2_safe.v,  'b-', 'LineWidth', 1.8);
h_vs2 = plot(sp_t2_race.x,  sp_t2_race.v,  'g-', 'LineWidth', 1.8);
h_vs3 = plot(sp_t2_adapt.x, sp_t2_adapt.v, 'r-', 'LineWidth', 2.2);
xlim([0, 10.2]); ylim([0, 1.5]);
xlabel('x along track (m)'); ylabel('Forward Speed v (m/s)');
title('Adaptive Speed Scheduling: Fast Straight Cruise + Automatic Slowdown on Lane Switch');
legend([h_vs1, h_vs2, h_vs3], ...
       {'Safe (0.60 m/s)', 'Race (1.00 m/s)', 'Adaptive (1.30 straight / 0.75 lane switch)'}, ...
       'Location', 'southeast');
save_fig(f4, fullfile(out_dir, 'fig4_competition_speed_profiles.png'));

fprintf('Saved 4 verification figures to: %s\n', out_dir);
end

% -------------------------------------------------------------------------
function print_row(label, kpi)
status = 'FAIL';
if kpi.pass, status = 'PASS'; end
coll_str = 'No';
if kpi.collided, coll_str = 'YES'; end
fprintf('%-28s | %7.2f | %5.2f cm | %5.2f cm | %7d | %6s | %s\n', ...
    label, kpi.time_10m_s, kpi.max_ey_cm, kpi.rms_ey_cm, kpi.tape_touches, coll_str, status);
end

function print_speed_row(label, k1, k2)
status = 'FAIL';
if k1.pass && k2.pass, status = 'PASS'; end
fprintf('%-26s | %8.2f | %8.2f | %9.2f | %7d | %s\n', ...
    label, k1.time_10m_s, k2.time_10m_s, k1.time_10m_s + k2.time_10m_s, ...
    k1.tape_touches + k2.tape_touches, status);
end

function save_fig(fig_handle, filepath)
try
    print(fig_handle, filepath, '-dpng', '-r150');
catch
    saveas(fig_handle, filepath);
end
end
