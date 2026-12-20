function run_monte_carlo(N_trials, speed_mode)
% RUN_MONTE_CARLO  Randomized Robustness Stress Test (30 Trials per Task)
%
% Validates that AMR-LNS passes Task 1 and Task 2 with 0 tape touches and
% 0 collisions under randomized simultaneous hardware/sensor disturbances:
%   - Random initial lateral offset in [-3.2 cm, +3.2 cm]
%   - Random initial heading error in [-3.5 deg, +3.5 deg]
%   - Random L/R motor gain mismatch up to +/-5%
%   - Random asymmetric wheel slip in [0%, 6%]
%   - Random IMU turn-on gyro bias in [-0.05, +0.05] rad/s
%   - Random floor bump locations & amplitudes
%   - Independent sensor noise seeds per trial

if nargin < 1 || isempty(N_trials),   N_trials   = 30;         end
if nargin < 2 || isempty(speed_mode), speed_mode = 'adaptive'; end
close all;

out_dir = fullfile(fileparts(mfilename('fullpath')), 'figures');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

fprintf('=========================================================================\n');
fprintf('  AMR-LNS Monte Carlo Robustness Validation (%d trials/task, mode=%s)\n', ...
    N_trials, speed_mode);
fprintf('=========================================================================\n');

for task_id = 1:2
    pass_cnt     = 0;
    touch_total  = 0;
    coll_total   = 0;
    times        = zeros(N_trials, 1);
    max_ey_all   = zeros(N_trials, 1);
    ekf_y_all    = zeros(N_trials, 1);
    raw_y_all    = zeros(N_trials, 1);
    runs_cell    = cell(N_trials, 1);

    for i = 1:N_trials
        P = amr_params('realistic', speed_mode);
        % Randomize hardware/environment uncertainties deterministically per trial
        if exist('rng', 'file') || exist('rng', 'builtin')
            rng(1000 * task_id + i, 'twister');
        else
            rand('state', 1000 * task_id + i);
            randn('state', 1000 * task_id + i);
        end
        P.err.init_y         = (2 * rand() - 1) * 0.032;          % +/-3.2 cm
        P.err.init_theta     = deg2rad((2 * rand() - 1) * 3.5);   % +/-3.5 deg
        P.err.motor_gain_L   = 1.0 + (2 * rand() - 1) * 0.05;     % +/-5%
        P.err.motor_gain_R   = 1.0 + (2 * rand() - 1) * 0.05;     % +/-5%
        P.err.wheel_slip_L   = rand() * 0.06;                     % 0..6%
        P.err.wheel_slip_R   = rand() * 0.06;                     % 0..6%
        P.err.imu_gyro_bias  = (2 * rand() - 1) * 0.05;           % +/-2.9 deg/s
        P.err.bump_x         = [1.5 + rand() * 1.5, 5.5 + rand() * 1.2];
        P.err.bump_yaw_kick  = (2 * rand(1, 2) - 1) * 0.35;
        P.err.bump_lat_vel   = (2 * rand(1, 2) - 1) * 0.04;

        res = amr_simulate_run(task_id, P, true, 5000 * task_id + i);
        runs_cell{i} = res;
        if res.kpi.pass, pass_cnt = pass_cnt + 1; end
        touch_total   = touch_total + res.kpi.tape_touches;
        coll_total    = coll_total  + double(res.kpi.collided);
        times(i)      = res.kpi.time_10m_s;
        max_ey_all(i) = res.kpi.max_ey_cm;
        ekf_y_all(i)  = res.kpi.ekf_y_rmse;
        raw_y_all(i)  = res.kpi.raw_odom_y_rmse;
    end

    fprintf('\nTask %d Results (%d Trials):\n', task_id, N_trials);
    fprintf('  Pass Rate               : %d / %d (%.1f%%)\n', pass_cnt, N_trials, 100*pass_cnt/N_trials);
    fprintf('  Total Tape Touches      : %d\n', touch_total);
    fprintf('  Total Collisions        : %d\n', coll_total);
    fprintf('  10 m Time (Mean +/- SD) : %.2f +/- %.2f s (Best: %.2f s, Worst: %.2f s)\n', ...
        mean(times), std(times), min(times), max(times));
    fprintf('  Max |e_y| (Mean / Max)  : %.2f cm / %.2f cm  (Limit: 6.66 cm)\n', ...
        mean(max_ey_all), max(max_ey_all));
    fprintf('  EKF vs Raw Odom Y-RMSE  : %.2f cm vs %.2f cm\n', ...
        mean(ekf_y_all), mean(raw_y_all));

    all_runs{task_id} = runs_cell;
    all_times{task_id} = times;
end

%% Plot Monte Carlo Trajectory Envelopes
is_octave = (exist('OCTAVE_VERSION', 'builtin') ~= 0);
vis_flag = 'on';
if is_octave, vis_flag = 'off'; end

P0 = amr_params('realistic', speed_mode);
f5 = figure('Visible', vis_flag, 'Position', [100, 100, 1050, 600], 'Color', 'w');

subplot(2, 1, 1); hold on; grid on;
plot([0, 10.5], [ 0.20,  0.20], 'k-', 'LineWidth', 2.0);
plot([0, 10.5], [-0.20, -0.20], 'k-', 'LineWidth', 2.0);
plot([0, 10.5], [ P0.max_offset,  P0.max_offset], 'r--', 'LineWidth', 1.2);
plot([0, 10.5], [-P0.max_offset, -P0.max_offset], 'r--', 'LineWidth', 1.2);
for i = 1:N_trials
    r = all_runs{1}{i};
    plot(r.x, r.y, 'Color', [0.1, 0.55, 0.85], 'LineWidth', 0.8);
end
xlim([0, 10.2]); ylim([-0.24, 0.24]);
xlabel('x along track (m)'); ylabel('y (m)');
title(sprintf('Task 1 Monte Carlo Envelope (%d Randomized Trials, Adaptive Speed)', N_trials));

subplot(2, 1, 2); hold on; grid on;
plot([0, 10.5], [-0.20, -0.20], 'k-',  'LineWidth', 2.0);
plot([0, 10.5], [ 0.20,  0.20], 'k--', 'LineWidth', 1.2);
plot([0, 10.5], [ 0.60,  0.60], 'k-',  'LineWidth', 2.0);
for oi = 1:size(P0.obs_positions, 1)
    bx = P0.obs_positions(oi, 1); by = P0.obs_positions(oi, 2);
    bs = P0.obs_box_size;
    rectangle('Position', [bx - bs/2, by - bs/2, bs, bs], ...
              'FaceColor', [0.85, 0.45, 0.15], 'EdgeColor', 'k');
end
for i = 1:N_trials
    r = all_runs{2}{i};
    plot(r.x, r.y, 'Color', [0.15, 0.65, 0.30], 'LineWidth', 0.8);
end
xlim([0, 10.5]); ylim([-0.28, 0.68]);
xlabel('x along track (m)'); ylabel('y (m)');
title(sprintf('Task 2 Monte Carlo Envelope (%d Randomized Trials, Adaptive Speed)', N_trials));

try
    print(f5, fullfile(out_dir, 'fig5_monte_carlo_validation.png'), '-dpng', '-r150');
catch
    saveas(f5, fullfile(out_dir, 'fig5_monte_carlo_validation.png'));
end
fprintf('\nSaved Monte Carlo figure to: %s\n', fullfile(out_dir, 'fig5_monte_carlo_validation.png'));
end
