# modeling/matlab/ — MATLAB/Simulink Bonus Suite (AMR-LNS)

**Owner:** Robot modeling and simulation (optional bonus per project description §5.7).

All physical, geometry, localization, and control constants are synchronized with the repository SSOT (`config/*.yaml` and `ros2_ws/src/amr_description/urdf/dr-drive.urdf`).

## Files

| File | Purpose |
|---|---|
| `amr_params.m` | SSOT parameters + `'ideal'`, `'realistic'`, `'stress'` error presets + `'safe'`, `'race'`, `'adaptive'` speed profiles |
| `amr_ekf_step.m` | 5-state 2D EKF (`[x, y, theta, v, omega]`) mirroring `amr_localization/localization_node.py` (Joseph form + IMU gyro fusion) |
| `amr_step_controller.m` | Closed-loop Mission FSM + Stanley lateral control + Quintic S-curve lane change with curvature feed-forward + Speed PI + Adaptive Speed |
| `amr_simulate_run.m` | Full plant + non-ideal error simulator (initial offset, camera/IMU/encoder/ultrasonic noise & latency, wheel slip, L/R motor mismatch, motor lag, floor bumps) |
| `run_amr_simulation.m` | One-click script comparing **Ideal vs Realistic (Raw Odom) vs Realistic (2D EKF)** and **Safe / Race / Adaptive** speed profiles; saves figures to `figures/` |
| `run_monte_carlo.m` | 30-trial randomized robustness stress test for Task 1 and Task 2 |
| `build_simulink_model.m` | Programmatically builds `amr_closed_loop.slx` (`ode4`, `0.02 s`) with visible Error Injection blocks, 2D EKF, clean `From`/`Goto` routing, and 4 Scopes |
| `amr_simulink_controller.m` | Flat-vector wrapper for Simulink's `Interpreted MATLAB Function` controller block |
| `amr_simulink_ekf.m` | Flat-vector wrapper for Simulink's `Interpreted MATLAB Function` 2D EKF block |

## How to Run (MATLAB Online / Desktop MATLAB)

```matlab
cd modeling/matlab

% 1. Full Ideal vs Realistic (Raw vs EKF) + Speed Profile comparison & figures
run_amr_simulation

% 2. 30-trial Monte Carlo robustness validation
run_monte_carlo

% 3. Build and run the Simulink closed-loop model with Error Injection + EKF
build_simulink_model(2, 'realistic', 'adaptive')   % Task 2, realistic errors, adaptive speed
sim('amr_closed_loop')
```

To generate Task 1 or an Ideal comparison in Simulink:
```matlab
build_simulink_model(1, 'realistic', 'race')       % Task 1 with initial offset + noise + bumps
build_simulink_model(2, 'ideal',     'race')       % Task 2 ideal reference
```
