# amr_localization

**Owner:** State estimation. Wheel odometry and 2D EKF sensor fusion (**wheel encoders + IMU**).

## Node
| Node | Subscribes | Publishes |
|---|---|---|
| `localization_node` | `/joint_states` (`sensor_msgs/JointState`), `/imu/data` (`sensor_msgs/Imu`) | `/odom` (`nav_msgs/Odometry`), `/state_estimate` (`nav_msgs/Odometry`), TF `odom → base_link` |

## What it does
- **Wheel odometry (`/odom`):** integrates left/right wheel rotation from `/joint_states` using `wheel_radius` and `wheelbase`.
- **Startup gyro bias calibration:** averages the first `imu_bias_samples` stationary readings of `/imu/data` `angular_velocity.z` and subtracts that bias from future IMU readings.
- **2D EKF (`/state_estimate` + TF):** custom 5-state `[x, y, theta, v, omega]` Extended Kalman Filter in `localization_node.py` that fuses wheel `(v, omega)` with bias-corrected IMU `omega`.

## SSOT Configuration
- **No hardcoded values** in `localization_node.py` — missing parameters fail fast at startup.
- EKF tuning, topics, TF frames, and `imu_bias_samples`: `config/localization.yaml`.
- Physical `wheel_radius` and `wheelbase`: `config/robot_params.yaml`.
- Wheel `joint_names`: `config/sensor_params.yaml`.

## Run
```bash
cd ros2_ws && colcon build --symlink-install --packages-select amr_localization && source install/setup.bash
ros2 run amr_localization localization_node --ros-args --params-file ../config/localization.yaml
```

## Tuning
- Increase `r_odom_omega` (or lower `r_imu_omega`) in `config/localization.yaml` to trust the IMU gyro more than wheel encoders during turns/slip.
- Set `imu_bias_samples: 0` to skip stationary gyro calibration (e.g. in simulation).
- Keep the robot stationary for ~1 s at startup when `imu_bias_samples > 0`.
- Full equations, covariance justification, and validation plots belong in `docs/report/` (state-estimation section).
