# Mathematical Modeling & Control Derivations — AMR-LNS (`dr-drive`)

All physical parameters match `config/robot_params.yaml`, `config/lane_geometry.yaml`, `config/control_gains.yaml`, `config/localization.yaml`, and `ros2_ws/src/amr_description/urdf/dr-drive.urdf`.

---

## 1. Robot Parameters (SSOT)

| Symbol | Meaning | Value | Source |
|---|---|---|---|
| $L$ | Wheelbase (wheel separation) | $0.2168\text{ m}$ | `dr-drive.urdf` ($y_L=+0.1084, y_R=-0.1084$) |
| $r$ | Drive wheel radius | $0.0443\text{ m}$ | `dr-drive.urdf` / `robot_params.yaml` |
| $M$ | Total robot mass | $1.7324\text{ kg}$ | Base $1.5374 + 2\times 0.095008 + 0.005$ |
| $I_{zz}$ | Yaw moment of inertia | $0.0079618\text{ kg}\cdot\text{m}^2$ | `dr-drive.urdf` |
| $w_{\text{half}}$ | Wheel outer half-width | $0.1234\text{ m}$ | `dr-drive.urdf` / `run_checker.py` |
| $W_{\text{lane}}$ | Single lane width | $0.40\text{ m}$ | `lane_geometry.yaml` |
| $e_{y,\max}$ | Tape-touch lateral margin | $0.0666\text{ m}$ ($6.66\text{ cm}$) | $0.20 - 0.01 - 0.1234$ |

---

## 2. Differential-Drive Kinematics & Non-Ideal Plant Model

### 2.1 Inverse Kinematics (`/cmd_vel` $\to$ Wheel Angular Speeds)
$$\omega_{R,\text{cmd}} = \frac{v_{\text{cmd}} + \frac{L}{2}\omega_{\text{cmd}}}{r}, \qquad \omega_{L,\text{cmd}} = \frac{v_{\text{cmd}} - \frac{L}{2}\omega_{\text{cmd}}}{r}$$

### 2.2 Actuator Dynamics, Mismatch & Wheel Slip (Non-Ideal Model)
Each DC drive wheel includes a stiction deadzone, L/R motor gain mismatch ($g_L, g_R$), saturation ($|\omega| \le \omega_{\text{wheel,max}}$), and first-order electromechanical lag ($\tau_m \approx 0.12\text{ s}$):
$$\tau_m \dot{\omega}_i + \omega_i = \operatorname{sat}\!\left(g_i \cdot \operatorname{dz}(\omega_{i,\text{cmd}})\right), \qquad i \in \{L, R\}$$

Ground contact linear speeds experience longitudinal slip fractions $s_L, s_R \in [0, 1)$:
$$v_L = r\,\omega_L (1 - s_L), \qquad v_R = r\,\omega_R (1 - s_R)$$

### 2.3 Forward Kinematics with External Floor Disturbances
$$v = \frac{v_R + v_L}{2}, \qquad \omega = \frac{v_R - v_L}{L} + \omega_{\text{dist}}(x)$$
$$\dot{x} = v\cos\theta - v_{\text{lat,dist}}(x)\sin\theta, \qquad \dot{y} = v\sin\theta + v_{\text{lat,dist}}(x)\cos\theta, \qquad \dot{\theta} = \omega$$

Note that asymmetric wheel slip ($s_L \neq s_R$) introduces systematic yaw drift into raw wheel odometry because encoders measure shaft speeds $(\omega_L, \omega_R)$ rather than slipped ground speeds $(v_L, v_R)$.

---

## 3. Sensor Error Models

1. **Camera Lane Detector (30 Hz, latency $\Delta t_{\text{cam}}$):**
   $$\tilde{e}_y(t) = e_y(t - \Delta t_{\text{cam}}) + \nu_y, \quad \nu_y \sim \mathcal{N}(0, \sigma_y^2), \qquad \tilde{e}_\psi(t) = e_\psi(t - \Delta t_{\text{cam}}) + \nu_\psi, \quad \nu_\psi \sim \mathcal{N}(0, \sigma_\psi^2)$$
   Confidence drops below threshold when crossing the center divider tape ($|y - 0.20| < 0.075\text{ m}$).
2. **IMU Gyroscope (100 Hz):**
   $$\tilde{\omega}_{\text{imu}}(t) = \omega(t) + b_g(t) + \nu_g, \qquad \dot{b}_g = w_b \sim \mathcal{N}(0, \sigma_{b}^2)$$
   Initial turn-on bias $b_g(0)$ is estimated by stationary averaging over the first $1.0\text{ s}$ (`imu_bias_samples = 100`).
3. **Wheel Encoders (50 Hz):** Quantized to $1024\text{ ticks/rev}$ with additive angular velocity noise.
4. **Ultrasonic HC-SR04 (10 Hz):** Additive range noise $\mathcal{N}(0, \sigma_d^2)$ + occasional echo dropouts, filtered by a 5-sample median filter and 3-hit confirmation debounce (`amr_perception/obstacle_detection_node.py`).

---

## 4. 5-State 2D Extended Kalman Filter (EKF)

Mirrors `ros2_ws/src/amr_localization/amr_localization/localization_node.py`:

$$\mathbf{x}_k = \begin{bmatrix} p_x & p_y & \theta & v & \omega \end{bmatrix}^T$$

### Prediction Step (Constant-Velocity Unicycle)
$$\hat{\mathbf{x}}_{k|k-1} = \begin{bmatrix} p_x + v\cos\theta\,\Delta t \\ p_y + v\sin\theta\,\Delta t \\ \operatorname{wrap}(\theta + \omega\,\Delta t) \\ v \\ \omega \end{bmatrix}, \qquad F_k = \begin{bmatrix} 1 & 0 & -v\sin\theta\,\Delta t & \cos\theta\,\Delta t & 0 \\ 0 & 1 & v\cos\theta\,\Delta t & \sin\theta\,\Delta t & 0 \\ 0 & 0 & 1 & 0 & \Delta t \\ 0 & 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 0 & 1 \end{bmatrix}$$
$$P_{k|k-1} = F_k P_{k-1|k-1} F_k^T + Q\,\Delta t$$

### Measurement Updates (Joseph Form)
- **Wheel Odometry:** $H_{\text{odom}} = \begin{bmatrix}0&0&0&1&0\\0&0&0&0&1\end{bmatrix}$, $R_{\text{odom}} = \operatorname{diag}(0.02,\, 0.15)$
- **Bias-Corrected IMU Gyro-Z:** $H_{\text{imu}} = \begin{bmatrix}0&0&0&0&1\end{bmatrix}$, $R_{\text{imu}} = 0.005$

Because $R_{\text{imu}} \ll R_{\text{odom},\omega}$, the Kalman gain trusts the calibrated gyroscope over slipping wheel odometry for $\omega$, suppressing yaw and lateral drift during lane changes.

---

## 5. Motion Control Laws (`amr_control`)

### 5.1 Stanley Lateral Control (Lane Following)
$$\omega_{\text{cmd}} = k_\theta \left( e_\psi + \operatorname{atan2}\!\left(k_e e_y,\; k_{\text{soft}} + |v|\right) \right)$$

### 5.2 Quintic Lane-Change Trajectory & Curvature Feed-Forward
For normalized progress $\xi = \operatorname{clamp}\!\left(\frac{x - x_0}{L_{lc}}, 0, 1\right)$ and lateral shift $\Delta y = \pm 0.40\text{ m}$:
$$s(\xi) = 10\xi^3 - 15\xi^4 + 6\xi^5, \qquad y_{\text{ref}}(x) = y_0 + \Delta y\, s(\xi)$$
$$\theta_{\text{ref}}(x) = \arctan\!\left(\frac{\Delta y\, s'(\xi)}{L_{lc}}\right), \qquad \kappa_{\text{ref}}(x) = \frac{\Delta y\, s''(\xi) / L_{lc}^2}{\left(1 + \left(\Delta y\, s'(\xi)/L_{lc}\right)^2\right)^{3/2}}$$
$$\omega_{\text{cmd}} = v\,\kappa_{\text{ref}}(x) + \omega_{\text{Stanley}}(e_y, e_\psi, v)$$

With peak second derivative $\max |s''(\xi)| = \frac{10\sqrt{3}}{3} \approx 5.7735$, the lane-change length scales with speed to stay within $80\%$ of $\omega_{\max,lc}$:
$$L_{lc} = \max\!\left(L_{\min},\; \sqrt{\frac{v\,|\Delta y|\,\frac{10\sqrt{3}}{3}}{0.8\,\omega_{\max,lc}}}\right)$$

### 5.3 Longitudinal Speed PI with Anti-Windup & Adaptive Scheduling
$$v_{\text{cmd}} = \operatorname{clamp}\!\left(v_{\text{ref}} + K_p (v_{\text{ref}} - \hat{v}) + K_i \int (v_{\text{ref}} - \hat{v})\,dt,\; 0,\; v_{\max}\right)$$
In **Adaptive** competition mode, $v_{\text{ref}} = 1.30\text{ m/s}$ on clean straight segments and automatically drops to $v_{\text{lc}} = 0.85\text{ m/s}$ during lane switches or elevated $|e_y|$ to maximize race speed while preserving zero tape touches.
