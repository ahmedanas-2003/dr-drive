# amr_control: control implementation

**Author:** Basant (ROS2 software architecture and Control system design) · **Branch:** `feat/control-stanley`

This document describes the control stack I designed and implemented for AMR-LNS:
what it does, how to run and test it, what it needs from the other subsystems,
and what has to be updated once they are integrated. The package overview is in `README.md`.

## Implementation status (branch `feat/control-stanley`, 15 Dec 2026)

Everything below runs and is tested **without** Gazebo or hardware: 46 unit tests, an offline
simulation of Task 1 and Task 2, and a ROS "fake world" that drives the real nodes.
Integration with the real perception, localization, Gazebo model and robot is still pending
(see [What I need from other members](#what-i-need-from-other-members)).

| Part | Status |
|---|---|
| Lateral control: Stanley (camera errors → turn rate) | Done, tested |
| Speed control: PI with anti-windup | Done, tested (needs real speed on `/state_estimate`) |
| Mission FSM: Task 1 + Task 2, sensor-triggered lane changes | Done, tested |
| Lane change: quintic path + curvature feed-forward, odometry-based | Done, tested in sim |
| Speed-scaled lane change length and trigger distance | Done, `v_target` = 0.55 m/s |
| Pure Pursuit | Not implemented. Only Stanley exists; `lateral.type` in the config is ignored |
| Tuning in Gazebo / on the real robot | Pending other members |

## How it works

```
                 mission_fsm_node  (decides WHAT: follow, change lane, stop, finish)
                        │ /mission/state
                        ▼
/perception/lane ──► Stanley (following)  ──► ω ─┐
/state_estimate  ──► path follower (lane change) ─┤
/state_estimate  ──► speed PI ─────────────► v ──┴──► limits ──► /cmd_vel
```

- **Following** (states 1, 2): Stanley `ω = k_h·(e_ψ + atan(k_ct·e_y / (k_s + v)))` on the camera's
  `lateral_offset` (e_y) and `heading_error` (e_ψ).
- **Lane change** (states 3, 4): a planned 0.40 m sideways path (quintic, zero slope and curvature
  at both ends), followed with the same Stanley law on odometry errors plus a feed-forward
  `v · curvature`. The camera is not used during the change (its lane jumps at the middle tape).
- **Speed**: PI on the measured speed from `/state_estimate`; passes `v_target` through while no
  speed is available.
- **Safety**: stop if the lane message is older than 0.5 s or its confidence < 0.5; stop a lane
  change if the pose is older than 0.5 s; `v ≥ 0` (never reverse); `|ω|` clamped.

### Mission FSM (HANDBOOK §10.2)

| From | To | When |
|---|---|---|
| IDLE | LANE_FOLLOW_RIGHT | a confident lane is seen |
| LANE_FOLLOW_RIGHT | LANE_CHANGE_LEFT | ultrasonic: obstacle within the trigger distance, **3 readings in a row** |
| LANE_CHANGE_LEFT | LANE_FOLLOW_LEFT | change length travelled **and** camera shows the robot centred (±5 cm); or 0.5 m more travel with a lane in view |
| LANE_FOLLOW_LEFT | LANE_CHANGE_RIGHT | same obstacle rule |
| LANE_CHANGE_RIGHT | LANE_FOLLOW_RIGHT | same settle rule |
| any following state | FINISHED | driven `track_length + 0.3` m (10.3 m) |
| any driving state | OBSTACLE_STOP | obstacle closer than 0.30 m (3 readings); resumes when clear |
| following | FAULT | no lane for 2 s; resumes when the lane returns |

Lane changes are triggered **only** by the obstacle sensor, never by the known 4 m / 8 m positions.
The test `test_lane_changes_follow_the_sensor_not_fixed_positions` moves the boxes to prove it.

## Files

| File | What it is |
|---|---|
| `amr_control/control_law.py` | Stanley, limits, lane-change path and command, speed PI (pure functions) |
| `amr_control/controller.py` | `MotionController`: the 50 ms decision (pure, used by node, tests, sim) |
| `amr_control/mission_logic.py` | `MissionLogic`: the FSM (pure) |
| `amr_control/mission_states.py` | State numbers (§10.2) and groups |
| `amr_control/config_loader.py` | Reads `config/*.yaml`; computes the speed-scaled lane-change length and trigger |
| `amr_control/motion_controller_node.py` | ROS node → `/cmd_vel` |
| `amr_control/mission_fsm_node.py` | ROS node → `/mission/state` |
| `amr_control/fake_world.py`, `fake_world_node.py` | **Test tool**: fake robot + track (replaces Gazebo, perception and localization) |
| `amr_control/task_sim.py`, `lane_sim.py` | Offline simulations (no ROS) |
| `test/test_*.py` | 46 unit and scenario tests |

## How to run

```bash
cd ~/dr-drive/ros2_ws && colcon build --symlink-install && source install/setup.bash

# unit + scenario tests (46)
cd src/amr_control
python3 -m pytest test/test_control_law.py test/test_lane_follow.py test/test_mission.py \
    test/test_lane_change_and_speed.py test/test_speed_scaling.py -q

# offline Task 2 (config dir, task 1|2, camera delay s); plot -> /tmp/task2_sim.png
python3 -m amr_control.task_sim ~/dr-drive/config 2 0.25

# whole control stack in ROS against the fake world (no Gazebo)
ros2 launch amr_bringup fake_world.launch.py task:=2

# control nodes only (for use with real perception/localization or Gazebo)
ros2 launch amr_bringup control.launch.py
```

`fake_world.launch.py` must **not** run together with Gazebo or the real perception/localization
nodes: it publishes the same topics.

## Configuration (`config/control_gains.yaml`, owned by Control)

| Key | Value | Meaning |
|---|---|---|
| `lateral.k_heading / k_cross_track / k_soft` | 1.0 / 1.0 / 0.5 | Stanley gains (sim suggests k_ct ≈ 2 is faster; confirm in Gazebo) |
| `speed_pid.kp / ki` | 0.3 / 0.8 | Speed PI (1.0 / 0.1 zig-zagged in simulation) |
| `speed_pid.v_target` | 0.55 m/s | Chosen in C7: ~73% of the 0.75 m/s the logic handles |
| `lane_change.trigger_distance` | 1.2 m | **Minimum**; computed value at 0.55 m/s = 1.73 m |
| `lane_change.length` | 1.0 m | **Minimum**; computed value at 0.55 m/s = 1.26 m |
| `lane_change.max_yaw_rate` | 1.0 rad/s | Lane-change turn limit (path peak kept ≤ 80% of it) |
| `lane_change.clearance` | 0.3 m | Distance to the box when the change is complete |
| `lane_change.settle_tolerance / settle_extra` | 0.05 / 0.5 m | When a change counts as finished |
| `obstacle.confirm_count / reading_period` | 3 / 0.1 s | Debounce; must match the real ultrasonic rate |
| `obstacle.confidence_min / stop_distance` | 0.5 / 0.30 m | Obstacle filtering and emergency stop |
| `mission.finish_margin` | 0.3 m | Drive past 10 m before FINISHED |
| `safety.lane_timeout / pose_timeout / lane_lost_fault` | 0.5 / 0.5 / 2.0 s | Stop / fault rules |
| `mission.start_delay` | 2.0 s | Stay in IDLE at start-up while localization calibrates the gyro (robot must be still) |
| `lane_input.confidence_min` | 0.5 | Ignore lane measurements below this confidence |
| `lane_input.lateral_offset_sign / heading_error_sign` | -1 / -1 | Converts `amr_perception`'s sign convention to the control convention (see below) |

Change a number here and restart the nodes; no rebuild is needed (`--symlink-install`).

## Interface conventions (must match the other packages)

| Topic | Type | Convention control relies on |
|---|---|---|
| `/perception/lane` | `amr_interfaces/LaneDetection` (no `curvature` field since 15 Dec) | Control works internally with `lateral_offset` + when the robot is RIGHT of the lane centre and `heading_error` + when the lane points LEFT of the nose. `amr_perception` publishes **both with the opposite sign** (+ = lane centre right of the robot, + = lane points right); `lane_input.*_sign = -1` converts them. If perception changes its convention, set both signs to +1 |
| `/perception/obstacles` | `amr_interfaces/ObstacleArray` | `range` (m) to the object ahead, `confidence` 0–1; one message per ultrasonic reading. **`obstacle_detection_node` is still a skeleton (empty list): Task 2 cannot trigger until it is implemented** |
| `/state_estimate` | `nav_msgs/Odometry` (confirmed: `amr_localization` EKF) | `pose.pose.position.x` forward from the start, `.y` **+ to the left**, yaw from the quaternion, `twist.twist.linear.x` = forward speed; frame `odom → base_link` |
| `/mission/state` | `amr_interfaces/MissionState` | states as in §10.2 |
| `/cmd_vel` | `geometry_msgs/Twist` | `linear.x` ∈ [0, v_max], `angular.z` + = left |

## What I need from other members

| From | What | Needed for |
|---|---|---|
| Perception | **Implement `obstacle_detection_node`** (range → obstacle, ignore ±inf readings); confirm the lane sign convention; auto-exposure **off** on the C270 | Task 2 trigger, lane following |
| Perception / Hardware | HC-SR04 detection range measured **on the real bag and box**; reading rate | Trigger distance, `v_target` |
| State estimation | Done (`amr_localization`, EKF). Accuracy depends on correct `wheel_radius` / `wheelbase` in `robot_params.yaml` | Lane change, speed PI, finish |
| Modelling & simulation | ROS 2 `amr_description` with camera, IMU, ultrasonic, separate castor, simple collision shapes, diff-drive plugin on `/cmd_vel`; Task 1 and Task 2 worlds | Gazebo tuning |
| Hardware | `motor_driver` (`/cmd_vel` → motors, still TBD); ESP32 frame rate (it sets the `/range` rate); motor top speed under load, lowest smooth speed, encoder counts per wheel rev, how `/cmd_vel` reaches the motors, camera/ultrasonic mounting, measured wheel radius, wheel separation, mass | `v_max`, speed PI, real tuning |
| Leader | Confirm `/state_estimate` = `nav_msgs/Odometry`; simulator (Classic or Fortress); middle tape in Task 2?; 40 cm measured between tape inner edges or centres? | Interfaces and margins |

## What to update after integration

**Before the first Gazebo or hardware run (blocking):**
- [x] Real localization node in `core.launch.py` (with `localization.yaml`); perception node loads `lane_detection.yaml`.
- [ ] **`config/robot_params.yaml` still holds placeholders** (`wheel_radius` 0.033 m, `wheelbase` 0.20 m) while the
      URDF says 0.0443 m and 0.217 m. Localization uses these values: with the placeholder radius the odometry
      under-reads distance by about 25%, so FINISHED would come about 3.5 m late and the lane-change path would be wrong.
- [ ] Set `obstacle.confirm_count` and `obstacle.reading_period` to the real `/range` rate (the ESP32 frame rate;
      at 100 Hz, 3 readings is only 30 ms of evidence: use about 30 readings and 0.01 s).
- [ ] Check the sign conversion with a static test on the real camera: place the robot LEFT of the lane centre →
      `amr_perception` publishes `lateral_offset` > 0 and the controller must command `angular.z` < 0 (turn right).
- [ ] Set `obstacle.reading_period` to the real ultrasonic rate.

**Tuning in Gazebo:**
- [ ] `lateral.k_cross_track` (sim suggests ~2.0), then `k_heading`.
- [ ] `lane_change.length`, `max_yaw_rate`, `clearance`; check overshoot after each change ≤ 2 cm.
- [ ] Confirm `v_target` against the trigger distance and the ultrasonic range.

**On the real robot:**
- [ ] `config/robot_params.yaml` (owned by modelling/hardware): real `v_max`, `omega_max`, wheel radius,
      wheel separation, mass. The URDF gives wheel radius 0.0443 m, separation 0.217 m, width 0.247 m.
- [ ] `speed_pid.kp/ki` on the real motors; `v_target` below the measured top speed with headroom.
- [ ] `safety.lane_timeout` if the Pi 4 camera pipeline is slower than 2 Hz at times.
- [ ] `obstacle.stop_distance` if the real ultrasonic beam sees the neighbouring box during a change.
- [ ] Final run test: both tasks, several times in a row, before freezing gains.

## Known limitations

- The robot starts 2 s after launch, as soon as it sees a confident lane (no start button); keep it still during those 2 s. Relaunch the nodes between runs.
- The finish is measured with odometry x; place the robot straight at the start line.
- The fake world is ideal (perfect odometry, no slip, simple camera model); its results set starting
  values, not final gains.
