# amr_simulation

**Owner:** Robot modeling and simulation. Gazebo Classic 11 worlds and simulation launch.

## Contents
- `worlds/straight_lane.world` — Task 1: single lane, `0.40 m × 10.0 m`, `0.02 m` black tape on light-gray floor (`y = ±0.20 m`)
- `worlds/two_lane.world` — Task 2: two lanes (`0.40 m` each, right/start lane centered at `y = 0.0`, left lane at `y = +0.40 m`) + `0.25 m` cube obstacles at `x = 4.0 m` (right) and `x = 8.0 m` (left)
- `launch/sim.launch.py` — launches Gazebo Classic with the selected world and optionally spawns `amr_description/urdf/dr-drive.urdf`

Geometry matches `config/lane_geometry.yaml` (SSOT).

## Prerequisite
Install Gazebo Classic for ROS 2 Humble:
```bash
sudo apt install ros-humble-gazebo-ros-pkgs
```

## Run
```bash
cd ros2_ws && colcon build --symlink-install --packages-select amr_simulation && source install/setup.bash

# Task 1 (single straight lane)
ros2 launch amr_simulation sim.launch.py world:=straight_lane

# Task 2 (two lanes + obstacles at 4 m right, 8 m left)
ros2 launch amr_simulation sim.launch.py world:=two_lane

# Inspect world without spawning the robot
ros2 launch amr_simulation sim.launch.py world:=two_lane spawn_robot:=false
```
