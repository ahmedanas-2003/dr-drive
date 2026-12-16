# gui/ — AMR-LNS Native Desktop Benchmark App

**Owner:** ROS2 software architecture / Hardware integration.

Minimal native PyQt5 desktop app for TA benchmarking. Uses only `PyQt5`, `rclpy`, and `pyyaml` (all pre-installed).

## Features

1. **Start Task 1 / Start Task 2** buttons (+ **Stop Simulation**) launching `task1.launch.py` or `task2.launch.py`
2. **Time to End of Line** (`00.00 s` — seconds and milliseconds to 2 decimal places, locks at 10.0 m / `FINISHED`)
3. **Max Lateral Offset Record** (`cm`)
4. **Max Angle Deviation Record** (`°`)
5. **Line-Touch Flag** (`NO LINE TOUCH` green / `LINE TOUCHED` latched red + touch count, using SSOT `config/lane_geometry.yaml` & `config/robot_params.yaml`)

## How to Run

```bash
./gui/run_dashboard.sh
```

## Subscribed ROS 2 Topics

- `/state_estimate` (`nav_msgs/Odometry`)
- `/perception/lane` (`amr_interfaces/LaneDetection`)
- `/mission/state` (`amr_interfaces/MissionState`)

## Tests

```bash
python3 -m pytest gui/test_benchmark_metrics.py -v
```
