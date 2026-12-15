#!/usr/bin/env bash
# One-shot dependency installer and workspace builder for AMR-LNS (dr-drive).
# Target platform: Ubuntu 22.04 + ROS 2 Humble.
#
# Usage:
#   chmod +x setup.bash
#   ./setup.bash

set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS2_WS="${REPO_ROOT}/ros2_ws"

echo "============================================================"
echo "  AMR-LNS (dr-drive) — ROS 2 Humble Dependency Setup"
echo "  Repo: ${REPO_ROOT}"
echo "============================================================"

# 1. Verify ROS 2 Humble is installed
if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "ERROR: ROS 2 Humble not found at /opt/ros/humble/setup.bash."
  echo "Install ROS 2 Humble first: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html"
  exit 1
fi

# 2. Install apt dependencies (build tools, Python libs, ROS 2 & Gazebo Classic 11)
echo ""
echo "[1/4] Installing system, Python, ROS 2 Humble, and Gazebo Classic packages..."
sudo apt-get update
sudo apt-get install -y \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-pytest \
  python3-opencv \
  python3-numpy \
  python3-yaml \
  python3-serial \
  ros-humble-cv-bridge \
  ros-humble-tf2-ros \
  ros-humble-tf2-tools \
  ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher-gui \
  ros-humble-xacro \
  ros-humble-rviz2 \
  ros-humble-rqt-image-view \
  ros-humble-gazebo-ros-pkgs

# 3. Run rosdep to cover any additional package.xml dependencies
echo ""
echo "[2/4] Resolving package.xml dependencies with rosdep..."
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
rosdep install --from-paths "${ROS2_WS}/src" --ignore-src -r -y

# 4. Build the ROS 2 workspace
echo ""
echo "[3/4] Building ROS 2 workspace with colcon (--symlink-install)..."
cd "${ROS2_WS}"
colcon build --symlink-install

# 5. Summary & next steps
echo ""
echo "[4/4] Setup complete!"
echo ""
echo "Next steps (in each new terminal):"
echo "  cd \"${ROS2_WS}\""
echo "  source /opt/ros/humble/setup.bash"
echo "  source install/setup.bash"
echo ""
echo "Launch full simulation (Task 2 — two lanes + obstacles):"
echo "  ros2 launch amr_bringup sim_full.launch.py world:=two_lane"
echo ""
echo "Launch full simulation (Task 1 — straight lane):"
echo "  ros2 launch amr_bringup sim_full.launch.py world:=straight_lane"
echo ""
echo "Visualize lane-detection debug view:"
echo "  ros2 run rqt_image_view rqt_image_view /lane_debug_image"
echo ""
echo "Note (hardware): add your user to the 'dialout' group for ESP32 UART access:"
echo "  sudo usermod -aG dialout \$USER  (then log out and back in)"
