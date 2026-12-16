#!/usr/bin/env bash
# Launch the AMR-LNS Native Desktop Benchmark App (PyQt5 + ROS 2).
#
# Usage:
#   ./gui/run_dashboard.sh

set -eo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "ERROR: ROS 2 Humble not found at /opt/ros/humble/setup.bash" >&2
  exit 1
fi

if [ ! -f "${REPO_ROOT}/ros2_ws/install/setup.bash" ]; then
  echo "ERROR: Workspace not built. Run: cd ros2_ws && colcon build --symlink-install" >&2
  exit 1
fi

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "${REPO_ROOT}/ros2_ws/install/setup.bash"

exec python3 "${REPO_ROOT}/gui/benchmark_app.py" "$@"
