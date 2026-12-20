#!/usr/bin/env bash
# Launch or attach to the ROS 2 Humble + Gazebo Classic 11 Docker container for dr-drive.
#
# Usage:
#   ./scripts/run_humble_docker.sh          # Build image (first time) and open Terminal 1
#   ./scripts/run_humble_docker.sh --cpu    # Same, forcing software OpenGL (if Gazebo GPU fails)
#   ./scripts/run_humble_docker.sh shell    # Open Terminal 2 inside the already-running container
#   ./scripts/run_humble_docker.sh build    # Rebuild the Docker image from docker/Dockerfile.humble

set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE_NAME="dr-drive-humble:latest"
CONTAINER_NAME="dr-drive-humble-sim"

MODE="${1:-up}"
CPU_OPENGL=false
if [ "${MODE}" = "--cpu" ]; then
  CPU_OPENGL=true
  MODE="up"
fi

if ! command -v docker >/dev/null 2>&1; then
  echo "ERROR: docker is not installed."
  echo "Install it once with:"
  echo "  sudo apt-get update && sudo apt-get install -y docker.io"
  echo "  sudo usermod -aG docker \$USER"
  echo "Then log out and log back in (or run: newgrp docker)."
  exit 1
fi

if [ "${MODE}" = "shell" ]; then
  if ! docker ps --format '{{.Names}}' | grep -qx "${CONTAINER_NAME}"; then
    echo "ERROR: Container '${CONTAINER_NAME}' is not running."
    echo "Start Terminal 1 first with: ./scripts/run_humble_docker.sh"
    exit 1
  fi
  exec docker exec -it "${CONTAINER_NAME}" bash
fi

if [ "${MODE}" = "build" ] || ! docker image inspect "${IMAGE_NAME}" >/dev/null 2>&1; then
  echo "============================================================"
  echo "  Building ${IMAGE_NAME} (ROS 2 Humble + Gazebo Classic 11)"
  echo "  This runs once (~3-5 minutes depending on internet speed)."
  echo "============================================================"
  docker build -t "${IMAGE_NAME}" -f "${REPO_ROOT}/docker/Dockerfile.humble" "${REPO_ROOT}"
  if [ "${MODE}" = "build" ]; then
    echo "Image ${IMAGE_NAME} built successfully."
    exit 0
  fi
fi

# Allow local Docker containers to open Gazebo / rqt windows on the host display
if command -v xhost >/dev/null 2>&1 && [ -n "${DISPLAY:-}" ]; then
  xhost +local:docker >/dev/null 2>&1 || true
fi

# Stop any stale container with the same name
if docker ps -a --format '{{.Names}}' | grep -qx "${CONTAINER_NAME}"; then
  docker rm -f "${CONTAINER_NAME}" >/dev/null 2>&1 || true
fi

DOCKER_ARGS=(
  -it --rm
  --name "${CONTAINER_NAME}"
  --net=host
  --ipc=host
  -e "DISPLAY=${DISPLAY:-:0}"
  -e "QT_X11_NO_MITSHM=1"
  -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
  -v "/tmp/.X11-unix:/tmp/.X11-unix:rw"
  -v "${REPO_ROOT}:/workspace/dr-drive:rw"
)

if [ -d /dev/dri ] && [ "${CPU_OPENGL}" = false ]; then
  DOCKER_ARGS+=(--device /dev/dri:/dev/dri)
fi
if [ "${CPU_OPENGL}" = true ]; then
  DOCKER_ARGS+=(-e "LIBGL_ALWAYS_SOFTWARE=1")
fi

echo "============================================================"
echo "  Starting ${CONTAINER_NAME} (ROS 2 Humble + Gazebo Classic)"
echo "  Mounted repo: ${REPO_ROOT} -> /workspace/dr-drive"
echo ""
echo "  Inside container:"
echo "    1) First time build:  amr-build"
echo "    2) Run Task 1 random: ros2 launch amr_bringup task1.launch.py randomize:=true demo:=true"
echo "    3) Open Terminal 2:   ./scripts/run_humble_docker.sh shell"
echo "============================================================"

exec docker run "${DOCKER_ARGS[@]}" "${IMAGE_NAME}" bash
