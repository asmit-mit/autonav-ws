#!/usr/bin/env bash
set -euo pipefail
WS_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
: "${ROS_DISTRO:=jazzy}"
source "/opt/ros/${ROS_DISTRO}/setup.bash"
VENV_ROOT="${WS_ROOT}/ros2_ws/.venv"
if ! /usr/bin/python3 -m venv --system-site-packages "${VENV_ROOT}"; then
  echo 'Could not create the venv. Install python3-venv for the system Python.' >&2
  exit 1
fi
"${VENV_ROOT}/bin/python3" -m pip install --no-deps 'opencv-python-headless==4.10.0.84'
"${VENV_ROOT}/bin/python3" -c 'import cv2, numpy, cv_bridge, rclpy'
echo "Ready. Run: IGVC_VENV=${VENV_ROOT} bash ros2_ws/scripts/run_sim.sh"
