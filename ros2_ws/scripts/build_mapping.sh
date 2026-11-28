#!/usr/bin/env bash
set -euo pipefail
WS_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
: "${ROS_DISTRO:=jazzy}"
source "/opt/ros/${ROS_DISTRO}/setup.bash"
if [[ -n "${IGVC_VENV:-}" ]]; then
  if [[ ! -x "${IGVC_VENV}/bin/python3" ]]; then
    echo "IGVC_VENV has no Python interpreter: ${IGVC_VENV}" >&2
    exit 1
  fi
  export PATH="$(cd "${IGVC_VENV}" && pwd)/bin:${PATH}"
fi
cd "${WS_ROOT}/ros2_ws"
colcon build --packages-select sparse_mapper --event-handlers console_direct+
source install/setup.bash
ros2 launch sparse_mapper mapping.launch.py
