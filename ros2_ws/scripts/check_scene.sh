#!/usr/bin/env bash
set -euo pipefail
WS_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
: "${ROS_DISTRO:=jazzy}"
source "/opt/ros/${ROS_DISTRO}/setup.bash"
source "${WS_ROOT}/ros2_ws/install/setup.bash"
if [[ -n "${IGVC_VENV:-}" ]]; then
  if [[ ! -x "${IGVC_VENV}/bin/python3" ]]; then
    echo "IGVC_VENV has no Python interpreter: ${IGVC_VENV}" >&2
    exit 1
  fi
  export PATH="$(cd "${IGVC_VENV}" && pwd)/bin:${PATH}"
fi
cd "${WS_ROOT}"
python3 "${WS_ROOT}/ros2_ws/tests/scene_inspect.py"
