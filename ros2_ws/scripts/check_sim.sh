#!/usr/bin/env bash
set -euo pipefail
WS_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
: "${ROS_DISTRO:=jazzy}"
source "/opt/ros/${ROS_DISTRO}/setup.bash"
source "${WS_ROOT}/ros2_ws/install/setup.bash"
python3 "${WS_ROOT}/ros2_ws/tests/sim_smoke.py"
