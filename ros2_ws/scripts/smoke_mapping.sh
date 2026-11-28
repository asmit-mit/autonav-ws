#!/usr/bin/env bash
set -euo pipefail
WS_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
: "${ROS_DISTRO:=jazzy}"
source "/opt/ros/${ROS_DISTRO}/setup.bash"
cd "${WS_ROOT}/ros2_ws"
colcon build --packages-select sparse_mapper --event-handlers console_direct+
source install/setup.bash
ros2 run sparse_mapper mapper_node --ros-args \
  -p width:=10 -p height:=10 -p resolution:=1.0 -p max_z:=0.1 \
  -r cloud:=/nav/point_cloud -r odom:=/odom \
  -r mask:=/lane_filter/mask -r map:=/nav/global_map &
NODE_PID=$!
trap 'kill "${NODE_PID}" 2>/dev/null || true; wait "${NODE_PID}" 2>/dev/null || true' EXIT
python3 "${WS_ROOT}/ros2_ws/tests/smoke_mapping.py"
