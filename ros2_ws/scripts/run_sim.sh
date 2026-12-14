#!/usr/bin/env bash
#set -euo pipefail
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
if ! python3 -c 'import cv2, numpy, cv_bridge, rclpy' 2>/dev/null; then
  echo 'Missing Python camera dependencies for lane_filter.py.' >&2
  echo "Interpreter: $(command -v python3)" >&2
  echo 'Run bash ros2_ws/scripts/setup_venv.sh, then set IGVC_VENV=ros2_ws/.venv.' >&2
  exit 1
fi
export LIBGL_ALWAYS_SOFTWARE="${IGVC_SOFTWARE_RENDERING:-1}"
echo "Gazebo software rendering: ${LIBGL_ALWAYS_SOFTWARE}"
GENERATED_ROOT="${IGVC_GENERATED_ROOT:-${WS_ROOT}/ros2_ws/generated}"
GENERATED_ROOT="$(realpath -m "${GENERATED_ROOT}")"
PREPARE=(python3 "${WS_ROOT}/ros2_ws/src/igvc_sim_jazzy/scripts/prepare_assets.py"
  --repo-root "${WS_ROOT}" --output "${GENERATED_ROOT}"
  --render-engine "${IGVC_RENDER_ENGINE:-ogre}"
  --camera-width "${IGVC_CAMERA_WIDTH:-640}"
  --camera-height "${IGVC_CAMERA_HEIGHT:-360}")
if [[ "${IGVC_POTHOLES:-0}" == "1" ]]; then PREPARE+=(--potholes); fi
if [[ "${IGVC_MINIMAL:-0}" == "1" ]]; then PREPARE+=(--minimal); fi
"${PREPARE[@]}"
export GZ_SIM_RESOURCE_PATH="${GENERATED_ROOT}/models${GZ_SIM_RESOURCE_PATH:+:${GZ_SIM_RESOURCE_PATH}}"
export GZ_IP="${IGVC_GZ_IP:-${GZ_IP:-127.0.0.1}}"
echo "Gazebo Transport interface: ${GZ_IP}"
if ! SDF_REPORT="$(gz sdf -k "${GENERATED_ROOT}/course.sdf" 2>&1)"; then
  printf '%s\n' "${SDF_REPORT}"
  exit 1
fi
printf '%s\n' "${SDF_REPORT}"
if [[ "${SDF_REPORT}" == *"Error Code"* || "${SDF_REPORT}" == *"Unable to find uri"* ]]; then
  exit 1
fi
cd "${WS_ROOT}/ros2_ws"
colcon build --packages-select sparse_mapper igvc_sim_jazzy --event-handlers console_direct+
source install/setup.bash
gz sim --force-version 8 -r -s -v 4 "${GENERATED_ROOT}/course.sdf" &
GZ_SERVER_PID=$!
cleanup_gz() {
  if [[ -n "${ROS_LAUNCH_PID:-}" ]]; then
    kill -TERM "${ROS_LAUNCH_PID}" 2>/dev/null || true
    wait "${ROS_LAUNCH_PID}" 2>/dev/null || true
  fi
  kill "${GZ_SERVER_PID}" 2>/dev/null || true
  wait "${GZ_SERVER_PID}" 2>/dev/null || true
}
trap cleanup_gz EXIT
trap 'exit 130' INT TERM
WORLD_WAIT_LIMIT="${IGVC_WORLD_TIMEOUT:-600}"
if [[ ! "${WORLD_WAIT_LIMIT}" =~ ^[0-9]+$ ]]; then
  echo 'IGVC_WORLD_TIMEOUT must be an integer number of seconds' >&2
  exit 2
fi
WORLD_DEADLINE=$((SECONDS + WORLD_WAIT_LIMIT))
NEXT_REPORT=$((SECONDS + 10))
WORLD_READY=0
while (( SECONDS < WORLD_DEADLINE )); do
  if ! kill -0 "${GZ_SERVER_PID}" 2>/dev/null; then
    echo 'Gazebo server exited before advertising /world/default/create' >&2
    exit 1
  fi
  GZ_SERVICES="$(timeout 5s gz service -l 2>/dev/null || true)"
  if [[ $'\n'"${GZ_SERVICES}"$'\n' == *$'\n/world/default/create\n'* ]]; then
    WORLD_READY=1
    break
  fi
  if (( SECONDS >= NEXT_REPORT )); then
    echo 'Waiting for Gazebo world service /world/default/create ...'
    NEXT_REPORT=$((SECONDS + 10))
  fi
  sleep 2
done
if [[ "${WORLD_READY}" != "1" ]]; then
  echo 'Gazebo stayed running but never advertised /world/default/create.' >&2
  echo 'Check the preceding Gazebo output and Gazebo Transport discovery.' >&2
  exit 1
fi
echo 'Gazebo world is ready; launching ROS bridge, robot, and mapper.'
MAPPING_MODE="${IGVC_MAPPING_MODE:-proposed}"
if [[ "${MAPPING_MODE}" != "none" && "${MAPPING_MODE}" != "proposed" && "${MAPPING_MODE}" != "observations" ]]; then
  echo 'IGVC_MAPPING_MODE must be none, proposed, or observations' >&2
  exit 2
fi
ros2 launch igvc_sim_jazzy sim.launch.py generated_root:="${GENERATED_ROOT}" mapping_mode:="${MAPPING_MODE}" \
  enable_mask_filter:="${IGVC_ENABLE_MASK_FILTER:-true}" \
  average_per_cell:="${IGVC_AVERAGE_PER_CELL:-false}" \
  enable_relocation:="${IGVC_ENABLE_RELOCATION:-true}" &
ROS_LAUNCH_PID=$!
while kill -0 "${ROS_LAUNCH_PID}" 2>/dev/null; do
  if ! kill -0 "${GZ_SERVER_PID}" 2>/dev/null; then
    echo 'Gazebo server exited after launch; ROS topics will have no simulation data.' >&2
    exit 1
  fi
  sleep 2
done
wait "${ROS_LAUNCH_PID}"
