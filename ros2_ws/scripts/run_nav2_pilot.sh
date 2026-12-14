#!/usr/bin/env bash
# Run only after the simulator is live in another terminal with
# IGVC_MAPPING_MODE=proposed (proposed_sum) or observations (Nav2 methods).
set -eo pipefail
if [[ $# -ne 1 || ! "$1" =~ ^(proposed_sum|nav2_obstacle|nav2_voxel)$ ]]; then
  echo 'Usage: bash ros2_ws/scripts/run_nav2_pilot.sh {proposed_sum|nav2_obstacle|nav2_voxel}' >&2; exit 2
fi
METHOD="$1"
WS_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
bash "${WS_ROOT}/ros2_ws/scripts/prepare_evaluation.sh"
source "/opt/ros/jazzy/setup.bash"
source "${WS_ROOT}/ros2_ws/install/setup.bash"
if ros2 node list 2>/dev/null | grep -Eq '^/(bt_navigator|collision_monitor|controller_server|planner_server)$'; then
  echo 'Nav2 nodes are already running. Stop the previous Nav2 instance before starting this pilot.' >&2
  exit 1
fi
OUT="${WS_ROOT}/ros2_ws/evaluation/results/pilot/${METHOD}_$(date +%Y%m%dT%H%M%S)"
mkdir -p "${OUT}"
echo "Pilot output directory: ${OUT}"
ros2 launch nav2_local_baselines baseline.launch.py method:="${METHOD}" >"${OUT}/nav2.log" 2>&1 &
NAV_PID=$!
cleanup() { kill -TERM "${NAV_PID}" 2>/dev/null || true; wait "${NAV_PID}" 2>/dev/null || true; }
trap cleanup EXIT INT TERM
START_TIMEOUT="${NAV2_START_TIMEOUT:-120}"
deadline=$((SECONDS + START_TIMEOUT))
echo "Waiting up to ${START_TIMEOUT}s for Nav2 action server; details: ${OUT}/nav2.log"
until ros2 action list 2>/dev/null | grep -qx '/navigate_to_pose' &&
      ros2 lifecycle get /bt_navigator 2>/dev/null | grep -q 'active'; do
  if ! kill -0 "${NAV_PID}" 2>/dev/null; then
    echo "Nav2 exited; inspect ${OUT}/nav2.log" >&2; exit 1
  fi
  if (( SECONDS >= deadline )); then
    echo "Timed out waiting for Nav2; inspect ${OUT}/nav2.log" >&2; exit 1
  fi
  sleep 1
done
echo 'Nav2 action server is ready; recording the pilot bag and sending five fixed goals.'
ros2 bag record -o "${OUT}/bag" /odom /nav/global_map /evaluation/masked_obstacle_cloud /local_costmap/costmap /global_costmap/costmap >/dev/null 2>&1 &
BAG_PID=$!
trap 'kill -TERM "${BAG_PID}" 2>/dev/null || true; cleanup' EXIT INT TERM
ros2 run nav2_local_baselines goal_runner --goals "${WS_ROOT}/ros2_ws/evaluation/goals_igvc.yaml" --method "${METHOD}" --output "${OUT}/episode_metrics.csv" --timeout "${NAV2_GOAL_TIMEOUT:-180}"
kill -INT "${BAG_PID}" 2>/dev/null || true; wait "${BAG_PID}" 2>/dev/null || true
echo "Pilot artifacts: ${OUT}"
echo 'This is a route/launch pilot. Do not report it as a primary result: it does not reset between goals or instrument collisions.'
