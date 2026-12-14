#!/usr/bin/env bash
# One fresh Gazebo/Nav2 route preflight. Results are not independent episodes.
set -eo pipefail
if [[ $# -ne 2 || ! "$1" =~ ^(proposed_sum|nav2_obstacle|nav2_voxel)$ || ! "$2" =~ ^[0-9]+$ ]]; then
  echo 'Usage: run_isolated_route_pilot.sh {proposed_sum|nav2_obstacle|nav2_voxel} ROS_DOMAIN_ID' >&2
  exit 2
fi
METHOD="$1"
export ROS_DOMAIN_ID="$2"
if (( ROS_DOMAIN_ID > 232 )); then
  echo 'ROS_DOMAIN_ID must be <= 232 for Fast DDS port allocation.' >&2
  exit 2
fi
WS_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$WS_ROOT"
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
set -u
if ros2 node list 2>/dev/null | rg -q '.'; then
  echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID already has nodes; choose an unused domain." >&2
  exit 1
fi
RUN_ID="${METHOD}_$(date +%Y%m%dT%H%M%S)_d${ROS_DOMAIN_ID}"
OUT="$WS_ROOT/ros2_ws/evaluation/results/$RUN_ID"
mkdir -p "$OUT"
export GZ_PARTITION="autonav_${RUN_ID}"
export IGVC_GENERATED_ROOT="$OUT/generated"
export IGVC_MAPPING_MODE=observations
[[ "$METHOD" == proposed_sum ]] && export IGVC_MAPPING_MODE=proposed
export IGVC_VENV="${IGVC_VENV:-ros2_ws/.venv}"
export IGVC_CAMERA_WIDTH="${IGVC_CAMERA_WIDTH:-320}"
export IGVC_CAMERA_HEIGHT="${IGVC_CAMERA_HEIGHT:-180}"
echo "Isolated pilot output: $OUT"
bash ros2_ws/scripts/run_sim.sh > "$OUT/sim.log" 2>&1 &
SIM_PID=$!
NAV_PID=''
cleanup() {
  if [[ -n "$NAV_PID" ]]; then
    kill -TERM "$NAV_PID" 2>/dev/null || true
    wait "$NAV_PID" 2>/dev/null || true
  fi
  kill -TERM "$SIM_PID" 2>/dev/null || true
  wait "$SIM_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM
deadline=$((SECONDS + 180))
until ros2 topic list 2>/dev/null | rg -qx '/evaluation/masked_obstacle_cloud'; do
  kill -0 "$SIM_PID" 2>/dev/null || { echo "Simulator exited; see $OUT/sim.log" >&2; exit 1; }
  (( SECONDS < deadline )) || { echo "Sensor topic timeout; see $OUT/sim.log" >&2; exit 1; }
  sleep 2
done
# The ROS bridge advertises this topic even if Gazebo never activates the
# robot contact sensor. Verify the Gazebo publisher itself before recording
# zero-contact goals. The sensor was independently positive-controlled by
# dropping a box onto the robot in domain 230.
deadline=$((SECONDS + 120))
until gz topic -i -t /evaluation/robot_contacts 2>/dev/null |
  awk '/^Publishers \[/{publisher_section=1; next} /^Subscribers /{publisher_section=0} publisher_section && /gz\.msgs\.Contacts/{found=1} END{exit !found}'; do
  kill -0 "$SIM_PID" 2>/dev/null || { echo "Simulator exited; see $OUT/sim.log" >&2; exit 1; }
  if (( SECONDS >= deadline )); then
    echo 'Gazebo contact sensor has no publisher:' >&2
    gz topic -i -t /evaluation/robot_contacts >&2 || true
    exit 1
  fi
  sleep 2
done
ros2 launch nav2_local_baselines baseline.launch.py method:="$METHOD" > "$OUT/nav2.log" 2>&1 &
NAV_PID=$!
deadline=$((SECONDS + 120))
until ros2 lifecycle get /bt_navigator 2>/dev/null | rg -q 'active'; do
  kill -0 "$NAV_PID" 2>/dev/null || { echo "Nav2 exited; see $OUT/nav2.log" >&2; exit 1; }
  (( SECONDS < deadline )) || { echo "Nav2 activation timeout; see $OUT/nav2.log" >&2; exit 1; }
  sleep 2
done
ros2 run nav2_local_baselines mission_runner \
  --goals ros2_ws/evaluation/goals_igvc.yaml --method "$METHOD" \
  --output "$OUT/mission.csv" --summary "$OUT/summary.json" \
  --budget-sim-s 300 --goal-timeout-s 100 --contact-source-verified
python3 - "$OUT" "$METHOD" <<'PY'
import hashlib, json, os, pathlib, subprocess, sys
out, method = pathlib.Path(sys.argv[1]), sys.argv[2]
root = pathlib.Path.cwd()
paths = {
    'world': out / 'generated/course.sdf',
    'robot': out / 'generated/robot.urdf',
    'route': root / 'ros2_ws/evaluation/goals_igvc.yaml',
    'scenario': root / 'ros2_ws/evaluation/scenario_igvc.yaml',
    'config': root / 'ros2_ws/src/nav2_local_baselines/config' /
        {'proposed_sum': 'proposed.yaml', 'nav2_obstacle': 'obstacle_odom.yaml',
         'nav2_voxel': 'voxel.yaml'}[method],
}
manifest = {'method': method, 'ros_domain_id': os.environ['ROS_DOMAIN_ID'],
            'gz_partition': os.environ['GZ_PARTITION'],
            'camera_width': int(os.environ['IGVC_CAMERA_WIDTH']),
            'camera_height': int(os.environ['IGVC_CAMERA_HEIGHT']),
            'git_commit': subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip(),
            'sha256': {name: hashlib.sha256(path.read_bytes()).hexdigest()
                       for name, path in paths.items()}}
(out / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
PY
echo "Preflight complete: $OUT"
