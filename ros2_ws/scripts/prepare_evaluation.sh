#!/usr/bin/env bash
set -eo pipefail
WS_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
: "${ROS_DISTRO:=jazzy}"
source "/opt/ros/${ROS_DISTRO}/setup.bash"
for package in nav2_bringup nav2_costmap_2d nav2_msgs nav2_regulated_pure_pursuit_controller nav2_navfn_planner; do
  ros2 pkg prefix "${package}" >/dev/null || { echo "Missing ROS 2 package: ${package}" >&2; exit 1; }
done
python3 - <<'PY' "${WS_ROOT}"
from pathlib import Path
import sys, yaml
root = Path(sys.argv[1])
for name in ('scenario_igvc.yaml', 'goals_igvc.yaml'):
    if not yaml.safe_load((root / 'ros2_ws/evaluation' / name).read_text()):
        raise SystemExit(f'Invalid {name}')
for path in (root / 'ros2_ws/src/nav2_local_baselines/config').glob('*.yaml'):
    params = yaml.safe_load(path.read_text())
    for scope in ('local_costmap', 'global_costmap'):
        costmap = params[scope][scope]['ros__parameters']
        for key in ('width', 'height'):
            if type(costmap[key]) is not int:
                raise SystemExit(f'{path.name}: {scope}.{key} must be a YAML integer for Jazzy Nav2')
        if type(costmap['resolution']) is not float:
            raise SystemExit(f'{path.name}: {scope}.resolution must be a YAML float')
    monitor = params['collision_monitor']['ros__parameters']
    if monitor.get('observation_sources') != ['masked_cloud']:
        raise SystemExit(f'{path.name}: collision monitor observation source is missing')
print('Evaluation YAML parses.')
PY
cd "${WS_ROOT}/ros2_ws"
colcon build --symlink-install --packages-select sparse_mapper igvc_sim_jazzy nav2_local_baselines --event-handlers console_direct+
python3 - <<'PY' "${WS_ROOT}"
from pathlib import Path
import sys, yaml
config_dir = Path(sys.argv[1]) / 'ros2_ws/install/nav2_local_baselines/share/nav2_local_baselines/config'
for path in config_dir.glob('*.yaml'):
    params = yaml.safe_load(path.read_text())
    for scope in ('local_costmap', 'global_costmap'):
        costmap = params[scope][scope]['ros__parameters']
        for key in ('width', 'height'):
            if type(costmap[key]) is not int:
                raise SystemExit(f'Installed {path.name}: {scope}.{key} is not an integer; rebuild did not install the current configuration')
        if type(costmap['resolution']) is not float:
            raise SystemExit(f'Installed {path.name}: {scope}.resolution is not a float; rebuild did not install the current configuration')
    monitor = params['collision_monitor']['ros__parameters']
    if monitor.get('observation_sources') != ['masked_cloud']:
        raise SystemExit(f'Installed {path.name}: collision monitor observation source is missing')
print('Installed Nav2 costmap parameters have the expected Jazzy types.')
PY
source install/setup.bash
echo 'Evaluation dependencies and packages are ready.'
