#!/usr/bin/env bash
set -euo pipefail
WS_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PACKAGE="${WS_ROOT}/ros2_ws/src/sparse_mapper"
python3 -c 'import pathlib,sys; [compile(pathlib.Path(p).read_bytes(), p, "exec") for p in sys.argv[1:]]' \
  "${PACKAGE}/scripts/lane_filter.py" "${PACKAGE}/launch/mapping.launch.py" \
  "${WS_ROOT}/ros2_ws/tests/smoke_mapping.py" \
  "${WS_ROOT}/ros2_ws/tests/sim_smoke.py" \
  "${WS_ROOT}/ros2_ws/tests/scene_inspect.py" \
  "${WS_ROOT}/ros2_ws/src/igvc_sim_jazzy/launch/sim.launch.py" \
  "${WS_ROOT}/ros2_ws/src/igvc_sim_jazzy/scripts/prepare_assets.py"
python3 -c 'import xml.etree.ElementTree as ET; import sys; ET.parse(sys.argv[1])' "${PACKAGE}/package.xml"
python3 -c 'import xml.etree.ElementTree as ET; import sys; ET.parse(sys.argv[1])' \
  "${WS_ROOT}/ros2_ws/src/igvc_sim_jazzy/package.xml"
if python3 -c 'import yaml' 2>/dev/null; then
  python3 -c 'import yaml,sys; yaml.safe_load(open(sys.argv[1]))' "${PACKAGE}/config/sim.yaml"
  python3 -c 'import yaml,sys; yaml.safe_load(open(sys.argv[1]))' \
    "${WS_ROOT}/ros2_ws/src/igvc_sim_jazzy/config/bridge.yaml"
fi
if [[ -f "${WS_ROOT}/src/IGVC_sim/worlds/igvc_course_map.world" && \
      -f "${WS_ROOT}/src/robot_description/urdf/assembly.urdf" ]]; then
  python3 -B "${WS_ROOT}/ros2_ws/tests/asset_test.py"
else
  echo 'Skipping derived-asset check: simulation submodules are absent'
fi
TEST_BINARY="$(mktemp)"
trap 'rm -f "${TEST_BINARY}"' EXIT
g++ -std=c++17 -Wall -Wextra -Werror -I "${PACKAGE}/include" \
  "${WS_ROOT}/ros2_ws/tests/grid_test.cpp" -o "${TEST_BINARY}"
"${TEST_BINARY}"
