#!/usr/bin/env bash
set -euo pipefail

ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)

if [[ ! -f /opt/ros/noetic/setup.bash ]]; then
  echo "ROS Noetic not found: /opt/ros/noetic/setup.bash" >&2
  exit 1
fi

unset PYTHONPATH PYTHONHOME LD_LIBRARY_PATH
export PYTHONNOUSERSITE=1
export PATH=/opt/ros/noetic/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash

cd "$ROOT/catkin_ws"
catkin_make --pkg geom_inertia_estimator --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 \
  -DEMPY_EXECUTABLE=/usr/bin/empy3 \
  -DEMPY_SCRIPT=/usr/bin/empy3
