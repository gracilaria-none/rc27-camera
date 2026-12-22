#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
if [[ -n ${ROS_DISTRO:-} && $ROS_DISTRO != humble ]]; then
  echo "当前环境加载了 ROS 2 $ROS_DISTRO。请在干净的 Humble 终端或 Docker 中构建。" >&2
  exit 2
fi
source /opt/ros/humble/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-2}
colcon build --base-paths src --parallel-workers "${COLCON_WORKERS:-2}" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3
