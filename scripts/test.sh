#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
if [[ -n ${ROS_DISTRO:-} && $ROS_DISTRO != humble ]]; then
  echo "测试需要干净的 ROS 2 Humble 环境。" >&2
  exit 2
fi
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-104}
export QT_QPA_PLATFORM=offscreen
if [[ ! $ROS_DOMAIN_ID =~ ^[1-9][0-9]*$ ]]; then
  echo "请为模拟测试指定空闲的非零 ROS_DOMAIN_ID。" >&2
  exit 2
fi
mode=${1:-all}
case "$mode" in
  all|unit|integration|performance) ;;
  *) echo "Usage: $0 [all|unit|integration|performance]" >&2; exit 2 ;;
esac
if [[ $mode == all || $mode == unit ]]; then
  result=0
  colcon test --base-paths src --executor sequential --return-code-on-test-failure || result=$?
  colcon test-result --verbose || result=$?
  if (( result != 0 )); then exit "$result"; fi
fi
if [[ $mode == all || $mode == integration ]]; then
  python3 tools/check_pipeline.py
  python3 tools/check_shared_camera.py
  python3 src/robocon_map/test/check_launch.py
  python3 src/robocon_map_v4/test/check_launch.py
  python3 src/robocon_map_v4/test/check_revisit.py
fi
# Timing requirements depend on the CPU, platform and DDS configuration.
if [[ $mode == performance ]]; then
  for package in rgbd_cube_and_tower_free rgbd_cube_and_tower_rt rgbd_cube_and_tower_arm rgbd_cube_and_tower_arm_fast; do
    ros2 run "$package" benchmark --frames 120 --check
    python3 "src/$package/test/check_stream.py" --frames 180
  done
  ros2 run rgbd_cube_and_tower_free benchmark --frames 120 --floor --check
fi
