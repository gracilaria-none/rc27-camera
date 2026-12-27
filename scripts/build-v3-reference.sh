#!/usr/bin/env bash
# Optional comparison only. Run inside Humble with the original V3 and
# Boost 1.83 header tree mounted read-only. Never modify either source.
set -eo pipefail
source /opt/ros/humble/setup.bash
src=${1:-/v3}
headers=${2:-/boost-headers}
out=${3:-/tmp/v3-reference}
test -f "$src/robocon_map_v3/mapper.py"
test -f "$headers/boost/json/src.hpp"
mkdir -p "$out/src"
cd "$out"
test ! -e src/robocon_map_v3
cp -r "$src" src/robocon_map_v3
cd src/robocon_map_v3
# Jammy lacks the Boost.JSON binary. Build the same implementation from headers.
sed -i "s|find_package(Boost .*|include_directories($headers)|;s/ Boost::json//;s|src/detections.cpp)|src/detections.cpp src/boost_json.cpp)|" CMakeLists.txt
echo '#include <boost/json/src.hpp>' > src/boost_json.cpp
sed -i 's/self.depth_sub.get_publisher_count()/self.count_publishers(self.depth_sub.topic_name)/' robocon_map_v3/mapper.py
cd ../..
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --base-paths src --cmake-args -DCMAKE_BUILD_TYPE=Release
