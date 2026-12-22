#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source /ws/install/local_setup.bash
exec "$@"
