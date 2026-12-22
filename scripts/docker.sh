#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
image=${IMAGE:-robocon-2204:humble}
docker build -t "$image" .
# Keep simulated ROS traffic in this container and provide room for RGB-D shared memory.
exec docker run --rm --init --network none --shm-size=512m "$image" "$@"
