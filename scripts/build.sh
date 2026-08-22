#!/usr/bin/env bash
set -euo pipefail

BASE=/home/unitree/lhy-new
cd "$BASE/go2_ros2_ws"
source "$BASE/scripts/env.sh"

echo "[build] $(date --iso-8601=seconds)"
echo "[build] RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"
echo "[build] workspace=$PWD"
colcon build \
  --symlink-install \
  --parallel-workers "${BUILD_WORKERS:-2}" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
