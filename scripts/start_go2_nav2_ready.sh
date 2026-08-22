#!/usr/bin/env bash
set -euo pipefail

# One-click Go2 navigation entry point.
# Usage:
#   bash start_go2_nav2_ready.sh
#   bash start_go2_nav2_ready.sh /home/unitree/lhy-new/maps/map_2.yaml

BASE=/home/unitree/lhy-new
MAP="${1:-$BASE/maps/map_2.yaml}"
# Safe one-click defaults: restore the saved AMCL pose, but do not make the
# robot stand automatically. Override per run with LHY_RESTORE_POSE/LHY_AUTO_STAND.
export LHY_RESTORE_POSE="${LHY_RESTORE_POSE:-1}"
export LHY_AUTO_STAND="${LHY_AUTO_STAND:-0}"

source "$BASE/scripts/env.sh"
errors=0
if [[ ! -s "$MAP" ]]; then
  echo "ERROR: map file is missing or empty: $MAP" >&2
  errors=1
fi

echo "[1/3] Checking official Go2 lidar stream..."
if ! timeout 8 python3 "$BASE/scripts/sensor_probe.py" /utlidar/cloud cloud; then
  echo "ERROR: official /utlidar/cloud has no live samples." >&2
  echo "Check Go2 lidar/USLAM service and DDS interface eth0." >&2
  errors=1
fi

if ! timeout 8 python3 "$BASE/scripts/sensor_probe.py" /utlidar/cloud_deskewed cloud; then
  echo "ERROR: motion-compensated /utlidar/cloud_deskewed has no live samples." >&2
  errors=1
fi

if ! timeout 8 python3 "$BASE/scripts/sensor_probe.py" /utlidar/robot_odom odom; then
  echo "ERROR: /utlidar/robot_odom has no live samples." >&2
  errors=1
fi

if [[ "$errors" != "0" ]]; then
  echo "CHECK FAILED: navigation was not started." >&2
  exit 2
fi

echo "[2/3] Starting Nav2, point-cloud conversion and safety filter..."
# This script owns the complete pre/post-flight check. Skip the legacy helper
# gate inside start_nav2.sh, which still watches the old deskewed-cloud chain.
export LHY_ALLOW_NO_SENSOR=1
bash "$BASE/scripts/start_nav2.sh" "$MAP"
bash "$BASE/scripts/start_rviz.sh"

echo "[3/3] Verifying generated LaserScan..."
if ! timeout 10 python3 "$BASE/scripts/sensor_probe.py" /scan scan; then
  echo "ERROR: /scan was not generated; stopping navigation." >&2
  bash "$BASE/scripts/stop_nav2.sh" || true
  exit 3
fi

echo "Go2 Nav2 + RViz started successfully."
echo "RViz: http://10.163.184.245:6080/vnc.html"
echo "Map: $MAP"
