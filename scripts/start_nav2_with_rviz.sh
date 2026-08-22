#!/usr/bin/env bash
set -euo pipefail

BASE=/home/unitree/lhy-new
# Direct-start mode intentionally skips the sensor preflight gate.
# Use start_go2_nav2_ready.sh for checked startup.
export LHY_ALLOW_NO_SENSOR="${LHY_ALLOW_NO_SENSOR:-1}"
export LHY_RESTORE_POSE="${LHY_RESTORE_POSE:-1}"
export LHY_AUTO_STAND="${LHY_AUTO_STAND:-0}"
bash "$BASE/scripts/start_nav2.sh" "$@"
bash "$BASE/scripts/start_rviz.sh"
echo "Nav2 and RViz are running. Open http://10.163.184.245:6080/vnc.html"
