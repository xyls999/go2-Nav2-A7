#!/usr/bin/env bash
set -euo pipefail

BASE=/home/unitree/lhy-new
source "$BASE/scripts/env.sh"
OUT="$BASE/logs/motion_interface_zero_test.txt"

{
  echo "=== request endpoint before test ==="
  timeout 8 ros2 topic info /api/sport/request -v || true
} >"$OUT" 2>&1

timeout 8 ros2 topic echo /api/sport/request > /tmp/lhy_new_sport_request_echo.txt 2>&1 &
echo_pid=$!
sleep 1
ros2 topic pub -1 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}' \
  >>"$OUT" 2>&1
wait "$echo_pid" || true
{
  echo "=== emitted sport request ==="
  head -80 /tmp/lhy_new_sport_request_echo.txt
  echo "=== request endpoint after test ==="
  timeout 8 ros2 topic info /api/sport/request -v || true
} >>"$OUT" 2>&1
cat "$OUT"
