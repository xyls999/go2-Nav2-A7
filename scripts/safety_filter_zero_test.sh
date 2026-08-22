#!/usr/bin/env bash
set -euo pipefail

BASE=/home/unitree/lhy-new
source "$BASE/scripts/env.sh"

result="${1:-/tmp/lhy_safety_zero_echo.txt}"
rm -f "$result"

PYTHONUNBUFFERED=1 timeout 8s ros2 topic echo /cmd_vel >"$result" &
echo_pid=$!
sleep 2
ros2 topic pub -r 5 /cmd_vel_nav geometry_msgs/msg/Twist '{}' >/dev/null &
pub_pid=$!
sleep 3
kill "$pub_pid" 2>/dev/null || true
wait "$pub_pid" 2>/dev/null || true
kill "$echo_pid" 2>/dev/null || true
wait "$echo_pid" 2>/dev/null || true

grep -q 'x: 0.0' "$result"
grep -q 'y: 0.0' "$result"
grep -q 'z: 0.0' "$result"
echo "PASS: zero command traversed /cmd_vel_nav -> safety filter -> /cmd_vel"
cat "$result"
