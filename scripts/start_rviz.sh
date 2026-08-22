#!/usr/bin/env bash
set -euo pipefail

BASE=/home/unitree/lhy-new
FULL_CONFIG="$BASE/config/nav2_lhy_new.rviz"
FALLBACK_CONFIG="$BASE/go2_ros2_ws/install/go2_core/share/go2_core/config/default.rviz"
CONFIG="${1:-$FULL_CONFIG}"
LOG="$BASE/logs/rviz2.log"

source "$BASE/scripts/env.sh"
if [[ ! -s "$CONFIG" ]]; then
  CONFIG="$FALLBACK_CONFIG"
fi
if [[ ! -s "$CONFIG" ]]; then
  echo "RViz config not found: $CONFIG" >&2
  exit 1
fi

existing_pid="$(pgrep -u "$(id -u)" -x rviz2 | head -1 || true)"
if [[ -n "$existing_pid" ]]; then
  echo "RViz is already running: pid=$existing_pid"
  exit 0
fi

export DISPLAY=:0
export XAUTHORITY=/run/user/1000/gdm/Xauthority
export DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1000/bus
setsid nohup rviz2 -d "$CONFIG" >"$LOG" 2>&1 </dev/null &
pid=$!
echo "$pid" > /tmp/lhy_new_rviz.pid
sleep 6
if ! kill -0 "$pid" 2>/dev/null; then
  echo "RViz exited early; log follows:" >&2
  tail -100 "$LOG" >&2
  exit 1
fi
echo "RViz started: pid=$pid display=$DISPLAY config=$CONFIG log=$LOG"
