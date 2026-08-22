#!/usr/bin/env bash
set -euo pipefail

BASE=/home/unitree/lhy-new
MAP="${1:-$BASE/maps/map_2.yaml}"
PARAMS="$BASE/go2_ros2_ws/install/go2_navigation/share/go2_navigation/config/nav2_params_lhy_new.yaml"
LOG="$BASE/logs/nav2_launch.log"
LAST_POSE="$BASE/state/last_amcl_pose.json"
RESTORE_SAVED_POSE="${LHY_RESTORE_POSE:-0}"
AUTO_STAND="${LHY_AUTO_STAND:-1}"

test -s "$MAP"
test -s "$PARAMS"
source "$BASE/scripts/env.sh"
cd "$BASE/go2_ros2_ws"

"$BASE/scripts/stop_nav2.sh"
ros2 daemon stop >/dev/null 2>&1 || true
sleep 2

setsid nohup ros2 launch go2_navigation go2_nav2_lhy_new.launch.py \
  map:="$MAP" params_file:="$PARAMS" autostart:=true use_sim_time:=false \
  >"$LOG" 2>&1 </dev/null &
pid=$!
echo "$pid" >/tmp/lhy_new_nav2.pid
echo "Nav2 launch pid=$pid log=$LOG map=$MAP"

sleep 18
if ! kill -0 "$pid" 2>/dev/null; then
  echo "Nav2 launch exited early"
  tail -120 "$LOG"
  exit 1
fi

# Safety gate: Nav2 must not be considered usable without live lidar and
# lidar odometry.  A ROS graph publisher alone is insufficient; require
# actual samples.  Set LHY_ALLOW_NO_SENSOR=1 only for bench diagnostics.
if [[ "${LHY_ALLOW_NO_SENSOR:-0}" != "1" ]]; then
  sensor_fail=0
  if ! timeout 8 python3 "$BASE/scripts/sensor_probe.py" /utlidar/cloud_deskewed cloud; then
    echo "ERROR: /utlidar/cloud_deskewed has no live samples; refusing to run navigation."
    sensor_fail=1
  fi
  if ! timeout 8 python3 "$BASE/scripts/sensor_probe.py" /scan scan; then
    echo "ERROR: /scan has no live samples; refusing to run navigation."
    sensor_fail=1
  fi
  if ! timeout 8 python3 "$BASE/scripts/sensor_probe.py" /utlidar/robot_odom odom; then
    echo "ERROR: /utlidar/robot_odom has no live samples; refusing to run navigation."
    sensor_fail=1
  fi
  if [[ "$sensor_fail" == "1" ]]; then
    tail -80 "$LOG" || true
    bash "$BASE/scripts/stop_nav2.sh" || true
    exit 2
  fi
fi

if [[ $# -ge 4 ]]; then
  timeout 15 python3 "$BASE/scripts/publish_initial_pose.py" \
    --x "$2" --y "$3" --yaw "$4" --repeats 5 \
    >"$BASE/logs/initial_pose.log" 2>&1
  echo "Initial pose published from explicit x=$2 y=$3 yaw=$4."
elif [[ "$RESTORE_SAVED_POSE" == "1" && -s "$LAST_POSE" ]]; then
  timeout 15 python3 "$BASE/scripts/publish_initial_pose.py" \
    --from-file "$LAST_POSE" --repeats 5 \
    >"$BASE/logs/initial_pose.log" 2>&1
  echo "Initial pose restored from $LAST_POSE."
else
  echo "No saved AMCL pose was forced (safe default). Set the real pose with RViz '2D Pose Estimate'."
  echo "To explicitly restore the last pose for a controlled test: LHY_RESTORE_POSE=1 bash $BASE/scripts/start_nav2.sh"
  echo "Or restart with: bash $BASE/scripts/start_nav2.sh $MAP X Y YAW"
fi

# StandUp is idempotent and does not command translation or yaw. Enable it by
# default for the one-click navigation workflow; set LHY_AUTO_STAND=0 when
# working on a bench or when automatic standing is not safe.
if [[ "$AUTO_STAND" == "1" ]]; then
  if timeout 10 python3 "$BASE/scripts/stand_up_once.py" \
      >"$BASE/logs/stand_up.log" 2>&1; then
    echo "Go2 StandUp initialization sent. Set LHY_AUTO_STAND=0 to disable."
  else
    echo "WARNING: StandUp initialization failed; see $BASE/logs/stand_up.log"
  fi
fi
