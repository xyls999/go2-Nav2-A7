#!/usr/bin/env bash
set -euo pipefail

BASE=/home/unitree/lhy-new
source "$BASE/scripts/env.sh"

# Ask any active lhy-new base bridge to stop before terminating controllers.
timeout 12 python3 "$BASE/scripts/safe_motion_test.py" \
  --output "$BASE/logs/last_stop.json" >/tmp/lhy_new_stop.log 2>&1 || true

patterns=(
  "go2_nav2_lhy_new.launch.py"
  "go2_nav2_k_bringup.launch.py"
  "/opt/ros/foxy/lib/nav2_"
  "/opt/ros/foxy/lib/nav2_amcl/amcl"
  "go2_core/lib/go2_core/go2_base"
  "pointcloud_to_laserscan_node"
  "cloud_accumulation"
  "cmd_vel_safety_filter.py"
  "amcl_pose_recorder.py"
  "robot_state_publisher"
  "go2_visual_joint_state.py"
  "local_static_map_clearer.py"
  "/home/unitree/lhy_nb/scripts/lidar_file_publisher.py"
  "python3 scripts/lidar_file_publisher.py"
  "/home/unitree/lhy_nb/scripts/tf_broadcaster.py"
  "/home/unitree/lhy_nb/scripts/nav2_cache_server.py"
  "/home/unitree/lhy_nb/go2_ros2_ws/web_patrol_server.py"
  "python3 web_patrol_server.py"
)
for pattern in "${patterns[@]}"; do
  pkill -TERM -f "$pattern" 2>/dev/null || true
done
sleep 3
for pattern in "${patterns[@]}"; do
  pkill -KILL -f "$pattern" 2>/dev/null || true
done
rm -f /tmp/lhy_new_nav2.pid
echo "Nav2/control processes stopped; WebRTC zero command sent when available."
