#!/usr/bin/env bash
set -u

BASE=/home/unitree/lhy-new
source "$BASE/scripts/env.sh"

echo "=== process ==="
ps -eo pid,ppid,etime,cmd | grep -E 'go2_base|go2_nav2_lhy_new|lidar_file_publisher' | grep -v grep || true
echo "=== static layer params ==="
ros2 param get /global_costmap/global_costmap static_layer.map_subscribe_transient_local 2>&1 || true
ros2 param get /global_costmap/global_costmap map_subscribe_transient_local 2>&1 || true
echo "=== map endpoints ==="
timeout 8 ros2 topic info /map -v 2>&1 | head -100 || true
echo "=== installed static-layer parameter references ==="
grep -R 'map_subscribe_transient_local' -n \
  /opt/ros/foxy/include /opt/ros/foxy/share/nav2_costmap_2d 2>/dev/null | head -30 || true
