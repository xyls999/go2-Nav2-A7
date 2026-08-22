#!/usr/bin/env bash
# Canonical lhy-new ROS2 environment. Source this file; do not execute it.

set +u
source /opt/ros/foxy/setup.bash
if [[ -f /home/unitree/cyclonedds_ws/install/setup.bash ]]; then
  source /home/unitree/cyclonedds_ws/install/setup.bash
fi
if [[ -f /home/unitree/lhy-new/go2_ros2_ws/install/setup.bash ]]; then
  source /home/unitree/lhy-new/go2_ros2_ws/install/setup.bash
fi
set -u

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="eth0"/></Interfaces></General></Domain></CycloneDDS>'
export PYTHONPATH="/home/unitree/lhy-new/go2_webrtc_connect:${PYTHONPATH:-}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
