#!/usr/bin/env python3
"""Persist the last AMCL map pose so Nav2 restarts do not assume map (0, 0)."""

import json
import os
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node


class AmclPoseRecorder(Node):
    def __init__(self):
        super().__init__("amcl_pose_recorder")
        self.output_file = self.declare_parameter(
            "output_file", "/home/unitree/lhy-new/state/last_amcl_pose.json"
        ).value
        self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self.callback, 10
        )

    def callback(self, message):
        position = message.pose.pose.position
        orientation = message.pose.pose.orientation
        payload = {
            "saved_unix_s": time.time(),
            "frame_id": message.header.frame_id or "map",
            "position": [position.x, position.y, position.z],
            "orientation": [
                orientation.x,
                orientation.y,
                orientation.z,
                orientation.w,
            ],
            "covariance": list(message.pose.covariance),
        }
        directory = os.path.dirname(self.output_file)
        os.makedirs(directory, exist_ok=True)
        temporary = self.output_file + ".tmp"
        with open(temporary, "w", encoding="utf-8") as handle:
            json.dump(payload, handle, indent=2)
        os.replace(temporary, self.output_file)


def main():
    rclpy.init()
    node = AmclPoseRecorder()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
