#!/usr/bin/env python3
"""Publish a repeated initial pose so AMCL reliably receives it."""

import argparse
import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--x", type=float, default=0.0)
    parser.add_argument("--y", type=float, default=0.0)
    parser.add_argument("--yaw", type=float, default=0.0)
    parser.add_argument("--from-file")
    parser.add_argument("--repeats", type=int, default=20)
    args = parser.parse_args()

    saved = None
    if args.from_file:
        with open(args.from_file, "r", encoding="utf-8") as handle:
            saved = json.load(handle)

    rclpy.init()
    node = rclpy.create_node("lhy_new_initial_pose")
    publisher = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
    message = PoseWithCovarianceStamped()
    message.header.frame_id = "map"
    if saved:
        position = saved["position"]
        orientation = saved["orientation"]
        message.pose.pose.position.x = float(position[0])
        message.pose.pose.position.y = float(position[1])
        message.pose.pose.position.z = float(position[2])
        message.pose.pose.orientation.x = float(orientation[0])
        message.pose.pose.orientation.y = float(orientation[1])
        message.pose.pose.orientation.z = float(orientation[2])
        message.pose.pose.orientation.w = float(orientation[3])
        covariance = saved.get("covariance")
        if isinstance(covariance, list) and len(covariance) == 36:
            message.pose.covariance = [float(value) for value in covariance]
    else:
        message.pose.pose.position.x = args.x
        message.pose.pose.position.y = args.y
        message.pose.pose.orientation.z = math.sin(args.yaw / 2.0)
        message.pose.pose.orientation.w = math.cos(args.yaw / 2.0)
        message.pose.covariance[0] = 0.04
        message.pose.covariance[7] = 0.04
        message.pose.covariance[35] = 0.0305
    time.sleep(1.0)
    for _ in range(max(1, args.repeats)):
        # A zero stamp asks TF for the latest transform.  Repetition makes the
        # initialization robust to the short TF warm-up period in Foxy AMCL.
        message.header.stamp.sec = 0
        message.header.stamp.nanosec = 0
        publisher.publish(message)
        rclpy.spin_once(node, timeout_sec=0.05)
        time.sleep(0.15)
    node.get_logger().info(
        "published initial pose "
        f"x={message.pose.pose.position.x:.3f} "
        f"y={message.pose.pose.position.y:.3f} "
        f"source={args.from_file or 'explicit arguments'}"
    )
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
