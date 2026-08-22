#!/usr/bin/env python3
"""Measure whether the onboard lidar pose is stable enough to feed Nav2."""

import argparse
import json
import math
import statistics
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class Probe(Node):
    def __init__(self):
        super().__init__("lhy_new_pose_stability_probe")
        self.samples = []
        self.create_subscription(
            PoseStamped,
            "/utlidar/robot_pose",
            self.callback,
            qos_profile_sensor_data,
        )

    def callback(self, msg):
        now = self.get_clock().now().nanoseconds / 1e9
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        p = msg.pose.position
        self.samples.append((time.monotonic(), now - stamp, p.x, p.y, p.z))


def summarize(samples):
    jumps = []
    for previous, current in zip(samples, samples[1:]):
        jumps.append(math.hypot(current[2] - previous[2], current[3] - previous[3]))
    elapsed = samples[-1][0] - samples[0][0] if len(samples) > 1 else 0.0
    xs = [sample[2] for sample in samples]
    ys = [sample[3] for sample in samples]
    zs = [sample[4] for sample in samples]
    ages = [sample[1] for sample in samples]
    return {
        "samples": len(samples),
        "duration_s": round(elapsed, 3),
        "rate_hz": round((len(samples) - 1) / elapsed, 3) if elapsed else 0.0,
        "x_range_m": [min(xs), max(xs)],
        "y_range_m": [min(ys), max(ys)],
        "z_range_m": [min(zs), max(zs)],
        "header_age_s": [min(ages), statistics.median(ages), max(ages)],
        "step_jump_m": {
            "median": statistics.median(jumps) if jumps else 0.0,
            "max": max(jumps) if jumps else 0.0,
            "over_0_25m": sum(jump > 0.25 for jump in jumps),
            "over_1m": sum(jump > 1.0 for jump in jumps),
        },
        "first_xyz": list(samples[0][2:5]),
        "last_xyz": list(samples[-1][2:5]),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=15.0)
    parser.add_argument("--output")
    args = parser.parse_args()
    rclpy.init()
    node = Probe()
    deadline = time.monotonic() + max(1.0, args.duration)
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not node.samples:
        raise RuntimeError("no /utlidar/robot_pose samples received")
    result = summarize(node.samples)
    print("RESULT_JSON=" + json.dumps(result), flush=True)
    if args.output:
        with open(args.output, "w", encoding="utf-8") as handle:
            json.dump(result, handle, indent=2)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
