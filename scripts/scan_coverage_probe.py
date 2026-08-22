#!/usr/bin/env python3
"""Measure finite LaserScan coverage in front/left/right/rear sectors."""

import argparse
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class Probe(Node):
    def __init__(self):
        super().__init__("lhy_new_scan_coverage_probe")
        self.frames = 0
        self.totals = {name: 0 for name in ("front", "left", "right", "rear")}
        self.frames_with_data = {name: 0 for name in self.totals}
        self.minimum = {name: None for name in self.totals}
        self.create_subscription(
            LaserScan, "/scan", self.callback, qos_profile_sensor_data
        )

    @staticmethod
    def sector(angle):
        angle = math.atan2(math.sin(angle), math.cos(angle))
        if -math.pi / 4 <= angle < math.pi / 4:
            return "front"
        if math.pi / 4 <= angle < 3 * math.pi / 4:
            return "left"
        if -3 * math.pi / 4 <= angle < -math.pi / 4:
            return "right"
        return "rear"

    def callback(self, message):
        counts = {name: 0 for name in self.totals}
        angle = message.angle_min
        for distance in message.ranges:
            if (
                math.isfinite(distance)
                and message.range_min <= distance <= message.range_max
            ):
                name = self.sector(angle)
                counts[name] += 1
                previous = self.minimum[name]
                self.minimum[name] = (
                    distance if previous is None else min(previous, distance)
                )
            angle += message.angle_increment
        self.frames += 1
        for name, count in counts.items():
            self.totals[name] += count
            if count:
                self.frames_with_data[name] += 1


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=10.0)
    args = parser.parse_args()
    rclpy.init()
    node = Probe()
    deadline = time.monotonic() + args.duration
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    result = {
        "frames": node.frames,
        "average_finite_per_frame": {
            name: round(total / max(1, node.frames), 2)
            for name, total in node.totals.items()
        },
        "frames_with_data_percent": {
            name: round(count * 100.0 / max(1, node.frames), 1)
            for name, count in node.frames_with_data.items()
        },
        "minimum_range_m": node.minimum,
    }
    print("RESULT_JSON=" + json.dumps(result), flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
