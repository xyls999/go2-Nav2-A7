#!/usr/bin/env python3
"""Collect objective ROS2/Nav2 health evidence without commanding motion."""

import argparse
from collections import Counter
import json
import math
from pathlib import Path
import time

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import LaserScan, PointCloud2
from tf2_msgs.msg import TFMessage


class HealthProbe(Node):
    def __init__(self):
        super().__init__("lhy_new_nav2_health_probe")
        self.started = time.monotonic()
        self.counts = Counter()
        self.first_seen = {}
        self.last_seen = {}
        self.details = {}
        self.latest_global_costmap = None
        self.latest_local_costmap = None
        self.latest_odom_xy = None
        self.latest_amcl_xy = None
        transient = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(OccupancyGrid, "/map", self.map_cb, transient)
        self.create_subscription(
            OccupancyGrid, "/global_costmap/costmap", self.global_costmap_cb, transient
        )
        self.create_subscription(
            OccupancyGrid, "/local_costmap/costmap", self.local_costmap_cb, transient
        )
        self.create_subscription(
            PoseStamped, "/utlidar/robot_pose", self.robot_pose_cb, qos_profile_sensor_data
        )
        self.create_subscription(
            PointCloud2,
            "/utlidar/cloud_deskewed",
            self.cloud_cb,
            qos_profile_sensor_data,
        )
        self.create_subscription(LaserScan, "/scan", self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self.odom_cb, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self.amcl_cb, transient
        )
        self.create_subscription(TFMessage, "/tf", self.tf_cb, qos_profile_sensor_data)
        self.create_subscription(Twist, "/cmd_vel", self.cmd_cb, 10)

    def mark(self, name):
        now = time.monotonic()
        self.counts[name] += 1
        self.first_seen.setdefault(name, now)
        self.last_seen[name] = now

    @staticmethod
    def grid_details(msg):
        counts = Counter(msg.data)
        return {
            "frame": msg.header.frame_id,
            "width": msg.info.width,
            "height": msg.info.height,
            "resolution": msg.info.resolution,
            "origin": [msg.info.origin.position.x, msg.info.origin.position.y],
            "values": {str(key): value for key, value in sorted(counts.items())},
        }

    def map_cb(self, msg):
        self.mark("map")
        self.details["map"] = self.grid_details(msg)

    def global_costmap_cb(self, msg):
        self.mark("global_costmap")
        self.latest_global_costmap = msg
        self.details["global_costmap"] = self.grid_details(msg)

    def local_costmap_cb(self, msg):
        self.mark("local_costmap")
        self.latest_local_costmap = msg
        self.details["local_costmap"] = self.grid_details(msg)

    def robot_pose_cb(self, msg):
        self.mark("robot_pose")
        self.details["robot_pose"] = [
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z,
        ]

    def cloud_cb(self, msg):
        self.mark("cloud")
        self.details["cloud"] = {
            "frame": msg.header.frame_id,
            "width": msg.width,
            "point_step": msg.point_step,
        }

    def scan_cb(self, msg):
        self.mark("scan")
        finite = [value for value in msg.ranges if math.isfinite(value)]
        self.details["scan"] = {
            "frame": msg.header.frame_id,
            "samples": len(msg.ranges),
            "finite": len(finite),
            "min": min(finite) if finite else None,
            "max": max(finite) if finite else None,
        }

    def odom_cb(self, msg):
        self.mark("odom")
        self.latest_odom_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.details["odom"] = [
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            msg.pose.pose.position.z,
        ]

    def amcl_cb(self, msg):
        self.mark("amcl_pose")
        self.latest_amcl_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.details["amcl_pose"] = [
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            msg.pose.pose.position.z,
        ]

    def tf_cb(self, msg):
        self.mark("tf")
        pairs = self.details.setdefault("tf_pairs", [])
        known = set(tuple(pair) for pair in pairs)
        for transform in msg.transforms:
            pair = (transform.header.frame_id, transform.child_frame_id)
            if pair not in known:
                pairs.append(list(pair))
                known.add(pair)

    def cmd_cb(self, msg):
        self.mark("cmd_vel")
        self.details["cmd_vel"] = [msg.linear.x, msg.linear.y, msg.angular.z]

    def result(self):
        now = time.monotonic()
        elapsed = now - self.started
        self.add_robot_cost_details()
        return {
            "duration_s": round(elapsed, 3),
            "counts": dict(self.counts),
            "rates_hz": {
                name: round(count / max(0.001, now - self.first_seen[name]), 3)
                for name, count in self.counts.items()
            },
            "last_seen_age_s": {
                name: round(now - stamp, 3) for name, stamp in self.last_seen.items()
            },
            "details": self.details,
        }

    def add_robot_cost_details(self):
        for name, grid, position in (
            ("global_costmap", self.latest_global_costmap, self.latest_amcl_xy),
            ("local_costmap", self.latest_local_costmap, self.latest_odom_xy),
        ):
            if grid is None or position is None or name not in self.details:
                continue
            resolution = grid.info.resolution
            column = int((position[0] - grid.info.origin.position.x) / resolution)
            row = int((position[1] - grid.info.origin.position.y) / resolution)
            if not (0 <= column < grid.info.width and 0 <= row < grid.info.height):
                self.details[name]["robot_cell"] = "out_of_bounds"
                continue
            index = row * grid.info.width + column
            nearest_sq = None
            for cell_index, value in enumerate(grid.data):
                if value < 99:
                    continue
                cell_row, cell_column = divmod(cell_index, grid.info.width)
                distance_sq = (cell_row - row) ** 2 + (cell_column - column) ** 2
                nearest_sq = distance_sq if nearest_sq is None else min(nearest_sq, distance_sq)
            self.details[name]["robot_cell"] = int(grid.data[index])
            self.details[name]["clearance_to_cost_99_m"] = (
                round(math.sqrt(nearest_sq) * resolution, 3)
                if nearest_sq is not None
                else None
            )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--duration", type=float, default=20.0)
    parser.add_argument("--output")
    args = parser.parse_args()
    rclpy.init()
    node = HealthProbe()
    deadline = time.monotonic() + max(2.0, args.duration)
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    result = node.result()
    print("RESULT_JSON=" + json.dumps(result, ensure_ascii=False), flush=True)
    if args.output:
        path = Path(args.output)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    node.destroy_node()
    rclpy.shutdown()
    required = ("map", "robot_pose", "cloud", "scan", "odom", "amcl_pose")
    raise SystemExit(0 if all(result["counts"].get(name, 0) for name in required) else 2)


if __name__ == "__main__":
    main()
