#!/usr/bin/env python3
"""Read-only probe for scan/local-costmap points around the Go2 footprint."""

import json
import math
import time

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


REAR_X = -0.28
FRONT_X = 0.32
SIDE_Y = 0.17
LIDAR_X_FROM_BASE = 0.22


class Probe:
    def __init__(self):
        self.node = rclpy.create_node("safety_geometry_probe")
        self.scan = None
        self.odom = None
        self.grid = None
        self.node.create_subscription(LaserScan, "/scan", self.scan_cb, qos_profile_sensor_data)
        self.node.create_subscription(Odometry, "/odom", self.odom_cb, 10)
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.node.create_subscription(OccupancyGrid, "/local_costmap/costmap", self.grid_cb, qos)

    def scan_cb(self, msg):
        self.scan = msg

    def odom_cb(self, msg):
        self.odom = msg

    def grid_cb(self, msg):
        self.grid = msg


def inside(x, y):
    return REAR_X <= x <= FRONT_X and abs(y) <= SIDE_Y


def main():
    rclpy.init()
    probe = Probe()
    deadline = time.monotonic() + 6.0
    while time.monotonic() < deadline and not (probe.scan and probe.odom and probe.grid):
        rclpy.spin_once(probe.node, timeout_sec=0.2)
    if not (probe.scan and probe.odom and probe.grid):
        raise RuntimeError("missing scan, odom or local costmap")

    scan_points = []
    angle = probe.scan.angle_min
    for distance in probe.scan.ranges:
        if math.isfinite(distance) and probe.scan.range_min <= distance <= probe.scan.range_max:
            point_x = distance * math.cos(angle)
            point_y = distance * math.sin(angle)
            if probe.scan.header.frame_id == "utlidar_lidar":
                point_x += LIDAR_X_FROM_BASE
            scan_points.append((point_x, point_y))
        angle += probe.scan.angle_increment

    pose = probe.odom.pose.pose
    q = pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    cosine, sine = math.cos(yaw), math.sin(yaw)
    grid_points = []
    for index, value in enumerate(probe.grid.data):
        if value != 100:
            continue
        row, column = divmod(index, probe.grid.info.width)
        wx = probe.grid.info.origin.position.x + (column + 0.5) * probe.grid.info.resolution
        wy = probe.grid.info.origin.position.y + (row + 0.5) * probe.grid.info.resolution
        dx, dy = wx - pose.position.x, wy - pose.position.y
        grid_points.append((cosine * dx + sine * dy, -sine * dx + cosine * dy))

    def summary(points):
        current = [(x, y) for x, y in points if inside(x, y)]
        ahead = [(x, y) for x, y in points if FRONT_X < x <= FRONT_X + 0.30 and abs(y) <= SIDE_Y]
        nearest_ahead = min((x - FRONT_X for x, _ in ahead), default=None)
        return {
            "total": len(points),
            "inside_current_body": len(current),
            "within_30cm_ahead": len(ahead),
            "nearest_ahead_m": nearest_ahead,
            "inside_examples": current[:10],
        }

    print(json.dumps({
        "scan_frame": probe.scan.header.frame_id,
        "grid_frame": probe.grid.header.frame_id,
        "odom_body_pose": [pose.position.x, pose.position.y, yaw],
        "scan": summary(scan_points),
        "local_lethal": summary(grid_points),
    }, ensure_ascii=False, indent=2))
    probe.node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
