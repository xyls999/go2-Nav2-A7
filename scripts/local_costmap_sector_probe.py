#!/usr/bin/env python3
"""Count local costmap forbidden cells around the robot by body sector."""

import json
import math
import time

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


class Probe(Node):
    def __init__(self):
        super().__init__("lhy_new_local_costmap_sector_probe")
        self.grid = None
        self.pose = None
        transient = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            OccupancyGrid, "/local_costmap/costmap", self.grid_callback, transient
        )
        self.create_subscription(Odometry, "/odom", self.odom_callback, 10)

    def grid_callback(self, message):
        self.grid = message

    def odom_callback(self, message):
        pose = message.pose.pose
        q = pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        self.pose = (pose.position.x, pose.position.y, yaw)


def sector(x, y):
    if abs(x) >= abs(y):
        return "front" if x >= 0.0 else "rear"
    return "left" if y >= 0.0 else "right"


def main():
    rclpy.init()
    node = Probe()
    deadline = time.monotonic() + 8.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    if node.grid is None or node.pose is None:
        raise RuntimeError("local costmap or odom unavailable")
    grid = node.grid
    odom_x, odom_y, yaw = node.pose
    cosine = math.cos(yaw)
    sine = math.sin(yaw)
    counts = {
        name: {"lethal_100": 0, "forbidden_99_plus": 0}
        for name in ("front", "left", "right", "rear")
    }
    for index, value in enumerate(grid.data):
        if value < 99:
            continue
        row, column = divmod(index, grid.info.width)
        world_x = grid.info.origin.position.x + (column + 0.5) * grid.info.resolution
        world_y = grid.info.origin.position.y + (row + 0.5) * grid.info.resolution
        delta_x = world_x - odom_x
        delta_y = world_y - odom_y
        body_x = cosine * delta_x + sine * delta_y
        body_y = -sine * delta_x + cosine * delta_y
        name = sector(body_x, body_y)
        counts[name]["forbidden_99_plus"] += 1
        if value == 100:
            counts[name]["lethal_100"] += 1
    print(
        "RESULT_JSON="
        + json.dumps(
            {
                "frame": grid.header.frame_id,
                "size": [grid.info.width, grid.info.height],
                "resolution": grid.info.resolution,
                "sectors": counts,
            }
        ),
        flush=True,
    )
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
