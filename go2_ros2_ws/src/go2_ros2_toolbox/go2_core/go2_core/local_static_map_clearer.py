#!/usr/bin/env python3
"""Publish a local-costmap map with only the robot's current body cells clear."""

import math
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


# Clear only cells actually occupied by the compact RViz/navigation footprint.
# The previous oversized rectangle erased nearby rear/side map obstacles and
# made the blind rear sector appear artificially free.
REAR_X = -0.21
FRONT_X = 0.23
SIDE_Y = 0.12


def yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class LocalStaticMapClearer(Node):
    def __init__(self):
        super().__init__("local_static_map_clearer")
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.output = self.create_publisher(OccupancyGrid, "/map_local_clear", qos)
        self.create_subscription(OccupancyGrid, "/map", self.map_callback, qos)
        self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self.pose_callback, 10
        )
        self.map_message = None
        self.pose = None
        self.last_publish = 0.0
        self.last_log = 0.0

    def map_callback(self, message):
        self.map_message = message
        if self.pose is not None:
            self.publish_filtered(force=True)

    def pose_callback(self, message):
        self.pose = message.pose.pose
        self.publish_filtered()

    def publish_filtered(self, force=False):
        if self.map_message is None or self.pose is None:
            return
        now = time.monotonic()
        if not force and now - self.last_publish < 0.40:
            return

        source = self.map_message
        result = OccupancyGrid()
        result.header = source.header
        result.header.stamp = self.get_clock().now().to_msg()
        result.info = source.info
        # The front half is observed by live lidar. Publishing the complete
        # static map here duplicated every front obstacle and any AMCL error
        # made two shifted lethal bands that closed narrow passages. Keep only
        # surveyed cells behind the physical rear edge as blind-zone support.
        data = [0] * len(source.data)

        pose_x = self.pose.position.x
        pose_y = self.pose.position.y
        yaw = yaw_from_quaternion(self.pose.orientation)
        cosine = math.cos(yaw)
        sine = math.sin(yaw)

        origin = source.info.origin
        origin_yaw = yaw_from_quaternion(origin.orientation)
        origin_cosine = math.cos(origin_yaw)
        origin_sine = math.sin(origin_yaw)
        dx = pose_x - origin.position.x
        dy = pose_y - origin.position.y
        grid_pose_x = origin_cosine * dx + origin_sine * dy
        grid_pose_y = -origin_sine * dx + origin_cosine * dy
        grid_yaw = yaw - origin_yaw
        grid_cosine = math.cos(grid_yaw)
        grid_sine = math.sin(grid_yaw)

        resolution = source.info.resolution
        width = source.info.width
        height = source.info.height
        radius_cells = int(math.ceil(1.10 / resolution))
        center_column = int(grid_pose_x / resolution)
        center_row = int(grid_pose_y / resolution)
        retained = 0
        for row in range(max(0, center_row - radius_cells), min(height, center_row + radius_cells + 1)):
            grid_y = (row + 0.5) * resolution
            for column in range(max(0, center_column - radius_cells), min(width, center_column + radius_cells + 1)):
                grid_x = (column + 0.5) * resolution
                relative_x = grid_cosine * (grid_x - grid_pose_x) + grid_sine * (grid_y - grid_pose_y)
                relative_y = -grid_sine * (grid_x - grid_pose_x) + grid_cosine * (grid_y - grid_pose_y)
                if relative_x < REAR_X - 0.02 and abs(relative_y) <= 1.05:
                    index = row * width + column
                    if source.data[index] > 50:
                        data[index] = source.data[index]
                        retained += 1

        result.data = data
        self.output.publish(result)
        self.last_publish = now
        if now - self.last_log >= 2.0:
            self.get_logger().info(
                f"Published rear-only /map_local_clear; retained {retained} occupied cells"
            )
            self.last_log = now


def main():
    rclpy.init()
    node = LocalStaticMapClearer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
