#!/usr/bin/env python3
"""Stop Nav2 commands whose swept Go2 footprint intersects a laser return."""

import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


# Hard envelope used by both Nav2 costmaps, plus a final 1 cm scan margin.
REAR_X = -0.28
FRONT_X = 0.32
SIDE_Y = 0.17
PREDICTION_HORIZON = 0.25
PREDICTION_STEPS = 5
SCAN_TIMEOUT = 0.60
LIDAR_X_FROM_BASE = 0.22


def _robot_motion(vx, vy, wz, elapsed):
    """Return constant body-twist motion in the starting robot frame."""
    angle = wz * elapsed
    if abs(wz) < 1.0e-6:
        return vx * elapsed, vy * elapsed, angle
    dx = (vx * math.sin(angle) + vy * (math.cos(angle) - 1.0)) / wz
    dy = (vx * (1.0 - math.cos(angle)) + vy * math.sin(angle)) / wz
    return dx, dy, angle


def trajectory_is_safe(points, vx, vy, wz):
    """Check all scan points against the rectangular swept footprint."""
    for step in range(PREDICTION_STEPS + 1):
        elapsed = PREDICTION_HORIZON * step / PREDICTION_STEPS
        dx, dy, yaw = _robot_motion(vx, vy, wz, elapsed)
        cosine = math.cos(yaw)
        sine = math.sin(yaw)
        for point_x, point_y in points:
            relative_x = point_x - dx
            relative_y = point_y - dy
            future_x = cosine * relative_x + sine * relative_y
            future_y = -sine * relative_x + cosine * relative_y
            if REAR_X <= future_x <= FRONT_X and abs(future_y) <= SIDE_Y:
                return False
    return True


class CmdVelSafetyFilter(Node):
    def __init__(self):
        super().__init__("cmd_vel_safety_filter")
        self.points = []
        self.last_scan_monotonic = 0.0
        self.last_command_monotonic = 0.0
        self.last_output_nonzero = False
        self.blocked_count = 0
        self.output = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(
            LaserScan, "/scan", self._scan_callback, qos_profile_sensor_data
        )
        # Nav2/DWB already collision-checks the complete local costmap. This
        # independent layer is an emergency live-lidar stop, not a second
        # planner. Rechecking all static costmap cells here caused stop/go
        # oscillation and enough CPU load to make AMCL TF data stale.
        self.create_subscription(Twist, "/cmd_vel_nav", self._command_callback, 10)
        self.create_timer(0.05, self._watchdog)
        self.get_logger().info(
            f"Safety filter active: envelope x=[{REAR_X:.2f}, {FRONT_X:.2f}] "
            f"y=+/-{SIDE_Y:.2f}, horizon={PREDICTION_HORIZON:.2f}s, "
            "live lidar only; static blind sectors stay in Nav2 local costmap"
        )

    def _scan_callback(self, message):
        points = []
        angle = message.angle_min
        for distance in message.ranges:
            if (
                math.isfinite(distance)
                and message.range_min <= distance <= message.range_max
            ):
                point_x = distance * math.cos(angle)
                point_y = distance * math.sin(angle)
                # /scan is kept in the physical front lidar frame so AMCL and
                # costmap ray origins are correct. The safety envelope is in
                # base_link, therefore translate scan endpoints back to body.
                if message.header.frame_id == "utlidar_lidar":
                    point_x += LIDAR_X_FROM_BASE
                points.append((point_x, point_y))
            angle += message.angle_increment
        self.points = points
        self.last_scan_monotonic = time.monotonic()

    def _remembered_points_in_base(self):
        points = []
        seen = set()
        # Current live scan is authoritative for the emergency stop. Nav2's
        # local static/obstacle layers handle planning and blind sectors.
        for point_x, point_y in self.points:
            cell = (round(point_x / 0.08), round(point_y / 0.08))
            if cell not in seen:
                seen.add(cell)
                points.append((point_x, point_y))
        return points

    def _publish_zero(self):
        self.output.publish(Twist())
        self.last_output_nonzero = False

    def _command_callback(self, command):
        self.last_command_monotonic = time.monotonic()
        moving = (
            abs(command.linear.x) > 1.0e-6
            or abs(command.linear.y) > 1.0e-6
            or abs(command.angular.z) > 1.0e-6
        )
        if not moving:
            self._publish_zero()
            return

        scan_age = time.monotonic() - self.last_scan_monotonic
        if scan_age > SCAN_TIMEOUT or not self.points:
            self.get_logger().warning(
                f"Blocked Nav2 command: scan missing or stale ({scan_age:.3f}s)"
            )
            self._publish_zero()
            return

        # Prefer the requested command, then progressively slow it. A command
        # is forwarded only when its complete future swept envelope is clear.
        collision_points = self._remembered_points_in_base()
        for scale in (1.0, 0.75, 0.5, 0.25):
            vx = command.linear.x * scale
            vy = command.linear.y * scale
            wz = command.angular.z * scale
            if trajectory_is_safe(collision_points, vx, vy, wz):
                safe = Twist()
                safe.linear.x = vx
                safe.linear.y = vy
                safe.angular.z = wz
                self.output.publish(safe)
                self.last_output_nonzero = True
                if self.blocked_count:
                    self.get_logger().info(
                        f"Safety path clear after {self.blocked_count} blocked commands"
                    )
                    self.blocked_count = 0
                return

        self.blocked_count += 1
        if self.blocked_count == 1 or self.blocked_count % 20 == 0:
            self.get_logger().warning(
                f"Blocked predicted footprint collision (count={self.blocked_count})"
            )
        self._publish_zero()

    def _watchdog(self):
        if (
            self.last_output_nonzero
            and time.monotonic() - self.last_command_monotonic > 0.20
        ):
            self._publish_zero()


def main():
    rclpy.init()
    node = CmdVelSafetyFilter()
    try:
        rclpy.spin(node)
    finally:
        node.output.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


def self_test():
    assert trajectory_is_safe([(0.70, 0.0)], 0.18, 0.0, 0.0)
    assert not trajectory_is_safe([(0.35, 0.0)], 0.18, 0.0, 0.0)
    assert trajectory_is_safe([(0.0, 0.21)], 0.0, 0.0, 0.0)
    assert not trajectory_is_safe([(0.0, 0.16)], 0.0, 0.0, 0.0)
    assert not trajectory_is_safe([(0.30, 0.17)], 0.0, 0.0, 0.5)
    assert not trajectory_is_safe([(-0.30, 0.0)], -0.10, 0.0, 0.0)
    print("safety geometry self-test: PASS")


if __name__ == "__main__":
    if "--self-test" in sys.argv:
        self_test()
    else:
        main()
