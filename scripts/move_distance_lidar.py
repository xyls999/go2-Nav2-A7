#!/usr/bin/env python3
"""Move a short distance using LiDAR-derived /odom feedback.

The Unitree Sport API accepts a velocity command, not a distance.  This tool
therefore keeps publishing a bounded velocity and stops only after the
LiDAR-derived body pose confirms the requested projection was travelled.  It
publishes through /cmd_vel_nav so the normal obstacle safety filter remains in
the loop.
"""

import argparse
import math
import time

import rclpy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def wrap_angle(value):
    return math.atan2(math.sin(value), math.cos(value))


class LidarDistanceMove:
    def __init__(self):
        self.node = rclpy.create_node("move_distance_lidar")
        self.publisher = self.node.create_publisher(Twist, "/cmd_vel_nav", 10)
        self.cancel_client = self.node.create_client(
            CancelGoal, "/navigate_to_pose/_action/cancel_goal"
        )
        self.pose = None
        self.last_pose_time = 0.0
        self.last_output = None
        self.last_output_time = 0.0
        self.node.create_subscription(Odometry, "/odom", self._pose_cb, 10)
        self.node.create_subscription(Twist, "/cmd_vel", self._output_cb, 10)

    def _pose_cb(self, message):
        pose = message.pose.pose
        self.pose = (pose.position.x, pose.position.y, yaw_from_quaternion(pose.orientation))
        self.last_pose_time = time.monotonic()

    def _output_cb(self, message):
        self.last_output = (message.linear.x, message.linear.y, message.angular.z)
        self.last_output_time = time.monotonic()

    def spin_once(self, timeout=0.05):
        rclpy.spin_once(self.node, timeout_sec=timeout)

    def publish(self, x=0.0, wz=0.0):
        command = Twist()
        command.linear.x = x
        command.angular.z = wz
        self.publisher.publish(command)

    def stop(self):
        for _ in range(5):
            self.publish()
            self.spin_once(0.02)

    def cancel_navigation(self):
        """Cancel every active NavigateToPose goal before taking cmd ownership."""
        if not self.cancel_client.wait_for_service(timeout_sec=2.0):
            raise RuntimeError("Nav2 cancel service unavailable")
        request = CancelGoal.Request()  # zero UUID + zero timestamp means all goals
        future = self.cancel_client.call_async(request)
        deadline = time.monotonic() + 2.0
        while not future.done() and time.monotonic() < deadline:
            self.spin_once(0.05)
        if not future.done():
            raise RuntimeError("Nav2 cancel request timed out")
        response = future.result()
        # ERROR_REJECTED is normal when no navigation goal is active.
        if response.return_code not in (
            CancelGoal.Response.ERROR_NONE,
            CancelGoal.Response.ERROR_REJECTED,
        ):
            raise RuntimeError(f"Nav2 cancel failed: return_code={response.return_code}")
        return len(response.goals_canceling)

    def run(self, distance, speed, heading_kp, max_time):
        canceled_goals = self.cancel_navigation()
        self.stop()
        time.sleep(0.20)
        deadline = time.monotonic() + 3.0
        while self.pose is None and time.monotonic() < deadline:
            self.spin_once()
        if self.pose is None:
            raise RuntimeError("no corrected LiDAR-derived /odom pose received")

        start_x, start_y, start_yaw = self.pose
        direction = 1.0 if distance >= 0.0 else -1.0
        target = abs(distance)
        speed = min(max(abs(speed), 0.02), 0.15)
        deadline = time.monotonic() + max(1.0, max_time)
        progress_checkpoint = 0.0
        checkpoint_time = time.monotonic()
        zero_output_since = None
        try:
            while time.monotonic() < deadline:
                self.spin_once(0.04)
                if self.pose is None or time.monotonic() - self.last_pose_time > 0.30:
                    raise RuntimeError("LiDAR-derived pose became stale; stopped")
                x, y, yaw = self.pose
                dx = x - start_x
                dy = y - start_y
                progress = direction * (math.cos(start_yaw) * dx + math.sin(start_yaw) * dy)
                lateral = -math.sin(start_yaw) * dx + math.cos(start_yaw) * dy
                if progress >= target:
                    return {
                        "status": "reached",
                        "distance_m": progress,
                        "lateral_error_m": lateral,
                        "canceled_nav_goals": canceled_goals,
                    }

                now = time.monotonic()
                if now - checkpoint_time >= 1.0:
                    if progress - progress_checkpoint < 0.005:
                        raise RuntimeError(
                            "less than 5 mm LiDAR-confirmed progress in 1 s; stopped"
                        )
                    progress_checkpoint = progress
                    checkpoint_time = now

                output_is_zero = (
                    self.last_output is not None
                    and abs(self.last_output[0]) < 1.0e-4
                    and abs(self.last_output[1]) < 1.0e-4
                    and abs(self.last_output[2]) < 1.0e-4
                )
                if output_is_zero:
                    zero_output_since = zero_output_since or now
                else:
                    zero_output_since = None
                if zero_output_since is not None and now - zero_output_since > 0.5:
                    raise RuntimeError(
                        "safety filter held output at zero for 0.5 s; stopped"
                    )

                heading_error = wrap_angle(yaw - start_yaw)
                wz = max(-0.20, min(0.20, -heading_kp * heading_error))
                self.publish(direction * speed, wz)
            raise RuntimeError("distance target timeout; no distance is assumed from SDK timing")
        finally:
            self.stop()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("distance", type=float, help="signed forward distance in metres")
    parser.add_argument("--speed", type=float, default=0.08)
    parser.add_argument("--heading-kp", type=float, default=0.8)
    parser.add_argument("--max-time", type=float, default=12.0)
    args = parser.parse_args()
    rclpy.init()
    mover = LidarDistanceMove()
    try:
        result = mover.run(args.distance, args.speed, args.heading_kp, args.max_time)
        print(result, flush=True)
    finally:
        mover.node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
