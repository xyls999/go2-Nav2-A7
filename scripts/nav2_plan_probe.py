#!/usr/bin/env python3
"""Request Nav2 global paths without executing any robot motion."""

import argparse
import json
import math
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient
from rclpy.node import Node


STATUS_NAMES = {
    GoalStatus.STATUS_UNKNOWN: "unknown",
    GoalStatus.STATUS_ACCEPTED: "accepted",
    GoalStatus.STATUS_EXECUTING: "executing",
    GoalStatus.STATUS_CANCELING: "canceling",
    GoalStatus.STATUS_SUCCEEDED: "succeeded",
    GoalStatus.STATUS_CANCELED: "canceled",
    GoalStatus.STATUS_ABORTED: "aborted",
}


class PlanProbe(Node):
    def __init__(self):
        super().__init__("lhy_new_nav2_plan_probe")
        self.client = ActionClient(self, ComputePathToPose, "/compute_path_to_pose")

    def plan(self, x, y, timeout):
        goal = ComputePathToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.w = 1.0
        sent = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, sent, timeout_sec=timeout)
        if not sent.done() or sent.result() is None:
            return {"goal": [x, y], "status": "send_timeout"}
        handle = sent.result()
        if not handle.accepted:
            return {"goal": [x, y], "status": "rejected"}
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=timeout)
        if not result_future.done() or result_future.result() is None:
            return {"goal": [x, y], "status": "result_timeout"}
        wrapped = result_future.result()
        poses = wrapped.result.path.poses
        length = 0.0
        for first, second in zip(poses, poses[1:]):
            length += math.hypot(
                second.pose.position.x - first.pose.position.x,
                second.pose.position.y - first.pose.position.y,
            )
        return {
            "goal": [x, y],
            "status": STATUS_NAMES.get(wrapped.status, str(wrapped.status)),
            "poses": len(poses),
            "first": (
                [poses[0].pose.position.x, poses[0].pose.position.y]
                if poses else None
            ),
            "last": (
                [poses[-1].pose.position.x, poses[-1].pose.position.y]
                if poses else None
            ),
            "path_length_m": round(length, 3),
            "planning_time_s": round(
                wrapped.result.planning_time.sec
                + wrapped.result.planning_time.nanosec / 1e9,
                6,
            ),
        }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--timeout", type=float, default=8.0)
    parser.add_argument("--output")
    parser.add_argument(
        "--goals",
        nargs="*",
        default=["0.30,0.00", "0.50,0.00", "-1.00,0.00", "0.00,1.00", "1.00,1.00", "0.00,-1.00"],
    )
    args = parser.parse_args()
    goals = [tuple(float(value) for value in item.split(",", 1)) for item in args.goals]
    rclpy.init()
    node = PlanProbe()
    if not node.client.wait_for_server(timeout_sec=args.timeout):
        raise RuntimeError("/compute_path_to_pose action server unavailable")
    results = [node.plan(x, y, args.timeout) for x, y in goals]
    result = {
        "motion_commands_sent": False,
        "goals": results,
        "successes": sum(item["status"] == "succeeded" for item in results),
    }
    print("RESULT_JSON=" + json.dumps(result), flush=True)
    if args.output:
        path = Path(args.output)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(result, indent=2), encoding="utf-8")
    node.client.destroy()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
