#!/usr/bin/env python3
"""Publish a display-only nominal Go2 stand pose for robot_state_publisher."""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


LEG_PREFIXES = ("FL", "FR", "RL", "RR")


class Go2VisualJointState(Node):
    def __init__(self):
        super().__init__("go2_visual_joint_state")
        self.publisher = self.create_publisher(JointState, "/joint_states", 10)
        self.timer = self.create_timer(0.1, self.publish_stand_pose)

    def publish_stand_pose(self):
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        for prefix in LEG_PREFIXES:
            message.name.extend(
                [
                    f"{prefix}_hip_joint",
                    f"{prefix}_thigh_joint",
                    f"{prefix}_calf_joint",
                ]
            )
            message.position.extend([0.0, 0.9, -1.8])
        self.publisher.publish(message)


def main():
    rclpy.init()
    node = Go2VisualJointState()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
