#!/usr/bin/env python3
import time

import rclpy
from rclpy.node import Node
from unitree_api.msg import Request


rclpy.init()
node = Node("lhy_stand_up_once")
publisher = node.create_publisher(Request, "/api/sport/request", 10)
deadline = time.monotonic() + 3.0
while time.monotonic() < deadline and publisher.get_subscription_count() == 0:
    rclpy.spin_once(node, timeout_sec=0.1)
message = Request()
message.header.identity.id = 0
message.header.identity.api_id = 1004
publisher.publish(message)
rclpy.spin_once(node, timeout_sec=0.5)
print("StandUp api_id=1004 published; subscribers=%d" % publisher.get_subscription_count())
node.destroy_node()
rclpy.shutdown()
