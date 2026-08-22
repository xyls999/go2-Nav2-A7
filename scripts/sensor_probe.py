#!/usr/bin/env python3
import sys
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry


class Probe(Node):
    def __init__(self, topic, kind):
        super().__init__('lhy_sensor_probe')
        self.seen = False
        msg_type = PointCloud2 if kind == 'cloud' else Odometry if kind == 'odom' else LaserScan
        self.sub = self.create_subscription(msg_type, topic, self.cb, 10)

    def cb(self, _msg):
        self.seen = True


def main():
    if len(sys.argv) != 3 or sys.argv[2] not in ('cloud', 'odom', 'scan'):
        return 2
    rclpy.init()
    node = Probe(sys.argv[1], sys.argv[2])
    end = time.monotonic() + 6.0
    while rclpy.ok() and time.monotonic() < end and not node.seen:
        rclpy.spin_once(node, timeout_sec=0.25)
    ok = node.seen
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
