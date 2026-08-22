#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""雷达精配初始位姿: 用当前 LaserScan 对地图距离场做 2 级暴力精配,
把修正后的位姿发布到 /initialpose 让 AMCL 重新初始化 (对齐 RViz 地图与雷达扫描)。

用法: python3 scripts/refine_initial_pose.py [--loop] [--interval 3]
--loop: 周期重复精配并发布 (狗移动/雷达更新时持续对齐)
"""
import argparse
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from nav2_msgs.srv import ClearEntireCostmap
from sensor_msgs.msg import LaserScan
import yaml

BASE = Path("/home/unitree/lhy-new")
MAP_YAML = BASE / "maps/map_2.yaml"
POSE_FILE = BASE / "state/last_amcl_pose.json"
SCAN_TOPIC_CANDIDATES = ["/scan", "/utlidar/scan", "/scan_filtered", "/front/scan"]
INIT_TOPIC = "/initialpose"


def normalize_angle(a):
    while a > math.pi: a -= 2 * math.pi
    while a < -math.pi: a += 2 * math.pi
    return a


def load_map_meta():
    with open(MAP_YAML, "r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    img_path = Path(cfg["image"])
    if not img_path.is_absolute():
        img_path = MAP_YAML.parent / img_path
    meta = {"image": str(img_path), "resolution": float(cfg["resolution"]),
            "origin": [float(cfg["origin"][0]), float(cfg["origin"][1])]}
    img = cv2.imread(str(img_path), cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise RuntimeError("cannot read map image: " + str(img_path))
    meta["height"], meta["width"] = img.shape[:2]
    return meta


def load_distance_map():
    meta = load_map_meta()
    img = cv2.imread(meta["image"], cv2.IMREAD_GRAYSCALE)
    occupied = img < 100
    free = np.where(occupied, 0, 255).astype(np.uint8)
    dist_map = cv2.distanceTransform(free, cv2.DIST_L2, 3) * meta["resolution"]
    return meta, dist_map


def score_scan_pose(points, pose, meta, dist_map):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    wx = x + points[:, 0] * c - points[:, 1] * s
    wy = y + points[:, 0] * s + points[:, 1] * c
    cols = np.rint((wx - meta["origin"][0]) / meta["resolution"]).astype(int)
    rows = np.rint(meta["height"] - (wy - meta["origin"][1]) / meta["resolution"]).astype(int)
    inside = (cols >= 0) & (cols < meta["width"]) & (rows >= 0) & (rows < meta["height"])
    if int(np.count_nonzero(inside)) < 12:
        return float("inf")
    dists = np.clip(dist_map[rows[inside], cols[inside]], 0.0, 1.0)
    return float(np.mean(dists) + 0.4 * (1.0 - float(np.mean(inside))))


def refine(initial_pose, points, meta, dist_map):
    base = (float(initial_pose["x"]), float(initial_pose["y"]), float(initial_pose.get("yaw", 0.0)))
    best_pose, best_score = base, score_scan_pose(points, base, meta, dist_map)
    for dx in np.arange(-0.25, 0.2501, 0.05):
        for dy in np.arange(-0.25, 0.2501, 0.05):
            for dyaw in np.deg2rad(np.arange(-10.0, 10.01, 2.0)):
                pose = (base[0] + float(dx), base[1] + float(dy), normalize_angle(base[2] + float(dyaw)))
                s = score_scan_pose(points, pose, meta, dist_map)
                if s < best_score:
                    best_score, best_pose = s, pose
    bx, by, byaw = best_pose
    for dx in np.arange(-0.06, 0.0601, 0.02):
        for dy in np.arange(-0.06, 0.0601, 0.02):
            for dyaw in np.deg2rad(np.arange(-3.0, 3.01, 1.0)):
                pose = (bx + float(dx), by + float(dy), normalize_angle(byaw + float(dyaw)))
                s = score_scan_pose(points, pose, meta, dist_map)
                if s < best_score:
                    best_score, best_pose = s, pose
    return {"x": float(best_pose[0]), "y": float(best_pose[1]), "yaw": float(best_pose[2])}, float(best_score)


class LidarRefiner(Node):
    def __init__(self):
        super().__init__("lidar_refine_initial")
        self.scan = None
        self.odom = None
        self.bad_cycles = 0
        self.last_recovery = 0.0
        self.started = time.monotonic()
        self.sub = self.create_subscription(LaserScan, SCAN_TOPIC_CANDIDATES[0], self.scan_cb, 5)
        self.odom_sub = self.create_subscription(Odometry, "/odom", self.odom_cb, 10)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, INIT_TOPIC, 10)
        self.clear_client = self.create_client(
            ClearEntireCostmap, "/local_costmap/clear_entirely_local_costmap"
        )
        self.meta, self.dist_map = load_distance_map()

    def scan_cb(self, m):
        self.scan = m

    def odom_cb(self, m):
        self.odom = m

    def stationary(self):
        if self.odom is None:
            return False
        twist = self.odom.twist.twist
        return (math.hypot(twist.linear.x, twist.linear.y) < 0.015 and
                abs(twist.angular.z) < 0.04)

    def clear_local_costmap(self):
        if not self.clear_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warning("local costmap clear service unavailable")
            return
        future = self.clear_client.call_async(ClearEntireCostmap.Request())
        deadline = time.monotonic() + 3.0
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_scan(self, timeout=4.0):
        deadline = time.time() + timeout
        while self.scan is None and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
        return self.scan

    def scan_points(self):
        m = self.scan
        ranges = np.asarray(m.ranges, dtype=float)
        angles = float(m.angle_min) + np.arange(ranges.size, dtype=float) * float(m.angle_increment)
        rmin = max(0.05, float(m.range_min or 0.05))
        rmax = min(float(m.range_max or 8.0), 8.0)
        mask = np.isfinite(ranges) & (ranges >= rmin) & (ranges <= rmax)
        ranges, angles = ranges[mask], angles[mask]
        if ranges.size > 720:
            step = int(math.ceil(ranges.size / 720.0))
            ranges, angles = ranges[::step], angles[::step]
        if ranges.size < 30:
            return None
        # /scan is expressed at the physical lidar. Convert endpoints to the
        # base_link origin before scoring a base pose against the map.
        return np.column_stack((0.22 + ranges * np.cos(angles), ranges * np.sin(angles)))

    def publish_pose(self, pose):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.pose.pose.position.x = pose["x"]
        msg.pose.pose.position.y = pose["y"]
        msg.pose.pose.position.z = 0.0
        qz = math.sin(pose["yaw"] / 2.0)
        qw = math.cos(pose["yaw"] / 2.0)
        msg.pose.pose.orientation.x = 0.0
        msg.pose.pose.orientation.y = 0.0
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.pose.covariance[0] = 0.05
        msg.pose.covariance[7] = 0.05
        msg.pose.covariance[35] = 0.1
        self.pub.publish(msg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--loop", action="store_true", help="周期重复精配并发布")
    parser.add_argument("--interval", type=float, default=3.0, help="循环间隔秒")
    parser.add_argument("--once", action="store_true", help="只精配一次(默认)")
    args = parser.parse_args()

    rclpy.init()
    node = LidarRefiner()
    print("lidar_refine: waiting LaserScan...", flush=True)
    if node.wait_scan() is None:
        print("ERROR: no LaserScan received", file=sys.stderr)
        rclpy.shutdown()
        sys.exit(1)
    meta, dist_map = node.meta, node.dist_map

    def one_pass():
        if time.monotonic() - node.started < 20.0:
            print("scan-map guard: startup grace", flush=True)
            return
        pts = node.scan_points()
        if pts is None:
            print("skip: too few scan points", flush=True)
            return
        import json
        with open(POSE_FILE, "r", encoding="utf-8") as f:
            saved = json.load(f)
        qx, qy, qz, qw = saved["orientation"]
        initial = {
            "x": saved["position"][0], "y": saved["position"][1],
            "yaw": math.atan2(2.0 * (qw * qz + qx * qy),
                               1.0 - 2.0 * (qy * qy + qz * qz)),
        }
        pose, score = refine(initial, pts, meta, dist_map)
        initial_score = score_scan_pose(pts, (initial["x"], initial["y"], initial["yaw"]), meta, dist_map)
        shift = math.hypot(pose["x"] - float(initial["x"]), pose["y"] - float(initial["y"]))
        dyaw = normalize_angle(pose["yaw"] - float(initial.get("yaw", 0.0)))
        confident = (score < 0.12 and score < initial_score * 0.60 and
                     shift <= 0.28 and abs(dyaw) <= math.radians(11.0))
        if initial_score <= 0.16 or not node.stationary():
            node.bad_cycles = 0
            print("scan-map guard: score=%.4f stationary=%s OK/no action"
                  % (initial_score, node.stationary()), flush=True)
            return
        node.bad_cycles += 1
        if node.bad_cycles < 3 or time.monotonic() - node.last_recovery < 15.0:
            print("scan-map guard: mismatch score=%.4f cycle=%d/3"
                  % (initial_score, node.bad_cycles), flush=True)
            return
        if confident:
            node.publish_pose(pose)
            time.sleep(0.4)
        node.clear_local_costmap()
        node.last_recovery = time.monotonic()
        node.bad_cycles = 0
        print("refined: (%.3f, %.3f, %.3f) score=%.4f initial=%.4f shift=%.3fm dyaw=%.1fdeg published=%s cleared=true"
              % (pose["x"], pose["y"], pose["yaw"], score, initial_score, shift,
                 math.degrees(dyaw), confident), flush=True)

    one_pass()
    if args.loop:
        next_pass = time.monotonic() + args.interval
        while True:
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.monotonic() >= next_pass:
                one_pass()
                next_pass = time.monotonic() + args.interval
    rclpy.shutdown()


if __name__ == "__main__":
    main()
