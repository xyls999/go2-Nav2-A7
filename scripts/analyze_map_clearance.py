#!/usr/bin/env python3
"""Measure isolated occupied components and their clear gaps in a ROS map."""

import argparse
import json
import math

import cv2
import numpy as np


def bbox_gap(a, b, resolution):
    ax, ay, aw, ah, _ = a
    bx, by, bw, bh, _ = b
    dx = max(bx - (ax + aw), ax - (bx + bw), 0)
    dy = max(by - (ay + ah), ay - (by + bh), 0)
    return math.hypot(dx, dy) * resolution


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("map")
    parser.add_argument("--resolution", type=float, default=0.05)
    parser.add_argument("--min-area", type=int, default=8)
    parser.add_argument("--max-area", type=int, default=800)
    parser.add_argument("--annotated")
    parser.add_argument("--scale", type=int, default=1)
    args = parser.parse_args()

    image = cv2.imread(args.map, cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise SystemExit(f"cannot read map: {args.map}")

    occupied = (image < 50).astype(np.uint8)
    count, _, stats, centroids = cv2.connectedComponentsWithStats(occupied, 8)
    components = []
    for index in range(1, count):
        stat = stats[index].tolist()
        area = stat[cv2.CC_STAT_AREA]
        if args.min_area <= area <= args.max_area:
            x, y, width, height, _ = stat
            components.append(
                {
                    "id": index,
                    "bbox_px": [x, y, width, height],
                    "size_m": [round(width * args.resolution, 3), round(height * args.resolution, 3)],
                    "area_px": area,
                    "center_px": [round(float(value), 2) for value in centroids[index]],
                }
            )

    for component in components:
        nearest = []
        a = component["bbox_px"] + [component["area_px"]]
        for other in components:
            if other["id"] == component["id"]:
                continue
            b = other["bbox_px"] + [other["area_px"]]
            nearest.append((bbox_gap(a, b, args.resolution), other["id"]))
        component["nearest_gaps_m"] = [
            {"to": other_id, "gap": round(gap, 3)}
            for gap, other_id in sorted(nearest)[:4]
        ]

    if args.annotated:
        canvas = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
        for component in components:
            x, y, width, height = component["bbox_px"]
            cv2.rectangle(canvas, (x, y), (x + width, y + height), (0, 0, 255), 1)
            cv2.putText(
                canvas,
                str(component["id"]),
                (x, max(8, y - 2)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.3,
                (0, 0, 255),
                1,
            )
        if args.scale > 1:
            canvas = cv2.resize(
                canvas,
                None,
                fx=args.scale,
                fy=args.scale,
                interpolation=cv2.INTER_NEAREST,
            )
        cv2.imwrite(args.annotated, canvas)

    print(json.dumps({"shape": list(image.shape), "components": components}, indent=2))


if __name__ == "__main__":
    main()
