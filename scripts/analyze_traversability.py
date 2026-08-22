#!/usr/bin/env python3
"""Compare static-map connectivity at candidate global inflation radii."""

import argparse
import json

import cv2
import numpy as np


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("map")
    parser.add_argument("--resolution", type=float, default=0.05)
    parser.add_argument(
        "--radii", type=float, nargs="+", default=[0.16, 0.18, 0.22, 0.23, 0.45]
    )
    args = parser.parse_args()

    image = cv2.imread(args.map, cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise SystemExit(f"cannot read {args.map}")

    known_free = image >= 250
    non_obstacle = (image >= 50).astype(np.uint8)
    clearance_m = cv2.distanceTransform(
        non_obstacle, cv2.DIST_L2, cv2.DIST_MASK_PRECISE
    ) * args.resolution

    results = []
    for radius in args.radii:
        traversable = (known_free & (clearance_m >= radius)).astype(np.uint8)
        count, _, stats, _ = cv2.connectedComponentsWithStats(traversable, 8)
        component_sizes = sorted(
            (int(stats[index, cv2.CC_STAT_AREA]) for index in range(1, count)),
            reverse=True,
        )
        results.append(
            {
                "radius_m": radius,
                "traversable_cells": int(np.count_nonzero(traversable)),
                "components": count - 1,
                "largest_component_cells": component_sizes[0] if component_sizes else 0,
                "second_component_cells": component_sizes[1]
                if len(component_sizes) > 1
                else 0,
            }
        )

    print(json.dumps({"shape": list(image.shape), "results": results}, indent=2))


if __name__ == "__main__":
    main()
