#!/usr/bin/env python3
"""Read-only Go2 WebRTC health check for lhy-new."""

import argparse
import asyncio
import json
import os
import sys
import time
from pathlib import Path


PROJECT = Path("/home/unitree/lhy-new")
sys.path.insert(0, str(PROJECT / "go2_webrtc_connect"))

from go2_webrtc_driver.constants import RTC_TOPIC
from go2_webrtc_driver.webrtc_driver import (
    Go2WebRTCConnection,
    WebRTCConnectionMethod,
)


def compact_state(payload):
    if not isinstance(payload, dict):
        return {"type": type(payload).__name__}
    imu = payload.get("imu_state") or {}
    bms = payload.get("bms_state") or {}
    motors = payload.get("motor_state") or []
    return {
        "keys": sorted(payload.keys()),
        "mode": payload.get("mode"),
        "gait_type": payload.get("gait_type"),
        "position": payload.get("position"),
        "velocity": payload.get("velocity"),
        "yaw_speed": payload.get("yaw_speed"),
        "range_obstacle": payload.get("range_obstacle"),
        "foot_force": payload.get("foot_force"),
        "imu_rpy": imu.get("rpy"),
        "battery_soc": bms.get("soc"),
        "battery_current": bms.get("current"),
        "power_v": payload.get("power_v"),
        "motor_count": len(motors),
        "motor_temperatures": [m.get("temperature") for m in motors[:12]],
        "motor_lost": [m.get("lost") for m in motors[:12]],
    }


async def run(ip, duration, decoder):
    counts = {"sport_state": 0, "low_state": 0, "lidar": 0, "lidar_pose": 0}
    last_seen = {key: None for key in counts}
    samples = {}
    lidar_points = 0
    connection = Go2WebRTCConnection(WebRTCConnectionMethod.LocalSTA, ip=ip)

    def mark(name, message):
        nonlocal lidar_points
        counts[name] += 1
        last_seen[name] = time.time()
        data = message.get("data") if isinstance(message, dict) else None
        if name in ("sport_state", "low_state"):
            samples[name] = compact_state(data)
        elif name == "lidar" and isinstance(data, dict):
            inner = data.get("data") if isinstance(data.get("data"), dict) else {}
            points = inner.get("points") or inner.get("positions") or []
            lidar_points = max(lidar_points, len(points) // 3 if points else 0)
            samples[name] = {
                "keys": sorted(data.keys()),
                "inner_keys": sorted(inner.keys()),
                "point_entries": len(points),
                "origin": data.get("origin"),
                "resolution": data.get("resolution"),
            }
        elif name == "lidar_pose":
            samples[name] = data

    started = time.time()
    try:
        print(f"CONNECT ip={ip}", flush=True)
        await asyncio.wait_for(connection.connect(), timeout=20)
        print("CONNECTED", flush=True)
        await connection.datachannel.disableTrafficSaving(True)
        connection.datachannel.set_decoder(decoder_type=decoder)
        connection.datachannel.pub_sub.subscribe(
            RTC_TOPIC["LF_SPORT_MOD_STATE"], lambda msg: mark("sport_state", msg)
        )
        connection.datachannel.pub_sub.subscribe(
            RTC_TOPIC["LOW_STATE"], lambda msg: mark("low_state", msg)
        )
        connection.datachannel.pub_sub.subscribe(
            "rt/utlidar/robot_pose", lambda msg: mark("lidar_pose", msg)
        )
        connection.datachannel.pub_sub.subscribe(
            "rt/utlidar/voxel_map_compressed", lambda msg: mark("lidar", msg)
        )
        # Subscribe first, then force a clean lidar stream restart. Some Go2
        # firmware keeps the previous WebRTC session's switch state.
        connection.datachannel.pub_sub.publish_without_callback("rt/utlidar/switch", "off")
        await asyncio.sleep(0.5)
        connection.datachannel.pub_sub.publish_without_callback("rt/utlidar/switch", "on")

        deadline = time.time() + duration
        next_lidar_retry = time.time() + 5
        while time.time() < deadline:
            await asyncio.sleep(1)
            if counts["lidar"] == 0 and time.time() >= next_lidar_retry:
                connection.datachannel.pub_sub.publish_without_callback(
                    "rt/utlidar/switch", "on"
                )
                next_lidar_retry = time.time() + 5
            ages = {
                key: None if stamp is None else round(time.time() - stamp, 2)
                for key, stamp in last_seen.items()
            }
            print(f"COUNTS {counts} AGES {ages}", flush=True)
    finally:
        try:
            await connection.disconnect()
        except Exception as exc:
            print(f"DISCONNECT_WARNING {exc}", flush=True)

    result = {
        "ip": ip,
        "duration_s": round(time.time() - started, 2),
        "counts": counts,
        "last_seen_age_s": {
            key: None if stamp is None else round(time.time() - stamp, 2)
            for key, stamp in last_seen.items()
        },
        "max_lidar_points": lidar_points,
        "samples": samples,
    }
    print("RESULT_JSON=" + json.dumps(result, ensure_ascii=False), flush=True)
    required = (counts["sport_state"], counts["low_state"], counts["lidar"])
    return result, all(value > 0 for value in required)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--ip", default="192.168.123.161")
    parser.add_argument("--duration", type=int, default=20)
    parser.add_argument("--decoder", choices=("native", "libvoxel"), default="libvoxel")
    parser.add_argument("--output")
    args = parser.parse_args()
    result, ok = asyncio.run(run(args.ip, max(5, args.duration), args.decoder))
    if args.output:
        output = Path(args.output)
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    raise SystemExit(0 if ok else 2)


if __name__ == "__main__":
    main()
