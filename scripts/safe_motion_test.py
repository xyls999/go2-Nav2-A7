#!/usr/bin/env python3
"""Guarded, short Go2 motion-interface test with an unconditional final stop."""

import argparse
import asyncio
import json
import math
from pathlib import Path
import sys
import time


PROJECT = Path("/home/unitree/lhy-new")
sys.path.insert(0, str(PROJECT / "go2_webrtc_connect"))

from go2_webrtc_driver.constants import RTC_TOPIC, SPORT_CMD
from go2_webrtc_driver.webrtc_driver import (
    Go2WebRTCConnection,
    WebRTCConnectionMethod,
)


class State:
    def __init__(self):
        self.count = 0
        self.received_at = 0.0
        self.position = None
        self.velocity = None
        self.yaw_speed = None
        self.mode = None
        self.gait_type = None
        self.body_height = None
        self.imu_state = None
        self.foot_force = None

    def callback(self, message):
        data = message.get("data") if isinstance(message, dict) else None
        if not isinstance(data, dict):
            return
        self.count += 1
        self.received_at = time.monotonic()
        self.position = data.get("position")
        self.velocity = data.get("velocity")
        self.yaw_speed = data.get("yaw_speed")
        self.mode = data.get("mode")
        self.gait_type = data.get("gait_type")
        self.body_height = data.get("body_height")
        self.imu_state = data.get("imu_state")
        self.foot_force = data.get("foot_force")

    def snapshot(self):
        return {
            "count": self.count,
            "age_s": round(time.monotonic() - self.received_at, 3),
            "position": self.position,
            "velocity": self.velocity,
            "yaw_speed": self.yaw_speed,
            "mode": self.mode,
            "gait_type": self.gait_type,
            "body_height": self.body_height,
            "imu_state": self.imu_state,
            "foot_force": self.foot_force,
        }


async def command(connection, x=0.0, y=0.0, z=0.0):
    return await connection.datachannel.pub_sub.publish_request_new(
        RTC_TOPIC["SPORT_MOD"],
        {"api_id": SPORT_CMD["Move"], "parameter": {"x": x, "y": y, "z": z}},
    )


async def stop(connection):
    for _ in range(3):
        try:
            await asyncio.wait_for(command(connection), timeout=1.0)
        except Exception:
            pass
        await asyncio.sleep(0.05)


async def motion_segment(connection, state, speed, duration):
    started = time.monotonic()
    sent = 0
    while time.monotonic() - started < duration:
        if time.monotonic() - state.received_at > 0.5:
            raise RuntimeError("sport-state feedback became stale during motion")
        await asyncio.wait_for(command(connection, x=speed), timeout=1.0)
        sent += 1
        await asyncio.sleep(0.08)
    await stop(connection)
    return sent


def planar_distance(a, b):
    if not a or not b:
        return None
    return math.hypot(float(b[0]) - float(a[0]), float(b[1]) - float(a[1]))


async def run(ip, execute, speed, duration):
    state = State()
    result = {"ip": ip, "execute": execute, "speed": speed, "duration": duration}
    connection = Go2WebRTCConnection(WebRTCConnectionMethod.LocalSTA, ip=ip)
    try:
        await asyncio.wait_for(connection.connect(), timeout=20)
        connection.datachannel.pub_sub.subscribe(
            RTC_TOPIC["LF_SPORT_MOD_STATE"], state.callback
        )
        deadline = time.monotonic() + 5
        while state.count < 20 and time.monotonic() < deadline:
            await asyncio.sleep(0.1)
        if state.count < 20 or time.monotonic() - state.received_at > 0.5:
            raise RuntimeError("fresh sport-state feedback not available")

        mode_response = await asyncio.wait_for(
            connection.datachannel.pub_sub.publish_request_new(
                RTC_TOPIC["MOTION_SWITCHER"], {"api_id": 1001}
            ),
            timeout=3,
        )
        mode_data = mode_response.get("data", {})
        status = mode_data.get("header", {}).get("status", {})
        if status.get("code") != 0:
            raise RuntimeError(f"motion-switcher query failed: {status}")
        switcher = json.loads(mode_data.get("data") or "{}")
        result["motion_switcher"] = switcher
        if switcher.get("name") != "normal":
            raise RuntimeError(
                f"refusing motion outside normal mode: {switcher.get('name')}"
            )

        await stop(connection)
        await asyncio.sleep(0.5)
        result["before"] = state.snapshot()
        if not execute:
            result["status"] = "stop-only"
            return result

        speed = max(-0.10, min(0.10, speed))
        duration = max(0.2, min(0.6, duration))
        start_position = list(state.position) if state.position else None
        result["forward_commands"] = await motion_segment(
            connection, state, abs(speed), duration
        )
        await asyncio.sleep(0.8)
        middle_position = list(state.position) if state.position else None
        result["middle"] = state.snapshot()
        result["backward_commands"] = await motion_segment(
            connection, state, -abs(speed), duration
        )
        await asyncio.sleep(0.8)
        end_position = list(state.position) if state.position else None
        result["after"] = state.snapshot()
        result["forward_distance_m"] = planar_distance(start_position, middle_position)
        result["return_offset_m"] = planar_distance(start_position, end_position)
        result["status"] = "executed-and-stopped"
        return result
    finally:
        try:
            await stop(connection)
        except Exception:
            pass
        try:
            await connection.disconnect()
        except Exception:
            pass


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--ip", default="192.168.123.161")
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--speed", type=float, default=0.08)
    parser.add_argument("--duration", type=float, default=0.5)
    parser.add_argument("--output")
    args = parser.parse_args()
    result = asyncio.run(run(args.ip, args.execute, args.speed, args.duration))
    print("RESULT_JSON=" + json.dumps(result, ensure_ascii=False), flush=True)
    if args.output:
        path = Path(args.output)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
