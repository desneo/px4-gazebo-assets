#!/usr/bin/env python3
"""两轴机械限位与手动速度回环检查。"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import socket
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from common import protocol as proto  # noqa: E402

from gz.msgs10.stringmsg_pb2 import StringMsg  # noqa: E402
from gz.transport13 import Node  # noqa: E402


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--control-port", type=int, default=8001)
    args = parser.parse_args()
    tx = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    tx.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    tx.settimeout(3.0)
    tx.connect((args.host, args.control_port))
    latest = {}
    running = True
    node = Node()

    def on_telemetry(msg):
        try:
            latest.update(json.loads(msg.data))
        except ValueError:
            pass

    node.subscribe(StringMsg, "/aisheng_d65/telemetry", on_telemetry)

    def send(command: int, **kwargs):
        tx.sendall(proto.make_control(command, **kwargs))

    def joint():
        data = latest.get("joints_deg", {})
        try:
            return float(data["yaw"]["pos"]), float(data["pitch"]["pos"])
        except (KeyError, TypeError, ValueError):
            return None

    def drive(yaw: int, pitch: int, seconds: float):
        end = time.monotonic() + seconds
        peak_yaw = 0.0
        peak_pitch = 0.0
        while time.monotonic() < end:
            send(proto.CMD_FRAME_MOVE, p1=yaw, p2=pitch)
            data = latest.get("joints_deg", {})
            try:
                peak_yaw = max(peak_yaw, abs(float(data["yaw"]["vel"])))
                peak_pitch = max(peak_pitch, abs(float(data["pitch"]["vel"])))
            except (KeyError, TypeError, ValueError):
                pass
            time.sleep(0.065)
        for _ in range(3):
            send(proto.CMD_FRAME_MOVE, p1=0, p2=0)
            time.sleep(0.065)
        time.sleep(0.4)
        return peak_yaw, peak_pitch

    send(proto.CMD_FRAME_UNLOCK)
    time.sleep(0.3)
    send(proto.CMD_RECENTER)
    time.sleep(1.0)
    results = {}
    peaks = {}
    # 0xB1 参数 ±100 对应 ±10.0°/s；驱动至 D65 机械限位（yaw ±110°、pitch -85°～+25°）并校验峰值。
    peaks["yaw+"] = drive(100, 0, 12.5)
    results["yaw+"] = joint()
    send(proto.CMD_RECENTER)
    time.sleep(2.5)
    peaks["yaw-"] = drive(-100, 0, 12.5)
    results["yaw-"] = joint()
    send(proto.CMD_RECENTER)
    time.sleep(2.5)
    peaks["pitch+"] = drive(0, 100, 3.5)
    results["pitch+"] = joint()
    peaks["pitch-"] = drive(0, -100, 12.5)
    results["pitch-"] = joint()
    print("angles", results)
    print("peaks", peaks)
    ok = True
    for value in results.values():
        if value is None:
            ok = False
        elif not (-110.5 <= value[0] <= 110.5 and -85.5 <= value[1] <= 25.5):
            ok = False
    if (results["yaw+"] is None or results["yaw+"][0] < 105.0
            or results["yaw-"] is None or results["yaw-"][0] > -105.0
            or results["pitch+"] is None or results["pitch+"][1] < 22.0
            or results["pitch-"] is None or results["pitch-"][1] > -82.0):
        ok = False
    for yaw_peak, pitch_peak in peaks.values():
        if yaw_peak > 11.5 or pitch_peak > 11.5:
            ok = False
    if max(p[0] for p in peaks.values()) < 7.5 or max(p[1] for p in peaks.values()) < 7.5:
        ok = False
    print("框架限位/框架转速检查通过" if ok else "框架限位/框架转速检查失败")
    send(proto.CMD_RECENTER)
    time.sleep(0.5)
    send(proto.CMD_FRAME_LOCK)
    running = False
    tx.close()
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
