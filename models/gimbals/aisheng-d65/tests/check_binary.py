#!/usr/bin/env python3
"""二进制 TCP 网关回环检查。

前置：预览世界和 gateway/main.py 已启动，作为 TCP 客户端主动连接 8001 端口收发帧。
"""
from __future__ import annotations

import argparse
from pathlib import Path
import socket
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from common import protocol as proto  # noqa: E402


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--control-port", type=int, default=8001)
    parser.add_argument("--duration", type=float, default=5.0)
    args = parser.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    sock.settimeout(3.0)
    sock.connect((args.host, args.control_port))
    sock.settimeout(0.5)
    parser_stream = proto.telemetry_stream_parser()

    def send(command: int, **kwargs) -> None:
        sock.sendall(proto.make_control(command, **kwargs))

    print("解锁……")
    send(proto.CMD_FRAME_UNLOCK)
    time.sleep(0.5)
    print("指定角度 yaw=95°, pitch=-40°（验证 D65 大方位范围）……")
    send(proto.CMD_SPECIFIED_ANGLE, p1=9500, p2=-4000)
    time.sleep(3.5)
    print("归中……")
    send(proto.CMD_RECENTER)
    time.sleep(2.5)
    print("手动 yaw +5°/s，持续 1 s……")
    end = time.monotonic() + 1.0
    while time.monotonic() < end:
        send(proto.CMD_FRAME_MOVE, p1=50, p2=0)
        time.sleep(0.065)
    time.sleep(0.6)

    # 清空命令阶段积压的遥测，避免把旧包计入速率。
    sock.settimeout(0.0)
    while True:
        try:
            if not sock.recv(4096):
                break
        except BlockingIOError:
            break
        except OSError:
            break
    parser_stream.clear()
    sock.settimeout(0.5)

    start = time.monotonic()
    count = 0
    last = None
    while time.monotonic() - start < args.duration:
        try:
            chunk = sock.recv(4096)
        except socket.timeout:
            continue
        if not chunk:
            break
        for frame, _raw in parser_stream.feed(chunk):
            count += 1
            last = frame
    elapsed = time.monotonic() - start
    print(f"遥测 {count} 帧 / {elapsed:.2f}s = {count/elapsed:.1f} Hz，"
          f"同步/校验错误 {parser_stream.errors}")
    if last:
        servo = (last.status_control >> 5) & 0x7
        print(f"最后遥测：yaw={last.yaw_deg:.2f}° pitch={last.pitch_deg:.2f}° "
              f"servo={servo:03b} tracking={last.work_state & 1} "
              f"lens={proto.telemetry_lens(last)} "
              f"gate=({last.gate_x},{last.gate_y},{last.gate_w},{last.gate_h}) "
              f"timestamp={last.timestamp_ms}")
    sock.close()


if __name__ == "__main__":
    main()
