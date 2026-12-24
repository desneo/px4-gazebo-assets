#!/usr/bin/env python3
"""HF-2603 二进制 TCP 通信、识别开关、锁定与归中闭环自检脚本。"""
from __future__ import annotations

import argparse
from pathlib import Path
import socket
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from common import protocol as proto  # noqa: E402


def recv_telemetry(sock: socket.socket, parser: proto.FrameStreamParser, timeout_s: float = 2.0):
    deadline = time.monotonic() + timeout_s
    latest = None
    while time.monotonic() < deadline:
        try:
            chunk = sock.recv(4096)
        except socket.timeout:
            continue
        if not chunk:
            break
        frames = parser.feed(chunk)
        if frames:
            latest = frames[-1][0]
            return latest
    return latest


def send_cmd(sock: socket.socket, cmd: int, seq: int) -> None:
    sock.sendall(proto.encode_control(proto.ControlFrame(command=cmd, frame_count=seq)))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--control-port", type=int, default=8001)
    args = parser.parse_args(argv)

    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.settimeout(0.5)
    sock.connect((args.host, args.control_port))
    stream = proto.telemetry_stream_parser()
    try:
        t0 = recv_telemetry(sock, stream, 3.0)
        if t0 is None:
            print("FAIL: 未收到初始 32 字节状态反馈帧", file=sys.stderr)
            return 1
        assert t0.recognition_enabled, "上电默认识别应为开启"
        print(f"初始遥测：status=0x{t0.status:02X} yaw={t0.yaw_deg:+.2f}° pitch={t0.pitch_deg:+.2f}°")

        # 识别关 -> 识别开
        send_cmd(sock, proto.CMD_RECOG_OFF, 1)
        time.sleep(0.35)
        t1 = recv_telemetry(sock, stream, 2.0)
        assert t1 is not None and not t1.recognition_enabled, "识别关未生效"
        send_cmd(sock, proto.CMD_RECOG_ON, 2)
        time.sleep(0.35)
        t2 = recv_telemetry(sock, stream, 2.0)
        assert t2 is not None and t2.recognition_enabled, "识别开未生效"

        # 锁定目标 -> 解除锁定 -> 归中
        send_cmd(sock, proto.CMD_LOCK_TARGET, 3)
        time.sleep(0.8)
        t3 = recv_telemetry(sock, stream, 2.0)
        assert t3 is not None and t3.tracking_state and t3.tracking_valid, f"锁定目标失败：{t3}"
        print(f"锁定有效：gate={t3.tracking_gate_w}x{t3.tracking_gate_h} "
              f"mis=({t3.yaw_misalignment_deg:+.2f},{t3.pitch_misalignment_deg:+.2f})°")

        send_cmd(sock, proto.CMD_UNLOCK, 4)
        time.sleep(0.35)
        t4 = recv_telemetry(sock, stream, 2.0)
        assert t4 is not None and not t4.tracking_state, "解除锁定未生效"

        send_cmd(sock, proto.CMD_RECENTER, 5)
        time.sleep(1.0)
        t5 = recv_telemetry(sock, stream, 2.0)
        assert t5 is not None and abs(t5.yaw_deg) < 0.5 and abs(t5.pitch_deg) < 0.5, f"归中未到位：{t5}"
        print(f"PASS: HF-2603 闭环检查通过（归中后 yaw={t5.yaw_deg:+.2f}° pitch={t5.pitch_deg:+.2f}°）")
        return 0
    finally:
        sock.close()


if __name__ == "__main__":
    raise SystemExit(main())
