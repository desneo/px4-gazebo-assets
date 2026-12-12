#!/usr/bin/env python3
"""检测(0x3F)/点选(0xB7)/框选(0xB8)/光标(0xE8)/自动锁定(0x3F+0x5F)/取消锁定(0x8E) TCP 回环检查。"""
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

    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    sock.settimeout(3.0)
    sock.connect((args.host, args.control_port))
    sock.settimeout(0.2)
    latest = {"binary": None, "plugin": None}
    lock = threading.Lock()
    running = True

    def tcp_reader():
        stream = proto.telemetry_stream_parser()
        while running:
            try:
                chunk = sock.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            if not chunk:
                break
            for frame, _raw in stream.feed(chunk):
                with lock:
                    latest["binary"] = frame

    node = Node()

    def on_plugin(msg):
        try:
            with lock:
                latest["plugin"] = json.loads(msg.data)
        except ValueError:
            pass

    node.subscribe(StringMsg, "/aisheng_d65/telemetry", on_plugin)
    threading.Thread(target=tcp_reader, daemon=True).start()

    def send(command: int, **kwargs):
        sock.sendall(proto.make_control(command, **kwargs))
        time.sleep(0.05)

    def wait_for(predicate, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with lock:
                b = latest["binary"]
                p = latest["plugin"]
            if b is not None and p is not None and predicate(b, p):
                return b, p
            time.sleep(0.05)
        return None, None

    ok = True
    b, p = wait_for(lambda b, _p: b is not None, 3)
    print("TCP建连无心跳即收遥测:", "ok" if b else "timeout")
    ok &= b is not None

    send(proto.CMD_FRAME_UNLOCK)
    b, p = wait_for(lambda b, _p: ((b.status_control >> 5) & 0x7) == 4 and b.self_test != 3, 3)
    print("unlock:", "ok" if b else "timeout")
    ok &= b is not None

    send(proto.CMD_RECENTER)
    wait_for(lambda b, _p: abs(b.yaw_deg) < 1.0 and abs(b.pitch_deg) < 1.0, 5)
    time.sleep(0.3)

    with lock:
        candidates = list((latest["plugin"] or {}).get("truth_candidates", []))
    print("candidates:", candidates)
    if not candidates:
        raise SystemExit("没有真值候选，无法测试锁定")
    target = candidates[0]
    cx, cy = target["center_px"]

    print(f"点选锁定 0xB7 {target['name']} center=({cx:.1f},{cy:.1f})")
    send(proto.CMD_POINT_LOCK, p1=int(round(cx)), p2=int(round(cy)))
    b, p = wait_for(lambda b, _p: bool(b.work_state & 1), 5)
    ok &= b is not None
    print(f"点选锁定: {'ok' if b else 'timeout'} "
          + (f"gate=({b.gate_x},{b.gate_y},{b.gate_w},{b.gate_h}) servo={(b.status_control>>5)&7:03b}" if b else ""))

    send(proto.CMD_CANCEL_LOCK)
    b, p = wait_for(lambda b, _p: not (b.work_state & 1), 3)
    print("取消锁定 0x8E:", "ok" if b else "timeout")
    ok &= b is not None

    # 框选锁定 0xB8 (p1/p2=中心, p3/p4=宽高)
    with lock:
        candidates = list((latest["plugin"] or {}).get("truth_candidates", []))
    cx, cy = candidates[0]["center_px"]
    send(proto.CMD_BOX_LOCK, p1=int(round(cx)), p2=int(round(cy)), p3=120, p4=100)
    b, p = wait_for(lambda b, _p: bool(b.work_state & 1), 5)
    ok &= b is not None
    print(f"框选锁定 0xB8: {'ok' if b else 'timeout'} "
          + (f"gate=({b.gate_x},{b.gate_y},{b.gate_w},{b.gate_h})" if b else ""))

    send(proto.CMD_CANCEL_LOCK)
    wait_for(lambda b, _p: not (b.work_state & 1), 3)

    # 自主识别 0x3F -> 自动锁定 0x5F -> 关闭自动 0xF5 -> 关闭识别 0xF3
    send(proto.CMD_AUTO_RECOGNITION_ON)
    b, p = wait_for(lambda b, _p: ((b.status_control2 >> 2) & 3) == 2 and b.autonomous == 1, 3)
    ok &= b is not None
    print(f"自主识别 0x3F: {'ok' if b else 'timeout'} "
          + (f"targets={[t.type for t in b.targets]}" if b else ""))

    send(proto.CMD_AUTO_LOCK_ON)
    b, p = wait_for(lambda b, _p: bool(b.work_state & 1) and ((b.status_control2 >> 2) & 3) == 3, 5)
    ok &= b is not None
    print(f"自动锁定 0x3F+0x5F: {'ok' if b else 'timeout'} "
          + (f"auto={b.autonomous} mode={(b.status_control2>>2)&3}" if b else ""))

    send(proto.CMD_AUTO_LOCK_OFF)
    b, p = wait_for(lambda b, _p: not (b.work_state & 1) and ((b.status_control2 >> 2) & 3) == 2, 3)
    ok &= b is not None
    print("关闭自动锁定 0xF5（保留识别态）:", "ok" if b else "timeout")

    send(proto.CMD_AUTO_RECOGNITION_OFF)
    b, p = wait_for(lambda b, _p: ((b.status_control2 >> 2) & 3) == 0 and b.autonomous == 0, 3)
    ok &= b is not None
    print("关闭自主识别 0xF3:", "ok" if b else "timeout")

    send(proto.CMD_FRAME_LOCK)
    b, p = wait_for(lambda b, _p: ((b.status_control >> 5) & 0x7) == 1, 3)
    print("电锁 0xE9:", "ok" if b else "timeout")
    ok &= b is not None

    running = False
    sock.close()
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
