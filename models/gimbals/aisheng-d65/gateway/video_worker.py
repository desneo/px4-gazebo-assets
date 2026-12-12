#!/usr/bin/env python3
"""单路相机 RTP 编码工作进程。

网关主进程只处理控制/遥测并发布视频叠加状态；本进程订阅 Gazebo 相机图像与
overlay 话题，在 NVENC 编码前叠加红色检测框和白色十字锁定框。
"""
from __future__ import annotations

import argparse
import json
import signal
import sys
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from gz.msgs10.stringmsg_pb2 import StringMsg  # noqa: E402
from gz.transport13 import Node  # noqa: E402
from common.hardware import HardwareVideoError  # noqa: E402
from gateway.video_tx import VideoSender  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", required=True)
    parser.add_argument("--overlay-topic", default="")
    parser.add_argument("--lens", default="wide")
    parser.add_argument("--host", required=True)
    parser.add_argument("--port", type=int, required=True)
    parser.add_argument("--width", type=int, default=1920)
    parser.add_argument("--height", type=int, default=1080)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--bitrate", type=int, default=8000)
    args = parser.parse_args()
    stopping = threading.Event()

    def stop(*_args):
        stopping.set()

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    node = Node()
    try:
        sender = VideoSender(
            node, args.topic, args.host, args.port,
            width=args.width, height=args.height, fps=args.fps,
            bitrate_kbps=args.bitrate)
    except HardwareVideoError as exc:
        print(f"[video_worker] 硬件编解码前置条件未满足：{exc}", file=sys.stderr, flush=True)
        return 2

    if args.overlay_topic:
        def on_overlay(msg: StringMsg) -> None:
            try:
                payload = json.loads(msg.data)
            except (TypeError, ValueError):
                return
            if not isinstance(payload, dict):
                return
            lens = payload.get("lens")
            if lens and lens != args.lens:
                sender.set_overlay(
                    tracking_box=None,
                    detection_boxes=(),
                    osd_mode=str(payload.get("osd_mode") or "full"),
                )
                return
            sender.set_overlay(
                tracking_box=payload.get("tracking_box"),
                detection_boxes=payload.get("detection_boxes") or (),
                osd_mode=str(payload.get("osd_mode") or "full"),
            )

        node.subscribe(StringMsg, args.overlay_topic, on_overlay)

    try:
        while not stopping.wait(0.2):
            pass
    finally:
        sender.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
