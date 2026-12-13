#!/usr/bin/env python3
"""把本地单路或多路 H.264 RTP 流发布为固定 RTSP URL。

单机模式通过 --rtp-port 与 --mount 挂载单路流；多机共享端口模式通过重复
--stream /mount:rtp_port 在同一 RTSP 端口下挂载全部飞机视频流。镜头切换时
URL 不变，RTSP 客户端重新连接即可看到新镜头。
"""
from __future__ import annotations

import argparse
import signal
import sys

import gi

gi.require_version("Gst", "1.0")
gi.require_version("GstRtspServer", "1.0")
from gi.repository import GLib, Gst, GstRtspServer  # noqa: E402

Gst.init(None)

LAUNCH = (
    "( udpsrc address=127.0.0.1 port={rtp_port} "
    "caps=application/x-rtp,media=video,clock-rate=90000,"
    "encoding-name=H264,payload=96 "
    "! queue max-size-buffers=1000 max-size-time=0 max-size-bytes=0 "
    "! rtph264depay "
    "! queue leaky=downstream max-size-buffers=3 max-size-time=0 max-size-bytes=0 "
    "! rtph264pay name=pay0 pt=96 config-interval=1 )"
)


def parse_streams(
    stream_specs: list[str] | None,
    default_mount: str,
    default_rtp_port: int,
) -> list[tuple[str, int]]:
    if not stream_specs:
        if not default_mount.startswith("/"):
            raise ValueError("--mount 必须以 / 开头")
        if not 1 <= default_rtp_port <= 65535:
            raise ValueError("--rtp-port 必须为 1～65535")
        return [(default_mount, default_rtp_port)]

    streams: list[tuple[str, int]] = []
    seen_mounts: set[str] = set()
    seen_ports: set[int] = set()
    for spec in stream_specs:
        if ":" not in spec:
            raise ValueError(f"--stream 格式必须为 /mount:rtp_port：{spec}")
        mount, raw_port = spec.rsplit(":", 1)
        if not mount.startswith("/") or len(mount) < 2:
            raise ValueError(f"--stream 路径必须以 / 开头且非空：{spec}")
        try:
            rtp_port = int(raw_port)
        except ValueError as exc:
            raise ValueError(f"--stream RTP 端口非法：{spec}") from exc
        if not 1 <= rtp_port <= 65535:
            raise ValueError(f"--stream RTP 端口超出 1～65535：{spec}")
        if mount in seen_mounts:
            raise ValueError(f"--stream 存在重复挂载路径：{mount}")
        if rtp_port in seen_ports:
            raise ValueError(f"--stream 存在重复 RTP 端口：{rtp_port}")
        seen_mounts.add(mount)
        seen_ports.add(rtp_port)
        streams.append((mount, rtp_port))
    return streams


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rtp-port", type=int, default=7001)
    parser.add_argument("--rtsp-port", type=int, default=8554)
    parser.add_argument("--mount", default="/aisheng_d75_1")
    parser.add_argument(
        "--stream",
        action="append",
        default=[],
        help="多路共享挂载，格式 /mount:rtp_port（可重复指定）",
    )
    args = parser.parse_args(argv)
    try:
        streams = parse_streams(args.stream, args.mount, args.rtp_port)
    except ValueError as exc:
        parser.error(str(exc))

    server = GstRtspServer.RTSPServer()
    server.set_service(str(args.rtsp_port))
    source_id = server.attach(None)
    if not source_id:
        print(f"RTSP 端口 {args.rtsp_port} 无法监听", file=sys.stderr, flush=True)
        return 1
    mounts = server.get_mount_points()
    for mount, rtp_port in streams:
        factory = GstRtspServer.RTSPMediaFactory()
        factory.set_launch(LAUNCH.format(rtp_port=rtp_port))
        factory.set_shared(True)
        mounts.add_factory(mount, factory)
        print(f"RTSP 服务已启动 rtsp://0.0.0.0:{args.rtsp_port}{mount} "
              f"<- RTP {rtp_port}", flush=True)
    loop = GLib.MainLoop()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_args: loop.quit())
    try:
        loop.run()
    finally:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
