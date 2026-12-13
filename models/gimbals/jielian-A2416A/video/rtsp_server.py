#!/usr/bin/env python3
"""把本地单路或多路 H.264 RTP 流发布为 A2416A 固定 RTSP 地址。"""
from __future__ import annotations

import argparse
from pathlib import Path
import signal
import sys

try:
    import gi
    gi.require_version("Gst", "1.0")
    gi.require_version("GstRtspServer", "1.0")
    from gi.repository import GLib, Gst, GstRtspServer
except (ImportError, ValueError) as exc:
    print(f"GStreamer RTSP组件不可用：{exc}", file=sys.stderr)
    raise SystemExit(2)

Gst.init(None)

INGRESS_LAUNCH = (
    "udpsrc address=127.0.0.1 port={rtp_port} "
    "caps=application/x-rtp,media=video,clock-rate=90000,encoding-name=H264,payload=96 "
    "! rtph264depay ! h264parse config-interval=-1 "
    "! video/x-h264,stream-format=byte-stream,alignment=au "
    "! shmsink socket-path={shm_path} wait-for-connection=false sync=false "
    "shm-size=8388608"
)

LAUNCH = (
    "( shmsrc socket-path={shm_path} is-live=true do-timestamp=true "
    "! video/x-h264,stream-format=byte-stream,alignment=au "
    "! h264parse ! rtph264pay name=pay0 pt=96 config-interval=1 )"
)


def parse_streams(
    stream_specs: list[str] | None,
    default_mount: str,
    default_rtp_port: int,
) -> list[tuple[str, int]]:
    if not stream_specs:
        if not default_mount.startswith("/"):
            raise ValueError("--mount必须以/开头")
        if not 1 <= default_rtp_port <= 65535:
            raise ValueError("--rtp-port必须为1～65535")
        return [(default_mount, default_rtp_port)]

    streams: list[tuple[str, int]] = []
    seen_mounts: set[str] = set()
    seen_ports: set[int] = set()
    for spec in stream_specs:
        if ":" not in spec:
            raise ValueError(f"--stream格式必须为/mount:rtp_port：{spec}")
        mount, raw_port = spec.rsplit(":", 1)
        if not mount.startswith("/") or len(mount) < 2:
            raise ValueError(f"--stream路径必须以/开头且非空：{spec}")
        try:
            rtp_port = int(raw_port)
        except ValueError as exc:
            raise ValueError(f"--stream RTP端口非法：{spec}") from exc
        if not 1 <= rtp_port <= 65535:
            raise ValueError(f"--stream RTP端口超出1～65535：{spec}")
        if mount in seen_mounts:
            raise ValueError(f"--stream存在重复挂载路径：{mount}")
        if rtp_port in seen_ports:
            raise ValueError(f"--stream存在重复RTP端口：{rtp_port}")
        seen_mounts.add(mount)
        seen_ports.add(rtp_port)
        streams.append((mount, rtp_port))
    return streams


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rtp-port", type=int, default=7001)
    parser.add_argument("--rtsp-port", type=int, default=8554)
    parser.add_argument("--mount", default="/jielian_a2416a_1")
    parser.add_argument(
        "--stream",
        action="append",
        default=[],
        help="多路共享挂载，格式/mount:rtp_port（可重复指定）",
    )
    args = parser.parse_args(argv)
    try:
        streams = parse_streams(args.stream, args.mount, args.rtp_port)
    except ValueError as exc:
        parser.error(str(exc))

    ingresses: list[tuple[object, Path]] = []

    def cleanup_ingresses() -> None:
        for ingress, shm_path in ingresses:
            ingress.set_state(Gst.State.NULL)
            shm_path.unlink(missing_ok=True)
        ingresses.clear()

    for _mount, rtp_port in streams:
        shm_path = Path(f"/tmp/jielian-a2416a-h264-{rtp_port}.sock")
        shm_path.unlink(missing_ok=True)
        try:
            ingress = Gst.parse_launch(INGRESS_LAUNCH.format(
                rtp_port=rtp_port, shm_path=shm_path))
        except Exception as exc:  # noqa: BLE001 - 需把GStreamer诊断交给操作者
            print(f"A2416A H.264 RTP接收管线创建失败：{exc}", file=sys.stderr)
            cleanup_ingresses()
            return 1
        if ingress.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
            ingress.set_state(Gst.State.NULL)
            shm_path.unlink(missing_ok=True)
            print(f"A2416A RTP端口{rtp_port}无法监听", file=sys.stderr)
            cleanup_ingresses()
            return 1
        ingresses.append((ingress, shm_path))

    server = GstRtspServer.RTSPServer()
    server.set_service(str(args.rtsp_port))
    if not server.attach(None):
        print(f"RTSP端口{args.rtsp_port}无法监听", file=sys.stderr)
        cleanup_ingresses()
        return 1
    mounts = server.get_mount_points()
    for (mount, _rtp_port), (_ingress, shm_path) in zip(streams, ingresses):
        factory = GstRtspServer.RTSPMediaFactory()
        factory.set_launch(LAUNCH.format(shm_path=shm_path))
        factory.set_shared(True)
        factory.set_stop_on_disconnect(False)
        factory.set_suspend_mode(GstRtspServer.RTSPSuspendMode.NONE)
        mounts.add_factory(mount, factory)
        print(f"A2416A RTSP服务：rtsp://0.0.0.0:{args.rtsp_port}{mount}", flush=True)
    loop = GLib.MainLoop()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_args: loop.quit())
    try:
        loop.run()
    finally:
        cleanup_ingresses()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
