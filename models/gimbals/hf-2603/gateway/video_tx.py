"""Gazebo 相机帧 -> OpenCV HF-2603 OSD 叠加 -> NVIDIA NVENC H.264 -> RTP over UDP。"""
from __future__ import annotations

import queue
import threading
import time

import gi

gi.require_version("Gst", "1.0")
from gi.repository import Gst  # noqa: E402

from gz.msgs10.image_pb2 import Image  # noqa: E402

from common.hardware import encoder_launch_element, require_nvcodec  # noqa: E402
from gateway.video_overlay import apply_video_overlay  # noqa: E402

Gst.init(None)

ENCODE_LAUNCH_TEMPLATE = (
    "appsrc name=vsrc is-live=true format=time do-timestamp=false "
    "caps=video/x-raw,format=RGB,width={w},height={h},framerate={fps}/1 "
    "max-buffers=3 leaky-type=downstream block=false "
    "! queue leaky=downstream max-size-buffers=2 max-size-time=0 max-size-bytes=0 "
    "! videoconvert n-threads=4 "
    "! video/x-raw,format=NV12 "
    "! {encoder_segment} "
    "! h264parse config-interval=1 "
    "! rtph264pay pt=96 config-interval=1 mtu=1400 "
    "! udpsink host={host} port={port} sync=false async=false"
)


class VideoSender:
    def __init__(self, node, topic: str, host: str, port: int,
                 width: int = 1224, height: int = 1024, fps: int = 25,
                 bitrate_kbps: int = 4000, overlay_timeout_s: float = 1.0):
        hw = require_nvcodec(need_encoder=True, need_decoder=False)
        self.encoder_name = hw.encoder
        self.node = node
        self.topic = topic
        self.width = width
        self.height = height
        self.fps = fps
        self.port = port
        self.overlay_timeout_s = float(overlay_timeout_s)
        self._overlay_lock = threading.Lock()
        self._osd_mode = "full"
        self._tracking_box = None
        self._detection_boxes: tuple = ()
        self._yaw_deg = 0.0
        self._pitch_deg = 0.0
        self._recognition_enabled = True
        self._overlay_mono = 0.0

        self._mailbox: queue.Queue = queue.Queue(maxsize=1)
        self._closing = False
        self._seq = 0
        self._last_push_done = time.monotonic()
        self._last_frame = 0.0
        self._base_pts = None
        self._warned_size = False
        self._pushed_once = False
        self._pushed = 0
        self._dropped = 0
        self._last_stats = time.monotonic()
        self._last_stats_seq = 0
        self._last_stats_pushed = 0
        encoder_segment = encoder_launch_element(
            hw.encoder, bitrate_kbps=bitrate_kbps, fps=fps)
        self.pipeline = Gst.parse_launch(ENCODE_LAUNCH_TEMPLATE.format(
            w=width, h=height, fps=fps, encoder_segment=encoder_segment,
            host=host, port=port))
        self._appsrc = self.pipeline.get_by_name("vsrc")
        bus = self.pipeline.get_bus()
        bus.add_signal_watch()
        bus.connect("message", self._on_bus_message)
        if self.pipeline.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
            raise RuntimeError(f"视频管线启动失败（{hw.encoder}）：{topic}")
        self.node.subscribe(Image, topic, self._on_image)
        threading.Thread(target=self._push_loop, daemon=True).start()
        threading.Thread(target=self._watchdog_loop, daemon=True).start()

    def set_overlay(self, *, tracking_box=None, detection_boxes=(),
                    osd_mode: str = "full", yaw_deg: float = 0.0,
                    pitch_deg: float = 0.0, recognition_enabled: bool = True) -> None:
        if osd_mode not in ("full", "half", "off"):
            osd_mode = "full"
        with self._overlay_lock:
            self._osd_mode = osd_mode
            self._tracking_box = tuple(tracking_box) if tracking_box is not None else None
            self._detection_boxes = tuple(tuple(box) for box in detection_boxes)[:4]
            self._yaw_deg = float(yaw_deg)
            self._pitch_deg = float(pitch_deg)
            self._recognition_enabled = bool(recognition_enabled)
            self._overlay_mono = time.monotonic()

    def _snapshot_overlay(self) -> tuple[str, tuple | None, tuple, float, float, bool]:
        now = time.monotonic()
        with self._overlay_lock:
            if self._overlay_mono <= 0.0 or now - self._overlay_mono > self.overlay_timeout_s:
                return self._osd_mode, None, (), self._yaw_deg, self._pitch_deg, self._recognition_enabled
            return (
                self._osd_mode,
                self._tracking_box,
                self._detection_boxes,
                self._yaw_deg,
                self._pitch_deg,
                self._recognition_enabled,
            )

    def _on_bus_message(self, _bus, message):
        if message.type == Gst.MessageType.ERROR:
            err, dbg = message.parse_error()
            print(f"[video:{self.port}] 管线错误: {err.message} ({dbg})", flush=True)
        elif message.type == Gst.MessageType.WARNING:
            print(f"[video:{self.port}] 警告: {message.parse_warning()[0].message}", flush=True)

    def _on_image(self, msg: Image) -> None:
        self._last_frame = time.monotonic()
        if self._seq == 0:
            print(f"[video:{self.port}] 首帧 {msg.width}x{msg.height} "
                  f"bytes={len(msg.data)} ({self.encoder_name})", flush=True)
        if not self._warned_size and (msg.width != self.width or msg.height != self.height):
            self._warned_size = True
            print(f"[video:{self.port}] 图像尺寸 {msg.width}x{msg.height} "
                  f"与管线 {self.width}x{self.height} 不一致", flush=True)
        self._seq += 1
        item = (self._seq, msg.data, self._last_frame)
        try:
            self._mailbox.put_nowait(item)
        except queue.Full:
            self._dropped += 1
            try:
                self._mailbox.get_nowait()
            except queue.Empty:
                pass
            try:
                self._mailbox.put_nowait(item)
            except queue.Full:
                pass

    def _push_loop(self) -> None:
        while not self._closing:
            try:
                seq, data, t0 = self._mailbox.get(timeout=0.2)
            except queue.Empty:
                continue
            osd_mode, tracking_box, detection_boxes, yaw_deg, pitch_deg, recog = self._snapshot_overlay()
            frame_bytes = apply_video_overlay(
                bytes(data), self.width, self.height,
                tracking_box=tracking_box,
                detection_boxes=detection_boxes,
                osd_mode=osd_mode,
                yaw_deg=yaw_deg,
                pitch_deg=pitch_deg,
                recognition_enabled=recog,
                frame_seq=seq,
            )
            buf = Gst.Buffer.new_wrapped(frame_bytes)
            if self._base_pts is None:
                self._base_pts = t0
            buf.pts = int(max(0.0, t0 - self._base_pts) * Gst.SECOND)
            buf.duration = Gst.SECOND // self.fps
            t_before = time.monotonic()
            ret = self._appsrc.emit("push-buffer", buf)
            dt = time.monotonic() - t_before
            self._pushed += 1
            self._last_push_done = time.monotonic()
            if not self._pushed_once:
                self._pushed_once = True
                print(f"[video:{self.port}] 首次 push ret={ret}", flush=True)
            if dt > 1.0:
                print(f"[video:{self.port}] 编码阻塞 {dt:.1f}s，重建管线", flush=True)
                self._restart()

    def _watchdog_loop(self) -> None:
        while not self._closing:
            time.sleep(1.0)
            now = time.monotonic()
            if now - self._last_stats >= 5.0:
                dt = now - self._last_stats
                in_fps = (self._seq - self._last_stats_seq) / dt
                out_fps = (self._pushed - self._last_stats_pushed) / dt
                print(f"[video:{self.port}] 图像 {in_fps:.1f} fps，"
                      f"编码 {out_fps:.1f} fps，丢弃 {self._dropped}", flush=True)
                self._last_stats = now
                self._last_stats_seq = self._seq
                self._last_stats_pushed = self._pushed
            if self._last_frame and now - self._last_push_done > 5.0:
                print(f"[video:{self.port}] 看门狗：5s 无推送，重建管线", flush=True)
                self._restart()

    def _restart(self) -> None:
        if self._closing:
            return
        self.pipeline.set_state(Gst.State.NULL)
        time.sleep(0.2)
        self.pipeline.set_state(Gst.State.PLAYING)
        self._base_pts = None
        self._last_push_done = time.monotonic()

    def close(self) -> None:
        self._closing = True
        self.pipeline.set_state(Gst.State.NULL)
