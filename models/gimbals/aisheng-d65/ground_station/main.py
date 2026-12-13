#!/usr/bin/env python3
"""aisheng-d65 上位机：单路 RTSP 视频、二进制遥测/控制、按钮与虚拟摇杆。"""
from __future__ import annotations

import argparse
import configparser
import math
from pathlib import Path
import socket
import sys
import threading
import time

import cv2
import numpy as np

try:
    from PIL import Image, ImageDraw, ImageFont
    _HAVE_PIL = True
except Exception:  # noqa: BLE001 - 无 Pillow 时退回 OpenCV 英文标签
    Image = ImageDraw = ImageFont = None
    _HAVE_PIL = False

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from common import protocol as proto  # noqa: E402
from common.hardware import HardwareVideoError, require_nvcodec  # noqa: E402
from ground_station.forward import TelemetryForwarder, TelemetrySample, endpoint  # noqa: E402

import gi  # noqa: E402

gi.require_version("Gst", "1.0")
from gi.repository import Gst  # noqa: E402

Gst.init(None)

WINDOW = "aisheng-d65 GCS"
YAW_LIMITS_DEG, PITCH_LIMITS_DEG, _ = proto.load_mechanical_limits(ROOT)
WIDTH = 1920
HEIGHT = 1080
DISPLAY_W = 960
DISPLAY_H = 540
F_WIDE = WIDTH / (2.0 * math.tan(math.radians(38.0 / 2.0)))
F_TELE = WIDTH / (2.0 * math.tan(math.radians(12.7 / 2.0)))

PANEL_H = 300
BUTTON_W = 140
BUTTON_H = 34
BUTTON_GAP = 8
JOYSTICK_RADIUS = 44
MANUAL_RATE_UNIT_DPS = 0.1
MANUAL_MAX_RATE_DPS = 10.0
MANUAL_SEND_INTERVAL_S = 0.065
UNLOCK_SETTLE_WAIT_S = 0.25
JOYSTICK_Y = DISPLAY_H + 190
INPUT_Y = DISPLAY_H + 92
BUTTON_ROWS = (
    (("解锁", "unlock"), ("电锁", "lock"), ("归中", "recenter"),
     ("取消锁定", "cancel"), ("自动锁定", "auto"), ("关闭自动", "auto_off"),
     ("发送指定角", "send_angle")),
    (("广角", "wide"), ("长焦", "tele"), ("变倍+", "zoom_in"),
     ("变倍-", "zoom_out"), ("Yaw归零", "zero_yaw"),
     ("Pitch归零", "zero_pitch"), ("停止", "stop")),
)
BUTTON_ROWS_EN = (
    (("UNLOCK", "unlock"), ("LOCK", "lock"), ("HOME", "recenter"),
     ("CANCEL", "cancel"), ("AUTO", "auto"), ("AUTO OFF", "auto_off"),
     ("SEND ANGLE", "send_angle")),
    (("WIDE", "wide"), ("TELE", "tele"), ("ZOOM+", "zoom_in"),
     ("ZOOM-", "zoom_out"), ("YAW ZERO", "zero_yaw"),
     ("PITCH ZERO", "zero_pitch"), ("STOP", "stop")),
)
FONT_CANDIDATES = (
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/opentype/noto/NotoSansCJKsc-Regular.otf",
    "/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
)


def button_layout(display_w: int = DISPLAY_W, display_h: int = DISPLAY_H,
                  rows=BUTTON_ROWS):
    """返回底部面板按钮的 (标签, 动作, 矩形) 列表。"""
    result = []
    for row_index, row in enumerate(rows):
        width = min(BUTTON_W, max(40, (display_w - (len(row) + 1) * BUTTON_GAP) // len(row)))
        total = len(row) * width + (len(row) - 1) * BUTTON_GAP
        x0 = (display_w - total) // 2
        y = display_h + 8 + row_index * (BUTTON_H + BUTTON_GAP)
        for index, (label, action) in enumerate(row):
            x = x0 + index * (width + BUTTON_GAP)
            result.append((label, action, (x, y, width, BUTTON_H)))
    return result


def joystick_axes(x: float, y: float, cx: float = DISPLAY_W / 2.0,
                  cy: float = JOYSTICK_Y, radius: float = JOYSTICK_RADIUS):
    """把鼠标位置转换为带 8% 死区的归一化 yaw/pitch，范围 -1～1。"""
    dx = (x - cx) / radius
    dy = (cy - y) / radius
    length = math.hypot(dx, dy)
    if length > 1.0:
        dx, dy = dx / length, dy / length
    def response(value):
        return math.copysign(max(0.0, (abs(value) - 0.08) / 0.92), value)
    return response(dx), response(dy)


def hit_button(x: int, y: int, buttons):
    for label, action, rect in buttons:
        bx, by, bw, bh = rect
        if bx <= x < bx + bw and by <= y < by + bh:
            return label, action, rect
    return None


def wide_to_tele(u: float, v: float) -> tuple[float, float]:
    tx = (u - WIDTH / 2.0) / F_WIDE
    ty = (v - HEIGHT / 2.0) / F_WIDE
    return WIDTH / 2.0 + F_TELE * tx, HEIGHT / 2.0 + F_TELE * ty


def tele_to_wide(u: float, v: float) -> tuple[float, float]:
    tx = (u - WIDTH / 2.0) / F_TELE
    ty = (v - HEIGHT / 2.0) / F_TELE
    return WIDTH / 2.0 + F_WIDE * tx, HEIGHT / 2.0 + F_WIDE * ty


class VideoReceiver:
    def __init__(self, url: str, name: str):
        require_nvcodec(need_encoder=False, need_decoder=True)
        self.url = url
        self.name = name
        self.latest: np.ndarray | None = None
        self.count = 0
        self.seq = 0
        self.last_mono = 0.0
        self.closing = False
        self.codec = ""
        self._linked = False

        self.pipeline = Gst.Pipeline.new(f"rtsp-{name}")
        src = Gst.ElementFactory.make("rtspsrc", "src")
        src.set_property("location", url)
        src.set_property("protocols", 1)  # UDP（真实导引头不支持 RTSP over TCP）
        src.set_property("latency", 0)
        src.set_property("do-retransmission", False)

        scale = Gst.ElementFactory.make("videoscale", "scale")
        scale.set_property("n-threads", 4)
        caps_scale = Gst.ElementFactory.make("capsfilter", "caps_scale")
        caps_scale.set_property("caps", Gst.Caps.from_string(
            f"video/x-raw,width={DISPLAY_W},height={DISPLAY_H}"))
        convert = Gst.ElementFactory.make("videoconvert", "convert")
        convert.set_property("n-threads", 4)
        caps_bgr = Gst.ElementFactory.make("capsfilter", "caps_bgr")
        caps_bgr.set_property("caps", Gst.Caps.from_string(
            "video/x-raw,format=BGR"))
        self.appsink = Gst.ElementFactory.make("appsink", "sink")
        self.appsink.set_property("max-buffers", 1)
        self.appsink.set_property("drop", True)
        self.appsink.set_property("sync", False)

        for element in (src, scale, caps_scale, convert, caps_bgr, self.appsink):
            self.pipeline.add(element)
        scale.link(caps_scale)
        caps_scale.link(convert)
        convert.link(caps_bgr)
        caps_bgr.link(self.appsink)
        self._scale = scale
        src.connect("pad-added", self._on_pad_added)
        self.pipeline.set_state(Gst.State.PLAYING)
        threading.Thread(target=self._pull_loop, daemon=True).start()

    def _on_pad_added(self, _src, pad):
        if self._linked or self.closing:
            return
        caps = pad.get_current_caps() or pad.query_caps(None)
        if not caps or caps.get_size() == 0:
            return
        structure = caps.get_structure(0)
        if structure.get_name() != "application/x-rtp":
            return
        if structure.get_string("media") != "video":
            return
        encoding = (structure.get_string("encoding-name") or "").upper()
        if encoding in ("H265", "HEVC"):
            depay_name, parse_name = "rtph265depay", "h265parse"
            dec_candidates = ("nvh265dec",)
        elif encoding in ("H264", "AVC"):
            depay_name, parse_name = "rtph264depay", "h264parse"
            dec_candidates = ("nvh264dec",)
        else:
            return
        depay = Gst.ElementFactory.make(depay_name, None)
        parse = Gst.ElementFactory.make(parse_name, None)
        decoder = next(
            (Gst.ElementFactory.make(name, None) for name in dec_candidates
             if Gst.ElementFactory.find(name) is not None),
            None,
        )
        if not (depay and parse and decoder):
            print(f"[video:{self.name}] 缺少 {encoding} 解码插件", flush=True)
            return
        for element in (depay, parse, decoder):
            self.pipeline.add(element)
            element.sync_state_with_parent()
        depay.link(parse)
        parse.link(decoder)
        decoder.link(self._scale)
        sink_pad = depay.get_static_pad("sink")
        if pad.link(sink_pad) == Gst.PadLinkReturn.OK:
            self._linked = True
            self.codec = encoding

    def _pull_loop(self):
        while not self.closing:
            sample = self.appsink.emit("try-pull-sample", 100_000_000)
            if sample is None:
                continue
            caps = sample.get_caps()
            structure = caps.get_structure(0)
            width = structure.get_value("width")
            height = structure.get_value("height")
            buf = sample.get_buffer()
            ok, info = buf.map(Gst.MapFlags.READ)
            if not ok:
                continue
            try:
                frame = np.frombuffer(info.data, dtype=np.uint8).reshape(
                    height, width, 3).copy()
            finally:
                buf.unmap(info)
            self.latest = frame
            if self.count == 0:
                codec = f" {self.codec}" if self.codec else ""
                print(f"[video:{self.name}] 首帧{codec} {width}x{height}", flush=True)
            self.count += 1
            self.seq += 1
            self.last_mono = time.monotonic()

    def get(self):
        return self.latest

    def close(self):
        self.closing = True
        self.pipeline.set_state(Gst.State.NULL)


class TelemetryClient:
    """TCP 客户端：主动连接导引头/网关 8001 端口，流式接收遥测并发送控制帧。"""

    def __init__(self, host: str, control_port: int, *, on_telemetry=None,
                 discrete_spacing_s: float = 0.05,
                 after_rate_spacing_s: float = 0.065):
        self.host = host
        self.control_port = control_port
        self.on_telemetry = on_telemetry
        self.discrete_spacing_s = max(0.0, float(discrete_spacing_s))
        self.after_rate_spacing_s = max(0.0, float(after_rate_spacing_s))
        self.sock: socket.socket | None = None
        self._sock_lock = threading.Lock()
        self._tx_lock = threading.Lock()
        self._last_tx_cmd: int | None = None
        self._last_tx_mono = 0.0
        self._parser = proto.telemetry_stream_parser()
        self.latest: proto.TelemetryFrame | None = None
        # 整体替换快照，使转发线程使用同一报文的序号、接收时间与解析结果。
        self.forward_snapshot: tuple[int, float, dict, bytes] | None = None
        self.count = 0
        self.last_mono = 0.0
        self.closing = False
        self._closed = threading.Event()
        self._threads = (
            threading.Thread(target=self._rx_loop, daemon=True),
            threading.Thread(target=self._heartbeat_loop, daemon=True),
        )
        for thread in self._threads:
            thread.start()

    def _connect(self) -> socket.socket | None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(1.0)
        try:
            sock.connect((self.host, self.control_port))
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.settimeout(0.2)
        except OSError:
            sock.close()
            return None
        with self._sock_lock:
            if self.closing:
                sock.close()
                return None
            self.sock = sock
            self._parser.clear()
        return sock

    def _drop_socket(self, sock: socket.socket | None = None) -> None:
        with self._sock_lock:
            if sock is not None and self.sock is not sock:
                return
            current = self.sock
            self.sock = None
            self._parser.clear()
        if current is not None:
            try:
                current.close()
            except OSError:
                pass

    def _heartbeat_loop(self):
        while not self.closing:
            if self.sock is not None:
                self.send(0x00)
            self._closed.wait(1.0)

    def _rx_loop(self):
        while not self.closing:
            with self._sock_lock:
                sock = self.sock
            if sock is None:
                sock = self._connect()
                if sock is None:
                    self._closed.wait(0.1)
                    continue
            try:
                chunk = sock.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                if self.closing:
                    break
                self._drop_socket(sock)
                self._closed.wait(0.1)
                continue
            if not chunk:
                self._drop_socket(sock)
                self._closed.wait(0.1)
                continue
            frames = self._parser.feed(chunk)
            for frame, raw in frames:
                received_ns = time.monotonic_ns()
                received_mono = received_ns / 1_000_000_000
                message = proto.telemetry_message(frame, received_ns // 1000)
                self.count += 1
                self.forward_snapshot = (self.count, received_mono, message, raw)
                self.latest = frame
                self.last_mono = received_mono
                if self.on_telemetry is not None:
                    try:
                        self.on_telemetry(
                            TelemetrySample(self.count, received_mono, raw, message))
                    except Exception as exc:  # noqa: BLE001 - 回调不得终止收包线程
                        print(f"遥测转发回调失败：{exc}", flush=True)

    def send(self, command: int, **kwargs):
        payload = proto.make_control(command, **kwargs)
        with self._tx_lock:
            if command != 0x00 and self._last_tx_cmd is not None:
                spacing = (
                    self.after_rate_spacing_s
                    if self._last_tx_cmd == proto.CMD_FRAME_MOVE
                    else self.discrete_spacing_s
                )
                if spacing > 0.0:
                    # 真实导引头离散帧后需 >=50ms、0xB1 后需 >=65ms 冷却窗口。
                    gap = spacing - (time.monotonic() - self._last_tx_mono)
                    if gap > 0.0:
                        self._closed.wait(gap)
                        if self.closing:
                            return
            with self._sock_lock:
                sock = self.sock
            if sock is None:
                return
            try:
                sock.sendall(payload)
                if command != 0x00:
                    self._last_tx_cmd = command
                    self._last_tx_mono = time.monotonic()
            except OSError as exc:
                self._drop_socket(sock)
                if not self.closing:
                    print(f"发送失败：{exc}", flush=True)

    def close(self):
        self.closing = True
        self._closed.set()
        self._drop_socket()
        for thread in self._threads:
            thread.join(timeout=0.5)


class ManualController:
    def __init__(self, client: TelemetryClient):
        self.client = client
        self.yaw = 0.0
        self.pitch = 0.0
        self.until = 0.0
        self.active = False
        self.closing = False
        self.lock = threading.Lock()
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def set_velocity(self, yaw: float, pitch: float, hold: float | None = 0.25):
        with self.lock:
            self.yaw = max(-MANUAL_MAX_RATE_DPS, min(MANUAL_MAX_RATE_DPS, yaw))
            self.pitch = max(-MANUAL_MAX_RATE_DPS, min(MANUAL_MAX_RATE_DPS, pitch))
            # 摇杆按住时持续发送，键盘点动仍按 hold 到期停车。
            self.until = None if hold is None else time.monotonic() + hold
            self.active = True

    def _loop(self):
        while True:
            with self.lock:
                if self.closing:
                    return
                if self.active:
                    if self.until is None or time.monotonic() < self.until:
                        self.client.send(
                            proto.CMD_FRAME_MOVE,
                            p1=max(-100, min(100, int(round(self.yaw / MANUAL_RATE_UNIT_DPS)))),
                            p2=max(-100, min(100, int(round(self.pitch / MANUAL_RATE_UNIT_DPS)))))
                    else:
                        self.client.send(proto.CMD_FRAME_MOVE, p1=0, p2=0)
                        self.active = False
            time.sleep(MANUAL_SEND_INTERVAL_S)

    def stop(self):
        with self.lock:
            self.yaw = self.pitch = 0.0
            self.until = 0.0
            self.active = False
            self.client.send(proto.CMD_FRAME_MOVE, p1=0, p2=0)

    def close(self):
        self.stop()
        with self.lock:
            self.closing = True
        self.thread.join(timeout=0.2)


class GCS:
    def __init__(self, args):
        self.args = args
        self.video = VideoReceiver(args.rtsp_url, "active")
        self.forwarder = TelemetryForwarder()
        self.binary_forwarder = TelemetryForwarder(binary=True)
        self.client = TelemetryClient(args.host, args.control_port,
                                      on_telemetry=self._offer_telemetry)
        self.manual = ManualController(self.client)
        self.active = args.lens
        self.angle_inputs = {"yaw": "0.0", "pitch": "0.0"}
        self.angle_focus = None
        self.angle_selected = False
        self.forward_inputs = {"ip": args.forward_host, "port": str(args.forward_port)}
        self.forward_focus = None
        self.forward_selected = False
        self.binary_forward_inputs = {
            "ip": args.binary_forward_host, "port": str(args.binary_forward_port)}
        self.binary_forward_focus = None
        self.binary_forward_selected = False
        self.manual_yaw = 0.0
        self.manual_pitch = 0.0
        self.tlm_rate = 0.0
        self.video_rate = 0.0
        self.last_rate_time = time.monotonic()
        self.last_tlm_count = 0
        self.last_video_count = 0
        self.last_log_time = time.monotonic()
        self.display_count = 0
        self.display_rate = 0.0
        self.last_source_seq = -1
        self.pending_video_restart = False
        self.lens_synced = False
        self.window_moved = False
        self.running = True
        self.view_crop = (0, 0, WIDTH, HEIGHT)
        self.view_scale_x = DISPLAY_W / WIDTH
        self.view_scale_y = DISPLAY_H / HEIGHT
        self.source_size = (WIDTH, HEIGHT)
        self.snapshot_saved = False
        self.buttons = []
        self.hover = None
        self.pressed = None
        self.joystick = False
        self.joystick_values = (0.0, 0.0)
        self.last_cmd = ""
        self.font_path = next(
            (path for path in FONT_CANDIDATES if Path(path).is_file()), "")
        self.font_cache = {}
        self.telemetry_overlay = None
        self.telemetry_overlay_time = 0.0
        self.panel_labels = self._build_panel_labels()

    def _font(self, size: int):
        if not _HAVE_PIL:
            return None
        if size not in self.font_cache:
            try:
                self.font_cache[size] = ImageFont.truetype(
                    self.font_path, size) if self.font_path else ImageFont.load_default()
            except OSError:
                self.font_cache[size] = ImageFont.load_default()
        return self.font_cache[size]

    def _texts(self, image, items):
        """items: (text, x, y, color, size)；有 Pillow 时支持中文。"""
        if not _HAVE_PIL or not items:
            return image
        pil = Image.fromarray(cv2.cvtColor(image, cv2.COLOR_BGR2RGB))
        draw = ImageDraw.Draw(pil)
        for text, x, y, color, size in items:
            draw.text((x, y), text, font=self._font(size),
                      fill=(color[2], color[1], color[0]),
                      stroke_width=1, stroke_fill=(0, 0, 0), anchor="lt")
        return cv2.cvtColor(np.asarray(pil), cv2.COLOR_RGB2BGR)

    def _labels(self, rows):
        return rows if _HAVE_PIL else BUTTON_ROWS_EN

    @staticmethod
    def _composite_rgba(image, overlay, x=0, y=0):
        height, width = overlay.shape[:2]
        roi = image[y:y + height, x:x + width]
        alpha = overlay[:, :, 3]
        mask = alpha > 0
        if not mask.any():
            return image
        weight = alpha[mask].astype(np.uint16)
        inverse = 255 - weight
        for channel in range(3):
            source = overlay[:, :, 2 - channel][mask].astype(np.uint16)
            target = roi[:, :, channel]
            target[mask] = ((target[mask].astype(np.uint16) * inverse
                             + source * weight) // 255).astype(np.uint8)
        return image

    @staticmethod
    def _label_in_box(draw, text, box, font, fill, align="center"):
        """按实际字形边界对齐，统一中文与 Latin 字符的可见基线。"""
        x, y, width, height = box
        bbox = draw.textbbox((0, 0), text, font=font, stroke_width=1)
        tw, th = bbox[2] - bbox[0], bbox[3] - bbox[1]
        tx = x + (width - tw) / 2 if align == "center" else x
        draw.text((round(tx - bbox[0]), round(y + (height - th) / 2 - bbox[1])),
                  text, font=font, fill=fill,
                  stroke_width=1, stroke_fill=(0, 0, 0, 255))

    def _build_panel_labels(self):
        if not _HAVE_PIL:
            return None
        image = Image.new("RGBA", (DISPLAY_W, PANEL_H), (0, 0, 0, 0))
        draw = ImageDraw.Draw(image)
        font = self._font(18)
        white, grey = (230, 230, 230, 255), (190, 190, 190, 255)
        for label, _action, (x, y, width, height) in self._panel_buttons():
            self._label_in_box(draw, label, (x, y - DISPLAY_H, width, height),
                               font, (255, 255, 255, 255))
        for label, box in (("Yaw", (120, INPUT_Y - DISPLAY_H, 50, 32)),
                           ("Pitch", (520, INPUT_Y - DISPLAY_H, 50, 32))):
            self._label_in_box(draw, label, box, font, white, "left")
        yaw_label = f"限位 {YAW_LIMITS_DEG[0]:+.1f}～{YAW_LIMITS_DEG[1]:+.1f}"
        pitch_label = f"限位 {PITCH_LIMITS_DEG[0]:+.1f}～{PITCH_LIMITS_DEG[1]:+.1f}"
        for label, x in ((yaw_label, 300), (pitch_label, 700)):
            self._label_in_box(draw, label, (x, INPUT_Y - DISPLAY_H, 200, 32),
                               self._font(14), grey, "left")
        cy = JOYSTICK_Y - DISPLAY_H
        self._label_in_box(draw, "YAW / PITCH",
                           (0, cy + JOYSTICK_RADIUS + 8, DISPLAY_W, 24), font, white)
        self._label_in_box(draw, "左负 / 右正，上正 / 下负；松开停止",
                           (0, cy + JOYSTICK_RADIUS + 34, DISPLAY_W, 20),
                           self._font(14), grey)
        self._label_in_box(draw, "双击锁定 | 空格停止 | Q退出",
                           (12, PANEL_H - 23, 300, 20), self._font(15), white, "left")
        return np.array(image)

    def _build_telemetry_overlay(self, lines, colors):
        # 遥测与右侧报文面板各占独立区域，数值列不随标签长度变化。
        width = self._forward_geometry()["panel"][0] - 8
        height = min(DISPLAY_H, 16 + len(lines) * 23)
        image = Image.new("RGBA", (width, height), (12, 16, 20, 190))
        draw = ImageDraw.Draw(image)
        font = self._font(16)
        for index, (text, color) in enumerate(zip(lines, colors)):
            label, separator, value = text.partition(": ")
            fill = (color[2], color[1], color[0], 255)
            box = (12, 8 + index * 23, width - 24, 23)
            if separator:
                self._label_in_box(draw, label + ":", box, font, fill, "left")
                self._label_in_box(draw, value, (184, box[1], width - 196, 23),
                                   font, fill, "left")
            else:
                self._label_in_box(draw, text, box, font, fill, "left")
        return np.array(image)

    def _wide_to_tele(self, u: float, v: float) -> tuple[float, float]:
        return wide_to_tele(u, v)

    def _tele_to_wide(self, u: float, v: float) -> tuple[float, float]:
        return tele_to_wide(u, v)

    def _view_geometry(self, source, frame: proto.TelemetryFrame | None):
        source_h, source_w = source.shape[:2]
        zoom_bits = (frame.status_control2 & 0x3) if frame is not None else 1
        zoom = {1: 1, 2: 2, 3: 4}.get(zoom_bits, 1)
        if self.active == "wide" and zoom > 1:
            crop_w = max(1, source_w // zoom)
            crop_h = max(1, source_h // zoom)
            x0 = (source_w - crop_w) // 2
            y0 = (source_h - crop_h) // 2
        else:
            x0, y0, crop_w, crop_h = 0, 0, source_w, source_h
        self.view_crop = (x0, y0, crop_w, crop_h)
        self.view_scale_x = DISPLAY_W / crop_w
        self.view_scale_y = DISPLAY_H / crop_h
        self.source_size = (source_w, source_h)
        crop = source[y0:y0 + crop_h, x0:x0 + crop_w]
        if crop_w == DISPLAY_W and crop_h == DISPLAY_H:
            # 绘制层不得修改解码器保存的原图；停帧重绘也从干净底图开始。
            return crop.copy()
        return cv2.resize(crop, (DISPLAY_W, DISPLAY_H),
                          interpolation=cv2.INTER_AREA)

    def _source_to_view(self, u: float, v: float) -> tuple[float, float]:
        x0, y0, _cw, _ch = self.view_crop
        return (u - x0) * self.view_scale_x, (v - y0) * self.view_scale_y

    def _angle_geometry(self):
        return {
            "yaw": (180, INPUT_Y, 110, 32),
            "pitch": (580, INPUT_Y, 110, 32),
        }

    def _angle_at(self, x, y):
        for name, rect in self._angle_geometry().items():
            bx, by, bw, bh = rect
            if bx <= x < bx + bw and by <= y < by + bh:
                return name
        return None

    def _offer_telemetry(self, sample):
        self.forwarder.offer(sample)
        self.binary_forwarder.offer(sample)

    def _forward_geometry(self, binary=False):
        x = DISPLAY_W - 440
        y = 124 if binary else 8
        return {
            "panel": (x, y, 432, 108),
            "ip": (x + 8, y + 40, 180, 28),
            "port": (x + 196, y + 40, 64, 28),
            "button": (x + 268, y + 40, 154, 28),
        }

    def _forward_at(self, x, y):
        for binary in (False, True):
            geometry = self._forward_geometry(binary)
            for name in ("ip", "port", "button"):
                bx, by, bw, bh = geometry[name]
                if bx <= x < bx + bw and by <= y < by + bh:
                    return binary, name
        return None, None

    def _toggle_forward(self, binary=False):
        forwarder = self.binary_forwarder if binary else self.forwarder
        prefix = "binary_forward" if binary else "forward"
        state = forwarder.snapshot()
        if state["active"]:
            forwarder.stop()
            return
        inputs = getattr(self, prefix + "_inputs")
        try:
            target = endpoint(inputs["ip"], inputs["port"])
        except ValueError as exc:
            forwarder.error = str(exc)
            return
        inputs.update(ip=target[0], port=str(target[1]))
        forwarder.start(*target)
        snapshot = self.client.forward_snapshot
        if not binary and snapshot is not None:
            sequence, received_mono, message, raw = snapshot
            forwarder.offer(TelemetrySample(sequence, received_mono, raw, message))

    def _draw_forward_panel(self, image, binary=False):
        prefix = "binary_forward" if binary else "forward"
        inputs = getattr(self, prefix + "_inputs")
        focus = getattr(self, prefix + "_focus")
        forwarder = self.binary_forwarder if binary else self.forwarder
        state = forwarder.snapshot()
        geometry = self._forward_geometry(binary)
        x, y, width, height = geometry["panel"]
        cv2.rectangle(image, (x, y), (x + width, y + height), (20, 20, 20), -1)
        cv2.rectangle(image, (x, y), (x + width, y + height), (190, 190, 190), 1)
        for name in ("ip", "port"):
            bx, by, bw, bh = geometry[name]
            active = focus == name
            cv2.rectangle(image, (bx, by), (bx + bw, by + bh), (35, 35, 35), -1)
            cv2.rectangle(image, (bx, by), (bx + bw, by + bh),
                          (0, 230, 255) if active else (190, 190, 190), 1)
            cv2.putText(image, inputs[name], (bx + 5, by + 19),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                        (255, 255, 255), 1, cv2.LINE_AA)
        bx, by, bw, bh = geometry["button"]
        cv2.rectangle(image, (bx, by), (bx + bw, by + bh),
                      (0, 110, 0) if state["active"] else (60, 60, 60), -1)
        cv2.rectangle(image, (bx, by), (bx + bw, by + bh), (200, 200, 200), 1)
        status = (state["error"] or
                  (f"已发送 {state['sent']} 包，丢弃 {state['dropped']} 包"
                   if state["active"] else "未发送"))
        if _HAVE_PIL:
            roi = image[y:y + height, x:x + width]
            items = [
                ("原始二进制报文" if binary else "艾晟报文", 8, 8,
                 (245, 245, 245), 17),
                ("IP", 8, 29, (190, 190, 190), 12),
                ("Port", 196, 29, (190, 190, 190), 12),
                (status, 8, 80, (190, 190, 190), 12),
            ]
            roi = self._texts(roi, items)
            pil = Image.fromarray(cv2.cvtColor(roi, cv2.COLOR_BGR2RGB))
            self._label_in_box(
                ImageDraw.Draw(pil),
                "停止发送" if state["active"] else
                ("发送二进制报文" if binary else "发送艾晟报文"),
                (bx - x, by - y, bw, bh), self._font(15), (255, 255, 255, 255))
            image[y:y + height, x:x + width] = cv2.cvtColor(
                np.asarray(pil), cv2.COLOR_RGB2BGR)
        else:
            cv2.putText(image, "RAW BINARY" if binary else "AISHENG JSON", (x + 8, y + 18),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (245, 245, 245), 1)
            cv2.putText(image, "STOP" if state["active"] else "SEND",
                        (bx + 30, by + 19), cv2.FONT_HERSHEY_SIMPLEX,
                        0.5, (255, 255, 255), 1)
            cv2.putText(image, status, (x + 8, y + 96),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (190, 190, 190), 1)
        return image

    def _panel_buttons(self):
        return button_layout(rows=self._labels(BUTTON_ROWS))

    def _joystick_at(self, x, y):
        return math.hypot(x - DISPLAY_W / 2.0, y - JOYSTICK_Y) <= JOYSTICK_RADIUS

    def _update_joystick(self, x, y):
        self.joystick_values = joystick_axes(x, y)
        yaw, pitch = self.joystick_values
        self.manual.set_velocity(MANUAL_MAX_RATE_DPS * yaw, MANUAL_MAX_RATE_DPS * pitch, hold=None)

    def _release_joystick(self):
        if self.joystick:
            self.manual.stop()
        self.joystick = False
        self.joystick_values = (0.0, 0.0)

    def _recreate_video(self):
        old = self.video
        old.close()
        time.sleep(0.2)
        self.video = VideoReceiver(self.args.rtsp_url, "active")
        self.last_source_seq = -1
        self.last_video_count = 0
        self.video_rate = 0.0

    def _sync_lens(self, frame: proto.TelemetryFrame | None) -> bool:
        """跟随已确认镜头（work_state bit4~3）；手动请求仍在等待确认时忽略旧镜头遥测。"""
        if frame is None:
            return False
        plugin_lens = proto.telemetry_lens(frame)
        if not getattr(self, "lens_synced", True) and not self.pending_video_restart:
            self.lens_synced = True
            if plugin_lens != self.active:
                self.active = plugin_lens
                self.telemetry_overlay = None
            return False
        if self.pending_video_restart:
            if plugin_lens != self.active:
                return False
        elif plugin_lens != self.active:
            self.active = plugin_lens
            self.last_cmd = ("已同步广角镜头"
                             if plugin_lens == "wide" else "已同步长焦镜头")
        else:
            return False
        self.lens_synced = True
        self.telemetry_overlay = None
        self._recreate_video()
        self.pending_video_restart = False
        return True

    def _unlock_if_locked(self):
        frame = getattr(self.client, "latest", None)
        if frame is not None and ((frame.status_control >> 5) & 0x7) <= 2:
            self.client.send(proto.CMD_FRAME_UNLOCK)
            closed = getattr(self.client, "_closed", None)
            if closed is not None:
                closed.wait(UNLOCK_SETTLE_WAIT_S)

    def _activate(self, action):
        self._release_joystick()
        if action == "unlock":
            self.client.send(proto.CMD_FRAME_UNLOCK)
            self.last_cmd = "已发送：解锁"
        elif action == "lock":
            self.client.send(proto.CMD_FRAME_LOCK)
            self.last_cmd = "已发送：电锁"
        elif action == "recenter":
            self._unlock_if_locked()
            self.client.send(proto.CMD_RECENTER)
            self.last_cmd = "已发送：归中"
        elif action == "cancel":
            self.client.send(proto.CMD_CANCEL_LOCK)
            self.last_cmd = "已发送：取消锁定"
        elif action == "auto":
            # 真实吊舱需先开启自主识别(0x3F)，电锁态需先解除电锁再开启自动锁定(0x5F)
            self.client.send(proto.CMD_AUTO_RECOGNITION_ON)
            self._unlock_if_locked()
            self.client.send(proto.CMD_AUTO_LOCK_ON)
            self.last_cmd = "已发送：自主识别 + 自动锁定"
        elif action == "auto_off":
            self.client.send(proto.CMD_AUTO_LOCK_OFF)
            self.client.send(proto.CMD_AUTO_RECOGNITION_OFF)
            self.last_cmd = "已发送：关闭自动锁定与识别"
        elif action in ("wide", "tele"):
            frame = getattr(self.client, "latest", None)
            current = proto.telemetry_lens(frame) if frame is not None else self.active
            if current == action:
                self.active = action
                self.last_cmd = ("当前已是广角镜头" if action == "wide" else "当前已是长焦镜头")
                return
            self.active = action
            self.last_source_seq = -1
            self.pending_video_restart = True
            # 真实吊舱 0x53 为无参翻转切换，只在目标镜头与当前不同步时发送
            self.client.send(proto.CMD_DETECTOR_SWITCH)
            self.last_cmd = ("已发送：切换广角镜头" if action == "wide" else "已发送：切换长焦镜头")
        elif action == "zoom_in":
            self.client.send(proto.CMD_ZOOM_IN)
            self.last_cmd = "已发送：变倍+"
        elif action == "zoom_out":
            self.client.send(proto.CMD_ZOOM_OUT)
            self.last_cmd = "已发送：变倍-"
        elif action == "send_angle":
            try:
                yaw = float(self.angle_inputs["yaw"])
                pitch = float(self.angle_inputs["pitch"])
            except ValueError:
                self.last_cmd = "指定角输入无效"
                return
            if not (YAW_LIMITS_DEG[0] <= yaw <= YAW_LIMITS_DEG[1]
                    and PITCH_LIMITS_DEG[0] <= pitch <= PITCH_LIMITS_DEG[1]):
                self.last_cmd = (
                    f"指定角超出限位：yaw {YAW_LIMITS_DEG[0]:+.0f}°～{YAW_LIMITS_DEG[1]:+.0f}°，"
                    f"pitch {PITCH_LIMITS_DEG[0]:+.0f}°～{PITCH_LIMITS_DEG[1]:+.0f}°"
                )
                return
            self._unlock_if_locked()
            self.client.send(proto.CMD_SPECIFIED_ANGLE,
                             p1=int(round(yaw * 100)), p2=int(round(pitch * 100)))
            self.last_cmd = f"指定角：yaw {yaw:.1f}  pitch {pitch:.1f}"
        elif action in ("zero_yaw", "zero_pitch"):
            frame = self.client.latest
            if frame is None:
                self.last_cmd = "无遥测，无法归零单轴"
                return
            self._unlock_if_locked()
            yaw = 0.0 if action == "zero_yaw" else frame.yaw_deg
            pitch = 0.0 if action == "zero_pitch" else frame.pitch_deg
            self.client.send(proto.CMD_SPECIFIED_ANGLE,
                             p1=int(round(yaw * 100)), p2=int(round(pitch * 100)))
            self.last_cmd = (f"Yaw归零：pitch {pitch:+.1f}"
                             if action == "zero_yaw" else
                             f"Pitch归零：yaw {yaw:+.1f}")
        elif action == "stop":
            self.manual.stop()
            frame = getattr(self.client, "latest", None)
            if frame is not None and ((frame.status_control2 >> 2) & 0x3) == 3:
                self.client.send(proto.CMD_AUTO_LOCK_OFF)
            self.client.send(proto.CMD_CANCEL_LOCK)
            self.last_cmd = "已停止：取消跟踪并归零速度"

    def _on_mouse(self, event, x, y, flags, _param):
        if event == cv2.EVENT_LBUTTONDOWN:
            binary, forward = self._forward_at(x, y)
            if forward == "button":
                self._toggle_forward(binary)
                return
            if forward in ("ip", "port"):
                prefix = "binary_forward" if binary else "forward"
                forwarder = self.binary_forwarder if binary else self.forwarder
                if forwarder.snapshot()["active"]:
                    forwarder.stop()
                setattr(self, prefix + "_focus", forward)
                setattr(self, prefix + "_selected", True)
                other = "forward" if binary else "binary_forward"
                setattr(self, other + "_focus", None)
                return
            self.forward_focus = None
            self.binary_forward_focus = None
            angle = self._angle_at(x, y)
            if angle is not None:
                self.angle_focus = angle
                self.angle_selected = True
                return
            self.angle_focus = None
            hit = hit_button(x, y, self.buttons)
            if hit is not None:
                self.pressed = (hit[0], hit[1])
                return
            if self._joystick_at(x, y):
                self.joystick = True
                self._update_joystick(x, y)
                return
            if y >= DISPLAY_H:
                return
        elif event == cv2.EVENT_MOUSEMOVE:
            hit = hit_button(x, y, self.buttons)
            self.hover = hit[0] if hit is not None else None
            if self.joystick:
                if flags & cv2.EVENT_FLAG_LBUTTON:
                    self._update_joystick(x, y)
                else:
                    self._release_joystick()
            return
        elif event == cv2.EVENT_LBUTTONUP:
            if self.pressed is not None:
                label, action = self.pressed
                self.pressed = None
                hit = hit_button(x, y, self.buttons)
                if hit is not None and hit[0] == label:
                    self._activate(action)
                return
            if self.joystick:
                self._release_joystick()
                return
            return
        if event != cv2.EVENT_LBUTTONDBLCLK:
            return
        if y >= DISPLAY_H:
            return
        frame = self.client.latest
        plugin_lens = proto.telemetry_lens(frame) if frame else self.active
        if plugin_lens != self.active:
            self.last_cmd = f"镜头切换中：显示 {self.active}，遥测 {plugin_lens}"
            return
        x0, y0, _cw, _ch = self.view_crop
        source = self.video.get()
        source_w = source.shape[1] if source is not None else WIDTH
        source_h = source.shape[0] if source is not None else HEIGHT
        u = (x0 + x / self.view_scale_x) * WIDTH / source_w
        v = (y0 + y / self.view_scale_y) * HEIGHT / source_h
        if not (0 <= u < WIDTH and 0 <= v < HEIGHT):
            return
        self._unlock_if_locked()
        self.client.send(proto.CMD_POINT_LOCK, p1=int(round(u)), p2=int(round(v)))
        self.last_cmd = f"双击锁定：{self.active} ({u:.0f},{v:.0f})"

    def _handle_key(self, key: int):
        prefix = ("forward" if self.forward_focus is not None else
                  "binary_forward" if self.binary_forward_focus is not None else None)
        if prefix is not None:
            focus_name = prefix + "_focus"
            selected_name = prefix + "_selected"
            inputs = getattr(self, prefix + "_inputs")
            binary = prefix == "binary_forward"
            focus = getattr(self, focus_name)
            forwarder = self.binary_forwarder if binary else self.forwarder
            if forwarder.snapshot()["active"]:
                forwarder.stop()
            if key == 27:
                setattr(self, focus_name, None)
                return
            if key == 13:
                self._toggle_forward(binary)
                setattr(self, focus_name, None)
                return
            if key == 9:
                order = ["ip", "port"]
                setattr(self, focus_name, order[(order.index(focus) + 1) % 2])
                setattr(self, selected_name, True)
                return
            if key == 8:
                text = inputs[focus]
                inputs[focus] = text[:-1] or "0"
                setattr(self, selected_name, False)
                return
            allowed = (ord(".") if focus == "ip" else None)
            if ord("0") <= key <= ord("9") or key == allowed:
                if getattr(self, selected_name):
                    inputs[focus] = ""
                    setattr(self, selected_name, False)
                text = inputs[focus]
                if key == ord(".") and "." in text:
                    return
                inputs[focus] = (text + chr(key))[:20]
                return
            return
        if self.angle_focus is not None:
            if key == 27:
                self.angle_focus = None
                return
            if key == 13:
                self._activate("send_angle")
                self.angle_focus = None
                return
            if key == 9:
                order = ["yaw", "pitch"]
                self.angle_focus = order[(order.index(self.angle_focus) + 1) % len(order)]
                self.angle_selected = True
                return
            if key == 8:
                text = self.angle_inputs[self.angle_focus]
                self.angle_inputs[self.angle_focus] = text[:-1] or "0"
                self.angle_selected = False
                return
            if key in (ord("."), ord("-")) or ord("0") <= key <= ord("9"):
                if self.angle_selected:
                    self.angle_inputs[self.angle_focus] = ""
                    self.angle_selected = False
                text = self.angle_inputs[self.angle_focus]
                if key == ord(".") and "." in text:
                    return
                if key == ord("-") and text:
                    return
                self.angle_inputs[self.angle_focus] = (text + chr(key))[:10]
                return
            return
        if key in (ord("q"), 27):
            self.running = False
            return
        self._release_joystick()
        if key == ord("u"):
            self._activate("unlock")
        elif key == ord("l"):
            self._activate("lock")
        elif key in (ord("r"), ord("h")):
            self._activate("recenter")
        elif key == ord("c"):
            self._activate("cancel")
        elif key == ord("o"):
            self._activate("auto")
        elif key == ord("p"):
            self._activate("auto_off")
        elif key == ord("i"):
            self.client.send(proto.CMD_AUTO_RECOGNITION_ON)
            self.last_cmd = "已发送：自主识别开"
        elif key == ord("I"):
            self.client.send(proto.CMD_AUTO_RECOGNITION_OFF)
            self.last_cmd = "已发送：自主识别关"
        elif key == ord("1"):
            self._activate("wide")
        elif key == ord("2"):
            self._activate("tele")
        elif key == ord("z"):
            self._activate("zoom_in")
        elif key == ord("Z"):
            self._activate("zoom_out")
        elif key == ord(" "):
            self._activate("stop")
        elif key in (ord("w"), 82):
            self.manual_pitch = MANUAL_MAX_RATE_DPS
            self.manual.set_velocity(self.manual_yaw, self.manual_pitch)
        elif key in (ord("s"), 84):
            self.manual_pitch = -MANUAL_MAX_RATE_DPS
            self.manual.set_velocity(self.manual_yaw, self.manual_pitch)
        elif key in (ord("a"), 81):
            self.manual_yaw = -MANUAL_MAX_RATE_DPS
            self.manual.set_velocity(self.manual_yaw, self.manual_pitch)
        elif key in (ord("d"), 83):
            self.manual_yaw = MANUAL_MAX_RATE_DPS
            self.manual.set_velocity(self.manual_yaw, self.manual_pitch)

    def _draw_text(self, image, text, x, y, color=(255, 255, 255), scale=0.55):
        cv2.putText(image, text, (x + 1, y + 1), cv2.FONT_HERSHEY_SIMPLEX,
                    scale, (0, 0, 0), 2, cv2.LINE_AA)
        cv2.putText(image, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX,
                    scale, color, 1, cv2.LINE_AA)

    def _overlay(self, image, frame: proto.TelemetryFrame | None):
        lines = []
        colors = []
        if frame is None:
            lines = ["无遥测"] if _HAVE_PIL else ["NO TELEMETRY"]
            colors = [(0, 0, 255)]
        else:
            servo = (frame.status_control >> 5) & 0x7
            tracking = bool(frame.work_state & 1)
            plugin_lens = proto.telemetry_lens(frame)
            stale = time.monotonic() - self.client.last_mono > 1.0
            servo_text = {
                0: "归中电锁", 1: "电锁", 2: "收藏电锁", 3: "地理跟踪",
                4: "自稳", 5: "随动", 6: "跟踪",
            }.get(servo, f"伺服{servo:03b}")
            mode_bits = (frame.status_control2 >> 2) & 0x3
            mode_text = {0: "手动", 1: "背景锁", 2: "自主识别", 3: "自动锁"}.get(
                mode_bits, f"模式{mode_bits:02b}")
            lens_cn = "广角" if self.active == "wide" else "长焦"
            plugin_cn = "广角" if plugin_lens == "wide" else "长焦"
            zoom_bits = frame.status_control2 & 0x3
            zoom = {1: 1, 2: 2, 3: 4}.get(zoom_bits, 1)
            if _HAVE_PIL:
                miss_text = (f"脱靶量: yaw {frame.yaw_misalignment_deg:+.2f}  "
                             f"pitch {frame.pitch_misalignment_deg:+.2f} °"
                             if tracking else "脱靶量: 无效（无有效跟踪）")
                gate_text = (f"波门: ({frame.gate_x},{frame.gate_y})  "
                             f"{frame.gate_w}x{frame.gate_h}"
                             if tracking else "波门: 无")
                lines = [
                    f"状态: {servo_text}   跟踪: {'是' if tracking else '否'}   "
                    f"模式: {mode_text}",
                    f"机械角: yaw {frame.yaw_deg:+.2f}  pitch {frame.pitch_deg:+.2f} °",
                    f"陀螺仪俯仰角速度: {frame.gyro_pitch_dps:+.2f} °/s（±20）",
                    f"陀螺仪偏航角速度: {frame.gyro_yaw_dps:+.2f} °/s（±20）",
                    f"俯仰视线角速度: {frame.pitch_los_dps:+.2f} °/s（±20）",
                    f"偏航视线角速度: {frame.yaw_los_dps:+.2f} °/s（±20）",
                    miss_text,
                    gate_text,
                    f"镜头: {lens_cn}   变倍: {zoom}x",
                    f"遥测 {self.tlm_rate:.1f} Hz   视频 {self.video_rate:.1f} fps",
                ]
            else:
                miss_text = (f"MISS yaw {frame.yaw_misalignment_deg:+.2f} "
                             f"pitch {frame.pitch_misalignment_deg:+.2f} deg"
                             if tracking else "MISS invalid")
                gate_text = (f"GATE ({frame.gate_x},{frame.gate_y}) "
                             f"{frame.gate_w}x{frame.gate_h}" if tracking else "GATE none")
                lines = [
                    f"STATE {servo_text}  TRACK {tracking}  "
                    f"{'AUTO' if frame.autonomous else 'MANUAL'}",
                    f"ANGLE yaw {frame.yaw_deg:+.2f} pitch {frame.pitch_deg:+.2f} deg",
                    f"GYRO PITCH RATE {frame.gyro_pitch_dps:+.2f} dps (+-20)",
                    f"GYRO YAW RATE {frame.gyro_yaw_dps:+.2f} dps (+-20)",
                    f"LOS PITCH RATE {frame.pitch_los_dps:+.2f} dps (+-20)",
                    f"LOS YAW RATE {frame.yaw_los_dps:+.2f} dps (+-20)",
                    miss_text,
                    gate_text,
                    f"LENS {lens_cn} ZOOM {zoom}x",
                    f"TLM {self.tlm_rate:.1f} Hz VIDEO {self.video_rate:.1f} fps",
                ]
            colors = [(0, 255, 255)] * len(lines)
            colors[0] = (0, 255, 0) if tracking else (0, 255, 255)
            if plugin_lens != self.active:
                lines.append(f"镜头切换中: 显示 {lens_cn} / 插件 {plugin_cn}"
                             if _HAVE_PIL else
                             f"LENS SWITCH display {lens_cn} plugin {plugin_cn}")
                colors.append((0, 165, 255))
            if stale:
                lines.append("遥测超时" if _HAVE_PIL else "TELEMETRY STALE")
                colors.append((0, 0, 255))
            # 检测框（红）与锁定框（白十字）由导引头 RTSP 视频流直接烧录，客户端不再重复绘制。
        if self.joystick:
            yaw, pitch = self.joystick_values
            lines.append(f"摇杆: yaw {20 * yaw:+.1f}  pitch {20 * pitch:+.1f} °/s"
                         if _HAVE_PIL else
                         f"JOYSTICK yaw {20 * yaw:+.1f} pitch {20 * pitch:+.1f} dps")
            colors.append((255, 255, 0))
        else:
            yaw_cmd = self.angle_inputs["yaw"]
            pitch_cmd = self.angle_inputs["pitch"]
            lines.append(f"指定角输入: yaw {yaw_cmd}  pitch {pitch_cmd}"
                         if _HAVE_PIL else
                         f"CMD yaw {yaw_cmd} pitch {pitch_cmd}")
            colors.append((255, 255, 0))
        if self.last_cmd:
            lines.append(self.last_cmd)
            colors.append((0, 255, 0))
        if _HAVE_PIL:
            now = time.monotonic()
            if (self.telemetry_overlay is None
                    or now - self.telemetry_overlay_time >= 0.2):
                self.telemetry_overlay = self._build_telemetry_overlay(lines, colors)
                self.telemetry_overlay_time = now
            image = self._composite_rgba(image, self.telemetry_overlay)
        else:
            y = 26
            for text, color in zip(lines, colors):
                self._draw_text(image, text, 12, y, color, 0.55)
                y += 24
        cv2.drawMarker(image, (DISPLAY_W // 2, DISPLAY_H // 2),
                       (0, 255, 255), cv2.MARKER_CROSS, 24, 1)
        image = self._draw_forward_panel(image)
        return self._draw_forward_panel(image, binary=True)

    def _panel(self, image, frame: proto.TelemetryFrame | None):
        panel = np.full((PANEL_H, DISPLAY_W, 3), 28, dtype=np.uint8)
        buttons = self._panel_buttons()
        self.buttons = buttons
        servo = (frame.status_control >> 5) & 0x7 if frame else -1
        auto = bool(frame.autonomous) if frame else False
        for label, action, rect in buttons:
            x, y, width, height = rect
            y -= DISPLAY_H
            active = ((action == "wide" and self.active == "wide")
                      or (action == "tele" and self.active == "tele")
                      or (action == "auto" and auto)
                      or (action == "lock" and servo == 1))
            bg = (0, 110, 0) if active else (60, 60, 60)
            if action == "stop":
                bg = (0, 0, 120)
            if self.hover == label:
                bg = (110, 110, 110) if not active else (0, 150, 0)
            if self.pressed is not None and self.pressed[0] == label:
                bg = (0, 150, 0)
            cv2.rectangle(panel, (x, y), (x + width, y + height), bg, -1)
            cv2.rectangle(panel, (x, y), (x + width, y + height),
                          (200, 200, 200), 1)
        cx, cy = DISPLAY_W // 2, JOYSTICK_Y - DISPLAY_H
        cv2.circle(panel, (cx, cy), JOYSTICK_RADIUS, (150, 150, 150), 1, cv2.LINE_AA)
        cv2.line(panel, (cx - JOYSTICK_RADIUS, cy),
                 (cx + JOYSTICK_RADIUS, cy), (80, 80, 80), 1)
        cv2.line(panel, (cx, cy - JOYSTICK_RADIUS),
                 (cx, cy + JOYSTICK_RADIUS), (80, 80, 80), 1)
        x, y = self.joystick_values if self.joystick else (0.0, 0.0)
        cv2.circle(panel, (int(cx + x * JOYSTICK_RADIUS),
                           int(cy - y * JOYSTICK_RADIUS)),
                   11, (0, 200, 255), -1, cv2.LINE_AA)
        for name, (bx, by, bw, bh) in self._angle_geometry().items():
            by -= DISPLAY_H
            active = self.angle_focus == name
            cv2.rectangle(panel, (bx, by), (bx + bw, by + bh),
                          (35, 35, 35), -1)
            cv2.rectangle(panel, (bx, by), (bx + bw, by + bh),
                          (0, 230, 255) if active else (190, 190, 190), 1)
            cv2.putText(panel, self.angle_inputs[name], (bx + 6, by + 23),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                        (255, 255, 255), 1, cv2.LINE_AA)
        if self.panel_labels is not None:
            self._composite_rgba(panel, self.panel_labels)
        else:
            for label, _action, rect in buttons:
                cv2.putText(panel, label, (rect[0] + 6, rect[1] - DISPLAY_H + 23),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                            (255, 255, 255), 1, cv2.LINE_AA)
            cv2.putText(panel, "YAW / PITCH", (cx - 60, cy + JOYSTICK_RADIUS + 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (230, 230, 230), 1, cv2.LINE_AA)
            cv2.putText(panel, "set angle on sliders then SEND ANGLE | double-click to lock | space stop | Q quit",
                        (12, PANEL_H - 12), cv2.FONT_HERSHEY_SIMPLEX,
                        0.45, (230, 230, 230), 1, cv2.LINE_AA)
        return np.vstack((image, panel))

    def run(self):
        cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
        cv2.moveWindow(WINDOW, 0, 0)
        try:
            cv2.setWindowProperty(WINDOW, cv2.WND_PROP_TOPMOST, 1)
        except cv2.error:
            pass
        cv2.setMouseCallback(WINDOW, self._on_mouse)
        # 真实吊舱 0x53 为无参翻转，启动时由遥测 work_state bit4~3 同步镜头，不盲发切换指令。
        last_display_time = 0.0
        try:
            while self.running:
                receiver = self.video
                source = receiver.get()
                frame = self.client.latest
                new_frame = receiver.seq != self.last_source_seq
                if self._sync_lens(frame):
                    continue
                # 视频暂停或尚未到帧时，也保持遥测、输入框和按钮响应。
                if new_frame or time.monotonic() - last_display_time >= 1.0 / 30.0:
                    last_display_time = time.monotonic()
                    self.last_source_seq = receiver.seq
                    if source is None:
                        display = np.zeros((DISPLAY_H, DISPLAY_W, 3), dtype=np.uint8)
                        self.view_crop = (0, 0, WIDTH, HEIGHT)
                        self.view_scale_x = DISPLAY_W / WIDTH
                        self.view_scale_y = DISPLAY_H / HEIGHT
                        self.source_size = (WIDTH, HEIGHT)
                        self._draw_text(display, f"NO VIDEO ({self.active.upper()})",
                                        12, 60, (0, 0, 255), 0.8)
                    else:
                        display = self._view_geometry(source, frame)
                    display = self._overlay(display, frame)
                    display = self._panel(display, frame)
                    plugin_lens = proto.telemetry_lens(frame) if frame else self.active
                    if (self.args.snapshot and not self.snapshot_saved
                            and source is not None and frame is not None
                            and plugin_lens == self.active
                            and self.video_rate >= 25 and self.tlm_rate >= 45):
                        Path(self.args.snapshot).parent.mkdir(parents=True, exist_ok=True)
                        cv2.imwrite(self.args.snapshot, display)
                        print(f"已保存上位机截图：{self.args.snapshot}", flush=True)
                        self.snapshot_saved = True
                    cv2.imshow(WINDOW, display)
                    if not self.window_moved:
                        cv2.moveWindow(WINDOW, 0, 0)
                        self.window_moved = True
                    self.display_count += 1
                now = time.monotonic()
                if now - self.last_rate_time >= 1.0:
                    self.tlm_rate = (self.client.count - self.last_tlm_count) / (now - self.last_rate_time)
                    self.video_rate = (receiver.count - self.last_video_count) / (now - self.last_rate_time)
                    self.display_rate = self.display_count / (now - self.last_rate_time)
                    self.last_tlm_count = self.client.count
                    self.last_video_count = receiver.count
                    self.display_count = 0
                    self.last_rate_time = now
                    self.telemetry_overlay = None
                if now - self.last_log_time >= 5.0:
                    print(f"速率：遥测 {self.tlm_rate:.1f} Hz，解码 {self.video_rate:.1f} fps，"
                          f"显示 {self.display_rate:.1f} fps", flush=True)
                    self.last_log_time = now
                key = cv2.waitKey(5) & 0xFF
                if key != 255:
                    self._handle_key(key)
        except KeyboardInterrupt:
            pass
        finally:
            self.running = False
            self.forwarder.close()
            self.binary_forwarder.close()
            self.manual.close()
            self.video.close()
            self.client.close()
            cv2.destroyAllWindows()


def run_selftest(args) -> int:
    client = TelemetryClient(args.host, args.control_port)
    video = VideoReceiver(args.rtsp_url, "active")
    ok = True
    try:
        deadline = time.monotonic() + args.selftest
        while time.monotonic() < deadline and client.latest is None:
            time.sleep(0.1)
        if client.latest is None:
            print("自检失败：没有遥测")
            return 1
        start = time.monotonic()
        c0, v0 = client.count, video.count
        time.sleep(min(3.0, max(1.0, args.selftest)))
        elapsed = time.monotonic() - start
        rate = (client.count - c0) / elapsed
        video_frames = video.count - v0
        codec = video.codec or "unknown"
        print(f"遥测 {rate:.1f} Hz，RTSP 视频({codec}) {video_frames} 帧")
        if rate < args.selftest_min_rate:
            print(f"自检失败：遥测低于 {args.selftest_min_rate:.0f} Hz")
            ok = False
        elif rate < 45.0:
            print("提示：遥测低于 45 Hz（额定状态上报频率 50 Hz，仿真受渲染负载影响）")
        if video_frames <= 0:
            print("自检失败：RTSP 视频没有解码帧")
            ok = False
        if not args.selftest_readonly:
            client.send(proto.CMD_FRAME_UNLOCK)
            time.sleep(0.5)
            frame = client.latest
            servo = (frame.status_control >> 5) & 0x7 if frame else -1
            print(f"解锁后伺服状态 {servo:03b}" if servo >= 0 else "解锁后无遥测")
            if servo != 4:
                print("自检失败：解锁后不是自稳状态")
                ok = False
            client.send(proto.CMD_SPECIFIED_ANGLE, p1=500, p2=300)
            time.sleep(1.5)
            client.send(proto.CMD_RECENTER)
            time.sleep(0.5)
        print("自检通过" if ok else "自检失败")
        return 0 if ok else 1
    finally:
        video.close()
        client.close()


def parse_args() -> argparse.Namespace:
    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument("--config", default=str(ROOT / "ground_station" / "config.ini"))
    pre_args, _ = pre.parse_known_args()
    config = configparser.ConfigParser()
    config.read(pre_args.config, encoding="utf-8")

    def get(section, key, default):
        return config.get(section, key, fallback=default)

    def getint(section, key, default):
        try:
            return config.getint(section, key, fallback=default)
        except ValueError:
            return default

    def getbool(section, key, default):
        try:
            return config.getboolean(section, key, fallback=default)
        except ValueError:
            return default

    parser = argparse.ArgumentParser(description="aisheng-d65 上位机")
    parser.add_argument("--config", default=pre_args.config)
    parser.add_argument("--host", default=get("network", "host",
                                              get("network", "ip", "127.0.0.1")))
    parser.add_argument("--control-port", type=int,
                        default=getint("network", "control_port", 8001))
    parser.add_argument("--forward-host",
                        default=get("forward", "ip", "127.0.0.1"),
                        help="发送艾晟报文面板的默认目的 IP，按发送按钮后才转发")
    parser.add_argument("--forward-port", type=int,
                        default=getint("forward", "port", 9100),
                        help="发送艾晟报文面板的默认目的 UDP 端口")
    parser.add_argument("--binary-forward-host",
                        default=get("binary_forward", "ip", "127.0.0.1"),
                        help="发送二进制报文面板的默认目的 IP")
    parser.add_argument("--binary-forward-port", type=int,
                        default=getint("binary_forward", "port", 9000),
                        help="发送二进制报文面板的默认目的 UDP 端口")
    parser.add_argument("--rtsp-url",
                        default=get("video", "rtsp_url",
                                    "rtsp://127.0.0.1:8554/aisheng_d65_1"),
                        help="固定 RTSP URL，广角/长焦共用")
    parser.add_argument("--lens", choices=("wide", "tele"),
                        default=get("session", "lens", "wide"),
                        help="启动时激活的镜头")
    parser.add_argument("--no-lens-switch", action="store_true",
                        default=getbool("session", "no_lens_switch", False),
                        help="启动时不发送镜头切换命令")
    parser.add_argument("--snapshot", default="", help="保存一张上位机显示截图后继续运行")
    parser.add_argument("--selftest", type=float, default=0.0,
                        help="无界面自检秒数；>0 时不打开窗口")
    parser.add_argument("--selftest-min-rate", type=float, default=40.0,
                        help="自检允许的最低遥测频率 Hz")
    parser.add_argument("--selftest-readonly", action="store_true",
                        help="自检仅校验 TCP 遥测和 RTSP 解码，不发送运动指令")
    parser.add_argument("--save-config", action="store_true",
                        help="把当前连接/视频/镜头配置写回 --config 后退出")
    return parser.parse_args()


def save_config(args: argparse.Namespace) -> None:
    config = configparser.ConfigParser()
    config["network"] = {
        "host": args.host,
        "control_port": str(args.control_port),
    }
    config["forward"] = {
        "ip": args.forward_host,
        "port": str(args.forward_port),
    }
    config["binary_forward"] = {
        "ip": args.binary_forward_host,
        "port": str(args.binary_forward_port),
    }
    config["video"] = {
        "rtsp_url": args.rtsp_url,
    }
    config["session"] = {
        "lens": args.lens,
        "no_lens_switch": "true" if args.no_lens_switch else "false",
    }
    path = Path(args.config)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as handle:
        handle.write("# 地面站作为 TCP 客户端主动连接导引头/网关的控制与遥测端口（默认 TCP 8001）。\n")
        handle.write("# [network] 指定导引头/网关地址和控制端口。\n")
        handle.write("# [forward] 仅设置艾晟报文面板默认目的地址，按发送按钮后才转发。\n")
        handle.write("# [binary_forward] 设置原始二进制报文面板默认目的地址。\n")
        handle.write("# [video] 为共用 RTSP 视频地址；[session] 为启动镜头与切换选项。\n")
        config.write(handle)
    print(f"配置已保存：{path}", flush=True)


if __name__ == "__main__":
    args = parse_args()
    if args.save_config:
        save_config(args)
        sys.exit(0)
    try:
        if args.selftest > 0:
            sys.exit(run_selftest(args))
        GCS(args).run()
    except HardwareVideoError as exc:
        print(f"地面站视频硬件解码前置条件未满足：{exc}", file=sys.stderr, flush=True)
        sys.exit(2)
