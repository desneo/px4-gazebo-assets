#!/usr/bin/env python3
"""HF-2603 两轴导引头中文地面站：NVDEC RTSP 视频、32B 二进制 TCP 通信与双路外发。"""
from __future__ import annotations

import argparse
import configparser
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
except Exception:  # noqa: BLE001
    Image = ImageDraw = ImageFont = None
    _HAVE_PIL = False

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from common import protocol as proto  # noqa: E402
from common.hardware import HardwareVideoError, require_nvcodec  # noqa: E402
from ground_station.forward import TelemetryForwarder, TelemetrySample, endpoint  # noqa: E402

try:
    import gi
    gi.require_version("Gst", "1.0")
    from gi.repository import Gst
    Gst.init(None)
except Exception:  # noqa: BLE001
    Gst = None

WINDOW = "HF-2603 导引头地面站"
DISPLAY_W = 860
DISPLAY_H = 540
PANEL_H = 210
BUTTON_W = 132
BUTTON_H = 36
BUTTON_GAP = 10

BUTTON_ROW = (
    ("锁定目标", "lock_target"),
    ("解除锁定", "unlock"),
    ("识别开", "recog_on"),
    ("识别关", "recog_off"),
    ("框架归中", "recenter"),
    ("空指令", "noop"),
)
BUTTON_ROW_EN = (
    ("LOCK", "lock_target"),
    ("UNLOCK", "unlock"),
    ("RECOG ON", "recog_on"),
    ("RECOG OFF", "recog_off"),
    ("HOME", "recenter"),
    ("NOOP", "noop"),
)

FONT_CANDIDATES = (
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/opentype/noto/NotoSansCJKsc-Regular.otf",
    "/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
)


def _load_font(size: int):
    if not _HAVE_PIL:
        return None
    for path in FONT_CANDIDATES:
        if Path(path).is_file():
            try:
                return ImageFont.truetype(path, size)
            except Exception:  # noqa: BLE001
                continue
    return ImageFont.load_default()


def button_layout(display_w: int = DISPLAY_W, display_h: int = DISPLAY_H, row=BUTTON_ROW):
    width = min(BUTTON_W, max(72, (display_w - (len(row) + 1) * BUTTON_GAP) // len(row)))
    total = len(row) * width + (len(row) - 1) * BUTTON_GAP
    x0 = (display_w - total) // 2
    y = display_h + 14
    result = []
    for idx, (label, action) in enumerate(row):
        result.append((label, action, (x0 + idx * (width + BUTTON_GAP), y, width, BUTTON_H)))
    return result


def forward_panel_rects(display_w: int = DISPLAY_W):
    """右上角独立双路转发面板按钮区域。"""
    panel_w = 270
    x0 = display_w - panel_w - 10
    y0 = 10
    return {
        "panel": (x0, y0, panel_w, 128),
        "json_btn": (x0 + 10, y0 + 28, panel_w - 20, 32),
        "bin_btn": (x0 + 10, y0 + 82, panel_w - 20, 32),
    }


def hit_rect(x: int, y: int, rect: tuple[int, int, int, int]) -> bool:
    rx, ry, rw, rh = rect
    return rx <= x < rx + rw and ry <= y < ry + rh


class VideoReceiver:
    def __init__(self, url: str, name: str = "hf2603"):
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
        src.set_property("protocols", 1)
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
        caps_bgr.set_property("caps", Gst.Caps.from_string("video/x-raw,format=BGR"))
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
        if structure.get_name() != "application/x-rtp" or structure.get_string("media") != "video":
            return
        encoding = (structure.get_string("encoding-name") or "").upper()
        if encoding not in ("H264", "AVC"):
            return
        depay = Gst.ElementFactory.make("rtph264depay", None)
        parse = Gst.ElementFactory.make("h264parse", None)
        decoder = Gst.ElementFactory.make("nvh264dec", None)
        if not (depay and parse and decoder):
            print("[video] 缺少 NVIDIA H.264 硬件解码插件 nvh264dec", flush=True)
            return
        for element in (depay, parse, decoder):
            self.pipeline.add(element)
            element.sync_state_with_parent()
        depay.link(parse)
        parse.link(decoder)
        decoder.link(self._scale)
        if pad.link(depay.get_static_pad("sink")) == Gst.PadLinkReturn.OK:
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
                frame = np.frombuffer(info.data, dtype=np.uint8).reshape(height, width, 3).copy()
            finally:
                buf.unmap(info)
            self.latest = frame
            if self.count == 0:
                print(f"[video:{self.name}] 首帧 {self.codec} {width}x{height}", flush=True)
            self.count += 1
            self.seq += 1
            self.last_mono = time.monotonic()

    def get(self):
        return self.latest

    def close(self):
        self.closing = True
        self.pipeline.set_state(Gst.State.NULL)


class TelemetryClient:
    """TCP 客户端：连接 HF-2603 网关 8001 端口，接收 32B 状态帧并下发 32B 指令帧。"""

    def __init__(self, host: str, control_port: int, *, on_telemetry=None):
        self.host = host
        self.control_port = control_port
        self.on_telemetry = on_telemetry
        self.lock = threading.Lock()
        self.tx_lock = threading.Lock()
        self.sock: socket.socket | None = None
        self.connected = False
        self.closing = False
        self.rx_count = 0
        self.tx_count = 0
        self.frame_seq = 0
        self.latest: proto.TelemetryFrame | None = None
        self.latest_raw: bytes = b""
        self.latest_mono = 0.0
        self.parser = proto.telemetry_stream_parser()
        self.thread = threading.Thread(target=self._rx_loop, daemon=True)
        self.thread.start()

    def _connect(self) -> socket.socket | None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(1.0)
        try:
            sock.connect((self.host, self.control_port))
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.settimeout(0.25)
            return sock
        except OSError:
            sock.close()
            return None

    def _rx_loop(self):
        while not self.closing:
            sock = self._connect()
            if sock is None:
                time.sleep(0.3)
                continue
            with self.lock:
                self.sock = sock
                self.connected = True
                self.parser.clear()
            while not self.closing:
                try:
                    chunk = sock.recv(4096)
                except socket.timeout:
                    continue
                except OSError:
                    break
                if not chunk:
                    break
                frames = self.parser.feed(chunk)
                now = time.monotonic()
                for parsed, raw in frames:
                    with self.lock:
                        self.rx_count += 1
                        seq = self.rx_count
                        self.latest = parsed
                        self.latest_raw = raw
                        self.latest_mono = now
                    if self.on_telemetry is not None:
                        self.on_telemetry(parsed, raw, seq, now)
            with self.lock:
                if self.sock is sock:
                    self.sock = None
                    self.connected = False
            try:
                sock.close()
            except OSError:
                pass
            if not self.closing:
                time.sleep(0.3)

    def send_command(self, command: int) -> bool:
        with self.tx_lock:
            with self.lock:
                sock = self.sock
                self.frame_seq = (self.frame_seq + 1) & 0xFFFF
                seq = self.frame_seq
            if sock is None:
                return False
            payload = proto.encode_control(proto.ControlFrame(command=command, frame_count=seq))
            try:
                sock.sendall(payload)
                with self.lock:
                    self.tx_count += 1
                return True
            except OSError:
                return False

    def snapshot(self):
        with self.lock:
            return {
                "connected": self.connected,
                "rx_count": self.rx_count,
                "tx_count": self.tx_count,
                "latest": self.latest,
                "latest_mono": self.latest_mono,
            }

    def close(self):
        self.closing = True
        with self.lock:
            sock = self.sock
            self.sock = None
            self.connected = False
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass
        self.thread.join(timeout=1.0)


def render_canvas(
    frame_bgr: np.ndarray | None,
    tele: proto.TelemetryFrame | None,
    *,
    connected: bool,
    rx_count: int,
    status_msg: str,
    json_fwd_snap: dict,
    bin_fwd_snap: dict,
    json_target: tuple[str, int],
    bin_target: tuple[str, int],
    buttons,
    fwd_rects: dict,
) -> np.ndarray:
    canvas = np.full((DISPLAY_H + PANEL_H, DISPLAY_W, 3), (32, 34, 38), dtype=np.uint8)
    if frame_bgr is not None and frame_bgr.shape[:2] == (DISPLAY_H, DISPLAY_W):
        canvas[:DISPLAY_H, :DISPLAY_W] = frame_bgr
    elif frame_bgr is not None:
        canvas[:DISPLAY_H, :DISPLAY_W] = cv2.resize(frame_bgr, (DISPLAY_W, DISPLAY_H))
    else:
        canvas[:DISPLAY_H, :DISPLAY_W] = (24, 28, 34)

    # 左上角遥测与状态卡片
    overlay = canvas.copy()
    cv2.rectangle(overlay, (10, 10), (315, 228), (18, 22, 28), -1)
    fx, fy, fw, fh = fwd_rects["panel"]
    cv2.rectangle(overlay, (fx, fy), (fx + fw, fy + fh), (18, 22, 28), -1)
    canvas = cv2.addWeighted(overlay, 0.72, canvas, 0.28, 0.0)
    cv2.rectangle(canvas, (10, 10), (315, 228), (78, 92, 110), 1)
    cv2.rectangle(canvas, (fx, fy), (fx + fw, fy + fh), (78, 92, 110), 1)

    # 底部控制按钮
    for _label, action, (bx, by, bw, bh) in buttons:
        fill = (45, 92, 62) if action == "lock_target" else (
            (55, 65, 95) if action == "recenter" else (52, 56, 64)
        )
        cv2.rectangle(canvas, (bx, by), (bx + bw, by + bh), fill, -1)
        cv2.rectangle(canvas, (bx, by), (bx + bw, by + bh), (110, 120, 136), 1)

    # 右上角双路转发按钮
    for key, active in (("json_btn", json_fwd_snap["active"]), ("bin_btn", bin_fwd_snap["active"])):
        bx, by, bw, bh = fwd_rects[key]
        color = (42, 130, 62) if active else (58, 62, 70)
        cv2.rectangle(canvas, (bx, by), (bx + bw, by + bh), color, -1)
        cv2.rectangle(canvas, (bx, by), (bx + bw, by + bh), (120, 132, 148), 1)

    # 底部状态指示灯条
    led_y = DISPLAY_H + 74
    leds = [
        ("搜索", bool(tele is not None and not tele.tracking_state)),
        ("跟踪", bool(tele is not None and tele.tracking_state)),
        ("跟踪有效", bool(tele is not None and tele.tracking_valid)),
        ("识别开", bool(tele is not None and tele.recognition_enabled)),
        ("未击发", bool(tele is not None and not tele.fired)),
        ("无故障", bool(tele is not None and tele.fault_code == 0)),
    ]
    for idx, (_name, on) in enumerate(leds):
        lx = 24 + idx * 136
        color = (50, 195, 80) if on else (62, 66, 72)
        cv2.circle(canvas, (lx + 10, led_y + 10), 8, color, -1)
        cv2.circle(canvas, (lx + 10, led_y + 10), 8, (180, 190, 200), 1)

    # 限位预警条
    near_limit = bool(
        tele is not None and (abs(tele.yaw_deg) >= 12.0 or abs(tele.pitch_deg) >= 12.0)
    )
    if near_limit:
        cv2.rectangle(canvas, (14, DISPLAY_H + 106), (DISPLAY_W - 14, DISPLAY_H + 136), (35, 50, 175), -1)

    if _HAVE_PIL:
        pil_img = Image.fromarray(cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB))
        draw = ImageDraw.Draw(pil_img)
        font_sm = _load_font(15)
        font_md = _load_font(16)
        link_txt = f"TCP 已连接 (收帧 {rx_count})" if connected else "TCP 等待连接..."
        draw.text((20, 16), f"HF-2603 两轴导引头 | {link_txt}", fill=(240, 246, 255), font=font_sm)
        if tele is not None:
            mode_str = "跟踪" if tele.tracking_state else "搜索"
            valid_str = "有效" if tele.tracking_valid else "无效"
            rec_str = "开" if tele.recognition_enabled else "关"
            lines = [
                f"状态: {mode_str} / 跟踪{valid_str} / 识别{rec_str}",
                f"框架角: 偏航 {tele.yaw_deg:+6.2f}°  俯仰 {tele.pitch_deg:+6.2f}° (±13°)",
                f"视线速率: 偏航 {tele.yaw_los_dps:+6.2f}  俯仰 {tele.pitch_los_dps:+6.2f} °/s",
                f"失调角: 偏航 {tele.yaw_misalignment_deg:+6.2f}°  俯仰 {tele.pitch_misalignment_deg:+6.2f}°",
                f"波门(2448×2048): {tele.tracking_gate_w} × {tele.tracking_gate_h} px",
                f"版本 {tele.version:.2f}  编号 {tele.product_id}  故障 0x{tele.fault_code:02X}",
                f"帧计数 {tele.frame_count}  采集/发送 {tele.image_timestamp_ms}/{tele.send_timestamp_ms} ms",
            ]
        else:
            lines = ["等待 HF-2603 32B 状态反馈帧..."]
        for i, line in enumerate(lines):
            draw.text((20, 42 + i * 24), line, fill=(220, 232, 245), font=font_sm)

        # 右上角双路转发
        draw.text((fx + 10, fy + 6), "独立遥测转发（默认关闭）", fill=(235, 242, 252), font=font_sm)
        j_txt = (f"JSON外发: 开 ({json_fwd_snap['sent']})"
                 if json_fwd_snap["active"] else f"JSON外发: 关 -> {json_target[0]}:{json_target[1]}")
        b_txt = (f"32B原始帧: 开 ({bin_fwd_snap['sent']})"
                 if bin_fwd_snap["active"] else f"32B原始帧: 关 -> {bin_target[0]}:{bin_target[1]}")
        jb = fwd_rects["json_btn"]
        bb = fwd_rects["bin_btn"]
        draw.text((jb[0] + 8, jb[1] + 6), j_txt, fill=(245, 248, 255), font=font_sm)
        draw.text((bb[0] + 8, bb[1] + 6), b_txt, fill=(245, 248, 255), font=font_sm)

        for label, _action, (bx, by, bw, bh) in buttons:
            draw.text((bx + 18, by + 8), label, fill=(245, 248, 255), font=font_md)
        for idx, (name, _on) in enumerate(leds):
            lx = 24 + idx * 136
            draw.text((lx + 24, led_y + 1), name, fill=(220, 228, 236), font=font_sm)
        if near_limit:
            draw.text((24, DISPLAY_H + 112), "警告：框架角接近 ±13° 软限位，请注意避免碰框！",
                      fill=(255, 240, 220), font=font_md)
        draw.text((20, DISPLAY_H + 150), f"提示：{status_msg}", fill=(205, 218, 232), font=font_sm)
        draw.text((20, DISPLAY_H + 178), "快捷键：L 锁定 | U 解锁 | R 归中 | D 切换识别 | Q/Esc 退出",
                  fill=(160, 175, 192), font=font_sm)
        canvas = cv2.cvtColor(np.asarray(pil_img), cv2.COLOR_RGB2BGR)
    else:
        for label, _action, (bx, by, bw, bh) in button_layout(DISPLAY_W, DISPLAY_H, BUTTON_ROW_EN):
            cv2.putText(canvas, label, (bx + 10, by + 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (240, 240, 240), 1)
    return canvas


def load_config(path: Path) -> configparser.ConfigParser:
    cfg = configparser.ConfigParser()
    if path.is_file():
        cfg.read(path, encoding="utf-8")
    return cfg


def save_config(path: Path, *, host: str, control_port: int, rtsp_url: str,
                fwd_ip: str, fwd_port: int, bin_ip: str, bin_port: int) -> None:
    cfg = configparser.ConfigParser()
    cfg["network"] = {"host": host, "control_port": str(control_port)}
    cfg["forward"] = {"ip": fwd_ip, "port": str(fwd_port)}
    cfg["binary_forward"] = {"ip": bin_ip, "port": str(bin_port)}
    cfg["video"] = {"rtsp_url": rtsp_url}
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as fh:
        cfg.write(fh)


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=ROOT / "ground_station/config.ini")
    parser.add_argument("--host")
    parser.add_argument("--control-port", type=int)
    parser.add_argument("--rtsp-url")
    parser.add_argument("--no-video", action="store_true")
    parser.add_argument("--forward-host")
    parser.add_argument("--forward-port", type=int)
    parser.add_argument("--binary-forward-host")
    parser.add_argument("--binary-forward-port", type=int)
    parser.add_argument("--selftest", type=float, default=0.0,
                        help="无界面自检持续秒数（验证 32B 遥测频率与硬件解码）")
    parser.add_argument("--snapshot", type=Path, help="保存一张界面截图后退出")
    parser.add_argument("--save-config", action="store_true")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    cfg = load_config(args.config)
    host = args.host or cfg.get("network", "host", fallback="127.0.0.1")
    control_port = args.control_port or cfg.getint("network", "control_port", fallback=8001)
    rtsp_url = args.rtsp_url or cfg.get("video", "rtsp_url", fallback="rtsp://127.0.0.1:8554/hf_2603_1")
    fwd_ip = args.forward_host or cfg.get("forward", "ip", fallback="127.0.0.1")
    fwd_port = args.forward_port or cfg.getint("forward", "port", fallback=9100)
    bin_ip = args.binary_forward_host or cfg.get("binary_forward", "ip", fallback="127.0.0.1")
    bin_port = args.binary_forward_port or cfg.getint("binary_forward", "port", fallback=9000)

    if args.save_config:
        save_config(
            args.config, host=host, control_port=control_port, rtsp_url=rtsp_url,
            fwd_ip=fwd_ip, fwd_port=fwd_port, bin_ip=bin_ip, bin_port=bin_port,
        )

    json_fwd = TelemetryForwarder(binary=False)
    bin_fwd = TelemetryForwarder(binary=True)

    def on_telemetry(parsed: proto.TelemetryFrame, raw: bytes, seq: int, mono: float):
        sample = TelemetrySample(
            sequence=seq,
            received_monotonic=mono,
            raw=raw,
            message=proto.telemetry_to_json_dict(parsed),
        )
        json_fwd.offer(sample)
        bin_fwd.offer(sample)

    video = None
    if not args.no_video:
        try:
            video = VideoReceiver(rtsp_url)
        except HardwareVideoError as exc:
            print(f"[hf-2603-gcs] 硬件解码前置条件未满足：{exc}", file=sys.stderr, flush=True)
            json_fwd.close()
            bin_fwd.close()
            return 2

    client = TelemetryClient(host, control_port, on_telemetry=on_telemetry)
    buttons = button_layout()
    fwd_rects = forward_panel_rects()
    status_msg = "就绪（上电默认识别开启）"

    try:
        if args.selftest > 0.0:
            t0 = time.monotonic()
            while time.monotonic() - t0 < args.selftest:
                time.sleep(0.1)
            snap = client.snapshot()
            hz = snap["rx_count"] / max(0.1, args.selftest)
            vid_ok = True if video is None else (video.count > 0)
            tele_ok = snap["connected"] and snap["rx_count"] >= 5
            print(
                f"SELFTEST host={host}:{control_port} rx={snap['rx_count']} "
                f"hz={hz:.1f} video_frames={video.count if video else -1} "
                f"ok={tele_ok and vid_ok}",
                flush=True,
            )
            return 0 if (tele_ok and vid_ok) else 1

        if args.snapshot is not None:
            time.sleep(0.5)
            snap = client.snapshot()
            img = render_canvas(
                video.get() if video else None,
                snap["latest"],
                connected=snap["connected"],
                rx_count=snap["rx_count"],
                status_msg=status_msg,
                json_fwd_snap=json_fwd.snapshot(),
                bin_fwd_snap=bin_fwd.snapshot(),
                json_target=(fwd_ip, fwd_port),
                bin_target=(bin_ip, bin_port),
                buttons=buttons,
                fwd_rects=fwd_rects,
            )
            args.snapshot.parent.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(args.snapshot), img)
            print(f"已保存地面站截图：{args.snapshot}", flush=True)
            return 0

        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WINDOW, DISPLAY_W, DISPLAY_H + PANEL_H)

        def trigger(action: str):
            nonlocal status_msg
            mapping = {
                "lock_target": (proto.CMD_LOCK_TARGET, "已发送：锁定目标 (0x02)"),
                "unlock": (proto.CMD_UNLOCK, "已发送：解除锁定 (0x01)"),
                "recog_on": (proto.CMD_RECOG_ON, "已发送：识别开 (0x20)"),
                "recog_off": (proto.CMD_RECOG_OFF, "已发送：识别关 (0x19)"),
                "recenter": (proto.CMD_RECENTER, "已发送：框架归中 (0x25)"),
                "noop": (proto.CMD_NOOP, "已发送：空指令 (0x00)"),
            }
            if action in mapping:
                code, msg = mapping[action]
                ok = client.send_command(code)
                status_msg = msg if ok else "发送失败：TCP 未连接"

        def on_mouse(event, x, y, _flags, _param):
            nonlocal status_msg
            if event != cv2.EVENT_LBUTTONDOWN:
                return
            if hit_rect(x, y, fwd_rects["json_btn"]):
                if json_fwd.snapshot()["active"]:
                    json_fwd.stop()
                    status_msg = "已停止 JSON 遥测转发"
                else:
                    try:
                        json_fwd.start(fwd_ip, fwd_port)
                        status_msg = f"已开启 JSON 遥测转发 -> {fwd_ip}:{fwd_port}"
                    except ValueError as exc:
                        status_msg = str(exc)
                return
            if hit_rect(x, y, fwd_rects["bin_btn"]):
                if bin_fwd.snapshot()["active"]:
                    bin_fwd.stop()
                    status_msg = "已停止 32B 原始二进制转发"
                else:
                    try:
                        bin_fwd.start(bin_ip, bin_port)
                        status_msg = f"已开启 32B 原始二进制转发 -> {bin_ip}:{bin_port}"
                    except ValueError as exc:
                        status_msg = str(exc)
                return
            for _label, action, rect in buttons:
                if hit_rect(x, y, rect):
                    trigger(action)
                    return

        cv2.setMouseCallback(WINDOW, on_mouse)
        while True:
            if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
            snap = client.snapshot()
            img = render_canvas(
                video.get() if video else None,
                snap["latest"],
                connected=snap["connected"],
                rx_count=snap["rx_count"],
                status_msg=status_msg,
                json_fwd_snap=json_fwd.snapshot(),
                bin_fwd_snap=bin_fwd.snapshot(),
                json_target=(fwd_ip, fwd_port),
                bin_target=(bin_ip, bin_port),
                buttons=buttons,
                fwd_rects=fwd_rects,
            )
            cv2.imshow(WINDOW, img)
            key = cv2.waitKey(33) & 0xFF
            if key in (ord("q"), ord("Q"), 27):
                break
            if key in (ord("l"), ord("L")):
                trigger("lock_target")
            elif key in (ord("u"), ord("U")):
                trigger("unlock")
            elif key in (ord("r"), ord("R")):
                trigger("recenter")
            elif key in (ord("d"), ord("D")):
                cur = snap["latest"]
                trigger("recog_off" if (cur and cur.recognition_enabled) else "recog_on")
        cv2.destroyAllWindows()
        return 0
    finally:
        client.close()
        json_fwd.close()
        bin_fwd.close()
        if video is not None:
            video.close()


if __name__ == "__main__":
    sys.exit(main())
