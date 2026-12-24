#!/usr/bin/env python3
"""HF-2603 二进制 TCP 网关。

将真实设备 RS422 串口的 32 字节二进制协议（协议框架 A）映射为 SITL TCP 服务端字节流：
- 监听 TCP 控制端口（默认 0.0.0.0:8001），客户端建连后即以 50 Hz 持续推送 32 字节状态反馈帧（0x90）；
- 接收 32 字节控制帧（0x80），支持：
  - 0x00 空指令
  - 0x01 解除锁定
  - 0x02 锁定目标（优先锁定当前识别候选，默认上电即开启识别）
  - 0x19 目标辅助提示关（关闭识别）
  - 0x20 目标辅助提示开（开启识别，默认开）
  - 0x25 归中 (0, 0)
- 其他未纳入本期的控制字显式拒绝并记录日志。
- 内部通过 Gazebo Transport JSON 话题与 hf_2603::GimbalController 解耦，并将 1224×1024 渲染像素坐标
  按 2× 精确映射到 2448×2048 协议坐标系。
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import select
import signal
import socket
import subprocess
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from common import protocol as proto  # noqa: E402
from common.hardware import HardwareVideoError, require_nvcodec  # noqa: E402

from gz.msgs10.stringmsg_pb2 import StringMsg  # noqa: E402
from gz.transport13 import Node  # noqa: E402


DISCRETE_DEDUP_S = 0.20


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class Gateway:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        if args.video:
            require_nvcodec(need_encoder=True, need_decoder=False)
        self.yaw_limits, self.pitch_limits, self.max_rate_dps = (
            proto.load_mechanical_limits(ROOT)
        )
        self.node = Node()
        self.command_pub = self.node.advertise(f"{args.topic_prefix}/command", StringMsg)
        self.overlay_topic = f"{args.topic_prefix}/video_overlay"
        self.overlay_pub = self.node.advertise(self.overlay_topic, StringMsg)

        self.server_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server_sock.bind((args.control_host, args.control_port))
        self.server_sock.listen(4)
        self.server_sock.setblocking(False)

        self.lock = threading.Lock()
        self.tx_lock = threading.Lock()
        self.running = True
        self.client_sock: socket.socket | None = None
        self.telemetry_peer: tuple[str, int] | None = None
        self.control_parser = proto.control_stream_parser()

        self.latest: dict = {}
        self.latest_mono = 0.0
        # 上电默认开启目标辅助提示（识别开，Bit2=1）
        self.recognition_enabled = True
        self.tracking_command = False
        self.osd_mode = "full"
        self.version_raw = int(getattr(args, "version_raw", 100)) & 0xFF
        self.product_id = int(getattr(args, "product_id", 1)) & 0xFF
        self.frame_count = 0
        self.rx_telemetry = 0
        self.tx_telemetry = 0
        self.rx_control = 0
        self.tx_errors = 0
        self.rejected_commands = 0
        self.last_status_log = time.monotonic()
        self.last_result_error = 0.0
        self.last_discrete = None
        self.last_discrete_time = 0.0

        self.node.subscribe(StringMsg, f"{args.topic_prefix}/telemetry", self._on_telemetry)
        self.node.subscribe(StringMsg, f"{args.topic_prefix}/command_result", self._on_result)
        self.image_topic = args.image_topic or f"{args.topic_prefix}/camera"
        self.video_process = None
        self.rtsp_process = None
        if args.video:
            if not getattr(args, "external_rtsp", False):
                rtsp_command = [
                    sys.executable, "-m", "gateway.rtsp_server",
                    "--rtp-port", str(args.video_port),
                    "--rtsp-port", str(args.rtsp_port),
                    "--mount", args.rtsp_mount,
                ]
                self.rtsp_process = subprocess.Popen(rtsp_command, cwd=str(ROOT))
            self._start_video()
            print(f"RTSP 视频：rtsp://0.0.0.0:{args.rtsp_port}{args.rtsp_mount}", flush=True)

    def _start_video(self) -> None:
        self._stop_video()
        command = [
            sys.executable, "-m", "gateway.video_worker",
            "--topic", self.image_topic,
            "--overlay-topic", self.overlay_topic,
            "--host", "127.0.0.1",
            "--port", str(self.args.video_port),
            "--width", str(self.args.video_width),
            "--height", str(self.args.video_height),
            "--fps", str(self.args.video_fps),
            "--bitrate", str(self.args.bitrate),
        ]
        self.video_process = subprocess.Popen(command, cwd=str(ROOT))

    def _stop_video(self) -> None:
        if self.video_process is None:
            return
        self.video_process.terminate()
        try:
            self.video_process.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            self.video_process.kill()
        self.video_process = None

    # ---------------- TCP 连接管理 ----------------
    def _accept_client(self) -> None:
        try:
            conn, peer = self.server_sock.accept()
        except OSError:
            return
        try:
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            conn.settimeout(0.2)
        except OSError:
            conn.close()
            return
        with self.lock:
            old = self.client_sock
            self.client_sock = conn
            self.telemetry_peer = peer
            self.control_parser.clear()
        if old is not None:
            try:
                old.close()
            except OSError:
                pass
        self._log(f"TCP 客户端已连接：{peer[0]}:{peer[1]}")

    def _drop_client(self, sock: socket.socket | None = None,
                     stop_motion: bool = True) -> None:
        to_close = None
        peer = None
        should_stop = False
        with self.lock:
            if sock is not None and self.client_sock is not sock:
                return
            to_close = self.client_sock
            peer = self.telemetry_peer
            self.client_sock = None
            self.telemetry_peer = None
            self.control_parser.clear()
            if stop_motion and self.tracking_command:
                self.tracking_command = False
                should_stop = True
        if to_close is not None:
            try:
                to_close.close()
            except OSError:
                pass
            if peer is not None:
                self._log(f"TCP 客户端已断开：{peer[0]}:{peer[1]}")
        if should_stop and hasattr(self, "command_pub"):
            self._publish({"cmd": "stop"})

    def _receive_client_chunk(self, sock: socket.socket) -> None:
        try:
            chunk = sock.recv(4096)
        except socket.timeout:
            return
        except OSError:
            self._drop_client(sock=sock, stop_motion=True)
            return
        if not chunk:
            self._drop_client(sock=sock, stop_motion=True)
            return
        with self.lock:
            if self.client_sock is not sock:
                return
            frames = self.control_parser.feed(chunk)
        for frame, _raw in frames:
            self._on_control_frame(frame)

    # ---------------- Gazebo 回调 ----------------
    def _on_telemetry(self, msg: StringMsg) -> None:
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        with self.lock:
            self.latest = data
            self.latest_mono = time.monotonic()
            self.rx_telemetry += 1
        frame = self._build_telemetry(data)
        self._send_telemetry(frame)
        self._publish_video_overlay(data)
        if self.args.verbose and time.monotonic() - self.last_status_log >= 2.0:
            with self.lock:
                rx = self.rx_telemetry
                tx = self.tx_telemetry
                recog = self.recognition_enabled
                tracking = self.tracking_command
            print(f"遥测 rx={rx} tx={tx} recog={recog} tracking_cmd={tracking}", flush=True)
            self.last_status_log = time.monotonic()

    def _on_result(self, msg: StringMsg) -> None:
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if not data.get("ok", False):
            now = time.monotonic()
            if now - self.last_result_error >= 1.0:
                self.last_result_error = now
                print(f"插件拒绝命令 {data.get('cmd')}: {data.get('message')}", flush=True)

    # ---------------- 遥测打包 ----------------
    def _build_telemetry(self, data: dict) -> proto.TelemetryFrame:
        with self.lock:
            recog = self.recognition_enabled
            tracking_cmd = self.tracking_command
            self.frame_count = (self.frame_count + 1) & 0xFFFF
            frame_count = self.frame_count
            ver = self.version_raw
            pid = self.product_id

        joints = data.get("joints_deg", {})
        try:
            yaw = float(joints["yaw"]["pos"])
            pitch = float(joints["pitch"]["pos"])
        except (KeyError, TypeError, ValueError):
            yaw = pitch = 0.0

        tracking = data.get("tracking", {})
        target = data.get("target", {})
        miss = target.get("miss", {})
        in_track_mode = data.get("mode") == "TRACK"
        tracking_valid = (
            in_track_mode
            and tracking.get("state") == "TRACK"
            and bool(target.get("valid"))
            and bool(miss.get("valid"))
        )
        tracking_state = in_track_mode or tracking_cmd

        # 像素波门宽高：由渲染分辨率（如 1224x1024）线性映射到协议坐标系（2448x2048）
        frame_info = data.get("frame", {})
        sensor_w = int(frame_info.get("width") or self.args.video_width or 1224)
        sensor_h = int(frame_info.get("height") or self.args.video_height or 1024)
        scale_x = proto.PROTOCOL_IMAGE_WIDTH / max(1.0, float(sensor_w))
        scale_y = proto.PROTOCOL_IMAGE_HEIGHT / max(1.0, float(sensor_h))
        box = target.get("box_px")
        if tracking_valid and isinstance(box, list) and len(box) == 4:
            gate_w = int(round(clamp(float(box[2]) * scale_x, 0.0, float(proto.PROTOCOL_IMAGE_WIDTH))))
            gate_h = int(round(clamp(float(box[3]) * scale_y, 0.0, float(proto.PROTOCOL_IMAGE_HEIGHT))))
        else:
            gate_w = gate_h = 0

        # 失调角：右正、上正（插件 offset_deg 为 [右正, 下正]）
        offset = miss.get("offset_deg") if miss.get("valid") else None
        if tracking_valid and isinstance(offset, list) and len(offset) == 2:
            yaw_mis = float(offset[0])
            pitch_mis = -float(offset[1])
        else:
            yaw_mis = pitch_mis = 0.0

        # 视线角速度：优先使用姿态无关的光学平面惯性视线角速度，无则回退 NED
        los = data.get("target_los", {})
        if tracking_valid and los.get("sensor_valid"):
            yaw_los = float(los.get("sensor_yaw_rate_dps") or 0.0)
            pitch_los = float(los.get("sensor_pitch_rate_dps") or 0.0)
        elif tracking_valid and los.get("valid"):
            yaw_los = float(los.get("yaw_rate_dps") or 0.0)
            pitch_los = float(los.get("pitch_rate_dps") or 0.0)
        else:
            yaw_los = pitch_los = 0.0

        status = 0
        if tracking_state:
            status |= proto.STATUS_BIT_TRACKING
        if tracking_valid:
            status |= proto.STATUS_BIT_TRACK_VALID
        if recog:
            status |= proto.STATUS_BIT_RECOG_ON

        fault_code = proto.FAULT_BIT_TRACKER if tracking.get("fault") is not None else 0
        img_stamp_s = float(frame_info.get("sim_stamp") or 0.0)
        sim_uptime_s = float(data.get("sim_uptime") or 0.0)
        img_ts = int(round(img_stamp_s * 1000.0)) & 0xFFFF
        snd_ts = int(round(sim_uptime_s * 1000.0)) & 0xFFFF

        return proto.TelemetryFrame(
            status=status,
            pitch_deg=pitch,
            yaw_deg=yaw,
            pitch_los_dps=pitch_los,
            yaw_los_dps=yaw_los,
            pitch_misalignment_deg=pitch_mis,
            yaw_misalignment_deg=yaw_mis,
            version_raw=ver,
            product_id=pid,
            fault_code=fault_code,
            tracking_gate_w=gate_w,
            tracking_gate_h=gate_h,
            image_timestamp_ms=img_ts,
            send_timestamp_ms=snd_ts,
            frame_count=frame_count,
        )

    def _extract_video_overlay(self, data: dict) -> dict:
        with self.lock:
            recog = self.recognition_enabled
            osd_mode = self.osd_mode
        joints = data.get("joints_deg", {}) if isinstance(data, dict) else {}
        try:
            yaw = float(joints["yaw"]["pos"])
            pitch = float(joints["pitch"]["pos"])
        except (KeyError, TypeError, ValueError):
            yaw = pitch = 0.0
        tracking = data.get("tracking", {}) if isinstance(data, dict) else {}
        target = data.get("target", {}) if isinstance(data, dict) else {}
        miss = target.get("miss", {}) if isinstance(data, dict) else {}
        tracking_valid = (
            data.get("mode") == "TRACK"
            and tracking.get("state") == "TRACK"
            and bool(target.get("valid"))
            and bool(miss.get("valid"))
        )
        raw_box = target.get("box_px")
        tracking_box = (
            [float(raw_box[0]), float(raw_box[1]), float(raw_box[2]), float(raw_box[3])]
            if tracking_valid and isinstance(raw_box, list) and len(raw_box) == 4
            else None
        )
        detection_boxes: list[list[float]] = []
        locked_name = target.get("entity_name") if tracking_valid else None
        if recog and isinstance(data, dict):
            frame_info = data.get("frame", {})
            width = int(frame_info.get("width") or self.args.video_width or 1224)
            height = int(frame_info.get("height") or self.args.video_height or 1024)
            visible = []
            for cand in data.get("truth_candidates", []):
                if not isinstance(cand, dict):
                    continue
                if locked_name and cand.get("name") == locked_name:
                    continue
                center = cand.get("center_px", [])
                if not (isinstance(center, list) and len(center) == 2):
                    continue
                cx, cy = float(center[0]), float(center[1])
                if not (0.0 <= cx < width and 0.0 <= cy < height):
                    continue
                cbox = cand.get("box_px")
                if isinstance(cbox, list) and len(cbox) == 4:
                    box = [float(cbox[0]), float(cbox[1]), float(cbox[2]), float(cbox[3])]
                else:
                    bw = min(float(self.args.track_box_w), float(width))
                    bh = min(float(self.args.track_box_h), float(height))
                    bx = clamp(cx - bw / 2.0, 0.0, width - bw)
                    by = clamp(cy - bh / 2.0, 0.0, height - bh)
                    box = [bx, by, bw, bh]
                dist2 = (cx - width / 2.0) ** 2 + (cy - height / 2.0) ** 2
                visible.append((dist2, box))
            visible.sort(key=lambda item: item[0])
            detection_boxes = [box for _dist2, box in visible[:4]]
        return {
            "osd_mode": osd_mode,
            "tracking_box": tracking_box,
            "detection_boxes": detection_boxes,
            "yaw_deg": yaw,
            "pitch_deg": pitch,
            "recognition_enabled": recog,
        }

    def _publish_video_overlay(self, data: dict | None = None) -> None:
        if not getattr(self.args, "video", False):
            return
        if data is None:
            with self.lock:
                data = dict(self.latest) if self.latest else {}
        payload = self._extract_video_overlay(data)
        self.overlay_pub.publish(
            StringMsg(data=json.dumps(payload, separators=(",", ":"), ensure_ascii=False))
        )

    def _send_telemetry(self, frame: proto.TelemetryFrame) -> None:
        with self.lock:
            sock = self.client_sock
        if sock is None:
            return
        payload = proto.encode_telemetry(frame)
        with self.tx_lock:
            with self.lock:
                if self.client_sock is not sock:
                    return
            try:
                sock.sendall(payload)
                with self.lock:
                    self.tx_telemetry += 1
            except OSError:
                with self.lock:
                    self.tx_errors += 1
                self._drop_client(sock=sock, stop_motion=True)

    # ---------------- 控制处理 ----------------
    def _publish(self, payload: dict) -> None:
        self.command_pub.publish(StringMsg(data=json.dumps(payload, separators=(",", ":"))))

    def _on_control(self, data: bytes) -> None:
        try:
            frame = proto.decode_control(data)
        except ValueError as exc:
            if self.args.verbose:
                print(f"丢弃控制帧：{exc}", flush=True)
            return
        self._on_control_frame(frame)

    def _on_control_frame(self, frame: proto.ControlFrame) -> bool:
        now = time.monotonic()
        with self.lock:
            self.rx_control += 1
        if frame.command == proto.CMD_NOOP:
            return True
        if frame.command not in proto.SUPPORTED_COMMANDS:
            with self.lock:
                self.rejected_commands += 1
            name = proto.COMMAND_NAMES.get(frame.command, "未知命令")
            self._log(f"拒绝未开放控制字 0x{frame.command:02X}（{name}）")
            return False
        key = (frame.command, frame.target_range_m, frame.gate_pitch_cmd, frame.gate_yaw_cmd)
        if key == self.last_discrete and now - self.last_discrete_time < DISCRETE_DEDUP_S:
            return True
        accepted = self._handle(frame)
        if accepted:
            self.last_discrete = key
            self.last_discrete_time = now
        return accepted

    def _handle(self, frame: proto.ControlFrame) -> bool:
        cmd = frame.command
        if cmd == proto.CMD_UNLOCK:
            self._publish({"cmd": "stop"})
            with self.lock:
                self.tracking_command = False
            self._publish_video_overlay()
            self._log("解除锁定 -> 搜索状态")
            return True
        if cmd == proto.CMD_LOCK_TARGET:
            return self._lock_nearest_target()
        if cmd == proto.CMD_RECOG_ON:
            with self.lock:
                self.recognition_enabled = True
            self._publish_video_overlay()
            self._log("目标辅助提示开（识别开启）")
            return True
        if cmd == proto.CMD_RECOG_OFF:
            with self.lock:
                self.recognition_enabled = False
            self._publish_video_overlay()
            self._log("目标辅助提示关（识别关闭）")
            return True
        if cmd == proto.CMD_RECENTER:
            with self.lock:
                self.tracking_command = False
            self._publish({"cmd": "home"})
            self._publish_video_overlay()
            self._log("框架归中 (0, 0)")
            return True
        return False

    def _image_size(self) -> tuple[int, int]:
        with self.lock:
            data = self.latest
        frame = data.get("frame", {}) if data else {}
        return (
            int(frame.get("width") or self.args.video_width or 1224),
            int(frame.get("height") or self.args.video_height or 1024),
        )

    def _candidates(self) -> list[dict]:
        with self.lock:
            data = self.latest
        candidates = data.get("truth_candidates", []) if data else []
        width, height = self._image_size()
        visible = []
        for candidate in candidates:
            center = candidate.get("center_px", [])
            if len(center) == 2 and 0 <= center[0] < width and 0 <= center[1] < height:
                visible.append(candidate)
        return visible

    def _lock_nearest_target(self) -> bool:
        candidates = self._candidates()
        if not candidates:
            self._log("锁定目标失败：500 m 视场内无有效目标候选")
            return False
        width, height = self._image_size()
        cx_img, cy_img = width / 2.0, height / 2.0
        best = min(
            candidates,
            key=lambda c: (float(c["center_px"][0]) - cx_img) ** 2
            + (float(c["center_px"][1]) - cy_img) ** 2,
        )
        cx, cy = float(best["center_px"][0]), float(best["center_px"][1])
        cbox = best.get("box_px")
        if isinstance(cbox, list) and len(cbox) == 4 and float(cbox[2]) > 0 and float(cbox[3]) > 0:
            bx, by, bw, bh = float(cbox[0]), float(cbox[1]), float(cbox[2]), float(cbox[3])
        else:
            bw = min(float(self.args.track_box_w), float(width))
            bh = min(float(self.args.track_box_h), float(height))
            bx = clamp(cx - bw / 2.0, 0.0, width - bw)
            by = clamp(cy - bh / 2.0, 0.0, height - bh)
        box = [
            clamp(bx / width, 0.0, 1.0),
            clamp(by / height, 0.0, 1.0),
            clamp(bw / width, 1e-4, 1.0),
            clamp(bh / height, 1e-4, 1.0),
        ]
        if box[0] + box[2] > 1.0:
            box[2] = max(1e-4, 1.0 - box[0])
        if box[1] + box[3] > 1.0:
            box[3] = max(1e-4, 1.0 - box[1])
        payload: dict = {"cmd": "track", "box": box}
        if best.get("frame_seq") is not None:
            payload["frame_seq"] = int(best["frame_seq"])
        with self.lock:
            self.tracking_command = True
        self._publish(payload)
        self._log(f"锁定目标：{best.get('name')} @ ({cx:.0f},{cy:.0f}) depth={best.get('depth')}m")
        return True

    def _log(self, text: str) -> None:
        print(f"[hf-2603-gateway] {text}", flush=True)

    # ---------------- 主循环 ----------------
    def run(self) -> int:
        print(
            f"hf-2603 二进制 TCP 网关监听 {self.args.control_host}:{self.args.control_port} "
            f"(topic={self.args.topic_prefix})",
            flush=True,
        )
        while self.running:
            with self.lock:
                client = self.client_sock
            watch = [self.server_sock] + ([client] if client is not None else [])
            try:
                readable, _, _ = select.select(watch, [], [], 0.05)
            except (OSError, ValueError):
                continue
            for sock in readable:
                if sock is self.server_sock:
                    self._accept_client()
                else:
                    self._receive_client_chunk(sock)
            # 若跟踪自然丢失（LOST）则同步清零 tracking_command
            with self.lock:
                data = self.latest
                if self.tracking_command and data:
                    st = data.get("tracking", {}).get("state")
                    if data.get("mode") != "TRACK" and st in ("LOST", "IDLE", "FAULT"):
                        self.tracking_command = False
        self.close()
        return 0

    def close(self) -> None:
        self.running = False
        self._drop_client(stop_motion=True)
        try:
            self.server_sock.close()
        except OSError:
            pass
        self._stop_video()
        if self.rtsp_process is not None:
            self.rtsp_process.terminate()
            try:
                self.rtsp_process.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                self.rtsp_process.kill()
            self.rtsp_process = None


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic-prefix", default="/hf_2603")
    parser.add_argument("--image-topic", default="")
    parser.add_argument("--control-host", default="0.0.0.0")
    parser.add_argument("--control-port", type=int, default=8001)
    parser.add_argument("--video", action="store_true")
    parser.add_argument("--external-rtsp", action="store_true")
    parser.add_argument("--video-port", type=int, default=7001)
    parser.add_argument("--rtsp-port", type=int, default=8554)
    parser.add_argument("--rtsp-mount", default="/hf_2603_1")
    parser.add_argument("--video-width", type=int, default=1224)
    parser.add_argument("--video-height", type=int, default=1024)
    parser.add_argument("--video-fps", type=int, default=25)
    parser.add_argument("--bitrate", type=int, default=4000)
    parser.add_argument("--track-box-w", type=int, default=80)
    parser.add_argument("--track-box-h", type=int, default=80)
    parser.add_argument("--version-raw", type=int, default=100)
    parser.add_argument("--product-id", type=int, default=1)
    parser.add_argument("--verbose", action="store_true")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    try:
        gw = Gateway(args)
    except HardwareVideoError as exc:
        print(f"硬件视频前置条件未满足：{exc}", file=sys.stderr, flush=True)
        return 2

    def stop(*_args):
        gw.running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    return gw.run()


if __name__ == "__main__":
    sys.exit(main())
