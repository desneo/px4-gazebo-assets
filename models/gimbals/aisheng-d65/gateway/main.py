#!/usr/bin/env python3
"""aisheng-d65 标准二进制 TCP 网关。

控制帧 45 字节、遥测帧 104 字节；Gazebo 插件使用内部 JSON 话题解耦。
网关作为 TCP 服务端监听控制端口（默认 8001），客户端主动建连后立即流式推送
104 字节标准遥测，并在同一连接上接收 45 字节控制帧。机械限位动态读取自本目录
parameters.json（方位 ±110°、俯仰 -85°～+25°）。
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


FRAME_MOVE_UNIT_DPS = 0.1
FRAME_MOVE_MAX_DPS = 10.0
DISCRETE_COOLDOWN_S = 0.045
AFTER_RATE_COOLDOWN_S = 0.055
UNLOCK_SETTLE_S = 0.20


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
        self.command_pub = self.node.advertise(
            f"{args.topic_prefix}/command", StringMsg)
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
        self.last_control: proto.ControlFrame | None = None
        self.last_control_mono = 0.0
        self.locked = True
        self.unlock_settle_until = 0.0
        self.unlock_settle_s = UNLOCK_SETTLE_S
        self.discrete_cooldown_s = DISCRETE_COOLDOWN_S
        self.after_rate_cooldown_s = AFTER_RATE_COOLDOWN_S
        self.last_rx_cmd: int | None = None
        self.last_rx_mono = 0.0
        self.recognition_enabled = False
        self.auto_lock = False
        self.target_algo = 0  # 00 固定目标, 01 十字靶, 10 车辆/无人机
        self.tracking_command = False
        self.goto_target: tuple[float, float] | None = None
        self.lock_after_goto = False
        self.manual_until = 0.0
        self.manual_active = False
        self.zoom = 1
        self.osd_mode = "full"
        self.active_lens = "tele"
        self.pending_lens: str | None = None
        self.rx_telemetry = 0
        self.tx_telemetry = 0
        self.rx_control = 0
        self.tx_errors = 0
        self.last_status_log = time.monotonic()
        self.last_result_error = 0.0
        self.last_discrete = None
        self.last_discrete_time = 0.0

        self.node.subscribe(
            StringMsg, f"{args.topic_prefix}/telemetry", self._on_telemetry)
        self.node.subscribe(
            StringMsg, f"{args.topic_prefix}/command_result", self._on_result)
        self.image_topic = args.image_topic or f"{args.topic_prefix}/camera"
        self.tele_image_topic = (
            args.tele_image_topic or f"{args.topic_prefix}/camera_tele")
        self.video_process = None
        self.video_lens = "tele"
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
            self._start_video("tele")
            print(f"RTSP 视频：rtsp://0.0.0.0:{args.rtsp_port}{args.rtsp_mount} "
                  "（当前镜头：长焦）", flush=True)

    def _start_video(self, lens: str) -> None:
        self._stop_video()
        topic = self.image_topic if lens == "wide" else self.tele_image_topic
        command = [
            sys.executable, "-m", "gateway.video_worker",
            "--topic", topic,
            "--overlay-topic", self.overlay_topic,
            "--lens", lens,
            "--host", "127.0.0.1",
            "--port", str(self.args.video_port),
            "--width", str(self.args.video_width),
            "--height", str(self.args.video_height),
            "--fps", str(self.args.video_fps),
            "--bitrate", str(self.args.bitrate),
        ]
        self.video_process = subprocess.Popen(command, cwd=str(ROOT))
        self.video_lens = lens

    def _stop_video(self) -> None:
        if self.video_process is None:
            return
        self.video_process.terminate()
        try:
            self.video_process.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            self.video_process.kill()
        self.video_process = None

    def _switch_video(self, lens: str) -> None:
        if not self.args.video or lens == self.video_lens:
            return
        self._start_video(lens)
        print(f"RTSP 视频切换：{lens}（URL 不变）", flush=True)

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
        old = None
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
            if stop_motion and (self.tracking_command or self.goto_target is not None
                                or self.manual_active):
                self.tracking_command = False
                self.goto_target = None
                self.lock_after_goto = False
                self.manual_until = 0.0
                self.manual_active = False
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
            reported_lens = data.get("camera", {}).get("active")
            if reported_lens in ("wide", "tele") and (
                    self.pending_lens is None
                    or reported_lens == self.pending_lens):
                if (reported_lens == "wide" and self.active_lens == "tele"
                        and self.pending_lens is None):
                    self.zoom = 1
                self.active_lens = reported_lens
                self.pending_lens = None
        frame = self._build_telemetry(data)
        self._send_telemetry(frame)
        self._publish_video_overlay(data)
        if self.args.verbose and time.monotonic() - self.last_status_log >= 2.0:
            with self.lock:
                rx = self.rx_telemetry
                tx = self.tx_telemetry
                locked = self.locked
                recog = self.recognition_enabled
                auto = self.auto_lock
                tracking = self.tracking_command
            print(f"遥测 rx={rx} tx={tx} locked={locked} recog={recog} "
                  f"auto={auto} tracking_cmd={tracking}", flush=True)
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
                print(f"插件拒绝命令 {data.get('cmd')}: {data.get('message')}",
                      flush=True)

    # ---------------- 遥测打包 ----------------
    def _build_telemetry(self, data: dict) -> proto.TelemetryFrame:
        with self.lock:
            locked = self.locked
            settling = (not locked) and (time.monotonic() < getattr(self, "unlock_settle_until", 0.0))
            recog = self.recognition_enabled
            auto = self.auto_lock
            target_algo = self.target_algo
            goto_target = self.goto_target
            manual_active = self.manual_active
            last_control = self.last_control
            zoom = self.zoom
            active_lens = self.active_lens
        joints = data.get("joints_deg", {})
        try:
            yaw = float(joints["yaw"]["pos"])
            pitch = float(joints["pitch"]["pos"])
            gyro_yaw = float(joints["yaw"]["vel"])
            gyro_pitch = float(joints["pitch"]["vel"])
        except (KeyError, TypeError, ValueError):
            yaw = pitch = gyro_yaw = gyro_pitch = 0.0
        tracking = data.get("tracking", {})
        target = data.get("target", {})
        miss = target.get("miss", {})
        tracking_valid = (
            data.get("mode") == "TRACK"
            and tracking.get("state") == "TRACK"
            and bool(target.get("valid"))
            and bool(miss.get("valid"))
        )
        box = target.get("box_px")
        if tracking_valid and isinstance(box, list) and len(box) == 4:
            gate_x = int(round(box[0] + box[2] / 2.0))
            gate_y = int(round(box[1] + box[3] / 2.0))
            gate_w = int(round(box[2]))
            gate_h = int(round(box[3]))
        else:
            gate_x = gate_y = gate_w = gate_h = 0
        offset = miss.get("offset_deg") if miss.get("valid") else None
        if isinstance(offset, list) and len(offset) == 2:
            yaw_mis = float(offset[0])
            pitch_mis = -float(offset[1])
        else:
            yaw_mis = pitch_mis = 0.0
        los = data.get("target_los", {})
        if los.get("valid"):
            yaw_los = float(los.get("yaw_rate_dps") or 0.0)
            pitch_los = float(los.get("pitch_rate_dps") or 0.0)
        else:
            yaw_los = pitch_los = 0.0

        # 伺服状态：001 电锁、100 自稳、101 随动、110 跟踪
        if locked:
            servo = 1
        elif tracking_valid:
            servo = 6
        elif goto_target is not None or manual_active:
            servo = 5
        else:
            servo = 4
        status_control = (servo & 0x7) << 5

        lens_bits = 0x10 if active_lens == "tele" else 0x08
        algo_bits = (target_algo & 0x3) << 5
        work_state = lens_bits | algo_bits | (0x01 if tracking_valid else 0)
        if getattr(self.args, "video", False):
            work_state |= 0x80

        slots: list[proto.TelemetryTarget] = []
        locked_name = target.get("entity_name") if tracking_valid else None
        if tracking_valid:
            slots.append(proto.TelemetryTarget(type=4, confidence=0.8))
        if recog:
            frame_info = data.get("frame", {})
            width = int(frame_info.get("width") or 1920)
            height = int(frame_info.get("height") or 1080)
            visible = []
            for cand in data.get("truth_candidates", []):
                center = cand.get("center_px", [])
                if (len(center) == 2 and 0 <= center[0] < width
                        and 0 <= center[1] < height):
                    if locked_name and cand.get("name") == locked_name:
                        continue
                    dist2 = ((float(center[0]) - width / 2.0) ** 2
                             + (float(center[1]) - height / 2.0) ** 2)
                    visible.append((dist2, cand))
            visible.sort(key=lambda item: item[0])
            for _dist2, _cand in visible:
                if len(slots) >= 4:
                    break
                slots.append(proto.TelemetryTarget(type=4, confidence=0.8))
        while len(slots) < 4:
            slots.append(proto.TelemetryTarget())
        targets_tuple = tuple(slots[:4])
        first = targets_tuple[0]

        zoom_bits = {1: 1, 2: 2, 4: 3}.get(zoom, 1)
        if recog and auto:
            mode_bits = 3
        elif recog:
            mode_bits = 2
        else:
            mode_bits = 0
        status2 = (zoom_bits & 0x3) | ((mode_bits & 0x3) << 2)

        timestamp_ms = int(float(data.get("sim_uptime", 0.0)) * 1000.0) & 0xFFFFFFFF
        aircraft_pitch = last_control.aircraft_pitch_deg if last_control else 0.0
        aircraft_roll = last_control.aircraft_roll_deg if last_control else 0.0
        aircraft_heading = last_control.aircraft_heading_deg if last_control else 0.0
        return proto.TelemetryFrame(
            self_test=2 if tracking.get("fault") is not None else (3 if settling else 1),
            work_state=work_state,
            pitch_deg=pitch, yaw_deg=yaw,
            gate_x=gate_x, gate_y=gate_y,
            gyro_pitch_dps=gyro_pitch, gyro_yaw_dps=gyro_yaw,
            pitch_misalignment_deg=pitch_mis,
            yaw_misalignment_deg=yaw_mis,
            tracking_confidence=25.5 if tracking_valid else 0.0,
            pitch_los_dps=pitch_los, yaw_los_dps=yaw_los,
            status_control=status_control,
            autonomous=1 if recog else 0,
            target_type=first.type,
            target_confidence=first.confidence,
            targets=targets_tuple,
            status_control2=status2,
            gate_w=gate_w, gate_h=gate_h,
            pitch_att_deg=aircraft_pitch,
            yaw_att_deg=aircraft_heading,
            roll_att_deg=aircraft_roll,
            tracking_target_type=4 if tracking_valid else 0,
            aircraft_pitch_deg=aircraft_pitch,
            aircraft_roll_deg=aircraft_roll,
            aircraft_heading_deg=aircraft_heading,
            ip=(8, 2),
            timestamp_ms=timestamp_ms,
        )

    def _extract_video_overlay(self, data: dict) -> dict:
        with self.lock:
            recog = self.recognition_enabled
            osd_mode = self.osd_mode
            active_lens = self.active_lens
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
            width = int(frame_info.get("width") or self.args.video_width or 1920)
            height = int(frame_info.get("height") or self.args.video_height or 1080)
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
            "lens": active_lens,
            "osd_mode": osd_mode,
            "tracking_box": tracking_box,
            "detection_boxes": detection_boxes,
        }

    def _publish_video_overlay(self, data: dict | None = None) -> None:
        if not getattr(self.args, "video", False):
            return
        if data is None:
            with self.lock:
                data = dict(self.latest) if self.latest else {}
        payload = self._extract_video_overlay(data)
        msg = StringMsg()
        msg.data = json.dumps(payload, separators=(",", ":"), ensure_ascii=False)
        self.overlay_pub.publish(msg)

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
        self.command_pub.publish(
            StringMsg(data=json.dumps(payload, separators=(",", ":"))))

    def _on_control(self, data: bytes) -> None:
        try:
            frame = proto.decode_control(data)
        except ValueError as exc:
            if self.args.verbose:
                print(f"丢弃控制帧：{exc}", flush=True)
            return
        self._on_control_frame(frame)

    def _on_control_frame(self, frame: proto.ControlFrame) -> None:
        if frame.command == 0x00:
            return
        now = time.monotonic()
        last_rx_cmd = getattr(self, "last_rx_cmd", None)
        last_rx_mono = getattr(self, "last_rx_mono", 0.0)
        if last_rx_cmd is not None:
            cooldown = (
                getattr(self, "after_rate_cooldown_s", AFTER_RATE_COOLDOWN_S)
                if last_rx_cmd == proto.CMD_FRAME_MOVE
                else getattr(self, "discrete_cooldown_s", DISCRETE_COOLDOWN_S)
            )
            if cooldown > 0.0 and (now - last_rx_mono) < cooldown:
                self._log(
                    f"冷却窗口内丢弃命令 0x{frame.command:02X} "
                    f"(gap={(now - last_rx_mono) * 1000:.1f}ms < {cooldown * 1000:.0f}ms)"
                )
                return
        key = None
        if frame.command != proto.CMD_FRAME_MOVE:
            key = (frame.command, frame.p1, frame.p2, frame.p3, frame.p4)
            if key == self.last_discrete and now - self.last_discrete_time < 0.2:
                return
        self.last_rx_cmd = frame.command
        self.last_rx_mono = now
        with self.lock:
            self.last_control = frame
            self.last_control_mono = now
            self.rx_control += 1
        accepted = self._handle(frame)
        if accepted is not False and key is not None:
            self.last_discrete = key
            self.last_discrete_time = now

    def _servo_ready_for_motion(self, cmd: int) -> bool:
        now = time.monotonic()
        with self.lock:
            locked = self.locked
            settling = now < getattr(self, "unlock_settle_until", 0.0)
        if locked:
            self._log(f"电锁状态下拒绝伺服指令 0x{cmd:02X}")
            return False
        if settling:
            self._log(f"电锁解除自检稳定期内拒绝伺服指令 0x{cmd:02X}")
            return False
        return True

    def _handle(self, frame: proto.ControlFrame):
        cmd = frame.command
        if cmd == 0x00:
            return
        if cmd == proto.CMD_FRAME_UNLOCK:
            now = time.monotonic()
            with self.lock:
                was_locked = self.locked
                self.locked = False
                self.manual_active = False
                self.manual_until = 0.0
                settle_s = getattr(self, "unlock_settle_s", UNLOCK_SETTLE_S)
                if was_locked and settle_s > 0.0:
                    self.unlock_settle_until = now + settle_s
            self._publish({"cmd": "stop"})
            self._log("电锁解除")
        elif cmd == proto.CMD_FRAME_LOCK:
            self._publish({"cmd": "stop"})
            with self.lock:
                self.locked = True
                self.unlock_settle_until = 0.0
                self.auto_lock = False
                self.tracking_command = False
                self.goto_target = None
                self.lock_after_goto = False
                self.manual_until = 0.0
                self.manual_active = False
            self._log("框架电锁")
        elif cmd in (proto.CMD_SPECIFIED_ANGLE, proto.CMD_SPECIFIED_ANGLE_LOCK):
            if not self._servo_ready_for_motion(cmd):
                return False
            self._goto(frame.p1 / 100.0, frame.p2 / 100.0,
                       cmd == proto.CMD_SPECIFIED_ANGLE_LOCK)
        elif cmd == proto.CMD_RECENTER:
            if not self._servo_ready_for_motion(cmd):
                return False
            with self.lock:
                self.goto_target = None
                self.lock_after_goto = False
                self.tracking_command = False
                self.manual_until = 0.0
                self.manual_active = False
            self._publish({"cmd": "home"})
            self._log("框架归中")
        elif cmd == proto.CMD_AUTO_RECOGNITION_ON:
            with self.lock:
                self.recognition_enabled = True
                self.target_algo = 2
            self._publish_video_overlay()
            self._log("自主识别开启")
        elif cmd == proto.CMD_AUTO_RECOGNITION_OFF:
            with self.lock:
                self.recognition_enabled = False
                self.auto_lock = False
                self.target_algo = 0
            self._publish_video_overlay()
            self._log("自主识别关闭")
        elif cmd == proto.CMD_TARGET_FIXED:
            with self.lock:
                self.target_algo = 0
            self._log("目标类型：固定目标")
        elif cmd == proto.CMD_TARGET_CROSS:
            with self.lock:
                self.target_algo = 1
            self._log("目标类型：十字靶")
        elif cmd == proto.CMD_TARGET_VEHICLE_UAV:
            with self.lock:
                self.target_algo = 2
            self._log("目标类型：车辆/无人机")
        elif cmd == proto.CMD_AUTO_LOCK_ON:
            if not self._servo_ready_for_motion(cmd):
                return False
            with self.lock:
                if not self.recognition_enabled:
                    self._log("未开启自主识别(0x3F)，忽略自动锁定(0x5F)")
                    return False
                self.auto_lock = True
                self.manual_until = 0.0
                self.manual_active = False
            self._try_auto_lock()
            self._log("自动锁定开启")
        elif cmd == proto.CMD_AUTO_LOCK_OFF:
            self._publish({"cmd": "stop"})
            with self.lock:
                self.auto_lock = False
                self.tracking_command = False
                self.manual_active = False
            self._log("自动锁定关闭")
        elif cmd == proto.CMD_POINT_LOCK:
            if not self._servo_ready_for_motion(cmd):
                return False
            self._point_lock(frame.p1, frame.p2)
        elif cmd == proto.CMD_BOX_LOCK:
            if not self._servo_ready_for_motion(cmd):
                return False
            self._box_lock(frame.p1, frame.p2, frame.p3, frame.p4)
        elif cmd == proto.CMD_CURSOR_LOCK:
            if not self._servo_ready_for_motion(cmd):
                return False
            self._cursor_lock()
        elif cmd == proto.CMD_CANCEL_LOCK:
            self._publish({"cmd": "stop"})
            with self.lock:
                self.tracking_command = False
                self.goto_target = None
                self.manual_active = False
            self._log("取消锁定")
        elif cmd == proto.CMD_FRAME_MOVE:
            if frame.p1 == 0 and frame.p2 == 0:
                with self.lock:
                    if self.locked:
                        return
                    self.manual_active = False
                    self.manual_until = 0.0
                    self.goto_target = None
                    self.tracking_command = False
                self._publish({"cmd": "manual", "yaw": 0.0, "pitch": 0.0})
                return
            if not self._servo_ready_for_motion(cmd):
                return
            yaw = clamp(frame.p1 * FRAME_MOVE_UNIT_DPS, -FRAME_MOVE_MAX_DPS, FRAME_MOVE_MAX_DPS)
            pitch = clamp(frame.p2 * FRAME_MOVE_UNIT_DPS, -FRAME_MOVE_MAX_DPS, FRAME_MOVE_MAX_DPS)
            with self.lock:
                starting = not self.manual_active
                self.manual_active = True
                self.goto_target = None
                self.tracking_command = False
                self.manual_until = time.monotonic() + 0.5
            if starting:
                self._publish({"cmd": "stop"})
            self._publish({"cmd": "manual", "yaw": yaw, "pitch": pitch})
        elif cmd == proto.CMD_ZOOM_IN:
            with self.lock:
                self.zoom = min(4, self.zoom * 2)
            self._log(f"广角变倍 {self.zoom}x")
        elif cmd == proto.CMD_ZOOM_OUT:
            with self.lock:
                self.zoom = max(1, self.zoom // 2)
            self._log(f"广角变倍 {self.zoom}x")
        elif cmd == proto.CMD_DETECTOR_SWITCH:
            with self.lock:
                current = self.pending_lens or self.active_lens
                lens = "tele" if current == "wide" else "wide"
                self.pending_lens = lens
                self.tracking_command = False
                self.goto_target = None
                self.manual_until = 0.0
                self.manual_active = False
            self._publish({"cmd": "stop"})
            self._publish({"cmd": "set_camera", "sensor": lens})
            self._log(f"镜头切换 -> {lens}")
        elif cmd == proto.CMD_OSD_ON:
            with self.lock:
                self.osd_mode = "full"
            self._publish_video_overlay()
            self._log("OSD 完整显示")
        elif cmd == proto.CMD_OSD_HALF:
            with self.lock:
                self.osd_mode = "half"
            self._publish_video_overlay()
            self._log("OSD 半消隐（仅保留锁定框）")
        elif cmd == proto.CMD_OSD_OFF:
            with self.lock:
                self.osd_mode = "off"
            self._publish_video_overlay()
            self._log("OSD 全消隐")
        elif cmd in (proto.CMD_SERVO_TRACK_ON, proto.CMD_SERVO_TRACK_OFF):
            self._log("伺服跟踪" + ("开启" if cmd == proto.CMD_SERVO_TRACK_ON else "关闭"))
        else:
            self._log(f"未实现命令 0x{cmd:02X}")

    def _goto(self, yaw: float, pitch: float, lock_after: bool) -> None:
        yaw_limits = getattr(self, "yaw_limits", proto.DEFAULT_YAW_LIMITS_DEG)
        pitch_limits = getattr(self, "pitch_limits", proto.DEFAULT_PITCH_LIMITS_DEG)
        with self.lock:
            need_stop = (
                self.goto_target is None
                or self.tracking_command
                or self.manual_active
            )
            self.goto_target = (
                clamp(yaw, yaw_limits[0], yaw_limits[1]),
                clamp(pitch, pitch_limits[0], pitch_limits[1]),
            )
            self.lock_after_goto = lock_after
            self.tracking_command = False
            self.manual_until = 0.0
            self.manual_active = False
        if need_stop:
            self._publish({"cmd": "stop"})
        self._log(f"指定角度 yaw={yaw:.2f} pitch={pitch:.2f}")

    def _image_size(self) -> tuple[int, int]:
        with self.lock:
            data = self.latest
        frame = data.get("frame", {}) if data else {}
        return int(frame.get("width") or 1920), int(frame.get("height") or 1080)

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

    def _point_lock(self, x: int, y: int) -> None:
        candidates = self._candidates()
        if not candidates:
            self._log("点选锁定失败：当前没有真值候选")
            return
        def dist2(c: dict) -> float:
            center = c.get("center_px", [0, 0])
            return (float(center[0]) - x) ** 2 + (float(center[1]) - y) ** 2
        best = min(candidates, key=dist2)
        if dist2(best) > self.args.click_radius ** 2:
            self._log("点击位置附近没有飞机，改为锁定画面内最近目标")
        self._start_track(best, auto=False)

    def _box_lock(self, cx: int, cy: int, w: int, h: int) -> None:
        with self.lock:
            data = self.latest
            active = self.active_lens
            pending = self.pending_lens
        if pending is not None:
            self._log(f"镜头切换未完成（等待 {pending} 确认）")
            return
        plugin_active = data.get("camera", {}).get("active") if data else None
        if plugin_active and plugin_active != active:
            self._log(f"镜头切换未完成（插件 {plugin_active} / 请求 {active}）")
            return
        width, height = self._image_size()
        box_w = clamp(float(w if w > 0 else self.args.track_box_w), 8.0, float(width))
        box_h = clamp(float(h if h > 0 else self.args.track_box_h), 8.0, float(height))
        x = clamp(float(cx) - box_w / 2.0, 0.0, width - box_w)
        y = clamp(float(cy) - box_h / 2.0, 0.0, height - box_h)
        box = [x / width, y / height, box_w / width, box_h / height]
        self._publish({"cmd": "track", "box": box})
        with self.lock:
            self.tracking_command = True
            self.goto_target = None
            self.manual_until = 0.0
            self.manual_active = False
        self._log(f"框选锁定 center=({cx},{cy}) size=({box_w:.0f}x{box_h:.0f})")

    def _cursor_lock(self) -> None:
        candidates = self._candidates()
        if not candidates:
            self._log("光标锁定失败：当前没有真值候选")
            return
        width, height = self._image_size()
        def dist2(c: dict) -> float:
            center = c.get("center_px", [0, 0])
            return (float(center[0]) - width / 2.0) ** 2 + (float(center[1]) - height / 2.0) ** 2
        self._start_track(min(candidates, key=dist2), auto=False)

    def _try_auto_lock(self) -> None:
        candidates = self._candidates()
        if not candidates:
            return
        width, height = self._image_size()
        def dist2(c: dict) -> float:
            center = c.get("center_px", [0, 0])
            return (float(center[0]) - width / 2.0) ** 2 + (float(center[1]) - height / 2.0) ** 2
        self._start_track(min(candidates, key=dist2), auto=True)

    def _start_track(self, candidate: dict, auto: bool) -> None:
        with self.lock:
            data = self.latest
            active = self.active_lens
            pending = self.pending_lens
        if pending is not None:
            self._log(f"镜头切换未完成（等待 {pending} 确认）")
            return
        plugin_active = data.get("camera", {}).get("active") if data else None
        if plugin_active and plugin_active != active:
            self._log(f"镜头切换未完成（插件 {plugin_active} / 请求 {active}）")
            return
        width, height = self._image_size()
        center = candidate.get("center_px", [width / 2.0, height / 2.0])
        box_w = min(self.args.track_box_w, width)
        box_h = min(self.args.track_box_h, height)
        x = clamp(float(center[0]) - box_w / 2.0, 0.0, width - box_w)
        y = clamp(float(center[1]) - box_h / 2.0, 0.0, height - box_h)
        box = [x / width, y / height, box_w / width, box_h / height]
        self._publish({"cmd": "track", "box": box})
        with self.lock:
            self.tracking_command = True
            if auto:
                self.auto_lock = True
            self.goto_target = None
            self.manual_until = 0.0
            self.manual_active = False
        self._log(f"{'自动' if auto else '点选'}锁定 {candidate.get('name')} "
                  f"center={center}")

    # ---------------- 后台循环 ----------------
    def _video_loop(self) -> None:
        while self.running:
            with self.lock:
                lens = self.active_lens
            self._switch_video(lens)
            time.sleep(0.02)

    def _goto_loop(self) -> None:
        max_rate = getattr(self, "max_rate_dps", proto.DEFAULT_MAX_RATE_DPS)
        while self.running:
            time.sleep(0.05)
            with self.lock:
                target = self.goto_target
                locked = self.locked
                tracking = self.tracking_command
                data = self.latest
            if target is None or locked or tracking:
                continue
            joints = data.get("joints_deg", {}) if data else {}
            try:
                yaw = float(joints["yaw"]["pos"])
                pitch = float(joints["pitch"]["pos"])
            except (KeyError, TypeError, ValueError):
                continue
            ey = target[0] - yaw
            ep = target[1] - pitch
            if abs(ey) < 0.2 and abs(ep) < 0.2:
                self._publish({"cmd": "manual", "yaw": 0.0, "pitch": 0.0})
                with self.lock:
                    lock_after = self.lock_after_goto
                    self.goto_target = None
                    self.lock_after_goto = False
                    if lock_after:
                        self.locked = True
                self._log("指定角度到位" + ("，已电锁" if lock_after else ""))
            else:
                self._publish({
                    "cmd": "manual",
                    "yaw": clamp(2.0 * ey, -max_rate, max_rate),
                    "pitch": clamp(2.0 * ep, -max_rate, max_rate),
                })

    def _manual_watchdog(self) -> None:
        while self.running:
            time.sleep(0.05)
            with self.lock:
                until = self.manual_until
            if until and time.monotonic() > until:
                self._publish({"cmd": "manual", "yaw": 0.0, "pitch": 0.0})
                with self.lock:
                    self.manual_until = 0.0
                    self.manual_active = False

    def _auto_lock_loop(self) -> None:
        while self.running:
            time.sleep(0.2)
            with self.lock:
                enabled = self.recognition_enabled and self.auto_lock
                tracking = self.tracking_command
                data = self.latest
            if not enabled:
                continue
            state = data.get("tracking", {}).get("state") if data else None
            mode = data.get("mode") if data else None
            if tracking and mode == "TRACK" and state in ("INIT", "TRACK"):
                continue
            if tracking and state in ("LOST", "FAULT", "IDLE"):
                with self.lock:
                    self.tracking_command = False
            self._try_auto_lock()

    def _log(self, message: str) -> None:
        if self.args.verbose:
            print(message, flush=True)

    def run(self) -> None:
        threads = [
            threading.Thread(target=self._goto_loop, daemon=True),
            threading.Thread(target=self._manual_watchdog, daemon=True),
            threading.Thread(target=self._auto_lock_loop, daemon=True),
        ]
        video_thread = None
        if self.args.video:
            video_thread = threading.Thread(target=self._video_loop, daemon=True)
            threads.append(video_thread)
        for thread in threads:
            thread.start()
        for signum in (signal.SIGINT, signal.SIGTERM):
            signal.signal(signum, lambda *_args: setattr(self, "running", False))
        print(f"网关启动：控制/遥测 TCP {self.args.control_host}:{self.args.control_port}，"
              f"限位 yaw={self.yaw_limits} pitch={self.pitch_limits}，"
              "客户端主动建连后立即流式推送 104 字节遥测", flush=True)
        try:
            while self.running:
                with self.lock:
                    client = self.client_sock
                rlist = [self.server_sock] + ([client] if client is not None else [])
                try:
                    readable, _, _ = select.select(rlist, [], [], 0.1)
                except (InterruptedError, ValueError, OSError):
                    continue
                for sock in readable:
                    if sock is self.server_sock:
                        self._accept_client()
                    else:
                        self._receive_client_chunk(sock)
        except KeyboardInterrupt:
            pass
        finally:
            self.running = False
            self._drop_client(stop_motion=False)
            if video_thread is not None:
                video_thread.join()
            self._stop_video()
            if self.rtsp_process is not None:
                self.rtsp_process.terminate()
                try:
                    self.rtsp_process.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    self.rtsp_process.kill()
            self.server_sock.close()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="aisheng-d65 二进制 TCP 网关")
    parser.add_argument("--control-host", default="0.0.0.0")
    parser.add_argument("--control-port", type=int, default=8001)
    parser.add_argument("--topic-prefix", default="/aisheng_d65")
    parser.add_argument("--image-topic", default="",
                        help="广角图像话题；默认 <topic-prefix>/camera")
    parser.add_argument("--tele-image-topic", default="",
                        help="长焦图像话题；默认 <topic-prefix>/camera_tele")
    parser.add_argument("--click-radius", type=float, default=80.0,
                        help="双击命中真值候选的最大像素距离")
    parser.add_argument("--track-box-w", type=float, default=80.0)
    parser.add_argument("--track-box-h", type=float, default=60.0)
    parser.add_argument("--video", action="store_true", help="启用单路 RTSP 视频")
    parser.add_argument("--video-host", default="127.0.0.1")
    parser.add_argument("--video-port", type=int, default=7001,
                        help="内部单路 RTP 端口（供 RTSP 服务读取）")
    parser.add_argument("--rtsp-port", type=int, default=8554)
    parser.add_argument("--rtsp-mount", default="/aisheng_d65_1")
    parser.add_argument("--external-rtsp", action="store_true",
                        help="由外部共享 RTSP 服务监听端口，网关仅推本地 RTP")
    parser.add_argument("--video-width", type=int, default=1920,
                        help="编码宽度；需与相机输出一致")
    parser.add_argument("--video-height", type=int, default=1080,
                        help="编码高度；需与相机输出一致")
    parser.add_argument("--video-fps", type=int, default=30,
                        help="编码帧率（默认：30）")
    parser.add_argument("--bitrate", type=int, default=8000)
    parser.add_argument("--verbose", action="store_true")
    return parser.parse_args()


if __name__ == "__main__":
    try:
        Gateway(parse_args()).run()
    except HardwareVideoError as exc:
        print(f"网关视频硬件编解码前置条件未满足：{exc}", file=sys.stderr, flush=True)
        raise SystemExit(2) from exc
