#!/usr/bin/env python3
"""TCP 8001 会话、建连即推流、流式切帧、检测/锁定与镜头切换回归。"""
from pathlib import Path
import socket
import sys
import threading
import time
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from common import protocol as proto
from gateway.main import Gateway


class TcpSessionTest(unittest.TestCase):
    def setUp(self):
        self.gateway = Gateway.__new__(Gateway)
        g = self.gateway
        g.lock = threading.Lock()
        g.tx_lock = threading.Lock()
        g.args = SimpleNamespace(
            verbose=False, video=False, click_radius=80.0,
            track_box_w=80.0, track_box_h=60.0)
        g.server_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        g.server_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        g.server_sock.bind(("127.0.0.1", 0))
        g.server_sock.listen(4)
        g.server_sock.setblocking(False)
        self.addCleanup(g.server_sock.close)
        g.client_sock = None
        g.telemetry_peer = None
        g.control_parser = proto.control_stream_parser()
        g.latest = {
            "frame": {"width": 1920, "height": 1080},
            "camera": {"active": "wide"},
            "truth_candidates": [
                {"name": "target_aircraft", "center_px": [960.0, 540.0], "depth": 50.0},
                {"name": "target_aircraft_2", "center_px": [1200.0, 500.0], "depth": 80.0},
            ],
        }
        g.locked = True
        g.recognition_enabled = False
        g.auto_lock = False
        g.target_algo = 0
        g.tracking_command = False
        g.goto_target = None
        g.lock_after_goto = False
        g.manual_until = 0.0
        g.manual_active = False
        g.zoom = 1
        g.active_lens = "wide"
        g.pending_lens = None
        g.last_discrete = None
        g.last_discrete_time = 0.0
        g.last_control = None
        g.last_control_mono = 0.0
        g.rx_control = g.tx_telemetry = g.tx_errors = 0
        self.published = []
        g._publish = self.published.append
        self.addCleanup(lambda: g._drop_client(stop_motion=False))

    def connect_client(self) -> socket.socket:
        client = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        client.settimeout(1.0)
        client.connect(self.gateway.server_sock.getsockname())
        self.addCleanup(client.close)
        self.gateway._accept_client()
        return client

    def test_connected_client_receives_telemetry_without_heartbeat(self):
        client = self.connect_client()
        self.gateway._send_telemetry(proto.TelemetryFrame(yaw_deg=12.34, work_state=0x08))
        raw = client.recv(2048)
        decoded = proto.decode_telemetry(raw)
        self.assertAlmostEqual(decoded.yaw_deg, 12.34, places=2)
        self.assertEqual(self.gateway.telemetry_peer, client.getsockname())

    def test_new_tcp_client_replaces_previous_client(self):
        first = self.connect_client()
        second = self.connect_client()
        self.gateway._send_telemetry(proto.TelemetryFrame(timestamp_ms=77))
        self.assertEqual(proto.decode_telemetry(second.recv(2048)).timestamp_ms, 77)
        self.assertEqual(first.recv(2048), b"")
        self.assertEqual(self.gateway.telemetry_peer, second.getsockname())

    def test_fragmented_and_concatenated_control_frames_parse_cleanly(self):
        client = self.connect_client()
        payload = (
            b"\xff\x00"
            + proto.make_control(proto.CMD_AUTO_RECOGNITION_ON)
            + proto.make_control(proto.CMD_AUTO_LOCK_ON)
        )
        client.sendall(payload[:25])
        time.sleep(0.02)
        self.gateway._receive_client_chunk(self.gateway.client_sock)
        self.assertFalse(self.gateway.recognition_enabled)
        client.sendall(payload[25:])
        time.sleep(0.02)
        self.gateway._receive_client_chunk(self.gateway.client_sock)
        self.assertTrue(self.gateway.recognition_enabled)
        self.assertTrue(self.gateway.auto_lock)

    def test_auto_lock_requires_recognition_and_0xF5_preserves_recognition(self):
        # 真实吊舱：未开 0x3F 直接发 0x5F 无效
        self.gateway._on_control(proto.make_control(proto.CMD_AUTO_LOCK_ON))
        self.assertFalse(self.gateway.auto_lock)
        tlm = self.gateway._build_telemetry(self.gateway.latest)
        self.assertEqual((tlm.status_control2 >> 2) & 0x3, 0)
        self.assertEqual(tlm.autonomous, 0)

        # 先 0x3F，再 0x5F
        self.gateway._on_control(proto.make_control(proto.CMD_AUTO_RECOGNITION_ON))
        tlm = self.gateway._build_telemetry(self.gateway.latest)
        self.assertEqual((tlm.status_control2 >> 2) & 0x3, 2)
        self.assertEqual(tlm.autonomous, 1)
        self.assertEqual((tlm.work_state >> 5) & 0x3, 2)
        self.assertEqual(tlm.targets[0].type, 4)
        self.assertEqual(tlm.targets[1].type, 4)

        self.gateway._on_control(proto.make_control(proto.CMD_AUTO_LOCK_ON))
        tlm = self.gateway._build_telemetry(self.gateway.latest)
        self.assertEqual((tlm.status_control2 >> 2) & 0x3, 3)

        # 0xF5 关闭自动锁定但保留自主识别 (mode 11 -> 10)
        self.gateway._on_control(proto.make_control(proto.CMD_AUTO_LOCK_OFF))
        self.assertTrue(self.gateway.recognition_enabled)
        self.assertFalse(self.gateway.auto_lock)
        tlm = self.gateway._build_telemetry(self.gateway.latest)
        self.assertEqual((tlm.status_control2 >> 2) & 0x3, 2)

        # 0xF3 彻底关闭识别
        self.gateway._on_control(proto.make_control(proto.CMD_AUTO_RECOGNITION_OFF))
        tlm = self.gateway._build_telemetry(self.gateway.latest)
        self.assertEqual((tlm.status_control2 >> 2) & 0x3, 0)
        self.assertEqual(tlm.autonomous, 0)
        self.assertEqual(tlm.targets[0].type, 0)

    def test_box_lock_uses_center_and_size_and_0x53_toggles_lens(self):
        self.gateway._on_control(proto.make_control(
            proto.CMD_BOX_LOCK, p1=1060, p2=440, p3=200, p4=160))
        self.assertEqual(self.published[-1]["cmd"], "track")
        bx, by, bw, bh = self.published[-1]["box"]
        self.assertAlmostEqual(bx * 1920, 960.0, places=3)
        self.assertAlmostEqual(by * 1080, 360.0, places=3)
        self.assertAlmostEqual(bw * 1920, 200.0, places=3)
        self.assertAlmostEqual(bh * 1080, 160.0, places=3)

        # 0x53 无参翻转，work_state bit4~3 反馈镜头，status2 bit4 为 0
        self.gateway._handle(proto.ControlFrame(command=proto.CMD_DETECTOR_SWITCH))
        self.assertEqual(self.gateway.pending_lens, "tele")
        self.gateway.active_lens = "tele"
        self.gateway.pending_lens = None
        tlm = self.gateway._build_telemetry(self.gateway.latest)
        self.assertEqual((tlm.work_state >> 3) & 0x3, 2)
        self.assertEqual(tlm.status_control2 & 0x10, 0)
        self.gateway._handle(proto.ControlFrame(command=proto.CMD_DETECTOR_SWITCH))
        self.assertEqual(self.gateway.pending_lens, "wide")

    def test_client_disconnect_clears_peer_and_stops_tracking(self):
        client = self.connect_client()
        self.gateway.tracking_command = True
        client.close()
        time.sleep(0.02)
        self.gateway._receive_client_chunk(self.gateway.client_sock)
        self.assertIsNone(self.gateway.client_sock)
        self.assertFalse(self.gateway.tracking_command)
        self.assertEqual(self.gateway.tx_telemetry, 0)

    def test_consecutive_specified_angle_updates_without_repeated_stop(self):
        self.gateway._handle(proto.ControlFrame(
            command=proto.CMD_SPECIFIED_ANGLE, p1=1000, p2=-5200))
        self.assertEqual(self.gateway.goto_target, (10.0, -52.0))
        self.assertEqual(self.published, [{"cmd": "stop"}])

        # 连续 20 Hz 预锁凝视更新目标角时不得重复发送 stop，避免云台被频繁刹停。
        self.gateway._handle(proto.ControlFrame(
            command=proto.CMD_SPECIFIED_ANGLE, p1=1500, p2=-6000))
        self.assertEqual(self.gateway.goto_target, (15.0, -60.0))
        self.assertEqual(self.published, [{"cmd": "stop"}])


if __name__ == "__main__":
    unittest.main(verbosity=2)
