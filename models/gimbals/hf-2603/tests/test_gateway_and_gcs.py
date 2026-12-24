"""HF-2603 网关指令映射、像素 2x 换算、双路独立转发与 OSD 叠加测试。"""
from __future__ import annotations

import json
from pathlib import Path
import socket
import sys
import time
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from common import protocol as proto  # noqa: E402
from gateway.video_overlay import apply_video_overlay  # noqa: E402
from ground_station.forward import TelemetryForwarder, TelemetrySample, endpoint  # noqa: E402
from ground_station import main as gcs_main  # noqa: E402


class FakePublisher:
    def __init__(self) -> None:
        self.messages: list[dict] = []

    def publish(self, msg) -> None:
        self.messages.append(json.loads(msg.data))


class GatewayAndGcsTests(unittest.TestCase):
    def _make_stub_gateway(self):
        from gateway.main import Gateway, parse_args
        gw = Gateway.__new__(Gateway)
        gw.args = parse_args(["--control-port", "0"])
        gw.lock = __import__("threading").Lock()
        gw.tx_lock = __import__("threading").Lock()
        gw.command_pub = FakePublisher()
        gw.overlay_pub = FakePublisher()
        gw.latest = {
            "mode": "TRACK",
            "sim_uptime": 1.234,
            "joints_deg": {"yaw": {"pos": 4.5, "vel": 1.0}, "pitch": {"pos": -3.25, "vel": -0.5}},
            "tracking": {"state": "TRACK", "fault": None},
            "target": {
                "valid": True,
                "entity_name": "target_aircraft",
                "box_px": [560.0, 460.0, 100.0, 80.0],
                "miss": {"valid": True, "offset_deg": [1.2, -0.8]},
            },
            "target_los": {
                "valid": True,
                "sensor_valid": True,
                "sensor_yaw_rate_dps": 6.5,
                "sensor_pitch_rate_dps": -4.25,
            },
            "truth_candidates": [
                {
                    "name": "target_aircraft",
                    "center_px": [610.0, 500.0],
                    "depth": 120.0,
                    "frame_seq": 77,
                    "valid": True,
                    "box_px": [560.0, 460.0, 100.0, 80.0],
                }
            ],
            "frame": {"width": 1224, "height": 1024, "sim_stamp": 1.220},
        }
        gw.latest_mono = time.monotonic()
        gw.recognition_enabled = True
        gw.tracking_command = False
        gw.osd_mode = "full"
        gw.version_raw = 100
        gw.product_id = 1
        gw.frame_count = 0
        gw.rx_control = 0
        gw.rejected_commands = 0
        gw.last_discrete = None
        gw.last_discrete_time = 0.0
        return gw

    def test_gateway_telemetry_scales_box_2x_and_maps_signs(self) -> None:
        gw = self._make_stub_gateway()
        tele = gw._build_telemetry(gw.latest)
        # 1224x1024 -> 2448x2048 精确 2x 缩放
        self.assertEqual(tele.tracking_gate_w, 200)
        self.assertEqual(tele.tracking_gate_h, 160)
        self.assertAlmostEqual(tele.yaw_deg, 4.5)
        self.assertAlmostEqual(tele.pitch_deg, -3.25)
        # 插件 offset_deg=[右正, 下正]，协议俯仰失调角上正 -> -(-0.8) = +0.8
        self.assertAlmostEqual(tele.yaw_misalignment_deg, 1.2)
        self.assertAlmostEqual(tele.pitch_misalignment_deg, 0.8)
        self.assertAlmostEqual(tele.yaw_los_dps, 6.5)
        self.assertAlmostEqual(tele.pitch_los_dps, -4.25)
        self.assertTrue(tele.tracking_state and tele.tracking_valid and tele.recognition_enabled)

    def test_gateway_commands_and_rejections(self) -> None:
        gw = self._make_stub_gateway()
        # 拒绝未开放控制字
        self.assertFalse(gw._on_control_frame(proto.ControlFrame(command=proto.CMD_FIRE)))
        self.assertEqual(gw.rejected_commands, 1)
        # 识别关/开
        self.assertTrue(gw._on_control_frame(proto.ControlFrame(command=proto.CMD_RECOG_OFF)))
        self.assertFalse(gw.recognition_enabled)
        self.assertTrue(gw._on_control_frame(proto.ControlFrame(command=proto.CMD_RECOG_ON)))
        self.assertTrue(gw.recognition_enabled)
        # 锁定目标 -> 发布 track
        self.assertTrue(gw._on_control_frame(proto.ControlFrame(command=proto.CMD_LOCK_TARGET)))
        self.assertEqual(gw.command_pub.messages[-1]["cmd"], "track")
        # 200ms 内重复锁定去重
        prev_len = len(gw.command_pub.messages)
        self.assertTrue(gw._on_control_frame(proto.ControlFrame(command=proto.CMD_LOCK_TARGET)))
        self.assertEqual(len(gw.command_pub.messages), prev_len)
        # 解除锁定 -> stop
        self.assertTrue(gw._on_control_frame(proto.ControlFrame(command=proto.CMD_UNLOCK)))
        self.assertEqual(gw.command_pub.messages[-1]["cmd"], "stop")
        # 归中 -> home
        self.assertTrue(gw._on_control_frame(proto.ControlFrame(command=proto.CMD_RECENTER)))
        self.assertEqual(gw.command_pub.messages[-1]["cmd"], "home")

    def test_dual_independent_forwarders(self) -> None:
        rx_json = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        rx_json.bind(("127.0.0.1", 0))
        rx_json.settimeout(1.0)
        rx_bin = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        rx_bin.bind(("127.0.0.1", 0))
        rx_bin.settimeout(1.0)
        jf = TelemetryForwarder(binary=False)
        bf = TelemetryForwarder(binary=True)
        try:
            jf.start("127.0.0.1", rx_json.getsockname()[1])
            bf.start("127.0.0.1", rx_bin.getsockname()[1])
            tele = proto.TelemetryFrame(pitch_deg=3.5, yaw_deg=-2.25, tracking_gate_w=120, frame_count=9)
            raw = proto.encode_telemetry(tele)
            sample = TelemetrySample(1, time.monotonic(), raw, proto.telemetry_to_json_dict(tele))
            jf.offer(sample)
            bf.offer(sample)
            got_json, _ = rx_json.recvfrom(4096)
            got_bin, _ = rx_bin.recvfrom(4096)
            parsed_json = json.loads(got_json.decode("utf-8"))
            self.assertAlmostEqual(parsed_json["pitch_angle_deg"], 3.5)
            self.assertEqual(parsed_json["tracking_gate_w"], 120)
            self.assertEqual(got_bin, raw)
        finally:
            jf.close()
            bf.close()
            rx_json.close()
            rx_bin.close()
        with self.assertRaises(ValueError):
            endpoint("not-an-ip", 9000)

    def test_video_overlay_and_gcs_canvas(self) -> None:
        raw_img = np.zeros((256, 306, 3), dtype=np.uint8).tobytes()
        out = apply_video_overlay(
            raw_img, 306, 256,
            tracking_box=[100, 80, 60, 50],
            detection_boxes=[[20, 20, 40, 30]],
            osd_mode="full",
            yaw_deg=2.5,
            pitch_deg=-1.5,
            recognition_enabled=True,
            frame_seq=12,
        )
        self.assertEqual(len(out), len(raw_img))
        self.assertNotEqual(out, raw_img)
        canvas = gcs_main.render_canvas(
            None,
            proto.TelemetryFrame(pitch_deg=12.5, yaw_deg=-1.0),
            connected=True,
            rx_count=10,
            status_msg="测试",
            json_fwd_snap={"active": False, "sent": 0},
            bin_fwd_snap={"active": True, "sent": 5},
            json_target=("127.0.0.1", 9100),
            bin_target=("127.0.0.1", 9000),
            buttons=gcs_main.button_layout(),
            fwd_rects=gcs_main.forward_panel_rects(),
        )
        self.assertEqual(canvas.shape, (gcs_main.DISPLAY_H + gcs_main.PANEL_H, gcs_main.DISPLAY_W, 3))


if __name__ == "__main__":
    unittest.main()
