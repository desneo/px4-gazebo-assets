#!/usr/bin/env python3
"""导引头上位机底部按钮和虚拟摇杆几何单元测试。"""
from __future__ import annotations

import importlib.util
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location(
    "aisheng_gcs", ROOT / "ground_station" / "main.py")
GCS = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(GCS)


class GcsUiTest(unittest.TestCase):
    def test_button_layout_fits_panel(self):
        buttons = GCS.button_layout()
        self.assertEqual(len(buttons), 14)
        self.assertEqual([action for _, action, _ in buttons], [
            "unlock", "lock", "recenter", "cancel", "auto", "auto_off",
            "send_angle", "wide", "tele", "zoom_in", "zoom_out",
            "zero_yaw", "zero_pitch", "stop",
        ])
        for _label, _action, (x, y, width, height) in buttons:
            self.assertGreaterEqual(x, 0)
            self.assertGreaterEqual(y, GCS.DISPLAY_H)
            self.assertLessEqual(x + width, GCS.DISPLAY_W)
            self.assertLessEqual(y + height, GCS.DISPLAY_H + GCS.PANEL_H)

    def test_hit_button(self):
        buttons = GCS.button_layout()
        label, action, _rect = buttons[0]
        hit = GCS.hit_button(buttons[0][2][0] + 2, buttons[0][2][1] + 2, buttons)
        self.assertEqual((hit[0], hit[1]), (label, action))
        self.assertIsNone(GCS.hit_button(0, 0, buttons))

    def test_joystick_deadzone_and_limit(self):
        self.assertEqual(GCS.joystick_axes(GCS.DISPLAY_W / 2, GCS.JOYSTICK_Y),
                         (0.0, 0.0))
        x, y = GCS.joystick_axes(GCS.DISPLAY_W / 2 + GCS.JOYSTICK_RADIUS,
                                 GCS.JOYSTICK_Y)
        self.assertAlmostEqual(x, 1.0)
        self.assertAlmostEqual(y, 0.0)
        x, y = GCS.joystick_axes(GCS.DISPLAY_W / 2,
                                 GCS.JOYSTICK_Y - GCS.JOYSTICK_RADIUS)
        self.assertAlmostEqual(x, 0.0)
        self.assertAlmostEqual(y, 1.0)
        x, y = GCS.joystick_axes(GCS.DISPLAY_W / 2 + 2 * GCS.JOYSTICK_RADIUS,
                                 GCS.JOYSTICK_Y)
        self.assertAlmostEqual(x, 1.0)
        self.assertAlmostEqual(y, 0.0)

    def test_button_actions_send_expected_commands(self):
        class Client:
            def __init__(self):
                self.sent = []
            def send(self, command, **kwargs):
                self.sent.append((command, kwargs))
        class Manual:
            def __init__(self):
                self.stopped = 0
            def stop(self):
                self.stopped += 1
        station = GCS.GCS.__new__(GCS.GCS)
        class Video:
            def restart(self):
                pass
        station.client = Client()
        station.manual = Manual()
        station.video = Video()
        station.active = "wide"
        station.joystick = False
        station.joystick_values = (0.0, 0.0)
        station.last_cmd = ""
        station._activate("tele")
        self.assertEqual(station.active, "tele")
        self.assertEqual(station.client.sent[-1], (GCS.proto.CMD_DETECTOR_SWITCH, {}))
        station._activate("auto")
        self.assertEqual([cmd for cmd, _ in station.client.sent[-2:]], [
            GCS.proto.CMD_AUTO_RECOGNITION_ON, GCS.proto.CMD_AUTO_LOCK_ON])
        station._activate("auto_off")
        self.assertEqual([cmd for cmd, _ in station.client.sent[-2:]], [
            GCS.proto.CMD_AUTO_LOCK_OFF, GCS.proto.CMD_AUTO_RECOGNITION_OFF])
        station._activate("stop")
        self.assertEqual(station.manual.stopped, 1)
        self.assertEqual(station.client.sent[-1][0], GCS.proto.CMD_CANCEL_LOCK)

    def test_double_click_unlocks_and_point_locks_in_protocol_pixels(self):
        import numpy as np
        class Client:
            def __init__(self):
                self.sent = []
                self.latest = GCS.proto.TelemetryFrame(
                    status_control=1 << 5, status_control2=0x01)
            def send(self, command, **kwargs):
                self.sent.append((command, kwargs))
        class Video:
            def get(self):
                return np.zeros((540, 960, 3), dtype=np.uint8)
        station = GCS.GCS.__new__(GCS.GCS)
        station.client = Client()
        station.video = Video()
        station.active = "wide"
        station.buttons = []
        station.joystick = False
        station.joystick_values = (0.0, 0.0)
        station.view_crop = (0, 0, 960, 540)
        station.view_scale_x = 1.0
        station.view_scale_y = 1.0
        station.source_size = (960, 540)
        station.last_cmd = ""
        GCS.GCS._on_mouse(station, GCS.cv2.EVENT_LBUTTONDBLCLK, 480, 270, 0, None)
        self.assertEqual(station.client.sent[0][0], GCS.proto.CMD_FRAME_UNLOCK)
        self.assertEqual(station.client.sent[1], (
            GCS.proto.CMD_POINT_LOCK, {"p1": 960, "p2": 540}))

    def test_send_angle_uses_input_values_only_on_button(self):
        from unittest import mock
        class Client:
            def __init__(self):
                self.sent = []
                self.latest = GCS.proto.TelemetryFrame(status_control=4 << 5)
            def send(self, command, **kwargs):
                self.sent.append((command, kwargs))
        class Manual:
            def stop(self):
                pass
        class Video:
            def restart(self):
                pass
        station = GCS.GCS.__new__(GCS.GCS)
        station.client = Client()
        station.manual = Manual()
        station.video = Video()
        station.active = "wide"
        station.joystick = False
        station.joystick_values = (0.0, 0.0)
        station.last_cmd = ""
        station.angle_inputs = {"yaw": "102.5", "pitch": "-84.5"}
        station._activate("send_angle")
        self.assertEqual(station.client.sent[-1], (
            GCS.proto.CMD_SPECIFIED_ANGLE, {"p1": 10250, "p2": -8450}))
        self.assertIn("yaw 102.5", station.last_cmd)

        # 超出 D65 限位（yaw ±110°、pitch -85°～+25°）应被界面拦截而不下发。
        sent_count = len(station.client.sent)
        for bad_yaw, bad_pitch in (("111.0", "0.0"), ("-111.0", "0.0"), ("0.0", "26.0"), ("0.0", "-86.0")):
            station.angle_inputs = {"yaw": bad_yaw, "pitch": bad_pitch}
            station._activate("send_angle")
            self.assertEqual(len(station.client.sent), sent_count)
            self.assertIn("超出限位", station.last_cmd)

    def test_binary_telemetry_and_manual_forward_over_tcp_control_link(self):
        import json
        import socket
        import time
        gateway = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        gateway.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        gateway.bind(("127.0.0.1", 0))
        gateway.listen(1)
        gateway.settimeout(2.0)
        out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        out.bind(("127.0.0.1", 0))
        out.settimeout(2.0)
        binary_out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        binary_out.bind(("127.0.0.1", 0))
        binary_out.settimeout(2.0)
        station = GCS.GCS.__new__(GCS.GCS)
        station.forwarder = GCS.TelemetryForwarder()
        station.binary_forwarder = GCS.TelemetryForwarder(binary=True)
        client = GCS.TelemetryClient("127.0.0.1", gateway.getsockname()[1],
                                     on_telemetry=station._offer_telemetry,
                                     discrete_spacing_s=0.0)
        station.client = client
        station.forward_inputs = {"ip": "127.0.0.1", "port": str(out.getsockname()[1])}
        station.forward_focus = None
        station.forward_selected = False
        station.binary_forward_inputs = {"ip": "127.0.0.1",
                                         "port": str(binary_out.getsockname()[1])}
        station.binary_forward_focus = None
        station.binary_forward_selected = False
        station.running = True
        conn = None
        try:
            conn, peer = gateway.accept()
            conn.settimeout(2.0)
            self.assertEqual(client.sock.getsockname(), peer)
            binary = GCS.proto.encode_telemetry(GCS.proto.TelemetryFrame(
                work_state=0x09, gate_x=960, gate_y=540, timestamp_ms=997,
                target_type=4, target_confidence=0.8,
                target_lon_deg=119.1058778, target_lat_deg=32.2178573))
            # 噪声字节与分包发送均应由流式解析器同步恢复。
            conn.sendall(b"invalid" + binary[:40])
            time.sleep(0.02)
            conn.sendall(binary[40:])
            deadline = time.monotonic() + 1.0
            while client.latest is None and time.monotonic() < deadline:
                time.sleep(0.005)
            self.assertEqual(client.count, 1)
            expected_timestamp = client.forward_snapshot[2]["timestamp"]
            self.assertEqual(client.latest.timestamp_ms, 997)
            client.send(GCS.proto.CMD_FRAME_UNLOCK)
            parser = GCS.proto.control_stream_parser()
            deadline = time.monotonic() + 1.0
            found_unlock = False
            while time.monotonic() < deadline and not found_unlock:
                chunk = conn.recv(2048)
                for frame, _raw in parser.feed(chunk):
                    if frame.command == GCS.proto.CMD_FRAME_UNLOCK:
                        found_unlock = True
                        break
            self.assertTrue(found_unlock, "未从同一 TCP 连接收到控制命令")
            station._toggle_forward()
            payload, _ = out.recvfrom(8192)
            forwarded = json.loads(payload)
            self.assertEqual(len(forwarded), 37)
            self.assertEqual(forwarded["timestamp"], expected_timestamp)
            self.assertEqual(forwarded["device_timestamp"], 997)
            self.assertEqual(forwarded["target_confidence"], [0.8, 0.0, 0.0, 0.0])
            self.assertEqual(forwarded["target_lon"], [1191058778, 0, 0, 0])
            self.assertFalse(any(name.startswith("los_omega_") for name in forwarded))
            # 同一接收快照只转发一次，时间戳不会在转发线程中被重写。
            out.settimeout(0.05)
            with self.assertRaises(socket.timeout):
                out.recvfrom(8192)
            conn.sendall(GCS.proto.encode_telemetry(
                GCS.proto.TelemetryFrame(timestamp_ms=998)))
            out.settimeout(2.0)
            payload, _ = out.recvfrom(8192)
            second = json.loads(payload)
            self.assertEqual(second["device_timestamp"], 998)
            self.assertGreater(second["timestamp"], expected_timestamp)
            self.assertEqual(station.forwarder.snapshot()["sent"], 2)
            station._toggle_forward(binary=True)
            conn.sendall(binary)
            raw_forwarded, _ = binary_out.recvfrom(8192)
            self.assertEqual(raw_forwarded, binary)
            concurrent_json = json.loads(out.recvfrom(8192)[0])
            self.assertEqual(concurrent_json["device_timestamp"], 997)
            deadline = time.monotonic() + 1.0
            while (station.forwarder.snapshot()["sent"] < 3
                   or station.binary_forwarder.snapshot()["sent"] < 1) and time.monotonic() < deadline:
                time.sleep(0.005)
            self.assertEqual(station.forwarder.snapshot()["sent"], 3)
            self.assertEqual(station.binary_forwarder.snapshot()["sent"], 1)
        finally:
            station.forwarder.close()
            station.binary_forwarder.close()
            if conn is not None:
                conn.close()
            out.close()
            binary_out.close()
            client.close()
            gateway.close()

    def test_single_axis_zero_keeps_the_other_axis(self):
        class Client:
            def __init__(self):
                self.sent = []
                self.latest = GCS.proto.TelemetryFrame(
                    status_control=4 << 5, yaw_deg=10.0, pitch_deg=20.0)
            def send(self, command, **kwargs):
                self.sent.append((command, kwargs))
        class Manual:
            def stop(self):
                pass
        class Video:
            def set_active(self, _active):
                pass
        station = GCS.GCS.__new__(GCS.GCS)
        station.client = Client()
        station.manual = Manual()
        station.wide = Video()
        station.tele = Video()
        station.active = "wide"
        station.joystick = False
        station.joystick_values = (0.0, 0.0)
        station.last_cmd = ""
        station._activate("zero_yaw")
        self.assertEqual(station.client.sent[-1], (
            GCS.proto.CMD_SPECIFIED_ANGLE, {"p1": 0, "p2": 2000}))
        station._activate("zero_pitch")
        self.assertEqual(station.client.sent[-1], (
            GCS.proto.CMD_SPECIFIED_ANGLE, {"p1": 1000, "p2": 0}))

    def test_view_render_does_not_modify_decoded_frame(self):
        import numpy as np
        station = GCS.GCS.__new__(GCS.GCS)
        station.active = "wide"
        source = np.full((GCS.DISPLAY_H, GCS.DISPLAY_W, 3), 100, dtype=np.uint8)
        frame = GCS.proto.TelemetryFrame(status_control2=1)
        display = station._view_geometry(source, frame)
        GCS.cv2.rectangle(display, (10, 10), (100, 100), (0, 255, 0), 2)
        self.assertTrue(np.all(source == 100))
        # 没有新视频时，下一次绘制仍获得干净底图。
        self.assertTrue(np.all(station._view_geometry(source, frame) == 100))

    def test_rgba_overlay_preserves_color_in_bgr_image(self):
        import numpy as np
        image = np.zeros((1, 2, 3), dtype=np.uint8)
        overlay = np.array([[[255, 20, 10, 255], [0, 0, 255, 0]]], dtype=np.uint8)
        GCS.GCS._composite_rgba(image, overlay)
        self.assertEqual(tuple(image[0, 0]), (10, 20, 255))
        self.assertEqual(tuple(image[0, 1]), (0, 0, 0))

    def test_labels_follow_pillow_availability(self):
        rows = GCS.BUTTON_ROWS if GCS._HAVE_PIL else GCS.BUTTON_ROWS_EN
        labels = [label for row in rows for label, _ in row]
        self.assertEqual(len(labels), 14)
        self.assertEqual(labels[0], "解锁" if GCS._HAVE_PIL else "UNLOCK")


if __name__ == "__main__":
    unittest.main(verbosity=2)
