"""HF-2603 32 字节二进制协议与 TCP 流式切帧单元测试。"""
from __future__ import annotations

import math
from pathlib import Path
import struct
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from common import protocol as proto  # noqa: E402


class ProtocolTests(unittest.TestCase):
    def test_control_roundtrip_and_golden_layout(self) -> None:
        frame = proto.ControlFrame(
            command=proto.CMD_RECOG_ON,
            target_range_m=500,
            gate_pitch_cmd=100,
            gate_yaw_cmd=-200,
            frame_pitch_cmd_deg=5.25,
            frame_yaw_cmd_deg=-12.5,
            frame_count=0x1234,
        )
        raw = proto.encode_control(frame)
        self.assertEqual(len(raw), 32)
        self.assertEqual(raw[:3], b"\x55\xaa\x55")
        self.assertEqual(raw[3], 0x20)
        self.assertEqual(raw[4], 0x80)
        self.assertEqual(raw[5], 0x20)  # 字面十六进制 0x20
        self.assertEqual(struct.unpack_from("<H", raw, 6)[0], 500)
        self.assertEqual(struct.unpack_from("<h", raw, 8)[0], 100)
        self.assertEqual(struct.unpack_from("<h", raw, 10)[0], -200)
        self.assertEqual(struct.unpack_from("<h", raw, 12)[0], 525)
        self.assertEqual(struct.unpack_from("<h", raw, 14)[0], -1250)
        self.assertEqual(raw[16:29], b"\x00" * 13)
        self.assertEqual(struct.unpack_from("<H", raw, 29)[0], 0x1234)
        self.assertEqual(raw[31], sum(raw[3:31]) & 0xFF)
        decoded = proto.decode_control(raw)
        self.assertEqual(decoded, frame)

    def test_literal_hex_supported_commands(self) -> None:
        self.assertEqual(
            proto.SUPPORTED_COMMANDS,
            frozenset({0x00, 0x01, 0x02, 0x19, 0x20, 0x25}),
        )
        for cmd in proto.SUPPORTED_COMMANDS:
            raw = proto.encode_control(proto.ControlFrame(command=cmd))
            self.assertEqual(proto.decode_control(raw).command, cmd)

    def test_telemetry_roundtrip_and_clamping(self) -> None:
        frame = proto.TelemetryFrame(
            status=proto.STATUS_BIT_TRACKING | proto.STATUS_BIT_TRACK_VALID | proto.STATUS_BIT_RECOG_ON,
            pitch_deg=18.5,      # 应限幅到 +13.0
            yaw_deg=-19.0,       # 应限幅到 -13.0
            pitch_los_dps=45.0,  # 应限幅到 +30.0
            yaw_los_dps=-35.0,   # 应限幅到 -30.0
            pitch_misalignment_deg=14.0,  # 应限幅到 +10.0
            yaw_misalignment_deg=-12.0,   # 应限幅到 -10.0
            version_raw=105,
            product_id=3,
            fault_code=0,
            tracking_gate_w=240,
            tracking_gate_h=180,
            image_timestamp_ms=12345,
            send_timestamp_ms=12350,
            frame_count=65535,
        )
        raw = proto.encode_telemetry(frame)
        self.assertEqual(len(raw), 32)
        self.assertEqual(raw[:5], b"\x55\xaa\x55\x20\x90")
        self.assertEqual(raw[31], sum(raw[3:31]) & 0xFF)
        dec = proto.decode_telemetry(raw)
        self.assertAlmostEqual(dec.pitch_deg, 13.0, places=2)
        self.assertAlmostEqual(dec.yaw_deg, -13.0, places=2)
        self.assertAlmostEqual(dec.pitch_los_dps, 30.0, places=2)
        self.assertAlmostEqual(dec.yaw_los_dps, -30.0, places=2)
        self.assertAlmostEqual(dec.pitch_misalignment_deg, 10.0, places=2)
        self.assertAlmostEqual(dec.yaw_misalignment_deg, -10.0, places=2)
        self.assertTrue(dec.tracking_state and dec.tracking_valid and dec.recognition_enabled)
        self.assertFalse(dec.fired)
        self.assertEqual(dec.tracking_gate_w, 240)
        self.assertEqual(dec.tracking_gate_h, 180)
        self.assertEqual(dec.version, 1.05)

        js = proto.telemetry_to_json_dict(dec)
        self.assertEqual(js["tracking_gate_w"], 240)
        self.assertAlmostEqual(js["pitch_angle_deg"], 13.0)
        self.assertAlmostEqual(js["yaw_los_rate_dps"], -30.0)
        self.assertTrue(js["recognition_enabled"])

    def test_invalid_inputs_and_corruption_rejected(self) -> None:
        with self.assertRaises(ValueError):
            proto.encode_control(proto.ControlFrame(frame_pitch_cmd_deg=15.0))
        with self.assertRaises(ValueError):
            proto.encode_control(proto.ControlFrame(frame_yaw_cmd_deg=math.nan))
        with self.assertRaises(ValueError):
            proto.encode_control(proto.ControlFrame(command=True))  # type: ignore[arg-type]

        valid = bytearray(proto.encode_telemetry(proto.TelemetryFrame()))
        bad_cs = bytes(valid[:-1] + bytes([(valid[-1] ^ 0xFF)]))
        with self.assertRaises(ValueError):
            proto.decode_telemetry(bad_cs)
        with self.assertRaises(ValueError):
            proto.decode_control(bytes(valid))  # 错误信息标识 0x90
        with self.assertRaises(ValueError):
            proto.decode_telemetry(bytes(valid[:-1]))

    def test_tcp_stream_parser_sticky_split_and_resync(self) -> None:
        parser = proto.control_stream_parser()
        f1 = proto.encode_control(proto.ControlFrame(command=proto.CMD_LOCK_TARGET, frame_count=1))
        f2 = proto.encode_control(proto.ControlFrame(command=proto.CMD_RECENTER, frame_count=2))
        bad_frame = bytearray(f1)
        bad_frame[-1] ^= 0x01
        stream = b"\x00\x55\x11" + bytes(bad_frame) + f1 + f2
        # 逐 7 字节拆包喂入
        got = []
        for i in range(0, len(stream), 7):
            got.extend(parser.feed(stream[i:i + 7]))
        self.assertEqual(len(got), 2)
        self.assertEqual(got[0][0].command, proto.CMD_LOCK_TARGET)
        self.assertEqual(got[1][0].command, proto.CMD_RECENTER)
        self.assertGreater(parser.dropped_bytes, 0)
        self.assertGreaterEqual(parser.decode_errors, 1)


if __name__ == "__main__":
    unittest.main()
