#!/usr/bin/env python3
"""艾晟 D75 RTSP 单路/多路共享挂载与网关 --external-rtsp 参数单元测试。"""
from __future__ import annotations

import importlib.util
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]


def _load(name: str, relative: str):
    if str(ROOT) not in sys.path:
        sys.path.insert(0, str(ROOT))
    spec = importlib.util.spec_from_file_location(name, ROOT / relative)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class AishengD75RtspServerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rtsp_server = _load("aisheng_d75_rtsp_server_test", "gateway/rtsp_server.py")
        cls.gateway_main = _load("aisheng_d75_gateway_main_test", "gateway/main.py")

    def test_single_stream_default_uses_aircraft_one_suffix(self):
        self.assertEqual(
            self.rtsp_server.parse_streams([], "/aisheng_d75_1", 7001),
            [("/aisheng_d75_1", 7001)],
        )

    def test_multi_stream_parses_distinct_mounts_and_rtp_ports(self):
        streams = self.rtsp_server.parse_streams(
            ["/aisheng_d75_1:7001", "/aisheng_d75_2:7002"],
            "/aisheng_d75_1",
            7001,
        )
        self.assertEqual(streams, [("/aisheng_d75_1", 7001), ("/aisheng_d75_2", 7002)])

    def test_invalid_or_duplicate_stream_specs_are_rejected(self):
        bad_cases = [
            ["aisheng_d75_1:7001"],
            ["/:7001"],
            ["/aisheng_d75_1"],
            ["/aisheng_d75_1:abc"],
            ["/aisheng_d75_1:0"],
            ["/aisheng_d75_1:65536"],
            ["/aisheng_d75_1:7001", "/aisheng_d75_1:7002"],
            ["/aisheng_d75_1:7001", "/aisheng_d75_2:7001"],
        ]
        for specs in bad_cases:
            with self.subTest(specs=specs):
                with self.assertRaises(ValueError):
                    self.rtsp_server.parse_streams(specs, "/aisheng_d75_1", 7001)

    def test_gateway_defaults_and_external_rtsp_flag(self):
        with patch.object(sys, "argv", ["main.py"]):
            defaults = self.gateway_main.parse_args()
        self.assertEqual(defaults.rtsp_port, 8554)
        self.assertEqual(defaults.rtsp_mount, "/aisheng_d75_1")
        self.assertFalse(defaults.external_rtsp)

        with patch.object(sys, "argv", ["main.py", "--video", "--external-rtsp",
                                        "--rtsp-mount", "/aisheng_d75_2"]):
            external = self.gateway_main.parse_args()
        self.assertTrue(external.video)
        self.assertTrue(external.external_rtsp)
        self.assertEqual(external.rtsp_mount, "/aisheng_d75_2")


if __name__ == "__main__":
    unittest.main()
