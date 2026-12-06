#!/usr/bin/env python3
"""艾晟导引头 RTSP 视频流检测框（红）与锁定框（白十字）叠加单元测试。"""
from __future__ import annotations

from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from gateway.video_overlay import (  # noqa: E402
    OUTLINE_RGB,
    RED_RGB,
    WHITE_RGB,
    apply_video_overlay,
)


class AishengVideoOverlayTest(unittest.TestCase):
    def _blank(self, w: int = 320, h: int = 240, fill: int = 120) -> bytes:
        return np.full((h, w, 3), fill, dtype=np.uint8).tobytes()

    def test_no_boxes_returns_original_bytes_without_copy(self):
        raw = self._blank()
        out = apply_video_overlay(raw, 320, 240, tracking_box=None, detection_boxes=(), osd_mode="full")
        self.assertIs(out, raw)

    def test_detection_box_draws_pure_red_rectangle(self):
        raw = self._blank()
        out = apply_video_overlay(raw, 320, 240, detection_boxes=((100, 80, 60, 40),), osd_mode="full")
        img = np.frombuffer(out, dtype=np.uint8).reshape(240, 320, 3)
        self.assertEqual(tuple(img[80, 120]), RED_RGB)
        self.assertEqual(tuple(img[120, 120]), RED_RGB)
        self.assertEqual(tuple(img[100, 100]), RED_RGB)
        self.assertEqual(tuple(img[100, 160]), RED_RGB)
        self.assertEqual(tuple(img[100, 130]), (120, 120, 120))

    def test_locked_box_draws_white_crosshair_with_outline_and_hollow_center(self):
        raw = self._blank()
        out = apply_video_overlay(raw, 320, 240, tracking_box=(110, 80, 80, 60), osd_mode="full")
        img = np.frombuffer(out, dtype=np.uint8).reshape(240, 320, 3)
        self.assertEqual(tuple(img[80, 140]), WHITE_RGB)
        self.assertEqual(tuple(img[140, 140]), WHITE_RGB)
        self.assertEqual(tuple(img[110, 110]), WHITE_RGB)
        self.assertEqual(tuple(img[110, 190]), WHITE_RGB)
        self.assertEqual(tuple(img[70, 150]), WHITE_RGB)
        self.assertEqual(tuple(img[150, 150]), WHITE_RGB)
        self.assertEqual(tuple(img[110, 100]), WHITE_RGB)
        self.assertEqual(tuple(img[110, 200]), WHITE_RGB)
        self.assertEqual(tuple(img[78, 135]), OUTLINE_RGB)
        self.assertEqual(tuple(img[110, 150]), (120, 120, 120))

    def test_osd_half_hides_detection_keeps_locked_and_off_hides_all(self):
        raw = self._blank()
        half = apply_video_overlay(
            raw, 320, 240,
            tracking_box=(110, 80, 80, 60),
            detection_boxes=((20, 20, 40, 30),),
            osd_mode="half",
        )
        img_half = np.frombuffer(half, dtype=np.uint8).reshape(240, 320, 3)
        self.assertEqual(tuple(img_half[20, 35]), (120, 120, 120))
        self.assertEqual(tuple(img_half[80, 140]), WHITE_RGB)
        off = apply_video_overlay(
            raw, 320, 240,
            tracking_box=(110, 80, 80, 60),
            detection_boxes=((20, 20, 40, 30),),
            osd_mode="off",
        )
        self.assertIs(off, raw)


if __name__ == "__main__":
    unittest.main(verbosity=2)
