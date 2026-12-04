#!/usr/bin/env python3
"""网关视频覆盖层映射不需要NVENC即可执行的测试。"""
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from gateway.main import _detection_boxes, _gate  # noqa: E402


class OverlayMappingTest(unittest.TestCase):
    def test_gate_accepts_list_and_mapping(self):
        self.assertEqual(_gate({"gate_px": [1, 2, 3, 4]}), (1, 2, 3, 4))
        self.assertEqual(_gate({"gate_px": {"x": 1, "y": 2, "w": 3, "h": 4}}),
                         (1, 2, 3, 4))
        self.assertIsNone(_gate({"gate_px": [1, 2]}))

    def test_detection_boxes_are_limited_to_four(self):
        payload = {"targets": [
            {"box_px": [index, 2, 3, 4]} for index in range(6)
        ]}
        self.assertEqual(_detection_boxes(payload), (
            (0, 2, 3, 4), (1, 2, 3, 4),
            (2, 2, 3, 4), (3, 2, 3, 4),
        ))


    def test_detection_boxes_respect_recognition_and_exclude_locked(self):
        payload = {
            "recognition_enabled": False,
            "targets": [{"name": "a", "box_px": [10, 20, 40, 30]}],
        }
        self.assertEqual(_detection_boxes(payload), ())
        payload_locked = {
            "recognition_enabled": True,
            "locked_target_name": "a",
            "gate_px": [10, 20, 40, 30],
            "targets": [
                {"name": "a", "box_px": [10, 20, 40, 30]},
                {"name": "b", "box_px": [100, 120, 50, 40]},
            ],
        }
        self.assertEqual(_detection_boxes(payload_locked), ((100, 120, 50, 40),))

    def test_overlay_draws_red_detection_and_white_crosshair_lock(self):
        import numpy as np
        from video.overlay import RED_RGB, WHITE_RGB, apply_video_overlay
        raw = np.full((240, 320, 3), 110, dtype=np.uint8).tobytes()
        out = apply_video_overlay(
            raw, 320, 240,
            tracking_box=(110, 80, 80, 60),
            detection_boxes=((20, 20, 50, 40),),
            osd_mode="full",
        )
        img = np.frombuffer(out, dtype=np.uint8).reshape(240, 320, 3)
        self.assertEqual(tuple(img[20, 40]), RED_RGB)
        self.assertEqual(tuple(img[80, 140]), WHITE_RGB)
        self.assertEqual(tuple(img[70, 150]), WHITE_RGB)

if __name__ == "__main__":
    unittest.main(verbosity=2)
