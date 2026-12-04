"""中科 D80 检测控制（0x07/0x08）与视频叠加框（红检测框 / 白十字锁定框）单元测试。"""
from copy import deepcopy
from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))

from common.config import load_config
from common import protocol as proto
from controller.service.gimbal_bridge import BridgeCore
from controller.service.video_overlay import RED_RGB, WHITE_RGB, apply_video_overlay


class ZhongkeOverlayTest(unittest.TestCase):
    def setUp(self):
        self.config = load_config()
        self.commands = []
        self.diagnostics = []
        self.now = 0.0
        self.core = BridgeCore(self.config, self.commands.append, self.diagnostics.append,
                               clock=lambda: self.now)
        self.peer = ('127.0.0.1', 40101)
        self.sample = dict(
            config_hash=self.config['config_hash'], configured=True, motor_enabled=True,
            mechanical_valid=True, camera_ready=True, ts_mono=1.0,
            mode='IDLE', joints_deg={'yaw': {'pos': 0.0, 'vel': 0.0},
                                     'pitch': {'pos': 0.0, 'vel': 0.0}},
            tracking={'state': 'IDLE', 'fault': None},
            target={'valid': False, 'entity_name': None, 'miss': {'valid': False}},
            truth_candidates=[
                dict(name='target_a', entity_id=10, frame_seq=30, center_px=[960, 540],
                     box_px=[920, 510, 80, 60], range_m=100, depth_m=50, valid=True),
                dict(name='target_b', entity_id=11, frame_seq=30, center_px=[400, 300],
                     box_px=[360, 270, 80, 60], range_m=120, depth_m=60, valid=True),
            ],
            limits={'yaw': False, 'pitch': False}, singular=False,
        )

    def send(self, cmd, x=0, y=0):
        return self.core.receive(proto.encode_command(cmd, x, y), self.peer)

    def feed(self, **changes):
        val = deepcopy(self.sample)
        val.update(changes)
        return self.core.on_telemetry(val)

    def test_detection_on_off_and_locked_dedup(self):
        self.feed()
        self.assertEqual(self.core.video_overlay(), (None, []))
        self.assertTrue(self.send(proto.CMD_DETECTION_ON))
        fields = proto.decode_telemetry(self.feed(ts_mono=2.0))
        self.assertTrue(fields['status1'] & 8)
        tbox, dboxes = self.core.video_overlay()
        self.assertIsNone(tbox)
        self.assertEqual(dboxes, [[920.0, 510.0, 80.0, 60.0], [360.0, 270.0, 80.0, 60.0]])

        # 自动锁定 target_a 后，target_a 只出白色锁定框，target_b 保留红色检测框
        self.assertTrue(self.send(proto.CMD_AUTO_LOCK))
        valid_target = {'valid': True, 'entity_name': 'target_a', 'entity_id': 10,
                        'miss': {'valid': True, 'offset_deg': [0.1, 0.2]},
                        'box_px': [920, 510, 80, 60]}
        self.feed(ts_mono=3.0, mode='TRACK', tracking={'state': 'TRACK', 'fault': None}, target=valid_target)
        tbox, dboxes = self.core.video_overlay()
        self.assertEqual(tbox, [920.0, 510.0, 80.0, 60.0])
        self.assertEqual(dboxes, [[360.0, 270.0, 80.0, 60.0]])

        # 渲染验证：target_b 红框，target_a 白十字框
        raw = np.full((1080, 1920, 3), 100, dtype=np.uint8).tobytes()
        out = apply_video_overlay(raw, 1920, 1080, tracking_box=tbox, detection_boxes=dboxes)
        img = np.frombuffer(out, dtype=np.uint8).reshape(1080, 1920, 3)
        self.assertEqual(tuple(img[270, 390]), RED_RGB)
        self.assertEqual(tuple(img[510, 950]), WHITE_RGB)
        self.assertEqual(tuple(img[500, 960]), WHITE_RGB)

        # 关闭检测同时退出自动锁定
        self.assertTrue(self.send(proto.CMD_DETECTION_OFF))
        fields = proto.decode_telemetry(self.feed(ts_mono=4.0))
        self.assertEqual(fields['status1'] & 8, 0)
        self.assertEqual(self.core.video_overlay(), (None, []))


if __name__ == '__main__':
    unittest.main(verbosity=2)
