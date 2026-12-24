#!/usr/bin/env python3
"""验证 rocket_hf_2603 原生几何继承、顶部替换接口、网格闭合、静态资产与两轴机械角。"""
from collections import Counter
import importlib.util
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("appearance_generator", ROOT / "tools/generate_model.py")
appearance = importlib.util.module_from_spec(spec)
spec.loader.exec_module(appearance)


class AppearanceTests(unittest.TestCase):
    def test_native_extent_and_mount(self):
        source = appearance.source_geometry()
        model = ET.parse(appearance.ROCKET / "model.sdf").getroot().find("model")
        collision = model.find("link[@name='base_link']/collision[@name='body_collision']")
        length = float(collision.findtext("geometry/cylinder/length"))
        center = appearance.transform(collision.findtext("pose"))[2, 3]
        self.assertAlmostEqual(source["min_z_m"], center - length / 2)
        self.assertAlmostEqual(source["max_z_m"], center + length / 2)
        self.assertAlmostEqual(source["length_m"], length)
        assembly, _, pod = appearance.configuration()
        mount = center + length / 2 - pod["overall_height_m"]
        np.testing.assert_allclose(
            appearance.dimensions(),
            [length, mount, mount - assembly["shoulder_length_m"]],
            atol=1e-12,
        )

    def test_cut_preserves_native_lower_triangles_and_is_closed(self):
        source, pose, scale = appearance.source_mesh("fuselage_visual")
        triangles = appearance.cut_fuselage() * scale
        triangles = triangles @ pose[:3, :3].T + pose[:3, 3]
        shoulder, mount = appearance.dimensions()[2], appearance.dimensions()[1]
        original = source[np.all(source[:, :, 2] < shoulder, axis=1)]
        retained = triangles[np.all(triangles[:, :, 2] < shoulder, axis=1)]
        np.testing.assert_allclose(retained, original, atol=1e-12)
        self.assertAlmostEqual(triangles[:, :, 2].min(), source[:, :, 2].min())
        self.assertAlmostEqual(triangles[:, :, 2].max(), mount)
        rim = triangles.reshape(-1, 3)
        rim = rim[np.isclose(rim[:, 2], mount) & (np.linalg.norm(rim[:, :2], axis=1) > 1e-10)]
        np.testing.assert_allclose(np.linalg.norm(rim[:, :2], axis=1), 0.030, atol=1e-12)
        normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
        self.assertTrue(np.all(np.linalg.norm(normals, axis=1) > 1e-14))
        edges = Counter()
        for triangle in np.round(triangles, 9):
            for index in range(3):
                edge = tuple(sorted((tuple(triangle[index]), tuple(triangle[(index + 1) % 3]))))
                edges[edge] += 1
        self.assertEqual(set(edges.values()), {2})
        signed_volume = np.einsum(
            "ij,ij->i", triangles[:, 0], np.cross(triangles[:, 1], triangles[:, 2])
        ).sum() / 6
        self.assertGreater(signed_volume, 0)

    def test_other_rocket_visuals_and_preview_marker(self):
        output = appearance.build_model().find("model/link")
        self.assertEqual(len(output.findall("collision")), 0)
        for view in ("overall", "close"):
            world = appearance.build_world(view).find("world")
            self.assertEqual(float(world.findtext("gui/plugin/camera_clip/near")), 0.005)
            marker = world.find("model[@name='ROCKET_HF_2603_LOCATION_MARKER']")
            self.assertIsNotNone(marker)
            self.assertEqual(len(marker.findall(".//collision")), 0)

    def test_actual_camera_visual_rotation_within_13_deg(self):
        source = ET.parse(appearance.POD / "model.sdf").find("model/link[@name='camera_link']/visual")
        name = source.get("name")
        source_rotation = appearance.transform(source.findtext("pose"))[:3, :3]
        for yaw, pitch in ((0, 0), (-13, 0), (13, 0), (0, -13), (0, 13), (13, -13), (-13, 13)):
            with self.subTest(yaw=yaw, pitch=pitch):
                model = appearance.build_model(yaw, pitch)
                camera = model.find(f"model/link/visual[@name='pod_camera_link_{name}']")
                actual = (
                    appearance.transform(camera.findtext("pose"))[:3, :3]
                    @ source_rotation.T
                    @ np.array([0.0, 0.0, 1.0])
                )
                y, p = math.radians(yaw), math.radians(pitch)
                np.testing.assert_allclose(
                    actual, (-math.sin(p), -math.sin(y) * math.cos(p), math.cos(y) * math.cos(p)), atol=1e-10
                )
        for bad in (-13.1, 13.1, float("nan")):
            with self.assertRaises(ValueError):
                appearance.build_model(yaw_deg=bad)
            with self.assertRaises(ValueError):
                appearance.build_model(pitch_deg=bad)

    def test_regeneration_matches_checked_assets(self):
        with tempfile.TemporaryDirectory(prefix="rocket-hf-2603-check-") as temporary:
            subprocess.run(
                [sys.executable, str(ROOT / "tools/generate_model.py"), "--output-dir", temporary],
                check=True, stdout=subprocess.PIPE, text=True,
            )
            for relative in ("model.sdf", "model.config", "meshes/fuselage_cut.stl",
                             "tests/world.sdf", "tests/closeup.sdf"):
                self.assertEqual(
                    (Path(temporary) / relative).read_bytes(), (ROOT / relative).read_bytes(), relative
                )


if __name__ == "__main__":
    unittest.main(verbosity=2)
