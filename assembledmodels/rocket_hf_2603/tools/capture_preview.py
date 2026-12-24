#!/usr/bin/env python3
"""使用 headless Gazebo overview 相机抓取 rocket_hf_2603 整机与近景真实渲染图。"""
from __future__ import annotations

import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

import cv2
import numpy as np

from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node

ROOT = Path(__file__).resolve().parents[1]
REPO = ROOT.parents[1]


def capture_world(world_sdf: Path, out_png: Path, partition: str, timeout_s: float = 20.0) -> None:
    env = os.environ.copy()
    resource_paths = [
        str(REPO / "assembledmodels"),
        str(REPO / "models/vehicles"),
        str(REPO / "models/gimbals"),
    ]
    if env.get("GZ_SIM_RESOURCE_PATH"):
        resource_paths.append(env["GZ_SIM_RESOURCE_PATH"])
    env["GZ_SIM_RESOURCE_PATH"] = ":".join(resource_paths)
    env["GZ_PARTITION"] = partition
    env["GZ_IP"] = "127.0.0.1"

    os.environ["GZ_PARTITION"] = partition
    os.environ["GZ_IP"] = "127.0.0.1"
    node = Node()
    got = threading.Event()
    captured: list[np.ndarray] = []

    def on_img(msg: Image) -> None:
        if got.is_set():
            return
        if msg.width <= 0 or msg.height <= 0 or len(msg.data) < msg.width * msg.height * 3:
            return
        rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3).copy()
        captured.append(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        got.set()

    node.subscribe(Image, "/rocket_hf_2603/overview", on_img)
    proc = subprocess.Popen(
        ["gz", "sim", "-s", "-r", "--headless-rendering", str(world_sdf)],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    try:
        if not got.wait(timeout=timeout_s):
            raise RuntimeError(f"等待 Gazebo overview 渲染超时：{world_sdf}")
        out_png.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(out_png), captured[0])
        print(f"已保存 Gazebo 渲染图：{out_png}")
    finally:
        try:
            os.killpg(proc.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        try:
            proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            proc.wait(timeout=3.0)


def main() -> int:
    pid = os.getpid()
    capture_world(ROOT / "tests/world.sdf", ROOT / "docs/preview.png", f"hf2603_cap_overall_{pid}")
    capture_world(ROOT / "tests/closeup.sdf", ROOT / "docs/closeup.png", f"hf2603_cap_close_{pid}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
