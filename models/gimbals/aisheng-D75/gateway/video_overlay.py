"""导引头视频流目标检测框与跟踪锁定框 OpenCV 叠加绘制。"""
from __future__ import annotations

from collections.abc import Iterable, Sequence

import cv2
import numpy as np

RED_RGB = (255, 0, 0)
WHITE_RGB = (255, 255, 255)
OUTLINE_RGB = (20, 20, 20)


def _clamp_box(box: Sequence[float], width: int, height: int) -> tuple[int, int, int, int] | None:
    if not isinstance(box, (list, tuple)) or len(box) != 4:
        return None
    try:
        x, y, w, h = (float(box[0]), float(box[1]), float(box[2]), float(box[3]))
    except (TypeError, ValueError):
        return None
    if not (np.isfinite(x) and np.isfinite(y) and np.isfinite(w) and np.isfinite(h)):
        return None
    if w <= 0.0 or h <= 0.0:
        return None
    x0 = max(0, min(width - 1, int(round(x))))
    y0 = max(0, min(height - 1, int(round(y))))
    x1 = max(0, min(width - 1, int(round(x + w))))
    y1 = max(0, min(height - 1, int(round(y + h))))
    if x1 - x0 < 6 or y1 - y0 < 6:
        return None
    return x0, y0, x1, y1


def draw_detection_box(rgb: np.ndarray, box: Sequence[float], thickness: int = 2) -> bool:
    """在 RGB 帧上绘制未锁定检测目标的红色矩形框。"""
    height, width = rgb.shape[:2]
    clamped = _clamp_box(box, width, height)
    if clamped is None:
        return False
    x0, y0, x1, y1 = clamped
    cv2.rectangle(rgb, (x0, y0), (x1, y1), RED_RGB, thickness, cv2.LINE_8)
    return True


def draw_locked_crosshair_box(rgb: np.ndarray, box: Sequence[float], thickness: int = 2) -> bool:
    """在 RGB 帧上绘制已锁定目标的白色十字波门框（外贴深色对比描边，中心留空）。"""
    height, width = rgb.shape[:2]
    clamped = _clamp_box(box, width, height)
    if clamped is None:
        return False
    x0, y0, x1, y1 = clamped
    cx = (x0 + x1) // 2
    cy = (y0 + y1) // 2
    short_side = min(x1 - x0, y1 - y0)
    tick_out = max(12, short_side // 4)
    tick_in = min(max(6, short_side // 6), max(2, short_side // 2 - 6))
    segments = (
        ((cx, max(0, y0 - tick_out)), (cx, min(height - 1, y0 + tick_in))),
        ((cx, max(0, y1 - tick_in)), (cx, min(height - 1, y1 + tick_out))),
        ((max(0, x0 - tick_out), cy), (min(width - 1, x0 + tick_in), cy)),
        ((max(0, x1 - tick_in), cy), (min(width - 1, x1 + tick_out), cy)),
    )
    outline_thickness = thickness + 2
    cv2.rectangle(rgb, (x0, y0), (x1, y1), OUTLINE_RGB, outline_thickness, cv2.LINE_8)
    for start, end in segments:
        cv2.line(rgb, start, end, OUTLINE_RGB, outline_thickness, cv2.LINE_8)
    cv2.rectangle(rgb, (x0, y0), (x1, y1), WHITE_RGB, thickness, cv2.LINE_8)
    for start, end in segments:
        cv2.line(rgb, start, end, WHITE_RGB, thickness, cv2.LINE_8)
    return True


def apply_video_overlay(
    data: bytes,
    width: int,
    height: int,
    *,
    tracking_box: Sequence[float] | None = None,
    detection_boxes: Iterable[Sequence[float]] = (),
    osd_mode: str = "full",
) -> bytes:
    """按 OSD 模式将红色检测框与白色十字锁定框烧录到 RGB888 视频帧字节中。"""
    if osd_mode == "off":
        return data
    det_list = tuple(detection_boxes)[:4] if osd_mode == "full" else ()
    has_track = tracking_box is not None and osd_mode in ("full", "half")
    if not det_list and not has_track:
        return data
    if len(data) != width * height * 3:
        return data
    rgb = np.frombuffer(data, dtype=np.uint8).reshape(height, width, 3).copy()
    drawn = False
    for box in det_list:
        drawn = draw_detection_box(rgb, box) or drawn
    if has_track and tracking_box is not None:
        drawn = draw_locked_crosshair_box(rgb, tracking_box) or drawn
    return rgb.tobytes() if drawn else data
