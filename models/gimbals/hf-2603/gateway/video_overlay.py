"""HF-2603 视频流 OSD 叠加绘制（参考《产品使用说明书》1.3.2 节）。

叠加元素：
- 虚线检测框（识别开启时）与实线十字锁定波门框（跟踪有效时）；
- 画面中心小十字；
- 上方偏航框架角刻度与数值、右侧俯仰框架角刻度与数值；
- 左下角工作状态（S/TA）、识别开关（det open/close）、帧号与状态提示。
"""
from __future__ import annotations

from collections.abc import Iterable, Sequence

import cv2
import numpy as np

RED_RGB = (255, 60, 60)
WHITE_RGB = (255, 255, 255)
OUTLINE_RGB = (20, 20, 20)
HUD_RGB = (235, 245, 255)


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


def _draw_dashed_line(rgb: np.ndarray, p0: tuple[int, int], p1: tuple[int, int],
                      color: tuple[int, int, int], thickness: int = 2,
                      dash_len: int = 8, gap_len: int = 6) -> None:
    dx = p1[0] - p0[0]
    dy = p1[1] - p0[1]
    dist = float(np.hypot(dx, dy))
    if dist < 1.0:
        return
    step = dash_len + gap_len
    pos = 0.0
    while pos < dist:
        t0 = pos / dist
        t1 = min(1.0, (pos + dash_len) / dist)
        a = (int(round(p0[0] + dx * t0)), int(round(p0[1] + dy * t0)))
        b = (int(round(p0[0] + dx * t1)), int(round(p0[1] + dy * t1)))
        cv2.line(rgb, a, b, color, thickness, cv2.LINE_8)
        pos += step


def draw_detection_box(rgb: np.ndarray, box: Sequence[float], thickness: int = 2) -> bool:
    """绘制识别目标的虚线框（红底白/亮红虚线）。"""
    height, width = rgb.shape[:2]
    clamped = _clamp_box(box, width, height)
    if clamped is None:
        return False
    x0, y0, x1, y1 = clamped
    corners = ((x0, y0), (x1, y0), (x1, y1), (x0, y1))
    for i in range(4):
        _draw_dashed_line(rgb, corners[i], corners[(i + 1) % 4], RED_RGB, thickness)
    return True


def draw_locked_crosshair_box(rgb: np.ndarray, box: Sequence[float], thickness: int = 2) -> bool:
    """绘制已锁定目标的实线白色十字波门框。"""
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


def _draw_text(rgb: np.ndarray, text: str, org: tuple[int, int], scale: float = 0.65) -> None:
    cv2.putText(rgb, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, OUTLINE_RGB, 3, cv2.LINE_AA)
    cv2.putText(rgb, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, HUD_RGB, 1, cv2.LINE_AA)


def draw_hf2603_hud(
    rgb: np.ndarray,
    *,
    yaw_deg: float = 0.0,
    pitch_deg: float = 0.0,
    tracking_valid: bool = False,
    recognition_enabled: bool = True,
    frame_seq: int = 0,
    det_count: int = 0,
) -> None:
    """绘制 HF-2603 中心十字、上方偏航/右侧俯仰框架角刻度与左下角状态信息。"""
    height, width = rgb.shape[:2]
    cx, cy = width // 2, height // 2
    # 中心小十字
    arm = max(8, min(width, height) // 60)
    gap = max(3, arm // 3)
    for p0, p1 in (
        ((cx - arm, cy), (cx - gap, cy)),
        ((cx + gap, cy), (cx + arm, cy)),
        ((cx, cy - arm), (cx, cy - gap)),
        ((cx, cy + gap), (cx, cy + arm)),
    ):
        cv2.line(rgb, p0, p1, OUTLINE_RGB, 3, cv2.LINE_8)
        cv2.line(rgb, p0, p1, WHITE_RGB, 1, cv2.LINE_8)

    # 上方偏航框架角刻度（±13°）
    bar_w = int(width * 0.42)
    x_left = cx - bar_w // 2
    x_right = cx + bar_w // 2
    y_bar = max(24, int(height * 0.05))
    cv2.line(rgb, (x_left, y_bar), (x_right, y_bar), HUD_RGB, 2, cv2.LINE_8)
    cv2.line(rgb, (x_left, y_bar), (x_left, y_bar + 10), HUD_RGB, 2, cv2.LINE_8)
    cv2.line(rgb, (x_right, y_bar), (x_right, y_bar + 10), HUD_RGB, 2, cv2.LINE_8)
    cv2.line(rgb, (cx, y_bar), (cx, y_bar + 8), HUD_RGB, 1, cv2.LINE_8)
    yaw_clamped = max(-13.0, min(13.0, float(yaw_deg)))
    yaw_x = int(round(cx + (yaw_clamped / 13.0) * (bar_w / 2.0)))
    cv2.line(rgb, (yaw_x, y_bar - 6), (yaw_x, y_bar + 12), WHITE_RGB, 2, cv2.LINE_8)
    _draw_text(rgb, f"{yaw_deg:+.2f}", (max(10, min(width - 110, yaw_x - 36)), max(18, y_bar - 10)), 0.55)

    # 右侧俯仰框架角刻度（±13°）
    bar_h = int(height * 0.42)
    y_top = cy - bar_h // 2
    y_bot = cy + bar_h // 2
    x_bar = min(width - 28, int(width * 0.94))
    cv2.line(rgb, (x_bar, y_top), (x_bar, y_bot), HUD_RGB, 2, cv2.LINE_8)
    cv2.line(rgb, (x_bar - 10, y_top), (x_bar, y_top), HUD_RGB, 2, cv2.LINE_8)
    cv2.line(rgb, (x_bar - 10, y_bot), (x_bar, y_bot), HUD_RGB, 2, cv2.LINE_8)
    cv2.line(rgb, (x_bar - 8, cy), (x_bar, cy), HUD_RGB, 1, cv2.LINE_8)
    pitch_clamped = max(-13.0, min(13.0, float(pitch_deg)))
    pitch_y = int(round(cy - (pitch_clamped / 13.0) * (bar_h / 2.0)))
    cv2.line(rgb, (x_bar - 12, pitch_y), (x_bar + 6, pitch_y), WHITE_RGB, 2, cv2.LINE_8)
    _draw_text(rgb, f"{pitch_deg:+.2f}", (max(10, x_bar - 105), max(24, min(height - 10, pitch_y + 6))), 0.55)

    # 左下角状态信息（S / TA, det open/close, 帧号）
    mode_tag = "TA" if tracking_valid else "S"
    det_tag = "det open" if recognition_enabled else "det close"
    score_tag = "tac95" if tracking_valid else (f"det85" if (recognition_enabled and det_count > 0) else "---")
    y0 = height - 86
    _draw_text(rgb, f"{mode_tag}  uav", (24, y0), 0.65)
    _draw_text(rgb, det_tag, (24, y0 + 28), 0.65)
    _draw_text(rgb, f"{frame_seq % 256:03d}  {score_tag}", (24, y0 + 56), 0.65)


def apply_video_overlay(
    data: bytes,
    width: int,
    height: int,
    *,
    tracking_box: Sequence[float] | None = None,
    detection_boxes: Iterable[Sequence[float]] = (),
    osd_mode: str = "full",
    yaw_deg: float = 0.0,
    pitch_deg: float = 0.0,
    recognition_enabled: bool = True,
    frame_seq: int = 0,
) -> bytes:
    """将 HF-2603 OSD、虚线检测框与实线锁定十字框烧录到 RGB888 视频帧字节中。"""
    if osd_mode == "off":
        return data
    if len(data) != width * height * 3:
        return data
    det_list = tuple(detection_boxes)[:4] if osd_mode == "full" else ()
    has_track = tracking_box is not None and osd_mode in ("full", "half")
    rgb = np.frombuffer(data, dtype=np.uint8).reshape(height, width, 3).copy()
    for box in det_list:
        draw_detection_box(rgb, box)
    if has_track and tracking_box is not None:
        draw_locked_crosshair_box(rgb, tracking_box)
    if osd_mode == "full":
        draw_hf2603_hud(
            rgb,
            yaw_deg=yaw_deg,
            pitch_deg=pitch_deg,
            tracking_valid=has_track,
            recognition_enabled=recognition_enabled,
            frame_seq=frame_seq,
            det_count=len(det_list),
        )
    return rgb.tobytes()
