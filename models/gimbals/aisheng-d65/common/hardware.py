"""NVIDIA H.264 GStreamer 硬件编解码前置检查；严禁软件回退。"""
from __future__ import annotations

from dataclasses import dataclass

try:
    import gi
    gi.require_version("Gst", "1.0")
    from gi.repository import Gst
    Gst.init(None)
    GST_IMPORT_ERROR = ""
except (ImportError, ValueError) as exc:
    Gst = None
    GST_IMPORT_ERROR = str(exc)


ENCODER_CANDIDATES = ("nvcudah264enc", "nvautogpuh264enc", "nvh264enc")
DECODER = "nvh264dec"


class HardwareVideoError(RuntimeError):
    """NVIDIA GStreamer 硬件编解码不可用时抛出的前置条件错误。"""


@dataclass(frozen=True)
class HardwareElements:
    encoder: str
    decoder: str = DECODER


def _loadable(name: str) -> bool:
    if Gst is None:
        return False
    factory = Gst.ElementFactory.find(name)
    if factory is None:
        return False
    try:
        element = factory.create(None)
    except Exception:  # noqa: BLE001
        return False
    if element is None:
        return False
    try:
        if element.set_state(Gst.State.READY) == Gst.StateChangeReturn.FAILURE:
            element.set_state(Gst.State.NULL)
            return False
        element.set_state(Gst.State.NULL)
    except Exception:  # noqa: BLE001
        return False
    return True


def require_nvcodec(*, need_encoder: bool = True, need_decoder: bool = True) -> HardwareElements:
    """确认 NVIDIA 硬件编解码元素可实例化并进入 READY 状态，否则输出诊断错误。"""
    if Gst is None:
        raise HardwareVideoError(
            f"GStreamer/PyGObject 不可用：{GST_IMPORT_ERROR}；aisheng-d65 不允许软件编解码回退"
        )
    encoder = ""
    if need_encoder:
        encoder = next((name for name in ENCODER_CANDIDATES if _loadable(name)), "")
        if not encoder:
            raise HardwareVideoError(
                "缺少可加载的 NVIDIA H.264 NVENC 元素（尝试了 nvcudah264enc、"
                "nvautogpuh264enc、nvh264enc）；请检查 NVIDIA 驱动与 GStreamer nvcodec 插件。"
                "aisheng-d65 严禁 x264enc 软件回退"
            )
    if need_decoder and not _loadable(DECODER):
        raise HardwareVideoError(
            "缺少可加载的 NVIDIA H.264 NVDEC 元素 nvh264dec；请检查 NVIDIA 驱动与 "
            "GStreamer nvcodec 插件。aisheng-d65 严禁 avdec_h264 软件回退"
        )
    return HardwareElements(encoder=encoder, decoder=DECODER if need_decoder else "")


def encoder_launch_element(encoder_name: str, *, bitrate_kbps: int, fps: int) -> str:
    """按实际可用的 NVENC 元素名生成低延迟无 B 帧 CBR 编码参数段。"""
    if encoder_name in ("nvcudah264enc", "nvautogpuh264enc"):
        return (
            f"{encoder_name} preset=low-latency-hq tune=ultra-low-latency "
            f"rate-control=cbr bitrate={bitrate_kbps} gop-size={fps} "
            "zero-reorder-delay=true b-frames=0"
        )
    if encoder_name == "nvh264enc":
        return (
            f"nvh264enc preset=low-latency-hq rc-mode=cbr "
            f"bitrate={bitrate_kbps} gop-size={fps} zerolatency=true"
        )
    raise HardwareVideoError(f"不支持的非硬件 H.264 编码器：{encoder_name}")
