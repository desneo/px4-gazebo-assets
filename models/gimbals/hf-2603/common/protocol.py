"""HF-2603 32 字节二进制通信协议编解码与流式切帧解析器。

严格遵循《通信协议.pdf》协议框架 A（小端模式，有符号数采用补码）：
- 帧长固定 32 字节（0x20）：
  - 字节 0..2：帧头 0x55 0xAA 0x55
  - 字节 3   ：帧长 0x20
  - 字节 4   ：信息标识（0x80 上位机/飞控 -> 导引头；0x90 导引头 -> 上位机/飞控）
  - 字节 5..28：有效数据 24 字节（表 2 指令 / 表 3 状态反馈）
  - 字节 29..30：U16 帧计数（0..65535 循环）
  - 字节 31  ：校验和（字节 3..30 累加和低 8 位）
- 控制字严格按 PDF 表 2 字面十六进制值定义。
"""
from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
import struct

FRAME_HEADER = b"\x55\xaa\x55"
FRAME_LENGTH = 32
MSG_ID_CONTROL = 0x80
MSG_ID_TELEMETRY = 0x90

# 表 2 控制字（严格按 PDF 字面十六进制编码）
CMD_NOOP = 0x00
CMD_UNLOCK = 0x01
CMD_LOCK_TARGET = 0x02
CMD_AXIS_H_INC = 0x03
CMD_AXIS_H_DEC = 0x04
CMD_AXIS_V_INC = 0x05
CMD_AXIS_V_DEC = 0x06
CMD_FIRE = 0x07
CMD_GATE_W_INC = 0x08
CMD_GATE_W_DEC = 0x09
CMD_GATE_H_INC = 0x10
CMD_GATE_H_DEC = 0x11
CMD_GATE_H_POS_INC = 0x12
CMD_GATE_H_POS_DEC = 0x13
CMD_GATE_V_POS_INC = 0x14
CMD_GATE_V_POS_DEC = 0x15
CMD_QUICK_GATE = 0x16
CMD_EXPOSURE_INC = 0x17
CMD_EXPOSURE_DEC = 0x18
CMD_RECOG_OFF = 0x19
CMD_RECOG_ON = 0x20
CMD_PIP_ON = 0x21
CMD_PIP_OFF = 0x22
CMD_GATE_SET_POS = 0x23
CMD_FRAME_SET_ANGLE = 0x24
CMD_RECENTER = 0x25
CMD_MODEL_CAR = 0x26
CMD_MODEL_FW_UAV = 0x27
CMD_MODEL_RW_UAV = 0x28

# 当前版本已实现并开放的控制字白名单
SUPPORTED_COMMANDS = frozenset({
    CMD_NOOP,
    CMD_UNLOCK,
    CMD_LOCK_TARGET,
    CMD_RECOG_OFF,
    CMD_RECOG_ON,
    CMD_RECENTER,
})

COMMAND_NAMES = {
    CMD_NOOP: "空指令",
    CMD_UNLOCK: "解除锁定",
    CMD_LOCK_TARGET: "锁定目标",
    CMD_AXIS_H_INC: "光轴水平增加",
    CMD_AXIS_H_DEC: "光轴水平减小",
    CMD_AXIS_V_INC: "光轴垂直增加",
    CMD_AXIS_V_DEC: "光轴垂直减小",
    CMD_FIRE: "击发",
    CMD_GATE_W_INC: "波门水平尺寸增加",
    CMD_GATE_W_DEC: "波门水平尺寸减小",
    CMD_GATE_H_INC: "波门垂直尺寸增加",
    CMD_GATE_H_DEC: "波门垂直尺寸减小",
    CMD_GATE_H_POS_INC: "波门水平位置增加",
    CMD_GATE_H_POS_DEC: "波门水平位置减小",
    CMD_GATE_V_POS_INC: "波门垂直位置增加",
    CMD_GATE_V_POS_DEC: "波门垂直位置减小",
    CMD_QUICK_GATE: "快速波门切换",
    CMD_EXPOSURE_INC: "手动曝光增加",
    CMD_EXPOSURE_DEC: "手动曝光减小",
    CMD_RECOG_OFF: "目标辅助提示关",
    CMD_RECOG_ON: "目标辅助提示开",
    CMD_PIP_ON: "画中画开",
    CMD_PIP_OFF: "画中画关",
    CMD_GATE_SET_POS: "波门位置装订",
    CMD_FRAME_SET_ANGLE: "框架角位置装订",
    CMD_RECENTER: "归中",
    CMD_MODEL_CAR: "车模型",
    CMD_MODEL_FW_UAV: "固定翼无人机模型",
    CMD_MODEL_RW_UAV: "旋翼无人机模型",
}

# 状态位（字节 5）
STATUS_BIT_TRACKING = 1 << 0
STATUS_BIT_TRACK_VALID = 1 << 1
STATUS_BIT_RECOG_ON = 1 << 2
STATUS_BIT_FIRED = 1 << 3

# 故障位（字节 20）
FAULT_BIT_CAMERA = 1 << 0
FAULT_BIT_GYRO = 1 << 1
FAULT_BIT_MOTOR = 1 << 2
FAULT_BIT_ENCODER = 1 << 3
FAULT_BIT_TRACKER = 1 << 4
FAULT_BIT_SERVO = 1 << 5

DEFAULT_YAW_LIMITS_DEG = (-13.0, 13.0)
DEFAULT_PITCH_LIMITS_DEG = (-13.0, 13.0)
DEFAULT_MAX_RATE_DPS = 30.0

ANGLE_LIMIT_DEG = 13.0
LOS_RATE_LIMIT_DPS = 30.0
MISALIGN_LIMIT_DEG = 10.0
GATE_PITCH_LIMIT_PX = 1024
GATE_YAW_LIMIT_PX = 1224
RANGE_LIMIT_M = 3000

PROTOCOL_IMAGE_WIDTH = 2448
PROTOCOL_IMAGE_HEIGHT = 2048

_CONTROL_PAYLOAD_FMT = "<BHhhhhhBBBHHHH"
_TELEMETRY_PAYLOAD_FMT = "<BhhhhhhBBBHHHH"
assert struct.calcsize(_CONTROL_PAYLOAD_FMT) == 24
assert struct.calcsize(_TELEMETRY_PAYLOAD_FMT) == 24


def load_mechanical_limits(model_dir: Path) -> tuple[tuple[float, float], tuple[float, float], float]:
    """从组件 parameters.json 读取机械限位与最大转速。"""
    p = model_dir / "parameters.json"
    if not p.is_file():
        return DEFAULT_YAW_LIMITS_DEG, DEFAULT_PITCH_LIMITS_DEG, DEFAULT_MAX_RATE_DPS
    data = json.loads(p.read_text(encoding="utf-8"))
    yaw = tuple(float(v) for v in data.get("yaw_limits_deg", DEFAULT_YAW_LIMITS_DEG))
    pitch = tuple(float(v) for v in data.get("pitch_limits_deg", DEFAULT_PITCH_LIMITS_DEG))
    rate = float(data.get("max_rate_dps", DEFAULT_MAX_RATE_DPS))
    return (yaw[0], yaw[1]), (pitch[0], pitch[1]), rate


def checksum(frame_without_cs: bytes) -> int:
    """计算字节 4..31（0-indexed 3..30）的累加和低 8 位。"""
    if len(frame_without_cs) < 31:
        raise ValueError("校验输入长度不足 31 字节")
    return sum(frame_without_cs[3:31]) & 0xFF


def _require_int(value: int, name: str, lo: int, hi: int) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"{name} 必须为整数：{value!r}")
    if not lo <= value <= hi:
        raise ValueError(f"{name} 超出范围 [{lo}, {hi}]：{value}")
    return value


def _require_finite(value: float, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} 必须为数值：{value!r}")
    val = float(value)
    if not math.isfinite(val):
        raise ValueError(f"{name} 必须为有限数值：{value!r}")
    return val


def _clamp_scale_s16(value: float, name: str, limit: float, scale: float) -> int:
    val = _require_finite(value, name)
    clamped = max(-limit, min(limit, val))
    return int(round(clamped * scale))


@dataclass(frozen=True)
class ControlFrame:
    command: int = CMD_NOOP
    target_range_m: int = 0
    gate_pitch_cmd: int = 0
    gate_yaw_cmd: int = 0
    frame_pitch_cmd_deg: float = 0.0
    frame_yaw_cmd_deg: float = 0.0
    frame_count: int = 0


@dataclass(frozen=True)
class TelemetryFrame:
    status: int = STATUS_BIT_RECOG_ON
    pitch_deg: float = 0.0
    yaw_deg: float = 0.0
    pitch_los_dps: float = 0.0
    yaw_los_dps: float = 0.0
    pitch_misalignment_deg: float = 0.0
    yaw_misalignment_deg: float = 0.0
    version_raw: int = 100
    product_id: int = 1
    fault_code: int = 0
    tracking_gate_w: int = 0
    tracking_gate_h: int = 0
    image_timestamp_ms: int = 0
    send_timestamp_ms: int = 0
    frame_count: int = 0

    @property
    def tracking_state(self) -> bool:
        return bool(self.status & STATUS_BIT_TRACKING)

    @property
    def tracking_valid(self) -> bool:
        return bool(self.status & STATUS_BIT_TRACK_VALID)

    @property
    def recognition_enabled(self) -> bool:
        return bool(self.status & STATUS_BIT_RECOG_ON)

    @property
    def fired(self) -> bool:
        return bool(self.status & STATUS_BIT_FIRED)

    @property
    def version(self) -> float:
        return round(self.version_raw / 100.0, 2)


def encode_control(frame: ControlFrame) -> bytes:
    """将 ControlFrame 编码为 32 字节二进制帧（信息标识 0x80）。"""
    cmd = _require_int(frame.command, "command", 0, 0xFF)
    rng = _require_int(frame.target_range_m, "target_range_m", 0, RANGE_LIMIT_M)
    gp = _require_int(frame.gate_pitch_cmd, "gate_pitch_cmd", -GATE_PITCH_LIMIT_PX, GATE_PITCH_LIMIT_PX)
    gy = _require_int(frame.gate_yaw_cmd, "gate_yaw_cmd", -GATE_YAW_LIMIT_PX, GATE_YAW_LIMIT_PX)
    fp_deg = _require_finite(frame.frame_pitch_cmd_deg, "frame_pitch_cmd_deg")
    fy_deg = _require_finite(frame.frame_yaw_cmd_deg, "frame_yaw_cmd_deg")
    if not -ANGLE_LIMIT_DEG <= fp_deg <= ANGLE_LIMIT_DEG:
        raise ValueError(f"frame_pitch_cmd_deg 超出 ±{ANGLE_LIMIT_DEG}°：{fp_deg}")
    if not -ANGLE_LIMIT_DEG <= fy_deg <= ANGLE_LIMIT_DEG:
        raise ValueError(f"frame_yaw_cmd_deg 超出 ±{ANGLE_LIMIT_DEG}°：{fy_deg}")
    fp = int(round(fp_deg * 100.0))
    fy = int(round(fy_deg * 100.0))
    cnt = _require_int(frame.frame_count, "frame_count", 0, 0xFFFF)

    payload = struct.pack(
        _CONTROL_PAYLOAD_FMT,
        cmd, rng, gp, gy, fp, fy,
        0, 0, 0, 0, 0, 0, 0, 0,
    )
    body = FRAME_HEADER + bytes([FRAME_LENGTH, MSG_ID_CONTROL]) + payload + struct.pack("<H", cnt)
    return body + bytes([checksum(body)])


def decode_control(data: bytes) -> ControlFrame:
    """校验并解码 32 字节控制帧（信息标识 0x80）。"""
    if not isinstance(data, (bytes, bytearray, memoryview)):
        raise ValueError("控制帧必须为字节串")
    raw = bytes(data)
    if len(raw) != FRAME_LENGTH:
        raise ValueError(f"控制帧长度错误：期望 {FRAME_LENGTH}，实际 {len(raw)}")
    if raw[:3] != FRAME_HEADER:
        raise ValueError(f"控制帧头错误：{raw[:3].hex(' ')}")
    if raw[3] != FRAME_LENGTH:
        raise ValueError(f"控制帧长字段错误：0x{raw[3]:02X}")
    if raw[4] != MSG_ID_CONTROL:
        raise ValueError(f"控制帧信息标识错误：0x{raw[4]:02X}")
    expected_cs = checksum(raw)
    if raw[31] != expected_cs:
        raise ValueError(f"控制帧校验和错误：实际 0x{raw[31]:02X}，期望 0x{expected_cs:02X}")
    cmd, rng, gp, gy, fp, fy, *_reserved = struct.unpack_from(_CONTROL_PAYLOAD_FMT, raw, 5)
    cnt = struct.unpack_from("<H", raw, 29)[0]
    return ControlFrame(
        command=cmd,
        target_range_m=rng,
        gate_pitch_cmd=gp,
        gate_yaw_cmd=gy,
        frame_pitch_cmd_deg=fp / 100.0,
        frame_yaw_cmd_deg=fy / 100.0,
        frame_count=cnt,
    )


def encode_telemetry(frame: TelemetryFrame) -> bytes:
    """将 TelemetryFrame 编码为 32 字节状态反馈帧（信息标识 0x90，按表 3 限幅）。"""
    status = _require_int(frame.status, "status", 0, 0xFF)
    pitch_i = _clamp_scale_s16(frame.pitch_deg, "pitch_deg", ANGLE_LIMIT_DEG, 100.0)
    yaw_i = _clamp_scale_s16(frame.yaw_deg, "yaw_deg", ANGLE_LIMIT_DEG, 100.0)
    plos_i = _clamp_scale_s16(frame.pitch_los_dps, "pitch_los_dps", LOS_RATE_LIMIT_DPS, 100.0)
    ylos_i = _clamp_scale_s16(frame.yaw_los_dps, "yaw_los_dps", LOS_RATE_LIMIT_DPS, 100.0)
    pmis_i = _clamp_scale_s16(frame.pitch_misalignment_deg, "pitch_misalignment_deg", MISALIGN_LIMIT_DEG, 100.0)
    ymis_i = _clamp_scale_s16(frame.yaw_misalignment_deg, "yaw_misalignment_deg", MISALIGN_LIMIT_DEG, 100.0)
    ver = _require_int(frame.version_raw, "version_raw", 0, 0xFF)
    pid = _require_int(frame.product_id, "product_id", 0, 0xFF)
    fault = _require_int(frame.fault_code, "fault_code", 0, 0xFF)
    gw = _require_int(frame.tracking_gate_w, "tracking_gate_w", 0, 0xFFFF)
    gh = _require_int(frame.tracking_gate_h, "tracking_gate_h", 0, 0xFFFF)
    img_ts = _require_int(frame.image_timestamp_ms, "image_timestamp_ms", 0, 0xFFFF)
    snd_ts = _require_int(frame.send_timestamp_ms, "send_timestamp_ms", 0, 0xFFFF)
    cnt = _require_int(frame.frame_count, "frame_count", 0, 0xFFFF)

    payload = struct.pack(
        _TELEMETRY_PAYLOAD_FMT,
        status, pitch_i, yaw_i, plos_i, ylos_i, pmis_i, ymis_i,
        ver, pid, fault, gw, gh, img_ts, snd_ts,
    )
    body = FRAME_HEADER + bytes([FRAME_LENGTH, MSG_ID_TELEMETRY]) + payload + struct.pack("<H", cnt)
    return body + bytes([checksum(body)])


def decode_telemetry(data: bytes) -> TelemetryFrame:
    """校验并解码 32 字节状态反馈帧（信息标识 0x90）。"""
    if not isinstance(data, (bytes, bytearray, memoryview)):
        raise ValueError("遥测帧必须为字节串")
    raw = bytes(data)
    if len(raw) != FRAME_LENGTH:
        raise ValueError(f"遥测帧长度错误：期望 {FRAME_LENGTH}，实际 {len(raw)}")
    if raw[:3] != FRAME_HEADER:
        raise ValueError(f"遥测帧头错误：{raw[:3].hex(' ')}")
    if raw[3] != FRAME_LENGTH:
        raise ValueError(f"遥测帧长字段错误：0x{raw[3]:02X}")
    if raw[4] != MSG_ID_TELEMETRY:
        raise ValueError(f"遥测帧信息标识错误：0x{raw[4]:02X}")
    expected_cs = checksum(raw)
    if raw[31] != expected_cs:
        raise ValueError(f"遥测帧校验和错误：实际 0x{raw[31]:02X}，期望 0x{expected_cs:02X}")
    (
        status, pitch_i, yaw_i, plos_i, ylos_i, pmis_i, ymis_i,
        ver, pid, fault, gw, gh, img_ts, snd_ts,
    ) = struct.unpack_from(_TELEMETRY_PAYLOAD_FMT, raw, 5)
    cnt = struct.unpack_from("<H", raw, 29)[0]
    return TelemetryFrame(
        status=status,
        pitch_deg=pitch_i / 100.0,
        yaw_deg=yaw_i / 100.0,
        pitch_los_dps=plos_i / 100.0,
        yaw_los_dps=ylos_i / 100.0,
        pitch_misalignment_deg=pmis_i / 100.0,
        yaw_misalignment_deg=ymis_i / 100.0,
        version_raw=ver,
        product_id=pid,
        fault_code=fault,
        tracking_gate_w=gw,
        tracking_gate_h=gh,
        image_timestamp_ms=img_ts,
        send_timestamp_ms=snd_ts,
        frame_count=cnt,
    )


def telemetry_to_json_dict(frame: TelemetryFrame) -> dict:
    """将 TelemetryFrame 转为 HF-2603 原生遥测 JSON 字段字典。"""
    return {
        "status": frame.status,
        "tracking_state": frame.tracking_state,
        "tracking_valid": frame.tracking_valid,
        "recognition_enabled": frame.recognition_enabled,
        "fired": frame.fired,
        "pitch_angle_deg": frame.pitch_deg,
        "yaw_angle_deg": frame.yaw_deg,
        "pitch_los_rate_dps": frame.pitch_los_dps,
        "yaw_los_rate_dps": frame.yaw_los_dps,
        "pitch_misalignment_deg": frame.pitch_misalignment_deg,
        "yaw_misalignment_deg": frame.yaw_misalignment_deg,
        "version": frame.version,
        "version_raw": frame.version_raw,
        "product_id": frame.product_id,
        "fault_code": frame.fault_code,
        "tracking_gate_w": frame.tracking_gate_w,
        "tracking_gate_h": frame.tracking_gate_h,
        "image_timestamp_ms": frame.image_timestamp_ms,
        "send_timestamp_ms": frame.send_timestamp_ms,
        "frame_count": frame.frame_count,
    }


class FrameStreamParser:
    """TCP 字节流切帧与坏字节重同步解析器（支持粘包、拆包与校验错恢复）。"""

    def __init__(self, msg_id: int, decoder):
        self._msg_id = msg_id
        self._decoder = decoder
        self._buf = bytearray()
        self.dropped_bytes = 0
        self.decode_errors = 0

    def clear(self) -> None:
        self._buf.clear()

    def feed(self, chunk: bytes) -> list[tuple[object, bytes]]:
        if chunk:
            self._buf.extend(chunk)
        frames: list[tuple[object, bytes]] = []
        while len(self._buf) >= FRAME_LENGTH:
            idx = self._buf.find(FRAME_HEADER)
            if idx < 0:
                keep = 2 if self._buf.endswith(b"\x55\xaa") else (1 if self._buf.endswith(b"\x55") else 0)
                drop = len(self._buf) - keep
                if drop > 0:
                    del self._buf[:drop]
                    self.dropped_bytes += drop
                break
            if idx > 0:
                del self._buf[:idx]
                self.dropped_bytes += idx
            if len(self._buf) < FRAME_LENGTH:
                break
            if self._buf[3] != FRAME_LENGTH or self._buf[4] != self._msg_id:
                del self._buf[0]
                self.dropped_bytes += 1
                self.decode_errors += 1
                continue
            candidate = bytes(self._buf[:FRAME_LENGTH])
            try:
                parsed = self._decoder(candidate)
            except ValueError:
                del self._buf[0]
                self.dropped_bytes += 1
                self.decode_errors += 1
                continue
            del self._buf[:FRAME_LENGTH]
            frames.append((parsed, candidate))
        return frames


def control_stream_parser() -> FrameStreamParser:
    return FrameStreamParser(MSG_ID_CONTROL, decode_control)


def telemetry_stream_parser() -> FrameStreamParser:
    return FrameStreamParser(MSG_ID_TELEMETRY, decode_telemetry)
