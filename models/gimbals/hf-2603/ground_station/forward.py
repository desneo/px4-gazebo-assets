"""HF-2603 原生 JSON 与 32 字节原始二进制独立转发器。"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import ipaddress
import json
import socket
import threading
import time

from common import protocol as proto


@dataclass(frozen=True)
class TelemetrySample:
    sequence: int
    received_monotonic: float
    raw: bytes
    message: dict


def endpoint(ip, port):
    try:
        address = str(ipaddress.ip_address(str(ip).strip()))
        if isinstance(port, bool) or not str(port).strip().isdigit():
            raise ValueError
        number = int(port)
        if not 1 <= number <= 65535:
            raise ValueError
        return address, number
    except ValueError as exc:
        raise ValueError("接收地址须为合法 IP，端口须在 1～65535 内") from exc


class TelemetryForwarder:
    """非阻塞有界队列转发器；``binary`` 决定输出 32B 原始帧或原生 JSON。"""

    def __init__(self, *, binary=False, max_age_s=1.0, queue_size=64,
                 socket_factory=socket.socket):
        if max_age_s <= 0 or queue_size <= 0:
            raise ValueError("转发有效期和队列长度必须为正")
        self.binary = bool(binary)
        self.max_age_s = float(max_age_s)
        self.socket_factory = socket_factory
        self.queue = deque(maxlen=queue_size)
        self.lock = threading.RLock()
        self.wake = threading.Event()
        self.socket = None
        self.target = None
        self.session = 0
        self.last_sequence = 0
        self.sent = self.dropped = 0
        self.error = ""
        self.closed = False
        kind = "binary" if self.binary else "json"
        self.thread = threading.Thread(
            target=self._run, name=f"hf2603-{kind}-forward", daemon=True
        )
        self.thread.start()

    def start(self, ip, port):
        target = endpoint(ip, port)
        family = socket.AF_INET6 if ":" in target[0] else socket.AF_INET
        sock = self.socket_factory(family, socket.SOCK_DGRAM)
        sock.setblocking(False)
        with self.lock:
            if self.closed:
                sock.close()
                raise RuntimeError("遥测转发器已经关闭")
            if self.socket is not None:
                self.socket.close()
            self.socket, self.target = sock, target
            self.session += 1
            self.queue.clear()
            self.last_sequence = 0
            self.sent = self.dropped = 0
            self.error = ""

    def offer(self, sample):
        with self.lock:
            if self.socket is None or self.closed:
                return
            if not isinstance(sample, TelemetrySample):
                self.dropped += 1
                self.error = "转发来源不是有效遥测样本"
                return
            if sample.sequence <= self.last_sequence:
                return
            self.last_sequence = sample.sequence
            if len(self.queue) == self.queue.maxlen:
                self.dropped += 1
            self.queue.append((self.session, sample))
            self.wake.set()

    def stop(self):
        with self.lock:
            self.session += 1
            if self.socket is not None:
                self.socket.close()
            self.socket = None
            self.target = None
            self.queue.clear()
            self.error = ""

    def snapshot(self):
        with self.lock:
            return {
                "active": self.socket is not None,
                "target": self.target,
                "sent": self.sent,
                "dropped": self.dropped,
                "queued": len(self.queue),
                "error": self.error,
            }

    def _payload(self, sample: TelemetrySample) -> bytes:
        if self.binary:
            # 原样发送前二次校验帧头、长度、信息标识与校验和
            proto.decode_telemetry(sample.raw)
            return sample.raw
        return json.dumps(
            sample.message, separators=(",", ":"), ensure_ascii=False, allow_nan=False
        ).encode("utf-8")

    def _run(self):
        while True:
            self.wake.wait()
            with self.lock:
                if self.closed:
                    return
                if not self.queue:
                    self.wake.clear()
                    continue
                session, sample = self.queue.popleft()
                sock, target = self.socket, self.target
            if sock is None or session != self.session:
                continue
            if not 0 <= time.monotonic() - sample.received_monotonic <= self.max_age_s:
                with self.lock:
                    self.dropped += 1
                    self.error = "遥测样本已过期"
                continue
            try:
                sock.sendto(self._payload(sample), target)
                with self.lock:
                    self.sent += 1
                    self.error = ""
            except (OSError, TypeError, ValueError) as exc:
                with self.lock:
                    self.dropped += 1
                    self.error = f"{'二进制' if self.binary else 'JSON'}发送失败：{exc}"

    def close(self):
        self.stop()
        with self.lock:
            self.closed = True
            self.wake.set()
        self.thread.join(timeout=1.0)
