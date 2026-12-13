"""A2416A TCP 主动连接控制与 50 Hz 状态上报遥测客户端。"""
from __future__ import annotations

from dataclasses import dataclass
import ipaddress
import socket
import threading
import time
from typing import Callable

from common import protocol as proto


@dataclass(frozen=True)
class TelemetrySample:
    sequence: int
    received_monotonic: float
    received_monotonic_us: int
    raw: bytes
    frame: object


class TelemetryClient:
    """主动连接导引头 TCP 8001 端口，单连接收发 45B 控制帧与 104B 遥测帧。

    单条离散命令发送 1 份，并在连续两条离散命令间保留不低于
    ``discrete_interval`` 的发送间隔，匹配真实捷联导引头约 200 ms 的
    离散命令冷却窗口，避免连续指令被实机丢弃。
    """

    HEARTBEAT_PERIOD = 0.1
    REPEAT_COUNT = 1
    DISCRETE_INTERVAL = 0.25
    RECONNECT_INTERVAL = 0.5
    CONTINUOUS_COMMANDS = frozenset((0x00, 0xB1))

    def __init__(self, host: str, port: int, *, on_telemetry: Callable | None = None,
                 socket_factory=socket.socket, start: bool = True,
                 discrete_interval: float = DISCRETE_INTERVAL):
        address = ipaddress.ip_address(host)
        if isinstance(port, bool) or not 1 <= int(port) <= 65535:
            raise ValueError("导引头 TCP 端口须在 1～65535 内")
        self._family = socket.AF_INET6 if address.version == 6 else socket.AF_INET
        self.peer = (str(address), int(port))
        self.on_telemetry = on_telemetry
        self._socket_factory = socket_factory
        self.discrete_interval = max(0.0, float(discrete_interval))
        self.socket = None
        self._parser = proto.telemetry_stream_parser()
        self.latest: TelemetrySample | None = None
        self.received = 0
        self.rejected = 0
        self.sent = 0
        self.last_error = ""
        self._last_discrete_at: float | None = None
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []
        self._connect_once()
        if start:
            self.start()

    def _connect_once(self) -> bool:
        sock = self._socket_factory(self._family, socket.SOCK_STREAM)
        try:
            sock.settimeout(2.0)
            sock.connect(self.peer)
            if hasattr(sock, "setsockopt"):
                try:
                    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                except OSError:
                    pass
            sock.settimeout(0.05)
        except OSError as exc:
            try:
                sock.close()
            except OSError:
                pass
            with self._lock:
                self.last_error = f"TCP 连接失败：{exc}"
            return False
        with self._lock:
            old = self.socket
            self.socket = sock
            self._parser.reset()
            self.last_error = ""
        if old is not None:
            try:
                old.close()
            except OSError:
                pass
        return True

    def _drop_socket(self, sock) -> None:
        with self._lock:
            if self.socket is sock:
                self.socket = None
            self._parser.reset()
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass

    def start(self):
        if self._threads:
            return
        self._threads = [
            threading.Thread(target=self._receive_loop, name="a2416a-telemetry", daemon=True),
            threading.Thread(target=self._heartbeat_loop, name="a2416a-heartbeat", daemon=True),
        ]
        for thread in self._threads:
            thread.start()

    def send(self, command: int, **fields) -> int:
        raw = proto.make_control(command, **fields)
        is_discrete = command not in self.CONTINUOUS_COMMANDS
        sent = 0
        with self._lock:
            if self._stop.is_set():
                return 0
            if is_discrete and self.discrete_interval > 0 and self._last_discrete_at is not None:
                remaining = self.discrete_interval - (time.monotonic() - self._last_discrete_at)
                if remaining > 0:
                    self._stop.wait(remaining)
                    if self._stop.is_set():
                        return 0
            sock = self.socket
            if sock is None:
                self.last_error = "TCP 未连接"
                return 0
            for _ in range(self.REPEAT_COUNT):
                try:
                    if hasattr(sock, "sendall"):
                        sock.sendall(raw)
                    else:
                        sock.send(raw)
                    sent += 1
                    self.sent += 1
                except (BrokenPipeError, ConnectionResetError, ConnectionRefusedError, OSError) as exc:
                    self.last_error = f"控制发送失败：{exc}"
                    self._drop_socket(sock)
                    break
            if sent and command != 0x00:
                self._last_discrete_at = time.monotonic()
        return sent

    def _heartbeat_loop(self):
        deadline = time.monotonic()
        while not self._stop.is_set():
            now = time.monotonic()
            if now >= deadline:
                if self.socket is not None:
                    self.send(0x00)
                deadline += self.HEARTBEAT_PERIOD
                if deadline <= now:
                    deadline = now + self.HEARTBEAT_PERIOD
            self._stop.wait(max(0.0, deadline - time.monotonic()))

    def _receive_loop(self):
        while not self._stop.is_set():
            sock = self.socket
            if sock is None:
                if not self._connect_once():
                    self._stop.wait(self.RECONNECT_INTERVAL)
                continue
            try:
                chunk = sock.recv(4096)
            except socket.timeout:
                continue
            except OSError as exc:
                if self._stop.is_set():
                    return
                with self._lock:
                    self.last_error = f"TCP 接收中断：{exc}"
                self._drop_socket(sock)
                self._stop.wait(self.RECONNECT_INTERVAL)
                continue
            if not chunk:
                if self._stop.is_set():
                    return
                with self._lock:
                    self.last_error = "导引头关闭 TCP 连接"
                self._drop_socket(sock)
                self._stop.wait(self.RECONNECT_INTERVAL)
                continue
            before_rejected = self._parser.rejected
            frames = self._parser.feed(chunk)
            dropped = self._parser.rejected - before_rejected
            if dropped:
                with self._lock:
                    self.rejected += dropped
            for raw in frames:
                try:
                    frame = proto.decode_telemetry(raw)
                except (TypeError, ValueError):
                    with self._lock:
                        self.rejected += 1
                    continue
                received_ns = time.monotonic_ns()
                with self._lock:
                    self.received += 1
                    sample = TelemetrySample(
                        sequence=self.received,
                        received_monotonic=received_ns / 1_000_000_000,
                        received_monotonic_us=received_ns // 1000,
                        raw=bytes(raw),
                        frame=frame,
                    )
                    self.latest = sample
                    self.last_error = ""
                if self.on_telemetry is not None:
                    try:
                        self.on_telemetry(sample)
                    except Exception as exc:  # noqa: BLE001 - 回调不能终止收包线程
                        self.last_error = f"遥测回调失败：{exc}"

    def close(self):
        self._stop.set()
        with self._lock:
            sock = self.socket
            self.socket = None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass
        for thread in self._threads:
            if thread is not threading.current_thread():
                thread.join(timeout=0.5)
