"""设备端 Agent 运行时：协议通道、能力注册、线程池与流。

这一层不认识 ROS。ROS 能力在 :mod:`vbotkit.device.agent` 里注册，
因此本模块可以在没有 rclpy 的电脑上被完整测试。

关键不变量
----------
* fd 1 只承载协议帧：启动时把 fd 1 复制为协议 fd，然后把 fd 1 指向 stderr。
  任何 ``print``、第三方库输出、C 层写 fd 1 都不会污染协议。
* 每个请求有界：call 由线程池执行，流由独立线程执行，二者都不读 stdin。
* 流有界：事件按需产生，主机消费不过来时由主机侧丢弃；Agent 不缓存无限数据。
* 退出清理：EOF、shutdown、异常路径都会停止所有流并释放资源。
"""

from __future__ import annotations

import base64
import json
import os
import socket
import sys
import threading
import time
import traceback
from concurrent.futures import ThreadPoolExecutor
from typing import Any, Callable, Dict, Iterable, Iterator, List, Optional

from .. import capabilities as caps
from ..errors import Code, Stage, VbotError
from ..protocol import (
    PROTOCOL_VERSION,
    decode,
    encode,
    hello_message,
    log_event,
    response_error,
    response_ok,
    stream_event,
)

CallHandler = Callable[[Dict[str, Any], "Context"], Dict[str, Any]]
StreamFactory = Callable[[Dict[str, Any], threading.Event], Iterator[Dict[str, Any]]]

MAX_STREAMS = 8
MAX_WORKERS = 8


class Context:
    """一次调用/一条流的上下文，供 handler 写日志与探测退出。"""

    def __init__(self, runtime: "Runtime", req_id: Optional[str], stop: Optional[threading.Event] = None) -> None:
        self.runtime = runtime
        self.req_id = req_id
        self.stop = stop or threading.Event()

    def log(self, level: str, message: str) -> None:
        self.runtime.log(level, message)


class ProtocolWriter:
    """串行写协议帧；独占 fd，避免与 fd 1 共享缓冲。"""

    def __init__(self, fd: int) -> None:
        self._fd = fd
        self._lock = threading.Lock()

    def send(self, message: Dict[str, Any]) -> None:
        data = encode(message)
        with self._lock:
            view = memoryview(data)
            while view:
                written = os.write(self._fd, view)
                view = view[written:]


def claim_protocol_fd() -> int:
    """把 fd 1 变成协议专用 fd，并把 fd 1 重定向到 stderr。

    必须在任何输出发生前调用（main 的第一件事）。
    """
    sys.stdout.flush()
    sys.stderr.flush()
    proto_fd = os.dup(1)
    os.dup2(2, 1)
    # Python 层的 sys.stdout 绑定到 stderr，避免 print 写协议 fd。
    sys.stdout = sys.stderr  # type: ignore[assignment]
    return proto_fd


class Runtime:
    """Agent 主循环与能力注册表。"""

    def __init__(
        self,
        agent_version: str,
        device_info: Optional[Dict[str, Any]] = None,
        limits: Optional[Dict[str, Any]] = None,
        *,
        max_workers: int = MAX_WORKERS,
    ) -> None:
        self.agent_version = agent_version
        self.device_info = device_info or {}
        self.limits = limits or {"max_call_s": 30, "max_streams": MAX_STREAMS}
        self._calls: Dict[str, CallHandler] = {}
        self._streams: Dict[str, StreamFactory] = {}
        self._active_streams: Dict[str, threading.Event] = {}
        self._stream_lock = threading.Lock()
        self._writer: Optional[ProtocolWriter] = None
        self._executor = ThreadPoolExecutor(max_workers=max_workers, thread_name_prefix="vbotkit")
        self._stop = threading.Event()
        self._started_at = time.time()

    # -- 注册 ------------------------------------------------------------
    def register_call(self, name: str, handler: CallHandler) -> None:
        spec = caps.get(name)
        if spec is None:
            raise VbotError(
                Code.CAPABILITY_UNKNOWN,
                "注册了未定义的能力 {!r}".format(name),
                stage=Stage.LOCAL,
            )
        self._calls[name] = handler

    def register_stream(self, name: str, factory: StreamFactory) -> None:
        spec = caps.get(name)
        if spec is None:
            raise VbotError(
                Code.CAPABILITY_UNKNOWN,
                "注册了未定义的流能力 {!r}".format(name),
                stage=Stage.LOCAL,
            )
        self._streams[name] = factory

    def registered(self) -> List[Dict[str, Any]]:
        names = list(self._calls) + list(self._streams)
        out = []
        for name in sorted(names):
            spec = caps.get(name)
            out.append(
                {
                    "name": name,
                    "level": spec.level if spec else "unknown",
                    "implemented": bool(spec and spec.implemented),
                    "requires_rclpy": bool(spec and spec.requires_rclpy),
                    "kind": "stream" if name in self._streams else "call",
                }
            )
        return out

    # -- 主循环 ----------------------------------------------------------
    def run(self) -> int:
        self._writer = ProtocolWriter(claim_protocol_fd())
        self._writer.send(
            hello_message(
                "vbotkit-agent/" + self.agent_version,
                self.device_info,
                self.registered(),
                self.limits,
            )
        )
        stdin = sys.stdin.buffer
        try:
            while not self._stop.is_set():
                line = stdin.readline()
                if not line:
                    break
                if not line.strip():
                    continue
                try:
                    message = decode(line)
                except VbotError as exc:
                    self.log("error", "无法解析主机帧：{}".format(exc))
                    continue
                try:
                    self._dispatch(message)
                except VbotError as exc:
                    req_id = message.get("id")
                    self._send(response_error(req_id if isinstance(req_id, str) else None, exc))
        except KeyboardInterrupt:  # pragma: no cover - 交互式调试
            pass
        finally:
            self.shutdown()
        return 0

    def _dispatch(self, message: Dict[str, Any]) -> None:
        op = message.get("op")
        req_id = message.get("id")
        if not isinstance(req_id, str):
            raise VbotError(Code.BAD_REQUEST, "帧缺少字符串 id", stage=Stage.PROTOCOL)
        if op == "ping":
            self._send(
                response_ok(
                    req_id,
                    {
                        "pong": True,
                        "ts_ms": message.get("ts_ms"),
                        "server_time_ms": int(time.time() * 1000),
                        "uptime_s": round(time.time() - self._started_at, 3),
                    },
                )
            )
            return
        if op == "call":
            self._executor.submit(self._handle_call, req_id, message)
            return
        if op == "stream.start":
            self._handle_stream_start(req_id, message)
            return
        if op == "stream.stop":
            self._handle_stream_stop(req_id, message)
            return
        if op == "cancel":
            self._send(response_ok(req_id, {"cancelled": True, "note": "取消只停止等待，不代表物理动作已停止"}))
            return
        if op == "shutdown":
            self._send(response_ok(req_id, {"bye": True}))
            self._stop.set()
            return
        raise VbotError(Code.BAD_REQUEST, "未知操作 {!r}".format(op), stage=Stage.PROTOCOL)

    def _handle_call(self, req_id: str, message: Dict[str, Any]) -> None:
        capability = message.get("cap")
        args = message.get("args") if isinstance(message.get("args"), dict) else {}
        started = time.time()
        try:
            handler = self._calls.get(capability) if isinstance(capability, str) else None
            if handler is None:
                if isinstance(capability, str) and caps.get(capability) is not None:
                    raise VbotError(
                        Code.CAPABILITY_UNAVAILABLE,
                        "能力 {!r} 在当前 Agent 未实现".format(capability),
                        stage=Stage.CAPABILITY,
                        detail={"registered": sorted(self._calls) + sorted(self._streams)},
                    )
                raise VbotError(
                    Code.CAPABILITY_UNKNOWN,
                    "未知能力 {!r}".format(capability),
                    stage=Stage.CAPABILITY,
                )
            ctx = Context(self, req_id)
            result = handler(args, ctx)
            self._send(
                response_ok(
                    req_id,
                    result,
                    {"elapsed_ms": int((time.time() - started) * 1000)},
                )
            )
        except VbotError as exc:
            self._send(response_error(req_id, exc))
        except Exception as exc:  # pragma: no cover - 兜底，绝不静默
            self.log("error", "handler 异常：{}\n{}".format(exc, traceback.format_exc(limit=3)))
            self._send(
                response_error(
                    req_id,
                    VbotError(Code.INTERNAL, "能力 {!r} 内部错误：{}".format(capability, exc), stage=Stage.SERVICE_CALL),
                )
            )

    def _handle_stream_start(self, req_id: str, message: Dict[str, Any]) -> None:
        capability = message.get("cap")
        stream_id = message.get("stream")
        if not isinstance(stream_id, str) or not stream_id:
            raise VbotError(Code.BAD_REQUEST, "stream.start 缺少 stream id", stage=Stage.PROTOCOL)
        factory = self._streams.get(capability) if isinstance(capability, str) else None
        if factory is None:
            raise VbotError(
                Code.CAPABILITY_UNAVAILABLE,
                "能力 {!r} 不是可启动的流".format(capability),
                stage=Stage.CAPABILITY,
            )
        if len(self._active_streams) >= int(self.limits.get("max_streams", MAX_STREAMS)):
            raise VbotError(Code.SERVICE_BUSY, "活动流数量已达上限", stage=Stage.SERVICE_CALL)
        stop = threading.Event()
        with self._stream_lock:
            self._active_streams[stream_id] = stop
        args = message.get("args") if isinstance(message.get("args"), dict) else {}
        threading.Thread(
            target=self._run_stream,
            args=(stream_id, capability, factory, args, stop),
            name="vbotkit-stream-" + stream_id,
            daemon=True,
        ).start()
        self._send(response_ok(req_id, {"stream": stream_id, "capability": capability}))

    def _handle_stream_stop(self, req_id: str, message: Dict[str, Any]) -> None:
        stream_id = message.get("stream")
        if not isinstance(stream_id, str):
            raise VbotError(Code.BAD_REQUEST, "stream.stop 缺少 stream id", stage=Stage.PROTOCOL)
        with self._stream_lock:
            stop = self._active_streams.pop(stream_id, None)
        if stop is None:
            raise VbotError(Code.BAD_REQUEST, "流 {!r} 不在活动列表".format(stream_id), stage=Stage.SERVICE_CALL)
        stop.set()
        self._send(response_ok(req_id, {"stream": stream_id, "stopped": True}))

    def _run_stream(
        self,
        stream_id: str,
        capability: str,
        factory: StreamFactory,
        args: Dict[str, Any],
        stop: threading.Event,
    ) -> None:
        seq = 0
        try:
            for item in factory(args, stop):
                if stop.is_set():
                    break
                seq += 1
                data = item.get("data")
                self._send(
                    stream_event(
                        stream_id,
                        seq,
                        str(item.get("kind") or "data"),
                        data_b64=base64.b64encode(data).decode("ascii") if data else None,
                        meta=item.get("meta") if isinstance(item.get("meta"), dict) else None,
                    )
                )
        except VbotError as exc:
            self.log("error", "流 {}（{}）失败：{}".format(stream_id, capability, exc))
        except Exception as exc:  # pragma: no cover - 兜底
            self.log("error", "流 {} 异常：{}".format(stream_id, exc))
        finally:
            with self._stream_lock:
                self._active_streams.pop(stream_id, None)

    # -- 输出 ------------------------------------------------------------
    def _send(self, message: Dict[str, Any]) -> None:
        if self._writer is not None:
            self._writer.send(message)

    def log(self, level: str, message: str) -> None:
        self._send(log_event(level, message))

    def shutdown(self) -> None:
        self._stop.set()
        with self._stream_lock:
            for stop in self._active_streams.values():
                stop.set()
            self._active_streams.clear()
        self._executor.shutdown(wait=False)
