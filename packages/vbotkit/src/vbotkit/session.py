"""会话层：握手、请求关联、流分发、授权与超时。

一条 :class:`Session` 对应一次 SSH 连接上的一个常驻 Agent 进程。上层
(SDK/CLI) 只和 Session 打交道，不直接读写管道。

安全约定（工作区 AGENTS.md 第 2、8 节）：

* L2 能力必须显式 ``allow_write``；L3 还必须 ``confirm_motion``。
  授权是"本次任务"的，不是"这台设备"的，因此不做持久化。
* 写操作不自动重试。超时表示**结果未知**，抛出的错误会明确标注。
* 会话关闭只代表本机不再发指令；设备端动作可能仍在进行。
"""

from __future__ import annotations

import itertools
import threading
import time
from concurrent.futures import Future, TimeoutError as FutureTimeout
from typing import Any, Callable, Deque, Dict, List, Optional

from collections import deque

from . import capabilities as caps
from .errors import Code, Stage, VbotError
from .protocol import (
    DEFAULT_CALL_TIMEOUT,
    DEFAULT_HANDSHAKE_TIMEOUT,
    Hello,
    call_request,
    decode,
    encode,
    ping_request,
    shutdown_request,
    stream_start_request,
    stream_stop_request,
)
from .transport import Transport

Logger = Callable[[str], None]


class StreamEvent:
    """一条流事件。二进制内容以 base64 保存，由上层按需解码。"""

    __slots__ = ("stream_id", "seq", "kind", "data_b64", "meta")

    def __init__(self, stream_id: str, seq: int, kind: str, data_b64: Optional[str], meta: Dict[str, Any]) -> None:
        self.stream_id = stream_id
        self.seq = seq
        self.kind = kind
        self.data_b64 = data_b64
        self.meta = meta

    def data(self) -> bytes:
        import base64

        if not self.data_b64:
            return b""
        return base64.b64decode(self.data_b64)

    def __repr__(self) -> str:  # pragma: no cover - 调试用
        return "<StreamEvent {} seq={} kind={} bytes={}>".format(
            self.stream_id, self.seq, self.kind, len(self.data_b64 or "")
        )


class Stream:
    """有界事件流：满了丢最旧，并累计缺口，绝不阻塞读线程。"""

    def __init__(self, session: "Session", stream_id: str, capability: str, maxlen: int = 64) -> None:
        self._session = session
        self.stream_id = stream_id
        self.capability = capability
        self._events: Deque[StreamEvent] = deque(maxlen=maxlen)
        self._cond = threading.Condition()
        self._closed = False
        self._dropped = 0
        self._gaps = 0
        self._expected_seq: Optional[int] = None
        self.last_error: Optional[VbotError] = None

    # -- 生产者（读线程调用） -------------------------------------------
    def _push(self, event: StreamEvent) -> None:
        with self._cond:
            if self._expected_seq is not None and event.seq != self._expected_seq:
                if event.seq > self._expected_seq:
                    self._gaps += event.seq - self._expected_seq
            self._expected_seq = event.seq + 1
            if len(self._events) == self._events.maxlen:
                self._dropped += 1
            self._events.append(event)
            self._cond.notify_all()

    def _fail(self, error: VbotError) -> None:
        with self._cond:
            self.last_error = error
            self._closed = True
            self._cond.notify_all()

    # -- 消费者 ----------------------------------------------------------
    def next_event(self, timeout: float = 5.0) -> StreamEvent:
        deadline = time.time() + timeout
        with self._cond:
            while not self._events:
                if self._closed:
                    if self.last_error is not None:
                        raise self.last_error
                    raise VbotError(
                        Code.AGENT_DISCONNECTED,
                        "流已关闭且没有新事件",
                        stage=Stage.TRANSPORT,
                    )
                remaining = deadline - time.time()
                if remaining <= 0:
                    raise VbotError(
                        Code.AGENT_TIMEOUT,
                        "{} 秒内没有收到流事件（cap={}）".format(timeout, self.capability),
                        stage=Stage.TRANSPORT,
                    )
                self._cond.wait(remaining)
            return self._events.popleft()

    def latest(self) -> Optional[StreamEvent]:
        with self._cond:
            return self._events[-1] if self._events else None

    @property
    def stats(self) -> Dict[str, int]:
        with self._cond:
            return {
                "buffered": len(self._events),
                "dropped": self._dropped,
                "gaps": self._gaps,
            }

    def close(self, timeout: float = 3.0) -> None:
        if self._closed:
            return
        self._session._stop_stream(self, timeout=timeout)

    def __enter__(self) -> "Stream":
        return self

    def __exit__(self, *exc: Any) -> None:
        self.close()


class Session:
    """一次 SSH 会话上的 Agent 客户端。"""

    def __init__(
        self,
        transport: Transport,
        *,
        call_timeout: float = DEFAULT_CALL_TIMEOUT,
        handshake_timeout: float = DEFAULT_HANDSHAKE_TIMEOUT,
        allow_write: bool = False,
        confirm_motion: bool = False,
        keepalive_s: float = 0.0,
        log: Optional[Logger] = None,
    ) -> None:
        self.transport = transport
        self.call_timeout = call_timeout
        self.handshake_timeout = handshake_timeout
        self.allow_write = allow_write
        self.confirm_motion = confirm_motion
        self.keepalive_s = keepalive_s
        self._log = log or (lambda _msg: None)
        self._seq = itertools.count(1)
        self._pending: Dict[str, "Future[Dict[str, Any]]"] = {}
        self._streams: Dict[str, Stream] = {}
        self._lock = threading.Lock()
        self._hello: Optional[Hello] = None
        self._hello_event = threading.Event()
        self._reader: Optional[threading.Thread] = None
        self._closing = False
        self._dead: Optional[VbotError] = None
        self._keepalive_stop = threading.Event()

    # -- 生命周期 --------------------------------------------------------
    def start(self) -> Hello:
        self.transport.start()
        self._reader = threading.Thread(target=self._read_loop, name="vbotkit-reader", daemon=True)
        self._reader.start()
        if not self._hello_event.wait(self.handshake_timeout):
            self.close()
            raise VbotError(
                Code.HANDSHAKE_TIMEOUT,
                "{} 秒内没有收到 Agent hello".format(self.handshake_timeout),
                stage=Stage.HANDSHAKE,
                detail={"stderr": self.transport.stderr_tail()},
            )
        if self._dead is not None:
            err = self._dead
            self.close()
            raise err
        assert self._hello is not None
        if self.keepalive_s > 0:
            threading.Thread(target=self._keepalive_loop, name="vbotkit-keepalive", daemon=True).start()
        return self._hello

    @property
    def hello(self) -> Optional[Hello]:
        return self._hello

    def close(self) -> None:
        if self._closing:
            return
        self._keepalive_stop.set()
        if self._hello is not None:
            try:
                self._send(shutdown_request(self._next_id()))
                # 不等待 shutdown 响应；Agent 收到后会自行退出。
            except VbotError:
                pass
        self._closing = True
        for stream in list(self._streams.values()):
            stream._fail(
                VbotError(Code.AGENT_DISCONNECTED, "会话已关闭", stage=Stage.TRANSPORT)
            )
        self._streams.clear()
        self.transport.close()
        self._fail_pending(
            VbotError(Code.AGENT_DISCONNECTED, "会话已关闭", stage=Stage.TRANSPORT)
        )

    # -- 能力 ------------------------------------------------------------
    def ensure_capability(self, capability: str) -> caps.Capability:
        spec = caps.get(capability)
        if spec is None:
            raise VbotError(
                Code.CAPABILITY_UNKNOWN,
                "未定义的能力 {!r}".format(capability),
                stage=Stage.CAPABILITY,
                hint="能力名必须来自 vbotkit.capabilities.CAPABILITIES",
            )
        if self._hello is not None and not self._hello.has(capability):
            raise VbotError(
                Code.CAPABILITY_UNAVAILABLE,
                "Agent 未提供能力 {!r}（可能版本不匹配或 rclpy 不可用）".format(capability),
                stage=Stage.CAPABILITY,
                detail={"agent": self._hello.agent, "caps": sorted(self._hello.caps)},
            )
        self.authorize(spec)
        return spec

    def authorize(self, spec: caps.Capability) -> None:
        if spec.level == caps.L1:
            return
        if spec.level == caps.L2 and not self.allow_write:
            raise VbotError(
                Code.AUTHORIZATION_REQUIRED,
                "能力 {!r} 属于 L2（设备写入/交互），本次会话未授权".format(spec.name),
                stage=Stage.AUTHORIZATION,
                hint="确认目标设备与操作范围后，显式加 --allow-write",
            )
        if spec.level == caps.L3:
            if not self.allow_write or not self.confirm_motion:
                raise VbotError(
                    Code.AUTHORIZATION_REQUIRED,
                    "能力 {!r} 属于 L3（运动），本次会话未同时具备 --allow-write 与 --confirm-motion".format(spec.name),
                    stage=Stage.AUTHORIZATION,
                    hint="L3 还要求现场监护、平整场地、明确停止方式；程序参数不能替代人的授权",
                )

    # -- 请求 ------------------------------------------------------------
    def call(
        self,
        capability: str,
        args: Optional[Dict[str, Any]] = None,
        *,
        timeout: Optional[float] = None,
    ) -> Dict[str, Any]:
        spec = self.ensure_capability(capability)
        timeout = self.call_timeout if timeout is None else timeout
        req_id = self._next_id()
        future: "Future[Dict[str, Any]]" = Future()
        with self._lock:
            self._pending[req_id] = future
        started = time.time()
        try:
            self._send(call_request(req_id, capability, args, timeout_ms=int(timeout * 1000)))
            response = self._wait(future, timeout, capability)
        finally:
            with self._lock:
                self._pending.pop(req_id, None)
        if not response.get("ok"):
            raise VbotError.from_message(response.get("error") or {})
        result = response.get("result")
        result = result if isinstance(result, dict) else {}
        result.setdefault("_meta", {})
        result["_meta"].setdefault("elapsed_ms", int((time.time() - started) * 1000))
        result["_meta"].setdefault("capability", capability)
        result["_meta"].setdefault("access_level", spec.level)
        return result

    def stream(
        self,
        capability: str,
        args: Optional[Dict[str, Any]] = None,
        *,
        timeout: Optional[float] = None,
        maxlen: int = 64,
    ) -> Stream:
        self.ensure_capability(capability)
        timeout = self.call_timeout if timeout is None else timeout
        stream_id = "s-{}".format(next(self._seq))
        stream = Stream(self, stream_id, capability, maxlen=maxlen)
        with self._lock:
            self._streams[stream_id] = stream
        req_id = self._next_id()
        future: "Future[Dict[str, Any]]" = Future()
        with self._lock:
            self._pending[req_id] = future
        try:
            self._send(
                stream_start_request(req_id, stream_id, capability, args, timeout_ms=int(timeout * 1000))
            )
            response = self._wait(future, timeout, capability)
        except Exception:
            with self._lock:
                self._streams.pop(stream_id, None)
            raise
        finally:
            with self._lock:
                self._pending.pop(req_id, None)
        if not response.get("ok"):
            with self._lock:
                self._streams.pop(stream_id, None)
            raise VbotError.from_message(response.get("error") or {})
        return stream

    def _stop_stream(self, stream: Stream, timeout: float = 3.0) -> None:
        with self._lock:
            self._streams.pop(stream.stream_id, None)
        if self._dead is None:
            req_id = self._next_id()
            future: "Future[Dict[str, Any]]" = Future()
            with self._lock:
                self._pending[req_id] = future
            try:
                self._send(stream_stop_request(req_id, stream.stream_id))
                self._wait(future, timeout, stream.capability)
            except VbotError:
                pass
            finally:
                with self._lock:
                    self._pending.pop(req_id, None)
        stream._fail(VbotError(Code.AGENT_DISCONNECTED, "流已关闭", stage=Stage.TRANSPORT))

    # -- 内部 ------------------------------------------------------------
    def _next_id(self) -> str:
        return "r-{}".format(next(self._seq))

    def _send(self, message: Dict[str, Any]) -> None:
        if self._dead is not None:
            raise self._dead
        if self._closing:
            raise VbotError(Code.AGENT_DISCONNECTED, "会话已关闭", stage=Stage.TRANSPORT)
        self.transport.write_line(encode(message))

    def _wait(self, future: "Future[Dict[str, Any]]", timeout: float, capability: str) -> Dict[str, Any]:
        try:
            return future.result(timeout=timeout)
        except FutureTimeout:
            raise VbotError(
                Code.AGENT_TIMEOUT,
                "能力 {!r} 在 {:.1f}s 内没有响应；结果未知，不要假定动作未执行".format(capability, timeout),
                stage=Stage.SERVICE_CALL,
                detail={"stderr": self.transport.stderr_tail()},
            )

    def _read_loop(self) -> None:
        while True:
            try:
                line = self.transport.read_line(timeout=3600.0)
            except VbotError as exc:
                if exc.code is Code.AGENT_TIMEOUT:
                    continue
                self._die(exc)
                return
            if line is None:
                code = self.transport.returncode
                self._die(
                    VbotError(
                        Code.AGENT_DISCONNECTED,
                        "设备端 Agent 已退出（返回码 {}）".format(code),
                        stage=Stage.TRANSPORT,
                        detail={"returncode": code, "stderr": self.transport.stderr_tail()},
                    )
                )
                return
            try:
                message = decode(line)
            except VbotError as exc:
                self._die(exc)
                return
            try:
                self._route(message)
            except VbotError as exc:
                self._log("路由帧失败：{}".format(exc))

    def _route(self, message: Dict[str, Any]) -> None:
        if message.get("hello"):
            try:
                self._hello = Hello.from_message(message)
            except VbotError as exc:
                self._dead = exc
                self._hello_event.set()
                return
            self._hello_event.set()
            return
        event = message.get("event")
        if event == "stream":
            stream_id = message.get("stream")
            stream = self._streams.get(stream_id) if isinstance(stream_id, str) else None
            if stream is None:
                self._log("收到未知流的帧：{!r}".format(stream_id))
                return
            seq = message.get("seq")
            stream._push(
                StreamEvent(
                    stream.stream_id,
                    int(seq) if isinstance(seq, int) else 0,
                    str(message.get("kind") or "unknown"),
                    message.get("data_b64") if isinstance(message.get("data_b64"), str) else None,
                    message.get("meta") if isinstance(message.get("meta"), dict) else {},
                )
            )
            return
        if event == "log":
            level = message.get("level") or "info"
            self._log("[agent:{}] {}".format(level, message.get("message")))
            return
        req_id = message.get("id")
        if isinstance(req_id, str):
            with self._lock:
                future = self._pending.pop(req_id, None)
            if future is not None and not future.done():
                future.set_result(message)
            return
        self._log("收到无法路由的帧：{}".format(sorted(message)))

    def _die(self, error: VbotError) -> None:
        if self._dead is None:
            self._dead = error
        for stream in list(self._streams.values()):
            stream._fail(error)
        self._streams.clear()
        self._hello_event.set()
        self._fail_pending(error)

    def _fail_pending(self, error: VbotError) -> None:
        with self._lock:
            pending = list(self._pending.items())
            self._pending.clear()
        for _req_id, future in pending:
            if not future.done():
                future.set_exception(error)

    def _keepalive_loop(self) -> None:
        while not self._keepalive_stop.wait(self.keepalive_s):
            if self._dead is not None or self._closing:
                return
            try:
                self.call("ping", {"ts_ms": int(time.time() * 1000)}, timeout=min(3.0, self.keepalive_s))
            except VbotError as exc:
                if exc.code in (Code.AGENT_TIMEOUT, Code.AGENT_DISCONNECTED):
                    self._die(exc)
                    return

    def agent_caps(self) -> List[Dict[str, Any]]:
        return list((self._hello.caps if self._hello else {}).values())
