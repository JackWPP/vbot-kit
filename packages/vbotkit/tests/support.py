"""离线测试辅助：内进程假 Agent（FakeTransport）与 CLI 运行器。

所有测试默认不连接任何设备；FakeTransport 只模拟协议行为。
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path
from queue import Empty, Queue
from typing import Any, Callable, Dict, List, Optional

PKG_ROOT = Path(__file__).resolve().parents[1]
SRC = PKG_ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from vbotkit.errors import Code, Stage, VbotError  # noqa: E402
from vbotkit.protocol import (  # noqa: E402
    decode,
    encode,
    hello_message,
    response_error,
    response_ok,
    stream_event,
)
from vbotkit.transport import Transport  # noqa: E402

FAKE_CAPS = [
    ("ping", "L0", "call", False),
    ("agent.info", "L0", "call", False),
    ("caps.list", "L0", "call", False),
    ("stream.echo", "L0", "stream", False),
    ("device.info", "L1", "call", True),
    ("battery.read", "L1", "call", True),
    ("status.subscribe", "L1", "call", True),
    ("camera.photo", "L2", "call", True),
    ("motion.stand", "L3", "call", True),
]


def fake_hello(caps=None) -> Dict[str, Any]:
    items = caps if caps is not None else FAKE_CAPS
    return hello_message(
        "vbotkit-agent/test",
        {"hostname": "fake", "python": "3.9.6", "rclpy": False},
        [
            {
                "name": name,
                "level": level,
                "implemented": True,
                "requires_rclpy": rcl,
                "kind": kind,
            }
            for name, level, kind, rcl in items
        ],
    )


def default_respond(message: Dict[str, Any]) -> List[Dict[str, Any]]:
    """模拟设备端：覆盖握手后的常见请求。"""
    op = message.get("op")
    req_id = message.get("id")
    cap = message.get("cap")
    if op == "call":
        if cap == "ping":
            return [response_ok(req_id, {"pong": True, "ts_ms": message.get("args", {}).get("ts_ms")})]
        if cap == "agent.info":
            return [response_ok(req_id, {"agent": "vbotkit-agent/test", "rclpy": False})]
        if cap == "caps.list":
            return [response_ok(req_id, {"caps": [{"name": n} for n, _lv, _k, _r in FAKE_CAPS]})]
        if cap == "battery.read":
            return [response_ok(req_id, {"soc_percent": 87})]
        if cap == "status.subscribe":
            return [
                response_ok(
                    req_id,
                    {
                        "status": {
                            "posture": 1,
                            "posture_name": "STANDING",
                            "motion": 0,
                            "motion_name": "IDLE",
                        },
                        "age_ms": 12,
                    },
                )
            ]
        if cap == "camera.photo":
            return [response_ok(req_id, {"encoding": "jpeg", "data_b64": "AAECAw=="})]
        if cap == "device.info":
            return [
                response_error(
                    req_id,
                    VbotError(
                        Code.RCLPY_UNAVAILABLE,
                        "设备端 rclpy 不可用",
                        stage=Stage.DEVICE_ENV,
                    ),
                )
            ]
        return [
            response_error(
                req_id,
                VbotError(Code.CAPABILITY_UNKNOWN, "未实现的能力 {}".format(cap), stage=Stage.CAPABILITY),
            )
        ]
    if op == "stream.start":
        stream = message.get("stream")
        events = [
            stream_event(stream, 1, "text", data_b64="YQ==", meta={"index": 1}),
            stream_event(stream, 3, "text", data_b64="Yg==", meta={"index": 2}),
        ]
        return [response_ok(req_id, {"accepted": True})] + events
    if op in ("stream.stop", "cancel", "ping", "shutdown"):
        return [response_ok(req_id, {})]
    return [response_error(req_id, VbotError(Code.BAD_REQUEST, "未知 op {!r}".format(op)))]


class FakeTransport(Transport):
    """把会话与假 Agent 接在内存里。"""

    name = "fake"

    def __init__(
        self,
        respond: Optional[Callable[[Dict[str, Any]], List[Dict[str, Any]]]] = None,
        *,
        send_hello: bool = True,
        hello: Optional[Dict[str, Any]] = None,
        eof_immediately: bool = False,
    ) -> None:
        self._queue: "Queue[Optional[bytes]]" = Queue()
        self._respond = respond or default_respond
        self._send_hello = send_hello
        self._hello = hello if hello is not None else fake_hello()
        self._eof_immediately = eof_immediately
        self.written: List[Dict[str, Any]] = []
        self.closed = False
        self.started = False
        self._rc: Optional[int] = None

    # -- Transport 接口 --------------------------------------------------
    def start(self) -> None:
        if self.started:
            return
        self.started = True
        if self._eof_immediately:
            self._queue.put(None)
            return
        if self._send_hello:
            self._queue.put(encode(self._hello))

    def write_line(self, data: bytes) -> None:
        message = decode(data)
        self.written.append(message)
        for out in self._respond(message):
            self._queue.put(encode(out))

    def read_line(self, timeout: float) -> Optional[bytes]:
        try:
            return self._queue.get(timeout=timeout)
        except Empty:
            raise VbotError(Code.AGENT_TIMEOUT, "读超时", stage=Stage.TRANSPORT)

    def stderr_tail(self, limit: int = 20) -> List[str]:
        return []

    def close(self, grace: float = 2.0) -> None:
        self.closed = True
        self._queue.put(None)

    @property
    def returncode(self) -> Optional[int]:
        return self._rc


def make_session(**kwargs: Any):
    """返回 (session, transport)。调用方负责 close。"""
    from vbotkit.session import Session

    respond = kwargs.pop("respond", None)
    transport = FakeTransport(respond, **{k: v for k, v in list(kwargs.items()) if k in ("send_hello", "hello", "eof_immediately")})
    for key in ("send_hello", "hello", "eof_immediately"):
        kwargs.pop(key, None)
    session = Session(transport, **kwargs)
    session.start()
    return session, transport


def run_cli(*args: str, timeout: float = 60.0) -> subprocess.CompletedProcess:
    env = dict(os.environ)
    env["PYTHONPATH"] = str(SRC) + (os.pathsep + env["PYTHONPATH"] if env.get("PYTHONPATH") else "")
    env.setdefault("PYTHONUNBUFFERED", "1")
    return subprocess.run(
        [sys.executable, "-m", "vbotkit.cli"] + list(args),
        capture_output=True,
        text=True,
        timeout=timeout,
        env=env,
    )


def parse_json_stdout(completed: subprocess.CompletedProcess) -> Dict[str, Any]:
    return json.loads(completed.stdout.strip().splitlines()[-1])
