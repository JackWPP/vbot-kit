"""vbotkit 线路协议 v1：JSON Lines over SSH stdin/stdout。

设计目标
--------
1. **一条连接承载多能力**：请求/响应、流事件、日志共用一个 JSONL 通道，
   避免为每个功能重开 SSH。
2. **每帧自描述**：``v`` 协议版本、``id`` 请求关联、``ok``/``error``、
   ``event`` 事件类型。二进制一律 base64，禁止裸字节混入。
3. **失败可分层**：错误对象必须带 ``code`` + ``stage``，与 errors.py 对应。
4. **有界**：单帧上限 ``MAX_FRAME_BYTES``；请求必须有超时；流必须可丢帧并
   显式计数，不允许无声阻塞。

帧类型（全部是单行 UTF-8 JSON）
------------------------------
hello（Agent → 主机，连接建立后第一帧）::

    {"v":1,"hello":true,"agent":"vbotkit-agent/0.1.0","proto":1,
     "device":{"hostname":"...","python":"3.10","rclpy":true},
     "caps":[{"name":"ping","level":"L0","implemented":true}],
     "limits":{"max_call_s":30,"max_stream_fps":30}}

call（主机 → Agent）::

    {"v":1,"id":"r-3","op":"call","cap":"battery.read","args":{},"timeout_ms":5000}

response（Agent → 主机）::

    {"v":1,"id":"r-3","ok":true,"result":{"soc_percent":87},"meta":{"stage":"sample","elapsed_ms":42}}
    {"v":1,"id":"r-3","ok":false,"error":{"code":"SERVICE_TIMEOUT","stage":"service_call","message":"..."}}

stream.start / stream.stop（主机 → Agent）::

    {"v":1,"id":"r-4","op":"stream.start","cap":"camera.stream","args":{...},"stream":"s-1"}
    {"v":1,"id":"r-5","op":"stream.stop","stream":"s-1"}

stream 事件（Agent → 主机）::

    {"v":1,"event":"stream","stream":"s-1","seq":7,"kind":"jpeg",
     "meta":{"width":1280,"height":720},"data_b64":"..."}

log 事件（Agent → 主机）::

    {"v":1,"event":"log","level":"warn","message":"..."}

约定
----
* ``seq`` 从 1 单调递增；允许丢帧，主机以缺口数判断链路质量。
* 一次请求的 ``id`` 由主机分配且唯一；Agent 不主动发 ``id`` 帧（除响应）。
* 主机超时后发 ``{"op":"cancel","id":...}``；Agent 尽力取消，但取消不等于
  物理动作已停止（见 AGENTS.md 第 8 节）。
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional

from .errors import Code, Stage, VbotError
from .version import PROTOCOL_VERSION

#: 单帧上限。JPEG/音频帧经 base64 会膨胀约 33%，8 MiB 足够单帧 6 MiB 载荷。
MAX_FRAME_BYTES = 8 * 1024 * 1024

#: 默认请求超时（秒）。服务调用普遍 5s 级；流启动允许更短。
DEFAULT_CALL_TIMEOUT = 5.0
DEFAULT_HANDSHAKE_TIMEOUT = 25.0

OP_CALL = "call"
OP_STREAM_START = "stream.start"
OP_STREAM_STOP = "stream.stop"
OP_CANCEL = "cancel"
OP_PING = "ping"
OP_SHUTDOWN = "shutdown"


def encode(message: Dict[str, Any]) -> bytes:
    """把消息编码为单行 bytes（含换行）。"""
    data = json.dumps(message, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
    if len(data) > MAX_FRAME_BYTES:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "单帧 {} 字节超过上限 {} 字节".format(len(data), MAX_FRAME_BYTES),
            stage=Stage.PROTOCOL,
        )
    return data + b"\n"


def decode(line: bytes) -> Dict[str, Any]:
    """解析单行 JSON。任何结构问题都抛 PROTOCOL_ERROR，不静默跳过。"""
    if len(line) > MAX_FRAME_BYTES:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "收到超长帧（{} 字节）".format(len(line)),
            stage=Stage.PROTOCOL,
        )
    if not line.strip():
        raise VbotError(Code.PROTOCOL_ERROR, "收到空帧", stage=Stage.PROTOCOL)
    try:
        obj = json.loads(line.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "帧不是合法 UTF-8 JSON：{}".format(exc),
            stage=Stage.PROTOCOL,
            hint="协议通道被其他程序的输出污染；检查设备端是否绕过了 stdout 重定向",
        ) from exc
    if not isinstance(obj, dict):
        raise VbotError(Code.PROTOCOL_ERROR, "帧必须是 JSON 对象", stage=Stage.PROTOCOL)
    version = obj.get("v")
    if version != PROTOCOL_VERSION:
        raise VbotError(
            Code.UNSUPPORTED_PROTOCOL_VERSION,
            "协议版本不匹配：期望 {}，收到 {!r}".format(PROTOCOL_VERSION, version),
            stage=Stage.PROTOCOL,
            hint="电脑端与设备端 Agent 版本不一致，重建并重新下发 Agent",
        )
    return obj


# ---------------------------------------------------------------------------
# 帧构造
# ---------------------------------------------------------------------------


def call_request(
    req_id: str,
    capability: str,
    args: Optional[Dict[str, Any]] = None,
    timeout_ms: Optional[int] = None,
) -> Dict[str, Any]:
    msg: Dict[str, Any] = {
        "v": PROTOCOL_VERSION,
        "id": req_id,
        "op": OP_CALL,
        "cap": capability,
        "args": args or {},
    }
    if timeout_ms is not None:
        msg["timeout_ms"] = int(timeout_ms)
    return msg


def stream_start_request(
    req_id: str,
    stream_id: str,
    capability: str,
    args: Optional[Dict[str, Any]] = None,
    timeout_ms: Optional[int] = None,
) -> Dict[str, Any]:
    msg: Dict[str, Any] = {
        "v": PROTOCOL_VERSION,
        "id": req_id,
        "op": OP_STREAM_START,
        "cap": capability,
        "args": args or {},
        "stream": stream_id,
    }
    if timeout_ms is not None:
        msg["timeout_ms"] = int(timeout_ms)
    return msg


def stream_stop_request(req_id: str, stream_id: str) -> Dict[str, Any]:
    return {
        "v": PROTOCOL_VERSION,
        "id": req_id,
        "op": OP_STREAM_STOP,
        "stream": stream_id,
    }


def cancel_request(req_id: str) -> Dict[str, Any]:
    return {"v": PROTOCOL_VERSION, "id": req_id, "op": OP_CANCEL}


def ping_request(req_id: str, ts_ms: Optional[int] = None) -> Dict[str, Any]:
    msg: Dict[str, Any] = {"v": PROTOCOL_VERSION, "id": req_id, "op": OP_PING}
    if ts_ms is not None:
        msg["ts_ms"] = int(ts_ms)
    return msg


def shutdown_request(req_id: str) -> Dict[str, Any]:
    return {"v": PROTOCOL_VERSION, "id": req_id, "op": OP_SHUTDOWN}


def response_ok(
    req_id: str,
    result: Optional[Dict[str, Any]] = None,
    meta: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    msg: Dict[str, Any] = {"v": PROTOCOL_VERSION, "id": req_id, "ok": True, "result": result or {}}
    if meta:
        msg["meta"] = meta
    return msg


def response_error(req_id: Optional[str], error: VbotError) -> Dict[str, Any]:
    msg: Dict[str, Any] = {"v": PROTOCOL_VERSION, "ok": False, "error": error.to_dict()}
    if req_id is not None:
        msg["id"] = req_id
    return msg


def stream_event(
    stream_id: str,
    seq: int,
    kind: str,
    *,
    data_b64: Optional[str] = None,
    meta: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    msg: Dict[str, Any] = {
        "v": PROTOCOL_VERSION,
        "event": "stream",
        "stream": stream_id,
        "seq": seq,
        "kind": kind,
    }
    if data_b64 is not None:
        msg["data_b64"] = data_b64
    if meta:
        msg["meta"] = meta
    return msg


def log_event(level: str, message: str, **fields: Any) -> Dict[str, Any]:
    msg: Dict[str, Any] = {
        "v": PROTOCOL_VERSION,
        "event": "log",
        "level": level,
        "message": message,
    }
    msg.update(fields)
    return msg


def hello_message(
    agent_version: str,
    device: Dict[str, Any],
    caps: List[Dict[str, Any]],
    limits: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    return {
        "v": PROTOCOL_VERSION,
        "hello": True,
        "proto": PROTOCOL_VERSION,
        "agent": agent_version,
        "device": device,
        "caps": caps,
        "limits": limits or {},
    }


# ---------------------------------------------------------------------------
# hello 解析
# ---------------------------------------------------------------------------


@dataclass
class Hello:
    agent: str
    device: Dict[str, Any]
    caps: Dict[str, Dict[str, Any]]
    limits: Dict[str, Any]
    proto: int = PROTOCOL_VERSION
    raw: Dict[str, Any] = field(default_factory=dict)

    @classmethod
    def from_message(cls, msg: Dict[str, Any]) -> "Hello":
        if not msg.get("hello"):
            raise VbotError(Code.HANDSHAKE_REJECTED, "Agent 未发送 hello 帧", stage=Stage.HANDSHAKE)
        proto = msg.get("proto")
        if proto != PROTOCOL_VERSION:
            raise VbotError(
                Code.UNSUPPORTED_PROTOCOL_VERSION,
                "Agent 协议版本 {!r} 与本机 {} 不匹配".format(proto, PROTOCOL_VERSION),
                stage=Stage.HANDSHAKE,
            )
        caps = {}
        for item in msg.get("caps") or []:
            if isinstance(item, dict) and isinstance(item.get("name"), str):
                caps[item["name"]] = item
        return cls(
            agent=str(msg.get("agent") or "unknown"),
            device=msg.get("device") if isinstance(msg.get("device"), dict) else {},
            caps=caps,
            limits=msg.get("limits") if isinstance(msg.get("limits"), dict) else {},
            proto=proto,
            raw=msg,
        )

    def has(self, capability: str) -> bool:
        return capability in self.caps

    def rejected(self) -> List[str]:
        return [name for name, item in self.caps.items() if item.get("error")]
