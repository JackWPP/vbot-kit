"""统一错误模型。

每条错误必须保留"失败阶段"（stage）和机器可读错误码（code），
不允许用笼统的"设备异常"掩盖真实失败层。这与工作区 AGENTS.md
第 11 节的错误契约一致：SSH、设备环境、相机响应、传输、协议、服务拒绝
必须可区分。
"""

from __future__ import annotations

from enum import Enum
from typing import Any, Dict, Optional


class Stage(str, Enum):
    """失败发生在哪一层。"""

    LOCAL = "local"
    SSH = "ssh"
    DEVICE_ENV = "device_env"
    AGENT_START = "agent_start"
    HANDSHAKE = "handshake"
    TRANSPORT = "transport"
    PROTOCOL = "protocol"
    CAPABILITY = "capability"
    AUTHORIZATION = "authorization"
    PRECONDITION = "precondition"
    SERVICE_CALL = "service_call"
    CANCELLED = "cancelled"


class Code(str, Enum):
    """机器可读错误码。"""

    # 连接与启动
    SSH_UNREACHABLE = "SSH_UNREACHABLE"
    SSH_AUTH_FAILED = "SSH_AUTH_FAILED"
    SSH_HOSTKEY_MISMATCH = "SSH_HOSTKEY_MISMATCH"
    DEVICE_ENV_FAILED = "DEVICE_ENV_FAILED"
    AGENT_START_FAILED = "AGENT_START_FAILED"
    AGENT_DISCONNECTED = "AGENT_DISCONNECTED"
    HANDSHAKE_TIMEOUT = "HANDSHAKE_TIMEOUT"
    HANDSHAKE_REJECTED = "HANDSHAKE_REJECTED"

    # 协议
    PROTOCOL_ERROR = "PROTOCOL_ERROR"
    UNSUPPORTED_PROTOCOL_VERSION = "UNSUPPORTED_PROTOCOL_VERSION"
    BAD_REQUEST = "BAD_REQUEST"

    # 能力与权限
    CAPABILITY_UNKNOWN = "CAPABILITY_UNKNOWN"
    CAPABILITY_UNAVAILABLE = "CAPABILITY_UNAVAILABLE"
    AUTHORIZATION_REQUIRED = "AUTHORIZATION_REQUIRED"
    PRECONDITION_FAILED = "PRECONDITION_FAILED"
    RCLPY_UNAVAILABLE = "RCLPY_UNAVAILABLE"

    # 设备侧执行
    AGENT_TIMEOUT = "AGENT_TIMEOUT"
    SERVICE_REJECTED = "SERVICE_REJECTED"
    SERVICE_BUSY = "SERVICE_BUSY"
    SERVICE_TIMEOUT = "SERVICE_TIMEOUT"
    STREAM_GAP = "STREAM_GAP"
    LOCAL_IO_ERROR = "LOCAL_IO_ERROR"
    INTERNAL = "INTERNAL"


#: 进程退出码。124 沿用 quickstart 的"超时"约定。
EXIT_CODES: Dict[Code, int] = {
    Code.SSH_UNREACHABLE: 3,
    Code.SSH_AUTH_FAILED: 3,
    Code.SSH_HOSTKEY_MISMATCH: 3,
    Code.DEVICE_ENV_FAILED: 4,
    Code.AGENT_START_FAILED: 4,
    Code.AGENT_DISCONNECTED: 5,
    Code.HANDSHAKE_TIMEOUT: 5,
    Code.HANDSHAKE_REJECTED: 5,
    Code.PROTOCOL_ERROR: 5,
    Code.UNSUPPORTED_PROTOCOL_VERSION: 5,
    Code.AGENT_TIMEOUT: 124,
    Code.SERVICE_TIMEOUT: 124,
    Code.CAPABILITY_UNKNOWN: 7,
    Code.CAPABILITY_UNAVAILABLE: 7,
    Code.RCLPY_UNAVAILABLE: 7,
    Code.AUTHORIZATION_REQUIRED: 10,
    Code.PRECONDITION_FAILED: 11,
    Code.SERVICE_REJECTED: 8,
    Code.SERVICE_BUSY: 8,
    Code.BAD_REQUEST: 12,
    Code.LOCAL_IO_ERROR: 6,
    Code.INTERNAL: 13,
}


class VbotError(Exception):
    """带阶段、错误码与修复提示的统一异常。"""

    def __init__(
        self,
        code: Code,
        message: str,
        *,
        stage: Stage = Stage.LOCAL,
        hint: str = "",
        retryable: bool = False,
        detail: Optional[Dict[str, Any]] = None,
    ) -> None:
        super().__init__(message)
        self.code = code
        self.message = message
        self.stage = stage
        self.hint = hint
        self.retryable = retryable
        self.detail = detail or {}

    def to_dict(self) -> Dict[str, Any]:
        return {
            "code": self.code.value,
            "stage": self.stage.value,
            "message": self.message,
            "hint": self.hint,
            "retryable": self.retryable,
            "detail": self.detail,
        }

    def __str__(self) -> str:
        text = "[{}:{}] {}".format(self.stage.value, self.code.value, self.message)
        if self.hint:
            text += "（建议：{}）".format(self.hint)
        return text

    @classmethod
    def from_message(cls, payload: Dict[str, Any]) -> "VbotError":
        """从 Agent 返回的 error 对象恢复异常，保留设备侧阶段。"""
        code = Code.INTERNAL
        raw_code = payload.get("code")
        if isinstance(raw_code, str):
            try:
                code = Code(raw_code)
            except ValueError:
                code = Code.INTERNAL
        stage = Stage.SERVICE_CALL
        raw_stage = payload.get("stage")
        if isinstance(raw_stage, str):
            try:
                stage = Stage(raw_stage)
            except ValueError:
                stage = Stage.SERVICE_CALL
        return cls(
            code,
            str(payload.get("message") or "设备端返回未命名错误"),
            stage=stage,
            hint=str(payload.get("hint") or ""),
            retryable=bool(payload.get("retryable")),
            detail=payload.get("detail") if isinstance(payload.get("detail"), dict) else {},
        )


def exit_code_for(error: BaseException) -> int:
    if isinstance(error, VbotError):
        return EXIT_CODES.get(error.code, 1)
    return 1
