"""vbotkit —— VBOT EDU（foot_quadruped）二次开发基座。

分层
----
:mod:`vbotkit.transport`
    一次 SSH 会话 → 有界行读写（协议无关）。
:mod:`vbotkit.session`
    握手、请求关联、流分发、授权与超时。
:mod:`vbotkit.device.agent`
    设备端常驻 Agent（在设备上运行，不在这里导入 ROS）。
:mod:`vbotkit.cli`
    ``vbot`` 命令行。

快速开始（离线、不接触设备）::

    from vbotkit import connect
    with connect(local_agent=True) as session:
        print(session.call("ping"))

连真机::

    with connect("vbot@192.168.1.50") as session:
        print(session.call("ping"))
"""

from __future__ import annotations

import os
import sys
from typing import Any, Dict, List, Optional

from .capabilities import CAPABILITIES, Capability, get as get_capability
from .errors import Code, Stage, VbotError, exit_code_for

# 设备端 bundle 只带设备模块（不含 sdk/session/transport 宿主层），
# 因此这里导入失败不能影响 ``vbotkit.device.agent`` 启动。
try:  # pragma: no cover - 设备端分支
    from .sdk import Device, open_device
    from .session import Session, Stream, StreamEvent
    from .transport import (
        AGENT_LOADER_SOURCE,
        DEVICE_ENV_BLOCK,
        ProcessTransport,
        local_python_argv,
        remote_agent_command,
        ssh_argv,
    )
    from .follow import FollowSupervisor, FollowDecision
    from .detour import DetourPlanner, FollowDetourSession
    from .patrol import PatrolRunner, Route, load_route, validate_route
    _HOST_LAYER_AVAILABLE = True
except ImportError:  # pragma: no cover - 设备端 bundle
    _HOST_LAYER_AVAILABLE = False



from .version import (
    PROTOCOL_VERSION,
    SUPPORTED_APPLICATION_VERSIONS,
    SUPPORTED_ROBOT_TYPES,
    __version__,
)

__all__ = [
    "DetourPlanner",
    "Device",
    "FollowDetourSession",
    "open_device",
    "CAPABILITIES",
    "Capability",
    "Code",
    "ProcessTransport",
    "Session",
    "Stage",
    "Stream",
    "StreamEvent",
    "VbotError",
    "connect",
    "exit_code_for",
    "get_capability",
    "local_agent_env",
    "PROTOCOL_VERSION",
    "SUPPORTED_APPLICATION_VERSIONS",
    "SUPPORTED_ROBOT_TYPES",
    "__version__",
]


def local_agent_env(package_root: Optional[str] = None) -> Dict[str, str]:
    """本机以源码树运行 Agent 时的环境（仅用于离线测试）。"""
    env = dict(os.environ)
    root = package_root or os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    existing = env.get("PYTHONPATH", "")
    env["PYTHONPATH"] = root + (os.pathsep + existing if existing else "")
    env.setdefault("PYTHONUNBUFFERED", "1")
    return env


def connect(
    host: Optional[str] = None,
    *,
    local_agent: bool = False,
    allow_password: bool = False,
    identity_file: Optional[str] = None,
    ssh_options: Optional[List[str]] = None,
    call_timeout: float = 5.0,
    handshake_timeout: float = 25.0,
    allow_write: bool = False,
    confirm_motion: bool = False,
    keepalive_s: float = 0.0,
    log: Any = None,
) -> Session:
    """建立会话。``local_agent=True`` 时在本机起 Agent（离线测试路径）。

    本函数只建立连接并握手，**不**发任何设备指令；是否需要授权由各
    ``call``/``stream`` 的能力级别决定。
    """
    if local_agent:
        argv = local_python_argv("vbotkit.device.agent")
        transport = ProcessTransport(argv, env=local_agent_env(), name="local-agent")
    else:
        if not host:
            raise VbotError(
                Code.SSH_UNREACHABLE,
                "未指定设备地址",
                stage=Stage.LOCAL,
                hint="用 --host vbot@<IP> 或 VBOT_HOST 环境变量；不要扫描局域网找设备",
            )
        from .bundle import build_payload

        payload = build_payload(__import__("pathlib").Path(__file__).resolve().parent)
        command = remote_agent_command(payload)
        argv = ssh_argv(
            host,
            command,
            allow_password=allow_password,
            identity_file=identity_file,
            extra_options=ssh_options,
        )
        transport = ProcessTransport(argv, name="ssh")
    session = Session(
        transport,
        call_timeout=call_timeout,
        handshake_timeout=handshake_timeout,
        allow_write=allow_write,
        confirm_motion=confirm_motion,
        keepalive_s=keepalive_s,
        log=log,
    )
    session.start()
    return session


__all__ += ["FollowSupervisor", "FollowDecision", "PatrolRunner", "Route", "load_route", "validate_route"]
