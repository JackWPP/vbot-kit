"""vbotkit 版本与协议版本常量。"""

from __future__ import annotations

__version__ = "0.1.0"

#: 与设备端 Agent 协商的协议主版本；不兼容变更时递增。
PROTOCOL_VERSION = 1

#: 当前适配的官方应用版本（离散列表，来自上游 docs/compatibility）。
SUPPORTED_APPLICATION_VERSIONS = ("V1.6.0-15", "V1.6.0-17")

#: 当前适配的机型。
SUPPORTED_ROBOT_TYPES = ("foot_quadruped",)
