"""把设备端 Agent 打包成可经 ssh argv 传输的 zip 载荷。

为什么要打包
------------
设备上不落持久文件（与 quickstart 的"源码经 argv 传入、不在设备安装文件"
一致）。但 vbotkit 的 Agent 是多模块包，直接拼源码难维护，所以：

1. 把 :mod:`vbotkit` 包里设备需要的模块打成确定性 zip；
2. zlib 压缩 + base64，切成若干 ≤100 KB 的 argv 分片；
3. 设备侧用 :data:`transport.AGENT_LOADER_SOURCE` 解压到临时目录、
   ``zipimport`` 导入、运行、退出时删除。

为什么用 zip 而不是安装到设备：安装属于设备写入（L2），需要单独授权；
默认路径必须零持久化。
"""

from __future__ import annotations

import ast
import base64
import os
import zipfile
import zlib
from io import BytesIO
from pathlib import Path
from typing import Iterable, List, Optional, Sequence

from .errors import Code, Stage, VbotError
from .transport import payload_fits

#: 设备端实际需要的模块（相对 ``src/vbotkit``）。
DEVICE_MODULES: Sequence[str] = (
    "__init__.py",
    "version.py",
    "errors.py",
    "protocol.py",
    "capabilities.py",
    "device/__init__.py",
    "device/agent.py",
    "device/features.py",
    "device/follow.py",
    "device/motion.py",
    "device/peripherals.py",
    "device/rcp.py",
    "device/audio.py",
    "device/camera_video.py",
    "device/perception.py",
    "device/slam.py",
    "device/ros.py",
    "device/runtime.py",
)

#: 固定时间戳，保证同一份源码产生同一份 bundle（可比对、可缓存）。
_ZIP_DATE = (1980, 1, 1, 0, 0, 0)


class _DropDocstrings(ast.NodeTransformer):
    """去掉模块/类/函数的 docstring，减小载荷（不影响运行语义）。"""

    def _strip(self, node):
        body = getattr(node, "body", None)
        if body and isinstance(body[0], ast.Expr) and isinstance(body[0].value, ast.Constant):
            if isinstance(body[0].value.value, str):
                if len(body) == 1:
                    body = [ast.Pass()]
                else:
                    body = body[1:]
                node.body = body
        return node

    def visit_Module(self, node):
        self.generic_visit(node)
        return self._strip(node)

    def visit_ClassDef(self, node):
        self.generic_visit(node)
        return self._strip(node)

    def visit_FunctionDef(self, node):
        self.generic_visit(node)
        return self._strip(node)

    def visit_AsyncFunctionDef(self, node):
        self.generic_visit(node)
        return self._strip(node)


def minify_source(text: str) -> str:
    """用 ast 去掉 docstring 并重排版，尽量缩小设备端源码体积。

    只在打包时使用；失败就退回原文（不能让载荷优化影响可用性）。
    """
    try:
        tree = ast.parse(text)
        tree = _DropDocstrings().visit(tree)
        ast.fix_missing_locations(tree)
        return ast.unparse(tree) + "\n"
    except Exception:
        return text


def _normalize(name: str) -> str:
    return name.replace(os.sep, "/")


def build_bundle(package_root: Path, modules: Optional[Iterable[str]] = None, *, include_data: bool = False) -> bytes:
    """构造确定性 zip。缺失的模块会被跳过（允许渐进添加能力）。"""
    root = Path(package_root)
    if not root.is_dir():
        raise VbotError(Code.AGENT_START_FAILED, "Agent 包目录不存在：{}".format(root), stage=Stage.LOCAL)
    wanted = list(modules) if modules is not None else list(DEVICE_MODULES)
    files: List[str] = []
    for rel in wanted:
        rel = _normalize(rel)
        if (root / rel).is_file():
            files.append(rel)
    if include_data:
        for extra in sorted((root / "data").glob("*.json")) if (root / "data").is_dir() else []:
            files.append("data/" + extra.name)
    if not any(name == "device/agent.py" for name in files):
        raise VbotError(
            Code.AGENT_START_FAILED,
            "bundle 中缺少 device/agent.py，无法启动设备端 Agent",
            stage=Stage.LOCAL,
        )
    buffer = BytesIO()
    with zipfile.ZipFile(buffer, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        for rel in sorted(files):
            # zip 根目录必须带包名，zipimport 才能按 ``vbotkit.xxx`` 导入。
            info = zipfile.ZipInfo(filename="vbotkit/" + rel, date_time=_ZIP_DATE)
            info.compress_type = zipfile.ZIP_DEFLATED
            info.external_attr = 0o644 << 16
            source = (root / rel).read_text(encoding="utf-8")
            zf.writestr(info, minify_source(source).encode("utf-8"))
    return buffer.getvalue()


def encode_payload(bundle: bytes) -> str:
    """zip → zlib → base64（纯 ASCII，可安全放进 argv）。"""
    return base64.b64encode(zlib.compress(bundle, 9)).decode("ascii")


def build_payload(package_root: Path, modules: Optional[Iterable[str]] = None) -> str:
    payload = encode_payload(build_bundle(package_root, modules))
    if not payload_fits(payload):
        raise VbotError(
            Code.AGENT_START_FAILED,
            "Agent 载荷 {} 字符，超过单条 ssh 命令上限".format(len(payload)),
            stage=Stage.LOCAL,
            hint="缩小 Agent 模块集，或改用安装到设备（L2，需要明确授权）的模式",
        )
    return payload


def default_package_root() -> Path:
    """``src/vbotkit`` 在源码树里的位置。"""
    return Path(__file__).resolve().parent
