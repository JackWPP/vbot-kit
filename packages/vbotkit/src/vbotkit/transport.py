"""传输层：把一次 SSH 会话抽象成"有界行读写"。

只提供两件事：

* :class:`Transport` 抽象接口（启动、写一行、读一行、关闭、stderr 尾部）；
* :class:`ProcessTransport` 用子进程实现它 —— ssh 只是"argv 不同"的子进程，
  因此离线测试可以换成 ``python3 -m vbotkit.device.agent``，同一套代码路径。

不做的事：不解析协议（session.py 负责）、不自动重试、不关闭主机密钥校验。
"""

from __future__ import annotations

import os
import shlex
import subprocess
import sys
import threading
import time
from collections import deque
from queue import Empty, Queue
from typing import Deque, List, Optional, Sequence

from .errors import Code, Stage, VbotError
from .protocol import MAX_FRAME_BYTES, encode

#: 与 vbot-quickstart/vbot_demo.py::DEVICE_ENV_BLOCK 保持一致的设备环境引导。
#: 非交互 SSH 不读 .bashrc；顺序不能换：先 ROS 基础环境，再 Aorta overlay。
#: 不能用 ``set -u``：Humble 的 setup.bash 会读未定义的 COLCON_TRACE。
DEVICE_ENV_BLOCK = r"""
export PATH="/opt/vita/aorta/bin:$PATH"
export ZENOH_SESSION_CONFIG_URI=/opt/vita/aorta/edu/edu_session.json5
source /opt/vita/ros/humble/setup.bash >&2 || { echo "VBOT_ENV_FAIL ros_setup" >&2; exit 90; }
source /opt/vita/aorta/ros/local_setup.bash >&2 || { echo "VBOT_ENV_FAIL aorta_overlay" >&2; exit 90; }
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=178
export ROS_LOCALHOST_ONLY=1
"""

#: 设备端 Agent 启动器：把 zip 载荷解到临时目录 → zipimport → 运行 → 清理。
#: 通过 argv 传源码，不使用 stdin（密码认证时 stdin 会被 ssh 抢读，实测偶发）。
AGENT_LOADER_SOURCE = r"""
import base64, os, shutil, sys, tempfile, zipfile, zlib
payload = base64.b64decode("".join(sys.argv[1:]))
raw = zlib.decompress(payload)
tmp = tempfile.mkdtemp(prefix="vbotkit-")
try:
    bundle = os.path.join(tmp, "bundle.zip")
    with open(bundle, "wb") as fh:
        fh.write(raw)
    sys.path.insert(0, bundle)
    from vbotkit.device.agent import main as agent_main
    code = agent_main()
finally:
    shutil.rmtree(tmp, ignore_errors=True)
sys.exit(code or 0)
"""

#: 单个 argv 元素在 Linux 上的上限是 128 KiB（MAX_ARG_STRLEN），留出余量。
MAX_ARG_CHARS = 100_000


class Transport:
    """有界行传输接口。"""

    name = "transport"

    def start(self) -> None:  # pragma: no cover - 接口
        raise NotImplementedError

    def write_line(self, data: bytes) -> None:  # pragma: no cover - 接口
        raise NotImplementedError

    def read_line(self, timeout: float) -> Optional[bytes]:  # pragma: no cover - 接口
        raise NotImplementedError

    def stderr_tail(self, limit: int = 20) -> List[str]:  # pragma: no cover - 接口
        raise NotImplementedError

    def close(self, grace: float = 2.0) -> None:  # pragma: no cover - 接口
        raise NotImplementedError

    @property
    def returncode(self) -> Optional[int]:  # pragma: no cover - 接口
        raise NotImplementedError


class ProcessTransport(Transport):
    """子进程 + 三根管道；stdout 按行入队，stderr 保留环形尾部。

    读写都带总体上限：stdout 队列满时读取线程阻塞（背压），
    调用方必须用超时读，不允许无限等待。
    """

    def __init__(
        self,
        argv: Sequence[str],
        *,
        env: Optional[dict] = None,
        name: str = "process",
        cwd: Optional[str] = None,
        queue_size: int = 1024,
        stderr_tail_size: int = 200,
    ) -> None:
        self.argv = list(argv)
        self.name = name
        self._env = env
        self._cwd = cwd
        self._proc: Optional[subprocess.Popen] = None
        self._queue: "Queue[Optional[bytes]]" = Queue(maxsize=queue_size)
        self._stderr: Deque[str] = deque(maxlen=stderr_tail_size)
        self._lock = threading.Lock()
        self._closed = False
        self._overflowed = False

    # -- 生命周期 ---------------------------------------------------------
    def start(self) -> None:
        try:
            self._proc = subprocess.Popen(
                self.argv,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                env=self._env,
                cwd=self._cwd,
                bufsize=0,
            )
        except FileNotFoundError as exc:
            raise VbotError(
                Code.SSH_UNREACHABLE,
                "找不到可执行文件 {!r}".format(self.argv[0]),
                stage=Stage.SSH if self.name == "ssh" else Stage.AGENT_START,
                detail={"argv": self.argv[:2]},
            ) from exc
        threading.Thread(target=self._pump_stdout, name="vbotkit-stdout", daemon=True).start()
        threading.Thread(target=self._pump_stderr, name="vbotkit-stderr", daemon=True).start()

    def _pump_stdout(self) -> None:
        assert self._proc is not None and self._proc.stdout is not None
        stream = self._proc.stdout
        try:
            while True:
                line = stream.readline(MAX_FRAME_BYTES + 2)
                if not line:
                    break
                if len(line) > MAX_FRAME_BYTES + 1:
                    # 丢弃超长帧并让上层看到协议错误，避免内存被撑爆。
                    self._overflowed = True
                    continue
                if not line.endswith(b"\n"):
                    # 最后一帧不完整（进程退出时可能出现），仍然交给上层判断。
                    self._put(line)
                    break
                self._put(line)
        finally:
            self._put(None)

    def _put(self, item: Optional[bytes]) -> None:
        try:
            self._queue.put(item, timeout=30.0)
        except Exception:  # pragma: no cover - 队列异常只可能是关闭竞争
            pass

    def _pump_stderr(self) -> None:
        assert self._proc is not None and self._proc.stderr is not None
        for raw in self._proc.stderr:
            try:
                text = raw.decode("utf-8", "replace").rstrip("\n")
            except Exception:  # pragma: no cover - decode 已用 replace
                text = "<binary>"
            with self._lock:
                self._stderr.append(text)

    # -- 读写 -------------------------------------------------------------
    def write_line(self, data: bytes) -> None:
        if self._proc is None or self._proc.stdin is None:
            raise VbotError(Code.AGENT_DISCONNECTED, "传输尚未启动或已关闭", stage=Stage.TRANSPORT)
        try:
            self._proc.stdin.write(data)
            self._proc.stdin.flush()
        except (BrokenPipeError, OSError) as exc:
            raise VbotError(
                Code.AGENT_DISCONNECTED,
                "写入设备通道失败：{}".format(exc),
                stage=Stage.TRANSPORT,
                detail={"stderr": self.stderr_tail()},
            ) from exc

    def read_line(self, timeout: float) -> Optional[bytes]:
        """读一行；超时抛 AGENT_TIMEOUT，EOF 返回 None。"""
        if self._overflowed:
            self._overflowed = False
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "收到超过 {} 字节的单帧，已丢弃".format(MAX_FRAME_BYTES),
                stage=Stage.PROTOCOL,
            )
        try:
            item = self._queue.get(timeout=max(0.0, timeout))
        except Empty:
            raise VbotError(
                Code.AGENT_TIMEOUT,
                "{} 秒内没有收到设备端数据".format(timeout),
                stage=Stage.TRANSPORT,
                retryable=False,
                detail={"stderr": self.stderr_tail()},
            )
        return item

    def stderr_tail(self, limit: int = 20) -> List[str]:
        with self._lock:
            items = list(self._stderr)
        return items[-limit:]

    def close(self, grace: float = 2.0) -> None:
        proc = self._proc
        self._closed = True
        if proc is None:
            return
        try:
            if proc.stdin is not None and not proc.stdin.closed:
                # 关闭 stdin 就是 Agent 的停止信号（EOF），不需要额外帧。
                proc.stdin.close()
        except Exception:
            pass
        deadline = time.time() + grace
        while time.time() < deadline:
            if proc.poll() is not None:
                self._close_pipes(proc)
                return
            time.sleep(0.02)
        proc.terminate()
        try:
            proc.wait(timeout=2.0)
        except subprocess.TimeoutExpired:  # pragma: no cover
            proc.kill()
            proc.wait(timeout=2.0)
        self._close_pipes(proc)

    @staticmethod
    def _close_pipes(proc: "subprocess.Popen[bytes]") -> None:
        """关闭并回收管道，避免长时间运行累积 fd。"""
        for stream in (proc.stdout, proc.stderr, proc.stdin):
            if stream is not None:
                try:
                    stream.close()
                except Exception:  # pragma: no cover - 已关闭或线程占用
                    pass

    @property
    def returncode(self) -> Optional[int]:
        return self._proc.poll() if self._proc else None


# ---------------------------------------------------------------------------
# SSH 命令组装
# ---------------------------------------------------------------------------


def ssh_argv(
    host: str,
    remote_command: str,
    *,
    allow_password: bool = False,
    identity_file: Optional[str] = None,
    extra_options: Optional[Sequence[str]] = None,
) -> List[str]:
    """组装 ssh 命令行。

    * 默认公钥免密（``BatchMode=yes``），失败立即报错而不是挂起；
    * 永远开启主机密钥校验（不提供关闭开关）；
    * ``VBOT_SSH_PASSWORD`` + ``sshpass`` 仅作为显式后备，密码不进 argv。
    """
    options = [
        "-o", "ConnectTimeout=10",
        "-o", "StrictHostKeyChecking=yes",
        "-o", "ServerAliveInterval=5",
        "-o", "ServerAliveCountMax=3",
    ]
    if identity_file:
        options += ["-o", "IdentitiesOnly=yes", "-i", identity_file]
    if extra_options:
        options += list(extra_options)

    password = os.environ.get("VBOT_SSH_PASSWORD", "")
    if password:
        import shutil

        sshpass = shutil.which("sshpass")
        if not sshpass:
            raise VbotError(
                Code.SSH_AUTH_FAILED,
                "设置了 VBOT_SSH_PASSWORD 但本机找不到 sshpass",
                stage=Stage.SSH,
                hint="改用公钥免密（ssh-copy-id），或 brew install sshpass，或 unset VBOT_SSH_PASSWORD",
            )
        return [
            sshpass, "-e", "ssh",
            "-o", "PreferredAuthentications=password",
            "-o", "PubkeyAuthentication=no",
            "-o", "NumberOfPasswordPrompts=1",
        ] + options + [host, remote_command]
    if not allow_password:
        options += ["-o", "BatchMode=yes"]
    return ["ssh"] + options + [host, remote_command]


def remote_agent_command(
    payload_b64: str,
    *,
    env: Optional[dict] = None,
) -> str:
    """构造远程命令：环境引导 + ``python3 -c loader <分片...>``。

    payload 是 zlib(base64) 后的 zip；分片写入多个 argv，规避单个参数
    128 KiB 上限。整条远程命令仍受 ssh 客户端单参数上限约束，因此
    :func:`payload_fits` 需要在调用前检查。
    """
    chunks = chunk_text(payload_b64, MAX_ARG_CHARS)
    env_lines = []
    for key, value in sorted((env or {}).items()):
        env_lines.append("export {}={}".format(key, shlex.quote(str(value))))
    parts = [
        "set +u",
        DEVICE_ENV_BLOCK.strip("\n"),
        "\n".join(env_lines) if env_lines else "",
        "exec python3 -c {} {}".format(
            shlex.quote(AGENT_LOADER_SOURCE.strip("\n")),
            " ".join(shlex.quote(c) for c in chunks),
        ),
    ]
    return "\n".join(p for p in parts if p)


def payload_fits(payload_b64: str) -> bool:
    """远程命令是否能塞进一个 ssh 参数。

    远端 ``execve`` 单个 argv 上限 128 KiB；整条远程命令（环境引导 + loader +
    payload 分片）是一个参数，因此这里按 127 KiB 总长校验，留 ~4 KiB 余量。
    """
    return len(payload_b64) + len(AGENT_LOADER_SOURCE) + 4096 < 127_000


def chunk_text(text: str, size: int) -> List[str]:
    if size <= 0:
        raise ValueError("chunk size 必须为正")
    return [text[i:i + size] for i in range(0, len(text), size)] or [""]


def local_python_argv(module: str, *, python: Optional[str] = None) -> List[str]:
    """离线测试用：直接在本机以模块方式启动 Agent。"""
    exe = python or sys.executable
    return [exe, "-u", "-m", module]
