#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""vbot_demo.py — 在电脑本地终端控制 VBOT EDU 大头（foot_quadruped）。

主要命令：
  photo        让大头拍一张 JPEG，保存到电脑指定文件夹
  battery      读取并在终端显示电量，--speak 时播报同一数值
  tag-monitor  限时实时监控 UWB 标签相对位置、标签电量和狗本体电量
  follow       经显式运动确认后开关 FOLLOWING 模式；受理不等于实际启停

设计要点：
  * 照片与日志分离传输：设备侧把 JPEG 写成带明确标记的 Base64 记录走 stdout，
    所有日志走 stderr。本程序把设备 stderr 原样转发到本地 stderr。
  * 校验相机响应 status、Base64 记录完整性、SHA256、JPEG 结构与实际尺寸；
    兼容 JPEG 结束标记（FFD9）之后的零填充。
  * 失败按阶段明确报错：ssh / device_env / camera / transport / save /
    battery / speak。任何读取失败都直接报错退出，不使用默认值或模拟值。

仅使用 Python 标准库 + 系统 ssh。Python 3.9 及以上可用。
"""

from __future__ import annotations

import argparse
import base64
import binascii
import hashlib
import json
import math
import os
import re
import shlex
import subprocess
import sys
import threading
import time
from datetime import datetime, timedelta, timezone

# ---------------------------------------------------------------------------
# 常量
# ---------------------------------------------------------------------------

DEFAULT_HOST = "vbot@192.168.126.2"  # 官方 USB-C 有线默认地址；Wi-Fi 请用 --host/VBOT_HOST 显式传入
BEIJING = timezone(timedelta(hours=8))  # 北京时间固定 UTC+8，无夏令时

# 设备 stdout 记录标记。stdout 只允许出现这些记录，其他内容一律视为传输污染。
REC_META = "VBOT-REC-META "
REC_ERROR = "VBOT-REC-ERROR "
JPEG_BEGIN = "VBOT-JPEG-BEGIN "
JPEG_END = "VBOT-JPEG-END "

MAX_JPEG_BYTES = 32 * 1024 * 1024  # 单张照片上限，防止异常流撑爆内存

STAGE_LABEL = {
    "ssh": "SSH 连接/认证",
    "device_env": "设备环境",
    "camera": "相机响应",
    "transport": "照片传输",
    "save": "本地保存",
    "battery": "电量读取",
    "tag": "UWB 标签读取",
    "speak": "语音播报",
    "motion": "运动控制",
    "protocol": "设备输出协议",
}


class DemoError(Exception):
    """带阶段标签的失败。stage 用于告诉用户到底哪一环出问题。"""

    def __init__(self, stage: str, message: str, hint: str = ""):
        super().__init__(message)
        self.stage = stage
        self.message = message
        self.hint = hint

    def report(self) -> str:
        label = STAGE_LABEL.get(self.stage, self.stage)
        out = "错误[{}] {}".format(label, self.message)
        if self.hint:
            out += "\n  下一步: " + self.hint
        return out


def log(msg: str) -> None:
    """本程序自己的日志一律走 stderr，stdout 只留结果。"""
    sys.stderr.write("[vbot] {}\n".format(msg))
    sys.stderr.flush()


# ---------------------------------------------------------------------------
# JPEG 校验（纯标准库，不依赖 Pillow）
# ---------------------------------------------------------------------------

# 无需长度字段的独立标记
_STANDALONE = set(range(0xD0, 0xDA)) | {0x01, 0xD8, 0xD9}
_SOF_MARKERS = {0xC0, 0xC1, 0xC2, 0xC3, 0xC5, 0xC6, 0xC7,
                0xC9, 0xCA, 0xCB, 0xCD, 0xCE, 0xCF}


def strip_eoi_padding(data: bytes) -> tuple:
    """去掉 FFD9 结束标记之后的零填充。

    返回 (清理后的数据, 被去掉的填充字节数)。只剥离尾部的 0x00，
    不改动 JPEG 本体，也不猜测非零尾部垃圾。
    """
    end = len(data)
    while end > 0 and data[end - 1] == 0x00:
        end -= 1
    return data[:end], len(data) - end


def validate_jpeg(data: bytes) -> dict:
    """校验 JPEG 完整性并读出实际尺寸。失败抛 DemoError('transport', ...)。

    检查项：SOI(FFD8) 开头、标记段长度自洽、SOF 中的宽高、EOI(FFD9) 结尾。
    允许 EOI 之后存在零填充（部分相机通道会补零对齐）。
    """
    if not data:
        raise DemoError("transport", "JPEG 数据为空（0 字节）")

    clean, padding = strip_eoi_padding(data)

    if len(clean) < 4:
        raise DemoError("transport",
                        "JPEG 太短（{} 字节），无法容纳 SOI/EOI".format(len(clean)))
    if clean[:2] != b"\xff\xd8":
        raise DemoError(
            "transport",
            "JPEG 开头不是 SOI(FFD8)，实际为 {}".format(clean[:4].hex()),
            "照片在传输中被污染或截断，不是相机尺寸问题")
    if clean[-2:] != b"\xff\xd9":
        raise DemoError(
            "transport",
            "JPEG 结尾不是 EOI(FFD9)，实际尾部为 {}（已剥离 {} 字节零填充）".format(
                clean[-4:].hex(), padding),
            "照片被截断；请重试，若反复出现请检查 SSH 链路质量")

    # 走一遍标记段，确认头部结构自洽（能抓住中段截断）
    pos = 2
    width = height = None
    sof_marker = None
    while pos < len(clean) - 2:
        if clean[pos] != 0xFF:
            raise DemoError(
                "transport",
                "JPEG 标记结构在偏移 {} 处损坏（期望 0xFF，得到 0x{:02X}）".format(
                    pos, clean[pos]))
        # 跳过填充用的连续 0xFF
        while pos < len(clean) and clean[pos] == 0xFF:
            pos += 1
        if pos >= len(clean):
            break
        marker = clean[pos]
        pos += 1
        if marker == 0xD9:  # EOI
            break
        if marker in _STANDALONE:
            continue
        if pos + 2 > len(clean):
            raise DemoError("transport",
                            "JPEG 在标记 FF{:02X} 的长度字段处截断".format(marker))
        seg_len = int.from_bytes(clean[pos:pos + 2], "big")
        if seg_len < 2:
            raise DemoError(
                "transport",
                "JPEG 标记 FF{:02X} 段长度非法（{}）".format(marker, seg_len))
        if pos + seg_len > len(clean):
            raise DemoError(
                "transport",
                "JPEG 标记 FF{:02X} 段越过文件尾（需 {} 字节，剩 {} 字节）".format(
                    marker, seg_len, len(clean) - pos))
        if marker in _SOF_MARKERS and seg_len >= 7:
            height = int.from_bytes(clean[pos + 3:pos + 5], "big")
            width = int.from_bytes(clean[pos + 5:pos + 7], "big")
            sof_marker = marker
        if marker == 0xDA:  # SOS：之后是熵编码数据，不再按段解析
            break
        pos += seg_len

    if width is None or height is None:
        raise DemoError("transport",
                        "JPEG 中未找到 SOF 段，无法确认图像尺寸（数据可能不完整）")
    if width == 0 or height == 0:
        raise DemoError("transport",
                        "JPEG SOF 报告尺寸为 {}x{}".format(width, height))

    return {
        "width": width,
        "height": height,
        "sof_marker": "FF{:02X}".format(sof_marker),
        "bytes_raw": len(data),
        "bytes_jpeg": len(clean),
        "padding_bytes_stripped": padding,
    }


# ---------------------------------------------------------------------------
# 设备 stdout 记录解析
# ---------------------------------------------------------------------------

class RecordParser:
    """增量解析设备 stdout 记录。feed(line) 返回事件列表。

    事件：("meta", obj) / ("error", obj) / ("jpeg", data, begin_meta)
    严格模式：stdout 出现任何非标记内容都立即报传输错误。
    """

    def __init__(self, allow_multiple=False):
        self._state = "idle"
        self._chunks = []
        self._raw_len = 0
        self._begin = None
        self._allow_multiple = allow_multiple

    def feed(self, raw):
        line = raw.rstrip("\r\n")
        events = []
        if self._state == "jpeg":
            if line.startswith(JPEG_END):
                end_meta = _load_json(line[len(JPEG_END):], "JPEG-END")
                payload = "".join(self._chunks)
                try:
                    data = base64.b64decode(payload, validate=True)
                except (binascii.Error, ValueError) as exc:
                    raise DemoError("transport", "Base64 解码失败: {}".format(exc),
                                    "照片传输受损；请重试") from exc
                self._check_lengths(self._begin, end_meta, data, self._raw_len)
                self._check_sha256(self._begin, end_meta, data)
                events.append(("jpeg", data, self._begin))
                self._state = "idle" if self._allow_multiple else "done"
                self._chunks = []
                self._raw_len = 0
                return events
            if line.startswith("VBOT-"):
                raise DemoError("transport",
                                "JPEG 记录未闭合就出现新标记: {}".format(line[:60]),
                                "照片传输被截断")
            if not line:
                return events
            if not re.fullmatch(r"[A-Za-z0-9+/=]+", line):
                raise DemoError("transport",
                                "JPEG 记录中出现非 Base64 内容: {!r}".format(line[:60]),
                                "照片与日志未分离，或链路注入了额外输出")
            self._raw_len += len(line)
            if self._raw_len > MAX_JPEG_BYTES * 2:
                raise DemoError("transport",
                                "JPEG 记录超过 {} 上限".format(_human(MAX_JPEG_BYTES)))
            self._chunks.append(line)
            return events

        if not line:
            return events
        if line.startswith(REC_META):
            events.append(("meta", _load_json(line[len(REC_META):], "REC-META")))
        elif line.startswith(REC_ERROR):
            events.append(("error", _load_json(line[len(REC_ERROR):], "REC-ERROR")))
        elif line.startswith(JPEG_BEGIN):
            if self._state == "done":
                raise DemoError("transport", "设备返回了多张 JPEG，本命令只取一张")
            self._begin = _load_json(line[len(JPEG_BEGIN):], "JPEG-BEGIN")
            self._state = "jpeg"
        else:
            raise DemoError("protocol",
                            "设备 stdout 出现未标记内容: {!r}".format(line[:80]),
                            "设备侧环境脚本可能向 stdout 打印了内容；"
                            "用 --verbose 查看设备 stderr 定位")
        return events

    def finish(self):
        if self._state == "jpeg":
            raise DemoError("transport",
                            "JPEG 记录缺少 VBOT-JPEG-END 结束标记（已收 {} 个 Base64 字符）".format(self._raw_len),
                            "照片传输中断")

    @staticmethod
    def _check_lengths(begin_meta, end_meta, data, raw_len):
        declared = begin_meta.get("nbytes")
        if declared is None:
            raise DemoError("transport", "JPEG-BEGIN 记录缺少 nbytes 字段")
        if len(data) != declared:
            raise DemoError("transport",
                            "JPEG 长度不符：声明 {} 字节，实际解出 {} 字节".format(declared, len(data)),
                            "照片传输不完整")
        if end_meta.get("nbytes") != declared:
            raise DemoError("transport", "JPEG-BEGIN 与 JPEG-END 声明的长度不一致")
        if len(data) > MAX_JPEG_BYTES:
            raise DemoError("transport", "JPEG 超过 {} 上限".format(_human(MAX_JPEG_BYTES)))
        if raw_len == 0:
            raise DemoError("transport", "JPEG 记录没有任何 Base64 载荷")

    @staticmethod
    def _check_sha256(begin_meta, end_meta, data):
        want = begin_meta.get("sha256")
        if not want:
            raise DemoError("transport", "JPEG-BEGIN 记录缺少 sha256 字段")
        if end_meta.get("sha256") != want:
            raise DemoError("transport", "JPEG-BEGIN 与 JPEG-END 的 sha256 不一致")
        got = hashlib.sha256(data).hexdigest()
        if got != want:
            raise DemoError("transport",
                            "JPEG SHA256 校验失败：期望 {}，实际 {}".format(want, got),
                            "照片传输受损；请重试")


class RecordStream:
    """一次性收集全部记录（用于 photo/battery 等单次命令）。"""

    def __init__(self, lines):
        self._lines = lines
        self.jpeg = None
        self.jpeg_meta = None
        self.metas = []
        self.error = None

    def parse(self):
        parser = RecordParser()
        for raw in self._lines:
            for kind, *rest in parser.feed(raw):
                if kind == "meta":
                    self.metas.append(rest[0])
                elif kind == "error":
                    self.error = rest[0]
                elif kind == "jpeg":
                    self.jpeg, self.jpeg_meta = rest[0], rest[1]
        parser.finish()


def _load_json(text: str, where: str) -> dict:
    try:
        obj = json.loads(text)
    except ValueError as exc:
        raise DemoError("transport", "{} 记录不是合法 JSON: {}".format(where, exc)) from exc
    if not isinstance(obj, dict):
        raise DemoError("transport", "{} 记录应为 JSON 对象".format(where))
    return obj


def _human(n: int) -> str:
    if n >= 1024 * 1024:
        return "{:.1f} MiB".format(n / 1024 / 1024)
    if n >= 1024:
        return "{:.1f} KiB".format(n / 1024)
    return "{} B".format(n)


# ---------------------------------------------------------------------------
# SSH 执行
# ---------------------------------------------------------------------------

DEVICE_ENV_BLOCK = r"""
export PATH="/opt/vita/aorta/bin:$PATH"
export ZENOH_SESSION_CONFIG_URI=/opt/vita/aorta/edu/edu_session.json5
source /opt/vita/ros/humble/setup.bash >&2 || { echo "VBOT_ENV_FAIL ros_setup" >&2; exit 90; }
source /opt/vita/aorta/ros/local_setup.bash >&2 || { echo "VBOT_ENV_FAIL aorta_overlay" >&2; exit 90; }
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=178
export ROS_LOCALHOST_ONLY=1
"""


def build_remote_command(agent_source: str, params: dict) -> str:
    """构造在设备上执行的远程命令（单个 argv，不经 stdin）。

    非交互 SSH 不读 .bashrc，所以环境块必须显式前置（见仓库
    docs/getting-started/device-environment.zh-CN.md「非交互命令」一节）。
    Python 程序以 `python3 -c` 传入，不在设备上落任何文件。

    两个实机踩到的坑：
      * 不能用 `set -u`：ROS Humble 的 setup.bash 引用未定义的 COLCON_TRACE，
        nounset 下 source 直接失败。
      * 程序不能走 stdin：用 sshpass 密码登录时，抢先写入 stdin 的字节会被
        ssh 当成密码读掉，导致间歇性 Permission denied（实测 1/8）。
        改为命令行传参后 stdin 全程不使用。
    source 的 stdout 重定向到 stderr，保护照片记录通道。
    """
    env_lines = []
    for key, value in sorted(params.items()):
        env_lines.append("export {}={}".format(key, shlex.quote(str(value))))
    return (
        "set +u\n"
        + DEVICE_ENV_BLOCK
        + "\n".join(env_lines)
        + "\nexec python3 -c " + shlex.quote(agent_source) + "\n"
    )


def ssh_command(host: str, remote_command: str, allow_password: bool = False) -> list:
    """组装 ssh 命令行。

    认证优先级：
      1. 公钥免密（默认，BatchMode=yes，失败立即报错而不是静默挂起）
      2. VBOT_SSH_PASSWORD 环境变量 + sshpass（可选，密码不进 argv）
      3. --allow-password：ssh 在本地终端交互提示输入
    """
    opts = [
        "-o", "ConnectTimeout=10",
        "-o", "StrictHostKeyChecking=yes",
        "-o", "ServerAliveInterval=5",
        "-o", "ServerAliveCountMax=3",
    ]
    password = os.environ.get("VBOT_SSH_PASSWORD", "")
    if password:
        import shutil
        sshpass = shutil.which("sshpass")
        if not sshpass:
            raise DemoError(
                "ssh", "设置了 VBOT_SSH_PASSWORD 但电脑上找不到 sshpass",
                "改用公钥免密（ssh-copy-id），或 brew install sshpass，"
                "或 unset VBOT_SSH_PASSWORD 后加 --allow-password")
        opts += ["-o", "PreferredAuthentications=password",
                 "-o", "PubkeyAuthentication=no", "-o", "NumberOfPasswordPrompts=1"]
        return [sshpass, "-e", "ssh"] + opts + [host, remote_command]
    if not allow_password:
        opts += ["-o", "BatchMode=yes"]
    return ["ssh"] + opts + [host, remote_command]


def run_on_device(host: str, agent_source: str, params: dict,
                  timeout: float, allow_password: bool = False,
                  verbose: bool = False, on_meta=None) -> RecordStream:
    """通过 SSH 在设备执行 agent，返回解析后的记录流。

    on_meta 可选：每条 META 到达时立即回调，供限时实时监控使用；
    最终仍会执行完整的 RecordStream 解析与错误检查。
    """
    remote = build_remote_command(agent_source, params)
    cmd = ssh_command(host, remote, allow_password)
    if verbose:
        log("SSH: {} <{} 字节远程命令>".format(
            " ".join(shlex.quote(c) for c in cmd[:-1]), len(remote)))

    child_env = os.environ.copy()
    if os.environ.get("VBOT_SSH_PASSWORD"):
        child_env["SSHPASS"] = os.environ["VBOT_SSH_PASSWORD"]

    try:
        proc = subprocess.Popen(
            cmd, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
            stderr=subprocess.PIPE, text=True, encoding="utf-8",
            errors="replace", bufsize=1, env=child_env)
    except OSError as exc:
        raise DemoError("ssh", "无法启动 ssh: {}".format(exc),
                        "确认电脑上有 ssh 命令") from exc

    stderr_lines = []

    def pump_stderr():
        for line in proc.stderr:
            stderr_lines.append(line.rstrip("\n"))
            if verbose:
                sys.stderr.write("[device] {}\n".format(line.rstrip("\n")))
                sys.stderr.flush()

    pump = threading.Thread(target=pump_stderr, daemon=True)
    pump.start()

    stdout_lines = []
    deadline = time.monotonic() + timeout
    killed = False
    try:
        for line in proc.stdout:
            stdout_lines.append(line)
            if on_meta is not None and line.startswith(REC_META):
                on_meta(_load_json(line[len(REC_META):], "REC-META"))
            if time.monotonic() > deadline:
                killed = True
                proc.kill()
                break
    except OSError as exc:
        proc.kill()
        proc.wait()
        pump.join(timeout=5)
        for pipe in (proc.stdout, proc.stderr):
            pipe.close()
        raise DemoError("ssh", "读取设备输出失败: {}".format(exc)) from exc
    except BaseException:
        # 回调失败或本地 Ctrl+C 时，不让远端监控进程失去管理。
        proc.kill()
        proc.wait()
        pump.join(timeout=5)
        for pipe in (proc.stdout, proc.stderr):
            pipe.close()
        raise

    try:
        proc.wait(timeout=max(5.0, deadline - time.monotonic()))
    except subprocess.TimeoutExpired:
        killed = True
        proc.kill()
        proc.wait()
    pump.join(timeout=5)
    for pipe in (proc.stdout, proc.stderr):
        try:
            pipe.close()
        except OSError:
            pass

    rc = proc.returncode
    stderr_tail = "\n".join(stderr_lines[-12:])

    if killed:
        raise DemoError("ssh", "等待设备响应超过 {:.0f} 秒".format(timeout),
                        "确认大头已开机且接口在运行；可加大 --timeout")

    # 设备 agent 用 VBOT-REC-ERROR 报告带阶段的失败并以退出码 1 结束。
    # 必须优先采用结构化阶段，否则相机/电量/播报失败会被误报成设备环境问题。
    has_stdout = any(line.strip() for line in stdout_lines)
    if rc != 0 and not has_stdout:
        _raise_for_ssh_failure(rc, stderr_tail, stderr_lines)

    stream = RecordStream(stdout_lines)
    stream.parse()
    if stream.error:
        stage = stream.error.get("stage", "protocol")
        raise DemoError(stage,
                        stream.error.get("message", "设备报告未说明的失败"),
                        stream.error.get("hint", ""))
    if rc != 0:
        _raise_for_ssh_failure(rc, stderr_tail, stderr_lines)
    return stream


def _raise_for_ssh_failure(rc: int, stderr_tail: str, stderr_lines) -> None:
    joined = "\n".join(stderr_lines)
    if "VBOT_ENV_FAIL" in joined:
        which = "ros_setup" if "VBOT_ENV_FAIL ros_setup" in joined else "aorta_overlay"
        raise DemoError(
            "device_env",
            "设备环境加载失败（{}），退出码 {}".format(which, rc),
            "在设备 SSH 终端核对 /opt/vita/ros/humble/setup.bash 与 "
            "/opt/vita/aorta/ros/local_setup.bash 是否存在且可读")
    if "Permission denied" in joined:
        raise DemoError(
            "ssh",
            "SSH 认证被拒绝（公钥未安装或不可用）",
            "在电脑本地终端执行: ssh-copy-id -i ~/.ssh/id_ed25519.pub " + DEFAULT_HOST
            + "  然后输入设备密码；或加 --allow-password 交互输入")
    if "Host key verification failed" in joined or "REMOTE HOST IDENTIFICATION" in joined:
        raise DemoError(
            "ssh",
            "SSH 主机密钥校验失败",
            "先核实设备身份，不要关闭主机密钥检查；确认 IP 未变后再更新 known_hosts")
    if "Connection timed out" in joined or "Connection refused" in joined \
            or "No route to host" in joined or "Operation timed out" in joined:
        raise DemoError(
            "ssh",
            "无法连接设备: {}".format(stderr_tail.strip() or "网络不可达"),
            "确认大头已开机、电脑与设备同网段（有线时电脑为 192.168.126.100）")
    raise DemoError("device_env",
                    "设备侧命令退出码 {}\n{}".format(rc, stderr_tail),
                    "加 --verbose 查看完整设备日志")


# ---------------------------------------------------------------------------
# 本地保存
# ---------------------------------------------------------------------------

def beijing_stamp(now=None) -> str:
    now = now or datetime.now(BEIJING)
    return now.astimezone(BEIJING).strftime("%Y%m%d_%H%M%S")


def save_photo(data: bytes, outdir: str, stamp: str = None) -> str:
    """按北京时间命名保存，同名追加序号。返回绝对路径。

    用 O_EXCL 独占创建，避免并发覆盖；写失败清理半成品。
    """
    stamp = stamp or beijing_stamp()
    try:
        os.makedirs(outdir, exist_ok=True)
    except OSError as exc:
        raise DemoError("save", "无法创建目录 {}: {}".format(outdir, exc),
                        "检查路径拼写与父目录写权限") from exc
    if not os.path.isdir(outdir):
        raise DemoError("save", "{} 已存在但不是目录".format(outdir))

    base = "photo_{}".format(stamp)
    for seq in range(0, 10000):
        name = "{}.jpg".format(base) if seq == 0 else "{}_{}.jpg".format(base, seq)
        path = os.path.join(outdir, name)
        try:
            fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
        except FileExistsError:
            continue
        except OSError as exc:
            raise DemoError("save", "无法创建文件 {}: {}".format(path, exc),
                            "检查目录写权限与磁盘空间") from exc
        try:
            with os.fdopen(fd, "wb") as handle:
                handle.write(data)
                handle.flush()
                os.fsync(handle.fileno())
        except OSError as exc:
            try:
                os.unlink(path)
            except OSError:
                pass
            raise DemoError("save", "写入 {} 失败: {}".format(path, exc),
                            "检查磁盘空间") from exc
        return os.path.abspath(path)

    raise DemoError("save", "同名文件过多（{} 已用尽 10000 个序号）".format(base))


# ---------------------------------------------------------------------------
# 电量数值处理
# ---------------------------------------------------------------------------

_ZH_DIGITS = "零一二三四五六七八九"


def int_to_zh(n: int) -> str:
    """0–100 的中文数字，供 TTS 播报，避免读法歧义。"""
    if n == 100:
        return "一百"
    if n < 10:
        return _ZH_DIGITS[n]
    tens, ones = divmod(n, 10)
    out = ("" if tens == 1 else _ZH_DIGITS[tens]) + "十"
    if ones:
        out += _ZH_DIGITS[ones]
    return out


def parse_soc(meta: dict) -> dict:
    """从设备 META 记录取电量。任何缺失/非法都报错，绝不回落到默认值。"""
    if "soc_percent" not in meta or meta["soc_percent"] is None:
        raise DemoError("battery", "设备返回的消息里没有 soc_percent 字段",
                        "核对 /bms_state 的 Schema 与已安装应用版本")
    try:
        soc = float(meta["soc_percent"])
    except (TypeError, ValueError) as exc:
        raise DemoError("battery",
                        "soc_percent 不是数值: {!r}".format(meta["soc_percent"])) from exc
    if not math.isfinite(soc):
        raise DemoError("battery", "soc_percent 非有限值（{}）".format(soc),
                        "BMS 可能未上报有效数据；不要把它当 0% 使用")
    if not 0.0 <= soc <= 100.0:
        raise DemoError("battery",
                        "soc_percent 超出 0–100 范围（{}）".format(soc),
                        "BMS 数据异常，拒绝播报未经确认的数值")
    pct = int(math.floor(soc + 0.5))  # 常规四舍五入，显示与播报共用同一整数
    return {"raw": soc, "percent": pct, "text": "当前电量百分之" + int_to_zh(pct)}


# ---------------------------------------------------------------------------
# 子命令
# ---------------------------------------------------------------------------

def load_agent_source() -> str:
    here = os.path.dirname(os.path.abspath(__file__))
    path = os.path.join(here, "device", "vbot_device_agent.py")
    try:
        with open(path, "r", encoding="utf-8") as handle:
            return handle.read()
    except OSError as exc:
        raise DemoError("save", "读不到设备端程序 {}: {}".format(path, exc),
                        "确认 device/vbot_device_agent.py 与 vbot_demo.py 在同一项目下") from exc


def cmd_photo(args) -> int:
    agent = load_agent_source()
    params = {
        "VBOT_OP": "photo",
        "VBOT_CHANNEL_ID": args.channel_id,
        "VBOT_WIDTH": args.width,
        "VBOT_HEIGHT": args.height,
        "VBOT_QUALITY": args.quality,
        "VBOT_UNDISTORT": "1" if args.undistort else "0",
        "VBOT_SERVICE_TIMEOUT": args.service_timeout,
    }
    log("请求拍照 channel_id={} 参考尺寸={}x{} quality={}".format(
        args.channel_id, args.width, args.height, args.quality))
    stream = run_on_device(args.host, agent, params, args.timeout,
                           args.allow_password, args.verbose)

    if stream.jpeg is None:
        raise DemoError("camera", "设备没有返回 JPEG 记录",
                        "加 --verbose 查看设备日志；确认 /get_jpeg_images 提供方在运行")

    meta = stream.jpeg_meta or {}
    status = meta.get("status")
    if status != 0:
        raise DemoError(
            "camera",
            "相机响应 status={}（非 SUCCESS）{}".format(
                status, "，message=" + str(meta.get("message")) if meta.get("message") else ""),
            "相机未成功出图；这不是本地保存问题")

    info = validate_jpeg(stream.jpeg)
    resp_w, resp_h = meta.get("width"), meta.get("height")
    if resp_w and resp_h and (resp_w != info["width"] or resp_h != info["height"]):
        raise DemoError(
            "transport",
            "响应尺寸 {}x{} 与 JPEG 实际解码尺寸 {}x{} 不一致".format(
                resp_w, resp_h, info["width"], info["height"]),
            "这是数据一致性问题，需单独排查，不是请求/响应尺寸差异")

    # 请求尺寸与响应尺寸不同是通道选择规则的正常结果，只提示不报错
    if resp_w and resp_h and (resp_w != args.width or resp_h != args.height):
        log("提示: 请求 {}x{}，相机按最接近的已启用通道返回 {}x{}（属正常通道选择）".format(
            args.width, args.height, resp_w, resp_h))

    jpeg_bytes = stream.jpeg
    if info["padding_bytes_stripped"]:
        log("已剥离 EOI 之后的 {} 字节零填充".format(info["padding_bytes_stripped"]))
        jpeg_bytes = strip_eoi_padding(jpeg_bytes)[0]

    path = save_photo(jpeg_bytes, args.output)
    log("相机 status=0，{}x{}，{}，SHA256 校验通过".format(
        info["width"], info["height"], _human(len(jpeg_bytes))))
    print(path)
    return 0


def cmd_battery(args) -> int:
    agent = load_agent_source()
    stream = run_on_device(args.host, agent,
                           {"VBOT_OP": "battery",
                            "VBOT_SAMPLE_TIMEOUT": args.sample_timeout},
                           args.timeout, args.allow_password, args.verbose)
    metas = [m for m in stream.metas if m.get("op") == "battery"]
    if not metas:
        raise DemoError("battery", "设备没有返回电量记录",
                        "确认 /bms_state 有活跃发布者；加 --verbose 查看设备日志")
    soc = parse_soc(metas[-1])
    meta = metas[-1]

    print("电量: {}%".format(soc["percent"]))
    detail = "原始 soc_percent={:.2f}%".format(soc["raw"])
    if meta.get("voltage_mv") is not None:
        detail += "  电压={:.2f} V".format(float(meta["voltage_mv"]) / 1000.0)
    if meta.get("current_ma") is not None:
        detail += "  电流={:+.2f} A".format(float(meta["current_ma"]) / 1000.0)
    if meta.get("charge_state") is not None:
        detail += "  充电状态={}".format(meta["charge_state"])
    print(detail)

    if not args.speak:
        return 0

    print("播报文本: {}".format(soc["text"]))
    sys.stdout.flush()
    log("调用 /speech/set_speak 播报同一数值")
    speak_stream = run_on_device(
        args.host, agent,
        {"VBOT_OP": "speak", "VBOT_SPEAK_TEXT": soc["text"],
         "VBOT_SERVICE_TIMEOUT": args.service_timeout},
        args.timeout, args.allow_password, args.verbose)
    acks = [m for m in speak_stream.metas if m.get("op") == "speak"]
    if not acks:
        raise DemoError("speak", "设备没有返回播报结果", "加 --verbose 查看设备日志")
    ack = acks[-1]
    if ack.get("status") != 0:
        raise DemoError(
            "speak",
            "播报服务返回 status={} error_code={} message={}".format(
                ack.get("status"), ack.get("error_code"), ack.get("message")),
            "确认语音链路在运行、音量未被静音")
    log("播报请求已被接受（status=0）；服务受理不等于扬声器已播完")
    return 0


def format_tag_sample(meta: dict) -> str:
    """把一条 UWB/电池快照格式化为单行；缺失数据绝不显示成 0。"""
    state = meta.get("tag_state")
    position = meta.get("tag_position")
    battery = meta.get("robot_battery")
    try:
        if state is None:
            tag_text = "标签=无数据"
            tag_battery = "标签电量=无数据"
        else:
            tag_text = "标签={}/{}".format(
                state.get("state_name", "UNKNOWN"), state.get("mode_name", "UNKNOWN"))
            tag_battery = ("标签电量=无数据" if state.get("battery_percent") is None
                           else "标签电量={}%{}".format(
                               int(state["battery_percent"]),
                               "" if state.get("stream_fresh") else "(过期)"))
        if position is None:
            position_text = "位置=无数据"
        elif not position.get("usable"):
            position_text = "位置=不可用(非新鲜测距或非 RANGING)"
        else:
            position_text = "位置={:.3f}m 水平{:+.1f}° 俯仰{:+.1f}° 置信度={}".format(
                float(position["distance_m"]), float(position["angle_deg"]),
                float(position["pitch_deg"]), int(position["pos_confidence"]))
        if battery is None:
            battery_text = "狗电量=无数据"
        else:
            soc = parse_soc(battery)
            battery_text = "狗电量={}%{}".format(
                soc["percent"], "" if battery.get("stream_fresh") else "(过期)")
            if battery.get("voltage_mv") is not None:
                battery_text += " {:.2f}V".format(float(battery["voltage_mv"]) / 1000.0)
    except (KeyError, TypeError, ValueError) as exc:
        raise DemoError("tag", "监控记录缺少字段或数值非法: {}".format(exc)) from exc
    return "[{:04d}] {} {} {} {}".format(
        int(meta.get("seq", 0)), tag_text, position_text, tag_battery, battery_text)


def cmd_tag_monitor(args) -> int:
    """限时实时读取 UWB 标签与本体电量；不发送任何控制请求。"""
    agent = load_agent_source()
    summaries = []

    def on_meta(meta):
        if meta.get("op") != "tag_monitor":
            return
        phase = meta.get("phase")
        if args.json:
            print(json.dumps(meta, ensure_ascii=False, allow_nan=False))
            sys.stdout.flush()
        elif phase == "sample":
            print(format_tag_sample(meta))
            sys.stdout.flush()
        elif phase == "started":
            log("开始只读监控 {}s；位置是标签相对狗的距离/角度，不是地图坐标".format(
                meta.get("duration_s")))
        if phase == "summary":
            summaries.append(meta)

    stream = run_on_device(
        args.host, agent,
        {"VBOT_OP": "tag_monitor", "VBOT_MONITOR_DURATION": args.duration,
         "VBOT_MONITOR_RATE": args.rate_hz, "VBOT_STALE_AFTER": args.stale_after},
        args.timeout, args.allow_password, args.verbose, on_meta=on_meta)
    if not summaries:
        summaries = [m for m in stream.metas
                     if m.get("op") == "tag_monitor" and m.get("phase") == "summary"]
    if not summaries:
        raise DemoError("tag", "设备没有返回监控汇总", "加 --verbose 查看设备日志")
    summary = summaries[-1]
    log("监控结束: UWB 状态 {} 条，测距 {} 条，本体电量 {} 条".format(
        summary.get("state_samples", 0), summary.get("ranging_samples", 0),
        summary.get("battery_samples", 0)))
    if not summary.get("ranging_samples"):
        log("观察窗口内未收到 /uwb/data；标签需处于已连接且 RANGING 状态，未收数不等于硬件故障")
    return 0


def cmd_follow(args) -> int:
    """开关 UWB FOLLOWING 模式；服务受理不等于实际跟随已启停。"""
    if not args.confirm_motion:
        raise DemoError(
            "motion", "follow on/off 需要 --confirm-motion",
            "确认目标设备、现场有人监护、区域平整开阔、无其他控制者，并已知 App/机身停止方式")
    if args.state == "off" and args.pre_check:
        raise DemoError("motion", "--pre-check 只用于 follow on", "关闭跟随请直接执行 follow off")
    if args.state == "off" and args.stop_distance != 0.0:
        raise DemoError("motion", "--stop-distance 只用于 follow on",
                        "关闭跟随请使用默认 0.0")
    if args.stop_distance != 0.0 and not 0.3 <= args.stop_distance <= 5.0:
        raise DemoError("motion", "--stop-distance 需为 0.0 或 0.3–5.0 m",
                        "过小的停距会增加碰撞风险")
    agent = load_agent_source()
    stream = run_on_device(
        args.host, agent,
        {"VBOT_OP": "follow", "VBOT_FOLLOW_TARGET": args.state,
         "VBOT_TARGET_STATE": 1 if args.state == "on" else 0,
         "VBOT_MODE": 1,  # ControlFollowing.FOLLOWING；OFF 也保持同一模式域
         "VBOT_PRE_CHECK": "1" if args.pre_check else "0",
         "VBOT_STOP_DISTANCE": args.stop_distance,
         "VBOT_SAMPLE_TIMEOUT": args.sample_timeout,
         "VBOT_SERVICE_TIMEOUT": args.service_timeout},
        args.timeout, args.allow_password, args.verbose)
    acks = [m for m in stream.metas
            if m.get("op") == "follow" and m.get("phase") == "service_reply"]
    if not acks:
        raise DemoError("motion", "设备没有返回跟随服务应答", "结果未知；先查状态，不要盲目重发")
    for meta in stream.metas:
        if meta.get("op") != "follow":
            continue
        if meta.get("phase") == "submitting":
            print("提交跟随 {} req_id={} mode=FOLLOWING(1) pre_check={}".format(
                str(meta.get("target")).upper(), meta.get("req_id"), meta.get("pre_check")))
        elif meta.get("phase") == "service_reply":
            print("服务应答: accepted={} error_code={} message={}".format(
                meta.get("accepted"), meta.get("error_code"), meta.get("message", "")))
        elif meta.get("phase") == "activation_check":
            position = meta.get("latest_position") or {}
            print("ON 后测距检查: ranging_observed={} 推进样本={}".format(
                meta.get("ranging_observed"), meta.get("advancing_range_samples")))
            if position:
                print("  最新相对位置: {:.3f}m 水平{:+.1f}° 俯仰{:+.1f}° 置信度={}".format(
                    float(position["distance_m"]), float(position["angle_deg"]),
                    float(position["pitch_deg"]), int(position["pos_confidence"])))
    ack = acks[-1]
    if not ack.get("accepted"):
        raise DemoError("motion", "跟随服务未受理请求", "查看 error_code/message；不要自动重试")
    if args.pre_check:
        print("预检请求成功返回；未请求正式启动跟随。")
    elif args.state == "on":
        print("跟随 ON 已受理；这不等于实际跟随已开始，请用 App 和现场状态确认。")
        checks = [m for m in stream.metas
                  if m.get("op") == "follow" and m.get("phase") == "activation_check"]
        if not checks or not checks[-1].get("ranging_observed"):
            raise DemoError(
                "motion", "跟随 ON 已受理，但观察窗口内未确认 RANGING 和推进的 UWB 位置",
                "结果未知；不要自动重发或假定已关闭。先用 tag-monitor/App/现场状态核对")
        print("已确认 ON 后 UWB 测距数据路径；这仍不证明实际跟随运动或 App 按钮状态。")
    else:
        print("跟随 OFF 已受理；请确认狗已停止，并用 App 核对模式。程序退出不会替代停止确认。")
    return 0


def cmd_step(args) -> int:
    """相对机身做一次有界小步，结束强制归零。不是持续遥控。"""
    if not args.confirm_motion:
        raise DemoError("motion", "step 需要 --confirm-motion",
                        "确认现场安全、无其他控制者且已知停止方式")
    if not 0.05 <= abs(args.distance) <= 0.5:
        raise DemoError("motion", "step 距离需为 0.05–0.5 m（负值表示后退）")
    if not 0.05 <= args.speed <= 0.2:
        raise DemoError("motion", "step 速度需为 0.05–0.2 m/s")
    agent = load_agent_source()
    stream = run_on_device(
        args.host, agent,
        {"VBOT_OP": "step", "VBOT_STEP_DISTANCE": args.distance,
         "VBOT_STEP_SPEED": args.speed},
        args.timeout, args.allow_password, args.verbose)
    metas = [m for m in stream.metas if m.get("op") == "step"]
    if not metas:
        raise DemoError("motion", "设备没有返回小步执行记录", "结果未知；先查姿态")
    for meta in metas:
        if meta.get("phase") == "started":
            print("小步: {:.3f} m，{:.2f} m/s，预计 {:.2f}s".format(
                meta.get("distance_m"), meta.get("speed_mps"), meta.get("duration_s")))
        elif meta.get("phase") == "stopped":
            print("小步结束并已发送零速度；该命令只证明已下发，实际位移需现场确认。")
    if metas[-1].get("phase") != "stopped":
        raise DemoError("motion", "小步没有正常完成", "结果未知；先查姿态，不要盲目重发")
    return 0


def cmd_posture(args) -> int:
    """只读：当前姿态与状态流新鲜度。不发送控制请求。"""
    agent = load_agent_source()
    stream = run_on_device(args.host, agent,
                           {"VBOT_OP": "posture",
                            "VBOT_SAMPLE_TIMEOUT": args.sample_timeout},
                           args.timeout, args.allow_password, args.verbose)
    metas = [m for m in stream.metas if m.get("op") == "posture"]
    if not metas:
        raise DemoError("motion", "设备没有返回姿态记录", "加 --verbose 查看设备日志")
    latest = metas[-1]["latest"]
    print("姿态: {}  运动状态: {}  当前动作: {}".format(
        latest["posture_name"], latest["motion_name"], latest["current_action"]))
    print("状态快照 stamp_ns={}  样本数={}  不同 header 时间戳={}".format(
        latest["stamp_ns"], metas[-1]["samples"], metas[-1]["distinct_header_ns"]))
    return 0


def cmd_motion(args) -> int:
    """站起 / 趴下 / 安全停止。必须显式 --confirm-motion。"""
    if not args.confirm_motion:
        raise DemoError(
            "motion",
            "运动命令需要 --confirm-motion",
            "确认现场有人监护、周围空间安全、无其他控制者，并已知停止方式后再加该参数")
    op = {"stand": "stand", "lie-down": "lie_down", "safe-stop": "safe_stop"}[args.command]
    agent = load_agent_source()
    log("运动命令 {}（已确认 --confirm-motion）".format(args.command))
    stream = run_on_device(args.host, agent,
                           {"VBOT_OP": op,
                            "VBOT_MOTION_TIMEOUT": args.motion_timeout,
                            "VBOT_SERVICE_TIMEOUT": args.service_timeout},
                           args.timeout, args.allow_password, args.verbose)
    metas = [m for m in stream.metas if m.get("op") == op]
    if not metas:
        raise DemoError("motion", "设备没有返回运动过程记录", "加 --verbose 查看设备日志")
    for meta in metas:
        phase = meta.get("phase")
        if phase == "submitting":
            print("提交 req_id={}".format(meta.get("req_id")))
        elif phase == "service_reply":
            print("服务受理: {}  error_code={}  {}".format(
                meta.get("accepted"), meta.get("error_code"), meta.get("message", "")))
        elif phase == "execute_terminal":
            print("EXECUTE 终态: status={} reason={}".format(
                meta.get("task_status"), meta.get("reason", "")))
        elif phase == "terminal":
            print("终态: terminal_status={} error_code={} reason={}".format(
                meta.get("terminal_status"), meta.get("error_code"), meta.get("reason", "")))
        elif phase == "observed":
            latest = meta.get("latest") or {}
            print("观察到站姿: {}（连续 {} 个推进样本，仅观察）".format(
                meta.get("target_state_observed"), meta.get("consecutive_matching")))
            if latest:
                print("  姿态={} 运动={} 动作={}".format(
                    latest.get("posture_name"), latest.get("motion_name"),
                    latest.get("current_action")))
    last = metas[-1]
    if op == "stand":
        print("注意: 控制器在程序退出后仍持续运行；实际稳定性需现场确认。")
        print("停止方式: python vbot_demo.py lie-down --confirm-motion")
    return 0


def cmd_wake(args) -> int:
    """退出低功耗模式。站起前若处于 POWER_SAVING 需要先执行本命令。"""
    if not args.confirm_motion:
        raise DemoError("motion", "wake 需要 --confirm-motion",
                        "退出低功耗会恢复控制循环与电机通信，确认现场安全后再加该参数")
    agent = load_agent_source()
    stream = run_on_device(args.host, agent,
                           {"VBOT_OP": "wake",
                            "VBOT_SERVICE_TIMEOUT": args.service_timeout},
                           args.timeout, args.allow_password, args.verbose)
    metas = [m for m in stream.metas if m.get("op") == "wake"]
    for meta in metas:
        if meta.get("phase") == "service_reply":
            print("退出低功耗服务: success={} {}".format(
                meta.get("success"), meta.get("message", "")))
        elif meta.get("phase") == "state":
            print("状态机: {}  路径={}  in_power_saving={}".format(
                meta.get("state_name"), meta.get("active_state_path"),
                meta.get("in_power_saving")))
    return 0


def cmd_selftest(args) -> int:
    """用本地 JPEG 验证传输+校验+保存全链路，不连接设备、不触发拍照。"""
    try:
        with open(args.jpeg, "rb") as handle:
            original = handle.read()
    except OSError as exc:
        raise DemoError("save", "读不到本地 JPEG {}: {}".format(args.jpeg, exc)) from exc

    info = validate_jpeg(original)
    log("本地 JPEG 校验通过: {}x{} {}".format(
        info["width"], info["height"], _human(len(original))))

    # 构造与设备侧完全一致的记录流（含 EOI 后零填充），走同一套解析代码
    padded = original + b"\x00" * args.padding
    digest = hashlib.sha256(padded).hexdigest()
    begin = {"index": 0, "status": 0, "width": info["width"],
             "height": info["height"], "nbytes": len(padded), "sha256": digest}
    b64 = base64.b64encode(padded).decode("ascii")
    lines = [JPEG_BEGIN + json.dumps(begin, ensure_ascii=False) + "\n"]
    lines += [b64[i:i + 76] + "\n" for i in range(0, len(b64), 76)]
    lines += [JPEG_END + json.dumps({"index": 0, "nbytes": len(padded),
                                     "sha256": digest}) + "\n"]
    lines += [REC_META + json.dumps({"op": "photo", "ok": True}) + "\n"]

    stream = RecordStream(lines)
    stream.parse()
    if stream.jpeg != padded:
        raise DemoError("transport", "自测失败：往返数据不一致")
    log("记录解析 + Base64 + SHA256 往返一致（含 {} 字节零填充）".format(args.padding))

    got = validate_jpeg(stream.jpeg)
    clean = strip_eoi_padding(stream.jpeg)[0]
    path = save_photo(clean, args.output)
    with open(path, "rb") as handle:
        if handle.read() != clean:
            raise DemoError("save", "自测失败：落盘内容与源数据不一致")
    log("落盘回读一致，零填充已剥离 {} 字节".format(got["padding_bytes_stripped"]))
    print(path)
    return 0


def cmd_doctor(args) -> int:
    """只读核对：版本、路由发现、消息类型、电量样本。不拍照、不播报。"""
    agent = load_agent_source()
    stream = run_on_device(args.host, agent, {"VBOT_OP": "doctor"},
                           args.timeout, args.allow_password, args.verbose)
    for meta in stream.metas:
        print(json.dumps(meta, ensure_ascii=False, indent=2))
    return 0


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="vbot_demo.py",
        description="在电脑本地终端使用 VBOT EDU 拍照、电量、UWB 监控与运动控制命令。",
        epilog="所有命令都在电脑本地终端执行；若当前在大头 SSH 终端，先输入 exit 回到电脑。",
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default=os.environ.get("VBOT_HOST", DEFAULT_HOST),
                        help="设备 SSH 地址（默认 %(default)s，可用 VBOT_HOST 覆盖）")
    parser.add_argument("--timeout", type=float, default=60.0,
                        help="整次 SSH 操作上限秒数（默认 %(default)s）")
    parser.add_argument("--allow-password", action="store_true",
                        help="允许 ssh 交互输入密码（默认要求公钥免密）")
    parser.add_argument("--verbose", action="store_true",
                        help="把设备 stderr 日志转发到本地 stderr")
    sub = parser.add_subparsers(dest="command", required=True)

    p = sub.add_parser("photo", help="拍一张照片并保存到电脑")
    p.add_argument("--output", default="./photos", help="保存目录（默认 %(default)s）")
    p.add_argument("--channel-id", type=int, default=0, help="相机通道 ID（默认 %(default)s）")
    p.add_argument("--width", type=int, default=1920,
                   help="参考宽度，相机选最接近的已启用通道（默认 %(default)s）")
    p.add_argument("--height", type=int, default=1080, help="参考高度（默认 %(default)s）")
    p.add_argument("--quality", type=int, default=90, help="JPEG 质量 0-100（默认 %(default)s）")
    p.add_argument("--undistort", action="store_true", help="请求编码前经 GDC 去畸变")
    p.add_argument("--service-timeout", type=float, default=8.0,
                   help="设备侧服务等待秒数（默认 %(default)s）")
    p.set_defaults(func=cmd_photo)

    b = sub.add_parser("battery", help="读取并显示电量，可选播报")
    b.add_argument("--speak", action="store_true", help="让大头用扬声器播报同一数值")
    b.add_argument("--sample-timeout", type=float, default=10.0,
                   help="等待一帧 /bms_state 的秒数（默认 %(default)s）")
    b.add_argument("--service-timeout", type=float, default=5.0,
                   help="播报服务等待秒数（默认 %(default)s）")
    b.set_defaults(func=cmd_battery)

    tm = sub.add_parser("tag-monitor", help="限时实时监控 UWB 标签位置/电量与狗电量（只读）")
    tm.add_argument("--duration", type=float, default=10.0,
                    help="监控时长秒数，0.5–300（默认 %(default)s）")
    tm.add_argument("--rate-hz", type=float, default=5.0,
                    help="快照输出频率，0.5–20 Hz（默认 %(default)s）")
    tm.add_argument("--stale-after", type=float, default=1.0,
                    help="UWB 测距超过多少秒未更新视为过期（默认 %(default)s）")
    tm.add_argument("--json", action="store_true", help="逐行输出完整 JSON，而不是人类可读文本")
    tm.set_defaults(func=cmd_tag_monitor)

    f = sub.add_parser("follow", help="开关 UWB 标签 FOLLOWING 模式（会运动，需确认）")
    f.add_argument("state", choices=("on", "off"), help="开启或关闭 FOLLOWING=1")
    f.add_argument("--confirm-motion", action="store_true",
                   help="确认目标设备、现场监护、安全区域、无其他控制者及停止方式")
    f.add_argument("--pre-check", action="store_true",
                   help="仅用于 on：只执行准备/检查阶段，不请求正式启动")
    f.add_argument("--stop-distance", type=float, default=0.0,
                   help="仅用于 on：覆盖到达/跟停止距离，0=设备默认，否则 0.3–5.0 m")
    f.add_argument("--sample-timeout", type=float, default=6.0,
                   help="ON 前等待 UWB 状态与推进测距的秒数（默认 %(default)s）")
    f.add_argument("--service-timeout", type=float, default=5.0,
                   help="跟随服务调用等待秒数（默认 %(default)s）")
    f.set_defaults(func=cmd_follow)

    d = sub.add_parser("doctor", help="只读核对版本/路由/类型/电量，不拍照不播报")
    d.set_defaults(func=cmd_doctor)

    st = sub.add_parser("step", help="受控前进/后退一小步并强制归零，需 --confirm-motion")
    st.add_argument("distance", type=float,
                    help="相对机身位移米数，0.05–0.5；负值表示后退")
    st.add_argument("--speed", type=float, default=0.1,
                    help="速度 0.05–0.2 m/s（默认 %(default)s）")
    st.add_argument("--confirm-motion", action="store_true",
                    help="确认现场安全、无其他控制者并已知停止方式")
    st.set_defaults(func=cmd_step)

    po = sub.add_parser("posture", help="只读查看当前姿态与状态流新鲜度")
    po.add_argument("--sample-timeout", type=float, default=8.0,
                    help="等待状态流推进的秒数（默认 %(default)s）")
    po.set_defaults(func=cmd_posture)

    for name, helptext in (
            ("stand", "站起（MANUAL 模式）。会承重运动，需 --confirm-motion"),
            ("lie-down", "趴下（SAFE_LAYDOWN_SEQUENCE）。需 --confirm-motion"),
            ("safe-stop", "安全停止序列（SAFE_STOP_SEQUENCE）。需 --confirm-motion；不是紧急停机")):
        mp = sub.add_parser(name, help=helptext)
        mp.add_argument("--confirm-motion", action="store_true",
                        help="确认现场有人监护、空间安全、无其他控制者、已知停止方式")
        mp.add_argument("--motion-timeout", type=float, default=25.0,
                        help="等待终态与姿态观察的总秒数（默认 %(default)s）")
        mp.add_argument("--service-timeout", type=float, default=5.0,
                        help="服务调用等待秒数（默认 %(default)s）")
        mp.set_defaults(func=cmd_motion)

    wk = sub.add_parser("wake", help="退出低功耗模式（站起前置）。需 --confirm-motion")
    wk.add_argument("--confirm-motion", action="store_true",
                    help="确认现场安全；退出低功耗会恢复电机通信")
    wk.add_argument("--service-timeout", type=float, default=5.0,
                    help="服务调用等待秒数（默认 %(default)s）")
    wk.set_defaults(func=cmd_wake)

    s = sub.add_parser("selftest", help="用本地 JPEG 验证传输与保存，不连接设备")
    s.add_argument("--jpeg", required=True, help="本地 JPEG 文件路径")
    s.add_argument("--output", default="./photos", help="保存目录（默认 %(default)s）")
    s.add_argument("--padding", type=int, default=64,
                   help="在 EOI 后附加的零填充字节数，用于验证兼容性（默认 %(default)s）")
    s.set_defaults(func=cmd_selftest)
    return parser


def main(argv=None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if getattr(args, "quality", None) is not None and not 0 <= args.quality <= 100:
        parser.error("--quality 需在 0-100 之间")
    if args.command == "tag-monitor":
        if not 0.5 <= args.duration <= 300.0:
            parser.error("--duration 需在 0.5–300 秒之间")
        if not 0.5 <= args.rate_hz <= 20.0:
            parser.error("--rate-hz 需在 0.5–20 之间")
        if not 0.2 <= args.stale_after <= 30.0:
            parser.error("--stale-after 需在 0.2–30 秒之间")
        if args.timeout < args.duration + 15.0:
            parser.error("tag-monitor 需要全局 --timeout 至少为 --duration + 15 秒")
    try:
        return args.func(args)
    except DemoError as exc:
        sys.stderr.write(exc.report() + "\n")
        return 1
    except KeyboardInterrupt:
        sys.stderr.write("已中断\n")
        return 130


if __name__ == "__main__":
    raise SystemExit(main())