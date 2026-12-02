"""JPEG 完整性与本地保存（纯函数，离线可测）。

移植自 ``vbot-quickstart/vbot_demo.py`` 中已实机验证的实现（``strip_eoi_padding`` /
``validate_jpeg`` / ``save_photo``），保留同样的校验顺序与错误语义：

1. 去掉 EOI 之后的零填充（只剥 0x00，不猜非零垃圾）；
2. SOI/EOI 检查；
3. 标记段长度自洽 + SOF 尺寸；
4. 本地保存用 ``O_EXCL``，绝不覆盖已有照片。

相机通道的 Base64/长度/SHA256 校验不在这里，见 :mod:`vbotkit.protocol` 的帧上限
与后续 ``camera.photo`` 能力的响应契约。
"""

from __future__ import annotations

import os
from datetime import datetime, timedelta, timezone
from typing import Dict, Optional, Tuple

from .errors import Code, Stage, VbotError

#: 单张照片上限，防止异常流撑爆内存。
MAX_JPEG_BYTES = 32 * 1024 * 1024

#: 没有长度字段的独立标记。
_STANDALONE = set(range(0xD0, 0xDA)) | {0x01, 0xD8, 0xD9}

#: SOF 标记（含 C0–CF 的常见变体，排除 DHT/JPG/DAC：C4/C8/CC）。
_SOF_MARKERS = {
    0xC0,
    0xC1,
    0xC2,
    0xC3,
    0xC5,
    0xC6,
    0xC7,
    0xC9,
    0xCA,
    0xCB,
    0xCD,
    0xCE,
    0xCF,
}

#: 北京时间（照片命名用，和 quickstart 保持一致）。
BEIJING = timezone(timedelta(hours=8))


def _fail(message: str, hint: Optional[str] = None) -> VbotError:
    return VbotError(Code.PROTOCOL_ERROR, message, stage=Stage.TRANSPORT, hint=hint)


def strip_eoi_padding(data: bytes) -> Tuple[bytes, int]:
    """去掉 FFD9 之后的零填充，返回 ``(清理后的数据, 被去掉的字节数)``。"""
    end = len(data)
    while end > 0 and data[end - 1] == 0x00:
        end -= 1
    return data[:end], len(data) - end


def validate_jpeg(data: bytes) -> Dict[str, object]:
    """校验 JPEG 完整性并返回实际尺寸。

    失败抛 ``VbotError(PROTOCOL_ERROR, stage=TRANSPORT)``；允许 EOI 之后有零填充。
    """
    if not data:
        raise _fail("JPEG 数据为空（0 字节）")

    clean, padding = strip_eoi_padding(data)

    if len(clean) < 4:
        raise _fail("JPEG 太短（{} 字节），无法容纳 SOI/EOI".format(len(clean)))
    if clean[:2] != b"\xff\xd8":
        raise _fail(
            "JPEG 开头不是 SOI(FFD8)，实际为 {}".format(clean[:4].hex()),
            "照片在传输中被污染或截断，不是相机尺寸问题",
        )
    if clean[-2:] != b"\xff\xd9":
        raise _fail(
            "JPEG 结尾不是 EOI(FFD9)，实际尾部为 {}（已剥离 {} 字节零填充）".format(
                clean[-4:].hex(), padding
            ),
            "照片被截断；请重试，若反复出现请检查 SSH 链路质量",
        )

    pos = 2
    width = height = None
    sof_marker = None
    while pos < len(clean) - 2:
        if clean[pos] != 0xFF:
            raise _fail(
                "JPEG 标记结构在偏移 {} 处损坏（期望 0xFF，得到 0x{:02X}）".format(
                    pos, clean[pos]
                )
            )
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
            raise _fail("JPEG 在标记 FF{:02X} 的长度字段处截断".format(marker))
        seg_len = int.from_bytes(clean[pos : pos + 2], "big")
        if seg_len < 2:
            raise _fail("JPEG 标记 FF{:02X} 段长度非法（{}）".format(marker, seg_len))
        if pos + seg_len > len(clean):
            raise _fail(
                "JPEG 标记 FF{:02X} 段越过文件尾（需 {} 字节，剩 {} 字节）".format(
                    marker, seg_len, len(clean) - pos
                )
            )
        if marker in _SOF_MARKERS and seg_len >= 7:
            height = int.from_bytes(clean[pos + 3 : pos + 5], "big")
            width = int.from_bytes(clean[pos + 5 : pos + 7], "big")
            sof_marker = marker
        if marker == 0xDA:  # SOS：之后是熵编码数据
            break
        pos += seg_len

    if width is None or height is None:
        raise _fail("JPEG 中未找到 SOF 段，无法确认图像尺寸（数据可能不完整）")
    if width == 0 or height == 0:
        raise _fail("JPEG SOF 报告尺寸为 {}x{}".format(width, height))
    if len(data) > MAX_JPEG_BYTES:
        raise _fail(
            "JPEG 超过 {} MiB 上限".format(MAX_JPEG_BYTES // (1024 * 1024)),
            "确认相机通道尺寸，或改用图传流而不是单帧抓拍",
        )

    return {
        "width": width,
        "height": height,
        "sof_marker": "FF{:02X}".format(sof_marker),
        "bytes_raw": len(data),
        "bytes_jpeg": len(clean),
        "padding_bytes_stripped": padding,
    }


def beijing_stamp(now: Optional[datetime] = None) -> str:
    now = now or datetime.now(BEIJING)
    return now.astimezone(BEIJING).strftime("%Y%m%d_%H%M%S")


def save_photo(data: bytes, outdir: str, stamp: Optional[str] = None) -> str:
    """按北京时间命名保存，同名追加序号；返回绝对路径。

    用 ``O_EXCL`` 独占创建，绝不覆盖已有照片；写失败清理半成品。
    """
    stamp = stamp or beijing_stamp()
    try:
        os.makedirs(outdir, exist_ok=True)
    except (FileExistsError, NotADirectoryError):
        raise VbotError(
            Code.LOCAL_IO_ERROR,
            "{} 已存在但不是目录".format(outdir),
            stage=Stage.LOCAL,
            hint="换一个输出目录；已有同名文件不能被当作照片目录",
        )
    except OSError as exc:
        raise VbotError(
            Code.LOCAL_IO_ERROR,
            "无法创建目录 {}: {}".format(outdir, exc),
            stage=Stage.LOCAL,
            hint="检查路径拼写与父目录写权限",
        )
    if not os.path.isdir(outdir):
        raise VbotError(
            Code.LOCAL_IO_ERROR,
            "{} 已存在但不是目录".format(outdir),
            stage=Stage.LOCAL,
        )

    base = "photo_{}".format(stamp)
    for seq in range(0, 10000):
        name = "{}.jpg".format(base) if seq == 0 else "{}_{}.jpg".format(base, seq)
        path = os.path.join(outdir, name)
        try:
            fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
        except FileExistsError:
            continue
        except OSError as exc:
            raise VbotError(
                Code.LOCAL_IO_ERROR,
                "无法创建文件 {}: {}".format(path, exc),
                stage=Stage.LOCAL,
                hint="检查目录写权限与磁盘空间",
            )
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
            raise VbotError(
                Code.LOCAL_IO_ERROR,
                "写入 {} 失败: {}".format(path, exc),
                stage=Stage.LOCAL,
                hint="检查磁盘空间",
            )
        return os.path.abspath(path)

    raise VbotError(
        Code.LOCAL_IO_ERROR,
        "同名文件过多（{} 已用尽 10000 个序号）".format(base),
        stage=Stage.LOCAL,
    )
