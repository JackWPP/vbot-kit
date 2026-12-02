"""电脑端相机结果处理（纯函数，离线可测）。

设备端只返回"相机说了什么"：base64 载荷、响应尺寸、SHA256。是否可信、尺寸是否
自洽、JPEG 是否完整，必须在电脑端再验一遍——这是 quickstart 的既定契约
（响应尺寸与请求不同可以正常，响应尺寸与 JPEG 实际解码尺寸不同才是错误）。
"""

from __future__ import annotations

import base64
import binascii
import hashlib
from typing import Any, Dict

from .errors import Code, Stage, VbotError
from .imaging import validate_jpeg


def decode_photo_result(result: Dict[str, Any]) -> Dict[str, Any]:
    """解码并校验 ``camera.photo`` 的结果，返回 ``{data, info, photo}``。

    校验顺序：载荷存在 → base64 合法 → SHA256 一致 → JPEG 结构完整 →
    响应尺寸与 JPEG 实际尺寸一致。
    """
    if not isinstance(result, dict):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "camera.photo 结果不是对象",
            stage=Stage.PROTOCOL,
        )
    photo = result.get("photo")
    if not isinstance(photo, dict):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "camera.photo 结果缺少 photo 字段",
            stage=Stage.PROTOCOL,
        )

    encoded = photo.get("bytes_b64")
    if not encoded or not isinstance(encoded, str):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "camera.photo 结果没有 bytes_b64 载荷",
            stage=Stage.TRANSPORT,
            hint="设备端返回空照片；先看 Agent 日志，不要把它当成传输问题",
        )
    try:
        data = base64.b64decode(encoded.encode("ascii"), validate=True)
    except (binascii.Error, ValueError) as exc:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "照片载荷不是合法 base64：{}".format(exc),
            stage=Stage.TRANSPORT,
        )

    declared_size = photo.get("bytes")
    if isinstance(declared_size, int) and declared_size != len(data):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "照片长度不一致：声明 {} 字节，实际 {} 字节".format(declared_size, len(data)),
            stage=Stage.TRANSPORT,
            hint="帧可能在传输中被截断；重试一次，反复出现就检查链路",
        )

    declared_sha = photo.get("sha256")
    actual_sha = hashlib.sha256(data).hexdigest()
    if not declared_sha:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "照片缺少设备端 SHA256，无法做完整性校验",
            stage=Stage.TRANSPORT,
        )
    if declared_sha.lower() != actual_sha:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "照片 SHA256 不一致：设备端 {}，电脑端 {}".format(declared_sha, actual_sha),
            stage=Stage.TRANSPORT,
            hint="载荷在传输中被破坏；不要保存这张照片",
        )

    info = validate_jpeg(data)

    declared_width = photo.get("width")
    declared_height = photo.get("height")
    if (declared_width, declared_height) != (info["width"], info["height"]):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "响应尺寸 {}x{} 与 JPEG 实际尺寸 {}x{} 不一致".format(
                declared_width, declared_height, info["width"], info["height"]
            ),
            stage=Stage.PROTOCOL,
            hint="响应头与图像数据不匹配；这张照片不可信",
        )

    return {"data": data, "info": info, "photo": photo}


def describe_photo(result: Dict[str, Any]) -> Dict[str, Any]:
    """把结果整理成适合 JSON 输出的摘要（不含原始载荷）。"""
    decoded = decode_photo_result(result)
    info = decoded["info"]
    photo = decoded["photo"]
    return {
        "width": info["width"],
        "height": info["height"],
        "bytes": len(decoded["data"]),
        "sha256": hashlib.sha256(decoded["data"]).hexdigest(),
        "sof_marker": info["sof_marker"],
        "padding_bytes_stripped": info["padding_bytes_stripped"],
        "request": photo.get("request"),
    }
