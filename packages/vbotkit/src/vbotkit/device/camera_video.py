"""设备端相机视频：H.265 帧元数据（L1）与帧流（L2）。

上游路由（`schemas/ros2/routes.json`，类型 `foxglove_msgs/msg/CompressedVideo`，
best_effort / volatile / keep_last / depth 1）：

- ``/image_left_raw/h265``、``/image_left_raw/h265_half``、``/image_left_raw/h265_quarter``
- ``/image_right_raw/h265``、``_half``、``_quarter``
- ``/image_left_raw/h265_undistort``（仅左侧）

本模块**不解码** H.265：只把 `data` 原样交给电脑端落盘，解码交给调用方
（ffmpeg/VLC/浏览器）。这是有意的边界——标准库没有解码器，硬解或移植解码器
都属于另一个量级的工程。

``frames`` 是"尽力流"：设备端每次 `wait_sample` 取最新一帧，处理不过来时会丢帧，
`meta.dropped_hint` 只表达这一事实，不假装是完整视频。电脑端应把帧数和时长写进
sidecar，方便判断实际帧率。
"""

from __future__ import annotations

import base64
import math
from typing import Any, Dict, Iterator, Optional

from ..errors import Code, Stage, VbotError

VIDEO_QUALITY_SUFFIX = {"full": "", "half": "_half", "quarter": "_quarter"}

VIDEO_SIDES = ("left", "right")

VIDEO_ROUTES = {
    (side, quality): {
        "name": "/image_{}_raw/h265{}".format(side, suffix),
        "type": "foxglove_msgs/msg/CompressedVideo",
        "qos": {
            "reliability": "best_effort",
            "durability": "volatile",
            "history": "keep_last",
            "depth": 1,
        },
    }
    for side in VIDEO_SIDES
    for quality, suffix in VIDEO_QUALITY_SUFFIX.items()
}

#: 左目去畸变通道（额外可选，不属于左/右对称的 6 条）。
UNDISTORT_ROUTE = {
    "name": "/image_left_raw/h265_undistort",
    "type": "foxglove_msgs/msg/CompressedVideo",
    "qos": {"reliability": "best_effort", "durability": "volatile", "history": "keep_last", "depth": 1},
}

DEFAULT_TIMEOUT_MS = 5000
MAX_TIMEOUT_MS = 60000


def _arg_int(args: Optional[Dict[str, Any]], name: str, default: int) -> int:
    raw = (args or {}).get(name, default)
    if isinstance(raw, bool) or not isinstance(raw, (int, float)):
        raise VbotError(Code.BAD_REQUEST, "{} 必须是整数".format(name), stage=Stage.CAPABILITY)
    value = int(raw)
    if not 1 <= value <= 10_000_000:
        raise VbotError(Code.BAD_REQUEST, "{} 超出范围".format(name), stage=Stage.CAPABILITY)
    return value


def resolve_route(args: Optional[Dict[str, Any]]) -> Dict[str, Any]:
    """把 channel/quality 解析成路由；非法组合直接报错，不静默回退。"""
    args = args or {}
    channel = args.get("channel", "left")
    quality = args.get("quality", "quarter")
    if channel == "left_undistort":
        return dict(UNDISTORT_ROUTE)
    if channel not in VIDEO_SIDES:
        raise VbotError(
            Code.BAD_REQUEST,
            "channel 必须是 left/right/left_undistort，收到 {!r}".format(channel),
            stage=Stage.CAPABILITY,
        )
    if quality not in VIDEO_QUALITY_SUFFIX:
        raise VbotError(
            Code.BAD_REQUEST,
            "quality 必须是 full/half/quarter，收到 {!r}".format(quality),
            stage=Stage.CAPABILITY,
        )
    return dict(VIDEO_ROUTES[(channel, quality)])


def _timeout_seconds(timeout_ms: int) -> float:
    if not 100 <= timeout_ms <= MAX_TIMEOUT_MS:
        raise VbotError(
            Code.BAD_REQUEST,
            "timeout_ms 必须在 100..{}".format(MAX_TIMEOUT_MS),
            stage=Stage.CAPABILITY,
        )
    return timeout_ms / 1000.0


def _sample(ros: Any, route: Dict[str, Any], timeout_s: float) -> Dict[str, Any]:
    if ros is None:
        raise VbotError(Code.RCLPY_UNAVAILABLE, "相机视频需要设备端 rclpy", stage=Stage.DEVICE_ENV)
    result = ros.wait_sample(route["name"], route["type"], route["qos"], timeout_s)
    if not isinstance(result, dict) or "sample" not in result:
        raise VbotError(Code.PROTOCOL_ERROR, "ros.wait_sample 返回缺 sample", stage=Stage.PROTOCOL)
    return result


def sample_payload(sample: Dict[str, Any]) -> bytes:
    """从 wait_sample 的 sample 里取出原始 H.265 字节（ros.to_jsonable 给的是 bytes_b64）。"""
    data = sample.get("data")
    if isinstance(data, dict):
        encoded = data.get("bytes_b64")
        if isinstance(encoded, str):
            try:
                return base64.b64decode(encoded)
            except Exception as exc:
                raise VbotError(Code.PROTOCOL_ERROR, "帧数据 base64 非法：{}".format(exc), stage=Stage.PROTOCOL)
        raise VbotError(Code.PROTOCOL_ERROR, "帧数据缺 bytes_b64", stage=Stage.PROTOCOL)
    if isinstance(data, (bytes, bytearray)):
        return bytes(data)
    raise VbotError(Code.PROTOCOL_ERROR, "帧数据格式不符合 CompressedVideo.data", stage=Stage.PROTOCOL)


def _stamp_ns(sample: Dict[str, Any]) -> Optional[int]:
    header = sample.get("aorta_header") or sample.get("header") or {}
    if not isinstance(header, dict):
        return None
    stamp = header.get("stamp") or {}
    if not isinstance(stamp, dict):
        return None
    sec = stamp.get("sec", stamp.get("secs"))
    nsec = stamp.get("nanosec", stamp.get("nsecs", 0))
    if isinstance(sec, bool) or not isinstance(sec, (int, float)):
        return None
    return int(sec) * 1_000_000_000 + int(nsec or 0)


def _timestamp_ns(sample: Dict[str, Any]) -> Optional[int]:
    """CompressedVideo.timestamp 是 builtin_interfaces/Time（sec/nanosec）。"""
    stamp = sample.get("timestamp")
    if not isinstance(stamp, dict):
        return None
    sec = stamp.get("sec", stamp.get("secs"))
    if isinstance(sec, bool) or not isinstance(sec, (int, float)):
        return None
    nsec = stamp.get("nanosec", stamp.get("nsecs", 0))
    return int(sec) * 1_000_000_000 + int(nsec or 0)


def frame_meta(ros: Any, args: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """等一帧并只返回元数据（不含画面字节）：L1，用于确认相机通道是否在出帧。"""
    args = args or {}
    route = resolve_route(args)
    timeout_s = _timeout_seconds(int(args.get("timeout_ms", DEFAULT_TIMEOUT_MS)))
    result = _sample(ros, route, timeout_s)
    sample = result["sample"]
    data = sample_payload(sample)
    if not data:
        raise VbotError(Code.PROTOCOL_ERROR, "收到空帧：CompressedVideo.data 长度为 0", stage=Stage.PROTOCOL)
    return {
        "frame": {
            "route": route["name"],
            "format": sample.get("format"),
            "frame_id": sample.get("frame_id"),
            "bytes_len": len(data),
            "timestamp_ns": _timestamp_ns(sample),
            "header_stamp_ns": _stamp_ns(sample),
            "age_ms": result.get("age_ms"),
            "notes": ["只读元数据，未取画面；video_frames 才会传输帧数据"],
        }
    }


def frames(ros: Any, args: Optional[Dict[str, Any]], stop: Any) -> Iterator[Dict[str, Any]]:
    """尽力帧流：每次取最新一帧，丢帧不补齐。"""
    args = args or {}
    route = resolve_route(args)
    timeout_ms = int(args.get("timeout_ms", 1000))
    timeout_s = _timeout_seconds(timeout_ms)
    max_frames = _arg_int(args, "max_frames", 3000)
    last_seq = 0
    last_ts = None
    sent = 0
    duplicates = 0
    while not stop.is_set() and sent < max_frames:
        try:
            if hasattr(ros, "wait_fresh_sample"):
                sample, age, last_seq = ros.wait_fresh_sample(
                    route["name"], route["type"], route["qos"], timeout_s, last_seq
                )
                result = {"sample": sample, "age_ms": int(age * 1000)}
            else:  # 假后端（离线测试）没有新鲜度接口
                result = _sample(ros, route, timeout_s)
        except VbotError:
            if stop.is_set():
                return
            raise
        sample = result["sample"]
        ts = _timestamp_ns(sample)
        if ts is not None and ts == last_ts:
            # 桥接层可能反复重发同一帧（静止画面/缓存），只按时间戳推进计新帧。
            duplicates += 1
            continue
        last_ts = ts
        payload = sample_payload(sample)
        if not payload:
            continue
        sent += 1
        yield {
            "kind": "video",
            "data": payload,
            "meta": {
                "index": sent,
                "route": route["name"],
                "format": sample.get("format"),
                "frame_id": sample.get("frame_id"),
                "bytes_len": len(payload),
                "timestamp_ns": ts,
                "age_ms": result.get("age_ms"),
                "best_effort": True,
                "duplicates_skipped": duplicates,
            },
        }
