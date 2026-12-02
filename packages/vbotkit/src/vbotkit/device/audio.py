"""设备端只读语音能力：ASR 文本与语音事件。

两条都是订阅（L1 只读），不发控制。缺失样本必须报超时，不能返回空文本冒充
"没说话"：``/speech/asr_result`` 每帧都是非空文本，没收到就是没收到。

字段来源：
- ``aorta_msgs/msg/AsrResult``：``text: string``、``provider: uint8``
  （``aorta.topic.speech.AsrProvider`` = UNKNOWN 0 / BODY 1 / TAG 2）。
- ``aorta_msgs/msg/VoiceEvent``：``payload_type: uint8``（0..19，唤醒词/ASR/命令词/
  TTS 起止/打断等）、``provider_id``、``session_id``、``generation``。
"""

from __future__ import annotations

import math
from typing import Any, Dict, Optional

from ..errors import Code, Stage, VbotError

ROUTE_ASR = {
    "name": "/speech/asr_result",
    "type": "aorta_msgs/msg/AsrResult",
    "qos": {
        "reliability": "reliable",
        "durability": "volatile",
        "history": "keep_last",
        "depth": 10,
    },
}

ROUTE_VOICE_EVENT = {
    "name": "/voice/event",
    "type": "aorta_msgs/msg/VoiceEvent",
    "qos": {
        "reliability": "reliable",
        "durability": "volatile",
        "history": "keep_last",
        "depth": 10,
    },
}

ASR_PROVIDER_NAMES = {0: "UNKNOWN", 1: "BODY", 2: "TAG"}

VOICE_EVENT_TYPES = {
    0: "NONE",
    1: "WAKE_UP",
    2: "ASR",
    3: "COMMAND_WORD",
    4: "TTS_START",
    5: "TTS_END",
    6: "INTERRUPT",
    7: "VOICE_STATE",
    8: "ASR_ERROR",
    9: "MODE_STATE",
    10: "MODE_GATE_MODE",
    11: "MODE_GATE_SWITCH_SET",
    12: "TTS_DATA_COMPLETE",
    13: "TTS_PLAYBACK_COMPLETE",
    14: "TTS_AUDIO_TIMEOUT",
    15: "MACHINE_LANGUAGE",
    16: "ONESHOT_SIGNAL",
    17: "SYSTEM_VOLUME_STATE",
    18: "SPEECH_CAPTURE_END",
    19: "VAD",
}

DEFAULT_TIMEOUT_MS = 5000
MAX_TIMEOUT_MS = 60000


def _timeout_seconds(args: Optional[Dict[str, Any]]) -> float:
    raw = (args or {}).get("timeout_ms", DEFAULT_TIMEOUT_MS)
    if isinstance(raw, bool) or not isinstance(raw, (int, float)):
        raise VbotError(Code.BAD_REQUEST, "timeout_ms 必须是数字", stage=Stage.CAPABILITY)
    value = int(raw)
    if not 100 <= value <= MAX_TIMEOUT_MS:
        raise VbotError(
            Code.BAD_REQUEST,
            "timeout_ms 必须在 100..{} 之间".format(MAX_TIMEOUT_MS),
            stage=Stage.CAPABILITY,
        )
    return value / 1000.0


def _sample(ros: Any, route: Dict[str, Any], timeout_s: float) -> Dict[str, Any]:
    if ros is None:
        raise VbotError(Code.RCLPY_UNAVAILABLE, "语音能力需要设备端 rclpy", stage=Stage.DEVICE_ENV)
    result = ros.wait_sample(route["name"], route["type"], route["qos"], timeout_s)
    if not isinstance(result, dict) or "sample" not in result:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "ros.wait_sample 返回结构不符合契约（缺 sample）",
            stage=Stage.PROTOCOL,
        )
    return result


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
    total = int(sec) * 1_000_000_000 + int(nsec or 0)
    return total or None


def asr_result(ros: Any, args: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """读一帧 ASR 最终结果（只读）。

    返回 ``{"asr": {"text", "provider", "provider_name", "header_stamp_ns", "age_ms"}}``。
    没收到样本 → ``AGENT_TIMEOUT``；收到了但文本为空 → ``PROTOCOL_ERROR``（与文档
    "每帧非空"矛盾，宁可报错也不伪造）。
    """
    timeout_s = _timeout_seconds(args)
    result = _sample(ros, ROUTE_ASR, timeout_s)
    sample = result["sample"]
    text = sample.get("text")
    if not isinstance(text, str) or not text.strip():
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "ASR 样本 text 为空或非字符串；文档约定每帧非空",
            stage=Stage.PROTOCOL,
        )
    provider = sample.get("provider")
    if isinstance(provider, bool) or not isinstance(provider, (int, float)):
        provider = None
    provider_value = int(provider) if provider is not None and math.isfinite(float(provider)) else None
    return {
        "asr": {
            "text": text,
            "provider": provider_value,
            "provider_name": ASR_PROVIDER_NAMES.get(provider_value, "UNKNOWN"),
            "header_stamp_ns": _stamp_ns(sample),
            "age_ms": result.get("age_ms"),
        }
    }


def voice_event(ros: Any, args: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """读一条语音事件（只读），用于等唤醒词/命令词/TTS 完成等信号。"""
    timeout_s = _timeout_seconds(args)
    result = _sample(ros, ROUTE_VOICE_EVENT, timeout_s)
    sample = result["sample"]
    payload_type = sample.get("payload_type")
    if isinstance(payload_type, bool) or not isinstance(payload_type, (int, float)):
        payload_type_value = None
        type_name = "UNKNOWN"
    else:
        payload_type_value = int(payload_type)
        type_name = VOICE_EVENT_TYPES.get(payload_type_value, "UNKNOWN")
    provider_id = sample.get("provider_id")
    provider_value = int(provider_id) if isinstance(provider_id, (int, float)) and not isinstance(provider_id, bool) else None
    return {
        "event": {
            "payload_type": payload_type_value,
            "type_name": type_name,
            "provider_id": provider_value,
            "session_id": sample.get("session_id"),
            "generation": sample.get("generation"),
            "header_stamp_ns": _stamp_ns(sample),
            "age_ms": result.get("age_ms"),
        }
    }
