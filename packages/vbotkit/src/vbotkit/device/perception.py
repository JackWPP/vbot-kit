"""感知（L1 只读）：二维人体检测与人体关键点。

事实来源（.reference/vbot-lab release/V1.6.0）：
- routes.json：``/perception/detections2d`` → ``vision_msgs/msg/Detection2DArray``
  reliable / volatile / keep_last depth 10；``/perception/poses`` →
  ``vision_msgs/msg/PoseDetection`` 同样 QoS。
- docs/interfaces/perception.zh-CN.md：检测结果只有像素坐标，不提供身份与三维位置；
  ``detections`` 为空表示"该帧未检出目标"，而**没有消息**表示数据缺失，两者不能混同。
  ROS bridge 不把 Aorta 的 ``frame_width/frame_height`` 传进 Detection2DArray，所以 ROS
  侧拿不到源图尺寸，不要假设检测输入尺寸与视频流尺寸一致。
- 关键点 ``confidence`` 是 logit，不是概率；需要阈值时先做数值稳定的 sigmoid。
- 姿态只在 ``model_type=pose`` 时发布；无人时不发空帧，因此"没有消息"≠"画面无人"。
"""

from __future__ import annotations

import math
from typing import Any, Dict, List

from ..errors import Code, Stage, VbotError

ROUTE_DETECTIONS = {
    "name": "/perception/detections2d",
    "type": "vision_msgs/msg/Detection2DArray",
    "qos": {
        "reliability": "reliable",
        "durability": "volatile",
        "history": "keep_last",
        "depth": 10,
    },
}
ROUTE_POSES = {
    "name": "/perception/poses",
    "type": "vision_msgs/msg/PoseDetection",
    "qos": {
        "reliability": "reliable",
        "durability": "volatile",
        "history": "keep_last",
        "depth": 10,
    },
}

# COCO-17 顺序（docs/interfaces/perception.zh-CN.md「理解人体关键点」）。
COCO_KEYPOINT_NAMES = (
    "nose",
    "left_eye",
    "right_eye",
    "left_ear",
    "right_ear",
    "left_shoulder",
    "right_shoulder",
    "left_elbow",
    "right_elbow",
    "left_wrist",
    "right_wrist",
    "left_hip",
    "right_hip",
    "left_knee",
    "right_knee",
    "left_ankle",
    "right_ankle",
)

PERSON_CLASS_ID = 0
PERSON_CLASS_NAME = "person"


def _finite(value: Any, *, what: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 不是数值：{!r}".format(what, value),
            stage=Stage.PROTOCOL,
        )
    number = float(value)
    if not math.isfinite(number):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 不是有限数值：{!r}".format(what, value),
            stage=Stage.PROTOCOL,
        )
    return number


def _sigmoid(logit: float) -> float:
    """数值稳定的 sigmoid：避免 exp 溢出。"""
    if logit >= 0:
        z = math.exp(-logit)
        return 1.0 / (1.0 + z)
    z = math.exp(logit)
    return z / (1.0 + z)


def _timeout(args: Dict[str, Any], default_ms: int = 5000) -> float:
    raw = args.get("timeout_ms", default_ms)
    if isinstance(raw, bool) or not isinstance(raw, (int, float)):
        raise VbotError(Code.BAD_REQUEST, "timeout_ms 必须是数字", stage=Stage.LOCAL)
    milliseconds = int(raw)
    if milliseconds < 100 or milliseconds > 60000:
        raise VbotError(Code.BAD_REQUEST, "timeout_ms 必须在 100..60000 之间", stage=Stage.LOCAL)
    return milliseconds / 1000.0


def _header_stamp_ns(sample: Dict[str, Any]) -> int:
    header = sample.get("header")
    if not isinstance(header, dict):
        return 0
    stamp = header.get("stamp")
    if not isinstance(stamp, dict):
        return 0
    seconds = stamp.get("sec", stamp.get("secs", 0))
    nanoseconds = stamp.get("nanosec", stamp.get("nsecs", 0))
    try:
        return int(seconds) * 1_000_000_000 + int(nanoseconds)
    except (TypeError, ValueError):
        return 0


def _detection_entry(detection: Dict[str, Any], index: int) -> Dict[str, Any]:
    results = detection.get("results")
    if not isinstance(results, list) or not results:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "detections[{}] 没有 results（ROS 侧类别/置信度在 results[].hypothesis）".format(index),
            stage=Stage.PROTOCOL,
        )
    hypothesis = results[0].get("hypothesis") if isinstance(results[0], dict) else None
    if not isinstance(hypothesis, dict):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "detections[{}].results[0] 缺少 hypothesis".format(index),
            stage=Stage.PROTOCOL,
        )
    class_id = hypothesis.get("class_id")
    if not isinstance(class_id, str) or not class_id:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "detections[{}].hypothesis.class_id 不是字符串".format(index),
            stage=Stage.PROTOCOL,
        )
    score = _finite(hypothesis.get("score"), what="detections[{}].score".format(index))

    bbox = detection.get("bbox")
    if not isinstance(bbox, dict):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "detections[{}] 缺少 bbox".format(index),
            stage=Stage.PROTOCOL,
        )
    center = bbox.get("center") if isinstance(bbox.get("center"), dict) else {}
    position = center.get("position") if isinstance(center.get("position"), dict) else {}
    center_x = _finite(position.get("x"), what="detections[{}].bbox.center.x".format(index))
    center_y = _finite(position.get("y"), what="detections[{}].bbox.center.y".format(index))
    width = _finite(bbox.get("size_x"), what="detections[{}].bbox.size_x".format(index))
    height = _finite(bbox.get("size_y"), what="detections[{}].bbox.size_y".format(index))

    return {
        "index": index,
        "class_id": class_id,
        "score": score,
        "is_person": class_id == PERSON_CLASS_NAME,
        "bbox": {
            "center_x": center_x,
            "center_y": center_y,
            "width": width,
            "height": height,
            "left": center_x - width / 2.0,
            "top": center_y - height / 2.0,
        },
    }


def detections(ros, args: Dict[str, Any]) -> Dict[str, Any]:
    """读取一帧二维检测结果。

    ``count == 0``（detections 为空数组）是合法结果：该帧没有检出目标。
    没有消息会以采样超时报错（AGENT_TIMEOUT），两者语义不同。
    """
    timeout = _timeout(args)
    result = ros.wait_sample(
        ROUTE_DETECTIONS["name"],
        ROUTE_DETECTIONS["type"],
        ROUTE_DETECTIONS["qos"],
        timeout,
    )
    sample = result["sample"]
    age_ms = result["age_ms"]
    raw = sample.get("detections")
    if not isinstance(raw, list):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "Detection2DArray.detections 不是数组",
            stage=Stage.PROTOCOL,
        )
    entries = [_detection_entry(item, index) for index, item in enumerate(raw)]
    persons = [entry for entry in entries if entry["is_person"]]
    return {
        "detections": {
            "count": len(entries),
            "person_count": len(persons),
            "items": entries,
            "frame_id": sample.get("frame_id") or "",
            "header_stamp_ns": _header_stamp_ns(sample),
            "age_ms": age_ms,
            "frames_include_size": False,
            "note": "ROS 侧无帧宽高；像素坐标不是机器人/地图坐标，也不提供身份",
        }
    }


def _keypoint(index: int, keypoint: Dict[str, Any]) -> Dict[str, Any]:
    name = COCO_KEYPOINT_NAMES[index] if index < len(COCO_KEYPOINT_NAMES) else "keypoint_{}".format(index)
    position = keypoint.get("position") if isinstance(keypoint.get("position"), dict) else {}
    confidence = keypoint.get("confidence")
    try:
        logit = _finite(confidence, what="keypoints[{}].confidence".format(index))
        probability: Any = _sigmoid(logit)
        valid = math.isfinite(logit)
    except VbotError:
        logit = None
        probability = None
        valid = False
    return {
        "index": index,
        "name": name,
        "x": _finite(position.get("x"), what="keypoints[{}].position.x".format(index)),
        "y": _finite(position.get("y"), what="keypoints[{}].position.y".format(index)),
        "confidence_logit": logit,
        "confidence": probability,
        "valid": valid,
    }


def poses(ros, args: Dict[str, Any]) -> Dict[str, Any]:
    """读取一条人体关键点消息（只在该模型模式下发布；无人时不发空帧）。"""
    timeout = _timeout(args)
    result = ros.wait_sample(
        ROUTE_POSES["name"],
        ROUTE_POSES["type"],
        ROUTE_POSES["qos"],
        timeout,
    )
    sample = result["sample"]
    age_ms = result["age_ms"]
    class_id_raw = sample.get("class_id")
    if isinstance(class_id_raw, bool) or not isinstance(class_id_raw, (int, float)):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "PoseDetection.class_id 不是数值：{!r}".format(class_id_raw),
            stage=Stage.PROTOCOL,
        )
    class_id = int(class_id_raw)
    bbox_min = sample.get("bbox_min") if isinstance(sample.get("bbox_min"), dict) else {}
    bbox_max = sample.get("bbox_max") if isinstance(sample.get("bbox_max"), dict) else {}
    raw_keypoints = sample.get("keypoints")
    if not isinstance(raw_keypoints, list):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "PoseDetection.keypoints 不是数组",
            stage=Stage.PROTOCOL,
        )
    keypoints: List[Dict[str, Any]] = []
    for index, item in enumerate(raw_keypoints):
        if not isinstance(item, dict):
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "keypoints[{}] 不是对象".format(index),
                stage=Stage.PROTOCOL,
            )
        keypoints.append(_keypoint(index, item))

    return {
        "poses": {
            "class_id": class_id,
            "class_name": PERSON_CLASS_NAME if class_id == PERSON_CLASS_ID else "class_{}".format(class_id),
            "score_logit": _finite(sample.get("score"), what="PoseDetection.score"),
            "frame_id": sample.get("frame_id") or "",
            "header_stamp_ns": _header_stamp_ns(sample),
            "bbox": {
                "min": {
                    "x": _finite(bbox_min.get("x", 0.0), what="bbox_min.x"),
                    "y": _finite(bbox_min.get("y", 0.0), what="bbox_min.y"),
                },
                "max": {
                    "x": _finite(bbox_max.get("x", 0.0), what="bbox_max.x"),
                    "y": _finite(bbox_max.get("y", 0.0), what="bbox_max.y"),
                },
            },
            "keypoint_count": len(keypoints),
            "keypoints": keypoints,
            "age_ms": age_ms,
            "note": "关键点 confidence 是 logit 的 sigmoid 结果；无人时不发空帧，缺失≠无人",
        }
    }
