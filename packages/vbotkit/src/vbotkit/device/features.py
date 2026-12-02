"""Agent 的只读能力实现（L1）。

这些函数只依赖 ``RosSession`` 暴露的两个方法（``wait_sample`` / ``call``），
因此可以用假后端离线测试。所有接口字段、QoS 与单位都来自
``schemas/ros2/routes.json`` 与对应消息定义；改字段前先核对上游版本。

约定：
- 返回结构里带 ``age_ms``，由调用方判断新鲜度；
- 缺失、非数值、NaN/Inf 一律报错，不用 0 或默认值填充；
- 服务受理不等于动作完成，这些函数只读取/查询，不触发动作。
"""

from __future__ import annotations

import base64
import hashlib

import math
import os
from typing import Any, Callable, Dict, Optional

from ..errors import Code, Stage, VbotError
from ..version import SUPPORTED_APPLICATION_VERSIONS

#: 只读订阅的 routes.json 片段（见 schemas/ros2/routes.json）。
ROUTE_BMS_STATE = {
    "topic": "/bms_state",
    "type": "lowlevel_msg/msg/BmsState",
    "qos": {
        "reliability": "reliable",
        "durability": "transient_local",
        "history": "keep_last",
        "depth": 1,
    },
}

ROUTE_LOCOMOTION_STATUS = {
    "topic": "/locomotion/status",
    "type": "software_msgs/msg/LocomotionStatus",
    "qos": {
        "reliability": "reliable",
        "durability": "transient_local",
        "history": "keep_last",
        "depth": 1,
    },
}

ROUTE_OTA_VERSION = {
    "topic": "/ota_version",
    "type": "std_msgs/msg/String",
    "qos": {
        "reliability": "reliable",
        "durability": "volatile",
        "history": "keep_last",
        "depth": 10,
    },
}

#: 固件版本服务：target_device_type 的枚举域来自 routes.json 的 command.enum_domains。
FIRMWARE_SERVICE_TYPE = "firmware_version_msgs/srv/GetFirmwareVersion"
FIRMWARE_ROUTES = {
    "motor": {"name": "/firmware_version/motor", "device_type": 0},
    "servo": {"name": "/firmware_version/servo", "device_type": 1},
    "lidar": {"name": "/firmware_version/lidar", "device_type": 2},
    "uwb": {"name": "/firmware_version/uwb", "device_type": 3},
}

POSTURE_NAMES = {0: "UNKNOWN", 1: "STANDING", 2: "LYING", 3: "TRANSITIONING"}
MOTION_NAMES = {0: "IDLE", 1: "RECOVERING", 2: "EMERGENCY"}
CHARGE_STATE_NAMES = {0: "UNKNOWN", 1: "IDLE", 2: "CHARGING", 3: "FULL"}


def _finite_number(
    container: Dict[str, Any], key: str, *, where: str
) -> float:
    """读取必需的有限数值字段；缺失/非数值/NaN/Inf 都算失败。"""
    if key not in container:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 缺少字段 {!r}".format(where, key),
            stage=Stage.PROTOCOL,
            hint="字段名以匹配版本的消息定义为准",
        )
    value = container[key]
    if isinstance(value, dict) and "nonfinite" in value:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 {!r} 是非有限值 {}".format(where, key, value["nonfinite"]),
            stage=Stage.PROTOCOL,
        )
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 {!r} 不是数值：{!r}".format(where, key, value),
            stage=Stage.PROTOCOL,
        )
    number = float(value)
    if math.isnan(number) or math.isinf(number):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 {!r} 是非有限值".format(where, key),
            stage=Stage.PROTOCOL,
        )
    return number


def _optional_int(container: Dict[str, Any], key: str) -> Optional[int]:
    value = container.get(key)
    if isinstance(value, bool) or not isinstance(value, int):
        return None
    return value


def _integer(value, field):
    try:
        return int(value)
    except (TypeError, ValueError) as exc:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 不是整数：{!r}".format(field, value),
            stage=Stage.PROTOCOL,
        ) from exc


def _positive_int(value, field):
    number = _integer(value, field)
    if number < 1:
        raise VbotError(
            Code.BAD_REQUEST,
            "{} 必须为正整数，收到 {!r}".format(field, value),
            stage=Stage.PROTOCOL,
        )
    return number


def _bounded_int(value, low, high, field):
    number = _integer(value, field)
    if not low <= number <= high:
        raise VbotError(
            Code.BAD_REQUEST,
            "{} 超出范围 [{}, {}]：{}".format(field, low, high, number),
            stage=Stage.PROTOCOL,
        )
    return number


def _timeout_seconds(args, default_ms):
    raw = args.get("timeout_ms", default_ms)
    milliseconds = _bounded_int(raw, 100, 60000, "timeout_ms")
    return milliseconds / 1000.0


def _payload(value):
    """把 bytes / base64 摘要还原成原始字节。"""
    if value is None:
        return b""
    if isinstance(value, (bytes, bytearray)):
        return bytes(value)
    if isinstance(value, str):
        try:
            return base64.b64decode(value.encode("ascii"), validate=True)
        except Exception:
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "二进制载荷不是合法 base64",
                stage=Stage.PROTOCOL,
            )
    if isinstance(value, dict):
        encoded = value.get("bytes_b64")
        if encoded is not None:
            return _payload(encoded)
        length = value.get("bytes_len")
        if length:
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "载荷只有长度（{} 字节）没有内容".format(length),
                stage=Stage.PROTOCOL,
                hint="转换层把字节丢掉了；检查 ros.to_jsonable 的字节序列处理",
            )
    raise VbotError(
        Code.PROTOCOL_ERROR,
        "无法识别的二进制载荷类型 {!r}".format(type(value).__name__),
        stage=Stage.PROTOCOL,
    )

def battery_read(ros: Any, args: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """读取一帧 BMS 状态。

    0% 是合法电量，只有缺失/非数值/NaN 才是失败。
    """
    args = args or {}
    timeout = float(args.get("timeout_ms", 5000)) / 1000.0
    sampled = ros.wait_sample(
        ROUTE_BMS_STATE["topic"], ROUTE_BMS_STATE["type"], ROUTE_BMS_STATE["qos"], timeout
    )
    bms = sampled["sample"]
    where = "/bms_state"
    soc = _finite_number(bms, "soc_percent", where=where)
    voltage = _finite_number(bms, "voltage_mv", where=where)
    current = _finite_number(bms, "current_ma", where=where)
    if not (0.0 <= soc <= 100.0):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "/bms_state.soc_percent 超出 [0,100]：{!r}".format(soc),
            stage=Stage.PROTOCOL,
        )
    charge_state = _optional_int(bms, "charge_state")
    summary = {
        "soc_percent": soc,
        "voltage_v": round(voltage / 1000.0, 2),
        "current_ma": int(current),
        "charge_state": charge_state,
        "charge_state_name": CHARGE_STATE_NAMES.get(charge_state) if charge_state is not None else None,
        "is_charger_connected": bool(bms.get("is_charger_connected")),
    }
    return {"battery": summary, "bms": bms, "age_ms": sampled["age_ms"]}


def status_snapshot(ros: Any, args: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """读取一帧运动状态（姿态/动作）。

    注意：ROS 侧 ``LocomotionStatus`` 的 ``stamp_ns`` 是状态快照时间，
    ``header.stamp`` 才用于推进判断；两者都返回，由调用方各自使用。
    """
    args = args or {}
    timeout = float(args.get("timeout_ms", 5000)) / 1000.0
    sampled = ros.wait_sample(
        ROUTE_LOCOMOTION_STATUS["topic"],
        ROUTE_LOCOMOTION_STATUS["type"],
        ROUTE_LOCOMOTION_STATUS["qos"],
        timeout,
    )
    return describe_status(sampled)


def describe_status(sampled: Dict[str, Any]) -> Dict[str, Any]:
    """把 ``wait_sample``/``fresh_sample`` 的返回规整成状态快照。"""
    raw = sampled["sample"]
    posture = _optional_int(raw, "posture")
    motion = _optional_int(raw, "motion")
    header = raw.get("header") if isinstance(raw.get("header"), dict) else {}
    stamp = header.get("stamp") if isinstance(header.get("stamp"), dict) else {}
    header_stamp_ns = None
    if stamp:
        sec = stamp.get("sec") or stamp.get("secs")
        nanosec = stamp.get("nanosec") or stamp.get("nsecs")
        if isinstance(sec, int) and isinstance(nanosec, int):
            header_stamp_ns = sec * 1_000_000_000 + nanosec
    status = {
        "posture": posture,
        "posture_name": POSTURE_NAMES.get(posture) if posture is not None else None,
        "motion": motion,
        "motion_name": MOTION_NAMES.get(motion) if motion is not None else None,
        "current_action": raw.get("current_action"),
        "source": raw.get("source"),
        "stamp_ns": raw.get("stamp_ns"),
        "header_stamp_ns": header_stamp_ns,
    }
    return {"status": status, "raw": raw, "age_ms": sampled["age_ms"]}


def _read_text_file(path: str) -> Optional[str]:
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as handle:
            return handle.read().strip() or None
    except OSError:
        return None


def split_application_version(raw: Optional[str]) -> Optional[str]:
    """``/ota_version`` 可能带 ``~`` 之后的时间戳；应用标识取 ``~`` 之前。"""
    if not raw:
        return None
    return raw.split("~", 1)[0].strip() or None


def device_info(
    ros: Any,
    args: Optional[Dict[str, Any]] = None,
    *,
    read_text: Callable[[str], Optional[str]] = _read_text_file,
) -> Dict[str, Any]:
    """汇总应用版本、系统镜像版本与（可选）四类固件版本。

    单项失败不伪造：成功项照常返回，失败原因写进 ``errors``。
    """
    args = args or {}
    include_firmware = bool(args.get("firmware", True))
    timeout = float(args.get("timeout_ms", 3000)) / 1000.0
    errors: Dict[str, str] = {}

    raw_version: Optional[str] = None
    try:
        sampled = ros.wait_sample(
            ROUTE_OTA_VERSION["topic"],
            ROUTE_OTA_VERSION["type"],
            ROUTE_OTA_VERSION["qos"],
            timeout,
        )
        data = sampled["sample"].get("data")
        if isinstance(data, str) and data.strip():
            raw_version = data.strip()
        else:
            errors["ota_version"] = "/ota_version 样本缺少非空 data 字段"
    except VbotError as exc:
        errors["ota_version"] = "{}: {}".format(exc.code.value, exc.message)

    application_version = split_application_version(raw_version)
    if application_version is None:
        supported: Optional[bool] = None
    else:
        supported = application_version in SUPPORTED_APPLICATION_VERSIONS

    firmware: Dict[str, Any] = {}
    # 固件服务在 routes.json 里的 bridge 超时是 5s；给足余量，但不无限等。
    firmware_timeout = max(timeout, 5.0)
    if include_firmware:
        for key, route in FIRMWARE_ROUTES.items():
            try:
                response = ros.call(
                    route["name"],
                    FIRMWARE_SERVICE_TYPE,
                    {"target_device_type": route["device_type"]},
                    firmware_timeout,
                )
                if not response.get("success"):
                    errors["firmware.{}".format(key)] = str(
                        response.get("message") or "服务返回 success=false"
                    )
                    continue
                firmware[key] = response.get("versions") or []
            except VbotError as exc:
                errors["firmware.{}".format(key)] = "{}: {}".format(
                    exc.code.value, exc.message
                )

    system_image = read_text("/etc/version")
    if system_image is None:
        errors.setdefault("system_image", "读不到 /etc/version")

    if raw_version is None and not firmware:
        first_error = next(iter(errors.values()), "没有可用样本")
        raise VbotError(
            Code.CAPABILITY_UNAVAILABLE,
            "无法读取任何版本信息：{}".format(first_error),
            stage=Stage.SERVICE_CALL,
            detail={"errors": errors},
        )

    return {
        "application_version": application_version,
        "application_version_raw": raw_version,
        "application_version_supported": supported,
        "supported_versions": list(SUPPORTED_APPLICATION_VERSIONS),
        "system_image": system_image,
        "firmware": firmware,
        "errors": errors,
    }


def hostname() -> str:
    return os.uname().nodename

ROUTE_GET_JPEG_IMAGES = {
    "name": "/get_jpeg_images",
    "type": "camera_msgs/srv/GetJpegImages",
    "timeout_ms": 8000,
}

#: 单帧抓拍默认参数（与 quickstart 一致：1920x1080 / quality 90 / 左目 channel 0）。
DEFAULT_PHOTO = {
    "width": 1920,
    "height": 1080,
    "quality": 90,
    "channel_id": 0,
    "undistort": False,
}

#: 单帧请求的硬上限：协议帧 8 MiB，base64 膨胀 4/3，留出余量。
MAX_PHOTO_BYTES = 5 * 1024 * 1024


def photo(ros, args=None):
    """抓取一张 JPEG。

    width/height 只是相机通道选择参考，响应尺寸以相机返回为准；
    host 侧必须再用 :func:`vbotkit.imaging.validate_jpeg` 校验结构。

    注意 ``/get_jpeg_images`` 是 single-writer：占用按会话持有，图传开启时
    不要并行抓拍。
    """
    args = dict(args or {})
    width = _positive_int(args.get("width", DEFAULT_PHOTO["width"]), "width")
    height = _positive_int(args.get("height", DEFAULT_PHOTO["height"]), "height")
    quality = _bounded_int(args.get("quality", DEFAULT_PHOTO["quality"]), 1, 100, "quality")
    channel_id = _bounded_int(args.get("channel_id", DEFAULT_PHOTO["channel_id"]), 0, 255,
                              "channel_id")
    undistort = bool(args.get("undistort", DEFAULT_PHOTO["undistort"]))
    timeout = _timeout_seconds(args, ROUTE_GET_JPEG_IMAGES["timeout_ms"])

    fields = {
        "request": [
            {
                "channel_id": channel_id,
                "width": width,
                "height": height,
                "quality": quality,
                "undistort": undistort,
            }
        ]
    }
    response = ros.call(
        ROUTE_GET_JPEG_IMAGES["name"], ROUTE_GET_JPEG_IMAGES["type"], fields, timeout
    )

    items = response.get("response") or []
    if not items:
        raise VbotError(
            Code.CAPABILITY_UNAVAILABLE,
            "/get_jpeg_images 返回空 response 数组",
            stage=Stage.SERVICE_CALL,
            hint="相机没有给出任何响应项；检查通道是否启用，且没有别的会话占用相机",
        )
    first = items[0]
    status = _integer(first.get("status"), "status")
    if status != 0:
        raise VbotError(
            Code.SERVICE_REJECTED,
            "相机返回 status={}（非 SUCCESS）".format(status),
            stage=Stage.SERVICE_CALL,
            hint="相机没有成功出图；不是传输或本地保存问题",
        )
    data = _payload(first.get("data"))
    if not data:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "相机返回 status=0 但 data 为空",
            stage=Stage.PROTOCOL,
            hint="响应状态成功却没有载荷，需单独排查相机通道",
        )
    if len(data) > MAX_PHOTO_BYTES:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "单帧 {} 字节超过 {} 字节上限".format(len(data), MAX_PHOTO_BYTES),
            stage=Stage.PROTOCOL,
            hint="降低 --width/--height/--quality 或者改用流式图传",
        )

    return {
        "photo": {
            "status": status,
            "width": _integer(first.get("width"), "width"),
            "height": _integer(first.get("height"), "height"),
            "bytes": len(data),
            "bytes_b64": base64.b64encode(data).decode("ascii"),
            "sha256": hashlib.sha256(data).hexdigest(),
            "request": {
                "channel_id": channel_id,
                "width": width,
                "height": height,
                "quality": quality,
                "undistort": undistort,
                "timeout_ms": int(timeout * 1000),
            },
        }
    }
