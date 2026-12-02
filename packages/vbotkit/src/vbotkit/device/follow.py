"""跟随 / 导航 / UWB 主人标签能力（L1 只读 + L3 运动）。

字段、枚举、单位与 QoS 全部来自上游 Schema（``.reference/vbot-lab``，``release/V1.6.0``）：

- 路由与桥接约束：``schemas/ros2/routes.json``（``function.following``、
  ``sensor.uwb_state``、``sensor.uwb_ranging``、``slam.get_path_to_target``）；
- ROS 消息：``schemas/ros2/function_msgs/srv/ControlFollowing.srv``、
  ``schemas/ros2/uwb_msgs/msg/Status.msg``、
  ``schemas/ros2/uwb_location/msg/UWB.msg``、
  ``schemas/ros2/slam_msgs/srv/GetPathToTarget.srv``；
- Aorta 侧语义与状态域：``schemas/aorta/schemas/service/vln/control_following.fbs``、
  ``shared/follow_common/follow_common.fbs``、``shared/service_common/status.fbs``；
- 行为 / 安全 / 完成条件：``docs/interfaces/locomotion.zh-CN.md``（跟随与导航模式服务）、
  ``docs/interfaces/sensors.zh-CN.md``（UWB）、
  ``docs/guides/mapping-localization.zh-CN.md``。

三条硬约定：

1. **读不到就报错**：UWB 采样缺失、非数值、NaN/Inf 都不填默认值，不用 0 冒充测量；
   ``/uwb/ranging`` 是相对标签的测距/测角，不是人在地图中的坐标。
2. **受理不等于完成**：``/function/following`` 的成功回复只确认请求，不代表已到达目标或
   已进入跟随；结果里的 ``completion`` 说明语义（``docs/architecture/decisions.md`` B6）。
3. **不重试**：``error_code`` 非 0 即 ``SERVICE_REJECTED``（B10）；超时是
   ``AGENT_TIMEOUT`` / "结果未知"（ADR A2），一律不自动重发。

本模块只做请求构造与响应解析，**不含现场安全门**：运动类调用前必须取得用户对本次具体
操作的授权、安排现场监护并完成只读预检（``AGENTS.md`` 第 8 节，L3）。
"""

from __future__ import annotations

import math
import uuid
from typing import Any, Dict, List, Optional, Tuple

from ..errors import Code, Stage, VbotError
from .features import MOTION_NAMES, POSTURE_NAMES, ROUTE_LOCOMOTION_STATUS
from .ros import fresh_sample

# ---------------------------------------------------------------------------
# 路由（schemas/ros2/routes.json 的对应片段）
# ---------------------------------------------------------------------------

#: ``sensor.uwb_state``（routes.json:1345-1366）：``uwb_msgs/msg/Status``，
#: reliable + transient_local、keep_last、depth 1；消息本身没有 header/stamp。
ROUTE_UWB_STATE = {
    "topic": "/uwb/state",
    "type": "uwb_msgs/msg/Status",
    "qos": {
        "reliability": "reliable",
        "durability": "transient_local",
        "history": "keep_last",
        "depth": 1,
    },
}

#: ``sensor.uwb_ranging``（routes.json:1322-1343）：Aorta 键名是 ``/uwb/ranging``，
#: ROS 侧真实话题名是 ``/uwb/data``（routes.json:1327 与 :1334），类型
#: ``uwb_location/msg/UWB``，best_effort + volatile、keep_last、depth 5。
ROUTE_UWB_RANGING = {
    "topic": "/uwb/data",
    "type": "uwb_location/msg/UWB",
    "qos": {
        "reliability": "best_effort",
        "durability": "volatile",
        "history": "keep_last",
        "depth": 5,
    },
}

#: ``function.following``（routes.json:381-440）：跟随/领航/导航的唯一控制入口；
#: reliable + volatile、depth 4；bridge 超时 5000 ms、最多 1 个在途（routes.json:404）。
ROUTE_CONTROL_FOLLOWING = {
    "name": "/function/following",
    "type": "function_msgs/srv/ControlFollowing",
    "timeout_ms": 5000,
}

#: ``slam.get_path_to_target``（routes.json:1368-1402）：请求路径（不是运动命令）；
#: reliable + volatile、depth 4；bridge 超时 5000 ms（routes.json:1391）。
ROUTE_GET_PATH_TO_TARGET = {
    "name": "/slam/get_path_to_target",
    "type": "slam_msgs/srv/GetPathToTarget",
    "timeout_ms": 5000,
}

# ---------------------------------------------------------------------------
# 枚举（全部来自 Schema，见模块 docstring）
# ---------------------------------------------------------------------------

#: ``uwb_msgs/msg/Status.msg`` 的 ``STATE_*`` 常量。
UWB_STATE_NAMES: Dict[int, str] = {0: "IDLE", 1: "CONNECTED", 2: "RANGING"}
#: ``uwb_msgs/msg/Status.msg`` 的 ``MODE_*`` 常量。
UWB_MODE_NAMES: Dict[int, str] = {0: "BLE", 1: "ANCHOR"}
#: ``ControlFollowing.srv:2`` 的 ``target_state``：0=OFF，1=ON。
TARGET_STATE_NAMES: Dict[int, str] = {0: "OFF", 1: "ON"}
#: ``ControlFollowing.srv:9-17`` 与 Aorta ``shared/follow_common/follow_common.fbs``。
#: 注意 ``CIVIC_NAV=9`` 只在 Aorta 共享枚举里，ROS 服务没有具名常量。
FOLLOW_MODE_NAMES: Dict[int, str] = {
    0: "STOP",
    1: "FOLLOWING",
    2: "ROAMING",
    3: "NAV_TO_POINT",
    4: "COME_TO_ME",
    5: "WALK",
    6: "SYNC_SEMANTIC_NAV",
    7: "ASYNC_SEMANTIC_NAV",
    8: "ACCOMPANY",
    9: "CIVIC_NAV",
}
#: ``shared/service_common/status.fbs``：Aorta 侧 ``ServiceStatus`` 数值域。
SERVICE_STATUS_NAMES: Dict[int, str] = {
    0: "SUCCESS",
    1: "INVALID_REQUEST",
    2: "TIMEOUT",
    3: "UNAVAILABLE",
    4: "INTERNAL_ERROR",
    5: "REJECTED",
    6: "PARTIAL_SUCCESS",
    7: "CANCELLED",
}

FOLLOW_MODE_STOP = 0
FOLLOW_MODE_FOLLOWING = 1
FOLLOW_MODE_NAV_TO_POINT = 3
FOLLOW_MODE_COME_TO_ME = 4
FOLLOW_MODE_ACCOMPANY = 8
FOLLOW_MODE_SYNC_SEMANTIC_NAV = 6
FOLLOW_MODE_ASYNC_SEMANTIC_NAV = 7
FOLLOW_MODE_CIVIC_NAV = 9
#: 需要 ``prompt`` 的模式（Aorta Request.prompt：「语义导航指令」，6/7/9）。
PROMPT_MODES = (
    FOLLOW_MODE_SYNC_SEMANTIC_NAV,
    FOLLOW_MODE_ASYNC_SEMANTIC_NAV,
    FOLLOW_MODE_CIVIC_NAV,
)

#: ``ControlFollowing.srv:23`` 允许的 ``goal_frame`` 取值；``""`` = 用设备默认（local）。
GOAL_FRAMES = ("", "local", "global")

# ---------------------------------------------------------------------------
# 本地阈值与边界（不是 Schema 常量，逐条注明来源/理由）
# ---------------------------------------------------------------------------

#: 客户端等待服务响应的默认超时：bridge 自身 5000 ms 超时（routes.json:404），
#: 客户端多留 3 s 以便先收到 bridge 的错误响应而不是自己先超时。
DEFAULT_SERVICE_TIMEOUT_MS = 8000
#: 只读订阅的默认等待时间，沿用 features.py 的约定。
DEFAULT_SAMPLE_TIMEOUT_MS = 5000

#: ``/uwb/state`` 的状态/连接新鲜度观察期 3 s（quickstart 实机规则）。
UWB_STATE_MAX_AGE_MS = 3000
#: ``/uwb/state`` 的电量观察期 5 s（电量变化慢，quickstart 规则更宽）。
UWB_BATTERY_MAX_AGE_MS = 5000
#: ``/uwb/data`` 测距流 >1 s 未更新视为过期（quickstart 实机规则）。
UWB_RANGING_MAX_AGE_MS = 1000
#: ``/locomotion/status`` 状态流观察期 3 s。
STATUS_MAX_AGE_MS = 3000

#: ``stop_distance``：0.0 = 用设备配置默认（ControlFollowing.srv:24）；
#: 覆盖值 0.3-5.0 m 来自 quickstart 的实机校验区间。
STOP_DISTANCE_MIN_M = 0.3
STOP_DISTANCE_MAX_M = 5.0
#: ``max_xvel``：<=0 = 用设备默认（ControlFollowing.srv:25 注释 0.5 m/s）；
#: 本基座只允许不高于文档默认值的减速覆盖，>0.5 m/s 属未确认行为。
MAX_XVEL_LIMIT_MPS = 0.5
#: ``req_id`` 是 UI 追踪用的字符串，本地限制长度避免构造出异常大的请求。
REQ_ID_MAX_CHARS = 128


# ---------------------------------------------------------------------------
# 通用校验
# ---------------------------------------------------------------------------


def _finite_number(container: Dict[str, Any], key: str, *, where: str) -> float:
    """读取必需的有限数值字段；缺失/非数值/NaN/Inf 都算失败。"""
    if key not in container:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 缺少字段 {!r}".format(where, key),
            stage=Stage.PROTOCOL,
            hint="字段名以匹配版本的 Schema 为准",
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
            "{} 的 {!r} 是非有限值：{!r}".format(where, key, number),
            stage=Stage.PROTOCOL,
        )
    return number


def _integer(container: Dict[str, Any], key: str, *, where: str) -> int:
    """读取必需的整数字段；bool/浮点/缺失都算失败（不静默取整）。"""
    if key not in container:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 缺少字段 {!r}".format(where, key),
            stage=Stage.PROTOCOL,
            hint="字段名以匹配版本的 Schema 为准",
        )
    value = container[key]
    if isinstance(value, bool) or not isinstance(value, int):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 {!r} 不是整数：{!r}".format(where, key, value),
            stage=Stage.PROTOCOL,
        )
    return int(value)


def _bool_field(container: Dict[str, Any], key: str, *, where: str) -> bool:
    if key not in container:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 缺少字段 {!r}".format(where, key),
            stage=Stage.PROTOCOL,
        )
    value = container[key]
    if not isinstance(value, bool):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 {!r} 不是布尔值：{!r}".format(where, key, value),
            stage=Stage.PROTOCOL,
        )
    return value


def _optional_text(container: Dict[str, Any], key: str, *, where: str) -> str:
    """读取可选的字符串字段；缺失/null 视为空串，类型不对仍报错。"""
    value = container.get(key)
    if value is None:
        return ""
    if not isinstance(value, str):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 {!r} 不是字符串：{!r}".format(where, key, value),
            stage=Stage.PROTOCOL,
        )
    return value


def _int_sequence(
    container: Dict[str, Any],
    key: str,
    *,
    where: str,
    low: int,
    high: int,
) -> List[int]:
    """读取整数数组（如 ``int8[] rssi``），逐元素校验范围。"""
    if key not in container:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 缺少字段 {!r}".format(where, key),
            stage=Stage.PROTOCOL,
        )
    value = container[key]
    if not isinstance(value, list):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 {!r} 不是数组：{!r}".format(where, key, value),
            stage=Stage.PROTOCOL,
        )
    items: List[int] = []
    for index, item in enumerate(value):
        if isinstance(item, dict) and "truncated" in item:
            # ros.to_jsonable 对超长数组的截断标记：保留证据，不当数值。
            break
        if isinstance(item, bool) or not isinstance(item, int):
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "{} 的 {}[{}] 不是整数：{!r}".format(where, key, index, item),
                stage=Stage.PROTOCOL,
            )
        if not low <= item <= high:
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "{} 的 {}[{}] 超出 [{}, {}]：{}".format(where, key, index, low, high, item),
                stage=Stage.PROTOCOL,
            )
        items.append(int(item))
    return items


def _uint8_six(container: Dict[str, Any], key: str, *, where: str) -> List[int]:
    """``uint8[6] tag_mac_addr``：必须正好 6 个 0-255 的整数。"""
    value = container.get(key)
    if not isinstance(value, list) or len(value) != 6:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 {!r} 应为 6 字节数组，收到 {!r}".format(where, key, value),
            stage=Stage.PROTOCOL,
        )
    octets: List[int] = []
    for index, item in enumerate(value):
        if isinstance(item, bool) or not isinstance(item, int) or not 0 <= item <= 255:
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "{} 的 {}[{}] 不是 0-255 的字节：{!r}".format(where, key, index, item),
                stage=Stage.PROTOCOL,
            )
        octets.append(int(item))
    return octets


def _format_mac(octets: List[int]) -> str:
    return ":".join("{:02x}".format(octet) for octet in octets)


def _header_stamp_ns(header: Any, *, where: str) -> Tuple[Optional[int], str]:
    """解析 ``std_msgs/Header``：返回 ``(stamp_ns, frame_id)``。

    ``stamp`` 为 0 表示源时间未知（quickstart 的既有结论），此时返回
    ``(0, frame_id)``，由调用方用 ``source_time_known`` 暴露，不拿发布时间冒充。
    时间戳内部字段缺失/类型不对才算协议错误。
    """
    if not isinstance(header, dict):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 header 不是对象：{!r}".format(where, header),
            stage=Stage.PROTOCOL,
        )
    frame_id = header.get("frame_id")
    frame = frame_id if isinstance(frame_id, str) else ""
    stamp = header.get("stamp")
    if not isinstance(stamp, dict):
        return None, frame
    sec = stamp.get("sec", stamp.get("secs"))
    nanosec = stamp.get("nanosec", stamp.get("nsecs"))
    if sec is None and nanosec is None:
        return None, frame
    for name, value in (("sec", sec), ("nanosec", nanosec)):
        if value is None:
            return None, frame
        if isinstance(value, bool) or not isinstance(value, int) or value < 0:
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "{} 的 header.stamp.{} 非法：{!r}".format(where, name, value),
                stage=Stage.PROTOCOL,
            )
    return int(sec) * 1_000_000_000 + int(nanosec), frame


def _timeout_seconds(args: Dict[str, Any], default_ms: int) -> float:
    raw = args.get("timeout_ms", default_ms)
    if raw is None:
        raw = default_ms
    if isinstance(raw, bool) or not isinstance(raw, int):
        raise VbotError(
            Code.BAD_REQUEST,
            "timeout_ms 必须是整数：{!r}".format(raw),
            stage=Stage.PROTOCOL,
        )
    if not 100 <= raw <= 60000:
        raise VbotError(
            Code.BAD_REQUEST,
            "timeout_ms 超出范围 [100, 60000]：{}".format(raw),
            stage=Stage.PROTOCOL,
        )
    return raw / 1000.0


def _arg_float(
    args: Dict[str, Any], key: str, *, field: str, default: Optional[float] = None
) -> Optional[float]:
    """读取可选的有限数值参数；缺失/null 用 default，类型不对报 BAD_REQUEST。"""
    value = args.get(key)
    if value is None:
        return default
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise VbotError(
            Code.BAD_REQUEST,
            "{} 必须是数值：{!r}".format(field, value),
            stage=Stage.PROTOCOL,
        )
    number = float(value)
    if math.isnan(number) or math.isinf(number):
        raise VbotError(
            Code.BAD_REQUEST,
            "{} 必须是有限数值（routes.json 要求 x/y/yaw/stop_distance/max_xvel 均有限）："
            "{!r}".format(field, value),
            stage=Stage.PROTOCOL,
        )
    return number


def _arg_int(
    args: Dict[str, Any],
    key: str,
    *,
    field: str,
    low: int,
    high: int,
    default: Optional[int] = None,
) -> Optional[int]:
    value = args.get(key)
    if value is None:
        return default
    if isinstance(value, bool) or not isinstance(value, int):
        raise VbotError(
            Code.BAD_REQUEST,
            "{} 必须是整数：{!r}".format(field, value),
            stage=Stage.PROTOCOL,
        )
    if not low <= value <= high:
        raise VbotError(
            Code.BAD_REQUEST,
            "{} 超出范围 [{}, {}]：{}".format(field, low, high, value),
            stage=Stage.PROTOCOL,
        )
    return int(value)


def _arg_bool(args: Dict[str, Any], key: str, *, field: str, default: bool = False) -> bool:
    value = args.get(key)
    if value is None:
        return default
    if not isinstance(value, bool):
        raise VbotError(
            Code.BAD_REQUEST,
            "{} 必须是布尔值：{!r}".format(field, value),
            stage=Stage.PROTOCOL,
        )
    return value


def _arg_text(args: Dict[str, Any], key: str, *, field: str, default: str = "") -> str:
    value = args.get(key)
    if value is None:
        return default
    if not isinstance(value, str):
        raise VbotError(
            Code.BAD_REQUEST,
            "{} 必须是字符串：{!r}".format(field, value),
            stage=Stage.PROTOCOL,
        )
    return value


# ---------------------------------------------------------------------------
# UWB：只读（L1）
# ---------------------------------------------------------------------------


def uwb_state(ros: Any, args: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """读取主人标签连接状态（``/uwb/state``，``uwb_msgs/msg/Status``）。

    只读；缺字段、非数值一律报错。该消息**没有 header/stamp**，``age_ms`` 只是
    本地接收时间，而 transient_local 可能立刻回放保留快照，``age_ms == 0``
    不代表设备刚刚发布。
    """
    args = dict(args or {})
    timeout = _timeout_seconds(args, DEFAULT_SAMPLE_TIMEOUT_MS)
    sampled = ros.wait_sample(
        ROUTE_UWB_STATE["topic"],
        ROUTE_UWB_STATE["type"],
        ROUTE_UWB_STATE["qos"],
        timeout,
    )
    raw = sampled["sample"]
    where = "/uwb/state"

    state = _integer(raw, "state", where=where)
    mode = _integer(raw, "mode", where=where)
    battery = _integer(raw, "battery_percentage", where=where)
    if not 0 <= battery <= 100:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 battery_percentage 超出 0-100：{}".format(where, battery),
            stage=Stage.PROTOCOL,
            hint="sensors.zh-CN.md 记录该字段为百分比",
        )
    preamble = _integer(raw, "preamble_code", where=where)
    rssi_dbm = _integer(raw, "rssi_dbm", where=where)
    angle_offset = _finite_number(raw, "angle_offset", where=where)
    is_charging = _bool_field(raw, "is_charging", where=where)
    mac = _uint8_six(raw, "tag_mac_addr", where=where)

    summary = {
        "state": state,
        "state_name": UWB_STATE_NAMES.get(state),
        "mode": mode,
        "mode_name": UWB_MODE_NAMES.get(mode),
        "battery_percentage": battery,
        "is_charging": is_charging,
        "preamble_code": preamble,
        "tag_mac_addr": mac,
        "tag_mac": _format_mac(mac),
        "rssi_dbm": rssi_dbm,
        "angle_offset": angle_offset,
    }
    return {
        "uwb_state": summary,
        "raw": raw,
        "age_ms": sampled["age_ms"],
        "source_time_known": False,
        "completion": "observation_only",
        "note": (
            "uwb_msgs/msg/Status 没有 header/stamp：age_ms 只是本地接收时间；"
            "transient_local 可能回放保留快照，age_ms=0 不代表刚发布。"
            "angle_offset 的单位文档未写明，按原始值暴露。"
        ),
    }


#: 只读采样：同一 Agent 进程内要求测距流严格递增，避免反复读同一缓存帧。
_LAST_SEQ: Dict[str, int] = {}


def uwb_ranging(ros: Any, args: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """读取主人标签测距/测角流（ROS 话题 ``/uwb/data``，``uwb_location/msg/UWB``）。

    只读；缺失/非数值/NaN 报错，不补零。``distance*`` 单位米、``angle*``/``pitch``
    单位度（``sensors.zh-CN.md``）；这是**相对标签**的测距，不是人在地图中的坐标。
    """
    args = dict(args or {})
    timeout = _timeout_seconds(args, DEFAULT_SAMPLE_TIMEOUT_MS)
    sampled, seq = fresh_sample(
        ros,
        ROUTE_UWB_RANGING["topic"],
        ROUTE_UWB_RANGING["type"],
        ROUTE_UWB_RANGING["qos"],
        timeout,
        _LAST_SEQ.get(ROUTE_UWB_RANGING["topic"], 0),
    )
    if seq is not None:
        _LAST_SEQ[ROUTE_UWB_RANGING["topic"]] = seq
    raw = sampled["sample"]
    where = "/uwb/data"

    header = raw.get("header")
    if header is None:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 缺少字段 'header'".format(where),
            stage=Stage.PROTOCOL,
            hint="uwb_location/msg/UWB 第一行是 std_msgs/Header header",
        )
    header_stamp_ns, frame_id = _header_stamp_ns(header, where="{} header".format(where))

    pitch = _finite_number(raw, "pitch", where=where)
    angle = _finite_number(raw, "angle", where=where)
    distance = _finite_number(raw, "distance", where=where)
    angle_filtered = _finite_number(raw, "angle_filtered", where=where)
    distance_filtered = _finite_number(raw, "distance_filtered", where=where)
    rssi_len = _integer(raw, "rssi_len", where=where)
    if not 0 <= rssi_len <= 255:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 rssi_len 超出 uint8 范围：{}".format(where, rssi_len),
            stage=Stage.PROTOCOL,
        )
    rssi = _int_sequence(raw, "rssi", where=where, low=-128, high=127)
    pos_confidence = _integer(raw, "pos_confidence", where=where)
    if not 0 <= pos_confidence <= 100:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 pos_confidence 超出 0-100：{}".format(where, pos_confidence),
            stage=Stage.PROTOCOL,
            hint="sensors.zh-CN.md 记录该字段为 0~100 的百分比",
        )
    has_living_body = _bool_field(raw, "has_living_body", where=where)
    has_head_touch = _bool_field(raw, "has_head_touch", where=where)

    summary = {
        "distance_m": distance,
        "distance_filtered_m": distance_filtered,
        "angle_deg": angle,
        "angle_filtered_deg": angle_filtered,
        "pitch_deg": pitch,
        "rssi": rssi,
        "rssi_len": rssi_len,
        "pos_confidence": pos_confidence,
        "pos_confidence_percent": pos_confidence,
        "has_living_body": has_living_body,
        "has_head_touch": has_head_touch,
        "frame_id": frame_id,
        "header_stamp_ns": header_stamp_ns,
        "source_time_known": bool(header_stamp_ns),
    }
    return {
        "uwb_ranging": summary,
        "raw": raw,
        "age_ms": sampled["age_ms"],
        "source_time_known": bool(header_stamp_ns),
        "completion": "observation_only",
        "note": (
            "相对标签的测距/测角流（distance 米、angle/pitch 度），不是地图坐标；"
            "header.stamp=0 表示源时间未知，此时源侧时间无法作为新鲜度证据；"
            "rssi_len 与 rssi 数组的对应关系 Schema 未注释，按原始值暴露。"
        ),
    }


# ---------------------------------------------------------------------------
# 只读预检
# ---------------------------------------------------------------------------


def _check(ok: bool, detail: str) -> Dict[str, Any]:
    return {"ok": bool(ok), "detail": detail}


def follow_precheck(ros: Any, args: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """只读预检：本体状态新鲜 + 姿态站立 + 空闲 + UWB 标签在线。

    参照 quickstart 的实机规则：UWB 测距 >1 s 未更新算过期，``/uwb/state``
    状态 3 s、电量 5 s 观察期，``header.stamp == 0`` 算源时间未知。
    本函数**不调用** ``/function/following``，也不改变任何模式；设备侧的
    "准备/检查阶段" 要用 :func:`follow_set` 的 ``pre_check=True``（那会真正调用服务）。
    缺失样本记进 ``errors``、对应检查项为 False，不抛异常也不伪造通过。
    """
    args = dict(args or {})
    timeout = _timeout_seconds(args, DEFAULT_SAMPLE_TIMEOUT_MS)
    status_max_age_ms = _arg_int(
        args, "status_max_age_ms", field="status_max_age_ms", low=100, high=60000,
        default=STATUS_MAX_AGE_MS,
    )
    uwb_state_max_age_ms = _arg_int(
        args, "uwb_state_max_age_ms", field="uwb_state_max_age_ms", low=100, high=60000,
        default=UWB_STATE_MAX_AGE_MS,
    )
    uwb_battery_max_age_ms = _arg_int(
        args, "uwb_battery_max_age_ms", field="uwb_battery_max_age_ms", low=100,
        high=60000, default=UWB_BATTERY_MAX_AGE_MS,
    )
    ranging_max_age_ms = _arg_int(
        args, "uwb_ranging_max_age_ms", field="uwb_ranging_max_age_ms", low=100,
        high=60000, default=UWB_RANGING_MAX_AGE_MS,
    )
    include_ranging = _arg_bool(args, "ranging", field="ranging", default=False)

    checks: Dict[str, Dict[str, Any]] = {}
    errors: Dict[str, str] = {}
    advisories: List[str] = []

    # 1) /locomotion/status：新鲜度 + 姿态 + 运动状态
    status_summary: Optional[Dict[str, Any]] = None
    try:
        sampled, _seq = fresh_sample(
            ros,
            ROUTE_LOCOMOTION_STATUS["topic"],
            ROUTE_LOCOMOTION_STATUS["type"],
            ROUTE_LOCOMOTION_STATUS["qos"],
            timeout,
        )
    except VbotError as exc:
        errors["status"] = "{}: {}".format(exc.code.value, exc.message)
        checks["status_fresh"] = _check(False, "没有读到 /locomotion/status")
        checks["posture_standing"] = _check(False, "没有读到姿态")
        checks["motion_idle"] = _check(False, "没有读到运动状态")
    else:
        raw = sampled["sample"]
        where = "/locomotion/status"
        age_ms = int(sampled["age_ms"])
        fresh = age_ms <= status_max_age_ms
        checks["status_fresh"] = _check(
            fresh, "age_ms={} 阈值={}".format(age_ms, status_max_age_ms)
        )
        posture: Optional[int] = None
        motion: Optional[int] = None
        try:
            posture = _integer(raw, "posture", where=where)
        except VbotError as exc:
            errors["posture"] = "{}: {}".format(exc.code.value, exc.message)
        try:
            motion = _integer(raw, "motion", where=where)
        except VbotError as exc:
            errors["motion"] = "{}: {}".format(exc.code.value, exc.message)
        checks["posture_standing"] = _check(
            posture == 1,
            "posture={} ({})".format(posture, POSTURE_NAMES.get(posture))
            if posture is not None
            else "缺失",
        )
        checks["motion_idle"] = _check(
            motion == 0,
            "motion={} ({})".format(motion, MOTION_NAMES.get(motion))
            if motion is not None
            else "缺失",
        )
        status_summary = {
            "posture": posture,
            "posture_name": POSTURE_NAMES.get(posture),
            "motion": motion,
            "motion_name": MOTION_NAMES.get(motion),
            "age_ms": age_ms,
            "fresh": fresh,
            "threshold_ms": status_max_age_ms,
        }

    # 2) /uwb/state：标签在线 + 电量观察期
    uwb_summary: Optional[Dict[str, Any]] = None
    try:
        sampled = ros.wait_sample(
            ROUTE_UWB_STATE["topic"],
            ROUTE_UWB_STATE["type"],
            ROUTE_UWB_STATE["qos"],
            timeout,
        )
    except VbotError as exc:
        errors["uwb_state"] = "{}: {}".format(exc.code.value, exc.message)
        checks["uwb_state_fresh"] = _check(False, "没有读到 /uwb/state")
        checks["tag_connected"] = _check(False, "没有读到标签状态")
        checks["tag_battery_fresh"] = _check(False, "没有读到标签电量")
    else:
        raw = sampled["sample"]
        where = "/uwb/state"
        age_ms = int(sampled["age_ms"])
        state: Optional[int] = None
        try:
            state = _integer(raw, "state", where=where)
        except VbotError as exc:
            errors["uwb_state.state"] = "{}: {}".format(exc.code.value, exc.message)
        checks["uwb_state_fresh"] = _check(
            age_ms <= uwb_state_max_age_ms,
            "age_ms={} 阈值={}".format(age_ms, uwb_state_max_age_ms),
        )
        connected = state in (1, 2)
        checks["tag_connected"] = _check(
            connected,
            "state={} ({})".format(state, UWB_STATE_NAMES.get(state))
            if state is not None
            else "缺失",
        )
        checks["tag_battery_fresh"] = _check(
            age_ms <= uwb_battery_max_age_ms,
            "age_ms={} 阈值={}".format(age_ms, uwb_battery_max_age_ms),
        )
        if state == 1:
            advisories.append(
                "标签 CONNECTED 但尚未 RANGING：quickstart 实机结论是 CONNECTED 也可以提交"
                " ON（ON 本身常常就是启动测距的动作），因此不作为阻断条件；"
                "测距数据要等受理后再观察。"
            )
        if not connected and state is not None:
            advisories.append(
                "标签当前不在 CONNECTED/RANGING（state={}）：UWB 跟随没有可用测距源。".format(state)
            )
        uwb_summary = {
            "state": state,
            "state_name": UWB_STATE_NAMES.get(state),
            "age_ms": age_ms,
            "fresh": age_ms <= uwb_state_max_age_ms,
            "threshold_ms": uwb_state_max_age_ms,
            "battery_max_age_ms": uwb_battery_max_age_ms,
        }

    # 3) 可选：/uwb/data 测距流新鲜度（默认不做，可以在 ON 受理后复查）
    ranging_summary: Optional[Dict[str, Any]] = None
    if include_ranging:
        try:
            sampled = ros.wait_sample(
                ROUTE_UWB_RANGING["topic"],
                ROUTE_UWB_RANGING["type"],
                ROUTE_UWB_RANGING["qos"],
                timeout,
            )
        except VbotError as exc:
            errors["uwb_ranging"] = "{}: {}".format(exc.code.value, exc.message)
            checks["ranging_stream_fresh"] = _check(False, "没有读到 /uwb/data")
        else:
            raw = sampled["sample"]
            age_ms = int(sampled["age_ms"])
            header = raw.get("header")
            header_stamp_ns: Optional[int] = None
            frame_id = ""
            try:
                header_stamp_ns, frame_id = _header_stamp_ns(
                    header if header is not None else {}, where="/uwb/data header"
                )
            except VbotError as exc:
                errors["uwb_ranging.header"] = "{}: {}".format(exc.code.value, exc.message)
            source_known = bool(header_stamp_ns)
            fresh = age_ms <= ranging_max_age_ms
            checks["ranging_stream_fresh"] = _check(
                fresh and source_known,
                "age_ms={} 阈值={} source_time_known={}".format(
                    age_ms, ranging_max_age_ms, source_known
                ),
            )
            if not source_known:
                advisories.append(
                    "/uwb/data 的 header.stamp 未知或为 0：本进程内只能靠接收时间判断新鲜度，"
                    "不能据此宣称源端在更新。"
                )
            ranging_summary = {
                "age_ms": age_ms,
                "fresh": fresh,
                "threshold_ms": ranging_max_age_ms,
                "header_stamp_ns": header_stamp_ns,
                "source_time_known": source_known,
                "frame_id": frame_id,
            }

    ready = bool(checks) and all(item["ok"] for item in checks.values())
    thresholds = {
        "status_age_ms": status_max_age_ms,
        "uwb_state_age_ms": uwb_state_max_age_ms,
        "uwb_battery_age_ms": uwb_battery_max_age_ms,
    }
    if include_ranging:
        thresholds["uwb_ranging_age_ms"] = ranging_max_age_ms
    return {
        "precheck": {
            "ready": ready,
            "checks": checks,
            "errors": errors,
            "advisories": advisories,
            "thresholds_ms": thresholds,
        },
        "status": status_summary,
        "uwb_state": uwb_summary,
        "uwb_ranging": ranging_summary,
        "completion": "observation_only",
        "note": (
            "只读预检：不调用 /function/following、不改变任何模式。设备侧的准备/检查阶段"
            "请用 follow_set(pre_check=True)，那会真正调用服务（completion=observation_only）。"
        ),
    }


# ---------------------------------------------------------------------------
# 跟随 / 领航 / 导航模式开关（L3）
# ---------------------------------------------------------------------------


def _build_follow_request(
    args: Dict[str, Any], *, where: str
) -> Dict[str, Any]:
    """校验参数并构造 ``ControlFollowingRequest``（字段名与 srv 完全一致）。"""
    target_state = _arg_int(
        args, "target_state", field="target_state", low=0, high=1, default=None
    )
    if target_state is None:
        raise VbotError(
            Code.BAD_REQUEST,
            "缺少参数 target_state（0=OFF，1=ON）",
            stage=Stage.PROTOCOL,
            hint="target_state 决定开还是关，必须显式给出（ControlFollowing.srv:2）",
        )
    # mode 默认跟随：quickstart 实机校验过的路径是 ON/OFF 都用 mode=1，
    # 显式传 mode=0 才是文档里的 STOP。
    mode = _arg_int(args, "mode", field="mode", low=0, high=9, default=FOLLOW_MODE_FOLLOWING)
    pre_check = _arg_bool(args, "pre_check", field="pre_check", default=False)
    stop_distance = _arg_float(
        args, "stop_distance", field="stop_distance", default=0.0
    )
    max_xvel = _arg_float(args, "max_xvel", field="max_xvel", default=0.0)
    x = _arg_float(args, "x", field="x", default=0.0)
    y = _arg_float(args, "y", field="y", default=0.0)
    yaw = _arg_float(args, "yaw", field="yaw", default=0.0)
    goal_frame = _arg_text(args, "goal_frame", field="goal_frame", default="")
    prompt = _arg_text(args, "prompt", field="prompt", default="").strip()
    req_id = _arg_text(args, "req_id", field="req_id", default="").strip()

    if stop_distance not in (0.0,) and not (
        STOP_DISTANCE_MIN_M <= stop_distance <= STOP_DISTANCE_MAX_M
    ):
        raise VbotError(
            Code.BAD_REQUEST,
            "stop_distance 只能是 0.0（用设备配置默认）或 {}-{} m：{}".format(
                STOP_DISTANCE_MIN_M, STOP_DISTANCE_MAX_M, stop_distance
            ),
            stage=Stage.PROTOCOL,
            hint="ControlFollowing.srv:24 与 quickstart 的实机校验区间",
        )
    if not 0.0 <= max_xvel <= MAX_XVEL_LIMIT_MPS:
        raise VbotError(
            Code.BAD_REQUEST,
            "max_xvel 必须在 [0.0, {}] 内（<=0 用设备默认）：{}".format(
                MAX_XVEL_LIMIT_MPS, max_xvel
            ),
            stage=Stage.PROTOCOL,
            hint="ControlFollowing.srv:25 注释 0.5 m/s 为默认；>0.5 属未确认行为",
        )
    if goal_frame not in GOAL_FRAMES:
        raise VbotError(
            Code.BAD_REQUEST,
            "goal_frame 只能是 {} 之一：{!r}".format(
                ", ".join(repr(item) for item in GOAL_FRAMES), goal_frame
            ),
            stage=Stage.PROTOCOL,
            hint='ControlFollowing.srv:23：x/y 用全局/世界坐标时传 "global"，默认 "local"',
        )
    if req_id and len(req_id) > REQ_ID_MAX_CHARS:
        raise VbotError(
            Code.BAD_REQUEST,
            "req_id 超过 {} 个字符：{}".format(REQ_ID_MAX_CHARS, len(req_id)),
            stage=Stage.PROTOCOL,
        )
    if pre_check and target_state == 0:
        raise VbotError(
            Code.BAD_REQUEST,
            "pre_check 只用于启动前的准备/检查；target_state=OFF 时没有可检查的启动动作",
            stage=Stage.PROTOCOL,
            hint="quickstart 的 --pre-check 只用于 on；OFF 直接发 pre_check=false",
        )
    if mode in PROMPT_MODES:
        if not prompt:
            raise VbotError(
                Code.BAD_REQUEST,
                "mode={} ({}) 需要 prompt（语义导航指令）".format(
                    mode, FOLLOW_MODE_NAMES.get(mode)
                ),
                stage=Stage.PROTOCOL,
                hint="ControlFollowing.srv:26 / Aorta Request.prompt",
            )
    elif prompt:
        raise VbotError(
            Code.BAD_REQUEST,
            "mode={} ({}) 不使用 prompt，请留空".format(mode, FOLLOW_MODE_NAMES.get(mode)),
            stage=Stage.PROTOCOL,
        )

    if mode == FOLLOW_MODE_NAV_TO_POINT:
        if args.get("x") is None or args.get("y") is None:
            raise VbotError(
                Code.BAD_REQUEST,
                "mode=NAV_TO_POINT 需要显式给出 x、y（米）",
                stage=Stage.PROTOCOL,
                hint="ControlFollowing.srv:20-21：x/y 只在 Nav 模式使用",
            )
    else:
        if any(value != 0.0 for value in (x, y, yaw)):
            raise VbotError(
                Code.BAD_REQUEST,
                "x/y/yaw 只在 mode=NAV_TO_POINT(3) 使用；其他模式必须为 0",
                stage=Stage.PROTOCOL,
                hint="ControlFollowing.srv:20-22",
            )
        if goal_frame:
            raise VbotError(
                Code.BAD_REQUEST,
                "goal_frame 只在 mode=NAV_TO_POINT(3) 使用；其他模式必须为空串",
                stage=Stage.PROTOCOL,
            )
    if max_xvel > 0.0 and mode != FOLLOW_MODE_NAV_TO_POINT:
        raise VbotError(
            Code.BAD_REQUEST,
            "max_xvel 是 NAV_TO_POINT 的前向速度覆盖值；其他模式必须 <= 0",
            stage=Stage.PROTOCOL,
            hint="ControlFollowing.srv:25",
        )
    if target_state == 0 and stop_distance != 0.0:
        raise VbotError(
            Code.BAD_REQUEST,
            "target_state=OFF 不接受 stop_distance 覆盖，请用 0.0",
            stage=Stage.PROTOCOL,
            hint="quickstart 实机规则：OFF 不携带到达阈值覆盖",
        )

    if not req_id:
        suffix = "on" if target_state == 1 else "off"
        req_id = "vbotkit-follow-{}-{}".format(suffix, uuid.uuid4().hex)
    if not pre_check and target_state == 1 and mode == FOLLOW_MODE_STOP:
        raise VbotError(
            Code.BAD_REQUEST,
            "target_state=ON 却带 mode=STOP(0)：语义矛盾，请检查参数",
            stage=Stage.PROTOCOL,
        )

    return {
        "target_state": target_state,
        "mode": mode,
        "req_id": req_id,
        "pre_check": pre_check,
        "x": x,
        "y": y,
        "yaw": yaw,
        "goal_frame": goal_frame,
        "stop_distance": stop_distance,
        "max_xvel": max_xvel,
        "prompt": prompt,
    }


def _parse_follow_response(
    raw: Dict[str, Any], *, where: str = "/function/following 响应"
) -> Dict[str, Any]:
    """解析 ``ControlFollowing.srv`` 响应。

    ROS 只有 ``success``/``message``/``error_code``；``status`` 与 ``warning``
    是 Aorta 侧字段（``locomotion.zh-CN.md:119-121``）。响应里**有就原样暴露**，
    没有就标 ``None`` 并用 ``status_source``/``warning_supported`` 说明来源，
    不用 ``success`` 冒充 ``status``。
    """
    if "success" not in raw:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 缺少字段 'success'".format(where),
            stage=Stage.PROTOCOL,
            hint="字段以 ControlFollowing.srv:30-32 为准",
        )
    success = raw["success"]
    if not isinstance(success, bool):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 'success' 不是布尔值：{!r}".format(where, success),
            stage=Stage.PROTOCOL,
        )
    message = _optional_text(raw, "message", where=where)
    error_code = _integer(raw, "error_code", where=where)

    status: Optional[int] = None
    status_name: Optional[str] = None
    status_source = "absent"
    if raw.get("status") is not None:
        status = _integer(raw, "status", where=where)
        if status not in SERVICE_STATUS_NAMES:
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "{} 的 status 不在 ServiceStatus 域内：{}".format(where, status),
                stage=Stage.PROTOCOL,
                hint="shared/service_common/status.fbs 只有 0-7",
            )
        status_name = SERVICE_STATUS_NAMES[status]
        status_source = "reported"
    elif success:
        # 文档记录的映射：ROS 成功 → ServiceStatus.SUCCESS=0（locomotion.zh-CN.md:120）。
        status = 0
        status_name = SERVICE_STATUS_NAMES[0]
        status_source = "derived_from_success"

    warning = raw.get("warning")
    return {
        "success": success,
        "status": status,
        "status_name": status_name,
        "status_source": status_source,
        "message": message,
        "error_code": error_code,
        "warning": warning,
        "warning_supported": "warning" in raw,
    }


def _completion_for_follow(
    target_state: int, mode: int, pre_check: bool
) -> Tuple[str, str]:
    """按 decisions.md B6 给出完成度语义与说明。"""
    if pre_check:
        return (
            "observation_only",
            "pre_check=true 只执行准备/检查阶段（ControlFollowing.srv:5）；"
            "收到响应即该阶段结束，设备不会因此进入正式模式，正式启动要再发一次"
            " pre_check=false 的请求。",
        )
    if target_state == 0 or mode == FOLLOW_MODE_STOP:
        return (
            "commanded_only",
            "停止/关闭请求已受理；公开接口没有独立的当前跟随状态，"
            "停止效果要用状态流与现场确认，不能只凭 success=true 宣称已停住。",
        )
    return (
        "action_continues",
        "成功回复只表示请求已获确认，不表示已进入跟随或已到达目标"
        "（locomotion.zh-CN.md 跟随与导航章节）；设备会继续执行，需观察"
        " /uwb/state、/uwb/data 或现场效果，且全程现场监护。",
    )


def follow_set(ros: Any, args: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """下发跟随/领航/导航模式（``/function/following``，L3 运动）。

    参数（见 ``ControlFollowing.srv``）：

    - ``target_state``：必填，0=OFF、1=ON；
    - ``mode``：可选，默认 ``FOLLOWING=1``（quickstart 实机路径），显式 0 才是 STOP；
    - ``pre_check``：可选，仅 ON 时有意义，只执行准备/检查阶段；
    - ``stop_distance``：可选，米，0.0 = 设备默认，覆盖值 0.3-5.0；OFF 不接受；
    - ``max_xvel``：可选，m/s，仅 NAV_TO_POINT，<=0 = 设备默认，上限 0.5；
    - ``x``/``y``/``yaw``/``goal_frame``：仅 NAV_TO_POINT；``goal_frame`` 为空 =
      设备默认 local，跨地图导航必须显式 ``"global"``；
    - ``prompt``：仅 6/7/9 模式；
    - ``req_id``：可选，缺省生成 ``vbotkit-follow-{on|off}-<uuid4>``。

    响应里的 ``status``/``message``/``error_code``/``warning`` 原样暴露；ROS 服务
    没有 ``status``/``warning``，结果里标 ``status_source="derived_from_success"``
    与 ``warning_supported=false``。``error_code`` 非 0 或 ``success=false`` 都抛
    ``SERVICE_REJECTED``，**不自动重试**；超时抛 ``AGENT_TIMEOUT``（结果未知）。
    """
    args = dict(args or {})
    where = "/function/following 请求"
    timeout = _timeout_seconds(args, DEFAULT_SERVICE_TIMEOUT_MS)
    request = _build_follow_request(args, where=where)
    raw = ros.call(
        ROUTE_CONTROL_FOLLOWING["name"],
        ROUTE_CONTROL_FOLLOWING["type"],
        request,
        timeout,
    )
    response = _parse_follow_response(raw)
    # 文档映射：Aorta 成功是 ServiceStatus.SUCCESS=0；兼容 ROS 只有 success 的情况。
    # status 存在但不是 0（REJECTED/PARTIAL_SUCCESS/...）都按未受理处理。
    status = response["status"]
    accepted = (
        bool(response["success"]) and response["error_code"] == 0 and status in (None, 0)
    )
    if not accepted:
        rejected_by_status = status not in (None, 0)
        raise VbotError(
            Code.SERVICE_REJECTED,
            "{} 未受理：success={} status={} error_code={} message={!r}".format(
                ROUTE_CONTROL_FOLLOWING["name"],
                response["success"],
                "{} ({})".format(status, response["status_name"])
                if rejected_by_status
                else status,
                response["error_code"],
                response["message"],
            ),
            stage=Stage.SERVICE_CALL,
            retryable=False,
            hint=(
                "status 来自 Aorta ServiceStatus（shared/service_common/status.fbs），"
                "只有 SUCCESS=0 视为受理；error_code 数值域没有公开枚举"
                "（docs/interfaces/locomotion.zh-CN.md）。按 decisions.md B10 不要自动重试，"
                "先只读确认设备状态与并发控制方"
            ),
            detail={"request": request, "response": response},
        )

    completion, completion_note = _completion_for_follow(
        request["target_state"], request["mode"], request["pre_check"]
    )
    notes: List[str] = []
    if response["warning"] is not None:
        notes.append(
            "warning 非空：Aorta 语义是并发控制方冲突，请求仍获遵从；"
            "必须先确认谁在控制设备（App/遥控器/其他程序），再继续下一条运动指令。"
        )
    if request["goal_frame"] == "" and request["mode"] == FOLLOW_MODE_NAV_TO_POINT:
        notes.append(
            '未显式指定 goal_frame，设备按默认局部帧解释 x/y（ControlFollowing.srv:23）；'
            "跨地图导航请传 goal_frame=\"global\"。"
        )
    if request["mode"] == FOLLOW_MODE_CIVIC_NAV:
        notes.append(
            "CIVIC_NAV=9 只存在于 Aorta 共享枚举，ROS 请求没有 source/waypoints 字段"
            "（locomotion.zh-CN.md:113-122），该模式在本桥接层的行为未确认。"
        )
    if request["target_state"] == 0:
        notes.append(
            "OFF 不校验现场姿态与标签在线（quickstart 规则），但要求状态流新鲜；"
            "公开接口没有独立的跟随运行状态可读。"
        )
    return {
        "follow": {
            "request": request,
            "response": response,
            "accepted": True,
            "target_state": request["target_state"],
            "target_state_name": TARGET_STATE_NAMES.get(request["target_state"]),
            "mode": request["mode"],
            "mode_name": FOLLOW_MODE_NAMES.get(request["mode"]),
            "pre_check": request["pre_check"],
            "req_id": request["req_id"],
        },
        "completion": completion,
        "completion_note": completion_note,
        "notes": notes,
    }


# ---------------------------------------------------------------------------
# 导航：先取路径，再以 NAV_TO_POINT 全局坐标下发（L3）
# ---------------------------------------------------------------------------


def _request_path(
    ros: Any, target_name: str, timeout: float
) -> Dict[str, Any]:
    """调用 ``/slam/get_path_to_target`` 取路径；失败抛 ``SERVICE_REJECTED``。"""
    where = "{} 响应".format(ROUTE_GET_PATH_TO_TARGET["name"])
    raw = ros.call(
        ROUTE_GET_PATH_TO_TARGET["name"],
        ROUTE_GET_PATH_TO_TARGET["type"],
        {"target_name": target_name},
        timeout,
    )
    if "success" not in raw:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 缺少字段 'success'".format(where),
            stage=Stage.PROTOCOL,
            hint="字段以 slam_msgs/srv/GetPathToTarget.srv 为准",
        )
    success = raw["success"]
    if not isinstance(success, bool):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 'success' 不是布尔值：{!r}".format(where, success),
            stage=Stage.PROTOCOL,
        )
    message = _optional_text(raw, "message", where=where)
    header = raw.get("header")
    if header is None:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 缺少字段 'header'".format(where),
            stage=Stage.PROTOCOL,
            hint="GetPathToTarget.srv 响应第 3 行是 std_msgs/Header header",
        )
    header_stamp_ns, frame_id = _header_stamp_ns(header, where="{} header".format(where))

    raw_points = raw.get("path_points")
    if not isinstance(raw_points, list):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 'path_points' 不是数组：{!r}".format(where, raw_points),
            stage=Stage.PROTOCOL,
        )
    points: List[Dict[str, float]] = []
    for index, item in enumerate(raw_points):
        if not isinstance(item, dict):
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "{} 的 path_points[{}] 不是 Point 对象：{!r}".format(where, index, item),
                stage=Stage.PROTOCOL,
            )
        point = {
            "x": _finite_number(item, "x", where="{} path_points[{}]".format(where, index)),
            "y": _finite_number(item, "y", where="{} path_points[{}]".format(where, index)),
            "z": _finite_number(item, "z", where="{} path_points[{}]".format(where, index)),
        }
        points.append(point)

    summary = {
        "performed": True,
        "target_name": target_name,
        "success": success,
        "message": message,
        "point_count": len(points),
        "frame_id": frame_id,
        "header_stamp_ns": header_stamp_ns,
        "source_time_known": bool(header_stamp_ns),
        "first_point": points[0] if points else None,
        "last_point": points[-1] if points else None,
        "points": points,
        "note": (
            "path_points 在 head 帧（服务端把地图的 lidar-IMU 帧转换到机身帧，"
            "见 slam_control_service.fbs 注释），不是全局坐标；"
            "成功只代表取到了参考路径，不证明目标可达。"
        ),
    }
    if not success:
        raise VbotError(
            Code.SERVICE_REJECTED,
            "{} 取路径失败：target_name={!r} message={!r}".format(
                ROUTE_GET_PATH_TO_TARGET["name"], target_name, message
            ),
            stage=Stage.SERVICE_CALL,
            retryable=False,
            hint=(
                "按 decisions.md B10 不自动重试；先只读确认地图/定位是否就绪，"
                "并确认 target_name 是设备端已知点位"
            ),
            detail={"response": summary},
        )
    if not points:
        summary["note"] += "本次 path_points 为空：不代表不可达，但也不能作为可达证据。"
    return summary


def nav_go_to(ros: Any, args: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """按目标点导航：先取路径，再以 ``NAV_TO_POINT`` + 全局坐标下发（L3）。

    参数：``x``、``y``（必填，全局坐标系米）、``yaw``（可选，rad，默认 0）、
    ``target_name``（可选，地图点位名，用于先调 ``/slam/get_path_to_target``）、
    ``stop_distance``/``max_xvel``/``pre_check``/``req_id``/``timeout_ms`` 透传。

    决策与未确认项（写进结果而不是假装确认）：

    - ``/slam/get_path_to_target`` 的请求逐字只有 ``target_name`` 一个字段
      （``GetPathToTarget.srv:1``），**没有** x/y 入参；因此"先取路径"只在调用方
      给了 ``target_name`` 时执行，否则 ``path_query.performed=false`` 并说明原因，
      绝不用全局坐标伪造一个 ``target_name``。
    - 给了 ``target_name`` 时，取路径失败会直接抛错、不继续下发导航。
    - 全局坐标按 ``goal_frame="global"`` 下发；NAV_TO_POINT 需要设备已有地图与定位
      就绪（``mapping-localization.zh-CN.md``），本模块不做定位就绪校验。
    - 服务受理不代表到达；完成度固定 ``action_continues``。
    """
    args = dict(args or {})
    where = "nav_go_to"
    if args.get("x") is None or args.get("y") is None:
        raise VbotError(
            Code.BAD_REQUEST,
            "nav_go_to 需要全局目标坐标 x、y（米）",
            stage=Stage.PROTOCOL,
            hint="目标坐标系按 goal_frame='global' 下发；没有坐标时不能导航",
        )
    x = _arg_float(args, "x", field="x")
    y = _arg_float(args, "y", field="y")
    yaw = _arg_float(args, "yaw", field="yaw", default=0.0)
    timeout = _timeout_seconds(args, DEFAULT_SERVICE_TIMEOUT_MS)
    target_name = _arg_text(args, "target_name", field="target_name", default="").strip()

    if target_name:
        path_query = _request_path(ros, target_name, timeout)
    else:
        path_query = {
            "performed": False,
            "target_name": "",
            "reason": (
                "未提供 target_name：slam_msgs/srv/GetPathToTarget.srv 的请求只有 target_name"
                " 一个字段，没有 x/y 入参，无法用全局坐标构造取路径请求；"
                "按 Schema 不伪造点位名。"
            ),
        }

    follow_args: Dict[str, Any] = {
        "target_state": 1,
        "mode": FOLLOW_MODE_NAV_TO_POINT,
        "x": x,
        "y": y,
        "yaw": yaw,
        "goal_frame": "global",
        "timeout_ms": int(round(timeout * 1000)),
    }
    for key in ("stop_distance", "max_xvel", "pre_check", "req_id"):
        if args.get(key) is not None:
            follow_args[key] = args[key]

    result = follow_set(ros, follow_args)
    result["navigation"] = {
        "target": {"x": x, "y": y, "yaw": yaw, "goal_frame": "global"},
        "target_name": target_name,
        "mode": FOLLOW_MODE_NAV_TO_POINT,
        "mode_name": FOLLOW_MODE_NAMES[FOLLOW_MODE_NAV_TO_POINT],
        "note": (
            "NAV_TO_POINT 需要设备已有地图与定位就绪，且不能仅因请求被接受就认为导航已启动"
            "（mapping-localization.zh-CN.md）；受理不表示到达。"
        ),
    }
    result["path_query"] = path_query
    result["notes"] = list(result.get("notes") or [])
    result["notes"].append(
        "导航全程需现场监护；停止方式是发送 target_state=0（follow_set），"
        "safe-stop 不是紧急停机。"
    )
    if not target_name:
        result["notes"].append(
            "path_query.performed=false：本次没有先取路径，导航只按全局坐标下发。"
        )
    return result
