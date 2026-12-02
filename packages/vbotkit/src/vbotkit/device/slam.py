"""Agent 的 SLAM（建图/定位）能力实现。

包含四个函数，全部只依赖 ``RosSession`` 暴露的 ``wait_sample`` / ``call``
两个方法，因此可以用假后端离线测试：

- :func:`slam_status`（L1）：``/slam/status`` + ``/odometry`` 合成一份状态视图
  （模式/里程计/建图/定位枚举数值与名称、当前地图名、关键帧数、机身位姿、
  头部相对机身位姿、两路样本年龄）。
- :func:`slam_set_mode`（L2）：``/slam/set_slam_mode`` 切换里程计/建图/定位，
  结束建图并保存、加载地图并定位都走同一个服务；返回固定
  ``completion="action_continues"``。
- :func:`map_tile`（L1）：``/grid_map/compressed`` 单帧栅格地图 PNG
  （base64 + sha256 + format 元数据解析）。
- :func:`query_map`（L1）：``/slam/query_map`` 地图空间查询（FOV / PIXEL
  两种互斥查询模式，响应 PointCloud2 XYZI 解码）。

事实来源（V1.6.0 上游只读参考，本文件不改动它们）：

- 路由、ROS 名称/类型、QoS 与超时：``schemas/ros2/routes.json``
  （slam.status row 33、slam.odometry row 34、slam.grid_map_compressed row 36、
  slam.set_slam_mode row 37、slam.query_map row 38）。
- 消息与服务字段/枚举：``schemas/ros2/slam_msgs/*``、
  ``schemas/ros2/foxglove_msgs/msg/CompressedImage.msg``、
  ``schemas/ros2/nav_msgs/msg/Odometry.msg``。
- Aorta 侧差异（机身/头部复合位姿、``sensor_timestamp_ns``、
  ``QueryMap`` 的 points/radius 变化）：``schemas/aorta/schemas/...``。
- 行为约束：``docs/guides/mapping-localization.zh-CN.md``；
  ROS/Aorta 字段映射：``docs/interfaces/aorta-ros2.zh-CN.md``。

约定（与 ``features.py`` 一致）：

- 返回结构带 ``age_ms``；过期、缺字段、非数值、NaN/Inf 一律报错，
  不用 0 或默认值顶替（工作区 AGENTS.md 第 1 节“不用假数据掩盖失败”）；
- 服务 ``accepted=true`` 只表示请求入队，不代表模式切换/保存/定位完成，
  最终状态必须用 :func:`slam_status` 等新鲜状态证据核对；
- ROS 侧的 ``/odometry`` 是 ``nav_msgs/msg/Odometry``，不携带 Aorta 的
  ``body_*_in_map`` / ``head_*_in_body`` 成对字段。缺失时不伪造：机身位姿
  显式标注来源，头部位姿标为 ``unavailable``，需要确认时以 ``/tf`` 实测为准。
"""

from __future__ import annotations

import base64
import hashlib
import math
import re
import struct
from typing import Any, Dict, List, Optional, Tuple

from ..errors import Code, Stage, VbotError

# ---------------------------------------------------------------------------
# 路由与 QoS（schemas/ros2/routes.json，V1.6.0）
# ---------------------------------------------------------------------------

#: slam.status（routes.json row 33）：可靠 + transient_local 深度 1，晚加入也能拿到最后一帧。
ROUTE_SLAM_STATUS = {
    "topic": "/slam/status",
    "type": "slam_msgs/msg/SlamStatus",
    "qos": {
        "reliability": "reliable",
        "durability": "transient_local",
        "history": "keep_last",
        "depth": 1,
    },
}

#: slam.odometry（routes.json row 34）：best_effort + volatile 深度 5。
ROUTE_ODOMETRY = {
    "topic": "/odometry",
    "type": "nav_msgs/msg/Odometry",
    "qos": {
        "reliability": "best_effort",
        "durability": "volatile",
        "history": "keep_last",
        "depth": 5,
    },
}

#: slam.grid_map_compressed（routes.json row 36）。
#: 注意 Aorta key 是 ``/slam/grid_map/compressed``，ROS topic 名是 ``/grid_map/compressed``，
#: 这里必须用 ROS 名；``aorta_key`` 仅作溯源注释。
ROUTE_GRID_MAP_COMPRESSED = {
    "topic": "/grid_map/compressed",
    "aorta_key": "/slam/grid_map/compressed",
    "type": "foxglove_msgs/msg/CompressedImage",
    "qos": {
        "reliability": "best_effort",
        "durability": "volatile",
        "history": "keep_last",
        "depth": 1,
    },
}

#: slam.set_slam_mode（routes.json row 37）：single_writer，service.timeout_ms=5000。
SERVICE_SET_SLAM_MODE = {
    "name": "/slam/set_slam_mode",
    "type": "slam_msgs/srv/SetSlamMode",
    "qos": {
        "reliability": "reliable",
        "durability": "volatile",
        "history": "keep_last",
        "depth": 4,
    },
    "timeout_ms": 5000,
    "single_writer": True,
}

#: slam.query_map（routes.json row 38）：single_writer，service.timeout_ms=8000，
#: max_request_bytes=1048576。
SERVICE_QUERY_MAP = {
    "name": "/slam/query_map",
    "type": "slam_msgs/srv/QueryMap",
    "qos": {
        "reliability": "reliable",
        "durability": "volatile",
        "history": "keep_last",
        "depth": 4,
    },
    "timeout_ms": 8000,
    "single_writer": True,
    "max_request_bytes": 1048576,
}

# ---------------------------------------------------------------------------
# 枚举（slam_msgs/msg/SlamStatus.msg；名称保留消息里的常量前缀）
# ---------------------------------------------------------------------------

MODE_NAMES = {
    0: "MODE_UNKNOWN",
    1: "MODE_ODOMETRY",
    2: "MODE_MAPPING",
    3: "MODE_LOCALIZATION",
}
ODOM_STATUS_NAMES = {
    0: "ODOM_STATUS_UNKNOWN",
    1: "ODOM_STATUS_INIT",
    2: "ODOM_STATUS_TRACKING",
    3: "ODOM_STATUS_DEGRADED",
    4: "ODOM_STATUS_LOST",
    5: "ODOM_STATUS_RESETTING",
}
MAP_STATUS_NAMES = {
    0: "MAP_STATUS_IDLE",
    1: "MAP_STATUS_MAPPING",
    2: "MAP_STATUS_LOOP",
    3: "MAP_STATUS_SAVING",
    4: "MAP_STATUS_READY",
    5: "MAP_STATUS_SAVE_FAILED",
}
LOC_STATUS_NAMES = {
    0: "LOC_STATUS_UNKNOWN",
    1: "LOC_STATUS_INIT",
    2: "LOC_STATUS_WAITING",
    3: "LOC_STATUS_TRACKING",
    4: "LOC_STATUS_LOST",
    5: "LOC_STATUS_RELOC",
    6: "LOC_STATUS_RELOC_FAILED",
}
CLOUD_SYNC_STATUS_NAMES = {
    0: "CLOUD_SYNC_IDLE",
    1: "CLOUD_SYNC_UPLOADING",
    2: "CLOUD_SYNC_DONE",
    3: "CLOUD_SYNC_FAILED",
}
GPS_ALIGN_STATUS_NAMES = {
    0: "GPS_ALIGN_DISABLED",
    1: "GPS_ALIGN_ALIGNING",
    2: "GPS_ALIGN_ALIGNED",
}
#: slam_msgs/srv/QueryMap 响应的 error_code。
QUERY_ERROR_NAMES = {
    0: "ERROR_CODE_OK",
    1: "ERROR_CODE_INVALID_ARGUMENT",
    2: "ERROR_CODE_TIME_MISMATCH",
    3: "ERROR_CODE_NO_MAP_DATA",
    4: "ERROR_CODE_INTERNAL",
}
#: Aorta ServiceStatus（ROS srv 响应没有该字段，仅 Aorta 扩展时出现）。
SERVICE_STATUS_NAMES = {
    0: "SUCCESS",
    1: "INVALID_REQUEST",
    2: "TIMEOUT",
    3: "UNAVAILABLE",
    4: "INTERNAL_ERROR",
    5: "REJECTED",
    6: "PARTIAL_SUCCESS",
    7: "CANCELLED",
}

MODE_ODOMETRY = 1
MODE_MAPPING = 2
MODE_LOCALIZATION = 3

QUERY_MODE_FOV = 0
QUERY_MODE_PIXEL = 1
QUERY_MODE_NAMES = {QUERY_MODE_FOV: "FOV", QUERY_MODE_PIXEL: "PIXEL"}

# ---------------------------------------------------------------------------
# 本库校验阈值（不是设备契约，来源写在每个常量后面）
# ---------------------------------------------------------------------------

#: 状态/里程计被视为“当前”的最大样本年龄。上游文档只要求“持续更新”，未给频率，
#: 1500 ms 是本基座的保守默认；调用方可用 ``max_age_ms`` 显式放宽。
DEFAULT_MAX_AGE_MS = 1500
#: 栅格预览是低频快照，放宽到 3000 ms；仍然拒绝明显陈旧的数据。
DEFAULT_MAP_AGE_MS = 3000
#: 两路样本年龄差超过它时加警告（状态与里程计不同刻，不能混读）。
SKEW_WARN_MS = 250
#: 栅格 PNG 上限：protocol.MAX_FRAME_BYTES=8 MiB，base64 膨胀 4/3，留余量取 5 MiB。
#: 与 features.MAX_PHOTO_BYTES 同源理由。
MAX_MAP_PNG_BYTES = 5 * 1024 * 1024
#: QueryMap 请求 max_points 的本库默认值（设备上限未在文档中给出，不可确认）。
DEFAULT_MAX_POINTS = 1000
#: 响应点云最多解码多少个点（避免单帧响应把协议帧撑爆；超出则截断并标记）。
MAX_DECODE_POINTS = 5000
#: 地图名允许字符：字母/数字/下划线/连字符（mapping-localization.zh-CN.md）。
MAP_NAME_PATTERN = re.compile(r"[A-Za-z0-9_-]*\Z")
PNG_MAGIC = b"\x89PNG\r\n\x1a\n"

#: PointCloud2 字段 datatype -> (struct 格式字符, 字节数)。
_POINT_DATATYPES = {
    1: ("b", 1),
    2: ("B", 1),
    3: ("h", 2),
    4: ("H", 2),
    5: ("i", 4),
    6: ("I", 4),
    7: ("f", 4),
    8: ("d", 8),
}


# ---------------------------------------------------------------------------
# 参数与设备载荷的数值校验
# ---------------------------------------------------------------------------


def _args(args: Optional[Dict[str, Any]]) -> Dict[str, Any]:
    if args is None:
        return {}
    if not isinstance(args, dict):
        raise VbotError(
            Code.BAD_REQUEST,
            "参数必须是对象，收到 {!r}".format(type(args).__name__),
            stage=Stage.PROTOCOL,
        )
    return args


def _int_arg(
    args: Dict[str, Any], key: str, default: int, low: int, high: int
) -> int:
    raw = args.get(key, default)
    if isinstance(raw, bool) or not isinstance(raw, int):
        raise VbotError(
            Code.BAD_REQUEST,
            "{} 必须是整数，收到 {!r}".format(key, raw),
            stage=Stage.PROTOCOL,
        )
    if not low <= raw <= high:
        raise VbotError(
            Code.BAD_REQUEST,
            "{} 超出范围 [{}, {}]：{}".format(key, low, high, raw),
            stage=Stage.PROTOCOL,
        )
    return raw


def _number_arg(
    args: Dict[str, Any], key: str, default: Optional[float]
) -> Optional[float]:
    raw = args.get(key, default)
    if isinstance(raw, bool) or not isinstance(raw, (int, float)):
        raise VbotError(
            Code.BAD_REQUEST,
            "{} 必须是数值，收到 {!r}".format(key, raw),
            stage=Stage.PROTOCOL,
        )
    number = float(raw)
    if math.isnan(number) or math.isinf(number):
        raise VbotError(
            Code.BAD_REQUEST,
            "{} 是非有限值".format(key),
            stage=Stage.PROTOCOL,
        )
    return number


def _bool_arg(args: Dict[str, Any], key: str, default: bool) -> bool:
    raw = args.get(key, default)
    if not isinstance(raw, bool):
        raise VbotError(
            Code.BAD_REQUEST,
            "{} 必须是布尔值，收到 {!r}".format(key, raw),
            stage=Stage.PROTOCOL,
        )
    return raw


def _timeout_seconds(args: Dict[str, Any], default_ms: int) -> float:
    return _int_arg(args, "timeout_ms", default_ms, 100, 60000) / 1000.0


def _nonfinite_marker(value: Any) -> Optional[str]:
    """``to_jsonable`` 把 NaN/Inf 记成 ``{"nonfinite": ...}``，这里取回标记。"""
    if isinstance(value, dict) and "nonfinite" in value:
        return str(value["nonfinite"])
    return None


def _finite_field(
    container: Dict[str, Any], key: str, *, where: str
) -> float:
    """读取设备载荷里必需的有限数值；缺失/非数值/NaN/Inf 都算协议错误。"""
    if not isinstance(container, dict):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 不是对象".format(where),
            stage=Stage.PROTOCOL,
        )
    if key not in container:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 缺少字段 {!r}".format(where, key),
            stage=Stage.PROTOCOL,
            hint="字段名以匹配版本的消息定义为准",
        )
    value = container[key]
    marker = _nonfinite_marker(value)
    if marker:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 {!r} 是非有限值 {}".format(where, key, marker),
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


def _optional_finite_field(
    container: Dict[str, Any], key: str, *, where: str
) -> Optional[float]:
    """可选数值字段：缺失返回 None，存在但不是有限数值仍然报错。"""
    if key not in container or container.get(key) is None:
        return None
    return _finite_field(container, key, where=where)


def _int_field(
    container: Dict[str, Any],
    key: str,
    *,
    where: str,
    required: bool = True,
    low: Optional[int] = None,
) -> Optional[int]:
    if key not in container or container.get(key) is None:
        if required:
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "{} 缺少字段 {!r}".format(where, key),
                stage=Stage.PROTOCOL,
            )
        return None
    value = container[key]
    if isinstance(value, bool) or not isinstance(value, int):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 {!r} 不是整数：{!r}".format(where, key, value),
            stage=Stage.PROTOCOL,
        )
    if low is not None and value < low:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 {!r} 小于 {}：{!r}".format(where, key, low, value),
            stage=Stage.PROTOCOL,
        )
    return value


def _text_field(
    container: Dict[str, Any], key: str, *, where: str, required: bool = True
) -> Optional[str]:
    if key not in container or container.get(key) is None:
        if required:
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "{} 缺少字段 {!r}".format(where, key),
                stage=Stage.PROTOCOL,
            )
        return None
    value = container[key]
    if not isinstance(value, str):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 {!r} 不是字符串：{!r}".format(where, key, value),
            stage=Stage.PROTOCOL,
        )
    return value


def _enum_field(
    container: Dict[str, Any],
    key: str,
    names: Dict[int, str],
    *,
    where: str,
    warnings: List[str],
) -> Dict[str, Any]:
    """读取枚举字段为 ``{"value", "name"}``；未知数值按原样返回并加警告。"""
    if key not in container:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 缺少字段 {!r}".format(where, key),
            stage=Stage.PROTOCOL,
            hint="字段名以匹配版本的 SlamStatus 定义为准",
        )
    value = container[key]
    if isinstance(value, bool) or not isinstance(value, int):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 {!r} 不是整数枚举：{!r}".format(where, key, value),
            stage=Stage.PROTOCOL,
        )
    if value not in names:
        warnings.append(
            "{} 的 {!r} 是上游 Schema 未定义的枚举值 {}，按原样返回".format(
                where, key, value
            )
        )
        return {"value": value, "name": "UNKNOWN_{}".format(value), "known": False}
    return {"value": value, "name": names[value], "known": True}


def _binary_payload(value: Any, *, where: str) -> bytes:
    """把 bytes / base64 字符串 / ``{"bytes_b64"}`` 还原成原始字节。"""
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
                "{} 不是合法 base64".format(where),
                stage=Stage.PROTOCOL,
            )
    if isinstance(value, dict):
        marker = _nonfinite_marker(value)
        if marker:
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "{} 是非有限值 {}".format(where, marker),
                stage=Stage.PROTOCOL,
            )
        encoded = value.get("bytes_b64")
        if encoded is not None:
            return _binary_payload(encoded, where=where)
        length = value.get("bytes_len")
        if length:
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "{} 只有长度（{} 字节）没有内容".format(where, length),
                stage=Stage.PROTOCOL,
                hint="转换层把字节丢掉了；检查 ros.to_jsonable 的字节序列处理",
            )
    raise VbotError(
        Code.PROTOCOL_ERROR,
        "{} 无法识别的二进制载荷类型 {!r}".format(where, type(value).__name__),
        stage=Stage.PROTOCOL,
    )


# ---------------------------------------------------------------------------
# 样本时间戳与新鲜度
# ---------------------------------------------------------------------------


def _stamp_ns_from(node: Dict[str, Any], *, where: str) -> int:
    """把 ``builtin_interfaces/Time``（sec/secs + nanosec/nsecs）换成纳秒。"""
    sec = node.get("sec", node.get("secs"))
    nsec = node.get("nanosec", node.get("nsecs"))
    if sec is None or nsec is None:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 时间戳缺少 sec/nanosec".format(where),
            stage=Stage.PROTOCOL,
        )
    if isinstance(sec, bool) or not isinstance(sec, int):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 时间戳 sec 不是整数：{!r}".format(where, sec),
            stage=Stage.PROTOCOL,
        )
    if isinstance(nsec, bool) or not isinstance(nsec, int):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 时间戳 nanosec 不是整数：{!r}".format(where, nsec),
            stage=Stage.PROTOCOL,
        )
    if sec < 0 or not 0 <= nsec < 1000000000:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 时间戳越界：sec={} nanosec={}".format(where, sec, nsec),
            stage=Stage.PROTOCOL,
        )
    return sec * 1000000000 + nsec


def _header_stamp_ns(sample: Dict[str, Any], *, where: str) -> int:
    header = sample.get("header")
    if not isinstance(header, dict):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 缺少 header.stamp".format(where),
            stage=Stage.PROTOCOL,
        )
    stamp = header.get("stamp")
    if not isinstance(stamp, dict):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 缺少 header.stamp".format(where),
            stage=Stage.PROTOCOL,
        )
    stamp_ns = _stamp_ns_from(stamp, where=where + ".header.stamp")
    if stamp_ns <= 0:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 header.stamp 为零（消息未打时间戳）".format(where),
            stage=Stage.PROTOCOL,
            hint="时间戳为零无法判断状态新旧；检查发布端是否填 header",
        )
    return stamp_ns


def _optional_header_stamp_ns(
    sample: Dict[str, Any], *, where: str
) -> Optional[int]:
    """可选 header.stamp：整段缺失返回 None；存在但格式非法仍然报错。"""
    header = sample.get("header")
    if not isinstance(header, dict):
        return None
    stamp = header.get("stamp")
    if not isinstance(stamp, dict):
        return None
    stamp_ns = _stamp_ns_from(stamp, where=where + ".header.stamp")
    return stamp_ns if stamp_ns > 0 else None


def _take_sample(
    ros: Any,
    route: Dict[str, Any],
    timeout: float,
    max_age_ms: int,
) -> Tuple[Dict[str, Any], int]:
    """取一帧样本，并强制新鲜度与后端返回结构校验。"""
    sampled = ros.wait_sample(route["topic"], route["type"], route["qos"], timeout)
    where = route["topic"]
    if not isinstance(sampled, dict) or "sample" not in sampled:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的采样结果缺少 sample 字段".format(where),
            stage=Stage.PROTOCOL,
        )
    age_raw = sampled.get("age_ms")
    if isinstance(age_raw, bool) or not isinstance(age_raw, int) or age_raw < 0:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 age_ms 不是非负整数：{!r}".format(where, age_raw),
            stage=Stage.PROTOCOL,
        )
    if age_raw > max_age_ms:
        raise VbotError(
            Code.STREAM_GAP,
            "{} 最近一帧已是 {} ms 前（上限 {} ms）".format(
                where, age_raw, max_age_ms
            ),
            stage=Stage.TRANSPORT,
            hint="确认 slam 节点在发布；过期样本不能当作当前状态，必要时显式放宽 max_age_ms",
            detail={
                "topic": where,
                "age_ms": age_raw,
                "max_age_ms": max_age_ms,
            },
        )
    sample = sampled["sample"]
    if not isinstance(sample, dict):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的样本不是对象".format(where),
            stage=Stage.PROTOCOL,
        )
    return sample, age_raw


# ---------------------------------------------------------------------------
# 位姿
# ---------------------------------------------------------------------------


def _vector3(container: Dict[str, Any], key: str, *, where: str, dims: str) -> Dict[str, float]:
    node = container.get(key)
    if not isinstance(node, dict):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 {!r} 不是对象".format(where, key),
            stage=Stage.PROTOCOL,
        )
    return {
        dim: _finite_field(node, dim, where=where + "." + key) for dim in dims
    }


def _pose_from_pairs(
    sample: Dict[str, Any],
    position_key: str,
    orientation_key: str,
    *,
    where: str,
) -> Dict[str, Dict[str, float]]:
    """读取成对出现的 position/orientation 复合字段（缺一即报错）。"""
    missing = [
        key
        for key in (position_key, orientation_key)
        if sample.get(key) is None
    ]
    if missing:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的成对位姿字段缺失：{}".format(where, "、".join(missing)),
            stage=Stage.PROTOCOL,
            hint="上游 Schema 要求 position/orientation 成对发布，不得只用其中一半",
        )
    return {
        "position": _vector3(sample, position_key, where=where, dims="xyz"),
        "orientation": _vector3(
            sample, orientation_key, where=where, dims="xyzw"
        ),
    }


def _nav_msgs_pose(
    odometry: Dict[str, Any], *, where: str
) -> Dict[str, Dict[str, float]]:
    """读取 ``nav_msgs/msg/Odometry`` 的 ``pose.pose`` 位姿。"""
    pose_wrapper = odometry.get("pose")
    if not isinstance(pose_wrapper, dict) or not isinstance(
        pose_wrapper.get("pose"), dict
    ):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 缺少 pose.pose（nav_msgs/msg/Odometry）".format(where),
            stage=Stage.PROTOCOL,
        )
    pose = pose_wrapper["pose"]
    return {
        "position": _vector3(pose, "position", where=where + ".pose.pose", dims="xyz"),
        "orientation": _vector3(
            pose, "orientation", where=where + ".pose.pose", dims="xyzw"
        ),
    }


def _quaternion_norm(pose: Dict[str, Dict[str, float]]) -> float:
    orientation = pose["orientation"]
    return math.sqrt(
        sum(orientation[dim] * orientation[dim] for dim in "xyzw")
    )


# ---------------------------------------------------------------------------
# L1：状态合成
# ---------------------------------------------------------------------------


def slam_status(
    ros: Any, args: Optional[Dict[str, Any]] = None
) -> Dict[str, Any]:
    """合成一帧 SLAM 状态（``/slam/status`` + ``/odometry``）。

    返回::

        {
          "status": {...},          # 模式/里程计/建图/定位枚举数值+名称、地图名等
          "odometry": {...},        # 机身相对地图位姿、头部相对机身位姿（可能不可用）
          "localization_ready": bool,
          "age_ms": int,            # 两路样本年龄的较大值
          "ages_ms": {...},
          "skew_ms": int,
          "warnings": [...],
        }

    两路样本分别校验收敛时间（默认 1500 ms，可用 ``max_age_ms`` 调整）；
    任何必填字段缺失、非数值或 NaN/Inf 都抛 ``PROTOCOL_ERROR``，不给默认值。
    """
    args = _args(args)
    timeout = _timeout_seconds(args, 5000)
    max_age_ms = _int_arg(args, "max_age_ms", DEFAULT_MAX_AGE_MS, 100, 60000)

    status_raw, status_age = _take_sample(
        ros, ROUTE_SLAM_STATUS, timeout, max_age_ms
    )
    odometry_raw, odometry_age = _take_sample(
        ros, ROUTE_ODOMETRY, timeout, max_age_ms
    )

    warnings: List[str] = []
    where = "/slam/status"

    # --- 状态枚举：数值 + 名称 ------------------------------------------------
    mode = _enum_field(
        status_raw, "operation_mode", MODE_NAMES, where=where, warnings=warnings
    )
    odom_status = _enum_field(
        status_raw, "odom_status", ODOM_STATUS_NAMES, where=where, warnings=warnings
    )
    map_status = _enum_field(
        status_raw, "map_status", MAP_STATUS_NAMES, where=where, warnings=warnings
    )
    loc_status = _enum_field(
        status_raw, "loc_status", LOC_STATUS_NAMES, where=where, warnings=warnings
    )

    status_stamp_ns = _header_stamp_ns(status_raw, where=where)
    current_map_name = _text_field(status_raw, "current_map_name", where=where)
    num_keyframes = _int_field(
        status_raw, "num_keyframes", where=where, low=0
    )

    # 其余诊断字段：存在则校验并带出，缺失返回 None（不补 0）。
    cloud_sync_status = None
    if "cloud_sync_status" in status_raw:
        cloud_sync_status = _enum_field(
            status_raw,
            "cloud_sync_status",
            CLOUD_SYNC_STATUS_NAMES,
            where=where,
            warnings=warnings,
        )
    gps_align_status = None
    if "gps_align_status" in status_raw:
        gps_align_status = _enum_field(
            status_raw,
            "gps_align_status",
            GPS_ALIGN_STATUS_NAMES,
            where=where,
            warnings=warnings,
        )

    status_view: Dict[str, Any] = {
        "operation_mode": mode,
        "odom_status": odom_status,
        "odom_status_seq": _int_field(
            status_raw, "odom_status_seq", where=where, required=False, low=0
        ),
        "map_status": map_status,
        "loc_status": loc_status,
        "tracking_quality": _optional_finite_field(
            status_raw, "tracking_quality", where=where
        ),
        "current_map_name": current_map_name,
        "num_keyframes": num_keyframes,
        "header_stamp_ns": status_stamp_ns,
        # ROS SlamStatus 没有 sensor_timestamp_ns 字段（Aorta 才有），
        # 这里显式说明来源，避免把 header.stamp 当成传感器时间。
        "sensor_timestamp_ns": status_stamp_ns,
        "sensor_timestamp_source": "header.stamp（ROS SlamStatus 无 sensor_timestamp_ns）",
        "diagnostics": {
            "map_id": _int_field(
                status_raw, "map_id", where=where, required=False, low=0
            ),
            "context": _text_field(
                status_raw, "context", where=where, required=False
            ),
            "num_landmarks": _int_field(
                status_raw, "num_landmarks", where=where, required=False, low=0
            ),
            "mileage": _optional_finite_field(
                status_raw, "mileage", where=where
            ),
            "accumulated_mileage": _optional_finite_field(
                status_raw, "accumulated_mileage", where=where
            ),
            "process_time": _optional_finite_field(
                status_raw, "process_time", where=where
            ),
            "cpu_usage": _optional_finite_field(
                status_raw, "cpu_usage", where=where
            ),
            "mem_usage": _optional_finite_field(
                status_raw, "mem_usage", where=where
            ),
            "cloud_sync_status": cloud_sync_status,
            "cloud_sync_map_name": _text_field(
                status_raw, "cloud_sync_map_name", where=where, required=False
            ),
            "gps_align_status": gps_align_status,
            "units_note": "ROS SlamStatus 未注释单位，按原始数值返回",
        },
    }

    # --- 里程计：机身/头部位姿 ------------------------------------------------
    odom_where = "/odometry"
    body_position_key = "body_position_in_map"
    body_orientation_key = "body_orientation_in_map"
    head_position_key = "head_position_in_body"
    head_orientation_key = "head_orientation_in_body"

    if body_position_key in odometry_raw or body_orientation_key in odometry_raw:
        body_in_map = _pose_from_pairs(
            odometry_raw,
            body_position_key,
            body_orientation_key,
            where=odom_where,
        )
        body_in_map_source = (
            "body_position_in_map+body_orientation_in_map（Aorta 复合字段）"
        )
    else:
        body_in_map = _nav_msgs_pose(odometry_raw, where=odom_where)
        body_in_map_source = "nav_msgs/msg/Odometry.pose.pose"
        warnings.append(
            "ROS /odometry 是 nav_msgs/msg/Odometry，未携带 Aorta 的成对 "
            "body_position_in_map/body_orientation_in_map；body_in_map 取 "
            "pose.pose 并标注来源，是否等于机身位姿需用 /tf 实机核对"
            "（mapping-localization.zh-CN.md 明确警告主位姿不一定是机身位姿）"
        )

    if head_position_key in odometry_raw or head_orientation_key in odometry_raw:
        head_in_body = _pose_from_pairs(
            odometry_raw,
            head_position_key,
            head_orientation_key,
            where=odom_where,
        )
        head_in_body_status = "available"
    else:
        head_in_body = None
        head_in_body_status = "unavailable"
        warnings.append(
            "ROS /odometry（nav_msgs/msg/Odometry）不含 head_*_in_body；"
            "需要头部相对机身位姿时以 /tf 实测为准，本函数不推算、不伪造"
        )

    odom_stamp_ns = _optional_header_stamp_ns(odometry_raw, where=odom_where)
    if odom_stamp_ns is None:
        warnings.append("/odometry 的 header.stamp 缺失或为零，无法核对里程计时间戳")

    quaternion_norm = _quaternion_norm(body_in_map)
    if not math.isclose(quaternion_norm, 1.0, rel_tol=0.0, abs_tol=0.1):
        warnings.append(
            "body_in_map 四元数模长为 {:.4f}（期望≈1），发布端可能未归一化".format(
                quaternion_norm
            )
        )

    odometry_view = {
        "body_in_map": body_in_map,
        "body_in_map_source": body_in_map_source,
        "head_in_body": head_in_body,
        "head_in_body_status": head_in_body_status,
        "header_stamp_ns": odom_stamp_ns,
    }

    # --- 派生结论：定位就绪证据 ----------------------------------------------
    # 上游文档：定位就绪 = operation_mode=3 + loc_status=3 + odom_status=2 + 里程计持续更新。
    ready = (
        mode["value"] == MODE_LOCALIZATION
        and loc_status["value"] == 3
        and odom_status["value"] == 2
    )

    skew_ms = abs(status_age - odometry_age)
    if skew_ms > SKEW_WARN_MS:
        warnings.append(
            "状态（{} ms）与里程计（{} ms）样本年龄相差 {} ms，"
            "两者不是同一刻的数据，不要跨样本混读".format(
                status_age, odometry_age, skew_ms
            )
        )

    return {
        "status": status_view,
        "odometry": odometry_view,
        "localization_ready": ready,
        "age_ms": max(status_age, odometry_age),
        "ages_ms": {"status": status_age, "odometry": odometry_age},
        "skew_ms": skew_ms,
        "warnings": warnings,
    }


# ---------------------------------------------------------------------------
# L2：模式切换 / 保存 / 加载
# ---------------------------------------------------------------------------


def _mode_intent(
    mode: int, map_name: str, request_reloc: bool, warnings: List[str]
) -> Dict[str, Any]:
    """把 (mode, map_name) 组合分类成文档定义的四种语义。"""
    if mode == MODE_ODOMETRY:
        # 文档：里程计模式命令为 {"mode":1,"map_name":""}，
        # 且“不要在里程计模式下用空 map_name 选地图”。
        if not map_name:
            intent = "enter_odometry"
            expected = {
                "operation_mode": {
                    "value": MODE_ODOMETRY,
                    "name": MODE_NAMES[MODE_ODOMETRY],
                }
            }
            notes = [
                "进入纯里程计模式，不建图也不定位",
                "文档命令为 {\"mode\":1,\"map_name\":\"\"}；空地图名在该模式下只表示“不选地图”",
            ]
        else:
            raise VbotError(
                Code.BAD_REQUEST,
                "mode=1（里程计）不接受 map_name：{!r}".format(map_name),
                stage=Stage.PROTOCOL,
                hint="ROS/Aorta 注释与 mapping-localization.zh-CN.md 都把 map_name 留给 mode=2/3；"
                "不带 map_name 才能进入里程计模式",
            )
    elif mode == MODE_MAPPING:
        if map_name:
            intent = "stop_mapping_and_save"
            expected = {
                "operation_mode": {
                    "value": MODE_MAPPING,
                    "name": MODE_NAMES[MODE_MAPPING],
                },
                "map_status": {"value": 4, "name": MAP_STATUS_NAMES[4]},
                "current_map_name": map_name,
            }
            notes = [
                "mode=2 + 非空 map_name：结束当前建图并保存为 /app_param/map/{}".format(
                    map_name
                ),
                "保存完成后设备会自动转入定位验证，此时不要立即再发定位/保存请求",
                "完成证据：后续新鲜状态里 map_status=READY(4) 且 current_map_name 与请求一致；"
                "map_status=SAVE_FAILED(5) 才是失败",
            ]
        else:
            intent = "start_mapping"
            expected = {
                "operation_mode": {
                    "value": MODE_MAPPING,
                    "name": MODE_NAMES[MODE_MAPPING],
                },
                "map_status": {"value": 1, "name": MAP_STATUS_NAMES[1]},
            }
            notes = [
                "mode=2 + 空 map_name：进入建图；随后可用 mode=2 + 非空 map_name 结束并保存",
                "建图期间设备可能在移动/被人牵引，需要现场监护与安全环境（AGENTS.md 第 8 节）",
                "同一时间只保留一个未完成的模式/保存请求，先读新鲜状态再发下一条",
            ]
    elif mode == MODE_LOCALIZATION:
        if map_name:
            intent = "load_map_and_localize"
            expected = {
                "operation_mode": {
                    "value": MODE_LOCALIZATION,
                    "name": MODE_NAMES[MODE_LOCALIZATION],
                },
                "loc_status": {"value": 3, "name": LOC_STATUS_NAMES[3]},
                "current_map_name": map_name,
            }
            notes = [
                "mode=3 + 非空 map_name：加载该地图并进入定位",
                "完成证据：operation_mode=3 + loc_status=TRACKING(3) + odom_status=TRACKING(2) + "
                "里程计持续更新，且 current_map_name 与请求一致",
            ]
        else:
            intent = "reuse_loaded_map"
            expected = {
                "operation_mode": {
                    "value": MODE_LOCALIZATION,
                    "name": MODE_NAMES[MODE_LOCALIZATION],
                },
                "loc_status": {"value": 3, "name": LOC_STATUS_NAMES[3]},
            }
            notes = [
                "mode=3 + 空 map_name：复用当前已加载地图，仅当机器人已经定位且地图已加载时允许",
                "调用前先用 slam_status 确认 operation_mode=3、loc_status=3、current_map_name 非空",
            ]
    else:  # pragma: no cover - 上层已校验 range
        raise VbotError(
            Code.BAD_REQUEST,
            "未知的 mode：{!r}".format(mode),
            stage=Stage.PROTOCOL,
        )

    if request_reloc and mode != MODE_LOCALIZATION:
        warnings.append(
            "request_reloc=true 只在进入定位（mode=3）的文档示例中出现；"
            "本库原样透传，设备是否忽略该组合未确认"
        )
    return {"intent": intent, "expected_status": expected, "notes": notes}


def _check_map_name(raw: Any) -> str:
    if raw is None:
        return ""
    if not isinstance(raw, str):
        raise VbotError(
            Code.BAD_REQUEST,
            "map_name 必须是字符串，收到 {!r}".format(type(raw).__name__),
            stage=Stage.PROTOCOL,
        )
    if not MAP_NAME_PATTERN.match(raw):
        raise VbotError(
            Code.BAD_REQUEST,
            "map_name 含非法字符：{!r}".format(raw),
            stage=Stage.PROTOCOL,
            hint="地图名只允许字母、数字、下划线、连字符（mapping-localization.zh-CN.md）；"
            "非空 map_name 不是文件路径",
        )
    return raw


def slam_set_mode(
    ros: Any, args: Optional[Dict[str, Any]] = None
) -> Dict[str, Any]:
    """切换里程计/建图/定位模式（``/slam/set_slam_mode``，L2）。

    参数：``mode``（1=里程计、2=建图、3=定位，必填）、``map_name``（空或
    字母/数字/下划线/连字符）、``request_reloc``、``client_id``、
    ``client_req_id``、``timeout_ms``（默认 5000，来自 routes.json）。

    返回 ``request``/``response``/``intent``/``expected_status``/``notes``，
    并固定 ``completion="action_continues"``：``accepted=true`` 只代表请求
    入队，模式切换、地图保存、重定位完成都必须再用 :func:`slam_status`
    的后续新鲜状态核对。``accepted=false`` 或 Aorta 扩展 ``status != 0``
    抛 ``SERVICE_REJECTED``。
    """
    args = _args(args)
    timeout = _timeout_seconds(args, SERVICE_SET_SLAM_MODE["timeout_ms"])

    mode_raw = args.get("mode")
    if mode_raw is None:
        raise VbotError(
            Code.BAD_REQUEST,
            "缺少 mode 参数（1=里程计、2=建图、3=定位）",
            stage=Stage.PROTOCOL,
        )
    mode = _int_arg(args, "mode", 0, 0, 255)
    if mode not in (MODE_ODOMETRY, MODE_MAPPING, MODE_LOCALIZATION):
        raise VbotError(
            Code.BAD_REQUEST,
            "mode 只能是 1（里程计）、2（建图）、3（定位），收到 {}".format(mode),
            stage=Stage.PROTOCOL,
            hint="SlamStatus 的 MODE_* 枚举：0 是 UNKNOWN，不是可下发值",
        )

    map_name = _check_map_name(args.get("map_name", ""))
    request_reloc = _bool_arg(args, "request_reloc", False)

    warnings: List[str] = []
    intent = _mode_intent(mode, map_name, request_reloc, warnings)

    fields: Dict[str, Any] = {
        "mode": mode,
        "map_name": map_name,
        "request_reloc": request_reloc,
    }
    client_id = args.get("client_id")
    if client_id is not None:
        if not isinstance(client_id, str):
            raise VbotError(
                Code.BAD_REQUEST,
                "client_id 必须是字符串",
                stage=Stage.PROTOCOL,
            )
        if client_id:
            fields["client_id"] = client_id
    client_req_id = args.get("client_req_id")
    if client_req_id is not None:
        if isinstance(client_req_id, bool) or not isinstance(client_req_id, int):
            raise VbotError(
                Code.BAD_REQUEST,
                "client_req_id 必须是非负整数",
                stage=Stage.PROTOCOL,
            )
        if client_req_id < 0:
            raise VbotError(
                Code.BAD_REQUEST,
                "client_req_id 必须是非负整数",
                stage=Stage.PROTOCOL,
            )
        fields["client_req_id"] = client_req_id

    response = ros.call(
        SERVICE_SET_SLAM_MODE["name"],
        SERVICE_SET_SLAM_MODE["type"],
        fields,
        timeout,
    )
    if not isinstance(response, dict):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 响应不是对象".format(SERVICE_SET_SLAM_MODE["name"]),
            stage=Stage.PROTOCOL,
        )

    accepted = response.get("accepted")
    if not isinstance(accepted, bool):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 响应缺少布尔 accepted（收到 {!r}）".format(
                SERVICE_SET_SLAM_MODE["name"], accepted
            ),
            stage=Stage.PROTOCOL,
            hint="SetSlamMode 响应字段：accepted/message/server_task_id",
        )

    response_view: Dict[str, Any] = {
        "accepted": accepted,
        "message": _text_field(
            response, "message", where=SERVICE_SET_SLAM_MODE["name"], required=False
        )
        or "",
        "server_task_id": _int_field(
            response,
            "server_task_id",
            where=SERVICE_SET_SLAM_MODE["name"],
            required=False,
            low=0,
        ),
    }
    # Aorta 扩展：ROS srv 没有 status 字段；存在时按 ServiceStatus 解释。
    status_raw = response.get("status")
    if status_raw is not None:
        if isinstance(status_raw, bool) or not isinstance(status_raw, int):
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "set_slam_mode 响应的 status 不是整数：{!r}".format(status_raw),
                stage=Stage.PROTOCOL,
            )
        response_view["status"] = {
            "value": status_raw,
            "name": SERVICE_STATUS_NAMES.get(status_raw, "UNKNOWN_{}".format(status_raw)),
        }

    rejected = (not accepted) or (
        "status" in response_view and response_view["status"]["value"] != 0
    )
    if rejected:
        raise VbotError(
            Code.SERVICE_REJECTED,
            "{} 拒绝了 mode={} map_name={!r} 的请求".format(
                SERVICE_SET_SLAM_MODE["name"], mode, map_name
            ),
            stage=Stage.SERVICE_CALL,
            hint="读取 message 与当前新鲜状态后再决定是否重试；不要盲目重发模式切换",
            detail={"request": fields, "response": response_view},
        )

    notes = list(intent["notes"])
    notes.extend(
        [
            "accepted=true 只表示请求入队；operation_mode 可能先显示目标模式，"
            "以随后收到的状态为准",
            "同一时间只保留一个未完成的模式/保存请求；重复下发可能导致设备侧忙或结果未知",
        ]
    )
    if SERVICE_SET_SLAM_MODE.get("single_writer"):
        notes.append("该服务在 routes.json 标记 single_writer，不要与其他写入方并发调用")

    return {
        "request": fields,
        "response": response_view,
        "intent": intent["intent"],
        "completion": "action_continues",
        "accepted_means": "请求已入队，不代表模式切换/保存/定位完成",
        "expected_status": intent["expected_status"],
        "notes": notes,
        "warnings": warnings,
    }


# ---------------------------------------------------------------------------
# L1：栅格地图 PNG 预览
# ---------------------------------------------------------------------------


def _parse_grid_format(raw: Any, *, where: str, warnings: List[str]) -> Dict[str, Any]:
    """解析 ``png;resolution=...;x_min=...;y_min=...`` 形式的 format 字符串。"""
    if not isinstance(raw, str):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 format 不是字符串：{!r}".format(where, raw),
            stage=Stage.PROTOCOL,
        )
    if not raw.strip():
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 format 为空".format(where),
            stage=Stage.PROTOCOL,
            hint="SLAM 栅格图 format 至少应包含媒体类型（png）",
        )
    parts = [part.strip() for part in raw.split(";")]
    media_type = parts[0].lower()
    metadata: Dict[str, Any] = {"resolution": None, "x_min": None, "y_min": None}
    extras: Dict[str, str] = {}
    for part in parts[1:]:
        if not part:
            continue
        if "=" not in part:
            warnings.append(
                "{} 的 format 片段 {!r} 不是 key=value，已忽略".format(where, part)
            )
            continue
        key, _, value = part.partition("=")
        key = key.strip()
        value = value.strip()
        if key in ("resolution", "x_min", "y_min"):
            try:
                metadata[key] = float(value)
            except ValueError:
                raise VbotError(
                    Code.PROTOCOL_ERROR,
                    "{} 的 format 里 {} 不是数值：{!r}".format(where, key, value),
                    stage=Stage.PROTOCOL,
                ) from None
            if math.isnan(metadata[key]) or math.isinf(metadata[key]):
                raise VbotError(
                    Code.PROTOCOL_ERROR,
                    "{} 的 format 里 {} 是非有限值".format(where, key),
                    stage=Stage.PROTOCOL,
                )
        else:
            extras[key] = value

    if media_type != "png":
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 format 媒体类型是 {!r}，SLAM 栅格图应为 png".format(
                where, media_type
            ),
            stage=Stage.PROTOCOL,
            hint="CompressedImage.format 首段是媒体类型；栅格地图文档只描述 PNG",
        )
    if metadata["resolution"] is not None and metadata["resolution"] <= 0:
        warnings.append(
            "{} 的 format 给出 resolution={}，分辨率应为正数（上游文档未写取值约束）".format(
                where, metadata["resolution"]
            )
        )
    if metadata["resolution"] is None:
        warnings.append(
            "{} 的 format 未包含 resolution/x_min/y_min；"
            "缺少这些元数据时不能把像素坐标换算成地图米制坐标".format(where)
        )
    metadata["media_type"] = media_type
    metadata["extras"] = extras
    metadata["raw"] = raw
    return metadata


def map_tile(ros: Any, args: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """取一帧栅格地图 PNG 预览（``/grid_map/compressed``，L1）。

    返回 ``map``（format 元数据）、``png``（字节数、sha256、base64）、
    ``frame_id``、``timestamp_ns``、``age_ms``。数据为空、非 PNG 魔数、
    超过 5 MiB、format 元数据非法都报错；不生成占位图，也不把缩略图
    当作保存/定位完成的证据。
    """
    args = _args(args)
    timeout = _timeout_seconds(args, 5000)
    max_age_ms = _int_arg(args, "max_age_ms", DEFAULT_MAP_AGE_MS, 100, 60000)

    sample, age_ms = _take_sample(
        ros, ROUTE_GRID_MAP_COMPRESSED, timeout, max_age_ms
    )
    where = ROUTE_GRID_MAP_COMPRESSED["topic"]
    warnings: List[str] = []

    raw_data = _binary_payload(sample.get("data"), where=where + ".data")
    if not raw_data:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 PNG 载荷为空".format(where),
            stage=Stage.PROTOCOL,
            hint="空帧不等于地图为空；确认 slam 节点已建图并发布预览",
        )
    if len(raw_data) > MAX_MAP_PNG_BYTES:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 PNG 有 {} 字节，超过上限 {} 字节".format(
                where, len(raw_data), MAX_MAP_PNG_BYTES
            ),
            stage=Stage.PROTOCOL,
            hint="协议单帧上限 8 MiB，base64 传输会再膨胀；地图过大时降低分辨率或分块",
        )
    if not raw_data.startswith(PNG_MAGIC):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的载荷不是 PNG（魔数不匹配）".format(where),
            stage=Stage.PROTOCOL,
            hint="format 元数据与字节内容不一致；不要按后缀名猜格式",
        )

    map_meta = _parse_grid_format(sample.get("format"), where=where, warnings=warnings)
    frame_id = _text_field(sample, "frame_id", where=where, required=False) or ""

    timestamp_ns = None
    timestamp = sample.get("timestamp")
    if isinstance(timestamp, dict):
        stamp_ns = _stamp_ns_from(timestamp, where=where + ".timestamp")
        if stamp_ns > 0:
            timestamp_ns = stamp_ns
        else:
            warnings.append("{} 的 timestamp 为零（消息未打时间戳）".format(where))
    else:
        warnings.append("{} 缺少 timestamp（foxglove CompressedImage 应有）".format(where))

    png_view = {
        "bytes": len(raw_data),
        "sha256": hashlib.sha256(raw_data).hexdigest(),
        "base64": base64.b64encode(raw_data).decode("ascii"),
        "magic": PNG_MAGIC.hex(),
    }
    return {
        "map": map_meta,
        "png": png_view,
        "frame_id": frame_id,
        "timestamp_ns": timestamp_ns,
        "age_ms": age_ms,
        "warnings": warnings,
    }


# ---------------------------------------------------------------------------
# L1：地图空间查询
# ---------------------------------------------------------------------------


def _query_mode_arg(args: Dict[str, Any]) -> int:
    """确定 FOV/PIXEL 查询模式，并强制两族参数互斥。"""
    fov_keys = ("hor_fov_deg", "ver_fov_deg", "dir_cam")
    pixel_keys = ("pixel_x", "pixel_y", "pixel_depth")
    fov_present = [key for key in fov_keys if key in args]
    pixel_present = [key for key in pixel_keys if key in args]

    explicit: Optional[int] = None
    if "mode" in args:
        raw = args["mode"]
        if isinstance(raw, str):
            token = raw.strip().upper()
            if token in ("FOV", "QUERY_MODE_FOV", "0"):
                explicit = QUERY_MODE_FOV
            elif token in ("PIXEL", "QUERY_MODE_PIXEL", "1"):
                explicit = QUERY_MODE_PIXEL
            else:
                raise VbotError(
                    Code.BAD_REQUEST,
                    "mode 只能是 FOV 或 PIXEL，收到 {!r}".format(raw),
                    stage=Stage.PROTOCOL,
                )
        elif isinstance(raw, bool) or not isinstance(raw, int):
            raise VbotError(
                Code.BAD_REQUEST,
                "mode 只能是 0（FOV）或 1（PIXEL），收到 {!r}".format(raw),
                stage=Stage.PROTOCOL,
            )
        elif raw not in (QUERY_MODE_FOV, QUERY_MODE_PIXEL):
            raise VbotError(
                Code.BAD_REQUEST,
                "mode 只能是 0（FOV）或 1（PIXEL），收到 {}".format(raw),
                stage=Stage.PROTOCOL,
            )
        else:
            explicit = raw

    if explicit is None:
        if fov_present and pixel_present:
            raise VbotError(
                Code.BAD_REQUEST,
                "FOV 参数（{}）与 PIXEL 参数（{}）不能同时使用".format(
                    "/".join(fov_present), "/".join(pixel_present)
                ),
                stage=Stage.PROTOCOL,
                hint="QueryMap 的 mode 二选一：FOV=0 用视锥角度，PIXEL=1 用像素+深度",
            )
        if pixel_present:
            return QUERY_MODE_PIXEL
        if fov_present:
            return QUERY_MODE_FOV
        raise VbotError(
            Code.BAD_REQUEST,
            "缺少查询参数：FOV 模式需要 hor_fov_deg/ver_fov_deg，"
            "PIXEL 模式需要 pixel_x/pixel_y",
            stage=Stage.PROTOCOL,
        )

    if explicit == QUERY_MODE_FOV and pixel_present:
        raise VbotError(
            Code.BAD_REQUEST,
            "mode=FOV 不接受 PIXEL 参数：{}".format("/".join(pixel_present)),
            stage=Stage.PROTOCOL,
        )
    if explicit == QUERY_MODE_PIXEL and fov_present:
        raise VbotError(
            Code.BAD_REQUEST,
            "mode=PIXEL 不接受 FOV 参数：{}".format("/".join(fov_present)),
            stage=Stage.PROTOCOL,
        )
    return explicit


def _build_query_request(args: Dict[str, Any]) -> Dict[str, Any]:
    """构造 QueryMap 请求字段（不含 stamp，stamp 需要额外新鲜度处理）。"""
    if "radius" in args:
        raise VbotError(
            Code.BAD_REQUEST,
            "不支持 radius 参数",
            stage=Stage.PROTOCOL,
            hint="ROS 侧 radius 已废弃、Aorta 侧已删除该字段；"
            "裁剪范围用 FOV（hor_fov/ver_fov）或 PIXEL（像素+深度）表达",
        )

    mode = _query_mode_arg(args)
    fields: Dict[str, Any] = {
        "mode": mode,
        "camera_id": _int_arg(args, "camera_id", 0, 0, 2147483647),
    }

    if mode == QUERY_MODE_FOV:
        if "hor_fov_deg" not in args or "ver_fov_deg" not in args:
            raise VbotError(
                Code.BAD_REQUEST,
                "FOV 模式需要同时给出 hor_fov_deg 与 ver_fov_deg",
                stage=Stage.PROTOCOL,
            )
        hor_fov = _number_arg(args, "hor_fov_deg", None)
        ver_fov = _number_arg(args, "ver_fov_deg", None)
        assert hor_fov is not None and ver_fov is not None
        for key, value in (("hor_fov_deg", hor_fov), ("ver_fov_deg", ver_fov)):
            if not 0.0 < value <= 180.0:
                raise VbotError(
                    Code.BAD_REQUEST,
                    "{} 必须在 (0, 180] 度内，收到 {!r}".format(key, value),
                    stage=Stage.PROTOCOL,
                )
        fields["hor_fov"] = hor_fov
        fields["ver_fov"] = ver_fov
        if "dir_cam" in args:
            raw_dir = args["dir_cam"]
            if isinstance(raw_dir, dict):
                direction = {
                    dim: _number_arg(raw_dir, dim, None) for dim in "xyz"
                }
            elif isinstance(raw_dir, (list, tuple)) and len(raw_dir) == 3:
                direction = {
                    "x": _number_arg({"x": raw_dir[0]}, "x", None),
                    "y": _number_arg({"y": raw_dir[1]}, "y", None),
                    "z": _number_arg({"z": raw_dir[2]}, "z", None),
                }
            else:
                raise VbotError(
                    Code.BAD_REQUEST,
                    "dir_cam 必须是 {x,y,z} 对象或 3 个数的数组",
                    stage=Stage.PROTOCOL,
                )
            fields["dir_cam"] = {
                dim: float(direction[dim]) for dim in "xyz"  # type: ignore[arg-type]
            }
    else:
        if "pixel_x" not in args or "pixel_y" not in args:
            raise VbotError(
                Code.BAD_REQUEST,
                "PIXEL 模式需要 pixel_x 与 pixel_y",
                stage=Stage.PROTOCOL,
            )
        pixel_x = _number_arg(args, "pixel_x", None)
        pixel_y = _number_arg(args, "pixel_y", None)
        pixel_depth = _number_arg(args, "pixel_depth", -1.0)
        assert pixel_x is not None and pixel_y is not None and pixel_depth is not None
        fields["pixel"] = {"x": pixel_x, "y": pixel_y, "z": pixel_depth}

    fields["max_points"] = _int_arg(
        args, "max_points", DEFAULT_MAX_POINTS, 1, 1000000
    )
    return fields


def _query_stamp(
    ros: Any,
    args: Dict[str, Any],
    timeout: float,
    max_age_ms: int,
) -> Tuple[int, str, Optional[int]]:
    """查询时刻：优先用调用方给的 stamp_ns，否则取新鲜 /odometry 的 header.stamp。"""
    if "stamp_ns" in args and args.get("stamp_ns") is not None:
        stamp_ns = _int_arg(args, "stamp_ns", 0, 1, 2**63 - 1)
        return stamp_ns, "request.stamp_ns", None
    odometry_raw, age_ms = _take_sample(
        ros, ROUTE_ODOMETRY, timeout, max_age_ms
    )
    stamp_ns = _header_stamp_ns(odometry_raw, where="/odometry")
    return stamp_ns, "/odometry.header.stamp", age_ms


def _point_field_specs(
    cloud: Dict[str, Any], *, where: str
) -> Dict[str, Tuple[int, str, int]]:
    """把 PointCloud2.fields 整理成 name -> (offset, struct 字符, 字节数)。"""
    fields = cloud.get("fields")
    if not isinstance(fields, list) or not fields:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 cloud.fields 缺失或为空".format(where),
            stage=Stage.PROTOCOL,
            hint="QueryMap 响应约定 XYZI 点云；没有字段描述无法解码",
        )
    point_step = _int_field(cloud, "point_step", where=where + ".cloud", low=1)
    assert point_step is not None
    specs: Dict[str, Tuple[int, str, int]] = {}
    for index, field in enumerate(fields):
        if not isinstance(field, dict):
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "{} 第 {} 个点云字段不是对象".format(where, index),
                stage=Stage.PROTOCOL,
            )
        name = field.get("name")
        if not isinstance(name, str) or not name:
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "{} 第 {} 个点云字段缺少 name".format(where, index),
                stage=Stage.PROTOCOL,
            )
        datatype = field.get("datatype")
        if isinstance(datatype, bool) or not isinstance(datatype, int) or datatype not in _POINT_DATATYPES:
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "{} 字段 {!r} 的 datatype 非法：{!r}".format(where, name, datatype),
                stage=Stage.PROTOCOL,
                hint="sensor_msgs/PointField 的 datatype 取值 1..8",
            )
        count = field.get("count", 1)
        if isinstance(count, bool) or not isinstance(count, int) or count != 1:
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "{} 字段 {!r} 的 count 必须是 1（收到 {!r}）".format(where, name, count),
                stage=Stage.PROTOCOL,
            )
        offset = field.get("offset")
        if isinstance(offset, bool) or not isinstance(offset, int) or offset < 0:
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "{} 字段 {!r} 的 offset 非法：{!r}".format(where, name, offset),
                stage=Stage.PROTOCOL,
            )
        fmt, size = _POINT_DATATYPES[datatype]
        if offset + size > point_step:
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "{} 字段 {!r} 越过 point_step（offset={} size={} point_step={}）".format(
                    where, name, offset, size, point_step
                ),
                stage=Stage.PROTOCOL,
            )
        specs[name] = (offset, fmt, size)
    return specs


def _decode_cloud(
    cloud: Any, *, where: str, warnings: List[str]
) -> Dict[str, Any]:
    """解码 QueryMap 响应的 PointCloud2（XYZI）。"""
    if not isinstance(cloud, dict):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的响应缺少 cloud（sensor_msgs/PointCloud2）".format(where),
            stage=Stage.PROTOCOL,
        )
    width = _int_field(cloud, "width", where=where + ".cloud", low=0)
    height = _int_field(cloud, "height", where=where + ".cloud", low=0)
    assert width is not None and height is not None
    point_step = _int_field(cloud, "point_step", where=where + ".cloud", low=1)
    assert point_step is not None
    frame_id = _text_field(cloud, "frame_id", where=where + ".cloud", required=False) or ""
    header_stamp_ns = _optional_header_stamp_ns(cloud, where=where + ".cloud")

    is_bigendian = cloud.get("is_bigendian", False)
    if isinstance(is_bigendian, bool):
        big_endian = is_bigendian
    elif isinstance(is_bigendian, int):
        big_endian = bool(is_bigendian)
    else:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 cloud.is_bigendian 非法：{!r}".format(where, is_bigendian),
            stage=Stage.PROTOCOL,
        )
    endian = ">" if big_endian else "<"

    specs = _point_field_specs(cloud, where=where)
    missing = [name for name in ("x", "y", "z") if name not in specs]
    if missing:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的点云缺少字段：{}".format(where, "、".join(missing)),
            stage=Stage.PROTOCOL,
            hint="文档记录的 ROS 地图查询响应采用 XYZI；缺 x/y/z 无法还原空间点",
        )
    intensity_spec = specs.get("intensity")
    if intensity_spec is None:
        warnings.append(
            "{} 的点云没有 intensity 字段，points 里 intensity 返回 null".format(where)
        )

    raw_data = _binary_payload(cloud.get("data"), where=where + ".cloud.data")
    total = width * height
    if total == 0:
        if raw_data:
            warnings.append(
                "{} 的 cloud width*height=0 但 data 非空，忽略多余字节".format(where)
            )
        return {
            "points": [],
            "point_count_cloud": 0,
            "decoded_points": 0,
            "truncated": False,
            "frame_id": frame_id,
            "header_stamp_ns": header_stamp_ns,
            "is_bigendian": big_endian,
            "skipped_nonfinite": 0,
        }
    expected_bytes = total * point_step
    if len(raw_data) < expected_bytes:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的点云数据只有 {} 字节，少于 width*height*point_step={}".format(
                where, len(raw_data), expected_bytes
            ),
            stage=Stage.PROTOCOL,
            hint="PointCloud2.data 长度必须覆盖全部点；不要只解出前几个点当作完整结果",
        )

    decode_limit = min(total, MAX_DECODE_POINTS)
    unpackers = {
        name: struct.Struct(endian + spec[1])
        for name, spec in specs.items()
        if name in ("x", "y", "z", "intensity")
    }
    offsets = {name: specs[name][0] for name in unpackers}

    points: List[Dict[str, Any]] = []
    skipped_nonfinite = 0
    for index in range(decode_limit):
        base = index * point_step
        x = unpackers["x"].unpack_from(raw_data, base + offsets["x"])[0]
        y = unpackers["y"].unpack_from(raw_data, base + offsets["y"])[0]
        z = unpackers["z"].unpack_from(raw_data, base + offsets["z"])[0]
        if not (
            math.isfinite(float(x))
            and math.isfinite(float(y))
            and math.isfinite(float(z))
        ):
            skipped_nonfinite += 1
            continue
        intensity: Optional[float] = None
        if "intensity" in unpackers:
            value = unpackers["intensity"].unpack_from(
                raw_data, base + offsets["intensity"]
            )[0]
            intensity = float(value) if math.isfinite(float(value)) else None
        points.append(
            {"x": float(x), "y": float(y), "z": float(z), "intensity": intensity}
        )

    if skipped_nonfinite:
        warnings.append(
            "{} 有 {} 个点的坐标是非有限值，已跳过（NaN/Inf 不能当地图点）".format(
                where, skipped_nonfinite
            )
        )
    truncated = total > decode_limit
    if truncated:
        warnings.append(
            "{} 的点云共 {} 点，只解码前 {} 点（本库上限），请用 max_points 缩小结果".format(
                where, total, decode_limit
            )
        )
    return {
        "points": points,
        "point_count_cloud": total,
        "decoded_points": len(points),
        "truncated": truncated,
        "frame_id": frame_id,
        "header_stamp_ns": header_stamp_ns,
        "is_bigendian": big_endian,
        "skipped_nonfinite": skipped_nonfinite,
    }


def query_map(
    ros: Any, args: Optional[Dict[str, Any]] = None
) -> Dict[str, Any]:
    """查询地图中相机视野/像素对应的空间点（``/slam/query_map``，L1）。

    两种互斥查询模式：

    - ``mode="FOV"``（0）：``hor_fov_deg``/``ver_fov_deg`` 必填（(0,180] 度），
      ``dir_cam`` 可选（{x,y,z} 或三元数组）；
    - ``mode="PIXEL"``（1）：``pixel_x``/``pixel_y`` 必填，``pixel_depth``
      默认 -1（<=0 表示未知深度，由服务端回退 FOV 过滤）。

    ``stamp_ns`` 可选；不给时读取一帧新鲜 ``/odometry`` 的 header.stamp 作为
    查询时刻（里程计不新鲜会报 ``STREAM_GAP``，不会用本机时钟冒充设备时间）。
    ``radius`` 已废弃/删除，显式拒绝。返回 ``query``、``response``、
    ``points``（XYZI 列表）、点计数、``matched_time_diff_ms``、``warnings``。
    """
    args = _args(args)
    timeout = _timeout_seconds(args, SERVICE_QUERY_MAP["timeout_ms"])
    max_age_ms = _int_arg(args, "max_age_ms", DEFAULT_MAX_AGE_MS, 100, 60000)

    fields = _build_query_request(args)
    stamp_ns, stamp_source, odometry_age_ms = _query_stamp(
        ros, args, timeout, max_age_ms
    )
    fields["stamp"] = {
        "sec": stamp_ns // 1000000000,
        "nanosec": stamp_ns % 1000000000,
    }

    response = ros.call(
        SERVICE_QUERY_MAP["name"], SERVICE_QUERY_MAP["type"], fields, timeout
    )
    where = SERVICE_QUERY_MAP["name"]
    if not isinstance(response, dict):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 响应不是对象".format(where),
            stage=Stage.PROTOCOL,
        )

    success = response.get("success")
    if not isinstance(success, bool):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 响应缺少布尔 success（收到 {!r}）".format(where, success),
            stage=Stage.PROTOCOL,
            hint="QueryMap 响应字段：success/error_code/message/header/cloud/point_count_*",
        )

    warnings: List[str] = []
    error_code: Optional[Dict[str, Any]] = None
    raw_code = response.get("error_code")
    if raw_code is not None:
        if isinstance(raw_code, bool) or not isinstance(raw_code, int):
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "{} 响应的 error_code 不是整数：{!r}".format(where, raw_code),
                stage=Stage.PROTOCOL,
            )
        if raw_code not in QUERY_ERROR_NAMES:
            warnings.append(
                "{} 响应是未定义的 error_code {}，按原样返回".format(where, raw_code)
            )
        error_code = {
            "value": raw_code,
            "name": QUERY_ERROR_NAMES.get(raw_code, "UNKNOWN_{}".format(raw_code)),
        }
        if success and raw_code != 0:
            warnings.append(
                "{} 响应 success=true 但 error_code={}，两者矛盾，按 success 处理"
                .format(where, raw_code)
            )

    response_view: Dict[str, Any] = {
        "success": success,
        "error_code": error_code,
        "message": _text_field(
            response, "message", where=where, required=False
        )
        or "",
        "matched_time_diff_ms": _optional_finite_field(
            response, "matched_time_diff_ms", where=where
        ),
        "point_count_raw": _int_field(
            response, "point_count_raw", where=where, required=False, low=0
        ),
        "point_count_after_filter": _int_field(
            response, "point_count_after_filter", where=where, required=False, low=0
        ),
    }

    if not success:
        raise VbotError(
            Code.SERVICE_REJECTED,
            "{} 拒绝了地图查询（error_code={}）".format(
                where,
                error_code["name"] if error_code else "未提供",
            ),
            stage=Stage.SERVICE_CALL,
            hint="INVALID_ARGUMENT 检查 FOV/像素参数；TIME_MISMATCH 换 stamp_ns；"
            "NO_MAP_DATA 说明当前没有可用地图",
            detail={"request": fields, "response": response_view},
        )

    decoded = _decode_cloud(response.get("cloud"), where=where, warnings=warnings)
    after_filter = response_view["point_count_after_filter"]
    if after_filter is not None and after_filter > decoded["point_count_cloud"]:
        warnings.append(
            "{} 报告过滤后 {} 点，但 cloud 只有 {} 点".format(
                where, after_filter, decoded["point_count_cloud"]
            )
        )

    query_view = {
        "mode": fields["mode"],
        "mode_name": QUERY_MODE_NAMES[fields["mode"]],
        "camera_id": fields["camera_id"],
        "max_points": fields["max_points"],
        "stamp_ns": stamp_ns,
        "stamp": fields["stamp"],
        "stamp_source": stamp_source,
    }
    if fields["mode"] == QUERY_MODE_FOV:
        query_view["hor_fov"] = fields["hor_fov"]
        query_view["ver_fov"] = fields["ver_fov"]
        if "dir_cam" in fields:
            query_view["dir_cam"] = fields["dir_cam"]
    else:
        query_view["pixel"] = fields["pixel"]

    return {
        "query": query_view,
        "response": response_view,
        "points": decoded["points"],
        "point_count": len(decoded["points"]),
        "point_count_cloud": decoded["point_count_cloud"],
        "truncated": decoded["truncated"],
        "skipped_nonfinite": decoded["skipped_nonfinite"],
        "frame_id": decoded["frame_id"],
        "header_stamp_ns": decoded["header_stamp_ns"],
        "age_ms": odometry_age_ms,
        "warnings": warnings,
    }
