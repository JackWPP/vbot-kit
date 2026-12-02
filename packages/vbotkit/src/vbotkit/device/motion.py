"""运动能力：唤醒、站起、趴下、安全停止、头部角度与 20 Hz 速度流。

设备端 rclpy 代理在 ``/opt/vita`` 环境内运行；本模块导入时不要求 rclpy，
只有真正需要 Twist 发布器时才惰性导入（见 :class:`_RclpyTwistPublisher`）。

事实来源（字段名、枚举、单位、QoS、限制都取自这些文件，不凭印象）：

- 路由与 QoS：``.reference/vbot-lab/schemas/ros2/routes.json``
- 消息与服务定义：``.reference/vbot-lab/schemas/ros2/**``
- 行为、完成条件与安全前置：
  ``.reference/vbot-lab/docs/interfaces/locomotion.zh-CN.md``、
  ``.reference/vbot-lab/docs/guides/control-paths.zh-CN.md``、
  ``.reference/vbot-lab/docs/interfaces/system-peripherals.zh-CN.md``

安全语义（对应 ``docs/architecture/decisions.md`` 的 B6/B7/B10）：

- 服务受理不等于物理完成。每个结果都带 ``completion``，取值
  ``commanded_only``/``action_continues``/``completed_signal``/``observation_only``。
- 没有收到匹配 ``req_id`` 的终态时写 ``SERVICE_TIMEOUT``（退出码 124）：
  结果是未知，不是“没执行”，本模块不自动重试。
- 服务未受理（``success=False`` 或 ``error_code!=0``）统一抛
  ``SERVICE_REJECTED``，``retryable=False``；设备端没有可机读的
  ``SAFETY_REJECTED`` 错误码，不能用字符串猜测它。
- 速度流：20 Hz；``linear.x``/``linear.y`` 限 ±0.5 m/s，``angular.z`` 限
  ±1 rad/s，其余三个分量精确 0；越界**拒绝**（``BAD_REQUEST``）而不是静默
  限幅；超过 0.2 s 没有新设定就归零；退出时连发 8 帧零速再释放发布器。
"""

import math
import threading
import time
import uuid
from typing import Any, Callable, Dict, Optional, Tuple

from ..errors import Code, Stage, VbotError
from .features import (
    MOTION_NAMES,
    POSTURE_NAMES,
    ROUTE_LOCOMOTION_STATUS,
    describe_status,
    status_snapshot,
)
from .ros import fresh_sample, resolve_type

__all__ = [
    "SAFETY",
    "VELOCITY_LIMITS",
    "DEADMAN_MS",
    "HEARTBEAT_MS",
    "MAX_ANGULAR_RPS",
    "MAX_LINEAR_MPS",
    "VELOCITY_HZ",
    "VELOCITY_STOP_FRAMES",
    "POSTURE",
    "MOTION",
    "RUN_MODE",
    "LOWLEVEL_MODE",
    "HEAD_MODE",
    "TASK_STATUS",
    "RESULT_TYPE",
    "LOCOMOTION_STAGE",
    "ACTION_FAMILY",
    "TERMINAL_STATUS",
    "ROUTE_BODY_TASK_REPORT",
    "ROUTE_ACTION_REPORT",
    "ROUTE_SM_STATUS",
    "ROUTE_VELOCITY",
    "SERVICE_SET_RUN_MODE",
    "SERVICE_LOWLEVEL_ACTION",
    "SERVICE_HEAD_ACTION",
    "SERVICE_POWER_SAVING",
    "read_status",
    "precheck",
    "wake",
    "stand",
    "lie_down",
    "safe_stop",
    "head_angle",
    "velocity_command",
    "VelocityStream",
]

# -- 常量的路由定义 ------------------------------------------------------

#: 20 Hz 发布频率（AGENTS.md 第 8.3 节与 quickstart op_teleop 的实现值）。
VELOCITY_HZ = 20
VELOCITY_PERIOD_S = 1.0 / VELOCITY_HZ
#: 0.2 s 无新设定即归零（AGENTS.md 8.3；quickstart ``DEADMAN=0.2``）。
DEADMAN_MS = 200
#: bridge 侧 250 ms liveliness lease 与 0.25 s 服务端心跳锁，不能放大。
HEARTBEAT_MS = 250
#: routes.json ``/vel_cmd`` 的 bounds。
MAX_LINEAR_MPS = 0.5
MAX_ANGULAR_RPS = 1.0
#: routes.json ``/vel_cmd`` 的 ``exact_zero_fields``。
EXACT_ZERO_FIELDS = ("linear.z", "angular.x", "angular.y")
#: 退出速度流时连发零速的帧数（quickstart op_teleop 用 6 帧，设备代理用 8 帧）。
VELOCITY_STOP_FRAMES = 8

#: routes.json 的 ``/vel_cmd`` 限制；:data:`SAFETY` 直接引用同一份常量。
VELOCITY_LIMITS = {
    "linear_x": {"min": -MAX_LINEAR_MPS, "max": MAX_LINEAR_MPS, "unit": "m/s"},
    "linear_y": {"min": -MAX_LINEAR_MPS, "max": MAX_LINEAR_MPS, "unit": "m/s"},
    "angular_z": {"min": -MAX_ANGULAR_RPS, "max": MAX_ANGULAR_RPS, "unit": "rad/s"},
    "exact_zero_fields": EXACT_ZERO_FIELDS,
    "rate_hz": VELOCITY_HZ,
}

#: L3 能力必须声明的 ``safety`` 元数据（decisions.md B7）。
#: ``out_of_range="reject"`` 明确选择“越界拒绝”而不是静默限幅。
SAFETY = {
    "deadman_ms": DEADMAN_MS,
    "heartbeat_ms": HEARTBEAT_MS,
    "limits": VELOCITY_LIMITS,
    "zero_on_exit": True,
    "out_of_range": "reject",
}

#: 服务端默认超时来自 routes.json（``service.timeout_ms``）。
SERVICE_TIMEOUT_MS = 5000
#: 运动类请求默认 60 s（packages/vbotkit/README.md:95）。
MOTION_TIMEOUT_MS = 60000
#: 只读前置新鲜度观察窗口（quickstart ``_await_live_status`` 用 8 s）。
PRECHECK_TIMEOUT_MS = 8000
#: 退出低功耗后观察状态机的窗口（quickstart op_wake 用 10 s）。
WAKE_TIMEOUT_MS = 10000
#: ``velocity_command`` 的默认发布时长。
VELOCITY_DEFAULT_DURATION_MS = 500

#: 订阅：机身任务终态（routes.json ``/locomotion/body/task_report``）。
ROUTE_BODY_TASK_REPORT = {
    "topic": "/locomotion/body/task_report",
    "type": "aorta_msgs/msg/TaskReport",
    "qos": {
        "reliability": "reliable",
        "durability": "volatile",
        "history": "keep_last",
        "depth": 10,
    },
}
#: 订阅：动作终态（routes.json ``/locomotion/action_report``）。
ROUTE_ACTION_REPORT = {
    "topic": "/locomotion/action_report",
    "type": "aorta_msgs/msg/ActionReport",
    "qos": {
        "reliability": "reliable",
        "durability": "volatile",
        "history": "keep_last",
        "depth": 10,
    },
}
#: 订阅：系统状态机状态（routes.json ``/sm/status``，transient_local）。
ROUTE_SM_STATUS = {
    "topic": "/sm/status",
    "type": "software_msgs/msg/SystemStateMachineStatus",
    "qos": {
        "reliability": "reliable",
        "durability": "transient_local",
        "history": "keep_last",
        "depth": 1,
    },
}
#: 发布：速度指令（routes.json ``/vel_cmd``，deadman 250 ms/zero_on_deadman）。
ROUTE_VELOCITY = {
    "topic": "/vel_cmd",
    "type": "geometry_msgs/msg/Twist",
    "qos": {
        "reliability": "reliable",
        "durability": "volatile",
        "history": "keep_last",
        "depth": 1,
    },
}
#: 服务：模式切换（routes.json ``/locomotion/set_run_mode``）。
SERVICE_SET_RUN_MODE = {
    "name": "/locomotion/set_run_mode",
    "type": "function_msgs/srv/SetRunMode",
    "qos": {
        "reliability": "reliable",
        "durability": "volatile",
        "history": "keep_last",
        "depth": 4,
    },
}
#: 服务：低层动作（routes.json ``/sm/action/lowlevel``）。
SERVICE_LOWLEVEL_ACTION = {
    "name": "/sm/action/lowlevel",
    "type": "software_msgs/srv/LowlevelAction",
    "qos": {
        "reliability": "reliable",
        "durability": "volatile",
        "history": "keep_last",
        "depth": 4,
    },
}
#: 服务：头部动作（routes.json ``/head_action``）。
SERVICE_HEAD_ACTION = {
    "name": "/head_action",
    "type": "lowlevel_msg/srv/HeadAction",
    "qos": {
        "reliability": "reliable",
        "durability": "volatile",
        "history": "keep_last",
        "depth": 4,
    },
}
#: 服务：进入/退出低功耗（routes.json ``/system/power_saving/enable``）。
SERVICE_POWER_SAVING = {
    "name": "/system/power_saving/enable",
    "type": "std_srvs/srv/SetBool",
    "qos": {
        "reliability": "reliable",
        "durability": "volatile",
        "history": "keep_last",
        "depth": 4,
    },
}

# -- 枚举 ----------------------------------------------------------------

#: ``function_msgs/srv/SetRunMode.srv`` 的 mode 常量。
RUN_MODE = {
    "MANUAL": 0,
    "IDLE": 1,
    "LOCO": 2,
    "MPC": 3,
    "PILOT": 4,
    "INDOOR": 5,
}
#: ``software_msgs/srv/LowlevelAction.srv`` 的 mode 常量。
LOWLEVEL_MODE = {
    "PASSIVE": 0,
    "FIXED_STAND": 1,
    "FIXED_LAYDOWN": 2,
    "SAFE_STOP_SEQUENCE": 3,
    "SAFE_LAYDOWN_SEQUENCE": 4,
    "RL": 5,
    "RL_TROT": 6,
    "MPC": 7,
    "STREAM": 8,
    "PILOT": 9,
    "RL_RECOVERY": 10,
    "DAMPER": 11,
    "QUIET_PASSIVE": 12,
    "RL_ACTION_POLICY1": 100,
    "RL_ACTION_POLICY2": 101,
    "RL_ACTION_POLICY3": 102,
    "RL_ACTION_POLICY4": 103,
}
#: ``lowlevel_msg/srv/HeadAction.srv`` 的 mode 常量。
HEAD_MODE = {"ANGLE_CONTROL": 0, "STREAM": 1}
HEAD_TARGET_STATE = {"OFF": 0, "ON": 1}
#: ``aorta_msgs/msg/ServiceStatus``（TaskReport.status）。
TASK_STATUS = {
    0: "SUCCESS",
    1: "INVALID_REQUEST",
    2: "TIMEOUT",
    3: "UNAVAILABLE",
    4: "INTERNAL_ERROR",
    5: "REJECTED",
    6: "PARTIAL_SUCCESS",
    7: "CANCELLED",
}
#: ``aorta_msgs/msg/TaskReport.result_type``。
RESULT_TYPE = {
    "NONE": 0,
    "VLN": 1,
    "BASE_ACTION": 2,
    "LOCOMOTION": 3,
    "SPEECH": 4,
    "PHOTO": 5,
}
#: ``aorta_msgs/msg/LocomotionTaskResult.stage``。
LOCOMOTION_STAGE = {"UNKNOWN": 0, "PREPARE": 1, "EXECUTE": 2}
#: ``aorta_msgs/msg/ActionReport.action_family``。
ACTION_FAMILY = {"BODY": 0, "HEAD": 1}
#: ``aorta_msgs/msg/ActionReport.terminal_status``。
TERMINAL_STATUS = {0: "SUCCESS", 1: "FAILURE", 2: "CANCELLED"}
#: ``LowlevelAction.srv`` 响应里已文档化的错误码。
LOWLEVEL_ERROR_CODES = {
    1001: "ERROR_PRECHECK_TIMEOUT",
    1002: "INVALID_MODE",
    1003: "REJECTED",
    1004: "REQUEST_FAILED",
    1005: "RECOVERY_FAILED",
    1006: "LOAD_TRAJECTORY_FAILED",
}
#: 由 ``features.POSTURE_NAMES`` 反查，避免两处维护同一张表。
POSTURE = {name: value for value, name in POSTURE_NAMES.items()}
MOTION = {name: value for value, name in MOTION_NAMES.items()}

# -- 参数校验（与 features.py 的语义一致：坏参数一律 BAD_REQUEST） -----


def _bad_request(message: str, hint: str = "") -> "None":
    raise VbotError(
        Code.BAD_REQUEST,
        message,
        stage=Stage.PROTOCOL,
        hint=hint,
    )


def _int_arg(
    args: Dict[str, Any],
    key: str,
    *,
    default: Optional[int] = None,
    low: Optional[int] = None,
    high: Optional[int] = None,
) -> int:
    if key in args:
        raw = args[key]
    elif default is not None:
        return default
    else:
        _bad_request("缺少参数 {!r}".format(key), hint="参数名以本模块的能力说明为准")
    if isinstance(raw, bool):
        _bad_request("{} 必须是整数，收到布尔值".format(key))
    try:
        number = int(raw)
    except (TypeError, ValueError):
        _bad_request("{} 必须是整数，收到 {!r}".format(key, raw))
    if low is not None and number < low:
        _bad_request(
            "{} 不能小于 {}，收到 {}".format(key, low, number),
            hint="服务端限制来自匹配版本的 routes.json/schema",
        )
    if high is not None and number > high:
        _bad_request(
            "{} 不能大于 {}，收到 {}".format(key, high, number),
            hint="服务端限制来自匹配版本的 routes.json/schema",
        )
    return number


def _finite_arg(
    value: Any,
    *,
    field: str,
    low: Optional[float] = None,
    high: Optional[float] = None,
) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float, str)):
        raise VbotError(
            Code.BAD_REQUEST,
            "{} 必须是有限数值，收到 {!r}".format(field, value),
            stage=Stage.PROTOCOL,
        )
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise VbotError(
            Code.BAD_REQUEST,
            "{} 必须是有限数值，收到 {!r}".format(field, value),
            stage=Stage.PROTOCOL,
        )
    if math.isnan(number) or math.isinf(number):
        raise VbotError(
            Code.BAD_REQUEST,
            "{} 必须有限，收到 {}".format(field, number),
            stage=Stage.PROTOCOL,
        )
    if low is not None and number < low:
        raise VbotError(
            Code.BAD_REQUEST,
            "{} 不能小于 {}，收到 {}".format(field, low, number),
            stage=Stage.PROTOCOL,
            hint="限制来自匹配版本的 routes.json；越界拒绝而不是静默限幅",
        )
    if high is not None and number > high:
        raise VbotError(
            Code.BAD_REQUEST,
            "{} 不能大于 {}，收到 {}".format(field, high, number),
            stage=Stage.PROTOCOL,
            hint="限制来自匹配版本的 routes.json；越界拒绝而不是静默限幅",
        )
    return number


def _float_arg(
    args: Dict[str, Any],
    key: str,
    *,
    default: Optional[float] = None,
    low: Optional[float] = None,
    high: Optional[float] = None,
) -> float:
    if key in args:
        return _finite_arg(args[key], field=key, low=low, high=high)
    if default is None:
        _bad_request("缺少参数 {!r}".format(key))
    return float(default)


def _bool_arg(args: Dict[str, Any], key: str, *, default: bool) -> bool:
    if key not in args:
        return default
    value = args[key]
    if not isinstance(value, bool):
        _bad_request("{} 必须是布尔值，收到 {!r}".format(key, value))
    return value


def _timeout_seconds(
    args: Dict[str, Any],
    default_ms: int,
    *,
    field: str = "timeout_ms",
) -> float:
    """把 ``*_ms`` 参数转成秒；范围与 features.py 的 ``_timeout_seconds`` 一致。"""
    raw = args.get(field, default_ms)
    milliseconds = _int_arg({field: raw}, field, low=100, high=60000)
    return milliseconds / 1000.0


def _precheck_window(args: Dict[str, Any]) -> float:
    return _timeout_seconds(
        args, PRECHECK_TIMEOUT_MS, field="precheck_timeout_ms"
    )


def _service_timeout(args: Dict[str, Any]) -> float:
    return _timeout_seconds(
        args, SERVICE_TIMEOUT_MS, field="service_timeout_ms"
    )


def _req_id(args: Dict[str, Any], prefix: str) -> str:
    value = args.get("req_id")
    if value is None:
        return prefix + uuid.uuid4().hex
    if not isinstance(value, str) or not value:
        raise VbotError(
            Code.BAD_REQUEST,
            "req_id 必须是非空字符串，收到 {!r}".format(value),
            stage=Stage.PROTOCOL,
        )
    if len(value) > 128 or any(ord(char) < 0x20 for char in value):
        raise VbotError(
            Code.BAD_REQUEST,
            "req_id 必须是 1-128 个可打印字符",
            stage=Stage.PROTOCOL,
        )
    return value


# -- 解析（消息 → 普通 dict；缺字段报 PROTOCOL_ERROR，不猜默认值） ------


def _int_field(raw: Dict[str, Any], key: str, *, where: str) -> int:
    value = raw.get(key)
    if isinstance(value, bool) or not isinstance(value, int):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 {} 不是整数：{!r}".format(where, key, value),
            stage=Stage.PROTOCOL,
            hint="字段名与类型以匹配版本的消息定义为准",
        )
    return value


def _header_stamp_ns(raw: Any) -> Optional[int]:
    if not isinstance(raw, dict):
        return None
    header = raw.get("header")
    if not isinstance(header, dict):
        return None
    stamp = header.get("stamp")
    if not isinstance(stamp, dict):
        return None
    sec = stamp.get("sec", stamp.get("secs"))
    nanosec = stamp.get("nanosec", stamp.get("nsecs"))
    if isinstance(sec, bool) or not isinstance(sec, int):
        return None
    if isinstance(nanosec, bool) or not isinstance(nanosec, int):
        return None
    return sec * 1_000_000_000 + nanosec


def _parse_sm(raw: Any) -> Dict[str, Any]:
    """解析 ``software_msgs/msg/SystemStateMachineStatus``。"""
    if not isinstance(raw, dict):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "/sm/status 样本不是字典",
            stage=Stage.PROTOCOL,
        )
    category = raw.get("category")
    if isinstance(category, bool) or not isinstance(category, int):
        category = None
    names = tuple(
        str(name) for name in (raw.get("active_state_path_names") or [])
    )
    extra = {}
    for item in raw.get("data") or []:
        if isinstance(item, dict):
            key = item.get("key")
            value = item.get("value")
            if isinstance(key, str) and isinstance(value, str):
                extra[key] = value
    state_name = raw.get("state_name")
    if not isinstance(state_name, str):
        state_name = ""
    in_power_saving = any(
        "POWER_SAVING" in name.upper() for name in names
    ) or extra.get("in_power_saving", "").strip().lower() in ("true", "1", "yes")
    return {
        "category": category,
        "state_name": state_name,
        "active_state_path_names": names,
        "data": extra,
        "in_power_saving": bool(in_power_saving),
        "stamp_ns": _header_stamp_ns(raw),
        "severity": raw.get("severity"),
        "is_active": raw.get("is_active"),
    }


def _task_report(raw: Any) -> Dict[str, Any]:
    """解析 ``aorta_msgs/msg/TaskReport``。"""
    if not isinstance(raw, dict):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "TaskReport 样本不是字典",
            stage=Stage.PROTOCOL,
        )
    where = "TaskReport"
    req_id = raw.get("req_id")
    if not isinstance(req_id, str):
        req_id = ""
    status = _int_field(raw, "status", where=where)
    result_type = _int_field(raw, "result_type", where=where)
    stage = None
    action_name = ""
    loc = raw.get("result_locomotion_task_result")
    if isinstance(loc, dict):
        stage = _int_field(loc, "stage", where="LocomotionTaskResult")
        name = loc.get("action_name")
        if isinstance(name, str):
            action_name = name
    reason = raw.get("reason")
    if not isinstance(reason, str):
        reason = ""
    return {
        "req_id": req_id,
        "status": status,
        "status_name": TASK_STATUS.get(status),
        "result_type": result_type,
        "stage": stage,
        "stage_name": (
            None
            if stage is None
            else next(
                (
                    name
                    for name, value in LOCOMOTION_STAGE.items()
                    if value == stage
                ),
                None,
            )
        ),
        "action_name": action_name,
        "reason": reason,
        "diagnostic": raw.get("diagnostic"),
    }


def _action_report(raw: Any) -> Dict[str, Any]:
    """解析 ``aorta_msgs/msg/ActionReport``。"""
    if not isinstance(raw, dict):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "ActionReport 样本不是字典",
            stage=Stage.PROTOCOL,
        )
    where = "ActionReport"
    req_id = raw.get("req_id")
    if not isinstance(req_id, str):
        req_id = ""
    family = _int_field(raw, "action_family", where=where)
    terminal = _int_field(raw, "terminal_status", where=where)
    error_code = _int_field(raw, "error_code", where=where)
    name = raw.get("action_name")
    if not isinstance(name, str):
        name = ""
    reason = raw.get("reason")
    if not isinstance(reason, str):
        reason = ""
    return {
        "req_id": req_id,
        "action_family": family,
        "action_name": name,
        "terminal_status": terminal,
        "terminal_name": TERMINAL_STATUS.get(terminal),
        "error_code": error_code,
        "reason": reason,
    }


# -- 只读前置 ------------------------------------------------------------


def _prime(ros: Any, route: Dict[str, Any]) -> Any:
    """先建立订阅再发请求（locomotion 文档“最小只读流程”第 2 步）。

    用 0 s 超时调用 ``wait_sample``：rclpy 后端会先创建订阅再立刻抛
    ``AGENT_TIMEOUT``；如果已有缓存样本（transient_local）则直接返回。
    返回缓存的原始样本或 ``None``，供调用方记录“请求前基线”。
    """
    try:
        sampled = ros.wait_sample(
            route["topic"], route["type"], route["qos"], 0.0
        )
    except VbotError as exc:
        if exc.code is Code.AGENT_TIMEOUT:
            return None
        raise
    if not isinstance(sampled, dict):
        return None
    return sampled.get("sample")


def _fresh_status(
    ros: Any,
    clock: Callable[[], float],
    window_s: float,
    *,
    require_idle: bool,
    where: str,
) -> Dict[str, Any]:
    """观察 /locomotion/status 直到 header.stamp 推进（数据新鲜）再放行。"""
    deadline = clock() + window_s
    stamps = []
    latest = None
    seq = 0
    while True:
        now = clock()
        if now >= deadline:
            break
        wait_s = max(0.1, min(2.0, deadline - now))
        try:
            sampled, seq = fresh_sample(
                ros,
                ROUTE_LOCOMOTION_STATUS["topic"],
                ROUTE_LOCOMOTION_STATUS["type"],
                ROUTE_LOCOMOTION_STATUS["qos"],
                wait_s,
                seq or 0,
            )
        except VbotError as exc:
            if exc.code is Code.AGENT_TIMEOUT:
                continue
            raise
        snapshot = describe_status(sampled)
        latest = snapshot
        stamp = snapshot["status"].get("header_stamp_ns")
        if stamp is not None and stamp not in stamps:
            stamps.append(stamp)
        if len(stamps) >= 2:
            break
    if latest is None:
        raise VbotError(
            Code.PRECONDITION_FAILED,
            "{} 前无法读取 /locomotion/status".format(where),
            stage=Stage.PRECONDITION,
            hint="先核对发布者、控制方与版本；不要在状态未知时发送运动请求",
        )
    if len(stamps) < 2:
        raise VbotError(
            Code.PRECONDITION_FAILED,
            "{} 前 /locomotion/status 在 {:.1f}s 内 header.stamp 没有推进".format(
                where, window_s
            ),
            stage=Stage.PRECONDITION,
            hint="状态流不新鲜，拒绝发送运动请求",
        )
    status = latest["status"]
    if require_idle:
        motion = status.get("motion")
        if motion != MOTION["IDLE"]:
            raise VbotError(
                Code.PRECONDITION_FAILED,
                "{} 前 motion={}（{}），不是 IDLE".format(
                    where,
                    motion,
                    MOTION_NAMES.get(motion),
                ),
                stage=Stage.PRECONDITION,
                hint="先只读确认机器人已空闲；恢复/紧急状态不得叠加运动请求",
            )
        posture = status.get("posture")
        if posture not in (POSTURE["STANDING"], POSTURE["LYING"]):
            raise VbotError(
                Code.PRECONDITION_FAILED,
                "{} 前 posture={}（{}），不是已知的站立/趴下姿态".format(
                    where,
                    posture,
                    POSTURE_NAMES.get(posture),
                ),
                stage=Stage.PRECONDITION,
                hint="姿态未知或过渡中，不要在此时改变运动模式",
            )
    return latest


def _sm_snapshot(ros: Any, timeout_s: float) -> Dict[str, Any]:
    sampled = ros.wait_sample(
        ROUTE_SM_STATUS["topic"],
        ROUTE_SM_STATUS["type"],
        ROUTE_SM_STATUS["qos"],
        timeout_s,
    )
    snapshot = _parse_sm(sampled.get("sample"))
    snapshot["age_ms"] = sampled.get("age_ms")
    return snapshot


def _try_sm(ros: Any, timeout_s: float) -> Optional[Dict[str, Any]]:
    """只读读取状态机快照；超时返回 ``None``（不伪造）。"""
    try:
        return _sm_snapshot(ros, timeout_s)
    except VbotError as exc:
        if exc.code in (Code.AGENT_TIMEOUT, Code.SERVICE_TIMEOUT):
            return None
        raise


def _require_awake(
    ros: Any, clock: Callable[[], float], *, where: str
) -> Dict[str, Any]:
    """只读确认不在低功耗；低功耗下站起会被拒绝（system-peripherals 文档）。"""
    deadline = clock() + 2.0
    last = None
    while True:
        now = clock()
        if now >= deadline:
            break
        try:
            snapshot = _sm_snapshot(ros, max(0.1, min(0.5, deadline - now)))
        except VbotError as exc:
            if exc.code is Code.AGENT_TIMEOUT:
                continue
            raise
        last = snapshot
        if snapshot["category"] in (0, None):
            break
    if last is None:
        raise VbotError(
            Code.PRECONDITION_FAILED,
            "{} 前无法读取 /sm/status，未确认是否处于低功耗".format(where),
            stage=Stage.PRECONDITION,
            hint="先只读核对状态；不要在低功耗下提交站起或速度指令",
        )
    if last["in_power_saving"]:
        raise VbotError(
            Code.PRECONDITION_FAILED,
            "{} 前机器人处于低功耗（{}）".format(
                where, "/".join(last["active_state_path_names"]) or "POWER_SAVING"
            ),
            stage=Stage.PRECONDITION,
            hint="退出低功耗需要单独授权；低功耗下站起可能返回 SAFETY_REJECTED，不要反复提交",
        )
    return last


# -- 服务响应与终态 ------------------------------------------------------


def _require_accepted(response: Any, *, where: str) -> Dict[str, Any]:
    """服务受理才算进入下一阶段；未受统一 SERVICE_REJECTED，不自动重试。"""
    if not isinstance(response, dict):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的服务响应不是字典".format(where),
            stage=Stage.PROTOCOL,
        )
    success = response.get("success")
    error_code = response.get("error_code", 0)
    if isinstance(error_code, bool) or not isinstance(error_code, int):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的服务响应 error_code 不是整数：{!r}".format(
                where, error_code
            ),
            stage=Stage.PROTOCOL,
        )
    message = response.get("message")
    if not isinstance(message, str):
        message = ""
    if success is not True or error_code != 0:
        detail = dict(response)
        error_name = LOWLEVEL_ERROR_CODES.get(error_code)
        raise VbotError(
            Code.SERVICE_REJECTED,
            "{} 未受理：success={!r} error_code={}{} message={!r}".format(
                where,
                success,
                error_code,
                "（{}）".format(error_name) if error_name else "",
                message,
            ),
            stage=Stage.SERVICE_CALL,
            retryable=False,
            hint=(
                "未受理不等于可以重发：先只读确认姿态/低功耗/电量与其他控制方，"
                "再由人决定是否重新授权"
            ),
            detail=detail,
        )
    return response


def _wait_task_report(
    ros: Any,
    clock: Callable[[], float],
    req_id: str,
    timeout_s: float,
    *,
    where: str,
) -> Dict[str, Any]:
    """等匹配 ``req_id`` 的机身任务终态；其他 req_id 的报告不能结束本请求。"""
    deadline = clock() + timeout_s
    last_req_id = None
    while True:
        now = clock()
        if now >= deadline:
            break
        wait_s = max(0.1, min(0.5, deadline - now))
        try:
            sampled = ros.wait_sample(
                ROUTE_BODY_TASK_REPORT["topic"],
                ROUTE_BODY_TASK_REPORT["type"],
                ROUTE_BODY_TASK_REPORT["qos"],
                wait_s,
            )
        except VbotError as exc:
            if exc.code is Code.AGENT_TIMEOUT:
                continue
            raise
        report = _task_report(sampled.get("sample"))
        if report["req_id"] != req_id:
            last_req_id = report["req_id"]
            continue
        if report["status"] != 0:  # ServiceStatus.SUCCESS = 0
            raise VbotError(
                Code.SERVICE_REJECTED,
                "{} 执行阶段失败：status={}（{}）reason={!r}".format(
                    where,
                    report["status"],
                    report["status_name"],
                    report["reason"],
                ),
                stage=Stage.SERVICE_CALL,
                retryable=False,
                hint="现场检查机器人状态；不要盲目重发可能仍在执行或已失败的动作",
                detail=report,
            )
        if report["result_type"] != RESULT_TYPE["LOCOMOTION"]:
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "{} 的任务报告 result_type={}，不是 LOCOMOTION".format(
                    where, report["result_type"]
                ),
                stage=Stage.PROTOCOL,
                detail=report,
            )
        if report["stage"] == LOCOMOTION_STAGE["EXECUTE"]:
            return report
    detail = {"req_id": req_id, "timeout_ms": int(round(timeout_s * 1000.0))}
    if last_req_id is not None:
        detail["last_other_req_id"] = last_req_id
    raise VbotError(
        Code.SERVICE_TIMEOUT,
        "{} 在 {:.1f}s 内未收到 req_id={} 的 EXECUTE 终态，结果未知".format(
            where, timeout_s, req_id
        ),
        stage=Stage.SERVICE_CALL,
        retryable=False,
        hint="结果未知，不代表动作未执行：先查状态并现场确认，不要盲目重发",
        detail=detail,
    )


def _wait_action_report(
    ros: Any,
    clock: Callable[[], float],
    req_id: str,
    timeout_s: float,
    *,
    where: str,
) -> Dict[str, Any]:
    """等匹配 ``req_id`` 的机身动作终态（``action_family=BODY``）。"""
    deadline = clock() + timeout_s
    last_req_id = None
    while True:
        now = clock()
        if now >= deadline:
            break
        wait_s = max(0.1, min(0.5, deadline - now))
        try:
            sampled = ros.wait_sample(
                ROUTE_ACTION_REPORT["topic"],
                ROUTE_ACTION_REPORT["type"],
                ROUTE_ACTION_REPORT["qos"],
                wait_s,
            )
        except VbotError as exc:
            if exc.code is Code.AGENT_TIMEOUT:
                continue
            raise
        report = _action_report(sampled.get("sample"))
        if report["req_id"] != req_id:
            last_req_id = report["req_id"]
            continue
        if report["action_family"] != ACTION_FAMILY["BODY"]:
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "{} 的 req_id 匹配到 action_family={}（不是 BODY）".format(
                    where, report["action_family"]
                ),
                stage=Stage.PROTOCOL,
                detail=report,
            )
        if (
            report["terminal_status"] != 0  # SuccessTerminalStatus.SUCCESS = 0
            or report["error_code"] != 0
        ):
            raise VbotError(
                Code.SERVICE_REJECTED,
                "{} 终态失败：terminal_status={}（{}）error_code={} reason={!r}".format(
                    where,
                    report["terminal_status"],
                    report["terminal_name"],
                    report["error_code"],
                    report["reason"],
                ),
                stage=Stage.SERVICE_CALL,
                retryable=False,
                hint="现场检查机器人状态；不要盲目重发可能仍在执行或已失败的动作",
                detail=report,
            )
        return report
    detail = {"req_id": req_id, "timeout_ms": int(round(timeout_s * 1000.0))}
    if last_req_id is not None:
        detail["last_other_req_id"] = last_req_id
    raise VbotError(
        Code.SERVICE_TIMEOUT,
        "{} 在 {:.1f}s 内未收到 req_id={} 的动作终态，结果未知".format(
            where, timeout_s, req_id
        ),
        stage=Stage.SERVICE_CALL,
        retryable=False,
        hint="结果未知，不代表动作未执行：先查状态并现场确认，不要盲目重发",
        detail=detail,
    )


# -- 只读能力 ------------------------------------------------------------


def read_status(
    ros: Any,
    args: Optional[Dict[str, Any]] = None,
    *,
    clock: Optional[Callable[[], float]] = None,
) -> Dict[str, Any]:
    """读取一帧 /locomotion/status（只读，不推进、不触发任何动作）。"""
    del clock  # 与其它能力保持相同签名；单帧读取不需要观察窗口
    snapshot = status_snapshot(ros, args or {})
    return {
        "completion": "observation_only",
        "status": snapshot["status"],
        "age_ms": snapshot["age_ms"],
    }


def precheck(
    ros: Any,
    args: Optional[Dict[str, Any]] = None,
    *,
    clock: Optional[Callable[[], float]] = None,
) -> Dict[str, Any]:
    """只读前置检查：状态流新鲜度、姿态/动作、低功耗标志。

    只返回观察结果，不发送任何控制请求；``ready_for_motion`` 为 true 只表示
    软件前置看起来满足，不代表获准运动（仍需人对本次具体操作授权与现场监护）。
    """
    args = args or {}
    clock = clock or time.monotonic
    latest = _fresh_status(
        ros,
        clock,
        _precheck_window(args),
        require_idle=False,
        where="只读前置检查",
    )
    status = latest["status"]
    power = _try_sm(ros, 1.0)
    in_power_saving = None
    if power is not None:
        in_power_saving = power["in_power_saving"]
    ready = (
        status.get("posture") in (POSTURE["STANDING"], POSTURE["LYING"])
        and status.get("motion") == MOTION["IDLE"]
        and in_power_saving is not True
    )
    return {
        "completion": "observation_only",
        "status": status,
        "power_saving": power,
        "in_power_saving": in_power_saving,
        "ready_for_motion": bool(ready),
        "note": "只读观察；软件前置满足不等于获准运动，运动需单独授权与现场监护",
    }


# -- L3 运动能力 ---------------------------------------------------------


def wake(
    ros: Any,
    args: Optional[Dict[str, Any]] = None,
    *,
    clock: Optional[Callable[[], float]] = None,
) -> Dict[str, Any]:
    """退出低功耗：``/system/power_saving/enable`` 的 ``SetBool(data=False)``。

    服务成功只表示受理；完成后还要在 /sm/status 上看到新的状态样本且
    状态链不再包含 ``POWER_SAVING``，否则报错或标结果未知，不虚报成功。
    """
    args = args or {}
    clock = clock or time.monotonic
    timeout_s = _timeout_seconds(args, WAKE_TIMEOUT_MS)
    service_timeout = _service_timeout(args)
    before = _try_sm(ros, min(timeout_s, 5.0))
    if before is not None and not before["in_power_saving"]:
        return {
            "action": "wake",
            "completion": "observation_only",
            "already_awake": True,
            "service": None,
            "state_before": before,
            "state_after": before,
            "timeout_ms": int(round(timeout_s * 1000.0)),
            "note": "只读观察显示未处于低功耗，未发送退出低功耗请求",
        }
    baseline_raw = _prime(ros, ROUTE_SM_STATUS)
    baseline_stamp = _header_stamp_ns(baseline_raw)
    response = ros.call(
        SERVICE_POWER_SAVING["name"],
        SERVICE_POWER_SAVING["type"],
        {"data": False},
        service_timeout,
    )
    _require_accepted(response, where="退出低功耗（/system/power_saving/enable）")
    after = _watch_awake(
        ros,
        clock,
        timeout_s,
        baseline_stamp=baseline_stamp,
        where="退出低功耗",
    )
    return {
        "action": "wake",
        "completion": "completed_signal",
        "service": response,
        "state_before": before,
        "state_after": after,
        "timeout_ms": int(round(timeout_s * 1000.0)),
        "note": "服务已受理，且 /sm/status 的新样本显示已离开 POWER_SAVING",
    }


def _watch_awake(
    ros: Any,
    clock: Callable[[], float],
    window_s: float,
    *,
    baseline_stamp: Optional[int],
    where: str,
) -> Dict[str, Any]:
    """等服务后的 /sm/status 新样本，确认状态链不再包含 POWER_SAVING。"""
    deadline = clock() + window_s
    latest = None
    while True:
        now = clock()
        if now >= deadline:
            break
        try:
            snapshot = _sm_snapshot(ros, max(0.1, min(0.5, deadline - now)))
        except VbotError as exc:
            if exc.code is Code.AGENT_TIMEOUT:
                continue
            raise
        if snapshot["category"] not in (0, None):
            continue
        latest = snapshot
        fresh = baseline_stamp is None or snapshot["stamp_ns"] != baseline_stamp
        if fresh and not snapshot["in_power_saving"]:
            return snapshot
    if latest is None:
        raise VbotError(
            Code.SERVICE_TIMEOUT,
            "{} 在 {:.1f}s 内未收到 /sm/status 的后续状态样本，结果未知".format(
                where, window_s
            ),
            stage=Stage.SERVICE_CALL,
            retryable=False,
            hint="结果未知：只读复查状态后再决定，不要反复提交退出低功耗",
        )
    raise VbotError(
        Code.INTERNAL,
        "{} 服务返回成功，但 {:.1f}s 内状态机仍处于 POWER_SAVING".format(
            where, window_s
        ),
        stage=Stage.SERVICE_CALL,
        retryable=False,
        hint="先只读复查 /sm/status 与现场状态；不要在此状态下站起",
        detail=latest,
    )


def stand(
    ros: Any,
    args: Optional[Dict[str, Any]] = None,
    *,
    clock: Optional[Callable[[], float]] = None,
) -> Dict[str, Any]:
    """站起：``/locomotion/set_run_mode``，``MANUAL`` + ``traction_user_param``。

    locomotion 文档要求：核心站起用 MANUAL=0 且显式
    ``traction_user_param.is_user_param=false``；MANUAL 的 EXECUTE 报告只表示
    控制器已启动，不表示物理站起完成，所以返回 ``completion="action_continues"``。
    """
    args = args or {}
    clock = clock or time.monotonic
    timeout_s = _timeout_seconds(args, MOTION_TIMEOUT_MS)
    service_timeout = _service_timeout(args)
    latest = _fresh_status(
        ros,
        clock,
        _precheck_window(args),
        require_idle=True,
        where="站起",
    )
    power = _require_awake(ros, clock, where="站起")
    req_id = _req_id(args, "vbotkit-stand-")
    _prime(ros, ROUTE_BODY_TASK_REPORT)
    fields = {
        "target_state": 1,
        "mode": RUN_MODE["MANUAL"],
        "req_id": req_id,
        "pre_check": False,
        "has_is_traction_user_param": True,
        "is_traction_user_param": False,
    }
    response = ros.call(
        SERVICE_SET_RUN_MODE["name"],
        SERVICE_SET_RUN_MODE["type"],
        fields,
        service_timeout,
    )
    _require_accepted(response, where="站起（set_run_mode MANUAL）")
    report = _wait_task_report(
        ros, clock, req_id, timeout_s, where="站起"
    )
    return {
        "action": "stand",
        "completion": "action_continues",
        "req_id": req_id,
        "accepted": True,
        "service": response,
        "terminal": report,
        "status_before": latest["status"],
        "power_saving": power["in_power_saving"],
        "timeout_ms": int(round(timeout_s * 1000.0)),
        "note": "EXECUTE 报告只证明控制器已启动；物理站起与稳定性需现场确认",
    }


def lie_down(
    ros: Any,
    args: Optional[Dict[str, Any]] = None,
    *,
    clock: Optional[Callable[[], float]] = None,
) -> Dict[str, Any]:
    """趴下：``/sm/action/lowlevel``，``SAFE_LAYDOWN_SEQUENCE=4``。"""
    return _lowlevel_sequence(
        ros,
        args,
        clock,
        action="lie_down",
        mode=LOWLEVEL_MODE["SAFE_LAYDOWN_SEQUENCE"],
        require_idle=True,
    )


def safe_stop(
    ros: Any,
    args: Optional[Dict[str, Any]] = None,
    *,
    clock: Optional[Callable[[], float]] = None,
) -> Dict[str, Any]:
    """软件安全停止：``/sm/action/lowlevel``，``SAFE_STOP_SEQUENCE=3``。

    这不是急停：只发软件安全停止序列并等动作终态；机身电源键/App 才是急停。
    """
    return _lowlevel_sequence(
        ros,
        args,
        clock,
        action="safe_stop",
        mode=LOWLEVEL_MODE["SAFE_STOP_SEQUENCE"],
        require_idle=False,
    )


def _lowlevel_sequence(
    ros: Any,
    args: Optional[Dict[str, Any]],
    clock: Optional[Callable[[], float]],
    *,
    action: str,
    mode: int,
    require_idle: bool,
) -> Dict[str, Any]:
    args = args or {}
    clock = clock or time.monotonic
    timeout_s = _timeout_seconds(args, MOTION_TIMEOUT_MS)
    service_timeout = _service_timeout(args)
    latest = _fresh_status(
        ros,
        clock,
        _precheck_window(args),
        require_idle=require_idle,
        where="{}（lowlevel action）".format(action),
    )
    req_id = _req_id(args, "vbotkit-{}-".format(action))
    _prime(ros, ROUTE_ACTION_REPORT)
    fields = {
        "target_state": 1,
        "mode": mode,
        "req_id": req_id,
        "pre_check": False,
        "action_path": "",
        "action_params_json": "",
    }
    response = ros.call(
        SERVICE_LOWLEVEL_ACTION["name"],
        SERVICE_LOWLEVEL_ACTION["type"],
        fields,
        service_timeout,
    )
    _require_accepted(
        response,
        where="{}（lowlevel_action mode={}）".format(action, mode),
    )
    report = _wait_action_report(
        ros, clock, req_id, timeout_s, where=action
    )
    return {
        "action": action,
        "completion": "completed_signal",
        "mode": mode,
        "req_id": req_id,
        "accepted": True,
        "service": response,
        "terminal": report,
        "status_before": latest["status"],
        "timeout_ms": int(round(timeout_s * 1000.0)),
        "note": "收到匹配 req_id 的动作终态；最终姿态与稳定性仍需现场确认",
    }


def head_angle(
    ros: Any,
    args: Optional[Dict[str, Any]] = None,
    *,
    clock: Optional[Callable[[], float]] = None,
) -> Dict[str, Any]:
    """头部角度：``/head_action``，``ANGLE_CONTROL`` 与 ``[pitch, yaw]``（弧度）。

    ``rcp-commands.zh-CN.md:56`` 说明 target_angles 是两个有限弧度值，物理范围
    依赖机器人配置，schema 没给通用安全范围，因此本模块只校验有限数值，
    不猜测限位。服务受理不等于头部已到达目标角度。
    """
    del clock  # 头部角度不等待可观测终态；保留签名便于统一接线
    args = args or {}
    pitch = _float_arg(args, "pitch")
    yaw = _float_arg(args, "yaw")
    duration_ms = _int_arg(
        args, "duration_ms", default=0, low=-1, high=60000
    )
    loop_enabled = _bool_arg(args, "loop_enabled", default=False)
    playback_rate = _float_arg(args, "playback_rate", default=1.0, low=None)
    if playback_rate <= 0:
        _bad_request(
            "playback_rate 必须为正数，收到 {}".format(playback_rate),
            hint="schema 注释：1.0 为正常速度，0.5 半速，2.0 两倍速",
        )
    service_timeout = _service_timeout(args)
    req_id = _req_id(args, "vbotkit-head-")
    fields = {
        "target_state": HEAD_TARGET_STATE["ON"],
        "mode": HEAD_MODE["ANGLE_CONTROL"],
        "req_id": req_id,
        "pre_check": False,
        "action_path": "",
        "duration_ms": duration_ms,
        "loop_enabled": loop_enabled,
        "playback_rate": playback_rate,
        "target_angles": [pitch, yaw],
    }
    response = ros.call(
        SERVICE_HEAD_ACTION["name"],
        SERVICE_HEAD_ACTION["type"],
        fields,
        service_timeout,
    )
    _require_accepted(
        response, where="头部角度（head_action ANGLE_CONTROL）"
    )
    return {
        "action": "head_angle",
        "completion": "commanded_only",
        "req_id": req_id,
        "target_angles": [pitch, yaw],
        "duration_ms": duration_ms,
        "service": response,
        "note": "服务受理不等于头部已到达目标角度；schema 未给物理限位",
    }


# -- 速度流 --------------------------------------------------------------


def _clamp(value: float, low: float, high: float) -> float:
    """把发布值夹到 routes.json bounds 内（发布路径的最后一道限幅）。"""
    return max(low, min(high, float(value)))


def _twist(
    linear_x: float, linear_y: float, angular_z: float
) -> Dict[str, Dict[str, float]]:
    """构造 Twist，并在发布路径上再限幅一次。

    公开入口已经拒绝越界参数（``BAD_REQUEST``），这里是防御性限幅，保证
    即使内部调用方算错也绝不发出超出 routes.json bounds 的速度；其余三个
    分量精确 0（``exact_zero_fields``）。
    """
    return {
        "linear": {
            "x": _clamp(linear_x, -MAX_LINEAR_MPS, MAX_LINEAR_MPS),
            "y": _clamp(linear_y, -MAX_LINEAR_MPS, MAX_LINEAR_MPS),
            "z": 0.0,
        },
        "angular": {
            "x": 0.0,
            "y": 0.0,
            "z": _clamp(angular_z, -MAX_ANGULAR_RPS, MAX_ANGULAR_RPS),
        },
    }


ZERO_TWIST = _twist(0.0, 0.0, 0.0)


class _RclpyTwistPublisher:
    """设备端 rclpy Twist 发布器（惰性导入；liveliness lease 不可降级）。

    发布 QoS 与 ``vbot-quickstart/device/vbot_device_agent.py`` 的已验证实现一致：
    reliable / volatile / keep_last / depth 1 / ``MANUAL_BY_TOPIC`` /
    lease 250 ms / deadline 100 ms。
    """

    def __init__(
        self,
        topic: str = ROUTE_VELOCITY["topic"],
        type_str: str = ROUTE_VELOCITY["type"],
    ) -> None:
        try:
            import rclpy
            from rclpy.duration import Duration
            from rclpy.qos import (
                DurabilityPolicy,
                HistoryPolicy,
                LivelinessPolicy,
                QoSProfile,
                ReliabilityPolicy,
            )
        except Exception as exc:  # pragma: no cover - 依赖设备环境
            raise VbotError(
                Code.RCLPY_UNAVAILABLE,
                "速度发布器需要设备端 rclpy（{!r}）".format(exc),
                stage=Stage.DEVICE_ENV,
                hint="按 AGENTS.md 6.2 先 source ROS/Aorta 环境；离线环境请注入 publisher",
            ) from exc
        self._rclpy = rclpy
        self._owns_init = False
        self._node = None
        self._publisher = None
        self._closed = False
        try:
            self._msg_type = resolve_type(type_str)
            qos = QoSProfile(depth=1)
            qos.reliability = ReliabilityPolicy.RELIABLE
            qos.durability = DurabilityPolicy.VOLATILE
            qos.history = HistoryPolicy.KEEP_LAST
            qos.liveliness = LivelinessPolicy.MANUAL_BY_TOPIC
            qos.liveliness_lease_duration = Duration(
                nanoseconds=HEARTBEAT_MS * 1_000_000
            )
            qos.deadline = Duration(nanoseconds=100_000_000)
        except VbotError:
            raise
        except Exception as exc:  # pragma: no cover - rclpy 版本差异
            raise VbotError(
                Code.RCLPY_UNAVAILABLE,
                "无法构建带 liveliness lease 的速度发布 QoS（{!r}）".format(
                    exc
                ),
                stage=Stage.DEVICE_ENV,
                hint="liveliness lease 是运动保护的一部分，不能降级为默认 QoS",
            ) from exc
        if not rclpy.ok():
            rclpy.init()
            self._owns_init = True
        self._node = rclpy.create_node("vbotkit_velocity")
        self._publisher = self._node.create_publisher(
            self._msg_type, topic, qos
        )

    def publish(self, twist: Dict[str, Dict[str, float]]) -> None:
        message = self._msg_type()
        message.linear.x = float(twist["linear"]["x"])
        message.linear.y = float(twist["linear"]["y"])
        message.linear.z = 0.0
        message.angular.x = 0.0
        message.angular.y = 0.0
        message.angular.z = float(twist["angular"]["z"])
        self._publisher.publish(message)

    def assert_liveliness(self) -> None:
        self._publisher.assert_liveliness()

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            if self._node is not None and self._publisher is not None:
                self._node.destroy_publisher(self._publisher)
        except Exception:  # pragma: no cover - 关闭竞态
            pass
        try:
            if self._node is not None:
                self._node.destroy_node()
        except Exception:  # pragma: no cover - 关闭竞态
            pass
        if self._owns_init and self._rclpy.ok():
            try:
                self._rclpy.shutdown()
            except Exception:  # pragma: no cover - 关闭竞态
                pass


PublisherFactory = Callable[[], Any]


class VelocityStream:
    """20 Hz 速度流：限幅、deadman 归零、退出归零。

    用法（设备端 Agent 接线）::

        stream = VelocityStream()
        stream.start(ros)                 # 可选只读前置：站姿 + 非低功耗
        stream.set_velocity(linear_x=0.2, angular_z=0.3)
        ...
        stream.stop()                     # 连发 8 帧零速并释放发布器

    发布器可通过 ``publisher`` 注入（离线测试），或在 ``start()`` 时按需创建
    rclpy 发布器；rclpy 不可用会抛 ``RCLPY_UNAVAILABLE``，不会伪造成功。
    越界的设定值直接抛 ``BAD_REQUEST``（SAFETY 声明 ``out_of_range="reject"``）。
    """

    def __init__(
        self,
        publisher: Optional[Any] = None,
        *,
        clock: Optional[Callable[[], float]] = None,
        sleep: Optional[Callable[[float], None]] = None,
        period_s: float = VELOCITY_PERIOD_S,
        deadman_s: float = DEADMAN_MS / 1000.0,
        publisher_factory: Optional[PublisherFactory] = None,
    ) -> None:
        if period_s <= 0:
            raise VbotError(
                Code.BAD_REQUEST,
                "period_s 必须为正数",
                stage=Stage.PROTOCOL,
            )
        if deadman_s <= 0:
            raise VbotError(
                Code.BAD_REQUEST,
                "deadman_s 必须为正数",
                stage=Stage.PROTOCOL,
            )
        self._publisher = publisher
        self._owns_publisher = False
        self._publisher_factory = publisher_factory or _RclpyTwistPublisher
        self._clock = clock or time.monotonic
        self._sleep = sleep or time.sleep
        self._period_s = float(period_s)
        self._deadman_s = float(deadman_s)
        self._state_lock = threading.Lock()
        self._publish_lock = threading.Lock()
        self._setpoint = None
        self._set_at = 0.0
        self._frames = 0
        self._zero_frames = 0
        self._deadman_tripped = False
        self._stop_event = threading.Event()
        self._thread = None
        self._running = False
        self._closed = False
        self._error = None

    # -- 生命周期 --------------------------------------------------------

    def _ensure_publisher(self) -> None:
        if self._publisher is not None:
            return
        self._publisher = self._publisher_factory()
        self._owns_publisher = True

    def start(
        self,
        ros: Optional[Any] = None,
        *,
        background: bool = True,
    ) -> Dict[str, Any]:
        """启动速度流；``ros`` 非空时先做只读前置（站姿 + 非低功耗）。"""
        if self._running:
            raise VbotError(
                Code.PRECONDITION_FAILED,
                "速度流已经启动",
                stage=Stage.PRECONDITION,
            )
        if self._closed:
            raise VbotError(
                Code.PRECONDITION_FAILED,
                "速度流已关闭，不能重新启动；请新建一个 VelocityStream",
                stage=Stage.PRECONDITION,
            )
        if ros is not None:
            latest = _fresh_status(
                ros,
                self._clock,
                PRECHECK_TIMEOUT_MS / 1000.0,
                require_idle=True,
                where="速度流启动",
            )
            posture = latest["status"].get("posture")
            if posture != POSTURE["STANDING"]:
                raise VbotError(
                    Code.PRECONDITION_FAILED,
                    "速度控制只在站姿（STANDING）下接受，当前 posture={}（{}）".format(
                        posture, POSTURE_NAMES.get(posture)
                    ),
                    stage=Stage.PRECONDITION,
                    hint="先只读确认站姿并现场监护；不要躺着给速度",
                )
            _require_awake(ros, self._clock, where="速度流启动")
        self._ensure_publisher()
        self._stop_event.clear()
        self._running = True
        if background:
            self._thread = threading.Thread(
                target=self._loop, name="vbotkit-velocity", daemon=True
            )
            self._thread.start()
        return self.status()

    def _loop(self) -> None:
        while not self._stop_event.is_set():
            started = self._clock()
            try:
                self.publish_once()
            except VbotError as exc:
                self._error = exc
                self._stop_event.set()
                return
            remaining = self._period_s - (self._clock() - started)
            if remaining > 0:
                self._stop_event.wait(remaining)

    def stop(self, *, reason: str = "stop") -> Dict[str, Any]:
        """停止并归零：先停线程，再连发 ``VELOCITY_STOP_FRAMES`` 帧零速。"""
        del reason
        self._stop_event.set()
        thread = self._thread
        if thread is not None and thread.is_alive():
            if thread is not threading.current_thread():
                thread.join(timeout=max(1.0, self._period_s * 20))
        self._thread = None
        self._running = False
        with self._state_lock:
            self._setpoint = None
            self._set_at = 0.0
        if self._publisher is not None:
            for index in range(VELOCITY_STOP_FRAMES):
                self._publish_velocity((0.0, 0.0, 0.0))
                if index + 1 < VELOCITY_STOP_FRAMES:
                    self._sleep(self._period_s)
            if self._owns_publisher:
                try:
                    self._publisher.close()
                except Exception as exc:  # pragma: no cover - 关闭竞态
                    raise VbotError(
                        Code.INTERNAL,
                        "关闭速度发布器失败：{!r}".format(exc),
                        stage=Stage.SERVICE_CALL,
                    ) from exc
        self._closed = True
        return self.status()

    def close(self) -> Dict[str, Any]:
        return self.stop(reason="close")

    # -- 设定与发布 ------------------------------------------------------

    def set_velocity(
        self,
        linear_x: float = 0.0,
        linear_y: float = 0.0,
        angular_z: float = 0.0,
    ) -> Dict[str, Any]:
        if not self._running:
            raise VbotError(
                Code.PRECONDITION_FAILED,
                "速度流未启动；先 start() 再设定速度",
                stage=Stage.PRECONDITION,
            )
        vx = _finite_arg(
            linear_x,
            field="linear_x",
            low=-MAX_LINEAR_MPS,
            high=MAX_LINEAR_MPS,
        )
        vy = _finite_arg(
            linear_y,
            field="linear_y",
            low=-MAX_LINEAR_MPS,
            high=MAX_LINEAR_MPS,
        )
        wz = _finite_arg(
            angular_z,
            field="angular_z",
            low=-MAX_ANGULAR_RPS,
            high=MAX_ANGULAR_RPS,
        )
        now = self._clock()
        with self._state_lock:
            self._setpoint = (vx, vy, wz)
            self._set_at = now
            self._deadman_tripped = False
        return {
            "linear_x": vx,
            "linear_y": vy,
            "angular_z": wz,
            "set_at": now,
            "deadman_ms": int(round(self._deadman_s * 1000.0)),
        }

    def set_from_args(self, args: Optional[Dict[str, Any]]) -> Dict[str, Any]:
        args = args or {}
        return self.set_velocity(
            linear_x=_float_arg(args, "linear_x", default=0.0),
            linear_y=_float_arg(args, "linear_y", default=0.0),
            angular_z=_float_arg(args, "angular_z", default=0.0),
        )

    def publish_once(self, now: Optional[float] = None) -> Dict[str, Any]:
        """发布一帧：有新设定用设定值，超过 deadman 或没有设定则发零。"""
        if self._publisher is None:
            raise VbotError(
                Code.PRECONDITION_FAILED,
                "速度发布器尚未创建；先 start()",
                stage=Stage.PRECONDITION,
            )
        moment = self._clock() if now is None else float(now)
        with self._state_lock:
            setpoint = self._setpoint
            set_at = self._set_at
        stale = setpoint is None or (moment - set_at) > self._deadman_s
        velocity = (0.0, 0.0, 0.0) if stale else setpoint
        self._deadman_tripped = stale and setpoint is not None
        self._publish_velocity(velocity)
        return {
            "linear_x": velocity[0],
            "linear_y": velocity[1],
            "angular_z": velocity[2],
            "stale": bool(stale),
            "deadman_tripped": bool(self._deadman_tripped),
            "at": moment,
        }

    def _publish_velocity(self, velocity: Tuple[float, float, float]) -> None:
        twist = _twist(*velocity)
        with self._publish_lock:
            self._publisher.publish(twist)
            try:
                self._publisher.assert_liveliness()
            except AttributeError:
                raise VbotError(
                    Code.INTERNAL,
                    "速度发布器缺少 assert_liveliness；liveliness lease 不可省略",
                    stage=Stage.SERVICE_CALL,
                    hint="按 AGENTS.md 8.3 的运动不变量补齐 liveliness 保护",
                )
            self._frames += 1
            if velocity == (0.0, 0.0, 0.0):
                self._zero_frames += 1

    # -- 状态 ------------------------------------------------------------

    def status(self) -> Dict[str, Any]:
        with self._state_lock:
            setpoint = self._setpoint
            set_at = self._set_at
        if setpoint is None:
            age_ms = None
        else:
            age_ms = max(0, int(round((self._clock() - set_at) * 1000.0)))
        return {
            "running": self._running,
            "closed": self._closed,
            "setpoint": (
                None
                if setpoint is None
                else {
                    "linear_x": setpoint[0],
                    "linear_y": setpoint[1],
                    "angular_z": setpoint[2],
                }
            ),
            "setpoint_age_ms": age_ms,
            "deadman_ms": int(round(self._deadman_s * 1000.0)),
            "deadman_tripped": self._deadman_tripped,
            "frames": self._frames,
            "zero_frames": self._zero_frames,
            "rate_hz": int(round(1.0 / self._period_s)),
            "limits": VELOCITY_LIMITS,
            "error": None if self._error is None else self._error.to_dict(),
        }


def velocity_command(
    ros: Any,
    args: Optional[Dict[str, Any]] = None,
    *,
    publisher: Optional[Any] = None,
    publisher_factory: Optional[PublisherFactory] = None,
    clock: Optional[Callable[[], float]] = None,
    sleep: Optional[Callable[[float], None]] = None,
) -> Dict[str, Any]:
    """按 ``duration_ms`` 以 20 Hz 发一串速度，然后连发零速退出。

    这是给“单次小步/遥控命令”用的有界实现；长驻遥控请用
    :class:`VelocityStream`（它带 0.2 s deadman，本函数每个调用自身即完整窗口）。
    前置：状态流新鲜、姿态 STANDING、非低功耗；``ros`` 只用于这些只读检查。
    """
    args = args or {}
    clock = clock or time.monotonic
    sleep = sleep or time.sleep
    vx = _float_arg(
        args,
        "linear_x",
        default=0.0,
        low=-MAX_LINEAR_MPS,
        high=MAX_LINEAR_MPS,
    )
    vy = _float_arg(
        args,
        "linear_y",
        default=0.0,
        low=-MAX_LINEAR_MPS,
        high=MAX_LINEAR_MPS,
    )
    wz = _float_arg(
        args,
        "angular_z",
        default=0.0,
        low=-MAX_ANGULAR_RPS,
        high=MAX_ANGULAR_RPS,
    )
    duration_ms = _int_arg(
        args,
        "duration_ms",
        default=VELOCITY_DEFAULT_DURATION_MS,
        low=100,
        high=10000,
    )
    latest = _fresh_status(
        ros,
        clock,
        _precheck_window(args),
        require_idle=True,
        where="速度控制",
    )
    posture = latest["status"].get("posture")
    if posture != POSTURE["STANDING"]:
        raise VbotError(
            Code.PRECONDITION_FAILED,
            "速度控制只在站姿（STANDING）下接受，当前 posture={}（{}）".format(
                posture, POSTURE_NAMES.get(posture)
            ),
            stage=Stage.PRECONDITION,
            hint="先只读确认站姿并现场监护；不要躺着给速度",
        )
    _require_awake(ros, clock, where="速度控制")
    frames = max(1, int(round(duration_ms / 1000.0 * VELOCITY_HZ)))
    owned = publisher is None
    active = publisher
    if active is None:
        factory = publisher_factory or _RclpyTwistPublisher
        active = factory()
    twist = _twist(vx, vy, wz)
    try:
        for index in range(frames):
            active.publish(dict(twist))
            active.assert_liveliness()
            if index + 1 < frames:
                sleep(VELOCITY_PERIOD_S)
    finally:
        for index in range(VELOCITY_STOP_FRAMES):
            active.publish(_twist(0.0, 0.0, 0.0))
            active.assert_liveliness()
            if index + 1 < VELOCITY_STOP_FRAMES:
                sleep(VELOCITY_PERIOD_S)
        if owned:
            try:
                active.close()
            except Exception as exc:  # pragma: no cover - 关闭竞态
                raise VbotError(
                    Code.INTERNAL,
                    "关闭速度发布器失败：{!r}".format(exc),
                    stage=Stage.SERVICE_CALL,
                ) from exc
    return {
        "action": "velocity",
        "completion": "commanded_only",
        "linear_x": vx,
        "linear_y": vy,
        "angular_z": wz,
        "duration_ms": duration_ms,
        "frames": frames,
        "zero_frames": VELOCITY_STOP_FRAMES,
        "rate_hz": VELOCITY_HZ,
        "deadman_ms": DEADMAN_MS,
        "note": "已按 20 Hz 发布并归零；bridge 250 ms deadman 是外部保护，不由本模块保证",
    }
