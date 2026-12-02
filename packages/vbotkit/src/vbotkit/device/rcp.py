"""RCP 动作能力：预设动作、内联 DAG 与取消（``/rcp/execute_task``，单 goal 串行）。

设备端 rclpy 代理在 ``/opt/vita`` 环境内运行；本模块导入时不要求 rclpy，
只有真正需要 action 客户端时才惰性导入（见 :class:`RcpActionClient`）。
``ros.py`` 只提供 ``wait_sample``/``call``，没有 action 原语，因此 action 客户端
在本模块内部自建，做法与 ``motion.py`` 的 ``_RclpyTwistPublisher`` 相同。

事实来源（字段名、枚举、QoS、限制都取自这些文件，不凭印象）：

- 路由、QoS 与单写者限制：``.reference/vbot-lab/schemas/ros2/routes.json:954-985``
  （``rcp.execute_task``：``aorta_msgs/action/ExecuteTask``，reliable/volatile/
  keep_last/depth 4，``single_writer=true``、``deadman_ms=null``、``rate_per_second=5``）；
  ``/rcp/trace`` 见同一文件 ``:1023-1044``（reliable/transient_local/depth 10）。
- goal/result/feedback 字段：``schemas/ros2/aorta_msgs/action/ExecuteTask.action``
  （``source``、``INPUT_TYPE_*`` 0/1/2、``input_dag_spec``、``input_dag_preset_ref``、
  ``user_interaction_context``+``has_user_interaction_context``；result 的
  ``duration_ms``/``error_category``）。
- DAG 结构：``aorta_msgs/msg/DagSpec.msg``、``DagNode.msg``（13 个
  ``COMMAND_TYPE_*`` 常量与对应 ``command_*`` 字段）、``DagPresetRef.msg``、
  ``TemplateArg.msg``、``SleepCommand.msg``、``BarrierCommand.msg``、
  ``NodeLifecycle.msg``、``ResourceId.msg``、``ExecuteTaskErrorCategory.msg``。
- 追踪事件：``function_msgs/msg/TraceEvent.msg``（``EVENT_TYPE_*`` 常量）。
- 行为、完成条件与取消语义：``docs/interfaces/rcp.zh-CN.md:17-46``、
  ``docs/guides/rcp-dag.zh-CN.md:96-200``、``docs/guides/rcp-presets.zh-CN.md``。
- 已验证的客户端调用顺序：``vbot-quickstart/device/vbot_device_agent.py:1395-1449``
  （``wait_for_server`` → ``send_goal_async`` → ``get_result_async``，每次
  ``spin_until_future_complete`` 都带超时）。

安全语义（对应 ``docs/architecture/decisions.md`` 的 B6/B10 与 AGENTS.md 第 8 节）：

- **goal 受理不等于动作完成。** 只有收到 action 终态 result 才写
  ``completion="completed_signal"``；只拿到受理（``wait=False``）只能写
  ``commanded_only``，并在 ``note`` 里说明任务可能仍在设备上执行。
- **bridge 同时只允许一个 goal**（``rcp.zh-CN.md:42``）。``accepted=False`` 时
  ROS action 协议不告诉我们原因：可能是 ``GOAL_BUSY``，也可能是 provider 拒绝，
  所以统一 ``SERVICE_REJECTED``（``retryable=False``），并在 hint 里写明两种可能；
  不猜 ``GOAL_BUSY`` 错误码，也不自动重试。
- **等待超时 = 结果未知**，不是“没执行”，也不是取消（``rcp.zh-CN.md:45``）：
  抛 ``SERVICE_TIMEOUT``（退出码 124）并保留 ``task_id``/``goal_id``/``preset``
  供人核对；不自动重发。
- **取消是请求**（``rcp.zh-CN.md:44``）：``cancel_accepted`` 只代表进入
  ``CANCELING``；本模块必须等到终态，或明确报超时/取消未被受理。
- **不伪造字段**：本模块只构造 Schema 里有定义、文档里有示例的两类 DAG 命令
  （``SleepCommand``、``BarrierCommand``）。其他命令类型、``preconditions``、
  非空 ``condition`` 一律 ``CAPABILITY_UNAVAILABLE`` 并说明原因，绝不静默降级。
- **不做姿态/电量前置采样**：RCP 预设可能是纯表情/灯光，也可能是运动
  （``rcp-presets.zh-CN.md`` 里 ``actions/WAVE.json`` 就是运动）；
  提交前不知道是哪一类，因此 L3 前置由调用方（agent/操作者）在提交前用
  ``motion.precheck`` / ``status.subscribe`` 确认，本模块不假装替它把关。

未实机确认项（本机无 rclpy、不连设备）：action 客户端在真机上的
QoS/liveliness、``wait_for_server`` 时长、``GOAL_BUSY`` 的实际返回形态、DAG_SPEC
内联图是否被 bridge 完整接受、以及 ``/rcp/trace`` 的采样时延。
"""

from __future__ import annotations

import json
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Tuple

from ..errors import Code, Stage, VbotError
from .ros import build_request, message_to_dict, resolve_type

__all__ = [
    "ROUTE_RCP_EXECUTE_TASK",
    "ROUTE_RCP_TRACE",
    "INPUT_TYPE",
    "INPUT_TYPE_NAMES",
    "NODE_LIFECYCLE",
    "NODE_LIFECYCLE_NAMES",
    "RESOURCE_ID",
    "COMMAND_TYPES",
    "COMMAND_FIELDS",
    "COMMAND_PAYLOAD_FIELDS",
    "SUPPORTED_COMMANDS",
    "ERROR_CATEGORY",
    "EVENT_TYPES",
    "DAG_SPEC_FIELDS",
    "DAG_NODE_FIELDS",
    "DAG_UNSUPPORTED_FIELDS",
    "DEFAULT_TIMEOUT_MS",
    "DEFAULT_SOURCE",
    "SERVER_WAIT_S",
    "RCP_TIMEOUT_MS",
    "MAX_INT32_MS",
    "MAX_PRESET_PATH_CHARS",
    "RcpActionClient",
    "default_client",
    "close_default_client",
    "normalise_dag_spec",
    "goal_status_name",
    "preset",
    "dag",
    "cancel",
    "trace",
    "run",
]

# -- 路由定义（取自 routes.json，不凭印象） ------------------------------

#: 执行动作：``routes.json:954-985``（``rcp.execute_task``，action，单写者）。
ROUTE_RCP_EXECUTE_TASK = {
    "name": "/rcp/execute_task",
    "type": "aorta_msgs/action/ExecuteTask",
    "qos": {
        "reliability": "reliable",
        "durability": "volatile",
        "history": "keep_last",
        "depth": 4,
    },
}

#: 追踪事件：``routes.json:1023-1044``（``rcp.trace``，transient_local 保留最近样本）。
ROUTE_RCP_TRACE = {
    "topic": "/rcp/trace",
    "type": "function_msgs/msg/TraceEvent",
    "qos": {
        "reliability": "reliable",
        "durability": "transient_local",
        "history": "keep_last",
        "depth": 10,
    },
}

# -- 枚举（逐条转录自 Schema；文档行号写在注释里） ----------------------

#: ``aorta_msgs/action/ExecuteTask.action:20-22`` 的 ``input_type`` 常量。
INPUT_TYPE = {"NONE": 0, "DAG_SPEC": 1, "DAG_PRESET_REF": 2}
INPUT_TYPE_NAMES = {value: name for name, value in INPUT_TYPE.items()}

#: ``aorta_msgs/msg/NodeLifecycle.msg:11-14``（FlatBuffers 原值，含 UNSPECIFIED）。
NODE_LIFECYCLE = {"UNSPECIFIED": 0, "NORMAL": 1, "DAEMON": 2, "BARRIER": 3}
NODE_LIFECYCLE_NAMES = {value: name for name, value in NODE_LIFECYCLE.items()}

#: ``aorta_msgs/msg/ResourceId.msg:11-20``。枚举存在不代表设备有该硬件。
RESOURCE_ID = {
    "NONE": 0,
    "LEGS": 1,
    "HEAD": 2,
    "SCREEN": 3,
    "LIGHT": 4,
    "AUDIO_OUT": 5,
    "AUDIO_IN": 6,
    "ARMS": 7,
    "SENSORS": 8,
    "NO_EFFECT": 9,
}

#: ``aorta_msgs/msg/DagNode.msg:18-32`` 的 13 个 union 常量。
COMMAND_TYPES = {
    "NONE": 0,
    "BARRIER_COMMAND": 1,
    "BODY_COMMAND": 2,
    "HEAD_COMMAND": 3,
    "LIGHT_COMMAND": 4,
    "EMOTION_COMMAND": 5,
    "SPEAK_COMMAND": 6,
    "VLN_COMMAND": 7,
    "LOCOMOTION_COMMAND": 8,
    "BASE_ACTION_COMMAND": 9,
    "NAVIGATE_COMMAND": 10,
    "SLEEP_COMMAND": 11,
    "VLN_SESSION_COMMAND": 12,
    "DSL_TASK_COMMAND": 13,
}

#: ``DagNode.msg:33-45``：``command_type`` 选中的 ``command_*`` 字段名。
COMMAND_FIELDS = {
    "NONE": "",
    "BARRIER_COMMAND": "command_barrier_command",
    "BODY_COMMAND": "command_body_command",
    "HEAD_COMMAND": "command_head_command",
    "LIGHT_COMMAND": "command_light_command",
    "EMOTION_COMMAND": "command_emotion_command",
    "SPEAK_COMMAND": "command_speak_command",
    "VLN_COMMAND": "command_vln_command",
    "LOCOMOTION_COMMAND": "command_locomotion_command",
    "BASE_ACTION_COMMAND": "command_base_action_command",
    "NAVIGATE_COMMAND": "command_navigate_command",
    "SLEEP_COMMAND": "command_sleep_command",
    "VLN_SESSION_COMMAND": "command_vln_session_command",
    "DSL_TASK_COMMAND": "command_dsl_task_command",
}

#: 只构造两个能在 Schema 内逐字段核对、且 ``rcp-dag.zh-CN.md:96-140`` 有完整
#: JSON 示例的命令类型。其他类型抛 ``CAPABILITY_UNAVAILABLE``，不猜字段。
SUPPORTED_COMMANDS = ("SLEEP_COMMAND", "BARRIER_COMMAND")

#: 受支持命令类型各自的 payload 字段名（``SleepCommand.msg`` 只有 ``duration_ms``；
#: ``BarrierCommand.msg`` 声明无字段）。
COMMAND_PAYLOAD_FIELDS = {
    "SLEEP_COMMAND": ("duration_ms",),
    "BARRIER_COMMAND": (),
}

#: ``aorta_msgs/msg/ExecuteTaskErrorCategory.msg:11-24``；0 表示无错误。
ERROR_CATEGORY = {
    0: "NONE",
    1: "TIMEOUT",
    2: "VALIDATION",
    3: "SERVICE_UNAVAILABLE",
    4: "PERMISSION_DENIED",
    5: "RESOURCE_EXHAUSTED",
    6: "INTERNAL_ERROR",
    7: "PRECONDITION_FAILED",
    8: "CANCELLED_BY_USER",
    9: "RECOVERY_FAILED",
    10: "ADMISSION_CHARGING_BLOCKED",
    11: "ADMISSION_CHARGING_RESOURCE_BLOCKED",
    12: "ADMISSION_STATE_RESTRICTED",
    13: "ADMISSION_RESOURCE_UNAVAILABLE",
    14: "ADMISSION_CONTEXT_SUPPRESSED",
}
#: 用户取消的终态错误类（``ExecuteTaskErrorCategory.msg:19``）。
CANCELLED_BY_USER = 8

#: ``function_msgs/msg/TraceEvent.msg:24-36``。
EVENT_TYPES = {
    0: "TASK_ACCEPTED",
    1: "TASK_STARTED",
    2: "TASK_COMPLETED",
    3: "TASK_FAILED",
    4: "TASK_CANCELLING",
    5: "TASK_CANCELLED",
    6: "TASK_REJECTED",
    7: "SUBTASK_STARTED",
    8: "SUBTASK_COMPLETED",
    9: "SUBTASK_FAILED",
    10: "SUBTASK_CANCELLED",
    11: "NODE_SKIPPED",
    12: "TASK_SERVICE_ACCEPTED",
}

# -- 字段名（``DagSpec.msg:9-17`` 与 ``DagNode.msg:9-16``） ----------------

DAG_SPEC_FIELDS = (
    "task_id",
    "priority",
    "skip_batch_pre_check",
    "requires_static",
    "required_resources",
    "optional_resources",
    "nodes",
)
DAG_NODE_FIELDS = (
    "id",
    "dependencies",
    "wait_time_ms",
    "execution_timeout_ms",
    "lifecycle",
    "condition",
    "command_type",
    "command",
)
#: Schema 里有、但本模块不构造的字段：宁可拒绝，也不静默丢字段。
DAG_UNSUPPORTED_FIELDS = ("preconditions", "has_preconditions")

# -- 超时与限制 ----------------------------------------------------------

#: 客户端等待 goal 受理 + 终态的默认预算。预设往往组合身体/头部/表情/灯光与
#: 语音（``rcp-presets.zh-CN.md:15-21``），窗口太短会把“还在执行”误报成
#: “结果未知”，因此取 60 s 而不是 quickstart 自己那个 30 s 的 rcp 业务超时
#: （``docs/research/quickstart-internals.md:141``，``VBOT_MOTION_TIMEOUT``）。
DEFAULT_TIMEOUT_MS = 60000
#: 与上面同值，便于与 motion.py 的 ``MOTION_TIMEOUT_MS`` 风格一致地引用。
RCP_TIMEOUT_MS = DEFAULT_TIMEOUT_MS
#: 客户端侧等待上限（10 min）；这是客户端预算，不是设备端限制。
MAX_TIMEOUT_MS = 600000
#: 等 action server 出现的时长；quickstart ``wait_for_server(timeout_sec=5.0)``。
SERVER_WAIT_S = 5.0
#: 保留的 feedback 条数上限（只用于诊断，终态以 result 为准）。
MAX_FEEDBACK_KEPT = 20
#: goal.source 的默认应用标识（quickstart 用 ``vbot-quickstart``）。
DEFAULT_SOURCE = "vbotkit"
#: int32 正数上限（``rcp-dag.zh-CN.md:170``：0…2,147,483,647）。
MAX_INT32_MS = 2147483647
MIN_INT32 = -2147483648
MAX_INT32 = 2147483647
#: relative_path 长度上限（客户端侧防御，不是设备限制）。
MAX_PRESET_PATH_CHARS = 256
#: 允许的 ``completion`` 取值（``decisions.md`` B6）。
COMPLETION_VALUES = (
    "observation_only",
    "commanded_only",
    "action_continues",
    "completed_signal",
)

# ---------------------------------------------------------------------------
# 参数与枚举辅助
# ---------------------------------------------------------------------------


def _bad_request(message: str, hint: str = "") -> Any:
    raise VbotError(
        Code.BAD_REQUEST,
        message,
        stage=Stage.PROTOCOL,
        hint=hint,
    )


def _capability_unavailable(message: str, hint: str = "") -> Any:
    raise VbotError(
        Code.CAPABILITY_UNAVAILABLE,
        message,
        stage=Stage.CAPABILITY,
        hint=hint,
    )


def _int_arg(
    container: Dict[str, Any],
    key: str,
    *,
    default: Optional[int] = None,
    low: Optional[int] = None,
    high: Optional[int] = None,
    field: Optional[str] = None,
) -> int:
    name = field or key
    if key in container:
        raw = container[key]
    elif default is not None:
        return default
    else:
        _bad_request("缺少参数 {!r}".format(name))
    if isinstance(raw, bool):
        _bad_request("{} 必须是整数，收到布尔值".format(name))
    try:
        number = int(raw)
    except (TypeError, ValueError):
        _bad_request("{} 必须是整数，收到 {!r}".format(name, raw))
    if low is not None and number < low:
        _bad_request(
            "{} 不能小于 {}，收到 {}".format(name, low, number),
            hint="int32 范围与毫秒取值以 Schema/rcp-dag.zh-CN.md 为准（非负毫秒 0…2147483647）",
        )
    if high is not None and number > high:
        _bad_request(
            "{} 不能大于 {}，收到 {}".format(name, high, number),
            hint="int32 范围与毫秒取值以 Schema/rcp-dag.zh-CN.md 为准（非负毫秒 0…2147483647）",
        )
    return number


def _bool_arg(args: Dict[str, Any], key: str, *, default: bool) -> bool:
    if key not in args:
        return default
    value = args[key]
    if not isinstance(value, bool):
        _bad_request("{} 必须是布尔值，收到 {!r}".format(key, value))
    return value


def _text_arg(
    container: Dict[str, Any],
    key: str,
    *,
    default: Optional[str] = None,
    required: bool = False,
    max_chars: int = 128,
    field: Optional[str] = None,
) -> str:
    name = field or key
    if key in container:
        raw = container[key]
    elif required:
        _bad_request("缺少参数 {!r}".format(name))
    else:
        return default if default is not None else ""
    if not isinstance(raw, str):
        _bad_request("{} 必须是字符串，收到 {!r}".format(name, raw))
    text = raw.strip()
    if required and not text:
        _bad_request("{} 不能是空字符串".format(name))
    if len(text) > max_chars:
        _bad_request("{} 超过 {} 个字符".format(name, max_chars))
    if any(ord(char) < 0x20 for char in text):
        _bad_request("{} 不能包含控制字符".format(name))
    return text


def _timeout_seconds(
    args: Dict[str, Any],
    default_ms: int = DEFAULT_TIMEOUT_MS,
    *,
    field: str = "timeout_ms",
) -> float:
    """客户端等待预算（受理 + 终态），100 ms…10 min。"""
    milliseconds = _int_arg(
        args, field, default=default_ms, low=100, high=MAX_TIMEOUT_MS
    )
    return milliseconds / 1000.0


def _screaming_snake(name: str) -> str:
    """``SleepCommand`` → ``SLEEP_COMMAND``（文档用 CamelCase，Schema 用常量名）。"""
    out = []
    for index, char in enumerate(name):
        if char.isupper() and index > 0 and not name[index - 1].isupper():
            out.append("_")
        out.append(char.upper())
    return "".join(out)


def _command_name(value: Any) -> str:
    """把 ``SleepCommand``/``sleep_command``/``SLEEP_COMMAND``/11 归一成常量名。"""
    if isinstance(value, str):
        text = value.strip()
        if not text:
            _bad_request("command_type 不能是空字符串")
        key = text.upper() if "_" in text else _screaming_snake(text)
        if key.startswith("COMMAND_TYPE_"):
            key = key[len("COMMAND_TYPE_") :]
        if key in COMMAND_TYPES:
            return key
        _bad_request(
            "未知 command_type {!r}".format(value),
            hint="13 种命令类型见 aorta_msgs/msg/DagNode.msg 的 COMMAND_TYPE_* 常量",
        )
    if isinstance(value, bool) or not isinstance(value, int):
        _bad_request("command_type 必须是常量名字符串或整数，收到 {!r}".format(value))
    for key, number in COMMAND_TYPES.items():
        if number == value:
            return key
    _bad_request(
        "未知 command_type 整数值 {}".format(value),
        hint="13 种命令类型见 aorta_msgs/msg/DagNode.msg 的 COMMAND_TYPE_* 常量",
    )


def _lifecycle_value(value: Any) -> int:
    if isinstance(value, str):
        key = value.strip().upper()
        if key in NODE_LIFECYCLE:
            return NODE_LIFECYCLE[key]
        _bad_request(
            "未知 lifecycle {!r}".format(value),
            hint="NodeLifecycle：UNSPECIFIED/NORMAL/DAEMON/BARRIER（aorta_msgs/msg/NodeLifecycle.msg）",
        )
    if isinstance(value, bool) or not isinstance(value, int):
        _bad_request("lifecycle 必须是常量名或整数，收到 {!r}".format(value))
    if value not in NODE_LIFECYCLE_NAMES:
        _bad_request("未知 lifecycle 整数值 {}".format(value))
    return value


def _resource_value(value: Any, *, field: str) -> int:
    if isinstance(value, str):
        key = value.strip().upper()
        if key in RESOURCE_ID:
            return RESOURCE_ID[key]
        _bad_request(
            "{} 不是资源枚举：{!r}".format(field, value),
            hint="资源枚举 NONE/LEGS/HEAD/SCREEN/LIGHT/AUDIO_OUT/AUDIO_IN/ARMS/SENSORS/NO_EFFECT",
        )
    if isinstance(value, bool) or not isinstance(value, int):
        _bad_request(
            "{} 必须是资源枚举名或整数，收到 {!r}".format(field, value)
        )
    if value not in RESOURCE_ID.values():
        _bad_request(
            "{} 不是已知资源枚举值 {}".format(field, value),
            hint="aorta_msgs/msg/ResourceId.msg",
        )
    return value


def _resource_list(value: Any, *, field: str) -> List[int]:
    if value is None:
        return []
    if not isinstance(value, list):
        _bad_request("{} 必须是数组".format(field))
    return [
        _resource_value(item, field="{}[{}]".format(field, index))
        for index, item in enumerate(value)
    ]


def goal_status_name(code: Optional[int]) -> Optional[str]:
    """action 终态状态码 → 名称，推导不出就返回 ``None``。

    名称来自设备上已安装的 ``action_msgs/msg/GoalStatus`` 常量（ROS 2 标准消息，
    本仓库 Schema 未收录），因此不硬编码猜测；推导失败的进程只保留
    ``status_code`` 原值。缓存不随 rclpy 环境变化刷新（设备环境固定）。
    """
    if code is None:
        return None
    return _goal_status_names().get(int(code))


_GOAL_STATUS_NAMES: Optional[Dict[int, str]] = None


def _goal_status_names() -> Dict[int, str]:
    global _GOAL_STATUS_NAMES
    if _GOAL_STATUS_NAMES is None:
        names: Dict[int, str] = {}
        try:
            status_type = resolve_type("action_msgs/msg/GoalStatus")
            for attr in dir(status_type):
                if not attr.startswith("STATUS_"):
                    continue
                value = getattr(status_type, attr)
                if isinstance(value, int) and not isinstance(value, bool):
                    names[int(value)] = attr[len("STATUS_") :]
        except Exception:
            names = {}
        _GOAL_STATUS_NAMES = names
    return _GOAL_STATUS_NAMES


# ---------------------------------------------------------------------------
# DagSpec：文档 JSON → ROS 字段名/枚举值（严格校验，不猜字段）
# ---------------------------------------------------------------------------


def normalise_dag_spec(raw: Any) -> Dict[str, Any]:
    """把 ``rcp-dag.zh-CN.md:96-200`` 的 DagSpec JSON 归一成 ROS 字段名。

    输出可以直接作为 ``ExecuteTask.Goal.input_dag_spec`` 交给
    ``ros.build_request``（``ros.py:323``）构造消息：字段名与
    ``DagSpec.msg``/``DagNode.msg`` 一致，嵌套消息由 ``_coerce_value`` 递归构造。

    只接受两种命令：``SleepCommand``（``duration_ms``）与 ``BarrierCommand``
    （无字段）。其他命令类型、``preconditions``、非空 ``condition`` 抛
    ``CAPABILITY_UNAVAILABLE``——本模块不猜 Schema 之外的字段，也不静默丢弃。
    """
    if not isinstance(raw, dict):
        _bad_request(
            "dag 必须是对象（DagSpec 结构），收到 {!r}".format(type(raw).__name__),
            hint="结构见 docs/guides/rcp-dag.zh-CN.md:96-140",
        )
    for key in DAG_UNSUPPORTED_FIELDS:
        if key in raw:
            _capability_unavailable(
                "本模块不构造 DagSpec.{}".format(key),
                hint=(
                    "preconditions 需要 ConditionValue/PreconditionExpr 全套校验，"
                    "本模块未实现；请改用具名预设，或扩展本模块后再说"
                ),
            )
    unknown = sorted(set(raw) - set(DAG_SPEC_FIELDS))
    if unknown:
        _bad_request(
            "DagSpec 没有字段 {!r}".format(unknown[0]),
            hint="字段名以 aorta_msgs/msg/DagSpec.msg 与 docs/guides/rcp-dag.zh-CN.md 为准",
        )
    task_id = _text_arg(raw, "task_id", required=True, max_chars=64)
    priority = _int_arg(
        raw, "priority", default=0, low=MIN_INT32, high=MAX_INT32
    )
    skip_batch_pre_check = _bool_arg(raw, "skip_batch_pre_check", default=False)
    if skip_batch_pre_check:
        _bad_request(
            "skip_batch_pre_check 只接受 false",
            hint=(
                "rcp-dag.zh-CN.md:148：true 会跳过自动批量预检查，"
                "不是解决运动被拒绝的方法；本模块不为跑通而削弱保护"
            ),
        )
    requires_static = _bool_arg(raw, "requires_static", default=False)
    required_resources = _resource_list(
        raw.get("required_resources"), field="required_resources"
    )
    optional_resources = _resource_list(
        raw.get("optional_resources"), field="optional_resources"
    )
    nodes_raw = raw.get("nodes")
    if not isinstance(nodes_raw, list) or not nodes_raw:
        _bad_request(
            "DagSpec.nodes 必须是非空数组",
            hint="rcp-dag.zh-CN.md:155：至少提供一个节点，ID 唯一、依赖无环",
        )
    seen: Dict[str, int] = {}
    nodes = [
        _normalise_dag_node(node, index=index, seen=seen)
        for index, node in enumerate(nodes_raw)
    ]
    _check_dependency_graph(nodes)
    return {
        "task_id": task_id,
        "priority": priority,
        "skip_batch_pre_check": False,
        "requires_static": requires_static,
        "required_resources": required_resources,
        "optional_resources": optional_resources,
        "nodes": nodes,
    }


def _normalise_dag_node(
    raw: Any, *, index: int, seen: Dict[str, int]
) -> Dict[str, Any]:
    where = "nodes[{}]".format(index)
    if not isinstance(raw, dict):
        _bad_request("{} 必须是对象（DagNode 结构）".format(where))
    unknown = sorted(set(raw) - set(DAG_NODE_FIELDS))
    if unknown:
        _bad_request(
            "{} 没有字段 {!r}".format(where, unknown[0]),
            hint="节点字段以 aorta_msgs/msg/DagNode.msg 与 docs/guides/rcp-dag.zh-CN.md:158-172 为准",
        )
    node_id = _text_arg(
        raw, "id", required=True, max_chars=64, field=where + ".id"
    )
    if node_id in seen:
        _bad_request(
            "节点 id {!r} 重复（{} 与 nodes[{}]）".format(node_id, seen[node_id], index),
            hint="rcp-dag.zh-CN.md:162：图内 id 必须非空且唯一",
        )
    seen[node_id] = index
    dependencies_raw = raw.get("dependencies", [])
    if not isinstance(dependencies_raw, list):
        _bad_request("{} .dependencies 必须是字符串数组".format(where))
    dependencies: List[str] = []
    for item in dependencies_raw:
        if not isinstance(item, str) or not item:
            _bad_request(
                "{} 的 dependencies 含非法项 {!r}".format(where, item),
                hint="依赖已声明的节点 id 字符串",
            )
        dependencies.append(item)
    if len(set(dependencies)) != len(dependencies):
        _bad_request("节点 {!r} 的 dependencies 有重复项".format(node_id))
    wait_time_ms = _int_arg(
        raw,
        "wait_time_ms",
        default=0,
        low=0,
        high=MAX_INT32_MS,
        field=where + ".wait_time_ms",
    )
    execution_timeout_ms = _int_arg(
        raw,
        "execution_timeout_ms",
        default=0,
        low=0,
        high=MAX_INT32_MS,
        field=where + ".execution_timeout_ms",
    )
    condition = raw.get("condition", "")
    if not isinstance(condition, str):
        _bad_request("{} 的 condition 必须是字符串".format(where))
    if condition.strip():
        _capability_unavailable(
            "本模块不构造非空 condition（{} 收到 {!r}）".format(where, condition),
            hint=(
                "rcp-dag.zh-CN.md:168：当前执行器只特殊处理字面量 false 为跳过，"
                "不要填写脚本表达式；本模块不替设备解释条件语义"
            ),
        )
    command_type_raw = raw.get("command_type")
    if command_type_raw is None:
        _bad_request("{} 缺少 command_type".format(where))
    command_type = _command_name(command_type_raw)
    if command_type not in SUPPORTED_COMMANDS:
        _capability_unavailable(
            "本模块不构造 {} 命令（{}）".format(command_type, where),
            hint=(
                "只实现 Schema 内可逐字段核对、且文档有完整示例的 {}；"
                "其他命令类型请用 rcp 预设，或先扩展本模块".format(
                    "/".join(SUPPORTED_COMMANDS)
                )
            ),
        )
    lifecycle = _node_lifecycle(raw, command_type=command_type)
    command_raw = raw.get("command", {})
    if not isinstance(command_raw, dict):
        _bad_request("{} 的 command 必须是对象".format(where))
    payload = _command_payload(command_type, command_raw, where=where)
    return {
        "id": node_id,
        "dependencies": dependencies,
        "wait_time_ms": wait_time_ms,
        "execution_timeout_ms": execution_timeout_ms,
        "lifecycle": lifecycle,
        "condition": "",
        "command_type": COMMAND_TYPES[command_type],
        COMMAND_FIELDS[command_type]: payload,
    }


def _node_lifecycle(raw: Dict[str, Any], *, command_type: str) -> int:
    """未指定（或显式 UNSPECIFIED）时按文档取默认：普通 NORMAL、Barrier 为 BARRIER。"""
    if "lifecycle" not in raw:
        return NODE_LIFECYCLE[
            "BARRIER" if command_type == "BARRIER_COMMAND" else "NORMAL"
        ]
    lifecycle = _lifecycle_value(raw["lifecycle"])
    if lifecycle == NODE_LIFECYCLE["UNSPECIFIED"]:
        return NODE_LIFECYCLE[
            "BARRIER" if command_type == "BARRIER_COMMAND" else "NORMAL"
        ]
    return lifecycle


def _command_payload(
    command_type: str, raw: Dict[str, Any], *, where: str
) -> Dict[str, Any]:
    allowed = COMMAND_PAYLOAD_FIELDS[command_type]
    unknown = sorted(set(raw) - set(allowed))
    if unknown:
        _bad_request(
            "{} 的 {} 没有字段 {!r}".format(where, command_type, unknown[0]),
            hint="字段名以 aorta_msgs/msg/{}.msg 为准".format(
                "".join(
                    part[:1].upper() + part[1:]
                    for part in command_type.lower().split("_")
                )
            ),
        )
    if command_type == "SLEEP_COMMAND":
        return {
            "duration_ms": _int_arg(
                raw,
                "duration_ms",
                default=0,
                low=0,
                high=MAX_INT32_MS,
                field=where + ".command.duration_ms",
            )
        }
    return {}


def _check_dependency_graph(nodes: List[Dict[str, Any]]) -> None:
    """依赖必须指向图内节点、无自依赖、无环（rcp-dag.zh-CN.md:155）。"""
    by_id = {node["id"]: node for node in nodes}
    for node in nodes:
        for dependency in node["dependencies"]:
            if dependency == node["id"]:
                _bad_request("节点 {!r} 不能依赖自己".format(node["id"]))
            if dependency not in by_id:
                _bad_request(
                    "节点 {!r} 依赖不存在的节点 {!r}".format(
                        node["id"], dependency
                    ),
                    hint="dependencies 只能引用图内已声明的节点 id",
                )
    state: Dict[str, int] = {}
    for start in [node["id"] for node in nodes]:
        if state.get(start) == 2:
            continue
        state[start] = 1
        stack: List[Tuple[str, Any]] = [
            (start, iter(by_id[start]["dependencies"]))
        ]
        while stack:
            node_id, iterator = stack[-1]
            descended = False
            for dependency in iterator:
                status = state.get(dependency, 0)
                if status == 1:
                    _bad_request(
                        "DagSpec 依赖有环：{} → {}".format(node_id, dependency),
                        hint="rcp-dag.zh-CN.md:155：依赖无环",
                    )
                if status == 0:
                    state[dependency] = 1
                    stack.append((dependency, iter(by_id[dependency]["dependencies"])))
                    descended = True
                    break
            if not descended:
                state[node_id] = 2
                stack.pop()


# ---------------------------------------------------------------------------
# action 客户端返回值的校验（不信任传输层结构，缺字段不猜默认值）
# ---------------------------------------------------------------------------


def _submit_outcome_template() -> Dict[str, Any]:
    """``RcpActionClient.submit`` 的返回结构（文档用；离线测试同形返回即可）。"""
    return {
        "server_available": True,
        "goal_id": None,
        "accepted": False,
        "elapsed_ms": 0,
        "timed_out": False,
        "result_received": False,
        "status_code": None,
        "status_name": None,
        "result": None,
        "feedback": None,
        "feedback_count": 0,
    }


def _cancel_outcome_template() -> Dict[str, Any]:
    """``RcpActionClient.cancel`` 的返回结构。"""
    return {
        "active_goal": False,
        "cancel_accepted": False,
        "goals_canceling": 0,
        "goal_id": None,
        "elapsed_ms": 0,
        "timed_out": False,
        "result_received": False,
        "status_code": None,
        "status_name": None,
        "result": None,
        "feedback": None,
        "feedback_count": 0,
    }


def _require_dict(value: Any, *, where: str) -> Dict[str, Any]:
    if not isinstance(value, dict):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的返回不是字典，收到 {!r}".format(where, type(value).__name__),
            stage=Stage.PROTOCOL,
            hint="action_client 必须按 RcpActionClient 的返回结构实现",
        )
    return value


def _require_flag(outcome: Dict[str, Any], key: str, *, where: str) -> bool:
    if key not in outcome:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的返回缺少 {!r}".format(where, key),
            stage=Stage.PROTOCOL,
            hint="action_client 必须按 RcpActionClient 的返回结构实现",
        )
    value = outcome[key]
    if not isinstance(value, bool):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的返回字段 {} 不是布尔值：{!r}".format(where, key, value),
            stage=Stage.PROTOCOL,
        )
    return value


def _require_optional_int(
    outcome: Dict[str, Any], key: str, *, where: str
) -> Optional[int]:
    if key not in outcome:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的返回缺少 {!r}".format(where, key),
            stage=Stage.PROTOCOL,
            hint="action_client 必须按 RcpActionClient 的返回结构实现",
        )
    value = outcome[key]
    if value is None:
        return None
    if isinstance(value, bool) or not isinstance(value, int):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的返回字段 {} 必须是整数或 None，收到 {!r}".format(
                where, key, value
            ),
            stage=Stage.PROTOCOL,
        )
    return value


def _require_int(outcome: Dict[str, Any], key: str, *, where: str) -> int:
    if key not in outcome:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的返回缺少 {!r}".format(where, key),
            stage=Stage.PROTOCOL,
            hint="action_client 必须按 RcpActionClient 的返回结构实现",
        )
    value = outcome[key]
    if isinstance(value, bool) or not isinstance(value, int):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的返回字段 {} 必须是整数，收到 {!r}".format(
                where, key, value
            ),
            stage=Stage.PROTOCOL,
        )
    return value


def _require_optional_dict(
    outcome: Dict[str, Any], key: str, *, where: str
) -> Optional[Dict[str, Any]]:
    if key not in outcome:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的返回缺少 {!r}".format(where, key),
            stage=Stage.PROTOCOL,
            hint="action_client 必须按 RcpActionClient 的返回结构实现",
        )
    value = outcome[key]
    if value is None:
        return None
    if not isinstance(value, dict):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的返回字段 {} 必须是对象或 None，收到 {!r}".format(
                where, key, value
            ),
            stage=Stage.PROTOCOL,
        )
    return value


def _require_optional_text(
    outcome: Dict[str, Any], key: str, *, where: str
) -> Optional[str]:
    value = outcome.get(key)
    if value is None:
        return None
    if not isinstance(value, str):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的返回字段 {} 必须是字符串或 None，收到 {!r}".format(
                where, key, value
            ),
            stage=Stage.PROTOCOL,
        )
    return value


def _status_block(
    outcome: Dict[str, Any], *, where: str
) -> Dict[str, Any]:
    code = _require_optional_int(outcome, "status_code", where=where)
    name = _require_optional_text(outcome, "status_name", where=where)
    return {"code": code, "name": name if name is not None else goal_status_name(code)}


def _result_block(
    outcome: Dict[str, Any], *, where: str
) -> Tuple[Optional[Dict[str, Any]], Optional[Dict[str, Any]], Optional[int]]:
    """返回 ``(result, error_category, duration_ms)``；字段缺失报 PROTOCOL_ERROR。"""
    result = _require_optional_dict(outcome, "result", where=where)
    if result is None:
        return None, None, None
    if "error_category" not in result:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 action result 缺少 error_category".format(where),
            stage=Stage.PROTOCOL,
            hint="ExecuteTask.action 的 result 定义了 int8 error_category（0 表示无错误）",
        )
    raw_category = result["error_category"]
    if isinstance(raw_category, bool) or not isinstance(raw_category, int):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的 error_category 不是整数：{!r}".format(where, raw_category),
            stage=Stage.PROTOCOL,
        )
    category = {
        "code": raw_category,
        "name": ERROR_CATEGORY.get(raw_category),
        "ok": raw_category == 0,
    }
    duration_ms = result.get("duration_ms")
    if isinstance(duration_ms, bool) or not isinstance(duration_ms, int):
        duration_ms = None
    return result, category, duration_ms


def _submit(
    action_client: Any,
    goal_fields: Dict[str, Any],
    *,
    timeout_s: float,
    wait: bool,
    where: str,
) -> Dict[str, Any]:
    """提交 goal 并把“受理/拒绝/超时”翻译成统一错误语义。"""
    raw = action_client.submit(goal_fields, timeout_s=timeout_s, wait=wait)
    outcome = _require_dict(raw, where=where)
    server_available = _require_flag(outcome, "server_available", where=where)
    accepted = _require_flag(outcome, "accepted", where=where)
    timed_out = _require_flag(outcome, "timed_out", where=where)
    result_received = _require_flag(outcome, "result_received", where=where)
    goal_id = _require_optional_text(outcome, "goal_id", where=where)
    elapsed_ms = _require_int(outcome, "elapsed_ms", where=where)
    if not server_available:
        raise VbotError(
            Code.CAPABILITY_UNAVAILABLE,
            "{}：{} 在 {:.1f}s 内没有可用的 action server".format(
                where, ROUTE_RCP_EXECUTE_TASK["name"], SERVER_WAIT_S
            ),
            stage=Stage.SERVICE_CALL,
            hint=(
                "action server 不可达可能是 RCP bridge 未加载该路由、版本不匹配"
                "或进程未运行；先用 doctor 做只读核对，不要反复提交"
            ),
            detail={"where": where, "elapsed_ms": elapsed_ms},
        )
    if timed_out and not accepted:
        raise VbotError(
            Code.SERVICE_TIMEOUT,
            "{}：提交 goal 在 {} ms 内没有受理结果；结果未知".format(
                where, int(round(timeout_s * 1000))
            ),
            stage=Stage.SERVICE_CALL,
            hint=(
                "受理阶段超时可能发生在提交前后，无法机器判定是否已入队："
                "用 task_id/现场状态核对，不要盲目重发"
            ),
            retryable=False,
            detail={"where": where, "elapsed_ms": elapsed_ms},
        )
    if not accepted:
        raise VbotError(
            Code.SERVICE_REJECTED,
            "{}：goal 未被受理（accepted=False，耗时 {} ms）".format(
                where, elapsed_ms
            ),
            stage=Stage.SERVICE_CALL,
            retryable=False,
            hint=(
                "ROS action 协议只暴露 accepted=False，不告诉原因：可能是 GOAL_BUSY"
                "（bridge 同时只允许一个 goal），也可能是 provider 拒绝；"
                "先确认是否已有任务在跑并等它终态，不要并发提交"
            ),
            detail={"where": where, "elapsed_ms": elapsed_ms, "goal_id": goal_id},
        )
    if wait and not result_received:
        raise VbotError(
            Code.SERVICE_TIMEOUT,
            "{}：goal 已受理（goal_id={}），但 {} ms 内没有收到终态 result；结果未知".format(
                where, goal_id, int(round(timeout_s * 1000))
            ),
            stage=Stage.SERVICE_CALL,
            retryable=False,
            hint=(
                "受理不等于完成，等待超时也不等于任务未执行或未取消："
                "用 task_id 查 /rcp/trace 与现场状态，不要重复提交；"
                "需要中止时用 rcp.cancel（同一进程内仍持有 goal 句柄）"
            ),
            detail={"where": where, "goal_id": goal_id, "elapsed_ms": elapsed_ms},
        )
    return outcome


def _submit_result(
    outcome: Dict[str, Any],
    *,
    where: str,
    wait: bool,
    timeout_ms: int,
) -> Dict[str, Any]:
    """把已受理的 submit 结果整理成能力返回值（completion 语义见 B6）。"""
    result_received = _require_flag(outcome, "result_received", where=where)
    goal_id = _require_optional_text(outcome, "goal_id", where=where)
    elapsed_ms = _require_int(outcome, "elapsed_ms", where=where)
    feedback = _require_optional_dict(outcome, "feedback", where=where)
    feedback_count = _require_int(outcome, "feedback_count", where=where)
    result, error_category, duration_ms = _result_block(outcome, where=where)
    status = _status_block(outcome, where=where)
    if result_received:
        completion = "completed_signal"
        if error_category is None:
            note = (
                "收到 action 终态响应但没有 result.error_category，无法机器判断"
                "成功/失败；现场姿态与 /rcp/trace 要单独核对，不要直接重发"
            )
        elif error_category["ok"]:
            note = (
                "收到 action 终态 result 且 error_category=0；"
                "终态成功仍不代表物理效果已由人确认，现场姿态要单独核对"
            )
        else:
            note = (
                "收到 action 终态 result 但 error_category={}：任务失败或被取消；"
                "先看现场姿态与 error_category，不要直接重发".format(
                    error_category["code"]
                )
            )
    else:
        completion = "commanded_only"
        note = (
            "只收到 goal 受理（accepted=True）；命令受理不等于动作完成，"
            "任务可能仍在设备上执行。需要终态请 wait=true 或在同一进程内用 "
            "rcp.cancel / 读 /rcp/trace 观察，不要重复提交"
            if wait
            else "只提交了 goal（wait=false），没有等待终态；命令受理不等于完成"
        )
    status_name = status.get("name") if isinstance(status, dict) else None
    return {
        "completion": completion,
        "status_name": status_name,
        "goal_id": goal_id,
        "elapsed_ms": elapsed_ms,
        "timeout_ms": timeout_ms,
        "wait": wait,
        "result_received": result_received,
        "status": status,
        "result": result,
        "duration_ms": duration_ms,
        "error_category": error_category,
        "feedback": feedback,
        "feedback_count": feedback_count,
        "note": note,
    }


# ---------------------------------------------------------------------------
# 预设与 DAG：参数校验（离线可测的部分都在这里）
# ---------------------------------------------------------------------------


def _preset_path(args: Dict[str, Any]) -> str:
    """``relative_path`` 规则：原样复制、区分大小写、含 .json、不得绝对/含 .."""
    if "preset" in args and "relative_path" in args:
        if str(args["preset"]).strip() != str(args["relative_path"]).strip():
            _bad_request("preset 与 relative_path 不一致；只给一个")
    key = "preset" if "preset" in args else "relative_path"
    path = _text_arg(args, key, required=True, max_chars=MAX_PRESET_PATH_CHARS)
    if path.startswith("/"):
        _bad_request(
            "relative_path 不能是绝对路径：{!r}".format(path),
            hint="rcp-dag.zh-CN.md:53：从 RCP 预设目录原样复制相对路径",
        )
    if "\\" in path:
        _bad_request(
            "relative_path 必须用 POSIX 分隔符：{!r}".format(path),
            hint="预设目录在设备上是 POSIX 路径",
        )
    if ".." in path.split("/"):
        _bad_request(
            "relative_path 不能含 ..：{!r}".format(path),
            hint="rcp-dag.zh-CN.md:53",
        )
    if not path.endswith(".json"):
        _bad_request(
            "relative_path 必须以 .json 结尾：{!r}".format(path),
            hint="rcp-dag.zh-CN.md:53：区分大小写并包含 .json",
        )
    return path


def _template_args(args: Dict[str, Any]) -> List[Dict[str, str]]:
    """``TemplateArg``：name 必填且不重复；value_json 必须是 JSON 编码后的字符串。"""
    raw = args.get("template_args", [])
    if raw is None:
        return []
    if not isinstance(raw, list):
        _bad_request("template_args 必须是数组")
    out: List[Dict[str, str]] = []
    seen = set()
    for index, item in enumerate(raw):
        where = "template_args[{}]".format(index)
        if not isinstance(item, dict):
            _bad_request("{} 必须是对象".format(where))
        unknown = sorted(set(item) - {"name", "value_json"})
        if unknown:
            _bad_request(
                "{} 没有字段 {!r}".format(where, unknown[0]),
                hint="字段名以 aorta_msgs/msg/TemplateArg.msg 为准（name/value_json）",
            )
        name = _text_arg(item, "name", required=True, max_chars=128, field=where + ".name")
        if name in seen:
            _bad_request("template_args 的 name {!r} 重复".format(name))
        seen.add(name)
        if "value_json" not in item:
            _bad_request("{} 缺少 value_json".format(where))
        value_json = item["value_json"]
        if not isinstance(value_json, str):
            _bad_request(
                "{} 的 value_json 必须是 JSON 编码后的字符串，收到 {!r}".format(
                    where, type(value_json).__name__
                ),
                hint="rcp-dag.zh-CN.md:56：用 json.dumps(...) 生成，不要直接给数字/对象",
            )
        try:
            json.loads(value_json)
        except ValueError as exc:
            _bad_request(
                "{} 的 value_json 不是合法 JSON：{}".format(where, exc),
                hint="用 json.dumps(...) 生成 value_json",
            )
        out.append({"name": name, "value_json": value_json})
    return out


def _source(args: Dict[str, Any]) -> str:
    """goal.source：应用标识（quickstart 用 ``vbot-quickstart``，本基座用 ``vbotkit``）。"""
    if "source" not in args:
        return DEFAULT_SOURCE
    return _text_arg(args, "source", required=True, max_chars=128)


def _wait_result(args: Dict[str, Any]) -> bool:
    return _bool_arg(args, "wait", default=True)


def _action_client_or_default(action_client: Optional[Any]) -> Any:
    return action_client if action_client is not None else default_client()


# ---------------------------------------------------------------------------
# rclpy action 客户端（惰性导入；离线测试注入同结构假对象）
# ---------------------------------------------------------------------------


class RcpActionClient:
    """设备端 rclpy action 客户端：单 goal 串行、有界等待、不伪造完成。

    ``ros.py`` 只封装了 ``wait_sample``/``call``，没有 action 原语，所以这里
    自建 ``rclpy.action.ActionClient``（做法同 ``motion.py::_RclpyTwistPublisher``）。
    **需要 rclpy；本机无 rclpy 时构造即抛 ``RCLPY_UNAVAILABLE``**（stage
    ``DEVICE_ENV``），不会退回假结果。

    - QoS：routes.json 声明 reliable/volatile/keep_last/depth 4；rclpy
      ``ActionClient`` 的 action 服务/订阅 QoS 由其实现固定，本类不覆盖，
      以免用错 QoS 破坏 action。该差异列入未实机确认项。
    - 单 goal：本进程已有一个未到终态的 goal 时再次 ``submit`` 抛
      ``PRECONDITION_FAILED``，与 bridge 的 ``GOAL_BUSY`` 行为对齐（客户端侧
      提前拦，不把并发提交打给设备）。
    - 取消：``cancel`` 用同一 goal 句柄，因此 goal 句柄不能跨进程/跨会话复用；
      ``accepted`` 只代表进入 CANCELING，终态仍以 result 为准。
    """

    def __init__(
        self,
        action: Optional[Dict[str, Any]] = None,
        *,
        server_wait_s: float = SERVER_WAIT_S,
        node_name: str = "vbotkit_rcp",
    ) -> None:
        self._action = dict(action or ROUTE_RCP_EXECUTE_TASK)
        self._server_wait_s = float(server_wait_s)
        if self._server_wait_s <= 0:
            _bad_request("server_wait_s 必须为正数")
        try:
            import rclpy
            from rclpy.action import ActionClient as _RclpyActionClient
        except Exception as exc:  # pragma: no cover - 依赖设备环境
            raise VbotError(
                Code.RCLPY_UNAVAILABLE,
                "RCP action 客户端需要设备端 rclpy（{!r}）".format(exc),
                stage=Stage.DEVICE_ENV,
                hint=(
                    "按 AGENTS.md 6.2 先 source ROS/Aorta 环境；"
                    "离线测试请给 rcp.preset/dag/cancel 注入 action_client"
                ),
            ) from exc
        self._rclpy = rclpy
        self._action_client_cls = _RclpyActionClient
        self._node_name = node_name
        self._owns_init = False
        self._node = None
        self._client = None
        self._action_type = None
        self._goal_handle = None
        self._goal_id = None
        self._feedback: List[Dict[str, Any]] = []
        self._feedback_lock = threading.Lock()
        self._destroyed = False
        self._rlck = threading.RLock()

    # -- 生命周期 --------------------------------------------------------

    def ensure(self) -> None:
        """建 rclpy 节点与 action 客户端；失败按阶段报错，不做假回退。"""
        if self._destroyed:
            raise VbotError(
                Code.PRECONDITION_FAILED,
                "RCP action 客户端已关闭，不能复用；请新建一个",
                stage=Stage.PRECONDITION,
            )
        if self._client is not None:
            return
        self._action_type = resolve_type(self._action["type"])
        try:
            if not self._rclpy.ok():
                self._rclpy.init(args=None)
                self._owns_init = True
            self._node = self._rclpy.create_node(self._node_name)
            self._client = self._action_client_cls(
                self._node, self._action_type, self._action["name"]
            )
        except VbotError:
            raise
        except Exception as exc:  # pragma: no cover - rclpy 版本/环境差异
            raise VbotError(
                Code.INTERNAL,
                "初始化 RCP action 客户端失败：{!r}".format(exc),
                stage=Stage.DEVICE_ENV,
                hint="核对 ROS/Aorta 环境与 aorta_msgs 是否可加载",
            ) from exc

    def destroy(self) -> None:
        with self._rlck:
            if self._destroyed:
                return
            self._destroyed = True
            for closer in (
                lambda: self._client.destroy() if self._client is not None else None,
                lambda: self._node.destroy_node() if self._node is not None else None,
            ):
                try:  # pragma: no cover - 关闭竞态
                    closer()
                except Exception:
                    pass
            if self._owns_init and self._rclpy.ok():  # pragma: no cover
                try:
                    self._rclpy.shutdown()
                except Exception:
                    pass
            self._client = None
            self._node = None
            self._goal_handle = None
            self._goal_id = None

    # -- 提交与取消 ------------------------------------------------------

    def submit(
        self,
        goal_fields: Dict[str, Any],
        *,
        timeout_s: float,
        wait: bool,
    ) -> Dict[str, Any]:
        """提交一个 goal；返回结构见 :func:`_submit_outcome_template`。"""
        self.ensure()
        if not isinstance(goal_fields, dict):
            _bad_request("goal_fields 必须是对象")
        timeout_s = float(timeout_s)
        if timeout_s <= 0:
            _bad_request("timeout_s 必须为正数")
        with self._rlck:
            if self._goal_handle is not None:
                raise VbotError(
                    Code.PRECONDITION_FAILED,
                    "本进程已有一个未到终态的 RCP goal（goal_id={}）".format(
                        self._goal_id
                    ),
                    stage=Stage.PRECONDITION,
                    hint=(
                        "bridge 同时只允许一个 goal；先等终态或用 rcp.cancel 取消，"
                        "不要并发提交（accepted=False 可能就是 GOAL_BUSY）"
                    ),
                )
        goal = build_request(self._action_type.Goal, goal_fields)
        if not self._client.wait_for_server(timeout_sec=self._server_wait_s):
            outcome = _submit_outcome_template()
            outcome["server_available"] = False
            return outcome
        started = time.monotonic()
        with self._feedback_lock:
            self._feedback = []
        try:
            send_future = self._client.send_goal_async(
                goal, feedback_callback=self._on_feedback
            )
        except VbotError:
            raise
        except Exception as exc:  # pragma: no cover - rclpy 运行时差异
            raise VbotError(
                Code.INTERNAL,
                "提交 RCP goal 失败：{!r}".format(exc),
                stage=Stage.SERVICE_CALL,
            ) from exc
        if not self._spin_until(send_future, timeout_s, where="提交 goal"):
            outcome = _submit_outcome_template()
            outcome["elapsed_ms"] = _elapsed_ms(started)
            outcome["timed_out"] = True
            outcome["feedback"], outcome["feedback_count"] = self._last_feedback()
            return outcome
        try:
            handle = send_future.result()
        except Exception as exc:  # pragma: no cover
            raise VbotError(
                Code.INTERNAL,
                "读取 goal 句柄失败：{!r}".format(exc),
                stage=Stage.SERVICE_CALL,
            ) from exc
        if handle is None:  # pragma: no cover - rclpy 竞态
            outcome = _submit_outcome_template()
            outcome["elapsed_ms"] = _elapsed_ms(started)
            outcome["timed_out"] = True
            return outcome
        goal_id = self._goal_id_of(handle)
        if not getattr(handle, "accepted", False):
            outcome = _submit_outcome_template()
            outcome["goal_id"] = goal_id
            outcome["elapsed_ms"] = _elapsed_ms(started)
            outcome["feedback"], outcome["feedback_count"] = self._last_feedback()
            return outcome
        with self._rlck:
            self._goal_handle = handle
            self._goal_id = goal_id
        outcome = _submit_outcome_template()
        outcome["goal_id"] = goal_id
        outcome["accepted"] = True
        if not wait:
            outcome["elapsed_ms"] = _elapsed_ms(started)
            outcome["feedback"], outcome["feedback_count"] = self._last_feedback()
            return outcome
        remaining = timeout_s - (time.monotonic() - started)
        self._fill_terminal(
            outcome, handle, started=started, timeout_s=max(remaining, 0.0)
        )
        return outcome

    def cancel(self, *, timeout_s: float, wait: bool) -> Dict[str, Any]:
        """请求取消当前 goal；返回结构见 :func:`_cancel_outcome_template`。"""
        self.ensure()
        timeout_s = float(timeout_s)
        if timeout_s <= 0:
            _bad_request("timeout_s 必须为正数")
        with self._rlck:
            handle = self._goal_handle
            goal_id = self._goal_id
        outcome = _cancel_outcome_template()
        outcome["goal_id"] = goal_id
        if handle is None:
            return outcome
        outcome["active_goal"] = True
        started = time.monotonic()
        try:
            cancel_future = handle.cancel_goal_async()
        except Exception as exc:  # pragma: no cover - rclpy 运行时差异
            raise VbotError(
                Code.INTERNAL,
                "请求取消 RCP goal 失败：{!r}".format(exc),
                stage=Stage.SERVICE_CALL,
            ) from exc
        if not self._spin_until(cancel_future, timeout_s, where="请求取消 goal"):
            outcome["elapsed_ms"] = _elapsed_ms(started)
            outcome["timed_out"] = True
            return outcome
        try:
            response = cancel_future.result()
        except Exception as exc:  # pragma: no cover
            raise VbotError(
                Code.INTERNAL,
                "读取取消响应失败：{!r}".format(exc),
                stage=Stage.SERVICE_CALL,
            ) from exc
        goals_canceling = list(getattr(response, "goals_canceling", None) or [])
        outcome["goals_canceling"] = len(goals_canceling)
        outcome["cancel_accepted"] = outcome["goals_canceling"] > 0
        remaining = timeout_s - (time.monotonic() - started)
        budget = max(remaining, 0.0) if wait else 0.0
        self._fill_terminal(
            outcome, handle, started=started, timeout_s=budget
        )
        return outcome

    # -- 内部 ------------------------------------------------------------

    def _fill_terminal(
        self,
        outcome: Dict[str, Any],
        handle: Any,
        *,
        started: float,
        timeout_s: float,
    ) -> None:
        """等待并读取终态 result；没到终态就保持 result_received=False。"""
        remaining = timeout_s
        if remaining <= 0:
            outcome["elapsed_ms"] = _elapsed_ms(started)
            outcome["feedback"], outcome["feedback_count"] = self._last_feedback()
            return
        try:
            result_future = handle.get_result_async()
        except Exception as exc:  # pragma: no cover
            raise VbotError(
                Code.INTERNAL,
                "获取 RCP 终态句柄失败：{!r}".format(exc),
                stage=Stage.SERVICE_CALL,
            ) from exc
        if not self._spin_until(result_future, remaining, where="等待 goal 终态"):
            outcome["elapsed_ms"] = _elapsed_ms(started)
            outcome["timed_out"] = True
            outcome["feedback"], outcome["feedback_count"] = self._last_feedback()
            return
        try:
            response = result_future.result()
        except Exception as exc:  # pragma: no cover
            raise VbotError(
                Code.INTERNAL,
                "读取 RCP 终态失败：{!r}".format(exc),
                stage=Stage.SERVICE_CALL,
            ) from exc
        if response is None:  # pragma: no cover - rclpy 竞态
            outcome["elapsed_ms"] = _elapsed_ms(started)
            outcome["timed_out"] = True
            return
        status_code = getattr(response, "status", None)
        if isinstance(status_code, bool) or not isinstance(status_code, int):
            status_code = None
        outcome["status_code"] = status_code
        outcome["status_name"] = goal_status_name(status_code)
        result_message = getattr(response, "result", None)
        if result_message is not None:
            outcome["result"] = message_to_dict(result_message)
        outcome["result_received"] = True
        outcome["elapsed_ms"] = _elapsed_ms(started)
        outcome["feedback"], outcome["feedback_count"] = self._last_feedback()
        with self._rlck:
            self._goal_handle = None
            self._goal_id = None

    def _spin_until(self, future: Any, timeout_s: float, *, where: str) -> bool:
        deadline = time.monotonic() + max(float(timeout_s), 0.0)
        while not future.done():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return False
            try:
                self._rclpy.spin_until_future_complete(
                    self._node, future, timeout_sec=remaining
                )
            except Exception as exc:  # pragma: no cover
                raise VbotError(
                    Code.INTERNAL,
                    "{} 时 rclpy 报错：{!r}".format(where, exc),
                    stage=Stage.SERVICE_CALL,
                ) from exc
        return bool(future.done())

    def _on_feedback(self, feedback_message: Any) -> None:
        try:
            payload = message_to_dict(feedback_message.feedback)
        except Exception:  # pragma: no cover - 回调里不抛异常
            return
        with self._feedback_lock:
            self._feedback.append(payload)
            if len(self._feedback) > MAX_FEEDBACK_KEPT:
                del self._feedback[0 : len(self._feedback) - MAX_FEEDBACK_KEPT]

    def _last_feedback(self) -> Tuple[Optional[Dict[str, Any]], int]:
        with self._feedback_lock:
            if not self._feedback:
                return None, 0
            return dict(self._feedback[-1]), len(self._feedback)

    @staticmethod
    def _goal_id_of(handle: Any) -> Optional[str]:
        try:
            uuid_bytes = bytes(getattr(handle.goal_id, "uuid"))
        except Exception:
            return None
        return uuid_bytes.hex() or None


def _elapsed_ms(started: float) -> int:
    return max(0, int(round((time.monotonic() - started) * 1000.0)))


#: 默认 action 客户端工厂（离线测试可替换成同结构假对象）。
_CLIENT_FACTORY: Optional[Callable[[], Any]] = None
_DEFAULT_CLIENT: Optional[Any] = None
_DEFAULT_CLIENT_LOCK = threading.Lock()


def default_client() -> Any:
    """同一 Agent 进程内复用的 action 客户端。

    ``rcp.cancel`` 用同一个 goal 句柄才能取消自己提交的 goal，所以设备端
    Agent 进程应复用一个实例；离线测试可直接给函数注入 ``action_client``。
    """
    global _DEFAULT_CLIENT
    with _DEFAULT_CLIENT_LOCK:
        if _DEFAULT_CLIENT is None:
            factory = _CLIENT_FACTORY or RcpActionClient
            _DEFAULT_CLIENT = factory()
        return _DEFAULT_CLIENT


def close_default_client() -> None:
    """释放默认客户端（Agent 退出时调用）；不影响显式注入的客户端。"""
    global _DEFAULT_CLIENT
    with _DEFAULT_CLIENT_LOCK:
        client = _DEFAULT_CLIENT
        _DEFAULT_CLIENT = None
    if client is not None:
        destroy = getattr(client, "destroy", None)
        if destroy is not None:
            try:
                destroy()
            except Exception:  # pragma: no cover - 关闭竞态
                pass


# ---------------------------------------------------------------------------
# 设备端能力入口（签名与 motion.py/features.py 一致：``f(ros, args)``）
# ---------------------------------------------------------------------------


def preset(
    ros: Any,
    args: Optional[Dict[str, Any]] = None,
    *,
    clock: Optional[Callable[[], float]] = None,
    action_client: Optional[Any] = None,
) -> Dict[str, Any]:
    """执行 RCP 预设动作（``input_type=DAG_PRESET_REF``）。

    参数：``preset``（相对路径，含 ``.json``；也接受 ``relative_path`` 别名）、
    ``template_args``（``[{name, value_json}]``，``value_json`` 为 JSON 编码后的
    字符串）、``source``（默认 ``vbotkit``）、``wait``（默认 ``True``）、
    ``timeout_ms``（默认 60000，100…600000；预设常含多节点与语音，
    窗口过短会把“还在执行”误报成“结果未知”）。

    ``ros`` 不参与：预设内容在设备上，离线无法区分是运动还是纯表情/灯光，
    因此本模块不做姿态/电量前置采样（L3 前置由调用方在提交前确认）。

    ``completion``：收到终态 result 才是 ``completed_signal``；``wait=False``
    只能 ``commanded_only``。未受理抛 ``SERVICE_REJECTED``，等待超时抛
    ``SERVICE_TIMEOUT``（结果未知，不自动重试）。
    """
    del ros  # 见 docstring：本能力只走 action 通道
    del clock  # 等待预算由 action 客户端掌握；保留签名便于统一接线
    args = args or {}
    if not isinstance(args, dict):
        _bad_request("args 必须是对象")
    path = _preset_path(args)
    template_args = _template_args(args)
    source = _source(args)
    wait = _wait_result(args)
    timeout_s = _timeout_seconds(args)
    goal_fields = {
        "source": source,
        "input_type": INPUT_TYPE["DAG_PRESET_REF"],
        "input_dag_preset_ref": {
            "relative_path": path,
            "template_args": template_args,
        },
        "has_user_interaction_context": False,
    }
    client = _action_client_or_default(action_client)
    outcome = _submit(
        client,
        goal_fields,
        timeout_s=timeout_s,
        wait=wait,
        where="RCP 预设 {}".format(path),
    )
    payload = {
        "action": "rcp_preset",
        # 能走到这里说明 _submit 已经拿到 goal 句柄，accepted 必为 True
        "accepted": True,
        "input_type": INPUT_TYPE["DAG_PRESET_REF"],
        "input_type_name": INPUT_TYPE_NAMES[INPUT_TYPE["DAG_PRESET_REF"]],
        "source": source,
        "preset": path,
        "template_args": template_args,
        "goal_fields": goal_fields,
    }
    payload.update(
        _submit_result(
            outcome,
            where="RCP 预设 {}".format(path),
            wait=wait,
            timeout_ms=int(round(timeout_s * 1000)),
        )
    )
    return payload


def dag(
    ros: Any,
    args: Optional[Dict[str, Any]] = None,
    *,
    clock: Optional[Callable[[], float]] = None,
    action_client: Optional[Any] = None,
) -> Dict[str, Any]:
    """提交内联 DAG（``input_type=DAG_SPEC``）。

    参数：``dag``（``rcp-dag.zh-CN.md`` 的 DagSpec JSON 对象；也接受把
    DagSpec 字段直接放在顶层，例如 ``{"task_id": ..., "nodes": [...]}``）、
    ``source``、``wait``、``timeout_ms``。结构先由 :func:`normalise_dag_spec` 严格校验再
    ``build_request`` 构造，未知字段/未知枚举一律报错，不猜。

    只构造 ``SleepCommand`` 与 ``BarrierCommand``；其他命令类型、
    ``preconditions``、非空 ``condition`` 抛 ``CAPABILITY_UNAVAILABLE`` 并说明
    ——本模块宁可拒绝，也不静默降级或编造字段。
    """
    del ros
    del clock
    args = args or {}
    if not isinstance(args, dict):
        _bad_request("args 必须是对象")
    if "dag" in args:
        mixed = [key for key in DAG_SPEC_FIELDS if key in args]
        if mixed:
            _bad_request(
                "同时给了 dag 与顶层 DagSpec 字段 {!r}".format(mixed[0]),
                hint="两种写法只选一种：{\"dag\": {...}} 或顶层 task_id+nodes",
            )
        raw_spec = args["dag"]
    else:
        # 语义糖：允许把 DagSpec 字段直接放在 args 顶层（task_id/nodes/...），
        # 与 agent.py 的 ``_slam_mode_call`` 同一思路；两种写法不混用。
        raw_spec = {key: args[key] for key in DAG_SPEC_FIELDS if key in args}
        if "nodes" not in raw_spec:
            _bad_request(
                "缺少参数 dag（或顶层 task_id+nodes）",
                hint="结构见 docs/guides/rcp-dag.zh-CN.md:96-140；也可用 rcp 预设",
            )
    spec = normalise_dag_spec(raw_spec)
    source = _source(args)
    wait = _wait_result(args)
    timeout_s = _timeout_seconds(args)
    goal_fields = {
        "source": source,
        "input_type": INPUT_TYPE["DAG_SPEC"],
        "input_dag_spec": spec,
        "has_user_interaction_context": False,
    }
    client = _action_client_or_default(action_client)
    where = "RCP DAG task_id={}".format(spec["task_id"])
    outcome = _submit(
        client, goal_fields, timeout_s=timeout_s, wait=wait, where=where
    )
    payload = {
        "action": "rcp_dag",
        "input_type": INPUT_TYPE["DAG_SPEC"],
        "input_type_name": INPUT_TYPE_NAMES[INPUT_TYPE["DAG_SPEC"]],
        "source": source,
        "task_id": spec["task_id"],
        "nodes": [
            {
                "id": node["id"],
                "dependencies": list(node["dependencies"]),
                "command_type": node["command_type"],
                "lifecycle": node["lifecycle"],
            }
            for node in spec["nodes"]
        ],
        "dag_spec": spec,
        "goal_fields": goal_fields,
    }
    payload.update(
        _submit_result(
            outcome, where=where, wait=wait, timeout_ms=int(round(timeout_s * 1000))
        )
    )
    return payload


def cancel(
    ros: Any,
    args: Optional[Dict[str, Any]] = None,
    *,
    clock: Optional[Callable[[], float]] = None,
    action_client: Optional[Any] = None,
) -> Dict[str, Any]:
    """请求取消本进程提交的 RCP goal，并（默认）等待终态。

    参数：``wait``（默认 ``True``）、``timeout_ms``。goal 句柄在本进程内存里，
    所以取消只能作用于同一 Agent 进程提交、且还没到终态的 goal；没有在途
    goal 时抛 ``PRECONDITION_FAILED``（不假装已取消）。

    ``cancel_accepted`` 只代表进入 CANCELING：``wait=False`` 时只能
    ``commanded_only``；取消未被受理（``goals_canceling=0``，目标可能已完成）
    抛 ``SERVICE_REJECTED``，并提示先查终态，不重复提交。
    """
    del ros
    del clock
    args = args or {}
    if not isinstance(args, dict):
        _bad_request("args 必须是对象")
    wait = _wait_result(args)
    timeout_s = _timeout_seconds(args)
    client = _action_client_or_default(action_client)
    raw = client.cancel(timeout_s=timeout_s, wait=wait)
    outcome = _require_dict(raw, where="取消 RCP goal")
    active_goal = _require_flag(outcome, "active_goal", where="取消 RCP goal")
    cancel_accepted = _require_flag(
        outcome, "cancel_accepted", where="取消 RCP goal"
    )
    goals_canceling = _require_int(
        outcome, "goals_canceling", where="取消 RCP goal"
    )
    timed_out = _require_flag(outcome, "timed_out", where="取消 RCP goal")
    goal_id = _require_optional_text(outcome, "goal_id", where="取消 RCP goal")
    elapsed_ms = _require_int(outcome, "elapsed_ms", where="取消 RCP goal")
    if not active_goal:
        raise VbotError(
            Code.PRECONDITION_FAILED,
            "本进程没有在途的 RCP goal，无法取消",
            stage=Stage.PRECONDITION,
            hint=(
                "action goal 句柄只存在于提交它的进程内，不能跨进程/跨重启复用；"
                "先确认是否已有任务（/rcp/trace、现场状态），不要重复提交"
            ),
            detail={"where": "取消 RCP goal"},
        )
    result_received = _require_flag(
        outcome, "result_received", where="取消 RCP goal"
    )
    feedback = _require_optional_dict(outcome, "feedback", where="取消 RCP goal")
    feedback_count = _require_int(
        outcome, "feedback_count", where="取消 RCP goal"
    )
    result, error_category, duration_ms = _result_block(
        outcome, where="取消 RCP goal"
    )
    status = _status_block(outcome, where="取消 RCP goal")
    cancelled_by_user = (
        None if error_category is None else error_category["code"] == CANCELLED_BY_USER
    )
    if timed_out and not result_received and not cancel_accepted:
        raise VbotError(
            Code.SERVICE_TIMEOUT,
            "取消请求在 {} ms 内没有响应；取消结果未知".format(
                int(round(timeout_s * 1000))
            ),
            stage=Stage.SERVICE_CALL,
            retryable=False,
            hint=(
                "取消是请求，超时不等于任务已停：先查 /rcp/trace 与现场状态，"
                "不要重复提交或重复取消"
            ),
            detail={"where": "取消 RCP goal", "goal_id": goal_id},
        )
    if not cancel_accepted and not result_received:
        raise VbotError(
            Code.SERVICE_REJECTED,
            "取消未被受理（goals_canceling=0，耗时 {} ms）".format(elapsed_ms),
            stage=Stage.SERVICE_CALL,
            retryable=False,
            hint=(
                "rcp.zh-CN.md:44：取消是请求，目标可能已经完成或已进入终态；"
                "先用终态/trace 与现场状态核对，不要重复提交同一个动作"
            ),
            detail={"goal_id": goal_id, "elapsed_ms": elapsed_ms},
        )
    if result_received:
        completion = "completed_signal"
        if cancel_accepted:
            note = "已收到取消后的 action 终态"
        else:
            note = (
                "取消未被受理（goals_canceling=0）：目标在执行取消前已经结束，"
                "但已拿到它的 action 终态"
            )
        if cancelled_by_user:
            note += "（error_category=CANCELLED_BY_USER）"
        elif error_category is not None:
            note += "（error_category={}）".format(error_category["code"])
        note += "；物理上是否已停下仍需现场确认"
    else:
        completion = "commanded_only"
        if timed_out:
            note = (
                "取消已受理（goals_canceling={}）但在 {} ms 内没有看到终态："
                "只代表进入 CANCELING，结果未知；先查 /rcp/trace 与现场状态，"
                "不要重复提交或重复取消".format(
                    goals_canceling, int(round(timeout_s * 1000))
                )
            )
        else:
            note = (
                "取消已受理（goals_canceling={}），但只代表进入 CANCELING，不是终态；"
                "继续等待终态或观察 /rcp/trace 与现场状态".format(goals_canceling)
            )
    return {
        "action": "rcp_cancel",
        "completion": completion,
        "goal_id": goal_id,
        "cancel_accepted": cancel_accepted,
        "goals_canceling": goals_canceling,
        "timed_out": timed_out,
        "result_received": result_received,
        "status": status,
        "result": result,
        "duration_ms": duration_ms,
        "error_category": error_category,
        "cancelled_by_user": cancelled_by_user,
        "feedback": feedback,
        "feedback_count": feedback_count,
        "elapsed_ms": elapsed_ms,
        "timeout_ms": int(round(timeout_s * 1000)),
        "wait": wait,
        "note": note,
    }


def trace(
    ros: Any,
    args: Optional[Dict[str, Any]] = None,
    *,
    clock: Optional[Callable[[], float]] = None,
) -> Dict[str, Any]:
    """读取最近一条 ``/rcp/trace`` 事件（只读，``completion="observation_only"``）。

    参数：``request_id``（可选，过滤用）、``timeout_ms``（默认 5000）。
    后端只缓存每个 topic 的最后一条样本，所以本能力是"最近一条事件快照"，
    **不能替代 action 终态**（``rcp.zh-CN.md:46``）：``matched_request_id=False``
    只说明窗口内没有匹配样本，不代表任务失败。
    """
    del clock
    args = args or {}
    if not isinstance(args, dict):
        _bad_request("args 必须是对象")
    request_id = args.get("request_id")
    if request_id is not None:
        if not isinstance(request_id, str) or not request_id:
            _bad_request("request_id 必须是非空字符串，收到 {!r}".format(request_id))
        if len(request_id) > 128 or any(ord(char) < 0x20 for char in request_id):
            _bad_request("request_id 必须是 1-128 个可打印字符")
    timeout_s = _timeout_seconds(args, default_ms=5000)
    try:
        sampled = ros.wait_sample(
            ROUTE_RCP_TRACE["topic"],
            ROUTE_RCP_TRACE["type"],
            ROUTE_RCP_TRACE["qos"],
            timeout_s,
        )
    except VbotError as exc:
        if exc.code not in (Code.AGENT_TIMEOUT, Code.SERVICE_TIMEOUT):
            raise
        raise VbotError(
            exc.code,
            "{} s 内没有收到 {} 事件：窗口内未观察到，不代表任务没有执行"
            "（trace 不能替代 action 终态）".format(timeout_s, ROUTE_RCP_TRACE["topic"]),
            stage=exc.stage,
            hint="先查 /rcp/execute_task 的终态或现场姿态；不要据此判定任务失败",
            detail={"topic": ROUTE_RCP_TRACE["topic"], "timeout_s": timeout_s},
        ) from exc
    if not isinstance(sampled, dict) or "sample" not in sampled:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的采样返回缺少 sample".format(ROUTE_RCP_TRACE["topic"]),
            stage=Stage.PROTOCOL,
        )
    raw = sampled["sample"]
    if not isinstance(raw, dict):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "{} 的样本不是对象".format(ROUTE_RCP_TRACE["topic"]),
            stage=Stage.PROTOCOL,
        )
    event_type = raw.get("event_type")
    if isinstance(event_type, bool) or not isinstance(event_type, int):
        event_type = None
    payload_json = raw.get("payload_json")
    payload: Optional[Any] = None
    parse_error: Optional[str] = None
    if isinstance(payload_json, str) and payload_json.strip():
        try:
            payload = json.loads(payload_json)
        except ValueError as exc:
            parse_error = str(exc)
    sample_request_id = raw.get("request_id")
    matched: Optional[bool] = None
    if request_id is not None:
        matched = sample_request_id == request_id
    note = "trace 只读，不替代 action 终态（rcp.zh-CN.md:46）"
    if matched is False:
        note += "；窗口内没有匹配 request_id 的样本，仅说明最近一条事件属于其他任务"
    elif matched is None and sample_request_id:
        note += "；当前事件 request_id={}".format(sample_request_id)
    if parse_error is not None:
        note += "；payload_json 不是合法 JSON（{}），保留原始字符串".format(
            parse_error
        )
    result = {
        "action": "rcp_trace",
        "completion": "observation_only",
        "event": raw,
        "event_type": event_type,
        "event_type_name": EVENT_TYPES.get(event_type) if event_type is not None else None,
        "request_id": sample_request_id if isinstance(sample_request_id, str) else None,
        "timestamp": raw.get("timestamp"),
        "payload": payload,
        "payload_json": payload_json if isinstance(payload_json, str) else None,
        "trace_id": raw.get("trace_id"),
        "task_level": raw.get("task_level"),
        "subtask_name": raw.get("subtask_name"),
        "age_ms": sampled.get("age_ms"),
        "matched_request_id": matched,
        "note": note,
    }
    return result


def run(
    ros: Any,
    args: Optional[Dict[str, Any]] = None,
    *,
    clock: Optional[Callable[[], float]] = None,
    action_client: Optional[Any] = None,
) -> Dict[str, Any]:
    """``rcp.run`` 能力的统一入口：按 ``action`` 分发到 preset/dag/cancel/trace。

    建议显式给 ``action``（``preset``/``dag``/``cancel``/``trace``）；缺省时按
    参数推断：有 ``dag``/``nodes`` → dag，有 ``preset``/``relative_path`` →
    preset，``cancel=true`` → cancel，``trace=true`` → trace。歧义或无法判断时
    抛 ``BAD_REQUEST``，不做“猜一个动作”的隐式行为。
    """
    args = args or {}
    if not isinstance(args, dict):
        _bad_request("args 必须是对象")
    explicit = args.get("action")
    if explicit is not None:
        if not isinstance(explicit, str):
            _bad_request("action 必须是字符串，收到 {!r}".format(explicit))
        action = explicit.strip().lower()
        if action not in ("preset", "dag", "cancel", "trace"):
            _bad_request(
                "未知 rcp action {!r}".format(explicit),
                hint="可选 preset/dag/cancel/trace",
            )
    else:
        action = _infer_run_action(args)
    if action == "preset":
        return preset(ros, args, clock=clock, action_client=action_client)
    if action == "dag":
        return dag(ros, args, clock=clock, action_client=action_client)
    if action == "cancel":
        return cancel(ros, args, clock=clock, action_client=action_client)
    return trace(ros, args, clock=clock)


def _infer_run_action(args: Dict[str, Any]) -> str:
    wants_dag = "dag" in args or "nodes" in args
    wants_preset = "preset" in args or "relative_path" in args
    if wants_dag and wants_preset:
        _bad_request(
            "参数同时含 preset 与 dag，无法判断意图",
            hint="显式给 action=preset/dag/cancel/trace",
        )
    if wants_dag:
        return "dag"
    if wants_preset:
        return "preset"
    if args.get("cancel") is True:
        return "cancel"
    if args.get("trace") is True:
        return "trace"
    _bad_request(
        "无法判断 rcp 动作：缺 action，也没有 preset/dag/cancel/trace 参数",
        hint="显式给 action=preset/dag/cancel/trace",
    )
