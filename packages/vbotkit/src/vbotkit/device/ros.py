"""设备端 ROS 2 适配层。

设计原则：

- **惰性导入**：只有真正需要 ROS 2 时才 import rclpy，导入失败转成
  ``RCLPY_UNAVAILABLE``，而不是让 Agent 启动失败。
- **可注入**：能力处理器只依赖 ``RosBackend`` 结构，离线测试用假后端
  （见 ``tests/test_features.py``），不需要设备。
- **不猜字段**：消息与 dict 的转换走 rosidl 自省（``get_fields_and_field_types``），
  不为每条消息写一份字段表；字段名与类型以设备实际加载的消息类为准。
- **不假装新鲜**：采样一律返回 ``sample_age_ms``，由调用方判断是否可用；
  超时抛错，不用默认值填充。

本模块只做「取一帧 / 调一个服务」，不含安全门与能力授权；
授权在电脑侧 ``Session``，级别的唯一来源是 ``vbotkit.capabilities``。
"""

from __future__ import annotations

import base64
import importlib
import math
import threading
import time
from typing import Any, Callable, Dict, Optional, Tuple

from ..errors import Code, Stage, VbotError

#: 单次采样默认超时；订阅类接口在设备上通常 10 Hz 以上，5 s 已足够暴露问题。
DEFAULT_SAMPLE_TIMEOUT = 5.0

#: 通用转换里数组最多保留的元素数量，防止把地图/点云塞进 JSON 帧。
MAX_ARRAY_ITEMS = 128

#: 递归深度上限，防止异常消息结构导致无限递归。
MAX_DEPTH = 8

#: 设备上常见的 ROS 2 发行版环境；缺失时给出可执行的排查提示。
_ENV_HINT = (
    "确认在设备 vbot 用户下、已执行 vbotkit 的设备环境引导"
    "（source /opt/vita/ros/humble/setup.bash 与 /opt/vita/aorta/ros/local_setup.bash）"
)


def _require_rclpy() -> Tuple[Any, ...]:
    """惰性导入 rclpy 与 QoS 相关类型。"""
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import (
            DurabilityPolicy,
            HistoryPolicy,
            QoSProfile,
            ReliabilityPolicy,
        )
    except Exception as exc:  # pragma: no cover - 设备环境分支
        raise VbotError(
            Code.RCLPY_UNAVAILABLE,
            "设备上无法导入 rclpy：{}".format(exc),
            stage=Stage.DEVICE_ENV,
            hint=_ENV_HINT,
        )
    return rclpy, Node, QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy


def split_type(type_str: str) -> Tuple[str, str, str]:
    """把 ``pkg/msg/Type`` 或 ``pkg/srv/Type`` 拆成三段。"""
    parts = (type_str or "").split("/")
    if len(parts) != 3 or parts[1] not in ("msg", "srv", "action"):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "无法解析 ROS 类型 {!r}，期望 pkg/msg/Type 形式".format(type_str),
            stage=Stage.PROTOCOL,
        )
    return parts[0], parts[1], parts[2]


def normalise_type_name(type_str: str) -> str:
    """把 ``pkg/Type``（rclpy 字段类型写法）补成 ``pkg/msg/Type``。"""
    parts = (type_str or "").split("/")
    if len(parts) == 2 and parts[0] and parts[1]:
        return "{}/msg/{}".format(parts[0], parts[1])
    return type_str


def resolve_type(type_str: str) -> Any:
    """按 ``pkg/msg/Type`` 导入消息/服务/动作类。"""
    pkg, kind, name = split_type(type_str)
    try:
        module = importlib.import_module("{}.{}".format(pkg, kind))
    except Exception as exc:  # pragma: no cover - 设备环境分支
        raise VbotError(
            Code.CAPABILITY_UNAVAILABLE,
            "设备上没有 {} 的 {} 模块：{}".format(type_str, kind, exc),
            stage=Stage.DEVICE_ENV,
            hint="消息包缺失通常说明设备版本与 routes.json 不匹配，先核对应用版本",
        )
    cls = getattr(module, name, None)
    if cls is None:  # pragma: no cover - 设备环境分支
        raise VbotError(
            Code.CAPABILITY_UNAVAILABLE,
            "{} 中没有类型 {!r}".format(type_str, name),
            stage=Stage.DEVICE_ENV,
        )
    return cls


def normalise_qos(spec: Optional[Dict[str, Any]]) -> Dict[str, Any]:
    """把 routes.json 的 QoS 片段规整成稳定结构，便于离线测试。"""
    spec = spec or {}
    reliability = spec.get("reliability", "reliable")
    if reliability not in ("reliable", "best_effort"):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "未知 QoS reliability {!r}".format(reliability),
            stage=Stage.PROTOCOL,
        )
    durability = spec.get("durability", "volatile")
    if durability not in ("volatile", "transient_local"):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "未知 QoS durability {!r}".format(durability),
            stage=Stage.PROTOCOL,
        )
    history = spec.get("history", "keep_last")
    if history not in ("keep_last", "keep_all"):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "未知 QoS history {!r}".format(history),
            stage=Stage.PROTOCOL,
        )
    depth = spec.get("depth", 10)
    if not isinstance(depth, int) or depth < 1:
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "QoS depth 必须是正整数，收到 {!r}".format(depth),
            stage=Stage.PROTOCOL,
        )
    return {
        "reliability": reliability,
        "durability": durability,
        "history": history,
        "depth": depth,
    }


def to_qos_profile(spec: Optional[Dict[str, Any]]) -> Any:
    """构造 rclpy QoSProfile；只在设备上调用。"""
    rclpy, _Node, QoSProfile, Reliability, Durability, History = _require_rclpy()
    normal = normalise_qos(spec)
    qos = QoSProfile(depth=normal["depth"])
    qos.reliability = (
        Reliability.RELIABLE
        if normal["reliability"] == "reliable"
        else Reliability.BEST_EFFORT
    )
    qos.durability = (
        Durability.TRANSIENT_LOCAL
        if normal["durability"] == "transient_local"
        else Durability.VOLATILE
    )
    qos.history = (
        History.KEEP_LAST if normal["history"] == "keep_last" else History.KEEP_ALL
    )
    return qos


def _scalar(value: Any) -> Any:
    if isinstance(value, bool) or isinstance(value, str):
        return value
    if isinstance(value, int):
        return value
    if isinstance(value, float):
        if math.isnan(value) or math.isinf(value):
            # 不用 0 或 null 顶替：明确标出非有限值，交由调用方判定。
            return {"nonfinite": repr(value)}
        return value
    return None


def is_byte_sequence(field_type: str) -> bool:
    """判断字段类型是不是 ``uint8[]`` / ``sequence<uint8>``（图像等二进制载荷）。"""
    text = (field_type or "").strip()
    return text in ("uint8[]", "sequence<uint8>", "byte[]", "sequence<byte>")


def bytes_summary(value: Any) -> Dict[str, Any]:
    """二进制载荷转成 base64 + 长度摘要，避免被数组截断规则破坏。"""
    if isinstance(value, (bytes, bytearray)):
        payload = bytes(value)
    else:
        try:
            payload = bytes(int(item) & 0xFF for item in value)
        except Exception:
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "无法把字段转换为字节数组",
                stage=Stage.PROTOCOL,
            )
    return {"bytes_b64": base64.b64encode(payload).decode("ascii"), "bytes_len": len(payload)}


def to_jsonable(value: Any, depth: int = 0) -> Any:
    """把 ROS 消息递归转成可 JSON 序列化的值。

    - 字节串转成长度摘要（大字节数组不进入 JSON 帧）。
    - 数组保留前 ``MAX_ARRAY_ITEMS`` 项并标记截断。
    - 非有限浮点数转成 ``{"nonfinite": ...}``，不做静默清洗。
    """
    if value is None:
        return None
    scalar = _scalar(value)
    if scalar is not None:
        return scalar
    if isinstance(value, (bytes, bytearray)):
        return {"bytes_len": len(value)}
    if depth >= MAX_DEPTH:
        return "<max-depth>"
    if hasattr(value, "tolist"):  # numpy 数组
        try:
            value = value.tolist()
        except Exception:
            return "<unreadable-array>"
    if isinstance(value, dict):
        return {str(key): to_jsonable(item, depth + 1) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        items = list(value)
        if len(items) > MAX_ARRAY_ITEMS:
            trimmed = [to_jsonable(item, depth + 1) for item in items[:MAX_ARRAY_ITEMS]]
            trimmed.append({"truncated": len(items) - MAX_ARRAY_ITEMS})
            return trimmed
        return [to_jsonable(item, depth + 1) for item in items]
    fields = getattr(value, "get_fields_and_field_types", None)
    if callable(fields):
        result: Dict[str, Any] = {}
        try:
            names = fields()
        except Exception:
            names = {}
        for name, field_type in names.items():
            try:
                item = getattr(value, name)
            except Exception:  # pragma: no cover - 设备环境分支
                result[name] = "<unreadable>"
                continue
            if is_byte_sequence(field_type):
                result[name] = bytes_summary(item)
            else:
                result[name] = to_jsonable(item, depth + 1)
        return result
    return repr(value)


def message_to_dict(message: Any) -> Dict[str, Any]:
    """消息转 dict；顶层必须是消息对象。"""
    converted = to_jsonable(message)
    if not isinstance(converted, dict):
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "消息 {!r} 转换结果不是对象".format(type(message).__name__),
            stage=Stage.PROTOCOL,
        )
    return converted


def _field_types(message: Any) -> Dict[str, str]:
    """返回 ``{字段名: 类型字符串}``；rclpy 消息提供该方法。"""
    getter = getattr(message, "get_fields_and_field_types", None)
    if getter is None:
        return {}
    return dict(getter())


def _fill_message(message: Any, fields: Dict[str, Any], *, path: str = "") -> Any:
    types = _field_types(message)
    for name, value in fields.items():
        if name not in types and not hasattr(message, name):
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "消息 {} 没有字段 {!r}".format(path or type(message).__name__, name),
                stage=Stage.PROTOCOL,
                hint="字段名以匹配版本的 Schema 为准，不要凭印象写",
            )
        field_type = types.get(name, "")
        setattr(message, name, _coerce_value(value, field_type, path + "." + name))
    return message


def _coerce_value(value: Any, field_type: str, path: str) -> Any:
    """把 JSON 值转换成消息字段接受的形式（含嵌套消息与消息数组）。"""
    inner = field_type
    is_sequence = False
    if inner.startswith("sequence<") and inner.endswith(">"):
        inner = inner[len("sequence<") : -1]
        is_sequence = True
    elif inner.endswith("[]"):
        inner = inner[: -len("[]")]
        is_sequence = True

    if is_sequence:
        if not isinstance(value, (list, tuple)):
            raise VbotError(
                Code.PROTOCOL_ERROR,
                "字段 {} 需要数组，收到 {!r}".format(path, type(value).__name__),
                stage=Stage.PROTOCOL,
            )
        return [_coerce_value(item, inner, path + "[]") for item in value]

    if "/" in inner:
        message_type = resolve_type(normalise_type_name(inner))
        if isinstance(value, dict):
            return _fill_message(message_type(), value, path=path)
        raise VbotError(
            Code.PROTOCOL_ERROR,
            "字段 {} 需要对象（{}），收到 {!r}".format(
                path, inner, type(value).__name__
            ),
            stage=Stage.PROTOCOL,
        )
    return value


def build_request(request_type: Any, fields: Optional[Dict[str, Any]]) -> Any:
    """按字段名填充服务请求；未知字段直接报错，不做静默忽略。

    支持嵌套消息与消息数组（例如 ``camera_msgs/srv/GetJpegImages`` 的
    ``request[].request``），子字段同样按 Schema 校验。
    """
    return _fill_message(request_type(), dict(fields or {}), path=request_type.__name__)


def fresh_sample(
    ros: Any,
    topic: str,
    type_str: str,
    qos: Optional[Dict[str, Any]],
    timeout: float,
    last_seq: int = 0,
) -> Tuple[Dict[str, Any], Optional[int]]:
    """取一帧新样本并返回 ``(sampled, seq)``。

    ``ros`` 若是 :class:`RosSession`，用它的 ``wait_fresh_sample`` 只接受
    ``seq > last_seq`` 的新消息；假后端没有这个接口时退回 ``wait_sample``
    并把 seq 记为 ``None``（离线测试语义不变）。
    """
    wait_fresh = getattr(ros, "wait_fresh_sample", None)
    if wait_fresh is not None:
        payload, age, seq = wait_fresh(topic, type_str, qos, timeout, last_seq)
        return {"sample": payload, "age_ms": int(round(age * 1000.0))}, seq
    return ros.wait_sample(topic, type_str, qos, timeout), None


class RosBackend:
    """ROS 2 访问接口（结构类型）。

    离线测试实现同样的方法即可，不需要 rclpy。
    """

    def ensure(self) -> None:
        raise NotImplementedError

    def wait_sample(
        self,
        topic: str,
        type_str: str,
        qos: Optional[Dict[str, Any]],
        timeout: float,
    ) -> Tuple[Dict[str, Any], float]:
        raise NotImplementedError

    def wait_fresh_sample(
        self,
        topic: str,
        type_str: str,
        qos: Optional[Dict[str, Any]],
        timeout: float,
        last_seq: int,
    ) -> Tuple[Dict[str, Any], float, int]:
        """等一帧 ``seq > last_seq`` 的新样本；返回 (sample, age_ms, seq)。"""
        raise NotImplementedError

    def call(
        self,
        name: str,
        type_str: str,
        fields: Optional[Dict[str, Any]],
        timeout: float,
    ) -> Dict[str, Any]:
        raise NotImplementedError

    def close(self) -> None:
        raise NotImplementedError


class RclpyBackend(RosBackend):
    """基于 rclpy 的实现。

    单节点 + 自带 spin pump：``wait_sample`` 与 ``call`` 在等待期间驱动
    ``rclpy.spin_once``，因此不需要额外的 executor 线程；用一个锁串行化
    pump，避免多线程同时 spin 同一个节点。Agent 的能力调用本身受
    ``MAX_WORKERS`` 限制，串行 pump 的代价可以接受。
    """

    def __init__(self, node_name: str = "vbotkit_agent", spin_interval: float = 0.02) -> None:
        self._node_name = node_name
        self._spin_interval = spin_interval
        self._node: Any = None
        self._rclpy: Any = None
        self._lock = threading.Lock()  # 串行化 pump
        self._state_lock = threading.Lock()  # 保护 samples/subscriptions
        self._samples: Dict[str, Tuple[Dict[str, Any], float, int]] = {}
        self._sample_seq: Dict[str, int] = {}
        self._subscriptions: Dict[str, Any] = {}
        self._closed = False

    # -- 生命周期 --------------------------------------------------------
    def ensure(self) -> None:
        with self._state_lock:
            if self._node is not None:
                return
        rclpy, _Node, _QoSProfile, _Rel, _Dur, _Hist = _require_rclpy()
        if not rclpy.ok():
            rclpy.init(args=None)
        node = rclpy.create_node(self._node_name)
        with self._state_lock:
            self._rclpy = rclpy
            self._node = node

    def close(self) -> None:
        with self._state_lock:
            node, rclpy = self._node, self._rclpy
            self._node = None
            self._rclpy = None
            self._subscriptions.clear()
            self._samples.clear()
            self._closed = True
        if node is not None:
            try:
                node.destroy_node()
            except Exception:  # pragma: no cover - 关闭竞态
                pass
        if rclpy is not None:
            try:
                if rclpy.ok():
                    rclpy.shutdown()
            except Exception:  # pragma: no cover - 重复关闭
                pass

    # -- 采样 ------------------------------------------------------------
    def _ensure_subscription(self, topic: str, type_str: str, qos: Optional[Dict[str, Any]]) -> Any:
        self.ensure()
        with self._state_lock:
            sub = self._subscriptions.get(topic)
            if sub is not None:
                return sub
            msg_type = resolve_type(type_str)
            profile = to_qos_profile(qos)
            sub = self._node.create_subscription(
                msg_type, topic, self._make_callback(topic), profile
            )
            self._subscriptions[topic] = sub
            return sub

    def _make_callback(self, topic: str) -> Callable[[Any], None]:
        def _on_message(message: Any) -> None:
            try:
                payload = message_to_dict(message)
            except VbotError:
                return
            with self._state_lock:
                seq = self._sample_seq.get(topic, 0) + 1
                self._sample_seq[topic] = seq
                self._samples[topic] = (payload, time.monotonic(), seq)

        return _on_message

    def _pump(self, timeout: float) -> bool:
        """在持锁状态下推进一次 spin；返回是否还有时间预算。"""
        with self._lock:
            node = self._node
            if node is None:
                return False
            self._rclpy.spin_once(node, timeout_sec=min(self._spin_interval, max(timeout, 0.0)))
        return True

    def wait_sample(
        self,
        topic: str,
        type_str: str,
        qos: Optional[Dict[str, Any]],
        timeout: float,
    ) -> Tuple[Dict[str, Any], float]:
        self._ensure_subscription(topic, type_str, qos)
        deadline = time.monotonic() + max(timeout, 0.0)
        while True:
            with self._state_lock:
                sample = self._samples.get(topic)
            if sample is not None:
                payload, stamp, _seq = sample
                return payload, max(0.0, time.monotonic() - stamp)
            if time.monotonic() >= deadline:
                raise VbotError(
                    Code.AGENT_TIMEOUT,
                    "在 {:.1f}s 内未收到 {} 的样本".format(timeout, topic),
                    stage=Stage.SERVICE_CALL,
                    hint="观察窗口内没有数据，不等于传感器损坏；用 doctor 核对版本与路由后再判断",
                )
            self._pump(deadline - time.monotonic())

    def wait_fresh_sample(
        self,
        topic: str,
        type_str: str,
        qos: Optional[Dict[str, Any]],
        timeout: float,
        last_seq: int,
    ) -> Tuple[Dict[str, Any], float, int]:
        self._ensure_subscription(topic, type_str, qos)
        deadline = time.monotonic() + max(timeout, 0.0)
        while True:
            with self._state_lock:
                sample = self._samples.get(topic)
            if sample is not None and sample[2] > last_seq:
                payload, stamp, seq = sample
                return payload, max(0.0, time.monotonic() - stamp), seq
            if time.monotonic() >= deadline:
                raise VbotError(
                    Code.AGENT_TIMEOUT,
                    "在 {:.1f}s 内未收到 {} 的新样本".format(timeout, topic),
                    stage=Stage.SERVICE_CALL,
                )
            self._pump(deadline - time.monotonic())

    # -- 服务 ------------------------------------------------------------
    def call(
        self,
        name: str,
        type_str: str,
        fields: Optional[Dict[str, Any]],
        timeout: float,
    ) -> Dict[str, Any]:
        self.ensure()
        service_type = resolve_type(type_str)
        client = self._node.create_client(service_type, name)
        deadline = time.monotonic() + max(timeout, 0.0)
        try:
            while not client.service_is_ready():
                if time.monotonic() >= deadline:
                    raise VbotError(
                        Code.AGENT_TIMEOUT,
                        "服务 {} 在 {:.1f}s 内不可达".format(name, timeout),
                        stage=Stage.SERVICE_CALL,
                        hint="服务不可达可能是版本不匹配、ACL 拒绝或 bridge 未加载该路由",
                    )
                self._pump(deadline - time.monotonic())
            request = build_request(service_type.Request, fields)
            future = client.call_async(request)
            while not future.done():
                if time.monotonic() >= deadline:
                    raise VbotError(
                        Code.AGENT_TIMEOUT,
                        "服务 {} 在 {:.1f}s 内没有响应；结果未知".format(name, timeout),
                        stage=Stage.SERVICE_CALL,
                    )
                self._pump(deadline - time.monotonic())
            response = future.result()
        finally:
            try:
                self._node.destroy_client(client)
            except Exception:  # pragma: no cover - 关闭竞态
                pass
        if response is None:  # pragma: no cover - rclpy 竞态
            raise VbotError(
                Code.SERVICE_TIMEOUT,
                "服务 {} 没有返回响应".format(name),
                stage=Stage.SERVICE_CALL,
            )
        return message_to_dict(response)


class RosSession:
    """Agent 内部使用的一次性 ROS 会话。

    首次使用才创建后端；创建失败（无 rclpy / 类型缺失）会抛
    ``RCLPY_UNAVAILABLE`` / ``CAPABILITY_UNAVAILABLE``，不会返回默认值。
    """

    def __init__(
        self,
        backend: Optional[RosBackend] = None,
        backend_factory: Optional[Callable[[], RosBackend]] = None,
        node_name: str = "vbotkit_agent",
    ) -> None:
        self._backend = backend
        self._backend_factory = backend_factory or (lambda: RclpyBackend(node_name=node_name))
        self._lock = threading.Lock()

    def _get(self) -> RosBackend:
        with self._lock:
            if self._backend is None:
                self._backend = self._backend_factory()
                self._backend.ensure()
            return self._backend

    def wait_sample(
        self,
        topic: str,
        type_str: str,
        qos: Optional[Dict[str, Any]] = None,
        timeout: float = DEFAULT_SAMPLE_TIMEOUT,
    ) -> Dict[str, Any]:
        """返回 ``{"sample": ..., "age_ms": ...}``。"""
        backend = self._get()
        payload, age = backend.wait_sample(topic, type_str, qos, timeout)
        return {"sample": payload, "age_ms": int(round(age * 1000.0))}

    def wait_fresh_sample(
        self,
        topic: str,
        type_str: str,
        qos: Optional[Dict[str, Any]] = None,
        timeout: float = DEFAULT_SAMPLE_TIMEOUT,
        last_seq: int = 0,
    ) -> Tuple[Dict[str, Any], float, int]:
        """等一帧 ``seq > last_seq`` 的新样本；返回 (sample, age_seconds, seq)。"""
        backend = self._get()
        return backend.wait_fresh_sample(topic, type_str, qos, timeout, last_seq)

    def call(
        self,
        name: str,
        type_str: str,
        fields: Optional[Dict[str, Any]] = None,
        timeout: float = DEFAULT_SAMPLE_TIMEOUT,
    ) -> Dict[str, Any]:
        return self._get().call(name, type_str, fields, timeout)

    def close(self) -> None:
        with self._lock:
            backend = self._backend
        if backend is not None:
            backend.close()
