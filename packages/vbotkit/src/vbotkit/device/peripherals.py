"""设备端 L2 外设交互能力：语音播报、音量、屏幕表情/图片、耳灯与显示/灯光状态。

本模块只做"把有界请求发到设备、把响应如实读回"，不负责授权：L2 授权在电脑侧
``vbotkit.session.authorize`` / CLI ``--allow-write`` 完成（当前未接线的能力名见文末
``WIRING``）。字段、路由、枚举一律来自匹配版本的上游 Schema，不猜接口。

事实来源（V1.6.0-15 / V1.6.0-17，``foot_quadruped``，branch ``release/V1.6.0``）:

- 路由 key / ROS 名 / 消息类型 / QoS / 超时 / 上限:
  ``.reference/vbot-lab/schemas/ros2/routes.json``
  （下面每个 ``ROUTE_*`` 常量的注释里写了精确行号）。
- 请求与响应字段、枚举、单位:
  ``schemas/ros2/function_msgs/srv/SetSpeak.srv``、
  ``schemas/ros2/speech_msgs/srv/VolumeControl.srv``、
  ``schemas/ros2/peripheral_msgs/srv/{PlayEmotion,LightControl,LightGradient,DisplayImgs,
  GetSupportedEmotions,GetLightStatus}.srv``、
  ``schemas/ros2/peripheral_msgs/msg/ShowImg.msg``、``schemas/ros2/aorta_msgs/msg/DisplayStatus.msg``。
- Aorta fbs 佐证: ``schemas/aorta/schemas/service/peripheral/{display_imgs,play_emotion,
  light_control}.fbs``；``aorta.services.peripheral.ShowImg`` 见 ``display_imgs.fbs#L11``。
- 行为与安全语义: ``docs/interfaces/audio.zh-CN.md``（L111-112 仅播报文字优先 set_speak）、
  ``docs/interfaces/system-peripherals.zh-CN.md``（L19/L20/L46/L87/L89/L91/L98）、
  ``docs/guides/control-paths.zh-CN.md``（表情直接服务的 mode 是资源 ID；pre_check 成功不代表存在；
  成功只表示启动播放）、``docs/resources/lights.zh-CN.md``（L5 RGB 与 brightness 0-255，speed 是效果参数）、
  ``docs/resources/expressions.zh-CN.md``（L7 资源名前三位即 emotion_id，如 ``048_say_hi`` → 48）。
- 能力目录：``packages/vbotkit/src/vbotkit/data/interface_catalog.json``（``access_level`` 标注了
  本模块 6 个写服务为 L2、两个状态读取为 L1）。

约定（与 ``device/features.py``、``device/motion.py`` 一致）:

1. **受理 != 完成**。服务 ``success`` 只代表设备受理了请求；播报是否播完、屏幕是否真的显示、
   灯是否肉眼可见都需另证（语音事件流、现场观察、``display_status`` / ``light_status`` 采样）。
   因此除非有回读信号（例如音量回读），``completion`` 一律为 ``commanded_only``，绝不返回
   ``completed_signal`` 冒充终点。
2. **超时 = 结果未知**。``ros.call`` 超时（``Code.AGENT_TIMEOUT``）表示请求可能已到达设备，
   本模块透传该错误并保证文案含"结果未知"，调用方不得据此重发；只有"服务不可达"（请求未发出）
   保持原文案。
3. **参数错误在本地失败**：``Code.BAD_REQUEST`` + ``Stage.CAPABILITY``（能力名与参数由登记表决定，
   归能力层；``device/motion.py`` 的历史实现用 ``Stage.PROTOCOL``，退出码同为 12）。服务业务拒绝：
   ``Code.SERVICE_REJECTED``，``retryable=False``，不自动重试。响应缺字段/类型不符：
   ``Code.PROTOCOL_ERROR``。
4. **不猜接口**。字段集合严格等于 .srv/.msg 里真实存在的字段（``ros.build_request`` 对未知字段抛
   PROTOCOL_ERROR）；拿不到的语义在 docstring 标"未确认"，涉及数据的地方返回 ``None`` 或带标签
   的说明，不用默认值冒充设备读数。
5. **Python 3.9 兼容**，只用标准库（``base64``/``binascii``/``hashlib``/``math``/``uuid``），
   本模块不连设备、不做文件 IO；离线测试用自带 FakeRos。

未确认清单（离线无法确证，实机先用只读手段核对）:

- ``peripheral_msgs/msg/ShowImg.data``（``uint8[]``）直接赋 ``bytes`` 是否被 rclpy 接受：
  本机无 rclpy，未验证；若设备端报类型不符，改为 ``list(payload)`` 或 ``array.array("B", payload)``。
- ``DisplayImgs`` 的 ``duration_ms`` 与 ``images`` 的配对规则、``duration_ms=0`` 的含义：
  .srv 只有字段注释，没有逐项说明。本模块按"并行数组、长度必须相等"校验（未确认），
  不提供 ``duration_ms`` 时发送空数组（不虚构时长）。
- ``duration_ms=0``（表情/灯）语义：``PlayEmotion.srv`` 只注释了 ``-1``；0 是否为"保持/无限"未确认。
- ``LightControl.mode=248``（OTA_PROGRESS）时 ``speed`` 的含义：.srv 只注释了 249（充电进度百分比）。
- 自定义灯效 ``mode=8..247`` 的编号公式：.srv 注释引用了 ``custom_light_modes.md``，该文件不在
  ``release/V1.6.0`` checkout 中。
- ``LightGradient`` 没有任何停止/指针字段，渐变无法用本服务撤销（见该函数 docstring）。
- ``GetSupportedEmotions.supported_emotions`` 的名称格式（是否带 ``048_`` 前缀）与全集：原样透传，不解析。
- ``SetSpeak.machine_language_name`` 的合法 wave 资源集合：设备安装内容，离线不可校验。
- 音量/亮度"已生效"无法从本服务确证：``VolumeControl`` 没有只查询标志，任何调用都会写音量。
"""

from __future__ import annotations

import base64
import binascii
import hashlib
import math
import uuid
from typing import Any, Dict, Mapping, Optional, Tuple

from ..errors import Code, Stage, VbotError

__all__ = [
    "speak",
    "set_volume",
    "play_emotion",
    "get_supported_emotions",
    "set_ear_light",
    "set_light_gradient",
    "display_images",
    "display_status",
    "light_status",
    # 任务描述里用过的旧名字（别名，指向同一实现）
    "emotion",
    "supported_emotions",
    "ear_light",
    "gradient",
]


# ---------------------------------------------------------------------------
# 路由常量（name / type / QoS / 超时都抄自 routes.json，注释写精确行号）
# ---------------------------------------------------------------------------

#: routes.json L1614-1648（``speech.set_speak``）：``aorta.key=/speech/set_speak``，
#: 但 ROS 侧 name 是 ``/set_speak``（L1627）、type ``function_msgs/srv/SetSpeak``（L1628），
#: ``service.timeout_ms``=5000（L1637），``max_request_bytes``=1048576（L1646）；
#: QoS reliable/volatile/keep_last/depth 4（L1629-1632）。
#: ``docs/interfaces/aorta-ros2.zh-CN.md`` L157 对照表同样是 ``/speech/set_speak`` ↔ ``/set_speak``。
#: 注意：设备上真正能调的是 ROS 名 ``/set_speak``，Aorta key 是 bridge 的映射源。
ROUTE_SET_SPEAK: Dict[str, Any] = {
    "name": "/set_speak",
    "type": "function_msgs/srv/SetSpeak",
    "aorta_key": "/speech/set_speak",
    "timeout_ms": 5000,
    "max_request_bytes": 1048576,
}

#: routes.json L1709-1743（``speech.volume_control``）：``/volume_control``、
#: ``speech_msgs/srv/VolumeControl``（L1722-1723），``service.timeout_ms``=5000（L1732），
#: ``max_request_bytes``=1048576（L1741），QoS reliable/volatile/keep_last/depth 4（L1724-1727）。
ROUTE_VOLUME_CONTROL: Dict[str, Any] = {
    "name": "/volume_control",
    "type": "speech_msgs/srv/VolumeControl",
    "aorta_key": "/volume_control",
    "timeout_ms": 5000,
    "max_request_bytes": 1048576,
}

#: routes.json L172-206（``display.play_emotion``）：``/display_node/play_emotion``、
#: ``peripheral_msgs/srv/PlayEmotion``（L185-186），``service.timeout_ms``=5000（L195），
#: ``max_request_bytes``=1048576（L204），QoS reliable/volatile/keep_last/depth 4（L187-190）。
ROUTE_PLAY_EMOTION: Dict[str, Any] = {
    "name": "/display_node/play_emotion",
    "type": "peripheral_msgs/srv/PlayEmotion",
    "aorta_key": "/display_node/play_emotion",
    "timeout_ms": 5000,
    "max_request_bytes": 1048576,
}

#: routes.json L136-170（``display.get_supported_emotions``）：``/display_node/get_supported_emotions``、
#: ``peripheral_msgs/srv/GetSupportedEmotions``（L149-150），``service.timeout_ms``=5000（L159），
#: catalog ``access_level`` = L1（只读查询）。
ROUTE_GET_SUPPORTED_EMOTIONS: Dict[str, Any] = {
    "name": "/display_node/get_supported_emotions",
    "type": "peripheral_msgs/srv/GetSupportedEmotions",
    "aorta_key": "/display_node/get_supported_emotions",
    "timeout_ms": 5000,
    "max_request_bytes": 1048576,
}

#: routes.json L231-265（``ear_light.control``）：``/light_node/control``、
#: ``peripheral_msgs/srv/LightControl``（L244-245），``service.timeout_ms``=5000（L254），
#: ``max_request_bytes``=1048576（L263），QoS reliable/volatile/keep_last/depth 4（L246-249）。
ROUTE_LIGHT_CONTROL: Dict[str, Any] = {
    "name": "/light_node/control",
    "type": "peripheral_msgs/srv/LightControl",
    "aorta_key": "/light_node/control",
    "timeout_ms": 5000,
    "max_request_bytes": 1048576,
}

#: routes.json L345-379（``ear_light.gradient``）：``/light_node/gradient``、
#: ``peripheral_msgs/srv/LightGradient``（L358-359），``service.timeout_ms``=5000（L368），
#: ``max_request_bytes``=1048576（L377），QoS reliable/volatile/keep_last/depth 4（L360-363）。
ROUTE_LIGHT_GRADIENT: Dict[str, Any] = {
    "name": "/light_node/gradient",
    "type": "peripheral_msgs/srv/LightGradient",
    "aorta_key": "/light_node/gradient",
    "timeout_ms": 5000,
    "max_request_bytes": 1048576,
}

#: routes.json L100-134（``display.display_imgs``）：``/display_node/display_imgs``、
#: ``peripheral_msgs/srv/DisplayImgs``（L113-114），``service.timeout_ms``=8000（L123，最大的一项），
#: ``max_request_bytes``=8388608（L132），QoS reliable/volatile/keep_last/depth 4（L115-118）。
ROUTE_DISPLAY_IMGS: Dict[str, Any] = {
    "name": "/display_node/display_imgs",
    "type": "peripheral_msgs/srv/DisplayImgs",
    "aorta_key": "/display_node/display_imgs",
    "timeout_ms": 8000,
    "max_request_bytes": 8388608,
}

#: routes.json L208-229（``display.status``）：订阅 ``/display_node/status``、
#: ``aorta_msgs/msg/DisplayStatus``（L220-221）；QoS reliable + transient_local、
#: keep_last、depth 1（L225-227）。catalog ``access_level`` = L1；
#: ``system-peripherals.zh-CN.md`` L19：``data`` 的表示按交付版本解析，不预设为图像或稳定 JSON。
ROUTE_DISPLAY_STATUS: Dict[str, Any] = {
    "name": "/display_node/status",
    "type": "aorta_msgs/msg/DisplayStatus",
    "qos": {"reliability": "reliable", "durability": "transient_local", "depth": 1},
    "timeout_ms": 3000,
}

#: routes.json L309-343（``ear_light.get_status``）：``/light_node/status``、
#: ``peripheral_msgs/srv/GetLightStatus``（L322-323），``service.timeout_ms``=5000（L332），
#: ``max_request_bytes``=1048576（L341），QoS reliable/volatile/keep_last/depth 4（L324-327）。
#: catalog ``access_level`` = L1。
ROUTE_LIGHT_STATUS: Dict[str, Any] = {
    "name": "/light_node/status",
    "type": "peripheral_msgs/srv/GetLightStatus",
    "aorta_key": "/light_node/status",
    "timeout_ms": 5000,
    "max_request_bytes": 1048576,
}


# ---------------------------------------------------------------------------
# 枚举常量（逐字来自 .srv 注释；resource id 与 EmotionMethod 是两套编号，别混）
# ---------------------------------------------------------------------------

#: SetSpeak.srv L3：``target_state`` 0=stop playing / 1=start playing。
SPEAK_TARGET_STOP = 0
SPEAK_TARGET_START = 1

#: SetSpeak.srv L4：``mode`` 0=MACHINE_LANGUAGE（播 wave 文件名）/ 1=HUMAN_VOICE（TTS 文本）。
SPEAK_MODE_MACHINE_LANGUAGE = 0
SPEAK_MODE_HUMAN_VOICE = 1
SPEAK_MODE_NAMES = {
    SPEAK_MODE_MACHINE_LANGUAGE: "MACHINE_LANGUAGE",
    SPEAK_MODE_HUMAN_VOICE: "HUMAN_VOICE",
}

#: PlayEmotion.srv L3：``target_state`` 0=OFF / 1=ON；OFF 会停止播放并恢复显示轮播
#: （``control-paths.zh-CN.md`` 直接 OFF 段落）。
EMOTION_TARGET_OFF = 0
EMOTION_TARGET_ON = 1

#: PlayEmotion.srv L7：``duration_ms`` -1 表示播完该序列后恢复默认表情。
EMOTION_DURATION_RESTORE_DEFAULT = -1

#: LightControl.srv L3：``target_state`` 0=off / 1=on。
LIGHT_TARGET_OFF = 0
LIGHT_TARGET_ON = 1

#: LightControl.srv L8-16 的 typed 枚举（基础模式）。
LIGHT_MODE_FIXED_COLOR = 0
LIGHT_MODE_GRADIENT = 1
LIGHT_MODE_BREATHING = 2
LIGHT_MODE_FLASHING = 3
LIGHT_MODE_CIRCLE_AND_FLASH = 4
LIGHT_MODE_PULSE = 5
#: LightControl.srv L8-16：自定义灯效 8..247（30 种配色 x 8 种效果），
#: 248=OTA_PROGRESS，249=CHARGING_PROGRESS（L18 的 mode 注释）。
LIGHT_MODE_CUSTOM_MIN = 8
LIGHT_MODE_CUSTOM_MAX = 247
LIGHT_MODE_OTA_PROGRESS = 248
LIGHT_MODE_CHARGING_PROGRESS = 249

LIGHT_MODE_NAMES = {
    LIGHT_MODE_FIXED_COLOR: "FIXEDCOLOR",
    LIGHT_MODE_GRADIENT: "GRADIENT",
    LIGHT_MODE_BREATHING: "BREATHING",
    LIGHT_MODE_FLASHING: "FLASHING",
    LIGHT_MODE_CIRCLE_AND_FLASH: "CIRCLEANDFLASH",
    LIGHT_MODE_PULSE: "PULSE",
    LIGHT_MODE_OTA_PROGRESS: "OTA_PROGRESS",
    LIGHT_MODE_CHARGING_PROGRESS: "CHARGING_PROGRESS",
}

#: DisplayImgs.srv L2 字段注释的硬件提示（"now only support 480 * 854 jpeg image"）：
#: 只用于告警，不拒绝 —— 注释是当前交付的实现限制，不是字段约束。
DISPLAY_IMAGE_HINT_SIZE = (480, 854)

#: uint16 上限（LightControl.srv L24 / LightGradient.srv L6 的 duration_ms 是 uint16）。
_UINT16_MAX = 65535
#: uint32 上限（DisplayImgs.srv L3 的 uint32[] duration_ms；Aorta 侧是 [uint]）。
_UINT32_MAX = 4294967295
#: int32 范围（PlayEmotion.srv L7 duration_ms 是 int32）。
_INT32_MIN = -2147483648
_INT32_MAX = 2147483647


# ---------------------------------------------------------------------------
# 本地错误与参数辅助
# ---------------------------------------------------------------------------


def _bad_request(message: str, hint: str = "") -> None:
    """本地参数/前置错误：``BAD_REQUEST`` + ``Stage.CAPABILITY``。

    任务要求能力参数错误统一落 ``Stage.CAPABILITY``：能力名和参数形状由能力登记表决定，
    失败发生在"能力被调用"这一层，而不是线上协议层；退出码仍是 12（``errors.EXIT_CODES``）。
    """
    raise VbotError(Code.BAD_REQUEST, message, stage=Stage.CAPABILITY, hint=hint)


def _protocol_error(message: str, hint: str = "") -> None:
    """响应形状/字段类型不符：``PROTOCOL_ERROR`` + ``Stage.PROTOCOL``，不做"看起来像"的兜底。"""
    raise VbotError(Code.PROTOCOL_ERROR, message, stage=Stage.PROTOCOL, hint=hint)


def _arguments(args: Any) -> Dict[str, Any]:
    """把能力参数规范成 dict；``None`` 视为空参数，其它非映射类型直接拒绝。"""
    if args is None:
        return {}
    if isinstance(args, Mapping):
        return dict(args)
    _bad_request("能力参数必须是对象：收到 %r" % (type(args).__name__,))


def _as_number(value: Any, *, key: str, where: str) -> Any:
    """把 JSON 数字/数字字符串规范成 int/float；bool、NaN、Inf、非数字字符串都拒绝。"""
    if isinstance(value, bool):
        _bad_request("%s.%s 必须是数字，收到布尔值 %r" % (where, key, value))
    if isinstance(value, (int, float)):
        if isinstance(value, float) and not math.isfinite(value):
            _bad_request("%s.%s 必须是有限数字，收到 %r" % (where, key, value))
        return value
    if isinstance(value, str) and value.strip():
        text = value.strip()
        try:
            return int(text)
        except ValueError:
            try:
                return float(text)
            except ValueError:
                pass
    _bad_request(
        "%s.%s 必须是数字，收到 %r" % (where, key, value),
        hint="JSON 里请传数字（例如 48、255、0.5），不要传布尔/对象/单位后缀。",
    )


def _int_arg(
    args: Mapping[str, Any],
    key: str,
    *,
    default: Optional[int] = None,
    low: Optional[int] = None,
    high: Optional[int] = None,
    where: str = "args",
    field: str = "",
) -> int:
    """读取一个有界整数参数；缺省用它自己的默认值，越界给明确范围与字段来源。"""
    label = field or key
    if key not in args or args[key] is None:
        if default is None:
            _bad_request(
                "缺少必填参数 %r" % (key,),
                hint="该参数对应 %s 字段，没有可推断的默认值。" % (label,),
            )
        return int(default)
    value = _as_number(args[key], key=key, where=where)
    if isinstance(value, float):
        if value != int(value):
            _bad_request(
                "%s.%s 必须是整数，收到 %r" % (where, key, value),
                hint="%s 是整数字段（%s）。" % (key, label),
            )
        value = int(value)
    if low is not None and value < low:
        _bad_request(
            "%s.%s 超出范围：%r < %d（%s）" % (where, key, value, low, label),
            hint="允许范围 [%s, %s]。" % (low, "inf" if high is None else high),
        )
    if high is not None and value > high:
        _bad_request(
            "%s.%s 超出范围：%r > %d（%s）" % (where, key, value, high, label),
            hint="允许范围 [%s, %s]。" % ("-inf" if low is None else low, high),
        )
    return int(value)


def _float_arg(
    args: Mapping[str, Any],
    key: str,
    *,
    default: Optional[float] = None,
    low: Optional[float] = None,
    high: Optional[float] = None,
    where: str = "args",
    field: str = "",
) -> float:
    """读取一个有界浮点参数（JSON 数字），拒绝 NaN/Inf。"""
    label = field or key
    if key not in args or args[key] is None:
        if default is None:
            _bad_request(
                "缺少必填参数 %r" % (key,),
                hint="该参数对应 %s 字段，没有可推断的默认值。" % (label,),
            )
        return float(default)
    value = float(_as_number(args[key], key=key, where=where))
    if not math.isfinite(value):
        _bad_request("%s.%s 必须是有限数字，收到 %r" % (where, key, value))
    if low is not None and value < low:
        _bad_request(
            "%s.%s 超出范围：%r < %r（%s）" % (where, key, value, low, label),
            hint="允许范围 [%s, %s]。" % (low, "inf" if high is None else high),
        )
    if high is not None and value > high:
        _bad_request(
            "%s.%s 超出范围：%r > %r（%s）" % (where, key, value, high, label),
            hint="允许范围 [%s, %s]。" % ("-inf" if low is None else low, high),
        )
    return value


def _bool_arg(
    args: Mapping[str, Any],
    key: str,
    *,
    default: Optional[bool] = None,
    where: str = "args",
) -> bool:
    """读取布尔参数：接受 bool 与 0/1，其余类型/取值拒绝（不做 "false" 字符串臆测以外的猜测）。"""
    if key not in args or args[key] is None:
        if default is None:
            _bad_request("缺少必填参数 %r" % (key,))
        return bool(default)
    value = args[key]
    if isinstance(value, bool):
        return value
    if isinstance(value, int) and value in (0, 1):
        return bool(value)
    if isinstance(value, str) and value.strip().lower() in ("true", "false", "1", "0", "yes", "no"):
        return value.strip().lower() in ("true", "1", "yes")
    _bad_request("%s.%s 必须是布尔值，收到 %r" % (where, key, value))


def _text_arg(
    args: Mapping[str, Any],
    key: str,
    *,
    default: Optional[str] = None,
    allow_empty: bool = False,
    max_chars: int = 4096,
    where: str = "args",
    field: str = "",
) -> str:
    """读取字符串参数：拒绝控制字符（保留制表/换行，TTS 文本需要）、限制长度。"""
    label = field or key
    if key not in args or args[key] is None:
        if default is None:
            _bad_request(
                "缺少必填参数 %r" % (key,),
                hint="该参数对应 %s 字段。" % (label,),
            )
        return default
    value = args[key]
    if not isinstance(value, str):
        _bad_request("%s.%s 必须是字符串，收到 %r" % (where, key, type(value).__name__))
    text = value
    if not allow_empty and not text.strip():
        _bad_request("%s.%s 不能为空字符串（%s）" % (where, key, label))
    for char in text:
        if char in ("\t", "\n", "\r"):
            continue
        if ord(char) < 0x20 or ord(char) == 0x7F:
            _bad_request(
                "%s.%s 含有控制字符 %r，无法作为 %s 下发" % (where, key, char, label),
                hint="去掉不可见控制字符（NUL 等）后重试。",
            )
    if len(text) > max_chars:
        _bad_request(
            "%s.%s 过长：%d > %d 字符" % (where, key, len(text), max_chars),
            hint="超出长度的文本请自行分段，不要期望设备截断。",
        )
    return text


def _req_id(args: Mapping[str, Any], prefix: str) -> str:
    """请求 ID：能力参数可覆盖，缺省按前缀 + uuid4 生成；只允许 1-128 个可打印非空白字符。"""
    value = args.get("req_id")
    if value is None:
        return "%s-%s" % (prefix, uuid.uuid4().hex)
    if not isinstance(value, str) or not value:
        _bad_request("req_id 必须是非空字符串：收到 %r" % (value,))
    if len(value) > 128:
        _bad_request("req_id 过长：%d > 128 字符" % (len(value),))
    if any(char.isspace() or not char.isprintable() for char in value):
        _bad_request("req_id 只能包含可打印非空白字符：收到 %r" % (value,))
    return value


def _resolve_timeout(
    args: Mapping[str, Any],
    route: Dict[str, Any],
    *,
    route_line: str,
    field: str = "service_timeout_ms",
) -> Tuple[float, Dict[str, Any]]:
    """解析本次调用超时（秒），并给出依据，供调用方判断"结果未知"的边界在哪。

    顺序：能力参数 ``service_timeout_ms`` → 兼容别名 ``timeout_ms`` → ``routes.json``
    里该服务的 ``service.timeout_ms``（默认值，行号写在返回值 ``timeout_source`` 里）。
    ``ros.call`` 的超时以秒传递，本模块要求毫秒参数能被 1000 整除，避免 4.5s 这种歧义。
    """
    for key in (field, "timeout_ms"):
        if key in args and args[key] is not None:
            ms = _int_arg(args, key, low=100, high=60000, where="args")
            if ms % 1000:
                _bad_request(
                    "%s 必须是 1000 的整数倍（毫秒）：%d" % (key, ms),
                    hint="ros.call 的超时单位是秒，例如 5000 或 8000。",
                )
            return ms / 1000.0, {
                "timeout_ms": ms,
                "timeout_source": "args.%s" % (key,),
            }
    default_ms = int(route["timeout_ms"])
    return default_ms / 1000.0, {
        "timeout_ms": default_ms,
        "timeout_source": "routes.json%s service.timeout_ms" % (route_line,),
    }


def _call(
    ros: Any,
    route: Dict[str, Any],
    fields: Dict[str, Any],
    timeout: float,
    *,
    route_line: str,
) -> Dict[str, Any]:
    """调用服务并把响应规范成 dict；超时保持"结果未知"语义，不吞不改错误码。

    只有"没有响应"才可能是结果未知。``ros.RclpyBackend`` 对未发出的请求给的是
    "服务 ... 不可达"（请求没发出，结果已知为未执行），这类文案不追加"结果未知"。
    """
    try:
        response = ros.call(route["name"], route["type"], fields, timeout)
    except VbotError as exc:
        message = exc.message if isinstance(exc.message, str) else str(exc.message)
        if (
            exc.code in (Code.AGENT_TIMEOUT, Code.SERVICE_TIMEOUT)
            and "结果未知" not in message
            and "不可达" not in message
        ):
            raise VbotError(
                exc.code,
                "%s；结果未知，不要假定操作未执行，先读状态（display_status / light_status）再决定"
                % (message,),
                stage=exc.stage,
                hint=exc.hint or "requests may be retried only after confirming device state.",
                retryable=exc.retryable,
                detail=exc.detail,
            ) from exc
        raise
    if not isinstance(response, Mapping):
        _protocol_error(
            "服务 %s 返回 %r，不是字典；无法判断是否受理（routes.json%s）"
            % (route["name"], type(response).__name__, route_line,)
        )
    return dict(response)


def _accepted(
    response: Mapping[str, Any],
    *,
    route_name: str,
    has_error_code: bool,
) -> Dict[str, Any]:
    """校验服务响应的 ``success``/``error_code``，返回可回传的证据摘要。

    ``success=True`` 只表示受理；``error_code`` 非 0 表示业务拒绝（不重试）。缺字段或类型不符
    是协议问题，不能当成成功，也不能当成"设备拒绝"。
    """
    if "success" not in response:
        _protocol_error(
            "%s 的响应缺少 success 字段（%r），无法判断是否受理" % (route_name, sorted(response))
        )
    success = response.get("success")
    if not isinstance(success, bool):
        _protocol_error("%s 的 success 不是布尔值：%r" % (route_name, success))
    error_code: Optional[int] = None
    if has_error_code:
        if "error_code" not in response:
            _protocol_error("%s 的响应缺少 error_code 字段（%r）" % (route_name, sorted(response)))
        raw = response.get("error_code")
        if isinstance(raw, bool) or not isinstance(raw, int):
            _protocol_error("%s 的 error_code 不是整数：%r" % (route_name, raw))
        error_code = raw
    message = response.get("message")
    if message is not None and not isinstance(message, str):
        message = str(message)
    detail = {
        "success": success,
        "error_code": error_code,
        "message": message,
        "service_response_keys": sorted(str(key) for key in response),
    }
    if success is not True or (has_error_code and error_code != 0):
        raise VbotError(
            Code.SERVICE_REJECTED,
            "%s 未受理：success=%r error_code=%r message=%r"
            % (route_name, success, error_code, message),
            stage=Stage.SERVICE_CALL,
            hint="服务已应答但不接受该请求；按上游文档核对参数与设备当前状态，不自动重试。",
            retryable=False,
            detail=detail,
        )
    return detail


def _mode_value(
    args: Mapping[str, Any],
    key: str,
    *,
    names: Mapping[int, str],
    default: Optional[int],
    allow_custom_range: Optional[Tuple[int, int]] = None,
    custom_label: str = "",
    where: str = "args",
) -> Tuple[int, Optional[str]]:
    """把 ``mode`` 解析成 0-255 的整数：接受数字，也接受 .srv 里的枚举名（大小写不敏感）。"""
    if key not in args or args[key] is None:
        if default is None:
            _bad_request(
                "缺少必填参数 %r" % (key,),
                hint="可选值：%s。" % (", ".join("%d=%s" % (k, v) for k, v in sorted(names.items())),),
            )
        return int(default), names.get(int(default))
    value = args[key]
    if isinstance(value, bool):
        _bad_request("%s.%s 不接受布尔值 %r" % (where, key, value))
    if isinstance(value, str) and not value.strip().lstrip("-").isdigit():
        token = value.strip().upper().replace("-", "_").replace(" ", "_")
        for number, name in names.items():
            if name == token:
                return number, name
        _bad_request(
            "%s.%s 不认识 %r" % (where, key, value),
            hint="可用枚举名：%s；也可直接传数字。"
            % (", ".join(sorted(names.values())),),
        )
    number = _int_arg(args, key, low=0, high=255, where=where)
    name = names.get(number)
    if (
        name is None
        and allow_custom_range is not None
        and allow_custom_range[0] <= number <= allow_custom_range[1]
    ):
        name = custom_label or "CUSTOM"
    return number, name


def _decode_payload(value: Any, *, key: str) -> bytes:
    """把图像载荷规范成原始字节：``bytes``/``bytearray``/``memoryview``、
    base64/base64url 字符串、``data:`` URI、``{"bytes_b64": ...}``/``{"base64": ...}``。

    不接受本地文件路径：本模块不做文件 IO，避免把路径当载荷悄悄读盘。
    """
    if isinstance(value, (bytes, bytearray, memoryview)):
        payload = bytes(value)
    elif isinstance(value, str):
        payload = _b64decode(value, key=key)
    elif isinstance(value, Mapping):
        raw = None
        for alias in ("bytes_b64", "base64", "data_b64"):
            if alias in value and value[alias] is not None:
                raw = value[alias]
                break
        if raw is None:
            _bad_request(
                "%s 是对象但缺少 bytes_b64/base64 字段：%r" % (key, sorted(value)),
                hint="传原始 bytes、base64 字符串，或 {\"bytes_b64\": \"...\"}。",
            )
        if not isinstance(raw, str):
            _bad_request("%s.bytes_b64 必须是 base64 字符串" % (key,))
        payload = _b64decode(raw, key=key)
    else:
        _bad_request(
            "%s 必须是 bytes 或 base64 字符串，收到 %r" % (key, type(value).__name__),
            hint="传原始 bytes、base64 字符串，或 {\"bytes_b64\": \"...\"}；不支持本地文件路径。",
        )
    if not payload:
        _bad_request("%s 解码后为空，无法作为显示图像载荷" % (key,))
    return payload


def _b64decode(text: str, *, key: str) -> bytes:
    """宽松但诚实的内联 base64 解码：接受 ``data:`` 前缀、URL-safe 字母表与缺省 padding。"""
    body = text.strip()
    if body.startswith("data:"):
        parts = body.split(",", 1)
        if len(parts) != 2:
            _bad_request("%s 的 data URI 缺少 ','" % (key,))
        body = parts[1]
    body = "".join(body.split())
    if not body:
        _bad_request("%s 是空 base64 字符串" % (key,))
    body = body.replace("-", "+").replace("_", "/")
    padding = (-len(body)) % 4
    try:
        return base64.b64decode(body + "=" * padding)
    except (binascii.Error, ValueError) as exc:
        _bad_request(
            "%s 不是合法 base64：%s" % (key, exc),
            hint="确认没有截断或混入非 base64 字符（例如 JSON 里的换行/前缀）。",
        )
    return b""  # pragma: no cover - _bad_request 必抛


def _check_bytes_budget(
    total_bytes: int,
    *,
    cap: int,
    route: Dict[str, Any],
    route_line: str,
    payload_label: str,
) -> None:
    """按 routes.json 的 ``max_request_bytes`` 预检载荷大小，避免把必然被拒的巨型请求送上线。"""
    if total_bytes > cap:
        _bad_request(
            "%s 共 %d 字节，超过 %s 的 max_request_bytes=%d（routes.json%s）"
            % (payload_label, total_bytes, route["name"], cap, route_line),
            hint="减少内容/图片数量后重试；这是设备端 bridge 的请求上限，不是可调参数。",
        )


def _sha256(payload: bytes) -> str:
    """载荷摘要：回传证据用，避免把整块图像字节再抄一遍进协议帧。"""
    return hashlib.sha256(payload).hexdigest()


def _exact_keys(args: Mapping[str, Any], allowed: Tuple[str, ...]) -> None:
    """拒绝未登记的参数名：拼错字段时立即失败，而不是被静默忽略后"看起来成功"。"""
    unknown = sorted(key for key in args if key not in allowed)
    if unknown:
        _bad_request(
            "未知参数：%s" % (", ".join(unknown),),
            hint="本能力接受的参数：%s。" % (", ".join(sorted(allowed)),),
        )


# ---------------------------------------------------------------------------
# 语音：播报 / 音量
# ---------------------------------------------------------------------------


def speak(ros: Any, args: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """语音播报（TTS 文本或设备已安装的 wave 文件名），对应 ``audio.speak`` / L2。

    依据：``SetSpeak.srv``（request ``target_state``/``mode``/``req_id``/``pre_check``/
    ``machine_language_name``/``human_language_text``；response ``success``/``error_code``/
    ``message``）+ ``routes.json`` L1614-1648；``audio.zh-CN.md`` L111-112 明确"仅需播报文字时，
    优先使用 /speech/set_speak，无需自行生成 PCM"。

    参数（``args``，全部可选除 ``text``/``wave`` 二者之一）:

    - ``text``: HUMAN_VOICE 播报文本（别名 ``human_language_text``）。只在该 mode 下发。
    - ``wave``: MACHINE_LANGUAGE 的 wave 文件名（别名 ``machine_language_name``）。
      这是设备上的资源名，不是本地路径；本模块不拼路径也不校验资源是否存在。
    - ``mode``: ``0``/``"MACHINE_LANGUAGE"`` 或 ``1``/``"HUMAN_VOICE"``；省略时按提供了
      ``wave`` 还是 ``text`` 推断（两者都提供或都没提供都报错，不猜）。
    - ``target_state``: 默认 1（开始播放）；显式 ``0`` 表示停止播放（此时 mode 仍需下发，
      没有文本/wave 时按 ``MACHINE_LANGUAGE`` 填充）。
    - ``pre_check``: 默认 False（``control-paths.zh-CN.md``：播放时为 false）。
      "pre_check 成功不证明表情存在或已显示"同样适用于播报：它不能证明扬声器能发声。
    - ``req_id``: 可选，缺省生成；设备可能用它做去重/追踪（语义未在 srv 注释中给出=未确认）。
    - ``service_timeout_ms`` / ``timeout_ms``: 覆盖 ``service.timeout_ms``（默认 5000）。

    返回：``action``/``completion``（恒为 ``commanded_only``：服务受理不代表扬声器播完，
    结束语义需语音事件流，本模块未订阅）/``req_id``/``mode``/``mode_name``/``target_state``/
    ``text_preview``/``text_chars``/``wave``/``pre_check``/``service``/``timeout_ms``/
    ``timeout_source``/``note``。

    超时：``AGENT_TIMEOUT``，文案含"结果未知"——请求可能已在设备上开始播报，先查状态再决定。
    """
    parameters = _arguments(args)
    allowed = (
        "text",
        "human_language_text",
        "wave",
        "machine_language_name",
        "mode",
        "target_state",
        "pre_check",
        "req_id",
        "service_timeout_ms",
        "timeout_ms",
    )
    _exact_keys(parameters, allowed)

    text = _alias(parameters, "text", "human_language_text")
    wave = _alias(parameters, "wave", "machine_language_name")

    target_state = _int_arg(
        parameters,
        "target_state",
        default=SPEAK_TARGET_START,
        low=SPEAK_TARGET_STOP,
        high=SPEAK_TARGET_START,
        field="SetSpeak.srv L3 target_state (0=stop, 1=start)",
    )

    if parameters.get("mode") is None:
        if text is not None and (wave is None or wave == ""):
            mode = SPEAK_MODE_HUMAN_VOICE
        elif wave is not None and (text is None or text == ""):
            mode = SPEAK_MODE_MACHINE_LANGUAGE
        elif target_state == SPEAK_TARGET_STOP:
            # 停止播放不需要选资源：mode 仍需下发（uint8 无默认），按 0 填充。
            mode = SPEAK_MODE_MACHINE_LANGUAGE
        else:
            _bad_request(
                "缺少 mode，且无法从 text/wave 推断：text=%r wave=%r" % (text, wave),
                hint="传 text（HUMAN_VOICE TTS）或 wave（MACHINE_LANGUAGE 文件名）之一，"
                "或显式传 mode=0/1。",
            )
    else:
        mode, _ = _mode_value(
            parameters, "mode", names=SPEAK_MODE_NAMES, default=SPEAK_MODE_MACHINE_LANGUAGE
        )

    pre_check = _bool_arg(parameters, "pre_check", default=False)
    req_id = _req_id(parameters, "speak")

    text_value = ""
    wave_value = ""
    if mode == SPEAK_MODE_HUMAN_VOICE:
        if text is None or text == "":
            _bad_request(
                "mode=HUMAN_VOICE 需要 text",
                hint="human_language_text 是唯一被消费的文本字段；wave 在该 mode 下不生效。",
            )
        text_value = _text_arg(
            {"text": text}, "text", max_chars=20000, field="SetSpeak.srv L13 human_language_text"
        )
    else:
        if wave is None or wave == "":
            if target_state == SPEAK_TARGET_STOP:
                wave_value = ""
            else:
                _bad_request(
                    "mode=MACHINE_LANGUAGE 需要 wave（设备上已安装的 wave 文件名）",
                    hint="machine_language_name 是文件名而非文本；要播文字请用 mode=HUMAN_VOICE。",
                )
        else:
            wave_value = _text_arg(
                {"wave": wave},
                "wave",
                max_chars=255,
                field="SetSpeak.srv L12 machine_language_name",
            )

    payload_bytes = len(text_value.encode("utf-8")) + len(wave_value.encode("utf-8"))
    _check_bytes_budget(
        payload_bytes,
        cap=int(ROUTE_SET_SPEAK["max_request_bytes"]),
        route=ROUTE_SET_SPEAK,
        route_line=" L1646",
        payload_label="set_speak 文本/wave",
    )

    timeout, timeout_info = _resolve_timeout(parameters, ROUTE_SET_SPEAK, route_line=" L1637")
    fields = {
        "target_state": target_state,
        "mode": mode,
        "req_id": req_id,
        "pre_check": pre_check,
        "machine_language_name": wave_value,
        "human_language_text": text_value,
    }
    response = _call(ros, ROUTE_SET_SPEAK, fields, timeout, route_line=" L1614-1648")
    service = _accepted(response, route_name=ROUTE_SET_SPEAK["name"], has_error_code=True)

    note = (
        "服务受理只表示请求已下发，不代表扬声器已播完；播报结束语义要配合设备语音事件，"
        "本模块未订阅该流。pre_check=true 的作用边界在 srv 里没有说明（未确认）。"
    )
    if target_state == SPEAK_TARGET_STOP:
        note = "已请求停止播放（target_state=0）；是否真的停止需现场确认。"

    result: Dict[str, Any] = {
        "action": "speak",
        "accepted": True,
        "completion": "commanded_only",
        "req_id": req_id,
        "mode": mode,
        "mode_name": SPEAK_MODE_NAMES.get(mode),
        "target_state": target_state,
        "pre_check": pre_check,
        "wave": wave_value or None,
        "text_chars": len(text_value),
        "text_preview": _preview(text_value),
        "payload_bytes": payload_bytes,
        "service": service,
        "note": note,
    }
    result.update(timeout_info)
    return result


def set_volume(ros: Any, args: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """设置（并回读）设备音量，对应 ``audio.volume`` / L2。

    依据：``VolumeControl.srv``（request ``app_name``/``volume``；response ``success``/
    ``message``/``current_volume``）+ ``routes.json`` L1709-1743。

    重要：**该服务没有"只查询"标志**，每次调用都会写音量，因此 ``volume`` 必填；
    只想观察音量时不要调用本能力（它会改变设备状态）。

    参数:

    - ``volume``（必填）: 0-100 整数（``0`` 静音、``100`` 最大）。``0`` 是合法值。
    - ``app_name``: 可选，默认 ``"vbotkit"``；设备用它标识音量设置来源。
    - ``service_timeout_ms`` / ``timeout_ms``: 覆盖默认 5000。

    返回：``volume_requested``/``current_volume``/``current_volume_source``/
    ``readback_matches``/``app_name``/``completion``/``service``/``timeout_ms``/``timeout_source``/``note``。

    回读：设备返回 ``current_volume`` 时以它为准（``completion=completed_signal``，但仍只是
    "服务报告的值"）；响应缺该字段时不伪造读数，``current_volume`` 退回请求值并标
    ``current_volume_source=requested_value_fallback``，``completion=commanded_only``，同时给 warning。
    """
    parameters = _arguments(args)
    _exact_keys(
        parameters,
        ("volume", "app_name", "service_timeout_ms", "timeout_ms"),
    )
    volume = _int_arg(
        parameters,
        "volume",
        low=0,
        high=100,
        field="VolumeControl.srv L7 volume (0-100, 0=mute)",
    )
    app_name = _text_arg(
        parameters,
        "app_name",
        default="vbotkit",
        max_chars=64,
        field="VolumeControl.srv L6 app_name",
    )
    timeout, timeout_info = _resolve_timeout(parameters, ROUTE_VOLUME_CONTROL, route_line=" L1732")
    fields = {"app_name": app_name, "volume": volume}
    response = _call(ros, ROUTE_VOLUME_CONTROL, fields, timeout, route_line=" L1709-1743")
    service = _accepted(
        response, route_name=ROUTE_VOLUME_CONTROL["name"], has_error_code=False
    )

    warnings = []
    current: Optional[int] = None
    source = "response.current_volume"
    raw_current = response.get("current_volume")
    if raw_current is None:
        source = "requested_value_fallback"
        current = volume
        warnings.append(
            "响应没有 current_volume 字段，current_volume 是请求值回填，不是设备回读读数（真值未知）。"
        )
    elif isinstance(raw_current, bool) or not isinstance(raw_current, int):
        _protocol_error(
            "VolumeControl 的 current_volume 不是整数：%r" % (raw_current,)
        )
    elif raw_current < 0 or raw_current > 100:
        warnings.append(
            "设备回读 current_volume=%r 不在文档 0-100 范围内（catalog 也标了 unit_unresolved），"
            "按设备原值透传，不做修正。" % (raw_current,)
        )
        current = raw_current
    else:
        current = raw_current

    applied = current is not None and source.startswith("response.")
    if applied and current != volume:
        warnings.append(
            "回读音量 %r 与请求 %r 不一致：设备可能对音量做了归一/限幅，或设置未生效（未确认）。"
            % (current, volume)
        )
    readback_matches = bool(applied and current == volume)
    completion = "completed_signal" if readback_matches else "commanded_only"

    result: Dict[str, Any] = {
        "action": "set_volume",
        "accepted": True,
        "completion": completion,
        "volume_requested": volume,
        "current_volume": current,
        "current_volume_source": source,
        "readback_matches": readback_matches,
        "app_name": app_name,
        "service": service,
        "warnings": warnings,
        "note": (
            "/volume_control 没有只查询标志，本次调用已写入音量；"
            "current_volume 只是服务报告值，不代表扬声器实际输出声压。"
        ),
    }
    result.update(timeout_info)
    return result


def _alias(parameters: Mapping[str, Any], primary: str, alias: str) -> Any:
    """读取字段的别名对；两个都给了且值不同就拒绝，避免"看起来成功但发的是另一个值"。"""
    left = parameters.get(primary)
    right = parameters.get(alias)
    if left is not None and right is not None and left != right:
        _bad_request(
            "%s 与 %s 同时给了不同值：%r != %r" % (primary, alias, left, right),
            hint="两个键是同一字段的别名，只传一个。",
        )
    return left if left is not None else right


def _preview(text: str, *, limit: int = 80) -> Optional[str]:
    """把文本截成可回传的预览，避免协议帧被整段文本撑大；空文本给 None。"""
    if not text:
        return None
    if len(text) <= limit:
        return text
    return text[:limit] + "…"


# ---------------------------------------------------------------------------
# 屏幕：表情 / 支持的表情 / 图片 / 显示状态
# ---------------------------------------------------------------------------


def play_emotion(ros: Any, args: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """播放表情（显示资源，不是 EmotionMethod 数值），对应 ``system.emotion`` / L2。

    依据：``PlayEmotion.srv``（request ``target_state``/``req_id``/``pre_check``/``mode``/
    ``duration_ms``；response ``success``/``message``/``error_code``）+ ``routes.json`` L172-206；
    ``control-paths.zh-CN.md``：直接服务的 ``mode`` 是**资源 ID**（``048_say_hi`` → 48，
    ``000_blink_once`` → 0），``SAY_HI`` 枚举值 32 与资源 48 不是一回事。

    参数:

    - ``mode``: 表情资源 ID，0-255。``target_state=1`` 时必填（srv 没有默认值，不猜）；
      ``target_state=0``（关闭）时缺省按 0 填充（该值在 OFF 下不参与选择）。
    - ``target_state``: 默认 1（ON）；0=OFF 停止播放并恢复显示轮播。
    - ``duration_ms``: int32，默认 -1（``PlayEmotion.srv`` L7：播完该序列就恢复默认表情）。
      ``0`` 的含义 srv 未注释（未确认），显式传入时原样下发。
    - ``pre_check``: 默认 False。
    - ``req_id``: 可选，缺省生成。
    - ``service_timeout_ms`` / ``timeout_ms``: 覆盖默认 5000。

    返回：``mode``/``target_state``/``duration_ms``/``req_id``/``pre_check``/``service``/
    ``completion``（恒为 ``commanded_only``）/``timeout_ms``/``timeout_source``/``note``。

    注意：成功只表示开始播放；结束/恢复默认显示要看 ``display_status`` 或现场观察，
    ``pre_check`` 成功也不证明资源存在。
    """
    parameters = _arguments(args)
    _exact_keys(
        parameters,
        (
            "mode",
            "duration_ms",
            "target_state",
            "pre_check",
            "req_id",
            "service_timeout_ms",
            "timeout_ms",
        ),
    )
    target_state = _int_arg(
        parameters,
        "target_state",
        default=EMOTION_TARGET_ON,
        low=EMOTION_TARGET_OFF,
        high=EMOTION_TARGET_ON,
        field="PlayEmotion.srv L3 target_state (0=OFF, 1=ON)",
    )
    if "mode" not in parameters or parameters.get("mode") is None:
        if target_state == EMOTION_TARGET_ON:
            _bad_request(
                "target_state=1 需要 mode（表情资源 ID，0-255）",
                hint="资源 ID 不是 EmotionMethod 枚举值，例如 048_say_hi 的资源 ID 是 48；"
                "先用 get_supported_emotions 看设备实际安装的资源。",
            )
        mode = 0
    else:
        mode = _int_arg(
            parameters,
            "mode",
            low=0,
            high=255,
            field="PlayEmotion.srv L6 mode (uint8 显示资源 ID 0-255)",
        )
    duration_ms = _int_arg(
        parameters,
        "duration_ms",
        default=EMOTION_DURATION_RESTORE_DEFAULT,
        low=_INT32_MIN,
        high=_INT32_MAX,
        field="PlayEmotion.srv L7 duration_ms (int32, -1=restore default)",
    )
    if duration_ms < -1:
        _bad_request(
            "duration_ms=%d 未定义：srv 只说明了 -1（播完恢复默认表情）" % (duration_ms,),
            hint="要无限/保持语义请传 0 或正值（0 的含义在 srv 里未注释=未确认），不要传其它负数。",
        )
    pre_check = _bool_arg(parameters, "pre_check", default=False)
    req_id = _req_id(parameters, "emotion")

    timeout, timeout_info = _resolve_timeout(parameters, ROUTE_PLAY_EMOTION, route_line=" L195")
    fields = {
        "target_state": target_state,
        "req_id": req_id,
        "pre_check": pre_check,
        "mode": mode,
        "duration_ms": duration_ms,
    }
    response = _call(ros, ROUTE_PLAY_EMOTION, fields, timeout, route_line=" L172-206")
    service = _accepted(response, route_name=ROUTE_PLAY_EMOTION["name"], has_error_code=True)

    note = (
        "mode 是显示资源 ID（例如 048_say_hi → 48），不是 EmotionMethod 枚举值；"
        "受理只代表开始播放，不是播放完成。若 RCP/其他程序正占用屏幕，不要与本调用混用（单写者）。"
    )
    if target_state == EMOTION_TARGET_OFF:
        note = "已请求 OFF：停止播放并恢复显示轮播；是否恢复需看 display_status 或现场确认。"
    elif duration_ms < 0:
        note += " duration_ms=-1：请求播完序列后恢复默认显示。"

    result: Dict[str, Any] = {
        "action": "play_emotion",
        "accepted": True,
        "completion": "commanded_only",
        "mode": mode,
        "target_state": target_state,
        "duration_ms": duration_ms,
        "req_id": req_id,
        "pre_check": pre_check,
        "service": service,
        "note": note,
    }
    result.update(timeout_info)
    return result


def get_supported_emotions(ros: Any, args: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """查询设备当前安装的可用表情/显示资源，对应只读能力（catalog ``access_level`` = L1）。

    依据：``GetSupportedEmotions.srv``（request 空；response ``success``/``message``/
    ``supported_emotions`` string[]）+ ``routes.json`` L136-170。

    参数：仅 ``service_timeout_ms`` / ``timeout_ms``（覆盖默认 5000）。

    返回：``count``/``emotions``（设备原样顺序，不做排序或去重）/``completion=
    observation_only``/``service``/``timeout_ms``/``timeout_source``/``note``。

    未确认：名称格式（是否带 ``048_`` 前缀）与全集；本模块原样透传，不解析成资源 ID，
    也不与 ``EmotionMethod`` 枚举做映射。
    """
    parameters = _arguments(args)
    _exact_keys(parameters, ("service_timeout_ms", "timeout_ms"))
    timeout, timeout_info = _resolve_timeout(
        parameters, ROUTE_GET_SUPPORTED_EMOTIONS, route_line=" L159"
    )
    response = _call(
        ros, ROUTE_GET_SUPPORTED_EMOTIONS, {}, timeout, route_line=" L136-170"
    )
    service = _accepted(
        response, route_name=ROUTE_GET_SUPPORTED_EMOTIONS["name"], has_error_code=False
    )

    raw = response.get("supported_emotions")
    if raw is None:
        _protocol_error(
            "GetSupportedEmotions 的响应缺少 supported_emotions 字段（%r）"
            % (sorted(response),)
        )
    if isinstance(raw, (str, bytes)) or not isinstance(raw, (list, tuple)):
        _protocol_error(
            "supported_emotions 必须是字符串数组：收到 %r" % (type(raw).__name__,)
        )
    emotions = []
    for item in raw:
        if not isinstance(item, str):
            _protocol_error(
                "supported_emotions 里出现非字符串元素：%r" % (item,)
            )
        emotions.append(item)

    result: Dict[str, Any] = {
        "action": "get_supported_emotions",
        "completion": "observation_only",
        "count": len(emotions),
        "emotions": emotions,
        "service": service,
        "note": (
            "只反映本次查询时刻设备报告的显示资源，不等于每个资源都能稳定播放；"
            "空列表表示设备未报告任何资源（不解释为设备不支持表情）。"
        ),
    }
    result.update(timeout_info)
    return result


def display_images(ros: Any, args: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """在屏幕显示图片（JPEG），对应 ``system.display_images`` 类能力 / L2。

    依据：``DisplayImgs.srv``（request ``peripheral_msgs/ShowImg[] images``、``uint32[]
    duration_ms``；response ``success``/``message``）+ ``routes.json`` L100-134；
    ``ShowImg.msg``：``width uint32``/``height uint32``/``data uint8[]``/``encoding string``；
    ``DisplayImgs.srv`` L2 注释："now only support 480 * 854 jpeg image"。

    参数:

    - ``images``（必填）: 1 个或多个图像对象，每个 ``{"width","height","data","encoding"}``；
      ``data`` 接受原始字节 / base64 字符串 / ``{"bytes_b64": ...}``；``encoding`` 默认 ``"jpeg"``。
    - ``duration_ms``: 可选并行数组（每个图像一个 uint32）。srv 没有说明缺省/配对语义（未确认）：
      提供时必须与 images 等长，否则本地拒绝；不提供时发送空数组，不虚构时长。
    - ``service_timeout_ms`` / ``timeout_ms``: 覆盖默认 8000（该服务是所有外设里超时最大的）。

    预检（不代替设备校验）：宽高 1-65535、载荷非空、总量不超过 ``max_request_bytes``=8388608
    （L132）；不是 ``(480, 854)`` 或载荷不是 JPEG 时只给 ``warnings``，不拒绝——注释描述的是
    当前交付实现限制，硬拒绝可能挡住后续固件版本。

    返回：``count``/``total_bytes``/``images``（每项 ``width``/``height``/``encoding``/``bytes``/
    ``sha256``/``jpeg_magic``）/``duration_ms``/``warnings``/``service``/``completion=
    commanded_only``/``timeout_ms``/``timeout_source``/``note``。

    未确认：``ShowImg.data`` 直接赋 ``bytes`` 是否被 rclpy 接受（本机无 rclpy）；
    若设备端报类型错误，调用侧可传 ``list(data)``。
    """
    parameters = _arguments(args)
    _exact_keys(parameters, ("images", "duration_ms", "service_timeout_ms", "timeout_ms"))
    raw_images = parameters.get("images")
    if raw_images is None:
        _bad_request(
            "缺少必填参数 'images'",
            hint='传 [{"width":480,"height":854,"data":<bytes|base64>}]，最多不超过 8MB 请求上限。',
        )
    if not isinstance(raw_images, (list, tuple)) or not raw_images:
        _bad_request(
            "images 必须是非空数组：收到 %r" % (type(raw_images).__name__,),
            hint="至少一帧图像；空数组无法表达显示意图。",
        )

    warnings = []
    images = []
    total = 0
    for index, raw in enumerate(raw_images):
        where = "images[%d]" % (index,)
        if not isinstance(raw, Mapping):
            _bad_request("%s 必须是对象，收到 %r" % (where, type(raw).__name__))
        # 图像对象只接受 ShowImg.msg 的四个字段：拼错（例如 encoidng）必须报错，
        # 否则会被静默回落到默认 encoding/jpeg，形成"看起来成功"的错误请求。
        _exact_keys(raw, ("width", "height", "data", "encoding"))
        width = _int_arg(
            raw,
            "width",
            low=1,
            high=65535,
            where=where,
            field="ShowImg.msg width (uint32，本模块按 1-65535 预检)",
        )
        height = _int_arg(
            raw,
            "height",
            low=1,
            high=65535,
            where=where,
            field="ShowImg.msg height (uint32，本模块按 1-65535 预检)",
        )
        if "data" not in raw:
            _bad_request(
                "%s 缺少 'data'（图像载荷）" % (where,),
                hint="data 接受原始 bytes 或 base64 字符串。",
            )
        payload = _decode_payload(raw["data"], key="%s.data" % (where,))
        encoding = _text_arg(
            raw,
            "encoding",
            default="jpeg",
            max_chars=32,
            where=where,
            field="ShowImg.msg encoding",
        ).strip().lower()
        total += len(payload)
        if encoding not in ("jpeg", "jpg"):
            warnings.append(
                "%s.encoding=%r：DisplayImgs.srv L2 的注释只声明支持 jpeg，其它编码视为未确认。"
                % (where, encoding)
            )
        jpeg_magic = payload[:2] == b"\xff\xd8"
        if encoding in ("jpeg", "jpg") and not jpeg_magic:
            warnings.append(
                "%s.data 不是以 JPEG SOI (FFD8) 开头，设备可能拒收（本模块只告警，不拦截）。" % (where,)
            )
        if (width, height) != DISPLAY_IMAGE_HINT_SIZE:
            warnings.append(
                "%s %dx%d 与 srv 注释的 480x854 不一致：当前交付可能拒收或缩放（未确认）。"
                % (where, width, height)
            )
        images.append(
            {
                "width": width,
                "height": height,
                "encoding": encoding,
                "bytes": len(payload),
                "sha256": _sha256(payload),
                "jpeg_magic": jpeg_magic,
                "data": payload,
            }
        )

    raw_durations = parameters.get("duration_ms")
    durations: list = []
    if raw_durations is not None:
        if not isinstance(raw_durations, (list, tuple)):
            _bad_request(
                "duration_ms 必须是数组（每个图像一个值）：收到 %r"
                % (type(raw_durations).__name__,),
                hint="未提供时本模块发送空数组；提供时必须与 images 等长。",
            )
        if len(raw_durations) != len(images):
            _bad_request(
                "duration_ms 长度 %d 与 images 长度 %d 不一致"
                % (len(raw_durations), len(images)),
                hint="srv 没有说明配对语义（未确认），本模块只在等长时下发。",
            )
        for index, value in enumerate(raw_durations):
            durations.append(
                _int_arg(
                    {"duration_ms": value},
                    "duration_ms",
                    low=0,
                    high=_UINT32_MAX,
                    where="duration_ms[%d]" % (index,),
                    field="DisplayImgs.srv L3 duration_ms (uint32[]，0 语义未注释)",
                )
            )
        if any(value == 0 for value in durations):
            warnings.append(
                "duration_ms 含 0：srv 没写 0 的含义（未确认），按原值下发，不解释为无限/清除。"
            )

    total_with_overhead = total + 64 * len(images)
    _check_bytes_budget(
        total_with_overhead,
        cap=int(ROUTE_DISPLAY_IMGS["max_request_bytes"]),
        route=ROUTE_DISPLAY_IMGS,
        route_line=" L132",
        payload_label="display_imgs 图像载荷",
    )

    timeout, timeout_info = _resolve_timeout(parameters, ROUTE_DISPLAY_IMGS, route_line=" L123")
    # ShowImg.data 是 uint8[]：传 bytes 省内存。rclpy 是否接受 bytes 未在本机验证（未确认），
    # 如果设备端报类型不符，改成 list(payload) 即可（ros.build_request 会原样 setattr）。
    fields = {
        "images": [
            {
                "width": image["width"],
                "height": image["height"],
                "data": image["data"],
                "encoding": image["encoding"],
            }
            for image in images
        ],
        "duration_ms": durations,
    }
    response = _call(ros, ROUTE_DISPLAY_IMGS, fields, timeout, route_line=" L100-134")
    service = _accepted(response, route_name=ROUTE_DISPLAY_IMGS["name"], has_error_code=False)

    result: Dict[str, Any] = {
        "action": "display_images",
        "accepted": True,
        "completion": "commanded_only",
        "count": len(images),
        "total_bytes": total,
        "request_bytes_estimate": total_with_overhead,
        "images": [
            {
                "width": image["width"],
                "height": image["height"],
                "encoding": image["encoding"],
                "bytes": image["bytes"],
                "sha256": image["sha256"],
                "jpeg_magic": image["jpeg_magic"],
            }
            for image in images
        ],
        "duration_ms": durations,
        "warnings": warnings,
        "service": service,
        "note": (
            "响应只回 success/message，不回显图像；受理表示设备接受了显示请求，"
            "不代表屏幕已显示或现场可见。display_status 只提供观察数据，不能证明有人看到了这张图。"
        ),
    }
    result.update(timeout_info)
    return result


def display_status(ros: Any, args: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """采样一次显示状态（只读），用于观察当前显示，不能证明显示了哪张图。

    依据：``routes.json`` L208-229（``/display_node/status``，``aorta_msgs/msg/DisplayStatus``，
    QoS reliable + transient_local/keep_last/depth 1）；``system-peripherals.zh-CN.md`` L19
    "通过 data 携带显示状态；按交付表示解析，不预设为图像或稳定 JSON 布局"，L46
    "收到它不能证明有人看到了指定图片"。

    参数:

    - ``timeout_ms``: 采样超时，默认 3000（``ROUTE_DISPLAY_STATUS["timeout_ms"]``，本模块取值，
      不是 routes.json 字段——该路由是订阅，没有 service.timeout_ms）。

    返回：``data``（设备原样字符串，不解析）/``has_aorta_header``/``age_ms``/``raw``/
    ``completion=observation_only``/``note``。

    失败语义：等待超时是"观察窗口内未收到"，不是"设备不支持"；``data`` 缺失或不是字符串
    时 ``PROTOCOL_ERROR``，不用空串冒充状态。
    """
    parameters = _arguments(args)
    _exact_keys(parameters, ("timeout_ms",))
    if parameters.get("timeout_ms") is not None:
        timeout, timeout_info = _resolve_timeout(
            parameters, ROUTE_DISPLAY_STATUS, route_line=" L208-229"
        )
    else:
        timeout = int(ROUTE_DISPLAY_STATUS["timeout_ms"]) / 1000.0
        timeout_info = {
            "timeout_ms": int(ROUTE_DISPLAY_STATUS["timeout_ms"]),
            "timeout_source": "本模块默认采样窗口（routes.json L208-229 是订阅路由，"
            "没有 service.timeout_ms；这里沿用 features 的 3s 采样窗口）",
        }
    try:
        received = ros.wait_sample(
            ROUTE_DISPLAY_STATUS["name"],
            ROUTE_DISPLAY_STATUS["type"],
            dict(ROUTE_DISPLAY_STATUS["qos"]),
            timeout,
        )
    except VbotError as exc:
        if exc.code in (Code.AGENT_TIMEOUT, Code.SERVICE_TIMEOUT):
            raise VbotError(
                exc.code,
                "%s；本次观察窗口内没有收到显示状态样本，不能据此认为设备不支持该话题"
                % (exc.message,),
                stage=exc.stage,
                hint="先确认话题/QoS 与订阅方（reliable+transient_local、depth 1），"
                "再决定是否扩大观察窗口。",
                retryable=exc.retryable,
                detail=exc.detail,
            ) from exc
        raise
    if not isinstance(received, Mapping):
        _protocol_error(
            "wait_sample 返回 %r，不是 {\"sample\", \"age_ms\"}" % (type(received).__name__,)
        )
    sample = received.get("sample")
    age_ms = received.get("age_ms")
    if not isinstance(sample, Mapping):
        _protocol_error("显示状态样本不是字典：%r" % (type(sample).__name__,))
    data = sample.get("data")
    if data is None:
        _protocol_error(
            "显示状态样本缺少 data 字段（%r）：DisplayStatus.data 是唯一状态载体，不做空值兜底"
            % (sorted(sample),)
        )
    if not isinstance(data, str):
        _protocol_error("DisplayStatus.data 必须是字符串，收到 %r" % (type(data).__name__,))
    if age_ms is not None and (isinstance(age_ms, bool) or not isinstance(age_ms, int)):
        _protocol_error("age_ms 必须是整数或 None，收到 %r" % (age_ms,))

    result: Dict[str, Any] = {
        "action": "display_status",
        "completion": "observation_only",
        "data": data,
        "has_aorta_header": sample.get("has_aorta_header"),
        "raw": dict(sample),
        "age_ms": age_ms,
        "note": (
            "data 的表示由交付版本决定（可能不是 JSON），本模块原样透传不做解析；"
            "本样本只代表采样时刻的显示状态，不证明具体图片已显示给现场人员。"
        ),
    }
    result.update(timeout_info)
    return result


# ---------------------------------------------------------------------------
# 耳灯：灯效 / 渐变 / 灯光状态
# ---------------------------------------------------------------------------


def set_ear_light(ros: Any, args: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """设置耳灯灯效（颜色/亮度/模式），对应 ``system.light`` / L2。

    依据：``LightControl.srv``（request ``target_state``/``req_id``/``pre_check``/``mode``/
    ``red``/``green``/``blue``/``brightness``/``speed``/``duration_ms``；response ``success``/
    ``message``/``error_code``）+ ``routes.json`` L231-265；``lights.zh-CN.md`` L5
    "RGB 与 brightness 范围为 0–255，speed 是效果参数，不是秒或毫秒"。

    参数:

    - ``mode``: 默认 0（FIXEDCOLOR）。接受 0-5 基础名（FIXEDCOLOR/GRADIENT/BREATHING/
      FLASHING/CIRCLEANDFLASH/PULSE）或 8-247 自定义编号（编号公式未确认）或 248/249。
    - ``red``/``green``/``blue``: 0-255；FIXEDCOLOR 建议三个都给（只给一部分会被拒绝，
      一个都不给则按 0 下发并告警，因为 0 是"该通道熄灭"的合法值）。
    - ``brightness``: 0-255，默认 255。注意 srv 字段默认值是 0，而 0 对多数模式等于不可见，
      所以本模块默认 255 并把选择写在这里（不改 Schema，只改调用默认值）。
    - ``speed``: 0.1-10.0（float32），默认 1.0（srv 注释：1.0 为默认）；``mode=249`` 时
      该字段复用为充电进度百分比（srv 只注释了 249 的复用，248 未确认）。
    - ``duration_ms``: 0-65535（uint16），默认 0（srv 注释：0 表示无限）。
    - ``target_state``: 默认 1；0 停止。
    - ``pre_check``: 默认 False。
    - ``req_id``: 可选，缺省生成。
    - ``service_timeout_ms`` / ``timeout_ms``: 覆盖默认 5000。

    返回：``mode``/``mode_name``/``rgb``/``brightness``/``speed``/``duration_ms``/
    ``target_state``/``req_id``/``pre_check``/``service``/``completion=commanded_only``/
    ``timeout_ms``/``timeout_source``/``note``/``warnings``。

    灯效选择与亮度调制是两件事：``/light/ear_modulation`` 只按 [0,1] 缩放亮度、不是灯效选择器，
    "没有合适的基础效果时改变因子不一定产生可见灯效"（system-peripherals.zh-CN.md L87/L91）。
    本模块不实现 ear_modulation，也不证明肉眼可见。
    """
    parameters = _arguments(args)
    _exact_keys(
        parameters,
        (
            "mode",
            "red",
            "green",
            "blue",
            "brightness",
            "speed",
            "duration_ms",
            "target_state",
            "pre_check",
            "req_id",
            "service_timeout_ms",
            "timeout_ms",
        ),
    )
    mode, mode_name = _mode_value(
        parameters,
        "mode",
        names=LIGHT_MODE_NAMES,
        default=LIGHT_MODE_FIXED_COLOR,
        allow_custom_range=(LIGHT_MODE_CUSTOM_MIN, LIGHT_MODE_CUSTOM_MAX),
        custom_label="CUSTOM",
    )
    target_state = _int_arg(
        parameters,
        "target_state",
        default=LIGHT_TARGET_ON,
        low=LIGHT_TARGET_OFF,
        high=LIGHT_TARGET_ON,
        field="LightControl.srv L3 target_state (0=off, 1=on)",
    )
    warnings = []
    rgb_keys = ("red", "green", "blue")
    provided = [key for key in rgb_keys if key in parameters and parameters[key] is not None]
    if not provided:
        rgb = (0, 0, 0)
        warnings.append(
            "未提供 red/green/blue，按 0 下发（0 是合法值：该通道熄灭）；"
            "需要可见颜色请三通道一起给。"
        )
    elif len(provided) != 3:
        _bad_request(
            "red/green/blue 必须同时提供：缺 %s"
            % (", ".join(key for key in rgb_keys if key not in provided),),
            hint="颜色按三通道整体校验，不把缺失通道静默补成 0。",
        )
    else:
        rgb = tuple(
            _int_arg(
                parameters,
                key,
                low=0,
                high=255,
                where="args",
                field="LightControl.srv L19-21 %s (uint8 0-255)" % (key,),
            )
            for key in rgb_keys
        )
    brightness = _int_arg(
        parameters,
        "brightness",
        default=255,
        low=0,
        high=255,
        field="LightControl.srv L22 brightness (uint8 0-255)",
    )
    if mode in (LIGHT_MODE_OTA_PROGRESS, LIGHT_MODE_CHARGING_PROGRESS):
        # mode=249 时 srv 明确把 speed 复用为充电进度百分比(0-100)，与普通模式 0.1-10.0 冲突；
        # 这里按 srv 注释放宽到 0-100，并要求显式传值（不给猜出来的进度）。
        speed = _float_arg(
            parameters,
            "speed",
            default=None,
            low=0.0,
            high=100.0,
            field="LightControl.srv L18/L23 speed（mode=249 复用为进度百分比 0-100）",
        )
    else:
        speed = _float_arg(
            parameters,
            "speed",
            default=1.0,
            low=0.1,
            high=10.0,
            field="LightControl.srv L23 speed (float32 0.1-10.0, 1.0=default)",
        )
    duration_ms = _int_arg(
        parameters,
        "duration_ms",
        default=0,
        low=0,
        high=_UINT16_MAX,
        field="LightControl.srv L24 duration_ms (uint16, 0=infinite)",
    )
    pre_check = _bool_arg(parameters, "pre_check", default=False)
    req_id = _req_id(parameters, "light")

    note_parts = [
        "灯效已下发（受理不等于肉眼可见）；亮度调制请用 /light/ear_modulation，"
        "它只缩放亮度、不是灯效选择器。",
    ]
    if mode == LIGHT_MODE_OTA_PROGRESS:
        note_parts.append(
            "mode=248（OTA_PROGRESS）：srv 只注释了 249 的 speed 复用，248 的语义未确认；"
            "本模块按 0-100 进度百分比校验并原样下发。"
        )
        if speed > 10.0:
            warnings.append(
                "mode=248 时 speed=%r 超出普通模式文档范围 0.1-10.0；srv 未说明 248 的复用规则（未确认）。"
                % (speed,)
            )
    elif mode == LIGHT_MODE_CHARGING_PROGRESS:
        note_parts.append(
            "mode=249：speed 复用为充电进度百分比 0-100（与普通模式的 0.1-10.0 不同，按 srv 注释处理）。"
        )
    elif LIGHT_MODE_CUSTOM_MIN <= mode <= LIGHT_MODE_CUSTOM_MAX:
        note_parts.append(
            "自定义灯效编号 8-247 = 30 种配色 x 8 种效果；具体编号公式引用的 "
            "custom_light_modes.md 不在 release/V1.6.0 中（未确认）。"
        )

    timeout, timeout_info = _resolve_timeout(parameters, ROUTE_LIGHT_CONTROL, route_line=" L254")
    fields = {
        "target_state": target_state,
        "req_id": req_id,
        "pre_check": pre_check,
        "mode": mode,
        "red": rgb[0],
        "green": rgb[1],
        "blue": rgb[2],
        "brightness": brightness,
        "speed": speed,
        "duration_ms": duration_ms,
    }
    response = _call(ros, ROUTE_LIGHT_CONTROL, fields, timeout, route_line=" L231-265")
    service = _accepted(response, route_name=ROUTE_LIGHT_CONTROL["name"], has_error_code=True)

    result: Dict[str, Any] = {
        "action": "set_ear_light",
        "accepted": True,
        "completion": "commanded_only",
        "mode": mode,
        "mode_name": mode_name,
        "rgb": list(rgb),
        "brightness": brightness,
        "speed": speed,
        "duration_ms": duration_ms,
        "target_state": target_state,
        "req_id": req_id,
        "pre_check": pre_check,
        "service": service,
        "warnings": warnings,
        "note": " ".join(note_parts),
    }
    result.update(timeout_info)
    return result


def set_light_gradient(ros: Any, args: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """设置耳灯渐变（多颜色序列过渡），对应 ``system.light`` / L2。

    依据：``LightGradient.srv``（request ``colors uint8[]``/``brightness uint8``/
    ``transition_time float32``/``loop bool``/``duration_ms uint16``；response 只有
    ``success``/``message``，**没有 error_code，也没有 target_state/req_id/pre_check**）
    + ``routes.json`` L345-379。

    参数:

    - ``colors``（必填）: 颜色序列，接受 ``[[r,g,b], ...]`` 或扁平 ``[r,g,b,r,g,b,...]``
      （srv 注释：每 3 个为一组 RGB）。至少一组，每个分量 0-255；总量受
      ``max_request_bytes``=1048576 限制。
    - ``brightness``: 0-255，默认 255（与 ``set_ear_light`` 同理由）。
    - ``transition_time``: 每个颜色切换时间（秒），必须 > 0，float32。
    - ``loop``: 默认 False。
    - ``duration_ms``: 0-65535，默认 0（srv 注释：0 表示无限）。
    - ``service_timeout_ms`` / ``timeout_ms``: 覆盖默认 5000。

    返回：``colors``（规范化后的 ``[[r,g,b], ...]``）/``color_count``/``brightness``/
    ``transition_time``/``loop``/``duration_ms``/``service``/``completion=commanded_only``/
    ``timeout_ms``/``timeout_source``/``note``。

    停止语义（重要）：该请求没有 ``target_state``，也没有查询/撤销入口，本模块无法用本服务
    关闭渐变；要覆盖或停止请另发 ``set_ear_light``（例如 mode=FIXEDCOLOR + 目标颜色/亮度）。
    渐变是否在跑、当前是什么颜色，只能靠 ``light_status`` 或现场观察。
    """
    parameters = _arguments(args)
    _exact_keys(
        parameters,
        (
            "colors",
            "brightness",
            "transition_time",
            "loop",
            "duration_ms",
            "service_timeout_ms",
            "timeout_ms",
        ),
    )
    raw_colors = parameters.get("colors")
    if raw_colors is None:
        _bad_request(
            "缺少必填参数 'colors'",
            hint="传 [[r,g,b], ...] 或扁平 [r,g,b, r,g,b, ...]；每 3 个 uint8 一组 RGB。",
        )
    flat = _flatten_colors(raw_colors)
    if len(flat) % 3:
        _bad_request(
            "colors 分量个数 %d 不是 3 的倍数：最后剩 %d 个无法组成 RGB"
            % (len(flat), len(flat) % 3),
            hint="每个颜色正好 3 个分量（R、G、B）。",
        )
    if not flat:
        _bad_request("colors 为空：至少一个 RGB 组")
    colors = [flat[index:index + 3] for index in range(0, len(flat), 3)]
    _check_bytes_budget(
        len(flat) + 32,
        cap=int(ROUTE_LIGHT_GRADIENT["max_request_bytes"]),
        route=ROUTE_LIGHT_GRADIENT,
        route_line=" L377",
        payload_label="light_gradient colors",
    )
    brightness = _int_arg(
        parameters,
        "brightness",
        default=255,
        low=0,
        high=255,
        field="LightGradient.srv L3 brightness (uint8 0-255)",
    )
    transition_time = _float_arg(
        parameters,
        "transition_time",
        default=None,
        low=0.0001,
        high=3600.0,
        field="LightGradient.srv L4 transition_time (float32，秒，无上界注释)",
    )
    loop = _bool_arg(parameters, "loop", default=False)
    duration_ms = _int_arg(
        parameters,
        "duration_ms",
        default=0,
        low=0,
        high=_UINT16_MAX,
        field="LightGradient.srv L6 duration_ms (uint16, 0=infinite)",
    )

    timeout, timeout_info = _resolve_timeout(
        parameters, ROUTE_LIGHT_GRADIENT, route_line=" L368"
    )
    fields = {
        "colors": flat,
        "brightness": brightness,
        "transition_time": transition_time,
        "loop": loop,
        "duration_ms": duration_ms,
    }
    response = _call(ros, ROUTE_LIGHT_GRADIENT, fields, timeout, route_line=" L345-379")
    service = _accepted(
        response, route_name=ROUTE_LIGHT_GRADIENT["name"], has_error_code=False
    )

    result: Dict[str, Any] = {
        "action": "set_light_gradient",
        "accepted": True,
        "completion": "commanded_only",
        "colors": colors,
        "color_count": len(colors),
        "brightness": brightness,
        "transition_time": transition_time,
        "loop": loop,
        "duration_ms": duration_ms,
        "service": service,
        "note": (
            "LightGradient 没有 target_state/查询字段，本服务无法撤销渐变；"
            "要停止或覆盖请另发 set_ear_light（FIXEDCOLOR 等），并用 light_status/现场观察确认。"
        ),
    }
    result.update(timeout_info)
    return result


def _flatten_colors(raw: Any) -> list:
    """把 ``[[r,g,b], ...]`` / 扁平 ``[r,g,b,...]`` 规范成扁平整数列表（拒绝 bool/非整数/越界）。"""
    if isinstance(raw, (str, bytes)) or not isinstance(raw, (list, tuple)):
        _bad_request(
            "colors 必须是数组：收到 %r" % (type(raw).__name__,),
            hint="传 [[r,g,b], ...] 或扁平 [r,g,b, ...]。",
        )
    flat: list = []
    for index, item in enumerate(raw):
        if isinstance(item, (list, tuple)):
            for component_index, component in enumerate(item):
                flat.append(
                    _int_arg(
                        {"value": component},
                        "value",
                        low=0,
                        high=255,
                        where="colors[%d][%d]" % (index, component_index),
                        field="LightGradient.srv L2 colors (uint8 0-255)",
                    )
                )
            continue
        if isinstance(item, Mapping):
            triple = [item.get(key) for key in ("red", "green", "blue")]
            if any(value is None for value in triple):
                _bad_request(
                    "colors[%d] 是对象但缺少 red/green/blue：%r" % (index, sorted(item))
                )
            for component in triple:
                flat.append(
                    _int_arg(
                        {"value": component},
                        "value",
                        low=0,
                        high=255,
                        where="colors[%d]" % (index,),
                        field="LightGradient.srv L2 colors (uint8 0-255)",
                    )
                )
            continue
        flat.append(
            _int_arg(
                {"value": item},
                "value",
                low=0,
                high=255,
                where="colors[%d]" % (index,),
                field="LightGradient.srv L2 colors (uint8 0-255)",
            )
        )
    return flat


def light_status(ros: Any, args: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """查询当前耳灯状态（只读），对应 L1 只读能力。

    依据：``GetLightStatus.srv``（response ``is_enabled``/``current_mode``/``current_red``/
    ``current_green``/``current_blue``/``current_brightness``/``current_speed``/``success``/
    ``message``）+ ``routes.json`` L309-343；catalog ``access_level`` = L1。

    参数：仅 ``service_timeout_ms`` / ``timeout_ms``（覆盖默认 5000）。

    返回：``is_enabled``/``current_mode``/``mode_name``/``current_rgb``/``current_brightness``/
    ``current_speed``/``missing``（设备没报的字段，值为 None，不用 0 冒充）/``service``/
    ``completion=observation_only``/``note``。

    失败语义：``success=false`` 是服务拒绝（``SERVICE_REJECTED``，不重试）；超时是结果未知，
    不代表设备不支持；``error_code`` 不在该响应里，所以不校验它。
    """
    parameters = _arguments(args)
    _exact_keys(parameters, ("service_timeout_ms", "timeout_ms"))
    timeout, timeout_info = _resolve_timeout(parameters, ROUTE_LIGHT_STATUS, route_line=" L332")
    response = _call(ros, ROUTE_LIGHT_STATUS, {}, timeout, route_line=" L309-343")
    service = _accepted(response, route_name=ROUTE_LIGHT_STATUS["name"], has_error_code=False)

    missing = []
    is_enabled = _optional_bool(response, "is_enabled", missing=missing)
    current_mode = _optional_int(response, "current_mode", missing=missing, low=0, high=255)
    channels = [
        _optional_int(response, key, missing=missing, low=0, high=255)
        for key in ("current_red", "current_green", "current_blue")
    ]
    current_rgb = None
    if all(value is not None for value in channels):
        current_rgb = [int(value) for value in channels]  # type: ignore[arg-type]
    current_brightness = _optional_int(
        response, "current_brightness", missing=missing, low=0, high=255
    )
    current_speed = _optional_float(response, "current_speed", missing=missing)

    note = (
        "本样本是查询时刻的模式/颜色/亮度；/light/ear_modulation 的亮度乘数不体现在这里，"
        "灯是否肉眼可见仍需现场确认。"
    )
    result: Dict[str, Any] = {
        "action": "light_status",
        "completion": "observation_only",
        "is_enabled": is_enabled,
        "current_mode": current_mode,
        "mode_name": LIGHT_MODE_NAMES.get(current_mode) if current_mode is not None else None,
        "current_rgb": current_rgb,
        "current_brightness": current_brightness,
        "current_speed": current_speed,
        "missing": missing,
        "service": service,
        "note": note,
    }
    result.update(timeout_info)
    return result


def _optional_bool(
    response: Mapping[str, Any], key: str, *, missing: list
) -> Optional[bool]:
    """读可选布尔字段：缺失记入 ``missing`` 并返回 None（不把缺失当成 false）。"""
    if key not in response or response[key] is None:
        missing.append(key)
        return None
    value = response[key]
    if isinstance(value, bool):
        return value
    _protocol_error("GetLightStatus.%s 必须是布尔值：%r" % (key, value))


def _optional_int(
    response: Mapping[str, Any],
    key: str,
    *,
    missing: list,
    low: Optional[int] = None,
    high: Optional[int] = None,
) -> Optional[int]:
    """读可选整数字段：缺失记入 ``missing`` 并返回 None；类型不符按协议错误。"""
    if key not in response or response[key] is None:
        missing.append(key)
        return None
    value = response[key]
    if isinstance(value, bool) or not isinstance(value, int):
        _protocol_error("GetLightStatus.%s 必须是整数：%r" % (key, value))
    if low is not None and value < low:
        _protocol_error(
            "GetLightStatus.%s=%r 低于文档下界 %d" % (key, value, low)
        )
    if high is not None and value > high:
        _protocol_error(
            "GetLightStatus.%s=%r 高于文档上界 %d" % (key, value, high)
        )
    return value


def _optional_float(
    response: Mapping[str, Any], key: str, *, missing: list
) -> Optional[float]:
    """读可选浮点字段：缺失记入 ``missing`` 并返回 None；NaN/Inf 按协议错误。"""
    if key not in response or response[key] is None:
        missing.append(key)
        return None
    value = response[key]
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        _protocol_error("GetLightStatus.%s 必须是数字：%r" % (key, value))
    number = float(value)
    if not math.isfinite(number):
        _protocol_error("GetLightStatus.%s 不是有限数字：%r" % (key, value))
    return number


# ---------------------------------------------------------------------------
# 接线建议（由 lead 在 capabilities.py / runtime.py / cli.py 里登记，本模块不改那些文件）
# ---------------------------------------------------------------------------

#: 任务描述里出现的旧命名：与上述实现是同一对象（别名，不是两份逻辑）。
emotion = play_emotion
supported_emotions = get_supported_emotions
ear_light = set_ear_light
gradient = set_light_gradient

WIRING = {
    "audio.speak": {
        "capability": "audio.speak",
        "handler": speak,
        "routes": ("/set_speak",),
        "access_level": "L2",
        "timeout_ms": 5000,
        "timeout_basis": "routes.json L1637 service.timeout_ms（ROS 名 /set_speak，不是 Aorta 的 /speech/set_speak）",
        "args": "text | wave, mode, target_state, pre_check, req_id, service_timeout_ms",
        "level_note": "写能力：会发声，需要交互级授权；受理≠播完。",
    },
    "audio.volume": {
        "capability": "audio.volume",
        "handler": set_volume,
        "routes": ("/volume_control",),
        "access_level": "L2",
        "timeout_ms": 5000,
        "timeout_basis": "routes.json L1732 service.timeout_ms",
        "args": "volume(必填 0-100), app_name, service_timeout_ms",
        "level_note": "没有只查询标志，任何调用都会写音量。",
    },
    "system.emotion": {
        "capability": "system.emotion",
        "handler": play_emotion,
        "routes": ("/display_node/play_emotion",),
        "access_level": "L2",
        "timeout_ms": 5000,
        "timeout_basis": "routes.json L195 service.timeout_ms",
        "args": "mode(资源 ID), target_state, duration_ms, pre_check, req_id, service_timeout_ms",
        "level_note": "mode 是显示资源 ID，不是 EmotionMethod 数值。",
    },
    "system.emotions": {
        "capability": "system.emotions",
        "handler": get_supported_emotions,
        "routes": ("/display_node/get_supported_emotions",),
        "access_level": "L1",
        "timeout_ms": 5000,
        "timeout_basis": "routes.json L159 service.timeout_ms",
        "args": "service_timeout_ms",
        "level_note": "只读查询；命名可换成 system.supported_emotions。",
    },
    "system.light": {
        "capability": "system.light",
        "handler": set_ear_light,
        "routes": ("/light_node/control",),
        "access_level": "L2",
        "timeout_ms": 5000,
        "timeout_basis": "routes.json L254 service.timeout_ms",
        "args": "mode, red/green/blue, brightness, speed, duration_ms, target_state, pre_check, req_id",
        "level_note": "capabilities.py 里 system.light 已同时登记 /light_node/gradient；"
        "建议把 set_light_gradient 独立成 system.light_gradient，或在同一能力里用 args 选择。",
    },
    "system.light_gradient": {
        "capability": "system.light_gradient",
        "handler": set_light_gradient,
        "routes": ("/light_node/gradient",),
        "access_level": "L2",
        "timeout_ms": 5000,
        "timeout_basis": "routes.json L368 service.timeout_ms",
        "args": "colors(必填), brightness, transition_time, loop, duration_ms",
        "level_note": "该服务没有 target_state，无法用本服务撤销渐变。",
    },
    "system.display_images": {
        "capability": "system.display_images",
        "handler": display_images,
        "routes": ("/display_node/display_imgs",),
        "access_level": "L2",
        "timeout_ms": 8000,
        "timeout_basis": "routes.json L123 service.timeout_ms（外设里最大；max_request_bytes 8388608 @L132）",
        "args": "images(必填), duration_ms, service_timeout_ms",
        "level_note": "写显示内容；只支持 480x854 JPEG（srv 注释）。",
    },
    "system.display_status": {
        "capability": "system.display_status",
        "handler": display_status,
        "routes": ("/display_node/status",),
        "access_level": "L1",
        "timeout_ms": 3000,
        "timeout_basis": "订阅路由无 service.timeout_ms；本模块采样默认 3000ms（routes.json L208-229 只给 QoS）",
        "args": "timeout_ms",
        "level_note": "只读采样；data 不预设为 JSON。",
    },
    "system.light_status": {
        "capability": "system.light_status",
        "handler": light_status,
        "routes": ("/light_node/status",),
        "access_level": "L1",
        "timeout_ms": 5000,
        "timeout_basis": "routes.json L332 service.timeout_ms",
        "args": "service_timeout_ms",
        "level_note": "只读查询；缺失字段返回 None，不伪造 0。",
    },
}
