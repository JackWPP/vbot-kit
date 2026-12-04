"""UWB 主人标签跟随的宿主侧监督器（安全检查 + 状态机）。

定位：设备端 ``follow.set`` 只负责"下发请求并确认受理"；**是否该跟随、是否该停**
是宿主侧策略。本模块把这件事做成可离线测试的纯状态机：

* 输入是一次观测快照（``status`` / ``uwb`` / ``uwb_ranging`` 的返回）。
* 输出是一条决策（``wait`` / ``enable`` / ``disable`` / ``stop``）和原因。
* 观测缺失、样本过期、标签离线、置信度低、距离超限、非站立都只会让状态恶化，
  **不会**用默认值假装正常。

约束（与工作区 AGENTS.md 一致）：
- 只使用 ``FollowMode.FOLLOWING``（或调用方显式给出的模式），不自己写速度控制。
- 失联时先降级（``DEGRADED``），超过 ``stop_after_s`` 才下发 ``target_state=0``；
  绝不"盲走寻找"。
- 首次下发前要求姿态 ``STANDING``、运动 ``IDLE``、UWB 标签在线。
- 实机运行仍要求：用户对本次操作明确授权 + 现场监护 + 可触及电源键；
  本模块不替代人的授权，``stop`` 也不是急停。
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional

__all__ = [
    "FollowDecision",
    "FollowObservation",
    "FollowSupervisor",
    "STATE_IDLE",
    "STATE_ARMING",
    "STATE_FOLLOWING",
    "STATE_DEGRADED",
    "STATE_STOPPING",
]

STATE_IDLE = "IDLE"
STATE_ARMING = "ARMING"
STATE_FOLLOWING = "FOLLOWING"
STATE_DEGRADED = "DEGRADED"
STATE_STOPPING = "STOPPING"

ACTION_WAIT = "wait"
ACTION_ENABLE = "enable"
ACTION_DISABLE = "disable"
ACTION_STOP = "stop"

_POSTURE_STANDING = 1
_MOTION_IDLE = 0
_MOTION_EMERGENCY = 2
_TAG_ONLINE_STATES = ("CONNECTED", "RANGING")


def _number(value: Any) -> Optional[float]:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    return float(value)


def _int(value: Any) -> Optional[int]:
    if isinstance(value, bool):
        return None
    if isinstance(value, int):
        return value
    if isinstance(value, float) and value.is_integer():
        return int(value)
    return None


@dataclass(frozen=True)
class FollowObservation:
    """一次观测快照；任何字段缺失都保留为 ``None``，交给决策层判断。"""

    now: float
    status: Optional[Dict[str, Any]] = None
    uwb: Optional[Dict[str, Any]] = None
    ranging: Optional[Dict[str, Any]] = None

    # -- 提取辅助 ---------------------------------------------------------
    def _status_view(self) -> Dict[str, Any]:
        value = self.status
        if isinstance(value, dict) and isinstance(value.get("status"), dict):
            return value["status"]
        return value if isinstance(value, dict) else {}

    def posture(self) -> Optional[int]:
        return _int(self._status_view().get("posture"))

    def motion(self) -> Optional[int]:
        return _int(self._status_view().get("motion"))

    def status_age_ms(self) -> Optional[float]:
        if isinstance(self.status, dict):
            return _number(self.status.get("age_ms"))
        return None

    def _uwb_view(self) -> Dict[str, Any]:
        value = self.uwb
        if isinstance(value, dict) and isinstance(value.get("uwb_state"), dict):
            return value["uwb_state"]
        return value if isinstance(value, dict) else {}

    def tag_state(self) -> Optional[str]:
        state = self._uwb_view().get("state_name") or self._uwb_view().get("state")
        return state if isinstance(state, str) else None

    def tag_battery(self) -> Optional[float]:
        return _number(self._uwb_view().get("battery_percentage"))

    def uwb_age_ms(self) -> Optional[float]:
        if isinstance(self.uwb, dict):
            age = self.uwb.get("age_ms")
            return _number(age)
        return None

    def _ranging_view(self) -> Dict[str, Any]:
        value = self.ranging
        if isinstance(value, dict) and isinstance(value.get("ranging"), dict):
            return value["ranging"]
        # 设备端 uwb_ranging() 的信封键是 uwb_ranging，不是 ranging。
        if isinstance(value, dict) and isinstance(value.get("uwb_ranging"), dict):
            return value["uwb_ranging"]
        return value if isinstance(value, dict) else {}

    def distance(self) -> Optional[float]:
        view = self._ranging_view()
        filtered = _number(view.get("distance_filtered"))
        if filtered is None:
            filtered = _number(view.get("distance_filtered_m"))
        if filtered is not None:
            return filtered
        raw = _number(view.get("distance"))
        return raw if raw is not None else _number(view.get("distance_m"))

    def angle_deg(self) -> Optional[float]:
        """机体水平方位角（度）。设备摘要用 ``angle_filtered_deg``，原始消息用 ``angle``。

        本仓库把正值定义为机体左侧（逆时针）。``/uwb/data`` 的角度符号尚未在实机核对，
        调用方不得把它当成已经标定的世界航向。
        """
        view = self._ranging_view()
        for key in ("angle_filtered_deg", "angle_deg", "angle_filtered", "angle"):
            number = _number(view.get(key))
            if number is not None:
                return number
        return None

    def confidence(self) -> Optional[float]:
        return _number(self._ranging_view().get("pos_confidence"))

    def ranging_age_ms(self) -> Optional[float]:
        if isinstance(self.ranging, dict):
            return _number(self.ranging.get("age_ms"))
        return None


@dataclass
class FollowDecision:
    """一条决策：状态机状态 + 建议动作 + 可读原因。"""

    state: str
    action: str
    reason: str
    details: Dict[str, Any] = field(default_factory=dict)

    @property
    def should_enable(self) -> bool:
        return self.action == ACTION_ENABLE

    @property
    def should_disable(self) -> bool:
        return self.action in (ACTION_DISABLE, ACTION_STOP)


class FollowSupervisor:
    """跟随监督器：只做决策，不发请求（发请求由调用方用 SDK 执行）。

    参数都是"宿主侧策略"，不是设备契约；默认值保守、可在 demo 里覆盖。
    """

    def __init__(
        self,
        *,
        max_distance: float = 3.0,
        hard_stop_distance: float = 5.0,
        min_confidence: float = 30.0,
        status_stale_ms: float = 3000.0,
        uwb_stale_ms: float = 3000.0,
        ranging_stale_ms: float = 3000.0,
        degraded_after_s: float = 1.0,
        stop_after_s: float = 3.0,
        low_battery_percent: float = 10.0,
        mode: str = "FOLLOWING",
    ) -> None:
        self.max_distance = float(max_distance)
        self.hard_stop_distance = float(hard_stop_distance)
        self.min_confidence = float(min_confidence)
        self.status_stale_ms = float(status_stale_ms)
        self.uwb_stale_ms = float(uwb_stale_ms)
        self.ranging_stale_ms = float(ranging_stale_ms)
        self.degraded_after_s = float(degraded_after_s)
        self.stop_after_s = float(stop_after_s)
        self.low_battery_percent = float(low_battery_percent)
        self.mode = mode

        self.state = STATE_IDLE
        self.last: Optional[FollowObservation] = None
        self._degraded_since: Optional[float] = None
        self._off_sent = False
        self._enable_sent = False
        self.history: List[FollowDecision] = []

    # -- 对外接口 ---------------------------------------------------------
    def observe(self, snapshot: FollowObservation) -> None:
        self.last = snapshot

    def step(self, snapshot: FollowObservation) -> FollowDecision:
        """吃一次观测，返回决策；调用方负责执行 action 并把结果反馈回来。"""
        self.observe(snapshot)
        decision = self._decide(snapshot)
        self._apply(decision, snapshot.now)
        self.history.append(decision)
        return decision

    def confirm_enabled(self) -> None:
        """调用方确认 ``follow.set(target_state=1)`` 已被受理（不代表已经在跟随）。"""
        self._enable_sent = True

    def confirm_disabled(self, *, reason: str = "") -> None:
        """调用方确认 ``target_state=0`` 已下发。"""
        self._off_sent = True
        self.state = STATE_STOPPING
        if reason:
            self.history.append(FollowDecision(STATE_STOPPING, ACTION_WAIT, reason))

    def reset(self) -> None:
        self.state = STATE_IDLE
        self.last = None
        self._degraded_since = None
        self._off_sent = False
        self._enable_sent = False

    # -- 内部实现 ---------------------------------------------------------
    def _apply(self, decision: FollowDecision, now: float) -> None:
        previous = self.state
        self.state = decision.state
        if decision.state == STATE_DEGRADED and previous != STATE_DEGRADED:
            self._degraded_since = now
        if decision.state in (STATE_IDLE, STATE_FOLLOWING):
            self._degraded_since = None
        if decision.state == STATE_STOPPING:
            self._enable_sent = False

    def _degraded_for(self, now: float) -> float:
        if self._degraded_since is None:
            return 0.0
        return max(0.0, now - self._degraded_since)

    def _decide(self, obs: FollowObservation) -> FollowDecision:
        now = obs.now
        status_stale = obs.status_age_ms()
        if status_stale is not None and status_stale > self.status_stale_ms:
            return self._stop_or_degraded(now, "status_stale", {"age_ms": status_stale})

        posture = obs.posture()
        motion = obs.motion()
        if motion == _MOTION_EMERGENCY:
            return FollowDecision(
                STATE_STOPPING,
                ACTION_STOP,
                "本体处于 EMERGENCY，立即停止跟随",
                {"motion": motion},
            )
        if posture is not None and posture != _POSTURE_STANDING:
            return self._stop_or_degraded(now, "posture_not_standing", {"posture": posture})

        tag_state = obs.tag_state()
        uwb_age = obs.uwb_age_ms()
        tag_online = tag_state in _TAG_ONLINE_STATES
        if tag_state is not None and uwb_age is not None and uwb_age > self.uwb_stale_ms:
            tag_online = False
            tag_state = "STALE"
        if tag_state is None:
            return FollowDecision(STATE_IDLE, ACTION_WAIT, "UWB 状态缺失，先订阅 /uwb/state")

        ranging_age = obs.ranging_age_ms()
        if tag_online and ranging_age is not None and ranging_age > self.ranging_stale_ms:
            return self._stop_or_degraded(now, "ranging_stale", {"age_ms": ranging_age})

        distance = obs.distance() if tag_online else None
        confidence = obs.confidence() if tag_online else None

        if not tag_online:
            return self._stop_or_degraded(now, "tag_offline", {"tag_state": tag_state})

        if distance is not None and distance > self.hard_stop_distance:
            return FollowDecision(
                STATE_STOPPING,
                ACTION_DISABLE,
                "标签距离 {:.2f} m 超过硬停阈值 {:.2f} m".format(distance, self.hard_stop_distance),
                {"distance_m": distance},
            )

        degraded_reason = None
        if distance is not None and distance > self.max_distance:
            degraded_reason = "distance_over_limit"
        elif confidence is not None and confidence < self.min_confidence:
            degraded_reason = "confidence_low"
        elif obs.tag_battery() is not None and obs.tag_battery() < self.low_battery_percent:
            degraded_reason = "tag_battery_low"

        if degraded_reason is not None:
            return self._degraded_state(
                now,
                degraded_reason,
                {"distance_m": distance, "pos_confidence": confidence, "tag_state": tag_state},
            )

        if motion is not None and not (motion == _MOTION_IDLE):
            return FollowDecision(
                STATE_IDLE,
                ACTION_WAIT,
                "本体不在 IDLE（{}），先等动作结束".format(motion),
                {"motion": motion},
            )

        if self.state == STATE_STOPPING:
            return FollowDecision(STATE_STOPPING, ACTION_WAIT, "已请求停止跟随，等标签/状态恢复后重新开始")

        if not self._enable_sent:
            self.state = STATE_ARMING
            return FollowDecision(
                STATE_ARMING,
                ACTION_ENABLE,
                "前置检查通过，下发 target_state=1（mode={}）".format(self.mode),
                {
                    "mode": self.mode,
                    "distance_m": distance,
                    "pos_confidence": confidence,
                    "tag_state": tag_state,
                },
            )

        return FollowDecision(
            STATE_FOLLOWING,
            ACTION_WAIT,
            "跟随已受理；物理跟随效果需现场确认",
            {"distance_m": distance, "pos_confidence": confidence},
        )

    def _degraded_state(self, now: float, reason: str, details: Dict[str, Any]) -> FollowDecision:
        if self._degraded_since is None:
            self._degraded_since = now
        elapsed = self._degraded_for(now)
        details = dict(details)
        details["degraded_s"] = round(elapsed, 3)
        if elapsed >= self.stop_after_s:
            return FollowDecision(
                STATE_STOPPING, ACTION_DISABLE, "降级超过 {:.1f}s（{}），停止跟随".format(elapsed, reason), details
            )
        return FollowDecision(STATE_DEGRADED, ACTION_WAIT, "降级：{}".format(reason), details)

    def _stop_or_degraded(self, now: float, reason: str, details: Dict[str, Any]) -> FollowDecision:
        if self._enable_sent and not self._off_sent:
            return self._degraded_state(now, reason, details)
        return FollowDecision(STATE_IDLE, ACTION_WAIT, "等待条件恢复：{}".format(reason), details)
