"""跟随之上的绕行决策（卡住检测 + 侧向绕行点）。

官方 ``FollowMode.FOLLOWING`` 把人的方向交给本体。T0 机体状态机是安全底线：
指令路径被挡住时它会停住，而且没有公开的避障开关。本模块不替换这层，也不写
``/vel_cmd``。它只在"已经在跟随、位姿一段时间几乎不动、前方近、侧面空"时，
挑一个机体坐标系下的绕行点，交给调用方用 ``follow.set(mode=NAV_TO_POINT,
goal_frame=local)`` 下发，绕过去后再交回 ``FOLLOWING``。

这是宿主侧（或以后设备上）的纯策略，不导入传输层，因此不绑定一台常驻电脑。
感知输入由调用方提供：机体坐标点（雷达/深度解码之后）或现成的扇区距离。
``points is None`` 表示这帧没有感知，不能当成"四周都空"。

2026-12-02 实机：``NAV_TO_POINT`` 受理后只动一下就停。本模块发出的绕行命令
因此不是"实机已经会绕"的证据，只是官方入口上的绕行意图。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple

from .follow import (
    ACTION_DISABLE,
    ACTION_ENABLE,
    ACTION_STOP,
    ACTION_WAIT,
    STATE_FOLLOWING,
    STATE_IDLE,
    STATE_STOPPING,
    FollowObservation,
    FollowSupervisor,
)

__all__ = [
    "ACTION_DETOUR",
    "ACTION_RESUME",
    "ACTION_YIELD",
    "STATE_DETOURING",
    "FUTURE_WORK",
    "BodySectors",
    "BypassPlan",
    "DetourObservation",
    "DetourPlanner",
    "FollowDetourDecision",
    "FollowDetourSession",
    "sectors_from_points",
    "body_to_world",
    "world_to_body",
]

ACTION_DETOUR = "detour"
ACTION_RESUME = "resume"
ACTION_YIELD = "yield"
STATE_DETOURING = "DETOURING"

#: 明确不接入的后续方向。常量只作标记，决策路径不读取、不下载、不调用。
FUTURE_WORK: Tuple[Dict[str, str], ...] = (
    {
        "id": "minicpm-robottrack",
        "status": "not_integrated",
        "note": (
            "OpenBMB MiniCPM-RobotTrack 是 VLA，官方验证平台是 Unitree Go2 + Orin，"
            "不是本机 S100P。本绕行层不依赖该模型。"
        ),
    },
    {
        "id": "lidar_points_capability",
        "status": "not_wired",
        "note": (
            "接口目录有 /lidar_points（sensor_msgs/PointCloud2）。本 PR 不新增设备能力："
            "字段布局和坐标系必须在目标设备上核对之后才能采样。离线只接受调用方已经"
            "变到机体坐标的点。"
        ),
    },
    {
        "id": "follow_while_mapping",
        "status": "not_required",
        "note": "边建图边跟随不是官方组合，本层不依赖地图或 MAPPING 模式。",
    },
)

Point = Tuple[float, float]


def _finite(value: Any) -> Optional[float]:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    if not math.isfinite(number):
        return None
    return number


def _wrap_deg(degrees: float) -> float:
    return (degrees + 180.0) % 360.0 - 180.0


def _wrap_rad(radians: float) -> float:
    return (radians + math.pi) % (2.0 * math.pi) - math.pi


def body_to_world(x: float, y: float, yaw: float, body_x: float, body_y: float) -> Point:
    """机体坐标（+x 前、+y 左、yaw 逆时针）转到世界坐标。"""
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    return (
        x + body_x * cos_yaw - body_y * sin_yaw,
        y + body_x * sin_yaw + body_y * cos_yaw,
    )


def world_to_body(x: float, y: float, yaw: float, world_x: float, world_y: float) -> Point:
    dx = world_x - x
    dy = world_y - y
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    return (dx * cos_yaw + dy * sin_yaw, -dx * sin_yaw + dy * cos_yaw)


def _as_point(item: Any) -> Point:
    if isinstance(item, dict):
        px = _finite(item.get("x"))
        py = _finite(item.get("y"))
    elif isinstance(item, (tuple, list)) and len(item) >= 2:
        px = _finite(item[0])
        py = _finite(item[1])
    else:
        raise ValueError("感知点必须是 (x, y) 或带 x/y 的对象，收到 {!r}".format(item))
    if px is None or py is None:
        raise ValueError("感知点坐标不是有限数值：{!r}".format(item))
    return (px, py)


def _segment_between_blocked(
    points: Sequence[Any],
    start: Point,
    end: Point,
    margin_m: float,
) -> bool:
    for item in points:
        px, py = _as_point(item)
        if _point_segment_distance(px, py, start[0], start[1], end[0], end[1]) < margin_m:
            return True
    return False


def _point_segment_distance(px: float, py: float, x1: float, y1: float, x2: float, y2: float) -> float:
    vx = x2 - x1
    vy = y2 - y1
    length_sq = vx * vx + vy * vy
    if length_sq <= 1e-12:
        return math.hypot(px - x1, py - y1)
    scale = ((px - x1) * vx + (py - y1) * vy) / length_sq
    if scale < 0.0:
        scale = 0.0
    elif scale > 1.0:
        scale = 1.0
    return math.hypot(px - (x1 + scale * vx), py - (y1 + scale * vy))


def segment_blocked(
    points: Sequence[Any],
    body_x: float,
    body_y: float,
    *,
    margin_m: float,
    lookahead_m: Optional[float] = None,
) -> bool:
    """机体原点到绕行点的线段是否离已知障碍点太近。

    ``lookahead_m`` 只检查前方这一段（用于"当前指令被 T0 挡住"），
    ``None`` 检查整段（用于挑选绕行点）。
    """
    length = math.hypot(body_x, body_y)
    if length <= 1e-6:
        return False
    reach = length if lookahead_m is None else min(length, max(0.0, lookahead_m))
    end_x = body_x * reach / length
    end_y = body_y * reach / length
    for item in points:
        px, py = _as_point(item)
        if _point_segment_distance(px, py, 0.0, 0.0, end_x, end_y) < margin_m:
            return True
    return False


@dataclass(frozen=True)
class BodySectors:
    """三个扇区的最近障碍距离（米）。``None`` 表示该扇区未知，不是"无限远"。"""

    front_m: Optional[float]
    left_m: Optional[float]
    right_m: Optional[float]
    max_range_m: float = 3.0
    source: str = "given"
    known: bool = True

    def to_dict(self) -> Dict[str, Any]:
        return {
            "front_m": self.front_m,
            "left_m": self.left_m,
            "right_m": self.right_m,
            "max_range_m": self.max_range_m,
            "source": self.source,
            "known": self.known,
        }


def sectors_from_points(
    points: Sequence[Any],
    *,
    max_range_m: float = 3.0,
    min_range_m: float = 0.12,
    front_half_deg: float = 28.0,
    side_center_deg: float = 78.0,
    side_half_deg: float = 28.0,
) -> BodySectors:
    """把机体坐标点收成前/左/右最近距离。

    空序列表示"这帧有扫描、但量程内没有回波"，三个扇区都记为 ``max_range_m``。
    没有扫描必须传 ``None`` 给规划器，不要传空列表冒充。
    角度 0 为前方，正值为左侧。
    """
    if max_range_m <= min_range_m:
        raise ValueError("max_range_m 必须大于 min_range_m")
    front: Optional[float] = None
    left: Optional[float] = None
    right: Optional[float] = None
    for item in points:
        px, py = _as_point(item)
        distance = math.hypot(px, py)
        if distance < min_range_m or distance > max_range_m:
            continue
        bearing = math.degrees(math.atan2(py, px))
        if abs(bearing) <= front_half_deg:
            front = distance if front is None else min(front, distance)
        if abs(_wrap_deg(bearing - side_center_deg)) <= side_half_deg:
            left = distance if left is None else min(left, distance)
        if abs(_wrap_deg(bearing + side_center_deg)) <= side_half_deg:
            right = distance if right is None else min(right, distance)
    return BodySectors(
        front_m=max_range_m if front is None else front,
        left_m=max_range_m if left is None else left,
        right_m=max_range_m if right is None else right,
        max_range_m=max_range_m,
        source="points",
        known=True,
    )


@dataclass(frozen=True)
class DetourObservation:
    """一帧绕行输入。位姿或感知缺失就保持 None，规划器不会补默认空旷。"""

    follow: FollowObservation
    x: Optional[float] = None
    y: Optional[float] = None
    yaw: Optional[float] = None
    points: Optional[Sequence[Any]] = None
    sectors: Optional[BodySectors] = None
    tag_angle_deg: Optional[float] = None

    def pose(self) -> Optional[Tuple[float, float, float]]:
        x = _finite(self.x)
        y = _finite(self.y)
        yaw = _finite(self.yaw)
        if x is None or y is None or yaw is None:
            return None
        return (x, y, yaw)

    def tag_bearing_deg(self) -> Optional[float]:
        override = _finite(self.tag_angle_deg)
        if override is not None:
            return override
        return self.follow.angle_deg()


@dataclass(frozen=True)
class BypassPlan:
    """规划结果。``bypass`` 才带绕行点；其余都不该产生运动命令。"""

    kind: str
    reason: str
    side: Optional[str] = None
    body_x: Optional[float] = None
    body_y: Optional[float] = None
    sectors: Optional[BodySectors] = None

    def to_dict(self) -> Dict[str, Any]:
        return {
            "kind": self.kind,
            "reason": self.reason,
            "side": self.side,
            "body_x": self.body_x,
            "body_y": self.body_y,
            "sectors": None if self.sectors is None else self.sectors.to_dict(),
        }


@dataclass
class FollowDetourDecision:
    """监督器决策之上的一条动作。``command`` 是 ``follow.set`` 参数，不是速度。"""

    state: str
    action: str
    reason: str
    details: Dict[str, Any] = field(default_factory=dict)
    command: Optional[Dict[str, Any]] = None
    writes_velocity: bool = False
    bypasses_t0: bool = False

    def to_dict(self) -> Dict[str, Any]:
        return {
            "state": self.state,
            "action": self.action,
            "reason": self.reason,
            "details": self.details,
            "command": self.command,
            "writes_velocity": self.writes_velocity,
            "bypasses_t0": self.bypasses_t0,
        }


_MODE_IDS = {
    "STOP": 0,
    "FOLLOWING": 1,
    "ROAMING": 2,
    "NAV_TO_POINT": 3,
    "COME_TO_ME": 4,
    "WALK": 5,
    "SYNC_SEMANTIC_NAV": 6,
    "ASYNC_SEMANTIC_NAV": 7,
    "ACCOMPANY": 8,
    "CIVIC_NAV": 9,
}


def _mode_id(mode: Any) -> int:
    if isinstance(mode, int) and not isinstance(mode, bool) and mode in _MODE_IDS.values():
        return mode
    if isinstance(mode, str) and mode in _MODE_IDS:
        return _MODE_IDS[mode]
    return _MODE_IDS["FOLLOWING"]


def _follow_command(mode: Any, **extra: Any) -> Dict[str, Any]:
    mode_id = _mode_id(mode)
    names = {value: key for key, value in _MODE_IDS.items()}
    command: Dict[str, Any] = {
        "target_state": 1 if mode_id != 0 else 0,
        "mode": mode_id,
        "mode_name": names.get(mode_id, "FOLLOWING"),
        "pre_check": False,
    }
    command.update(extra)
    return command


def _stop_command() -> Dict[str, Any]:
    return {
        "target_state": 0,
        "mode": 0,
        "mode_name": "STOP",
        "pre_check": False,
    }


class DetourPlanner:
    """纯函数式绕行点选择。不保存跟随状态，不发命令。"""

    def __init__(
        self,
        *,
        stuck_radius_m: float = 0.08,
        front_blocked_m: float = 0.8,
        side_clear_m: float = 0.7,
        body_margin_m: float = 0.28,
        close_enough_m: float = 0.8,
        max_range_m: float = 3.0,
        forwards_m: Sequence[float] = (0.0, 0.2, 0.4),
        laterals_m: Sequence[float] = (0.75, 1.05, 1.35),
    ) -> None:
        self.stuck_radius_m = float(stuck_radius_m)
        self.front_blocked_m = float(front_blocked_m)
        self.side_clear_m = float(side_clear_m)
        self.body_margin_m = float(body_margin_m)
        self.close_enough_m = float(close_enough_m)
        self.max_range_m = float(max_range_m)
        self.forwards_m = tuple(float(item) for item in forwards_m)
        self.laterals_m = tuple(float(item) for item in laterals_m)

    def plan(
        self,
        obs: DetourObservation,
        *,
        displacement_m: Optional[float],
        window_ready: bool,
        avoid_side: Optional[str] = None,
    ) -> BypassPlan:
        sectors = self._sectors(obs)
        if sectors is None:
            return BypassPlan("unknown", "perception_missing")
        if obs.pose() is None:
            return BypassPlan("unknown", "pose_missing", sectors=sectors)
        if not window_ready or displacement_m is None:
            return BypassPlan("hold", "pose_window_short", sectors=sectors)
        distance = obs.follow.distance()
        if distance is None:
            return BypassPlan("hold", "tag_distance_missing", sectors=sectors)
        if distance <= self.close_enough_m:
            return BypassPlan("hold", "close_enough", sectors=sectors)
        if displacement_m > self.stuck_radius_m:
            return BypassPlan("hold", "moving", sectors=sectors)
        if not self._path_blocked(obs, sectors):
            if sectors.front_m is None and obs.points is None:
                return BypassPlan("unknown", "front_unknown", sectors=sectors)
            return BypassPlan("hold", "path_clear", sectors=sectors)
        choice = self._choose(obs, sectors, avoid_side=avoid_side)
        if choice is None:
            return BypassPlan("no_bypass", "sides_not_clear", sectors=sectors)
        side, body_x, body_y = choice
        return BypassPlan(
            "bypass",
            "blocked_ahead_side_clear",
            side=side,
            body_x=body_x,
            body_y=body_y,
            sectors=sectors,
        )

    def _tag_body(self, obs: DetourObservation) -> Optional[Point]:
        distance = obs.follow.distance()
        bearing = obs.tag_bearing_deg()
        if distance is None or bearing is None or distance <= 0.0:
            return None
        radians = math.radians(bearing)
        return (distance * math.cos(radians), distance * math.sin(radians))

    def _path_blocked(self, obs: DetourObservation, sectors: BodySectors) -> bool:
        """当前要去的方向是否被挡住。

        有点云时看机体原点到标签的线段，不看机头正前方：绕行途中机头可能已经
        转到侧面，正前方空不代表去标签的路是通的。没有点云时才退回前向扇区。
        """
        tag = self._tag_body(obs)
        if obs.points is not None and tag is not None:
            return segment_blocked(
                obs.points, tag[0], tag[1], margin_m=self.body_margin_m
            )
        front = sectors.front_m
        if front is None:
            return False
        return front < self.front_blocked_m

    def _sectors(self, obs: DetourObservation) -> Optional[BodySectors]:
        if obs.sectors is not None:
            return obs.sectors if obs.sectors.known else None
        if obs.points is None:
            return None
        return sectors_from_points(obs.points, max_range_m=self.max_range_m)

    def _choose(
        self,
        obs: DetourObservation,
        sectors: BodySectors,
        *,
        avoid_side: Optional[str],
    ) -> Optional[Tuple[str, float, float]]:
        points = obs.points
        bearing = obs.tag_bearing_deg()
        tag_body = self._tag_body(obs)
        best: Optional[Tuple[float, str, float, float]] = None
        for side, sign, clearance in (
            ("left", 1.0, sectors.left_m),
            ("right", -1.0, sectors.right_m),
        ):
            if side == avoid_side or clearance is None:
                continue
            for forward in self.forwards_m:
                if forward > clearance:
                    continue
                # 纯侧移（forward=0）不占用前方净空；向前的分量必须落在前方障碍之前。
                if (
                    forward > 0.0
                    and sectors.front_m is not None
                    and forward >= max(0.05, sectors.front_m - self.body_margin_m)
                ):
                    continue
                for lateral in self.laterals_m:
                    if lateral + self.body_margin_m > clearance:
                        continue
                    if lateral < self.side_clear_m * 0.8:
                        continue
                    body_x = forward
                    body_y = sign * lateral
                    if points is not None and segment_blocked(
                        points, body_x, body_y, margin_m=self.body_margin_m
                    ):
                        continue
                    if (
                        points is not None
                        and tag_body is not None
                        and _segment_between_blocked(
                            points,
                            (body_x, body_y),
                            tag_body,
                            self.body_margin_m,
                        )
                    ):
                        continue
                    score = self._score(side, bearing, clearance, body_x, body_y)
                    if best is None or score > best[0]:
                        best = (score, side, body_x, body_y)
        if best is None:
            return None
        return (best[1], best[2], best[3])

    def _score(
        self,
        side: str,
        bearing_deg: Optional[float],
        clearance: float,
        body_x: float,
        body_y: float,
    ) -> float:
        # 有标签方位时偏向标签那一侧；没有就偏向更空的一侧。距离短优先，避免绕太远。
        alignment = 0.0
        if bearing_deg is not None:
            alignment = bearing_deg if side == "left" else -bearing_deg
        return alignment * 0.02 + clearance * 0.15 - math.hypot(body_x, body_y)


class FollowDetourSession:
    """把 :class:`FollowSupervisor` 和 :class:`DetourPlanner` 合成一条可执行决策。

    优先级：手持心跳丢失、监督器的停止/降级、然后才是绕行。绕行进行中一旦不再
    处于 ``FOLLOWING``（标签掉线、姿态不对），立刻给出 ``target_state=0``，
    不把绕行点走完。官方跟随没有 deadman，SSH 断开不会自己停；本会话留下
    ``heartbeat_timeout_s``，以后手持端掉线时由仍在跑的这一侧发停止。

    调用方负责执行 ``command`` 并在受理后调用 ``confirm_enabled`` /
    ``confirm_disabled``。本类不连接设备。
    """

    def __init__(
        self,
        supervisor: Optional[FollowSupervisor] = None,
        planner: Optional[DetourPlanner] = None,
        *,
        stuck_after_s: float = 1.0,
        detour_timeout_s: float = 8.0,
        arrive_m: float = 0.12,
        retry_after_s: float = 2.5,
        max_detours: int = 3,
        heartbeat_timeout_s: Optional[float] = None,
        blocked_lookahead_m: float = 0.45,
    ) -> None:
        self.supervisor = supervisor if supervisor is not None else FollowSupervisor()
        self.planner = planner if planner is not None else DetourPlanner()
        self.stuck_after_s = float(stuck_after_s)
        self.detour_timeout_s = float(detour_timeout_s)
        self.arrive_m = float(arrive_m)
        self.retry_after_s = float(retry_after_s)
        self.max_detours = int(max_detours)
        self.heartbeat_timeout_s = None if heartbeat_timeout_s is None else float(heartbeat_timeout_s)
        self.blocked_lookahead_m = float(blocked_lookahead_m)

        self._heartbeat_at: Optional[float] = None
        self._trail: List[Tuple[float, float, float]] = []
        self._phase = "follow"
        self._goal_world: Optional[Point] = None
        self._detour_side: Optional[str] = None
        self._detour_since: Optional[float] = None
        self._detour_count = 0
        self._cooldown_until: Optional[float] = None
        self._avoid_side: Optional[str] = None
        self.history: List[FollowDetourDecision] = []

    def note_heartbeat(self, now: float) -> None:
        """手持端或本机循环还活着。没调用过就不计超时。"""
        self._heartbeat_at = float(now)

    def confirm_enabled(self) -> None:
        self.supervisor.confirm_enabled()

    def confirm_disabled(self, *, reason: str = "") -> None:
        self._clear_detour()
        self.supervisor.confirm_disabled(reason=reason)

    def reset(self) -> None:
        self.supervisor.reset()
        self._heartbeat_at = None
        self._trail.clear()
        self._clear_detour()
        self._detour_count = 0
        self._cooldown_until = None
        self._avoid_side = None

    def step(self, obs: DetourObservation) -> FollowDetourDecision:
        now = obs.follow.now
        self._remember(obs)
        if self._heartbeat_blocks(now):
            if self._motion_latched():
                return self._emit(
                    STATE_STOPPING,
                    ACTION_DISABLE,
                    "手持心跳超时，下发 target_state=0",
                    {"heartbeat_timeout_s": self.heartbeat_timeout_s},
                    _stop_command(),
                )
            return self._emit(STATE_IDLE, ACTION_WAIT, "手持心跳缺失，不下发跟随", {})

        base = self.supervisor.step(obs.follow)
        if base.action in (ACTION_DISABLE, ACTION_STOP):
            self._clear_detour()
            command = _stop_command() if base.action == ACTION_DISABLE else {
                "target_state": 0,
                "mode": 0,
                "mode_name": "STOP",
                "pre_check": False,
                "also_safe_stop": True,
            }
            return self._emit(base.state, base.action, base.reason, base.details, command)

        if base.action == ACTION_ENABLE:
            self._clear_detour()
            return self._emit(
                base.state,
                base.action,
                base.reason,
                base.details,
                _follow_command(self.supervisor.mode or "FOLLOWING"),
            )

        if base.state != STATE_FOLLOWING:
            if self._phase == "detour":
                return self._emit(
                    STATE_STOPPING,
                    ACTION_DISABLE,
                    "绕行中离开 FOLLOWING（{}），停止而不是把绕行点走完".format(base.reason),
                    {"supervisor_state": base.state, "supervisor_action": base.action},
                    _stop_command(),
                )
            return self._emit(base.state, base.action, base.reason, base.details)

        if self._phase == "detour":
            return self._step_detour(obs, now)

        if self._cooldown_until is not None and now < self._cooldown_until:
            return self._emit(base.state, base.action, base.reason, base.details)
        if self._detour_count >= self.max_detours:
            return self._emit(
                base.state,
                ACTION_YIELD,
                "绕行次数已用完，把卡住留给 T0",
                {"max_detours": self.max_detours},
            )

        avoid = None
        if (
            self._avoid_side is not None
            and self._cooldown_until is not None
            and now < self._cooldown_until + self.retry_after_s
        ):
            avoid = self._avoid_side
        plan = self.planner.plan(
            obs,
            displacement_m=self._displacement(now, self.stuck_after_s),
            window_ready=self._window_ready(now, self.stuck_after_s),
            avoid_side=avoid,
        )
        if plan.kind == "bypass" and plan.body_x is not None and plan.body_y is not None:
            return self._begin_detour(obs, plan, now)
        if plan.kind == "no_bypass":
            return self._emit(
                base.state,
                ACTION_YIELD,
                "前方挡住且没有安全的侧面，T0 继续保持停住",
                {"plan": plan.to_dict()},
            )
        return self._emit(base.state, base.action, base.reason, dict(base.details, plan=plan.to_dict()))

    # -- 内部 --------------------------------------------------------------
    def _motion_latched(self) -> bool:
        return bool(self.supervisor._enable_sent and not self.supervisor._off_sent)

    def _heartbeat_blocks(self, now: float) -> bool:
        timeout = self.heartbeat_timeout_s
        if timeout is None or self._heartbeat_at is None:
            return False
        return now - self._heartbeat_at > timeout

    def _remember(self, obs: DetourObservation) -> None:
        pose = obs.pose()
        if pose is None:
            return
        self._trail.append((obs.follow.now, pose[0], pose[1]))
        horizon = obs.follow.now - max(self.stuck_after_s, self.detour_timeout_s) - 1.0
        if len(self._trail) > 8:
            self._trail = [item for item in self._trail if item[0] >= horizon]

    def _window_ready(self, now: float, window_s: float) -> bool:
        samples = [item for item in self._trail if now - window_s <= item[0] <= now]
        if len(samples) < 2:
            return False
        return now - samples[0][0] >= window_s * 0.8

    def _displacement(self, now: float, window_s: float) -> Optional[float]:
        samples = [item for item in self._trail if now - window_s <= item[0] <= now]
        if len(samples) < 2:
            return None
        origin_x, origin_y = samples[0][1], samples[0][2]
        return max(math.hypot(item[1] - origin_x, item[2] - origin_y) for item in samples)

    def _clear_detour(self) -> None:
        self._phase = "follow"
        self._goal_world = None
        self._detour_side = None
        self._detour_since = None

    def _begin_detour(self, obs: DetourObservation, plan: BypassPlan, now: float) -> FollowDetourDecision:
        pose = obs.pose()
        assert pose is not None and plan.body_x is not None and plan.body_y is not None
        world = body_to_world(pose[0], pose[1], pose[2], plan.body_x, plan.body_y)
        self._phase = "detour"
        self._goal_world = world
        self._detour_side = plan.side
        self._detour_since = now
        self._detour_count += 1
        self._avoid_side = None
        command = _follow_command(
            "NAV_TO_POINT",
            x=round(plan.body_x, 3),
            y=round(plan.body_y, 3),
            yaw=0.0,
            goal_frame="local",
        )
        return self._emit(
            STATE_DETOURING,
            ACTION_DETOUR,
            "前方挡住、{}侧可过，把绕行点交给官方 NAV_TO_POINT（local）".format(
                "左" if plan.side == "left" else "右"
            ),
            {
                "plan": plan.to_dict(),
                "world_goal": {"x": world[0], "y": world[1]},
                "note": (
                    "命令走 /function/following，T0 仍可否决。"
                    "NAV_TO_POINT 在 2026-12-02 实机上受理后即停，这里不是实机绕行成功的证据。"
                ),
            },
            command,
        )

    def _step_detour(self, obs: DetourObservation, now: float) -> FollowDetourDecision:
        goal = self._goal_world
        pose = obs.pose()
        if goal is not None and pose is not None:
            if math.hypot(pose[0] - goal[0], pose[1] - goal[1]) <= self.arrive_m:
                self._clear_detour()
                return self._emit(
                    STATE_FOLLOWING,
                    ACTION_RESUME,
                    "已到绕行点附近，交回官方 FOLLOWING",
                    {"world_goal": {"x": goal[0], "y": goal[1]}},
                    _follow_command(self.supervisor.mode or "FOLLOWING"),
                )
        if self._detour_since is not None and now - self._detour_since >= self.detour_timeout_s:
            return self._abort(now, "绕行超时，交回官方跟随，不再推这条点")
        if self._detour_held(obs, now):
            return self._abort(now, "绕行方向也被挡住，T0 优先，交回官方跟随")
        return self._emit(
            STATE_DETOURING,
            ACTION_WAIT,
            "绕行命令已给出，等位姿靠近绕行点",
            {"world_goal": None if goal is None else {"x": goal[0], "y": goal[1]}},
        )

    def _detour_held(self, obs: DetourObservation, now: float) -> bool:
        if self._detour_since is None or now - self._detour_since < self.stuck_after_s:
            return False
        if not self._window_ready(now, self.stuck_after_s):
            return False
        displacement = self._displacement(now, self.stuck_after_s)
        if displacement is None or displacement > self.planner.stuck_radius_m:
            return False
        if obs.points is None or obs.pose() is None or self._goal_world is None:
            return False
        pose = obs.pose()
        assert pose is not None
        body = world_to_body(pose[0], pose[1], pose[2], self._goal_world[0], self._goal_world[1])
        return segment_blocked(
            obs.points,
            body[0],
            body[1],
            margin_m=self.planner.body_margin_m,
            lookahead_m=self.blocked_lookahead_m,
        )

    def _abort(self, now: float, reason: str) -> FollowDetourDecision:
        self._avoid_side = self._detour_side or self._avoid_side
        self._cooldown_until = now + self.retry_after_s
        self._clear_detour()
        return self._emit(
            STATE_FOLLOWING,
            ACTION_RESUME,
            reason,
            {"avoid_side": self._avoid_side},
            _follow_command(self.supervisor.mode or "FOLLOWING"),
        )

    def _emit(
        self,
        state: str,
        action: str,
        reason: str,
        details: Optional[Dict[str, Any]] = None,
        command: Optional[Dict[str, Any]] = None,
    ) -> FollowDetourDecision:
        decision = FollowDetourDecision(
            state=state,
            action=action,
            reason=reason,
            details=dict(details or {}),
            command=command,
            writes_velocity=False,
            bypasses_t0=False,
        )
        if decision.writes_velocity or decision.bypasses_t0:
            raise RuntimeError("绕行决策不允许写速度或绕过 T0")
        self.history.append(decision)
        return decision
