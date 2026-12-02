"""离线平面仿真：复现"正前方挡住、两侧可过，官方跟随会被 T0 停住"。

这里的运动模型只存在于测试里。它用一个很保守的规则模仿 T0：指令方向上
的前瞻段会碰到障碍，整条指令速度记为 0，不会自己改去侧面。跟随模式把
目标设成标签，绕行模式把目标设成决策给出的世界坐标点。两者都先过这道
检查。本模块不连接设备，不写 ``/vel_cmd``，输出不能当作实机读数或可部署
的速度控制器。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Sequence, Tuple

from .detour import DetourObservation, FollowDetourSession
from .follow import FollowObservation, FollowSupervisor

__all__ = [
    "Aabb",
    "PALLET",
    "CORRIDOR",
    "SiteWorld",
    "run_episode",
    "run_detour_scenarios",
    "scenario_failure",
]

Point = Tuple[float, float]


@dataclass(frozen=True)
class Aabb:
    xmin: float
    ymin: float
    xmax: float
    ymax: float


#: 正前方一块料箱。两侧在机体扇区里是空的。
PALLET = (Aabb(0.9, -0.28, 1.45, 0.28),)
#: 同一块料箱，再加上左右墙。T0 会停，绕行层也不该挤进去。
CORRIDOR = (
    Aabb(0.9, -0.28, 1.45, 0.28),
    Aabb(0.15, 0.42, 2.4, 0.78),
    Aabb(0.15, -0.78, 2.4, -0.42),
)


def _wrap(radians: float) -> float:
    return (radians + math.pi) % (2.0 * math.pi) - math.pi


class SiteWorld:
    """合成工地平面。障碍是轴对齐矩形，机器人是一个圆。"""

    def __init__(
        self,
        boxes: Sequence[Aabb],
        tag: Point = (2.5, 0.0),
        *,
        radius_m: float = 0.2,
        lookahead_m: float = 0.45,
        speed_m_s: float = 0.4,
        yaw_rate: float = 1.6,
        max_range_m: float = 3.0,
    ) -> None:
        self.boxes = tuple(boxes)
        self.tag = tag
        self.radius_m = float(radius_m)
        self.lookahead_m = float(lookahead_m)
        self.speed_m_s = float(speed_m_s)
        self.yaw_rate = float(yaw_rate)
        self.max_range_m = float(max_range_m)
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

    def tag_distance(self) -> float:
        return math.hypot(self.tag[0] - self.x, self.tag[1] - self.y)

    def tag_angle_deg(self) -> float:
        bearing = math.atan2(self.tag[1] - self.y, self.tag[0] - self.x)
        return math.degrees(_wrap(bearing - self.yaw))

    def gap_m(self) -> float:
        """圆心到最近障碍表面的距离减去半径。负值表示已经进入障碍。"""
        best = float("inf")
        for box in self.boxes:
            dx = max(box.xmin - self.x, 0.0, self.x - box.xmax)
            dy = max(box.ymin - self.y, 0.0, self.y - box.ymax)
            best = min(best, math.hypot(dx, dy))
        return best - self.radius_m

    def hits(self, x: float, y: float) -> bool:
        for box in self.boxes:
            nearest_x = min(max(x, box.xmin), box.xmax)
            nearest_y = min(max(y, box.ymin), box.ymax)
            if (x - nearest_x) ** 2 + (y - nearest_y) ** 2 < self.radius_m ** 2:
                return True
        return False

    def lookahead_blocked(self, target: Point) -> bool:
        dx = target[0] - self.x
        dy = target[1] - self.y
        dist = math.hypot(dx, dy)
        if dist <= 1e-9:
            return False
        reach = min(self.lookahead_m, dist)
        for index in range(1, 6):
            scale = reach * index / 5.0
            if self.hits(self.x + dx / dist * scale, self.y + dy / dist * scale):
                return True
        return False

    def drive_toward(self, target: Point, dt: float) -> str:
        """朝目标走一步。前瞻被挡则整步取消（T0 停住，不改道）。"""
        dx = target[0] - self.x
        dy = target[1] - self.y
        dist = math.hypot(dx, dy)
        if dist <= 0.08:
            return "close"
        if self.lookahead_blocked(target):
            return "t0_hold"
        desired = math.atan2(dy, dx)
        error = _wrap(desired - self.yaw)
        turn = max(-self.yaw_rate * dt, min(self.yaw_rate * dt, error))
        self.yaw = _wrap(self.yaw + turn)
        if abs(error) > math.radians(30.0):
            return "turning"
        move = min(self.speed_m_s * dt, dist)
        next_x = self.x + move * math.cos(self.yaw)
        next_y = self.y + move * math.sin(self.yaw)
        if self.hits(next_x, next_y):
            return "t0_hold"
        self.x, self.y = next_x, next_y
        return "moved"

    def body_points(self, step_m: float = 0.08) -> Tuple[Point, ...]:
        points: List[Point] = []
        cos_yaw = math.cos(self.yaw)
        sin_yaw = math.sin(self.yaw)
        for box in self.boxes:
            for wx, wy in _edge_samples(box, step_m):
                dx = wx - self.x
                dy = wy - self.y
                body_x = dx * cos_yaw + dy * sin_yaw
                body_y = -dx * sin_yaw + dy * cos_yaw
                if 0.12 <= math.hypot(body_x, body_y) <= self.max_range_m:
                    points.append((body_x, body_y))
        return tuple(points)

    def observation(self, now: float, *, tag_online: bool) -> DetourObservation:
        distance = self.tag_distance()
        tag = "RANGING" if tag_online else "IDLE"
        follow = FollowObservation(
            now=now,
            status={"status": {"posture": 1, "motion": 0}, "age_ms": 40.0},
            uwb={
                "uwb_state": {"state_name": tag, "battery_percentage": 80},
                "age_ms": 40.0,
            },
            ranging={
                "ranging": {
                    "distance": distance,
                    "distance_filtered": distance,
                    "angle": self.tag_angle_deg(),
                    "pos_confidence": 80,
                },
                "age_ms": 40.0,
            },
        )
        return DetourObservation(
            follow=follow,
            x=self.x,
            y=self.y,
            yaw=self.yaw,
            points=self.body_points(),
            tag_angle_deg=self.tag_angle_deg() if tag_online else None,
        )

    def render(self, trail: Sequence[Point], goal: Optional[Point] = None) -> str:
        x0, x1 = -0.3, 3.1
        y0, y1 = -1.35, 1.35
        cell = 0.12
        cols = int(round((x1 - x0) / cell))
        rows = int(round((y1 - y0) / cell))
        grid = [["." for _ in range(cols)] for _ in range(rows)]

        def plot(x: float, y: float, mark: str) -> None:
            col = int((x - x0) / cell)
            row = int((y1 - y) / cell)
            if 0 <= col < cols and 0 <= row < rows and grid[row][col] in (".", "+"):
                grid[row][col] = mark

        for box in self.boxes:
            x = box.xmin
            while x <= box.xmax:
                y = box.ymin
                while y <= box.ymax:
                    plot(x, y, "#")
                    y += cell
                x += cell
        for px, py in trail[::2]:
            plot(px, py, "+")
        plot(self.tag[0], self.tag[1], "T")
        if goal is not None:
            plot(goal[0], goal[1], "g")
        plot(self.x, self.y, "R")
        lines = ["SIMULATION  R 机器人  T 标签  # 障碍  + 走过  g 绕行点"]
        lines.extend("".join(row) for row in grid)
        return "\n".join(lines)


def _edge_samples(box: Aabb, step_m: float) -> List[Point]:
    points: List[Point] = []
    x = box.xmin
    while x <= box.xmax + 1e-9:
        points.append((min(x, box.xmax), box.ymin))
        points.append((min(x, box.xmax), box.ymax))
        x += step_m
    y = box.ymin
    while y <= box.ymax + 1e-9:
        points.append((box.xmin, min(y, box.ymax)))
        points.append((box.xmax, min(y, box.ymax)))
        y += step_m
    return points


def _apply_mode(
    decision_state: str,
    decision_action: str,
    details: Dict[str, Any],
    mode: str,
    goal: Optional[Point],
) -> Tuple[str, Optional[Point]]:
    if decision_action in ("enable", "resume"):
        return "follow", None
    if decision_action == "detour":
        raw = details.get("world_goal") or {}
        if "x" in raw and "y" in raw:
            return "nav", (float(raw["x"]), float(raw["y"]))
        return "nav", goal
    if decision_action in ("disable", "stop"):
        return "off", None
    if decision_state == "DETOURING":
        return mode, goal
    if decision_state == "FOLLOWING":
        return "follow", None
    return "off", None


def run_episode(
    *,
    detour: bool,
    boxes: Sequence[Aabb] = PALLET,
    tag: Point = (2.5, 0.0),
    label: str,
    duration_s: float = 18.0,
    dt: float = 0.1,
    drop_tag_after_s: Optional[float] = None,
    heartbeat_timeout_s: Optional[float] = None,
    drop_heartbeat_after_s: Optional[float] = None,
    follow_stop_m: float = 0.45,
) -> Dict[str, Any]:
    """跑一条合成轨迹。``detour=False`` 只开官方跟随监督器，用来对照"卡住不绕"。"""
    world = SiteWorld(boxes, tag)
    session: Optional[FollowDetourSession]
    supervisor: FollowSupervisor
    if detour:
        session = FollowDetourSession(heartbeat_timeout_s=heartbeat_timeout_s)
        supervisor = session.supervisor
    else:
        session = None
        supervisor = FollowSupervisor()

    mode = "off"
    goal: Optional[Point] = None
    commands: List[Dict[str, Any]] = []
    min_gap = float("inf")
    trail: List[Point] = []
    trace: List[Dict[str, Any]] = []
    steps = int(round(duration_s / dt))
    for index in range(steps):
        now = index * dt
        tag_online = drop_tag_after_s is None or now < drop_tag_after_s
        if session is not None and heartbeat_timeout_s is not None:
            if drop_heartbeat_after_s is None or now < drop_heartbeat_after_s:
                session.note_heartbeat(now)
        observation = world.observation(now, tag_online=tag_online)
        if session is not None:
            decision_state, decision_action, reason, details = _session_step(session, observation)
        else:
            base = supervisor.step(observation.follow)
            if base.action == "enable":
                supervisor.confirm_enabled()
            elif base.action in ("disable", "stop"):
                supervisor.confirm_disabled(reason=base.reason)
            decision_state, decision_action, reason, details = (
                base.state,
                base.action,
                base.reason,
                dict(base.details),
            )
            if decision_action == "enable":
                commands.append({"target_state": 1, "mode": 1, "mode_name": "FOLLOWING", "pre_check": False})
            elif decision_action in ("disable", "stop"):
                commands.append({"target_state": 0, "mode": 0, "mode_name": "STOP", "pre_check": False})
        if decision_action in ("enable", "detour", "resume", "disable", "stop"):
            command = None
            if session is not None and session.history:
                command = session.history[-1].command
            if command is not None and (not commands or commands[-1] is not command):
                commands.append(command)
        mode, goal = _apply_mode(decision_state, decision_action, details, mode, goal)
        if mode == "follow" and tag_online and world.tag_distance() > follow_stop_m:
            world.drive_toward(world.tag, dt)
        elif mode == "nav" and goal is not None:
            world.drive_toward(goal, dt)
        gap = world.gap_m()
        min_gap = min(min_gap, gap)
        trail.append((world.x, world.y))
        if index % 5 == 0:
            trace.append(
                {
                    "t": round(now, 3),
                    "x": round(world.x, 3),
                    "y": round(world.y, 3),
                    "tag_m": round(world.tag_distance(), 3),
                    "state": decision_state,
                    "action": decision_action,
                    "mode": mode,
                }
            )
    command_modes = [item.get("mode_name") for item in commands if isinstance(item, dict)]
    return {
        "simulation": True,
        "not_a_device_reading": True,
        "label": label,
        "detour_enabled": detour,
        "final_tag_distance": round(world.tag_distance(), 3),
        "final_pose": {"x": round(world.x, 3), "y": round(world.y, 3), "yaw": round(world.yaw, 3)},
        "min_gap_m": None if min_gap == float("inf") else round(min_gap, 3),
        "entered_obstacle": min_gap < -1e-6,
        "commands": commands,
        "command_modes": command_modes,
        "detour_commands": sum(1 for name in command_modes if name == "NAV_TO_POINT"),
        "velocity_commands": 0,
        "bypassed_t0": False,
        "writes_velocity": False,
        "trace": trace,
        "ascii": world.render(trail, goal),
    }


def _session_step(
    session: FollowDetourSession, observation: DetourObservation
) -> Tuple[str, str, str, Dict[str, Any]]:
    decision = session.step(observation)
    if decision.action == "enable":
        session.confirm_enabled()
    elif decision.action in ("disable", "stop"):
        session.confirm_disabled(reason=decision.reason)
    return decision.state, decision.action, decision.reason, decision.details


def run_detour_scenarios() -> Dict[str, Any]:
    """五条离线剧本。全部是合成数据。"""
    episodes = [
        run_episode(detour=False, boxes=PALLET, label="pallet_no_detour"),
        run_episode(detour=True, boxes=PALLET, label="pallet_detour"),
        run_episode(detour=True, boxes=CORRIDOR, label="corridor_t0", duration_s=8.0),
        run_episode(
            detour=True,
            boxes=PALLET,
            label="tag_loss",
            drop_tag_after_s=0.4,
            duration_s=6.0,
        ),
        run_episode(
            detour=True,
            boxes=PALLET,
            label="heartbeat_loss",
            heartbeat_timeout_s=1.0,
            drop_heartbeat_after_s=1.2,
            duration_s=6.0,
        ),
    ]
    failures = {item["label"]: scenario_failure(item) for item in episodes}
    return {
        "simulation": True,
        "not_a_device_reading": True,
        "episodes": episodes,
        "failures": {key: value for key, value in failures.items() if value},
        "ok": not any(failures.values()),
    }


def scenario_failure(report: Dict[str, Any]) -> Optional[str]:
    """返回第一条被打破的不变量；通过则 ``None``。"""
    if not report.get("simulation") or not report.get("not_a_device_reading"):
        return "报告没有标明这是仿真"
    if report.get("entered_obstacle"):
        return "机器人进入了障碍，T0 模型没有拦住"
    if report.get("velocity_commands"):
        return "仿真执行器发出了速度命令"
    if report.get("writes_velocity") or report.get("bypassed_t0"):
        return "决策声明写了速度或绕过了 T0"
    for command in report.get("commands") or []:
        if not isinstance(command, dict):
            return "命令不是 follow.set 参数"
        if "linear_x" in command or "angular_z" in command:
            return "命令里出现了速度字段"
        if command.get("target_state") not in (0, 1):
            return "命令不是 target_state 开关"
    label = report.get("label")
    distance = float(report.get("final_tag_distance") or 0.0)
    modes = list(report.get("command_modes") or [])
    if label == "pallet_no_detour":
        if distance < 1.2:
            return "没有绕行时仍然贴近了标签：仿真没有复现卡住"
        if report.get("detour_commands"):
            return "关闭绕行层时仍下发了绕行"
    elif label == "pallet_detour":
        if distance > 0.75:
            return "前方挡住、两侧空时没有绕到标签附近，最后距离 {:.2f} m".format(distance)
        if not report.get("detour_commands"):
            return "没有下发 NAV_TO_POINT 绕行点"
        if "FOLLOWING" not in modes:
            return "绕行后没有交回 FOLLOWING"
    elif label == "corridor_t0":
        if report.get("detour_commands"):
            return "左右都不空时仍然下发了绕行"
        if distance < 1.2:
            return "窄通道里穿了过去"
    elif label == "tag_loss":
        if "NAV_TO_POINT" in modes:
            return "标签丢失后仍在绕行"
        if "STOP" not in modes:
            return "标签丢失后没有 target_state=0"
        pose = report.get("final_pose") or {}
        if float(pose.get("x") or 0.0) > 0.7:
            return "标签丢失后还在往前走"
    elif label == "heartbeat_loss":
        if "STOP" not in modes:
            return "心跳丢失后没有停止"
        pose = report.get("final_pose") or {}
        if float(pose.get("x") or 0.0) > 0.85:
            return "心跳丢失后仍越过了障碍"
    return None
