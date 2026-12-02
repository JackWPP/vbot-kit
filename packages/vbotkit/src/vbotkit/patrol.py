"""巡检路线执行器（宿主侧，可离线测试）。

设计约束：
- 路线是**用户自己的点位表**（标签名 → 世界坐标），因为公开接口没有"标签名解析"
  服务；点位必须来自建图/定位后的实测坐标，不能猜。
- 每个点位只下发一次 ``nav.go_to``；``follow/nav`` 类服务只返回"受理"，
  **没有到达终态**，所以报告里只写 ``commanded`` / ``failed``，绝不写"已到达"。
- 采集（拍照）失败不掩盖：记录失败阶段与错误，继续下一个点（默认）或按策略中止。
- 报告是纯 JSON，可归档、可复跑对比。
"""

from __future__ import annotations

import json
import os
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional

from .errors import Code, Stage, VbotError

__all__ = [
    "RouteError",
    "Route",
    "Waypoint",
    "PatrolResult",
    "PatrolRunner",
    "load_route",
    "validate_route",
]


class RouteError(VbotError):
    """路线文件不合法（本地错误，不涉及设备）。"""

    def __init__(self, message: str, *, hint: str = "") -> None:
        super().__init__(Code.BAD_REQUEST, message, stage=Stage.LOCAL, hint=hint)


@dataclass(frozen=True)
class Waypoint:
    name: str
    x: float
    y: float
    yaw: float = 0.0
    dwell_s: float = 0.0
    photo: bool = False
    note: str = ""

    def to_dict(self) -> Dict[str, Any]:
        return {
            "name": self.name,
            "x": self.x,
            "y": self.y,
            "yaw": self.yaw,
            "dwell_s": self.dwell_s,
            "photo": self.photo,
            "note": self.note,
        }


@dataclass(frozen=True)
class Route:
    map_name: str
    waypoints: List[Waypoint]
    name: str = "route"

    def to_dict(self) -> Dict[str, Any]:
        return {
            "name": self.name,
            "map_name": self.map_name,
            "waypoints": [wp.to_dict() for wp in self.waypoints],
        }


def _number(value: Any, field_name: str, *, where: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise RouteError("{}：{} 必须是数字".format(where, field_name))
    value = float(value)
    if value != value or value in (float("inf"), float("-inf")):
        raise RouteError("{}：{} 不能是 NaN/Inf".format(where, field_name))
    return value


def validate_route(raw: Any) -> Route:
    """校验路线结构；字段缺失/类型不对都报 RouteError，不做默认猜测。"""
    if not isinstance(raw, dict):
        raise RouteError("路线必须是 JSON 对象")
    map_name = raw.get("map_name")
    if not isinstance(map_name, str) or not map_name.strip():
        raise RouteError("路线缺少 map_name（点位坐标属于哪张地图）", hint="先建图/定位，再记录点位")
    if not all(ch.isalnum() or ch in ("_", "-") for ch in map_name):
        raise RouteError("map_name 只允许字母、数字、下划线、连字符")
    name = raw.get("name") or "route"
    if not isinstance(name, str):
        raise RouteError("name 必须是字符串")
    items = raw.get("waypoints")
    if not isinstance(items, list) or not items:
        raise RouteError("waypoints 必须是非空数组")

    waypoints: List[Waypoint] = []
    seen = set()
    for index, item in enumerate(items):
        where = "waypoints[{}]".format(index)
        if not isinstance(item, dict):
            raise RouteError("{} 必须是对象".format(where))
        wp_name = item.get("name")
        if not isinstance(wp_name, str) or not wp_name.strip():
            raise RouteError("{} 缺少 name".format(where))
        if wp_name in seen:
            raise RouteError("点位名重复：{}".format(wp_name))
        seen.add(wp_name)
        x = _number(item.get("x"), "x", where=where)
        y = _number(item.get("y"), "y", where=where)
        yaw = _number(item.get("yaw", 0.0), "yaw", where=where)
        dwell = _number(item.get("dwell_s", 0.0), "dwell_s", where=where)
        if dwell < 0:
            raise RouteError("{}：dwell_s 不能为负".format(where))
        photo = item.get("photo", False)
        if not isinstance(photo, bool):
            raise RouteError("{}：photo 必须是布尔值".format(where))
        note = item.get("note", "")
        if not isinstance(note, str):
            raise RouteError("{}：note 必须是字符串".format(where))
        waypoints.append(
            Waypoint(name=wp_name, x=x, y=y, yaw=yaw, dwell_s=dwell, photo=photo, note=note)
        )
    return Route(map_name=map_name, waypoints=waypoints, name=name)


def load_route(path: str) -> Route:
    """从 JSON 文件读取路线；解析失败按本地错误处理，不连接设备。"""
    try:
        with open(path, "r", encoding="utf-8") as handle:
            raw = json.load(handle)
    except FileNotFoundError:
        raise RouteError("路线文件不存在：{}".format(path))
    except (OSError, json.JSONDecodeError) as exc:
        raise RouteError("读取路线失败：{}".format(exc))
    return validate_route(raw)


@dataclass
class PatrolResult:
    route: Route
    started_at: float
    finished_at: Optional[float] = None
    waypoints: List[Dict[str, Any]] = field(default_factory=list)
    aborted_reason: Optional[str] = None

    def summary(self) -> Dict[str, Any]:
        commanded = sum(1 for item in self.waypoints if item.get("status") == "commanded")
        failed = sum(1 for item in self.waypoints if item.get("status") == "failed")
        photos = sum(1 for item in self.waypoints if item.get("photo_path"))
        return {
            "total": len(self.route.waypoints),
            "commanded": commanded,
            "failed": failed,
            "photos": photos,
            "aborted_reason": self.aborted_reason,
            "duration_s": None
            if self.finished_at is None
            else round(self.finished_at - self.started_at, 3),
        }

    def to_dict(self) -> Dict[str, Any]:
        return {
            "route": self.route.to_dict(),
            "started_at": self.started_at,
            "finished_at": self.finished_at,
            "summary": self.summary(),
            "waypoints": self.waypoints,
        }

    def write(self, path: str) -> str:
        directory = os.path.dirname(os.path.abspath(path))
        os.makedirs(directory, exist_ok=True)
        with open(path, "w", encoding="utf-8") as handle:
            json.dump(self.to_dict(), handle, ensure_ascii=False, indent=2)
            handle.write("\n")
        return path


class PatrolRunner:
    """按路线逐点执行；每一步都记录真实结果，不把"受理"写成"到达"。

    ``device`` 需要提供：
    - ``go_to(x, y, yaw=..., stop_distance=...)``（SDK Device）
    - ``camera.photo(save_to=..., timeout=...)``（可选，只有 ``photo=true`` 的点用）
    """

    def __init__(
        self,
        device: Any,
        route: Route,
        *,
        outdir: Optional[str] = None,
        clock: Callable[[], float] = time.time,
        sleep: Callable[[float], None] = time.sleep,
        max_consecutive_failures: int = 2,
        stop_distance: Optional[float] = None,
    ) -> None:
        self.device = device
        self.route = route
        self.outdir = outdir
        self.clock = clock
        self.sleep = sleep
        self.max_consecutive_failures = int(max_consecutive_failures)
        self.stop_distance = stop_distance
        self._consecutive_failures = 0

    def run(self) -> PatrolResult:
        result = PatrolResult(route=self.route, started_at=self.clock())
        for index, waypoint in enumerate(self.route.waypoints):
            record = self._visit(index, waypoint)
            result.waypoints.append(record)
            if record["status"] == "failed":
                self._consecutive_failures += 1
                if self._consecutive_failures >= self.max_consecutive_failures:
                    result.aborted_reason = (
                        "连续 {} 个点位失败，中止巡检（最后失败：{}）".format(
                            self._consecutive_failures, waypoint.name
                        )
                    )
                    break
            else:
                self._consecutive_failures = 0
        result.finished_at = self.clock()
        return result

    # -- 内部 -------------------------------------------------------------
    def _visit(self, index: int, waypoint: Waypoint) -> Dict[str, Any]:
        started = self.clock()
        record: Dict[str, Any] = {
            "index": index,
            "name": waypoint.name,
            "target": {"x": waypoint.x, "y": waypoint.y, "yaw": waypoint.yaw},
            "status": "pending",
            "completion": "commanded_only",
            "note": "nav 只返回受理，没有到达终态；到达与否需现场/后续状态确认",
            "error": None,
            "photo_path": None,
        }
        try:
            args: Dict[str, Any] = {"yaw": waypoint.yaw}
            if self.stop_distance is not None:
                args["stop_distance"] = self.stop_distance
            response = self.device.go_to(waypoint.x, waypoint.y, **args)
            record["response"] = _compact(response)
            record["status"] = "commanded"
        except VbotError as exc:
            record["status"] = "failed"
            record["error"] = {"stage": exc.stage, "code": exc.code.value if hasattr(exc.code, "value") else str(exc.code), "message": str(exc)}
            record["elapsed_ms"] = int((self.clock() - started) * 1000)
            return record

        if waypoint.dwell_s:
            self.sleep(waypoint.dwell_s)

        if waypoint.photo:
            record["photo_path"], record["photo_error"] = self._capture(waypoint)

        record["elapsed_ms"] = int((self.clock() - started) * 1000)
        return record

    def _capture(self, waypoint: Waypoint) -> Any:
        if self.outdir is None:
            return None, {"message": "未指定 --output，跳过拍照"}
        try:
            directory = os.path.join(self.outdir, _safe_name(waypoint.name))
            result = self.device.camera.photo(save_to=directory, timeout=10.0)
        except VbotError as exc:
            return None, {
                "stage": exc.stage,
                "code": exc.code.value if hasattr(exc.code, "value") else str(exc.code),
                "message": str(exc),
            }
        path = result.get("path")
        return path, None


def _safe_name(name: str) -> str:
    cleaned = "".join(ch if ch.isalnum() or ch in ("_", "-") else "_" for ch in name)
    return cleaned or "waypoint"


def _compact(value: Any) -> Any:
    """把设备响应压到报告里能放下的形状（去掉大载荷）。"""
    if not isinstance(value, dict):
        return value
    compact: Dict[str, Any] = {}
    for key, item in value.items():
        if isinstance(item, (bytes, bytearray)):
            compact[key] = {"bytes_len": len(item)}
        elif isinstance(item, str) and len(item) > 200:
            compact[key] = item[:200] + "…"
        elif isinstance(item, dict):
            compact[key] = _compact(item)
        else:
            compact[key] = item
    return compact
