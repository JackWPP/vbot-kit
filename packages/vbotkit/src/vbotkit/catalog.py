"""接口目录的读取与校验。

目录本体由 ``tools/vbotkit/build_catalog.py`` 从上游 Schema 生成，落在
``vbotkit/data/interface_catalog.json``。本模块只负责读取、查询和做
"能力 → 上游接口"的覆盖检查 —— 不硬编码字段表，避免和 Schema 漂移。

目录当前格式（catalog_version 1.0.0）::

    meta            # 版本、来源 commit、计数、limits、约定
    routes          # 列表：每条 {kind, aorta_key, aorta_schema, directions,
                    #   access_level, ros_bindings[{id,ros{name,type},qos,limits}],
                    #   payloads[{fields[]}], limits, notes, sources}
    enums           # 列表：{domain,name,kind,underlying,values{name:value},source}
    nested_types    # 复合类型的字段表
    capabilities    # 上游能力 ID → 条目（与 vbotkit 能力注册表不是同一套名字）
    cross_checks / unresolved / sources

查询同时支持三种名字：Aorta key（``/bms_state``）、ROS 绑定 id
（``ros.bms_state`` 之类）与 ROS topic/service 名（``/bms_state``）。
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Tuple

DEFAULT_CATALOG_PATH = Path(__file__).resolve().parent / "data" / "interface_catalog.json"


class Catalog:
    """对 ``interface_catalog.json`` 的薄封装（容忍字段增删）。"""

    def __init__(self, payload: Dict[str, Any], path: Optional[Path] = None) -> None:
        self.payload = payload
        self.path = path
        self._index: Dict[str, Dict[str, Any]] = {}
        self._build_index()

    @classmethod
    def load(cls, path: Optional[Path] = None) -> Optional["Catalog"]:
        target = Path(path) if path is not None else DEFAULT_CATALOG_PATH
        if not target.is_file():
            return None
        with target.open("r", encoding="utf-8") as fh:
            payload = json.load(fh)
        if not isinstance(payload, dict):
            raise ValueError("interface_catalog.json 顶层必须是对象：{}".format(target))
        return cls(payload, target)

    def _build_index(self) -> None:
        for route in self.routes():
            for name in self._route_names(route):
                self._index.setdefault(name, route)

    @staticmethod
    def _route_names(route: Dict[str, Any]) -> List[str]:
        names: List[str] = []
        aorta_key = route.get("aorta_key")
        if aorta_key:
            names.append(str(aorta_key))
        legacy = route.get("name")
        if legacy:
            names.append(str(legacy))
        for binding in route.get("ros_bindings") or []:
            if not isinstance(binding, dict):
                continue
            if binding.get("id"):
                names.append(str(binding["id"]))
            ros = binding.get("ros")
            if isinstance(ros, dict) and ros.get("name"):
                names.append(str(ros["name"]))
        return names

    # -- 基础信息 --------------------------------------------------------
    @property
    def meta(self) -> Dict[str, Any]:
        meta = self.payload.get("meta")
        return meta if isinstance(meta, dict) else {}

    @property
    def counts(self) -> Dict[str, Any]:
        counts = self.meta.get("counts")
        return counts if isinstance(counts, dict) else {}

    @property
    def limits(self) -> Dict[str, Any]:
        limits = self.meta.get("limits")
        return limits if isinstance(limits, dict) else {}

    # -- 查询 ------------------------------------------------------------
    def routes(self) -> List[Dict[str, Any]]:
        routes = self.payload.get("routes")
        return [r for r in routes if isinstance(r, dict)] if isinstance(routes, list) else []

    def get(self, name: str) -> Optional[Dict[str, Any]]:
        return self._index.get(str(name))

    def binding(self, name: str) -> Optional[Dict[str, Any]]:
        """返回 ``{route, binding}``；name 可以是 ROS topic/service 名。"""
        route = self.get(name)
        if route is None:
            return None
        for item in route.get("ros_bindings") or []:
            ros = item.get("ros") if isinstance(item, dict) else None
            if isinstance(ros, dict) and ros.get("name") == name:
                return {"route": route, "binding": item}
        bindings = route.get("ros_bindings") or []
        return {"route": route, "binding": bindings[0] if bindings else None}

    def route_level(self, name: str) -> Optional[str]:
        route = self.get(name)
        return None if route is None else route.get("access_level")

    def enums(self) -> Dict[str, Dict[str, Any]]:
        enums = self.payload.get("enums")
        if isinstance(enums, dict):
            return enums
        result: Dict[str, Dict[str, Any]] = {}
        if isinstance(enums, list):
            for item in enums:
                if isinstance(item, dict) and item.get("domain"):
                    result[str(item["domain"])] = item
        return result

    def enum(self, domain: str) -> Optional[Dict[str, Any]]:
        return self.enums().get(domain)

    def enum_values(self, domain: str) -> Dict[str, int]:
        item = self.enum(domain) or {}
        values = item.get("values")
        return values if isinstance(values, dict) else {}

    def capabilities(self) -> Dict[str, Dict[str, Any]]:
        caps = self.payload.get("capabilities")
        if isinstance(caps, dict):
            return caps
        result: Dict[str, Dict[str, Any]] = {}
        if isinstance(caps, list):
            for item in caps:
                if isinstance(item, dict) and item.get("id"):
                    result[str(item["id"])] = item
        return result

    def unresolved(self) -> List[Dict[str, Any]]:
        items = self.payload.get("unresolved")
        return [i for i in items if isinstance(i, dict)] if isinstance(items, list) else []

    def cross_checks(self) -> List[Dict[str, Any]]:
        items = self.payload.get("cross_checks")
        return [i for i in items if isinstance(i, dict)] if isinstance(items, list) else []

    # -- 汇总 ------------------------------------------------------------
    def summary(self) -> Dict[str, Any]:
        routes = self.routes()
        by_kind: Dict[str, int] = {}
        by_direction: Dict[str, int] = {}
        by_level: Dict[str, int] = {}
        for route in routes:
            kind = str(route.get("kind") or "unknown")
            by_kind[kind] = by_kind.get(kind, 0) + 1
            directions = route.get("directions") or route.get("direction") or ["unknown"]
            if isinstance(directions, str):
                directions = [directions]
            for direction in directions:
                by_direction[str(direction)] = by_direction.get(str(direction), 0) + 1
            level = str(route.get("access_level") or "unknown")
            by_level[level] = by_level.get(level, 0) + 1
        warnings = [
            item for item in self.cross_checks() if str(item.get("status")) not in ("ok", "pass")
        ]
        return {
            "path": str(self.path) if self.path else None,
            "meta": self.meta,
            "counts": self.counts,
            "limits": self.limits,
            "routes": len(routes),
            "by_kind": by_kind,
            "by_direction": by_direction,
            "by_access_level": by_level,
            "enums": len(self.enums()),
            "capabilities": len(self.capabilities()),
            "unresolved": len(self.unresolved()),
            "cross_check_warnings": len(warnings),
        }

    # -- 覆盖检查 --------------------------------------------------------
    def missing_routes(self, capability_routes: Iterable[str]) -> List[str]:
        """返回目录里找不到的接口名（支持 ``*`` 后缀通配）。"""
        known = set(self._index)
        missing: List[str] = []
        for name in capability_routes:
            if name.endswith("*"):
                prefix = name[:-1]
                if not any(item.startswith(prefix) for item in known):
                    missing.append(name)
                continue
            if name not in known:
                missing.append(name)
        return missing

    def capabilities_check(self) -> List[Dict[str, Any]]:
        from . import capabilities as caps

        problems: List[Dict[str, Any]] = []
        for spec in caps.CAPABILITIES:
            missing = self.missing_routes(spec.routes)
            if missing:
                problems.append({"capability": spec.name, "missing_routes": missing})
        return problems

    def level_mismatches(self) -> List[Dict[str, Any]]:
        """能力级别与目录 access_level 不一致的条目（目录为权威，需人工确认）。"""
        from . import capabilities as caps

        mismatches: List[Dict[str, Any]] = []
        for spec in caps.CAPABILITIES:
            levels = {}
            for name in spec.routes:
                if name.endswith("*"):
                    continue
                level = self.route_level(name)
                if level:
                    levels[name] = level
            values = set(levels.values())
            if len(values) == 1:
                value = values.pop()
                if value != spec.level:
                    mismatches.append(
                        {"capability": spec.name, "level": spec.level, "catalog_level": value}
                    )
        return mismatches
