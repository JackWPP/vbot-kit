#!/usr/bin/env python3
"""建图/定位 demo：切换 SLAM 模式、盯状态推进、保存地图、验证定位。

本脚本**不移动机器人**：建图期间由现场操作者用 App 领航/遥控带机器人走完场地，
脚本只负责 SLAM 会话与取证。模式切换属于 L2（影响共用 SLAM 会话），需要
``--allow-write``；现场仍需有人看护。

子命令：

- ``status``：只读打印 operation_mode / odom / map / loc 与地图名（L1）。
- ``start``：进入 MAPPING；可选 ``--map-name`` 预留名字（不传则结束时必须给名字保存）。
- ``save``：结束建图并保存为 ``--map-name``（MAPPING + map_name 语义）。
- ``load``：加载已保存地图并定位（LOCALIZATION + map_name），可选 ``--reloc``。
- ``watch``：轮询状态直到 ``localized`` 或超时，用于确认 ``loc_status=TRACKING``。

地图名只允许字母、数字、下划线、连字符（上游建图指南约束）。
"""

from __future__ import annotations

import argparse
import json
import re
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "packages" / "vbotkit" / "src"))

from vbotkit import connect  # noqa: E402
from vbotkit.errors import Code, Stage, VbotError, exit_code_for  # noqa: E402
from vbotkit.sdk import Device  # noqa: E402

MAP_NAME_RE = re.compile(r"^[A-Za-z0-9_-]{1,64}$")

SLAM_MODE_NAMES = {1: "ODOMETRY", 2: "MAPPING", 3: "LOCALIZATION"}
MAP_STATUS_NAMES = {1: "MAPPING", 3: "SAVING", 4: "READY", 5: "SAVE_FAILED"}
LOC_STATUS_NAMES = {3: "TRACKING", 4: "LOST", 5: "RELOC", 6: "RELOC_FAILED"}
ODOM_STATUS_NAMES = {2: "TRACKING", 3: "DEGRADED", 4: "LOST", 5: "RESETTING"}


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", help="vbot@<设备 IP>")
    parser.add_argument("--allow-write", action="store_true", help="允许切换 SLAM 模式/保存地图（L2）")
    parser.add_argument("--identity", help="SSH 私钥路径")
    parser.add_argument("--json", action="store_true", help="输出 JSON")
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("status", help="L1：只读 SLAM 状态")
    start = sub.add_parser("start", help="L2：进入建图模式")
    start.add_argument("--map-name", default="", help="预留地图名（可选）")
    save = sub.add_parser("save", help="L2：结束建图并保存")
    save.add_argument("--map-name", required=True)
    load = sub.add_parser("load", help="L2：加载地图并定位")
    load.add_argument("--map-name", required=True)
    load.add_argument("--reloc", action="store_true", help="请求重定位")
    watch = sub.add_parser("watch", help="L1：轮询直到定位可用")
    watch.add_argument("--seconds", type=float, default=30.0)
    watch.add_argument("--interval", type=float, default=1.0)
    return parser


def validate_map_name(name: str) -> str:
    if not MAP_NAME_RE.match(name):
        raise VbotError(
            Code.BAD_REQUEST,
            "地图名 {!r} 非法：只允许字母/数字/下划线/连字符，长度 1..64".format(name),
            stage=Stage.LOCAL,
        )
    return name


def _enum_name(value, names: dict):
    """设备端返回 {"value": 1, "name": "ODOMETRY"}；兼容纯整数快照。"""
    if isinstance(value, dict):
        return value.get("name", value.get("value"))
    return names.get(value, value)


def describe(snapshot: dict) -> dict:
    slam = snapshot.get("status") or {}
    return {
        "operation_mode": _enum_name(slam.get("operation_mode"), SLAM_MODE_NAMES),
        "odom_status": _enum_name(slam.get("odom_status"), ODOM_STATUS_NAMES),
        "map_status": _enum_name(slam.get("map_status"), MAP_STATUS_NAMES),
        "loc_status": _enum_name(slam.get("loc_status"), LOC_STATUS_NAMES),
        "current_map_name": slam.get("current_map_name"),
        "num_keyframes": slam.get("num_keyframes"),
        "localization_ready": snapshot.get("localization_ready"),
        "age_ms": snapshot.get("age_ms"),
        "warnings": snapshot.get("warnings"),
    }


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    if not args.host:
        print("必须给 --host（本脚本不连模拟设备）", file=sys.stderr)
        return 2
    write_needed = args.command in ("start", "save", "load")
    if write_needed and not args.allow_write:
        print("拒绝运行：切换 SLAM 模式/保存地图属于 L2，确认后加 --allow-write。", file=sys.stderr)
        return 10
    if args.command in ("save", "load"):
        try:
            args.map_name = validate_map_name(args.map_name)
        except VbotError as exc:
            print("{}：{}".format(exc.message, exc.hint or ""), file=sys.stderr)
            return 12
    if args.command == "start" and args.map_name:
        try:
            args.map_name = validate_map_name(args.map_name)
        except VbotError as exc:
            print("{}：{}".format(exc.message, exc.hint or ""), file=sys.stderr)
            return 12

    try:
        session = connect(args.host, allow_write=args.allow_write, identity_file=args.identity)
    except VbotError as exc:
        print("错误：{}".format(exc), file=sys.stderr)
        return exit_code_for(exc)
    device = Device(session)
    try:
        if args.command == "status":
            result = {"slam": describe(device.slam.status())}
        elif args.command == "start":
            result = {
                "accepted": device.slam.start_mapping(),
                "slam": describe(device.slam.status()),
                "next": "现场用 App 带机器人走完场地，然后运行 save --map-name <名字>",
            }
        elif args.command == "save":
            result = {
                "accepted": device.slam.stop_mapping(args.map_name),
                "slam": describe(device.slam.status()),
                "map_name": args.map_name,
                "note": "受理不等于写盘完成；等 map_status=READY 且 current_map_name 匹配",
            }
        elif args.command == "load":
            result = {
                "accepted": device.slam.localize(args.map_name, request_reloc=args.reloc),
                "slam": describe(device.slam.status()),
                "map_name": args.map_name,
            }
        else:  # watch
            deadline = time.monotonic() + max(1.0, args.seconds)
            last = None
            while time.monotonic() < deadline:
                last = describe(device.slam.status())
                if last.get("localization_ready"):
                    break
                time.sleep(max(0.2, args.interval))
            result = {"slam": last, "timed_out": not (last or {}).get("localization_ready")}
            if result["timed_out"]:
                print("观察窗口内尚未定位成功（不当作故障，先查地图与定位状态）", file=sys.stderr)
        if args.json:
            print(json.dumps({"ok": True, "command": args.command, "data": result}, ensure_ascii=False))
        else:
            for key, value in result.items():
                if key == "slam":
                    for sub_key, sub_value in value.items():
                        print("{}: {}".format(sub_key, sub_value))
                elif key != "next":
                    print("{}: {}".format(key, value))
            if result.get("next"):
                print("下一步：{}".format(result["next"]))
        if args.command == "watch" and result.get("timed_out"):
            return 124
        return 0
    finally:
        session.close()


if __name__ == "__main__":
    raise SystemExit(main())
