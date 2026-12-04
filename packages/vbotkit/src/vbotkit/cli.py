"""``vbot`` 命令行。

设计原则（与工作区 AGENTS.md 第 9、12 节一致）：

* stdout 只输出结果（``--json`` 时只有一个 JSON 对象），日志走 stderr；
* 每个命令都显式标注访问级别；L2 需要 ``--allow-write``，L3 还需要
  ``--confirm-motion``，并且提示现场监护；
* 失败时打印阶段与错误码，退出码见 :mod:`vbotkit.errors`；
* 超时退出码 124（沿用 quickstart 约定）。
"""

from __future__ import annotations

import argparse
import base64
import json
import os
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional

from . import __version__
from . import capabilities as caps
from .sdk import Device
from .video import record_video
from . import parity as parity_mod
from .camera import decode_photo_result
from .catalog import Catalog
from .imaging import save_photo
from .errors import Code, Stage, VbotError, exit_code_for
from .session import Session

PROG = "vbot"


def _log(message: str) -> None:
    sys.stderr.write(message + "\n")
    sys.stderr.flush()


def _collect_ssh_options(args: argparse.Namespace) -> Optional[List[str]]:
    """把 --ssh-port / --ssh-option 转成 ssh 命令行参数（用于反向隧道/跳板）。

    ``--ssh-port`` 换成 ``-p <port>``，``--ssh-option KEY=VALUE`` 换成 ``-o KEY=VALUE``；
    两者都插在目标主机之前，因此 ProxyJump 等选项只影响本次连接。
    """
    options: List[str] = []
    port = getattr(args, "ssh_port", None)
    if port:
        options += ["-p", str(port)]
    for item in getattr(args, "ssh_option", None) or []:
        options += ["-o", item]
    return options or None


def _open_session(args: argparse.Namespace, *, require: Optional[str] = None) -> Session:
    from . import connect

    session = connect(
        host=args.host,
        local_agent=args.local_agent,
        allow_password=args.allow_password,
        identity_file=args.identity,
        ssh_options=_collect_ssh_options(args),
        call_timeout=args.call_timeout,
        handshake_timeout=args.handshake_timeout,
        allow_write=args.allow_write,
        confirm_motion=args.confirm_motion,
        keepalive_s=args.keepalive,
        log=_log if args.verbose else None,
    )
    if require:
        session.ensure_capability(require)
    return session


def _emit(args: argparse.Namespace, payload: Dict[str, Any], text_lines: Optional[List[str]] = None) -> None:
    if args.json:
        sys.stdout.write(json.dumps({"ok": True, "command": args.command, "data": payload}, ensure_ascii=False) + "\n")
    else:
        for line in text_lines or []:
            sys.stdout.write(line + "\n")
        sys.stdout.flush()


# ---------------------------------------------------------------------------
# commands
# ---------------------------------------------------------------------------


def cmd_doctor(args: argparse.Namespace) -> int:
    session = _open_session(args)
    try:
        hello = session.hello
        agent_info = session.call("agent.info")
        caps_info = session.call("caps.list")
        catalog = Catalog.load()
        device_info: Dict[str, Any]
        device_error: Optional[Dict[str, Any]] = None
        try:
            device_info = session.call("device.info")
        except VbotError as exc:
            device_info = {}
            device_error = exc.to_dict()

        payload: Dict[str, Any] = {
            "agent": hello.agent if hello else None,
            "proto": hello.proto if hello else None,
            "device": hello.device if hello else {},
            "labels": hello.raw.get("labels", {}) if hello else {},
            "caps": caps_info.get("caps", []),
            "agent_info": {k: v for k, v in agent_info.items() if k != "_meta"},
            "device_info": device_info,
            "device_info_error": device_error,
            "catalog": catalog.summary() if catalog else None,
            "kit_version": __version__,
        }
        lines = [
            "vbotkit {}  协议 v{}".format(__version__, hello.proto if hello else "?"),
            "Agent: {}".format(hello.agent if hello else "?"),
            "设备: {}".format(hello.device if hello else {}),
            "能力: {} 个（已注册）".format(len(caps_info.get("caps", []))),
        ]
        if device_error:
            lines.append("device.info 不可用: [{}] {}".format(device_error["code"], device_error["message"]))
        if device_info:
            version = device_info.get("application_version")
            raw = device_info.get("application_version_raw")
            if version:
                supported = device_info.get("application_version_supported")
                flag = "受支持" if supported else "不在适配列表"
                lines.append("应用版本: {}（{}，原始 {!r}）".format(version, flag, raw))
            for key, message in sorted((device_info.get("errors") or {}).items()):
                lines.append("  未取到 {}: {}".format(key, message))
        if catalog:
            summary = catalog.summary()
            lines.append(
                "接口目录: {} 条（{}）".format(summary["routes"], summary["path"])
            )
        else:
            lines.append("接口目录: 缺失（先运行 tools/vbotkit/build_catalog.py）")
        lines.append("parity: {}".format(parity_mod.summary()))
        _emit(args, payload, lines)
        return 0
    finally:
        session.close()


def cmd_ping(args: argparse.Namespace) -> int:
    session = _open_session(args)
    try:
        result = session.call("ping", {"ts_ms": 0})
        _emit(
            args,
            result,
            ["pong: {} ms".format(result.get("_meta", {}).get("elapsed_ms"))],
        )
        return 0
    finally:
        session.close()


def cmd_battery(args: argparse.Namespace) -> int:
    session = _open_session(args, require="battery.read")
    try:
        data = session.call("battery.read", {"timeout_ms": int(args.timeout * 1000)})
        battery = data["battery"]
        lines = [
            "电量: {:.0f}%".format(battery["soc_percent"]),
            "电压: {} V".format(battery["voltage_v"]),
            "电流: {} mA".format(battery["current_ma"]),
            "充电器: {}（{}）".format(
                "已连接" if battery["is_charger_connected"] else "未连接",
                battery["charge_state_name"] or "未知",
            ),
            "样本年龄: {} ms".format(data["age_ms"]),
        ]
        _emit(args, data, lines)
        return 0
    finally:
        session.close()


def cmd_photo(args: argparse.Namespace) -> int:
    """L2：抓一张 JPEG 存到本地。需 ``--allow-write``；不与图传并行。"""
    session = _open_session(args, require="camera.photo")
    try:
        payload = {
            "width": args.width,
            "height": args.height,
            "quality": args.quality,
            "channel_id": args.channel_id,
            "undistort": args.undistort,
            "timeout_ms": int(args.timeout * 1000),
        }
        result = session.call("camera.photo", payload, timeout=args.timeout + 2.0)
        decoded = decode_photo_result(result)
        info = decoded["info"]
        path = None if args.no_save else save_photo(decoded["data"], args.output)
        summary = {
            "width": info["width"],
            "height": info["height"],
            "bytes": len(decoded["data"]),
            "sha256": decoded["photo"].get("sha256"),
            "sof_marker": info["sof_marker"],
            "padding_bytes_stripped": info["padding_bytes_stripped"],
            "request": decoded["photo"].get("request"),
            "path": path,
        }
        lines = [
            "照片: {}x{} {} 字节".format(info["width"], info["height"], len(decoded["data"])),
            "sha256: {}".format(summary["sha256"]),
            "保存: {}".format(path or "（--no-save，未写磁盘）"),
        ]
        _emit(args, summary, lines)
        return 0
    finally:
        session.close()


def cmd_status(args: argparse.Namespace) -> int:
    session = _open_session(args, require="status.subscribe")
    try:
        data = session.call("status.subscribe", {"timeout_ms": int(args.timeout * 1000)})
        status = data["status"]
        lines = [
            "姿态: {} ({})".format(status["posture_name"] or "未知", status["posture"]),
            "运动: {} ({})".format(status["motion_name"] or "未知", status["motion"]),
            "当前动作: {}".format(status["current_action"] or "-"),
            "状态来源: {}".format(status["source"] or "-"),
            "stamp_ns: {}".format(status["stamp_ns"]),
            "header_stamp_ns: {}".format(status["header_stamp_ns"]),
            "样本年龄: {} ms".format(data["age_ms"]),
        ]
        _emit(args, data, lines)
        return 0
    finally:
        session.close()


def cmd_perception(args: argparse.Namespace) -> int:
    kind = args.kind
    capability = "perception.detections" if kind == "detections" else "perception.poses"
    session = _open_session(args, require=capability)
    try:
        data = session.call(capability, {"timeout_ms": int(args.timeout * 1000)})
        if kind == "detections":
            payload = data["detections"]
            lines = [
                "检出目标: {} 个（人体 {} 个）".format(payload["count"], payload["person_count"]),
                "帧坐标: {}  样本年龄: {} ms".format(payload["frame_id"] or "-", payload["age_ms"]),
            ]
            for item in payload["items"]:
                bbox = item["bbox"]
                lines.append(
                    "  #{} {} score={:.3f} center=({:.0f},{:.0f}) size={:.0f}x{:.0f}".format(
                        item["index"],
                        item["class_id"],
                        item["score"],
                        bbox["center_x"],
                        bbox["center_y"],
                        bbox["width"],
                        bbox["height"],
                    )
                )
            if not payload["items"]:
                lines.append("  （该帧未检出目标；这与“没有收到消息”语义不同）")
        else:
            payload = data["poses"]
            lines = [
                "类别: {} ({})".format(payload["class_name"], payload["class_id"]),
                "关键点: {} 个  样本年龄: {} ms".format(payload["keypoint_count"], payload["age_ms"]),
            ]
            for point in payload["keypoints"]:
                if point["valid"]:
                    lines.append(
                        "  {:<14} ({:.1f}, {:.1f}) p={:.3f}".format(
                            point["name"],
                            point["x"],
                            point["y"],
                            point["confidence"],
                        )
                    )
                else:
                    lines.append("  {:<14} ({:.1f}, {:.1f}) 置信度无效".format(point["name"], point["x"], point["y"]))
        _emit(args, data, lines)
        return 0
    finally:
        session.close()


def cmd_slam(args: argparse.Namespace) -> int:
    action = args.action
    if action == "status":
        capability = "slam.status"
        payload = {"timeout_ms": int(args.timeout * 1000)}
    elif action == "map":
        capability = "slam.map_tile"
        payload = {"timeout_ms": int(args.timeout * 1000)}
    elif action == "query":
        capability = "slam.query_map"
        query_mode = args.query_mode if args.query_mode is not None else 0
        if query_mode == 0 and (
            args.hor_fov_deg is None or args.ver_fov_deg is None or args.dir_cam is None
        ):
            raise VbotError(
                Code.BAD_REQUEST,
                "FOV 模式需要 --hor-fov-deg、--ver-fov-deg 和 --dir-cam；PIXEL 模式用 --query-mode 1 --pixel-x/--pixel-y",
                stage=Stage.LOCAL,
            )
        if query_mode == 1 and (args.pixel_x is None or args.pixel_y is None):
            raise VbotError(
                Code.BAD_REQUEST,
                "PIXEL 模式需要 --pixel-x 和 --pixel-y",
                stage=Stage.LOCAL,
            )
        payload = {"timeout_ms": int(args.timeout * 1000), "mode": query_mode}
        if args.max_points is not None:
            payload["max_points"] = args.max_points
        if args.dir_cam is not None:
            parts = [part.strip() for part in str(args.dir_cam).split(",")]
            try:
                values = [float(part) for part in parts]
            except ValueError:
                values = []
            if len(values) != 3:
                raise VbotError(
                    Code.BAD_REQUEST, "--dir-cam 需要三个逗号分隔的数字，如 1,0,0", stage=Stage.LOCAL
                )
            payload["dir_cam"] = {"x": values[0], "y": values[1], "z": values[2]}
        if args.hor_fov_deg is not None:
            payload["hor_fov_deg"] = args.hor_fov_deg
        if args.ver_fov_deg is not None:
            payload["ver_fov_deg"] = args.ver_fov_deg
        if args.pixel_x is not None:
            payload["pixel_x"] = args.pixel_x
        if args.pixel_y is not None:
            payload["pixel_y"] = args.pixel_y
        if args.pixel_depth is not None:
            payload["pixel_depth"] = args.pixel_depth
    elif action == "mode":
        capability = "slam.set_mode"
        if args.mode is None:
            raise VbotError(Code.BAD_REQUEST, "mode 需要 --mode odometry|mapping|localization", stage=Stage.LOCAL)
        payload = {"mode": args.mode, "map_name": args.map_name or ""}
        if args.reloc:
            payload["request_reloc"] = True
    elif action in ("save", "load"):
        capability = "slam.save_map" if action == "save" else "slam.load_map"
        if not args.map_name:
            raise VbotError(Code.BAD_REQUEST, "--map-name 必填（保存/加载都要地图名）", stage=Stage.LOCAL)
        payload = {"map_name": args.map_name}
        if action == "load" and args.reloc:
            payload["request_reloc"] = True
    else:  # pragma: no cover - argparse 已限定
        raise VbotError(Code.BAD_REQUEST, "未知 slam 动作：{}".format(action), stage=Stage.LOCAL)

    session = _open_session(args, require=capability)
    try:
        data = session.call(capability, payload, timeout=args.timeout + 2.0)
        if action == "status":
            status = data["status"]
            lines = [
                "模式: {} ({})".format(status["operation_mode"]["name"], status["operation_mode"]["value"]),
                "定位: {} ({})  地图: {}".format(
                    status["loc_status"]["name"], status["loc_status"]["value"], status.get("current_map_name") or "-"
                ),
                "里程计: {} ({})".format(status["odom_status"]["name"], status["odom_status"]["value"]),
                "定位就绪: {}".format("是" if data["localization_ready"] else "否"),
                "样本年龄: {} ms".format(data["age_ms"]),
            ]
            for warning in data.get("warnings", []):
                lines.append("警告: {}".format(warning))
        elif action == "map":
            png = data["png"]
            lines = [
                "地图预览: {} 字节  sha256={}".format(png["bytes"], png["sha256"]),
                "格式: {}".format(data["map"].get("media_type") or data["map"].get("raw") or "-"),
                "样本年龄: {} ms".format(data["age_ms"]),
            ]
            if args.output:
                path = Path(args.output)
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(base64.b64decode(png["base64"]))
                data["saved_to"] = str(path)
                lines.append("已保存: {}".format(path))
        elif action == "query":
            lines = [
                "查询点数: {}".format(data["point_count"]),
                "样本年龄: {} ms".format(data["age_ms"]),
            ]
            for warning in data.get("warnings", []):
                lines.append("警告: {}".format(warning))
        else:
            lines = [
                "语义: {}".format(data["intent"]),
                "受理: accepted={}".format(data["response"].get("accepted")),
                "completion: {}（受理≠完成，需用 slam status 核对后续状态）".format(data.get("completion")),
            ]
            for warning in data.get("warnings", []):
                lines.append("警告: {}".format(warning))
        _emit(args, data, lines)
        return 0
    finally:
        session.close()


def cmd_uwb(args: argparse.Namespace) -> int:
    session = _open_session(args, require="uwb.state")
    try:
        data = {"state": session.call("uwb.state", {"timeout_ms": int(args.timeout * 1000)})}
        if not args.no_ranging:
            try:
                data["ranging"] = session.call("uwb.ranging", {"timeout_ms": int(args.timeout * 1000)})
            except VbotError as exc:
                # 测距失败不掩盖：如实记录，但不假装标签在线。
                data["ranging_error"] = exc.to_dict()
        state = data["state"]["uwb_state"]
        lines = [
            "标签状态: {}  电量: {}%".format(state["state_name"], state.get("battery_percentage")),
            "样本年龄: {} ms".format(data["state"]["age_ms"]),
        ]
        ranging = data.get("ranging")
        if ranging:
            view = ranging["uwb_ranging"]
            lines.append(
                "测距: {:.2f} m（滤波 {:.2f}） 角度: {} 度  RSSI: {}  置信度: {}".format(
                    view["distance_m"],
                    view["distance_filtered_m"],
                    view["angle_deg"],
                    len(view.get("rssi") or []),
                    view["pos_confidence"],
                )
            )
        if data.get("ranging_error"):
            lines.append("测距读取失败: {}".format(data["ranging_error"]["message"]))
        _emit(args, data, lines)
        return 0
    finally:
        session.close()


def cmd_follow(args: argparse.Namespace) -> int:
    if not (args.precheck or args.on or args.off):
        raise VbotError(Code.BAD_REQUEST, "需要 --precheck / --on / --off 之一", stage=Stage.LOCAL)
    if sum(1 for flag in (args.precheck, args.on, args.off) if flag) > 1:
        raise VbotError(Code.BAD_REQUEST, "--precheck/--on/--off 只能选一个", stage=Stage.LOCAL)

    if args.precheck:
        session = _open_session(args, require="follow.precheck")
        try:
            data = session.call("follow.precheck", {"timeout_ms": int(args.timeout * 1000)})
            precheck = data["precheck"]
            lines = ["预检结果: {}".format("就绪" if precheck["ready"] else "未就绪")]
            for name, check in precheck["checks"].items():
                lines.append("  [{}] {}: {}".format("OK" if check["ok"] else "FAIL", name, check["detail"]))
            for error in precheck.get("errors", []):
                lines.append("  读取失败: {}".format(error))
            _emit(args, data, lines)
            return 0
        finally:
            session.close()

    payload = {"target_state": 1 if args.on else 0}
    if args.on:
        if args.mode is not None:
            payload["mode"] = args.mode
        if args.pre_check:
            payload["pre_check"] = True
        if args.stop_distance is not None:
            payload["stop_distance"] = args.stop_distance
        if args.max_xvel is not None:
            payload["max_xvel"] = args.max_xvel
        if args.x is not None or args.y is not None or args.yaw is not None:
            payload["mode"] = 3
            payload["x"] = args.x or 0.0
            payload["y"] = args.y or 0.0
            payload["yaw"] = args.yaw or 0.0
            payload["goal_frame"] = "global" if args.global_frame else "local"
        if args.prompt:
            payload["prompt"] = args.prompt
    else:
        payload["mode"] = 0

    level_hint = "follow.set"
    session = _open_session(args, require=level_hint)
    try:
        data = session.call("follow.set", payload, timeout=args.timeout + 2.0)
        follow = data["follow"]
        lines = [
            "请求: target_state={}（{}） mode={}（{}）".format(
                follow["target_state"], follow["target_state_name"], follow["mode"], follow["mode_name"]
            ),
            "受理: {}".format(follow["accepted"]),
            "completion: {}（受理≠完成）".format(data["completion"]),
        ]
        for note in data.get("notes", []):
            lines.append("注意: {}".format(note))
        _emit(args, data, lines)
        return 0
    finally:
        session.close()


def cmd_goto(args: argparse.Namespace) -> int:
    payload = {"x": args.x, "y": args.y, "yaw": args.yaw}
    if args.target_name:
        payload["target_name"] = args.target_name
    if args.stop_distance is not None:
        payload["stop_distance"] = args.stop_distance
    if args.max_xvel is not None:
        payload["max_xvel"] = args.max_xvel
    session = _open_session(args, require="nav.go_to")
    try:
        data = session.call("nav.go_to", payload, timeout=args.timeout + 2.0)
        lines = [
            "目标: x={} y={} yaw={}".format(payload["x"], payload["y"], payload["yaw"]),
            "completion: {}（受理≠到达；到达要靠 slam.status + 现场确认）".format(data.get("completion")),
        ]
        path = data.get("path_query") or {}
        if path:
            lines.append("路径查询: performed={} points={}".format(path.get("performed"), path.get("point_count")))
        for note in data.get("notes", []):
            lines.append("注意: {}".format(note))
        _emit(args, data, lines)
        return 0
    finally:
        session.close()


MOTION_ACTIONS = {
    "precheck": "motion.precheck",
    "wake": "motion.wake",
    "stand": "motion.stand",
    "lie-down": "motion.lie_down",
    "safe-stop": "motion.safe_stop",
    "head": "motion.head",
    "move": "motion.velocity",
}


def cmd_motion(args: argparse.Namespace) -> int:
    action = args.action
    capability = MOTION_ACTIONS[action]
    payload: Dict[str, Any] = {}
    if action == "head":
        if args.pitch is None or args.yaw is None:
            raise VbotError(Code.BAD_REQUEST, "head 需要 --pitch 与 --yaw（弧度）", stage=Stage.LOCAL)
        payload.update({"pitch": args.pitch, "yaw": args.yaw, "duration_ms": int(args.duration * 1000)})
    elif action == "move":
        payload.update(
            {
                "linear_x": args.linear_x,
                "linear_y": args.linear_y,
                "angular_z": args.angular_z,
                "duration_ms": int(args.duration * 1000),
            }
        )
    else:
        payload["timeout_ms"] = int(args.timeout * 1000)

    session = _open_session(args, require=capability)
    try:
        data = session.call(capability, payload, timeout=max(args.timeout, args.duration) + 5.0)
        if action == "precheck":
            view = data.get("precheck") or data
            ready = view.get("ready_for_motion")
            lines = ["可运动: {}".format("是" if ready else "否（或未知）")]
            for key, value in (view.get("checks") or {}).items():
                if isinstance(value, dict):
                    lines.append("  {}: ok={} {}".format(key, value.get("ok"), value.get("detail", "")))
            for warning in data.get("warnings", []) or view.get("warnings", []) or []:
                lines.append("警告: {}".format(warning))
        else:
            lines = [
                "completion: {}".format(data.get("completion")),
                "说明: {}".format(data.get("completion_note") or data.get("note") or "-"),
            ]
            if data.get("request_id") or data.get("req_id"):
                lines.append("req_id: {}".format(data.get("request_id") or data.get("req_id")))
            for note in data.get("notes", []) or []:
                lines.append("注意: {}".format(note))
        _emit(args, data, lines)
        return 0
    finally:
        session.close()


def cmd_say(args: argparse.Namespace) -> int:
    session = _open_session(args, require="audio.speak")
    try:
        result = session.call("audio.speak", {"text": args.text, "mode": args.mode}, timeout=max(args.timeout, 10.0))
    finally:
        session.close()
    lines = [
        "播报: 受理={} 模式={} 文本={!r}".format(result.get("accepted"), result.get("mode_name"), args.text),
        "受理只表示请求已下发，不代表扬声器播完",
    ]
    _emit(args, result, lines)
    return 0


def cmd_volume(args: argparse.Namespace) -> int:
    session = _open_session(args, require="audio.volume")
    try:
        result = session.call("audio.volume", {"volume": args.volume, "app_name": args.app_name}, timeout=max(args.timeout, 5.0))
    finally:
        session.close()
    lines = [
        "音量: {}%（请求 {}%，读回{}）".format(
            result.get("current_volume"), result.get("volume_requested"),
            "匹配" if result.get("readback_matches") else "不匹配",
        ),
        "受理: {}；这只是服务报告值，不代表扬声器实际声压".format(result.get("accepted")),
    ]
    _emit(args, result, lines)
    return 0


def cmd_emotion(args: argparse.Namespace) -> int:
    session = _open_session(args, require="system.emotion")
    try:
        result = session.call("system.emotion", {"mode": args.resource, "duration_ms": args.duration}, timeout=max(args.timeout, 5.0))
    finally:
        session.close()
    lines = [
        "表情: 受理={} 资源={} 服务={}".format(
            result.get("accepted"), args.resource, (result.get("service") or {}).get("message"),
        ),
        "受理只代表开始播放，不是播放完成",
    ]
    _emit(args, result, lines)
    return 0


def cmd_light(args: argparse.Namespace) -> int:
    session = _open_session(args, require="system.light")
    payload = {"mode": args.mode}
    if args.rgb:
        red, green, blue = [int(x) for x in args.rgb.split(",")]
        payload.update({"red": red, "green": green, "blue": blue})
    if args.brightness is not None:
        payload["brightness"] = args.brightness
    if args.duration is not None:
        payload["duration_ms"] = args.duration
    try:
        result = session.call("system.light", payload, timeout=max(args.timeout, 5.0))
    finally:
        session.close()
    lines = [
        "耳灯: 受理={} 模式={}".format(result.get("accepted"), payload.get("mode")),
        "受理只表示设备收下请求，实际灯效需现场确认",
    ]
    _emit(args, result, lines)
    return 0


def cmd_rcp(args: argparse.Namespace) -> int:
    # RCP 会驱动身体动作：属于 L3，必须 --allow-write --confirm-motion。
    session = _open_session(args, require="rcp.run")
    payload = {"wait": not args.no_wait}
    if args.preset:
        payload["preset"] = args.preset
    if args.dag:
        payload["dag"] = args.dag
    if args.timeout:
        payload["timeout_ms"] = int(args.timeout * 1000)
    try:
        result = session.call("rcp.run", payload, timeout=(args.timeout or 60.0) + 5.0)
    finally:
        session.close()
    lines = [
        "RCP: 状态={} preset={} 错误={}".format(
            result.get("status"), args.preset or "-", result.get("error_category") or "-",
        ),
        "受理/终态以返回字段为准；进度与完成语义见 README",
    ]
    _emit(args, result, lines)
    return 0


def cmd_frame_meta(args: argparse.Namespace) -> int:
    session = _open_session(args, require="camera.frame_meta")
    try:
        result = session.call(
            "camera.frame_meta",
            {"channel": args.channel, "quality": args.quality, "timeout_ms": int(args.wait * 1000)},
            timeout=args.wait + 5.0,
        )
    finally:
        session.close()
    meta = result.get("frame") or result
    lines = [
        "通道: {} / {} 大小: {} 字节".format(args.channel, args.quality, meta.get("bytes_len")),
        "frame_id: {} 时间戳: {}".format(meta.get("frame_id"), meta.get("timestamp_ns")),
        "样本年龄: {} ms".format(result.get("age_ms") if result.get("age_ms") is not None else "-"),
    ]
    _emit(args, result, lines)
    return 0


def cmd_video(args: argparse.Namespace) -> int:
    # 录像占用相机并采集画面：L2，必须 --allow-write，且需考虑在场人员同意。
    session = _open_session(args, require="camera.stream")
    try:
        device = Device(session)
        stream = device.camera.frames(channel=args.channel, quality=args.quality, max_frames=args.max_frames)
        try:
            recording = record_video(
                stream,
                Path(args.output),
                seconds=args.seconds,
                max_frames=args.max_frames,
                max_bytes=args.max_bytes,
            )
        finally:
            stream.close()
    finally:
        session.close()
    summary = recording.summary()
    lines = [
        "已录制 {} 帧 / {} 字节 / {} ms（观测 {:.2f} fps）".format(
            summary["frames"], summary["bytes"], summary["duration_ms"], summary["fps_observed"]
        ),
        "文件：{}".format(summary["path"]),
        "sidecar：{}".format(summary["sidecar"]),
        "sha256：{}".format(summary["sha256"]),
        summary["decode_hint"],
    ]
    _emit(args, summary, lines)
    return 0


def cmd_asr(args: argparse.Namespace) -> int:
    session = _open_session(args, require="audio.asr")
    try:
        result = session.call("audio.asr", {"timeout_ms": int(args.wait * 1000)}, timeout=args.wait + 5.0)
    finally:
        session.close()
    asr = result.get("asr") or {}
    lines = [
        "ASR: {!r}".format(asr.get("text")),
        "来源: {}".format(asr.get("provider_name")),
    ]
    _emit(args, result, lines)
    return 0


def cmd_caps(args: argparse.Namespace) -> int:
    catalog = Catalog.load()
    rows = []
    for spec in caps.CAPABILITIES:
        rows.append(
            {
                "name": spec.name,
                "level": spec.level,
                "implemented": spec.implemented,
                "requires_rclpy": spec.requires_rclpy,
                "routes": list(spec.routes),
                "missing_routes": catalog.missing_routes(spec.routes) if catalog else [],
                "summary": spec.summary,
            }
        )
    lines = ["{:<8} {:<22} {}".format("级别", "能力", "说明")]
    for row in rows:
        mark = "" if row["implemented"] else "（待实现）"
        lines.append("{:<8} {:<22} {}{}".format(row["level"], row["name"], row["summary"], mark))
    _emit(args, {"caps": rows}, lines)
    return 0


def cmd_parity(args: argparse.Namespace) -> int:
    rows = parity_mod.PARITY
    lines = ["{:<24} {:<10} {:<24} {}".format("App 功能", "状态", "vbotkit 能力", "备注")]
    for item in rows:
        lines.append(
            "{:<24} {:<10} {:<24} {}".format(
                item["app"],
                parity_mod.STATUS_LABELS.get(item["status"], item["status"]),
                item["capability"] or "-",
                item["note"],
            )
        )
    counts = parity_mod.summary()
    lines.append("")
    lines.append("合计: " + ", ".join("{}={}".format(parity_mod.STATUS_LABELS.get(k, k), v) for k, v in sorted(counts.items())))
    _emit(args, {"parity": rows, "summary": counts}, lines)
    return 0


def cmd_catalog(args: argparse.Namespace) -> int:
    catalog = Catalog.load()
    if catalog is None:
        raise VbotError(
            Code.CAPABILITY_UNAVAILABLE,
            "接口目录缺失：vbotkit/data/interface_catalog.json",
            stage=Stage.LOCAL,
            hint="运行 python3 tools/vbotkit/build_catalog.py 从 .reference/vbot-lab 生成",
        )
    summary = catalog.summary()
    problems = catalog.capabilities_check()
    mismatches = catalog.level_mismatches()
    payload = {"summary": summary, "problems": problems, "level_mismatches": mismatches}
    meta = summary.get("meta") or {}
    reference = meta.get("reference") or {}
    versions = meta.get("versions") or {}
    lines = [
        "接口目录 {}：{} 条".format(catalog.path, summary["routes"]),
        "上游: {} {} commit={}".format(
            reference.get("branch"), reference.get("tag"), reference.get("commit")
        ),
        "版本: schema_pack={} sdk_release={} aorta={}".format(
            versions.get("schema_pack"), versions.get("sdk_release"), versions.get("aorta_version")
        ),
        "按类型: {}".format(summary["by_kind"]),
        "按读写: {}".format(summary["by_direction"]),
        "按级别: {}".format(summary["by_access_level"]),
        "枚举: {} 个；未解决项: {}；交叉检查警告: {}".format(
            summary["enums"], summary["unresolved"], summary["cross_check_warnings"]
        ),
    ]
    for problem in problems:
        lines.append("能力 {} 缺少接口: {}".format(problem["capability"], ", ".join(problem["missing_routes"])))
    if not problems:
        lines.append("能力覆盖检查: 通过")
    for item in mismatches:
        lines.append(
            "级别不一致: 能力 {} 登记为 {}，目录为 {}".format(
                item["capability"], item["level"], item["catalog_level"]
            )
        )
    _emit(args, payload, lines)
    return 0 if not problems else 7


def cmd_echo(args: argparse.Namespace) -> int:
    session = _open_session(args, require="stream.echo")
    try:
        stream = session.stream("stream.echo", {"interval_ms": args.interval_ms, "count": args.count})
        received = 0
        try:
            while True:
                event = stream.next_event(timeout=args.timeout)
                received += 1
                if args.json:
                    sys.stdout.write(
                        json.dumps(
                            {"ok": True, "seq": event.seq, "kind": event.kind, "meta": event.meta},
                            ensure_ascii=False,
                        ) + "\n"
                    )
                else:
                    sys.stdout.write("seq={} {}\n".format(event.seq, event.data().decode("utf-8", "replace")))
                sys.stdout.flush()
                if args.count and received >= args.count:
                    break
        except VbotError as exc:
            if exc.code is Code.AGENT_TIMEOUT and args.count == 0:
                pass
            else:
                raise
        finally:
            stream.close()
        return 0
    finally:
        session.close()


# ---------------------------------------------------------------------------
# parser
# ---------------------------------------------------------------------------


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog=PROG,
        description="VBOT EDU 二次开发基座命令行（默认只做离线/只读操作）",
    )
    parser.add_argument("--version", action="version", version="vbotkit " + __version__)
    parser.add_argument("--host", default=os.environ.get("VBOT_HOST", ""), help="设备地址，如 vbot@192.168.1.50")
    parser.add_argument("--local-agent", action="store_true", help="在本机启动 Agent（离线测试，不连设备）")
    parser.add_argument("--json", action="store_true", help="输出单个 JSON 对象")
    parser.add_argument("--verbose", action="store_true", help="把 Agent 日志打印到 stderr")
    parser.add_argument("--allow-write", action="store_true", help="允许 L2 设备写入/交互能力")
    parser.add_argument("--confirm-motion", action="store_true", help="确认已满足 L3 运动安全前置")
    parser.add_argument("--identity", default=None, help="SSH 私钥路径")
    parser.add_argument("--ssh-port", type=int, default=None, help="SSH 端口（配合反向隧道/跳板机时使用）")
    parser.add_argument(
        "--ssh-option",
        action="append",
        default=None,
        metavar="KEY=VALUE",
        help="额外 ssh -o 选项，可重复，例如 ProxyJump=user@vps",
    )
    parser.add_argument("--allow-password", action="store_true", help="允许 ssh 交互输入密码（默认 BatchMode）")
    parser.add_argument("--call-timeout", type=float, default=5.0, help="单次调用超时（秒）")
    parser.add_argument("--handshake-timeout", type=float, default=25.0, help="握手超时（秒）")
    parser.add_argument("--keepalive", type=float, default=0.0, help="保活间隔（秒），0 表示关闭")
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("doctor", help="连通性、能力、接口目录与 parity 总览")

    sub.add_parser("ping", help="往返时延")

    battery = sub.add_parser("battery", help="L1，读取一帧电量（不发声、不改状态）")
    battery.add_argument("--timeout", type=float, default=5.0)

    status = sub.add_parser("status", help="L1，读取一帧姿态/运动状态")
    status.add_argument("--timeout", type=float, default=5.0)

    photo = sub.add_parser("photo", help="L2，抓取一张 JPEG（需 --allow-write；不与图传并行）")
    photo.add_argument("--output", default="photos", help="保存目录（默认 ./photos）")
    photo.add_argument("--no-save", action="store_true", help="只校验，不写磁盘")
    photo.add_argument("--width", type=int, default=1920, help="通道选择参考宽（响应尺寸才权威）")
    photo.add_argument("--height", type=int, default=1080, help="通道选择参考高")
    photo.add_argument("--quality", type=int, default=90, help="JPEG 质量 1-100")
    photo.add_argument("--channel-id", type=int, default=0, help="相机通道号")
    photo.add_argument("--undistort", action="store_true", help="请求相机侧去畸变")
    photo.add_argument("--timeout", type=float, default=8.0, help="相机响应超时（秒）")

    perception = sub.add_parser("perception", help="L1，读取人体检测框或关键点（空数组=该帧无人）")
    perception.add_argument("--kind", choices=("detections", "poses"), default="detections", help="要读哪类感知数据")
    perception.add_argument("--timeout", type=float, default=5.0, help="单条样本等待超时（秒）")

    slam = sub.add_parser("slam", help="L1/L2，SLAM 状态、地图预览、地图查询、建图/定位模式")
    slam.add_argument("action", choices=("status", "map", "query", "mode", "save", "load"), help="要执行的 SLAM 动作")
    slam.add_argument("--map-name", default="", help="地图名（save/load 必填；mode 可空）")
    slam.add_argument("--mode", type=int, choices=(1, 2, 3), default=None, help="1=里程计 2=建图 3=定位")
    slam.add_argument("--reloc", action="store_true", help="请求重定位/强制重新定位")
    slam.add_argument("--output", default=None, help="map 动作的 PNG 保存路径（默认不落盘）")
    slam.add_argument("--query-mode", type=int, choices=(0, 1), default=None, help="0=FOV 1=PIXEL")
    slam.add_argument("--hor-fov-deg", type=float, default=None, help="FOV 模式水平视场角（度）")
    slam.add_argument("--ver-fov-deg", type=float, default=None, help="FOV 模式垂直视场角（度）")
    slam.add_argument("--pixel-x", type=int, default=None, help="PIXEL 模式像素 x")
    slam.add_argument("--pixel-y", type=int, default=None, help="PIXEL 模式像素 y")
    slam.add_argument("--pixel-depth", type=float, default=None, help="PIXEL 模式深度（米，<=0 未知）")
    slam.add_argument("--max-points", type=int, default=None, help="query 返回点数上限（设备默认值）")
    slam.add_argument("--dir-cam", default=None, help="FOV 模式相机系查询方向，如 1,0,0（相机系 x 右/y 下/z 前）")
    slam.add_argument("--timeout", type=float, default=5.0, help="样本/服务超时（秒）")

    uwb = sub.add_parser("uwb", help="L1，主人标签状态（可选测距）")
    uwb.add_argument("--no-ranging", action="store_true", help="只读状态，不读测距流")
    uwb.add_argument("--timeout", type=float, default=5.0, help="样本等待超时（秒）")

    follow = sub.add_parser("follow", help="L1 预检 / L3 跟随开关（L3 需 --allow-write --confirm-motion）")
    follow.add_argument("--precheck", action="store_true", help="只读预检，不改变设备模式")
    follow.add_argument("--on", action="store_true", help="下发跟随/领航/导航（L3）")
    follow.add_argument("--off", action="store_true", help="关闭跟随（L3）")
    follow.add_argument("--mode", type=int, default=None, help="FollowMode 数值（1 跟随/2 领航/3 目标点/4 来我这/8 伴随）")
    follow.add_argument("--pre-check", action="store_true", help="要求设备只做准备/检查阶段")
    follow.add_argument("--stop-distance", type=float, default=None, help="停止距离（米，0=设备默认）")
    follow.add_argument("--max-xvel", type=float, default=None, help="最大前进速度（m/s，<=0 默认）")
    follow.add_argument("--x", type=float, default=None, help="NAV_TO_POINT 目标 x（米）")
    follow.add_argument("--y", type=float, default=None, help="NAV_TO_POINT 目标 y（米）")
    follow.add_argument("--yaw", type=float, default=None, help="NAV_TO_POINT 目标朝向（rad）")
    follow.add_argument("--global-frame", action="store_true", help="NAV_TO_POINT 使用世界坐标（goal_frame=global）")
    follow.add_argument("--prompt", default=None, help="语义导航指令（仅 6/7/9 模式）")
    follow.add_argument("--timeout", type=float, default=5.0, help="服务超时（秒）")

    goto = sub.add_parser("goto", help="L3，按目标点导航（NAV_TO_POINT，全局坐标）")
    goto.add_argument("--x", type=float, required=True, help="目标 x（米）")
    goto.add_argument("--y", type=float, required=True, help="目标 y（米）")
    goto.add_argument("--yaw", type=float, default=0.0, help="目标朝向（rad）")
    goto.add_argument("--target-name", default=None, help="地图点位名（用于先查路径）")
    goto.add_argument("--stop-distance", type=float, default=None, help="停止距离（米）")
    goto.add_argument("--max-xvel", type=float, default=None, help="最大前进速度（m/s）")
    goto.add_argument("--timeout", type=float, default=5.0, help="服务超时（秒）")

    motion = sub.add_parser("motion", help="L1 前置 / L3 运控（wake/stand/lie-down/safe-stop/head/move）")
    motion.add_argument("action", choices=tuple(MOTION_ACTIONS), help="要执行的运动动作")
    motion.add_argument("--pitch", type=float, default=None, help="头部俯仰（弧度）")
    motion.add_argument("--yaw", type=float, default=None, help="头部偏航（弧度）")
    motion.add_argument("--linear-x", type=float, default=0.0, help="前进速度 m/s（限 ±0.5）")
    motion.add_argument("--linear-y", type=float, default=0.0, help="横移速度 m/s（限 ±0.5）")
    motion.add_argument("--angular-z", type=float, default=0.0, help="转向角速度 rad/s（限 ±1）")
    motion.add_argument("--duration", type=float, default=0.5, help="动作/速度持续秒数")
    motion.add_argument("--timeout", type=float, default=10.0, help="前置/状态等待超时（秒）")

    say = sub.add_parser("say", help="L2：让机器人播报文本（需 --allow-write）")
    say.add_argument("text", help="播报文本")
    say.add_argument("--mode", default="HUMAN_VOICE", choices=["HUMAN_VOICE", "MACHINE_LANGUAGE"])
    say.add_argument("--timeout", type=float, default=10.0)

    volume = sub.add_parser("volume", help="L2：设置音量（需 --allow-write）")
    volume.add_argument("volume", type=int, help="0..100")
    volume.add_argument("--app-name", default="vbotkit")
    volume.add_argument("--timeout", type=float, default=5.0)

    emotion = sub.add_parser("emotion", help="L2：播放屏幕表情（需 --allow-write）")
    emotion.add_argument("--resource", type=int, required=True, help="表情资源 ID（不是枚举值）")
    emotion.add_argument("--duration", type=int, default=-1, help="毫秒，-1 表示播完恢复默认")
    emotion.add_argument("--timeout", type=float, default=5.0)

    light = sub.add_parser("light", help="L2：设置耳灯（需 --allow-write）")
    light.add_argument("--mode", type=int, default=0, help="0-5 基础，8-247 自定义")
    light.add_argument("--rgb", help="逗号分隔的 r,g,b")
    light.add_argument("--brightness", type=float)
    light.add_argument("--duration", type=int)
    light.add_argument("--timeout", type=float, default=5.0)

    rcp = sub.add_parser("rcp", help="L3：执行 RCP 预设动作（需 --allow-write --confirm-motion）")
    rcp.add_argument("--preset", help="预设相对路径，如 actions/WAVE.json")
    rcp.add_argument("--dag", help="内联 DAG JSON 文件路径")
    rcp.add_argument("--no-wait", action="store_true", help="只下发，不等终态")
    rcp.add_argument("--timeout", type=float, default=60.0)

    frame_meta = sub.add_parser("frame-meta", help="L1：等一帧 H.265 并只打印元数据")
    frame_meta.add_argument("--channel", default="left", choices=["left", "right", "left_undistort"])
    frame_meta.add_argument("--quality", default="quarter", choices=["full", "half", "quarter"])
    frame_meta.add_argument("--wait", type=float, default=5.0)

    video = sub.add_parser("video", help="L2：录一段 H.265 裸流到电脑（需 --allow-write，不解码）")
    video.add_argument("--output", default="videos/capture.h265", help="输出路径（已存在则自动加序号）")
    video.add_argument("--channel", default="left", choices=["left", "right", "left_undistort"])
    video.add_argument("--quality", default="quarter", choices=["full", "half", "quarter"])
    video.add_argument("--seconds", type=float, default=10.0, help="最长录制秒数（<=0 不允许）")
    video.add_argument("--max-frames", type=int, default=3000)
    video.add_argument("--max-bytes", type=int, default=64 * 1024 * 1024)

    asr = sub.add_parser("asr", help="L1：读一帧语音识别文本（等不到就超时）")
    asr.add_argument("--wait", type=float, default=5.0, help="等待秒数（100ms..60s）")

    sub.add_parser("caps", help="列出能力定义与接口覆盖")

    sub.add_parser("parity", help="App 功能 ↔ 公开接口 parity 矩阵")

    sub.add_parser("catalog", help="校验接口目录与能力的覆盖关系")

    echo = sub.add_parser("echo", help="流通道自检（不产生设备行为）")
    echo.add_argument("--interval-ms", type=int, default=100)
    echo.add_argument("--count", type=int, default=3)
    echo.add_argument("--timeout", type=float, default=5.0)
    return parser


COMMANDS = {
    "doctor": cmd_doctor,
    "ping": cmd_ping,
    "battery": cmd_battery,
    "status": cmd_status,
    "slam": cmd_slam,
    "uwb": cmd_uwb,
    "follow": cmd_follow,
    "goto": cmd_goto,
    "motion": cmd_motion,
    "perception": cmd_perception,
    "photo": cmd_photo,
    "say": cmd_say,
    "asr": cmd_asr,
    "frame-meta": cmd_frame_meta,
    "video": cmd_video,
    "volume": cmd_volume,
    "emotion": cmd_emotion,
    "light": cmd_light,
    "rcp": cmd_rcp,
    "caps": cmd_caps,
    "parity": cmd_parity,
    "catalog": cmd_catalog,
    "echo": cmd_echo,
}


def main(argv: Optional[List[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    handler = COMMANDS[args.command]
    try:
        return handler(args)
    except VbotError as exc:
        if args.json:
            sys.stdout.write(json.dumps({"ok": False, "command": args.command, "error": exc.to_dict()}, ensure_ascii=False) + "\n")
        _log("错误: {}".format(exc))
        return exit_code_for(exc)
    except KeyboardInterrupt:  # pragma: no cover - 交互中断
        _log("已中断")
        return 130


if __name__ == "__main__":  # pragma: no cover
    sys.exit(main())
