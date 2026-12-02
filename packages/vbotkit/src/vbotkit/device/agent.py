"""设备端 Agent 入口。

在设备上由电脑通过 SSH 启动，经 argv 传入打包载荷（见 vbotkit.bundle），
运行后从 stdin 读 JSONL 请求、向 fd 1 写 JSONL 响应。

当前能力：
- 基座自检：``ping`` / ``agent.info`` / ``caps.list`` / ``stream.echo``
- L1 只读采样：``battery.read`` / ``status.subscribe`` / ``device.info``
- L2 交互：``camera.photo``（单帧抓拍，single-writer，host 侧还要校验 JPEG 结构）
- L2 交互（声音/屏幕/耳灯）：``audio.speak`` / ``audio.volume`` / ``system.emotion`` /
  ``system.light`` / ``system.light_gradient`` / ``system.display_images``
- L1 只读外设状态：``system.emotions`` / ``system.display_status`` / ``system.light_status``
- L1 感知：``perception.detections`` / ``perception.poses``（空数组=该帧无人）
- L1/L2 SLAM：``slam.status`` / ``slam.map_tile`` / ``slam.query_map`` / ``slam.set_mode``
- L1/L3 跟随：``uwb.state`` / ``uwb.ranging`` / ``follow.precheck`` / ``follow.set`` / ``nav.go_to``
- L1/L2 相机：``camera.frame_meta``（只读元数据）、``camera.stream``（H.265 帧流）
- L1 语音：``audio.asr`` / ``audio.events``（只读订阅，没有样本即超时）
- L3 动作：``rcp.run``（预设/DAG/取消；bridge 同时只允许一个 goal）
- L1/L3 运控：``motion.precheck`` / ``wake`` / ``stand`` / ``lie_down`` / ``safe_stop`` / ``head`` / ``velocity``

约束：rclpy 不可用时报 ``RCLPY_UNAVAILABLE``，不做任何假数据回退
（AGENTS.md 第 1 节第 6 条）。
"""

from __future__ import annotations

import os
import platform
import socket
import sys
import threading
import time
from typing import Any, Dict, Iterator, Optional

from .. import __version__
from ..errors import Code, Stage, VbotError
from .features import battery_read, device_info, photo, status_snapshot
from .follow import follow_precheck, follow_set, nav_go_to, uwb_ranging, uwb_state
from .motion import VelocityStream, head_angle, lie_down, precheck as motion_precheck
from .motion import safe_stop, stand, velocity_command, wake
from .audio import asr_result, voice_event
from .camera_video import frame_meta, frames as video_frames
from .perception import detections, poses
from .peripherals import (
    display_images,
    display_status,
    get_supported_emotions,
    light_status,
    play_emotion,
    set_ear_light,
    set_light_gradient,
    set_volume,
    speak,
)
from .slam import map_tile, query_map, slam_set_mode, slam_status
from .rcp import run as rcp_run
from .ros import RosSession
from .runtime import Context, Runtime

AGENT_VERSION = __version__


def _device_info() -> Dict[str, Any]:
    return {
        "hostname": socket.gethostname(),
        "platform": platform.platform(),
        "python": platform.python_version(),
        "pid": os.getpid(),
        "argv_mode": True,
        "rclpy": _rclpy_available(),
    }


_RCLPY_STATE: Dict[str, Any] = {"checked": False, "available": False, "error": None}


def _rclpy_available() -> bool:
    if not _RCLPY_STATE["checked"]:
        _RCLPY_STATE["checked"] = True
        try:  # 设备上需要先加载 ROS/Aorta 环境；这里只做可用性探测。
            import rclpy  # noqa: F401

            _RCLPY_STATE["available"] = True
        except Exception as exc:  # pragma: no cover - 取决于设备环境
            _RCLPY_STATE["available"] = False
            _RCLPY_STATE["error"] = "{}: {}".format(type(exc).__name__, exc)
    return bool(_RCLPY_STATE["available"])


# ---------------------------------------------------------------------------
# handlers
# ---------------------------------------------------------------------------


def _h_ping(args: Dict[str, Any], ctx: Context) -> Dict[str, Any]:
    return {
        "pong": True,
        "ts_ms": args.get("ts_ms"),
        "server_time_ms": int(time.time() * 1000),
    }


def _h_agent_info(args: Dict[str, Any], ctx: Context) -> Dict[str, Any]:
    return {
        "agent": "vbotkit-agent/" + AGENT_VERSION,
        "uptime_ms": int((time.time() - _UPTIME_START) * 1000),
        "python": platform.python_version(),
        "executable": sys.executable,
        "pid": os.getpid(),
        "cwd": os.getcwd(),
        "rclpy": _rclpy_available(),
        "rclpy_error": _RCLPY_STATE["error"],
    }


def _h_caps_list(args: Dict[str, Any], ctx: Context) -> Dict[str, Any]:
    return {"caps": ctx.runtime.registered()}


def _s_echo(args: Dict[str, Any], stop: threading.Event) -> Iterator[Dict[str, Any]]:
    interval = max(0.01, float(args.get("interval_ms", 100)) / 1000.0)
    count = args.get("count")
    limit = int(count) if isinstance(count, int) and count > 0 else None
    sent = 0
    while not stop.is_set():
        if limit is not None and sent >= limit:
            return
        sent += 1
        yield {
            "kind": "text",
            "data": "echo {} at {}".format(sent, int(time.time() * 1000)).encode("utf-8"),
            "meta": {"index": sent},
        }
        stop.wait(interval)


_UPTIME_START = time.time()


def _slam_mode_call(ros, mode: int, args):
    """save_map / load_map 是 set_mode 的语义糖：mode=2 保存、mode=3 加载。"""
    merged = dict(args or {})
    merged["mode"] = mode
    if not merged.get("map_name"):
        raise VbotError(
            Code.BAD_REQUEST,
            "保存/加载地图必须给 map_name（开始建图才允许空名字）",
            stage=Stage.LOCAL,
        )
    return slam_set_mode(ros, merged)


def build_runtime(ros: Optional[RosSession] = None) -> Runtime:
    """组装 Agent。

    ``ros`` 可注入，离线测试用假后端替换设备上的 rclpy 后端。
    """
    session_ros = ros if ros is not None else RosSession()
    runtime = Runtime(AGENT_VERSION, _device_info())
    runtime.register_call("ping", _h_ping)
    runtime.register_call("agent.info", _h_agent_info)
    runtime.register_call("caps.list", _h_caps_list)
    runtime.register_call("device.info", lambda args, ctx: device_info(session_ros, args))
    runtime.register_call("battery.read", lambda args, ctx: battery_read(session_ros, args))
    runtime.register_call("status.subscribe", lambda args, ctx: status_snapshot(session_ros, args))
    runtime.register_call("camera.photo", lambda args, ctx: photo(session_ros, args))
    runtime.register_call("perception.detections", lambda args, ctx: detections(session_ros, args))
    runtime.register_call("perception.poses", lambda args, ctx: poses(session_ros, args))
    runtime.register_call("slam.status", lambda args, ctx: slam_status(session_ros, args))
    runtime.register_call("slam.map_tile", lambda args, ctx: map_tile(session_ros, args))
    runtime.register_call("slam.query_map", lambda args, ctx: query_map(session_ros, args))
    runtime.register_call("slam.set_mode", lambda args, ctx: slam_set_mode(session_ros, args))
    runtime.register_call("slam.save_map", lambda args, ctx: _slam_mode_call(session_ros, 2, args))
    runtime.register_call("slam.load_map", lambda args, ctx: _slam_mode_call(session_ros, 3, args))
    runtime.register_call("uwb.state", lambda args, ctx: uwb_state(session_ros, args))
    runtime.register_call("uwb.ranging", lambda args, ctx: uwb_ranging(session_ros, args))
    runtime.register_call("follow.precheck", lambda args, ctx: follow_precheck(session_ros, args))
    runtime.register_call("follow.set", lambda args, ctx: follow_set(session_ros, args))
    runtime.register_call("nav.go_to", lambda args, ctx: nav_go_to(session_ros, args))
    runtime.register_call("motion.precheck", lambda args, ctx: motion_precheck(session_ros, args))
    runtime.register_call("motion.wake", lambda args, ctx: wake(session_ros, args))
    runtime.register_call("motion.stand", lambda args, ctx: stand(session_ros, args))
    runtime.register_call("motion.lie_down", lambda args, ctx: lie_down(session_ros, args))
    runtime.register_call("motion.safe_stop", lambda args, ctx: safe_stop(session_ros, args))
    runtime.register_call("motion.head", lambda args, ctx: head_angle(session_ros, args))
    runtime.register_call("motion.velocity", lambda args, ctx: velocity_command(session_ros, args))
    runtime.register_call("audio.speak", lambda args, ctx: speak(session_ros, args))
    runtime.register_call("audio.volume", lambda args, ctx: set_volume(session_ros, args))
    runtime.register_call("system.emotion", lambda args, ctx: play_emotion(session_ros, args))
    runtime.register_call("system.emotions", lambda args, ctx: get_supported_emotions(session_ros, args))
    runtime.register_call("system.light", lambda args, ctx: set_ear_light(session_ros, args))
    runtime.register_call("system.light_gradient", lambda args, ctx: set_light_gradient(session_ros, args))
    runtime.register_call("system.display_images", lambda args, ctx: display_images(session_ros, args))
    runtime.register_call("system.display_status", lambda args, ctx: display_status(session_ros, args))
    runtime.register_call("system.light_status", lambda args, ctx: light_status(session_ros, args))
    runtime.register_call("rcp.run", lambda args, ctx: rcp_run(session_ros, args))
    runtime.register_call("audio.asr", lambda args, ctx: asr_result(session_ros, args))
    runtime.register_call("audio.events", lambda args, ctx: voice_event(session_ros, args))
    runtime.register_call("camera.frame_meta", lambda args, ctx: frame_meta(session_ros, args))
    runtime.register_stream("stream.echo", _s_echo)
    runtime.register_stream("camera.stream", lambda args, stop: video_frames(session_ros, args, stop))
    return runtime


def main(argv: Any = None) -> int:
    """Agent 入口。stdout 第一件事就被改造成协议通道（见 runtime.claim_protocol_fd）。"""
    try:
        return build_runtime().run()
    except VbotError as exc:  # pragma: no cover - 启动期失败
        # 协议通道尚未建立时，只能写 stderr 让电脑端识别启动失败。
        sys.stderr.write("VBOTKIT_AGENT_START_FAILED {}\n".format(exc))
        return 4


if __name__ == "__main__":  # pragma: no cover
    sys.exit(main())
