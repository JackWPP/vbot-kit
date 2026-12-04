#!/usr/bin/env python3
"""UWB 主人标签跟随 demo（宿主侧监督器 + vbotkit SDK）。

两种模式：

- ``--host``：连接真机（L3，必须显式 ``--allow-motion``，现场监护）。循环读取
  ``status/uwb/uwb_ranging``，由 :class:`vbotkit.follow.FollowSupervisor` 决策；
  需要开启/关闭跟随时才调用 ``follow.set``，从不自己写速度。
- ``--simulate``：**模拟**一串观测验证状态机（不连设备、不代表任何真实读数），
  只用于离线回归与演示，输出会明确标注 SIMULATION。
- ``--simulate-detour``：离线平面仿真。正前方有障碍、两侧空时，绕行层应给出
  绕行点并绕开；没有这层时会停在障碍前。同样不连设备，输出标注 SIMULATION。

真机循环使用 :class:`vbotkit.detour.FollowDetourSession`。当前没有接雷达采样，
所以真机上不会凭空绕行；一旦调用方提供机体坐标点，绕行命令仍只走
``follow.set``（``NAV_TO_POINT`` / ``FOLLOWING`` / ``target_state=0``），不写速度。
``--heartbeat-timeout`` 留给以后的手持端：超时就下发停止。官方跟随本身没有 deadman。

退出方式：Ctrl+C；退出时若正在跟随，会尝试下发 ``target_state=0``。
注意：``stop`` 是软件停止序列，不是急停；现场必须有人能触及电源键。
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "packages" / "vbotkit" / "src"))

from vbotkit import connect  # noqa: E402
from vbotkit.errors import VbotError  # noqa: E402
from vbotkit.detour import DetourObservation, FollowDetourSession  # noqa: E402
from vbotkit.follow import FollowObservation, FollowSupervisor  # noqa: E402
from vbotkit.sdk import Device  # noqa: E402


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", help="vbot@<设备 IP>；不传则必须用 --simulate")
    parser.add_argument("--simulate", action="store_true", help="离线模拟状态机（不连设备）")
    parser.add_argument(
        "--simulate-detour",
        action="store_true",
        help="离线仿真：前方挡住时应绕行，标签丢失/左右都堵/心跳丢失应停下（不连设备）",
    )
    parser.add_argument("--allow-motion", action="store_true", help="确认已获现场授权（L3）")
    parser.add_argument(
        "--heartbeat-timeout",
        type=float,
        default=0.0,
        help="手持心跳超时（秒）。0 表示不启用；启用后本循环每拍刷新，超时下发 target_state=0",
    )
    parser.add_argument("--mode", default="FOLLOWING", help="FollowMode：FOLLOWING/ACCOMPANY（默认 FOLLOWING）")
    parser.add_argument("--max-distance", type=float, default=3.0, help="超过该距离进入 DEGRADED（米）")
    parser.add_argument("--hard-stop-distance", type=float, default=5.0, help="超过该距离直接停止（米）")
    parser.add_argument("--interval", type=float, default=0.5, help="观测间隔秒（默认 0.5）")
    parser.add_argument("--duration", type=float, default=0.0, help="运行时长秒；0 表示直到 Ctrl+C")
    parser.add_argument("--identity", help="SSH 私钥路径")
    return parser


def _snapshot(device: Device) -> FollowObservation:
    status = device.status()
    uwb = device.uwb()
    ranging = device.uwb_ranging()
    return FollowObservation(now=time.monotonic(), status=status, uwb=uwb, ranging=ranging)


def _execute(device: Device, decision) -> str:
    command = getattr(decision, "command", None) or {}
    if decision.action in ("enable", "resume"):
        # pre_check=True 只做准备、不会进入跟随（2026-12-02 实机结论）。
        device.follow(mode=command.get("mode", 1), pre_check=False)
        return "follow.set(target_state=1, mode={}) 已下发".format(command.get("mode_name", "FOLLOWING"))
    if decision.action == "detour":
        device.follow(
            mode=3,
            pre_check=False,
            x=command["x"],
            y=command["y"],
            yaw=command.get("yaw", 0.0),
            goal_frame=command.get("goal_frame", "local"),
        )
        return "follow.set(NAV_TO_POINT, local) 已下发；T0 仍可否决，受理不等于已经绕开"
    if decision.action == "disable":
        device.follow_off()
        return "follow.set(target_state=0) 已下发"
    if decision.action == "stop":
        device.follow_off()
        device.safe_stop()
        return "已下发停止跟随 + safe_stop"
    return "无动作"


def run_live(args: argparse.Namespace) -> int:
    if not args.allow_motion:
        print(
            "拒绝运行：跟随属于 L3。请确认已获现场授权、场地平整开阔、有人监护、可触及电源键，"
            "然后加 --allow-motion。",
            file=sys.stderr,
        )
        return 10
    link = connect(args.host, allow_write=True, confirm_motion=True, identity_file=args.identity)
    device = Device(link)
    heartbeat = args.heartbeat_timeout if args.heartbeat_timeout and args.heartbeat_timeout > 0 else None
    session = FollowDetourSession(
        FollowSupervisor(
            max_distance=args.max_distance,
            hard_stop_distance=args.hard_stop_distance,
            mode=args.mode,
        ),
        heartbeat_timeout_s=heartbeat,
    )
    enabled = False
    print(
        "监督器已启动（绕行层在没有机体点云时不会改道）。Ctrl+C 退出。当前状态："
        + session.supervisor.state
    )
    started = time.monotonic()
    try:
        while True:
            if args.duration and time.monotonic() - started >= args.duration:
                break
            try:
                now = time.monotonic()
                if heartbeat is not None:
                    session.note_heartbeat(now)
                decision = session.step(DetourObservation(follow=_snapshot(device)))
            except VbotError as exc:
                print("观测失败：{}".format(exc), file=sys.stderr)
                time.sleep(args.interval)
                continue
            if decision.action != "wait":
                detail = _execute(device, decision)
                if decision.action == "enable":
                    session.confirm_enabled()
                    enabled = True
                elif decision.action in ("disable", "stop"):
                    session.confirm_disabled(reason=decision.reason)
                    enabled = False
                elif decision.action in ("resume", "detour"):
                    enabled = True
                print("[{}] {} -> {}：{}".format(decision.state, decision.action, detail, decision.reason))
            time.sleep(args.interval)
    except KeyboardInterrupt:
        print("\n收到 Ctrl+C，收尾中…")
    finally:
        try:
            if enabled:
                device.follow_off()
                print("已下发 follow.set(target_state=0)")
        finally:
            link.close()
    return 0


SIMULATION_STEPS = [
    ("就绪：站立 + 标签在线 + 距离 1.5m", {"posture": 1, "motion": 0, "tag": "RANGING", "distance": 1.5}),
    ("距离拉大到 3.4m", {"distance": 3.4}),
    ("标签掉线", {"tag": "IDLE"}),
    ("标签持续掉线 4s", {"tag": "IDLE", "wait": 4.0}),
]


def run_simulate(args: argparse.Namespace) -> int:
    print("SIMULATION：以下观测是脚本合成的，只验证状态机，不代表任何真实设备读数。")
    supervisor = FollowSupervisor(
        max_distance=args.max_distance, hard_stop_distance=args.hard_stop_distance, mode=args.mode
    )
    now = 0.0
    trace = []
    for label, changes in SIMULATION_STEPS:
        now += changes.pop("wait", 0.5)
        base = {"posture": 1, "motion": 0, "tag": "RANGING", "distance": 1.5, "confidence": 80.0}
        base.update(changes)
        observation = FollowObservation(
            now=now,
            status={"status": {"posture": base["posture"], "motion": base["motion"]}, "age_ms": 50},
            uwb={"uwb_state": {"state_name": base["tag"], "battery_percentage": 80}, "age_ms": 100},
            ranging={"ranging": {"distance": base["distance"], "pos_confidence": base["confidence"]}, "age_ms": 100},
        )
        decision = supervisor.step(observation)
        if decision.action == "enable":
            supervisor.confirm_enabled()
        if decision.action in ("disable", "stop"):
            supervisor.confirm_disabled(reason=decision.reason)
        trace.append({"step": label, "state": decision.state, "action": decision.action, "reason": decision.reason})
        print("[{}] {} -> {}：{}".format(decision.state, decision.action, label, decision.reason))
    print(json.dumps({"simulation": True, "trace": trace}, ensure_ascii=False, indent=2))
    return 0


def run_simulate_detour(_args: argparse.Namespace) -> int:
    from vbotkit.detour_sim import run_detour_scenarios

    print(
        "SIMULATION：下面是合成平面里的机器人、料箱和标签，不是设备读数，"
        "也不能当成实机已经会绕开障碍的证据。"
    )
    report = run_detour_scenarios()
    for episode in report["episodes"]:
        print(
            "{label}: 距标签 {dist} m，最近间隙 {gap} m，命令 {modes}".format(
                label=episode["label"],
                dist=episode["final_tag_distance"],
                gap=episode["min_gap_m"],
                modes=" -> ".join(episode["command_modes"]) or "（无）",
            )
        )
        if episode["label"] == "pallet_detour":
            print(episode["ascii"])
    summary = {
        "simulation": True,
        "not_a_device_reading": True,
        "ok": report["ok"],
        "failures": report["failures"],
        "episodes": [
            {
                "label": episode["label"],
                "final_tag_distance": episode["final_tag_distance"],
                "min_gap_m": episode["min_gap_m"],
                "entered_obstacle": episode["entered_obstacle"],
                "command_modes": episode["command_modes"],
                "detour_commands": episode["detour_commands"],
                "velocity_commands": episode["velocity_commands"],
            }
            for episode in report["episodes"]
        ],
    }
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    if not report["ok"]:
        print("仿真不变量失败：{}".format(report["failures"]), file=sys.stderr)
        return 4
    return 0


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    if args.simulate_detour:
        return run_simulate_detour(args)
    if args.simulate:
        return run_simulate(args)
    if not args.host:
        print("必须给 --host（连真机）或 --simulate（离线状态机）", file=sys.stderr)
        return 2
    try:
        return run_live(args)
    except VbotError as exc:
        print("错误：{}".format(exc), file=sys.stderr)
        return 4 if exc.stage == "device_env" else 3


if __name__ == "__main__":
    raise SystemExit(main())
