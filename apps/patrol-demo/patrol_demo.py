#!/usr/bin/env python3
"""巡检 demo：按点位表逐点导航 + 可选拍照，生成 JSON 报告。

前置：
1. 设备已完成建图，并在 App/CLI 里命名为 ``<map_name>``；
2. 设备已处于该地图的 LOCALIZATION 且 ``loc_status=TRACKING``；
3. 点位表中的 x/y/yaw 是建图/定位后实测的世界坐标，不是猜的。

用法::

    python3 patrol_demo.py --check-route route.example.json      # 只校验路线（离线）
    python3 patrol_demo.py --host vbot@IP --route route.json --allow-motion \
        --output reports/2026-12-01

``--check-route`` 不连设备；真机模式属于 L3（导航），必须显式 ``--allow-motion``。
报告只写 ``commanded/failed``，不写"已到达"——导航接口没有到达终态。
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "packages" / "vbotkit" / "src"))

from vbotkit import connect  # noqa: E402
from vbotkit.errors import VbotError, exit_code_for  # noqa: E402
from vbotkit.patrol import PatrolRunner, load_route  # noqa: E402
from vbotkit.sdk import Device  # noqa: E402


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--route", help="路线 JSON 文件")
    parser.add_argument("--check-route", help="只校验路线文件，不连设备")
    parser.add_argument("--host", help="vbot@<设备 IP>")
    parser.add_argument("--allow-motion", action="store_true", help="确认已获现场授权（L3）")
    parser.add_argument("--output", default="reports/patrol", help="报告与照片输出目录")
    parser.add_argument("--stop-distance", type=float, help="到点停止距离（米），默认交给设备")
    parser.add_argument("--identity", help="SSH 私钥路径")
    return parser


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)

    route_path = args.check_route or args.route
    if not route_path:
        print("必须给 --route 或 --check-route", file=sys.stderr)
        return 2
    try:
        route = load_route(route_path)
    except VbotError as exc:
        print("路线无效：{}".format(exc), file=sys.stderr)
        return 12

    print("路线 {}：地图 {}，{} 个点位".format(route.name, route.map_name, len(route.waypoints)))
    for wp in route.waypoints:
        print("  - {}: x={:.2f} y={:.2f} yaw={:.2f} photo={}".format(wp.name, wp.x, wp.y, wp.yaw, wp.photo))
    if args.check_route:
        print("路线校验通过（未连接设备）")
        return 0

    if not args.host:
        print("真机模式必须给 --host", file=sys.stderr)
        return 2
    if not args.allow_motion:
        print("拒绝运行：巡检包含导航（L3）。确认现场安全并获授权后加 --allow-motion。", file=sys.stderr)
        return 10

    try:
        session = connect(args.host, allow_write=True, confirm_motion=True, identity_file=args.identity)
    except VbotError as exc:
        print("错误：{}".format(exc), file=sys.stderr)
        return exit_code_for(exc)
    device = Device(session)
    try:
        slam = device.slam.status()
        localization = slam.get("localization_ready")
        if not localization:
            print(
                "拒绝开始：当前没有处于可用定位（localization_ready=false）。先加载地图并等 loc_status=TRACKING。",
                file=sys.stderr,
            )
            return 11
        status = device.status()
        posture = status.get("status", {}).get("posture")
        if posture != 1:
            print("拒绝开始：姿态不是 STANDING（当前 {}）。先站起并确认稳定。".format(posture), file=sys.stderr)
            return 11

        runner = PatrolRunner(device, route, outdir=args.output, stop_distance=args.stop_distance)
        result = runner.run()
        report_path = result.write(str(Path(args.output) / ("patrol-{}.json".format(int(time.time())))))
        print("巡检结束：{}".format(result.summary()))
        print("报告：{}".format(report_path))
        return 0 if result.summary()["failed"] == 0 else 8
    finally:
        session.close()


if __name__ == "__main__":
    raise SystemExit(main())
