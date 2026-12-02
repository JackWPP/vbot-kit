"""能力注册表：vbotkit 的唯一能力命名与访问级别来源。

设计约束（对应工作区 AGENTS.md 第 1、2、8 节）：

* 访问级别随"任务"，不随"技术能力"。能调用不等于获准调用。
* L0 只在本机；L1 设备只读；L2 设备写入/交互；L3 运动或可能影响运动。
* 能力实现状态分三档：``implemented``（本基座已实现）、``planned``（已定接口、
  尚未接线）、``app_only``（App 有、公开接口未确认，禁止臆造）。
* 设备端 Agent 与电脑端 CLI/SDK 共用本表；``hello`` 会回报实际可用能力。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Dict, Iterable, List, Optional, Tuple

L0 = "L0"
L1 = "L1"
L2 = "L2"
L3 = "L3"

_LEVEL_ORDER = {L0: 0, L1: 1, L2: 2, L3: 3}


@dataclass(frozen=True)
class Capability:
    name: str
    level: str
    summary: str
    requires_rclpy: bool = True
    implemented: bool = False
    #: 该能力依赖的上游接口（用于和接口目录交叉校验）。
    routes: Tuple[str, ...] = ()
    #: L3 能力必须声明安全语义（decisions.md B7）：completion 表示受理与物理完成的关系。
    safety: Optional[Dict[str, Any]] = None

    @property
    def needs_authorization(self) -> bool:
        return self.level in (L2, L3)

    @property
    def is_motion(self) -> bool:
        return self.level == L3


def _cap(
    name: str,
    level: str,
    summary: str,
    *,
    requires_rclpy: bool = True,
    implemented: bool = False,
    routes: Iterable[str] = (),
    safety: Optional[Dict[str, Any]] = None,
) -> Capability:
    return Capability(
        name=name,
        level=level,
        summary=summary,
        requires_rclpy=requires_rclpy,
        implemented=implemented,
        routes=tuple(routes),
        safety=safety,
    )


CAPABILITIES: Tuple[Capability, ...] = (
    # ---- 基座自身（不依赖 ROS） ----
    _cap("ping", L0, "连通性与往返时延探测", requires_rclpy=False, implemented=True),
    _cap("agent.info", L0, "Agent 版本、设备主机信息、rclpy 可用性", requires_rclpy=False, implemented=True),
    _cap("caps.list", L0, "列出 Agent 实际注册的能力", requires_rclpy=False, implemented=True),
    _cap("stream.echo", L0, "测试用回显流（不产生设备行为）", requires_rclpy=False, implemented=True),
    # ---- 设备只读 ----
    _cap("device.info", L1, "应用版本、机型、固件版本", routes=("/ota_version", "/firmware_version/*"), implemented=True),
    _cap("status.subscribe", L1, "本体状态流（姿态/运动/动作/心跳）", routes=("/locomotion/status",), implemented=True),
    _cap("battery.read", L1, "电量、电压、电流与告警", routes=("/bms_state",), implemented=True),
    _cap("imu.read", L1, "IMU 单帧/窗口采样", routes=("/imu_raw",)),
    _cap(
        "motion.precheck",
        L1,
        "运动前只读前置（状态新鲜/姿态/低功耗）",
        implemented=True,
        routes=("/locomotion/status", "/locomotion/body_action_status", "/system/sm_status"),
    ),
    _cap("uwb.state", L1, "主人标签连接状态与电量", implemented=True, routes=("/uwb/state",)),
    _cap(
        "follow.precheck",
        L1,
        "跟随前只读预检（状态/姿态/标签在线）",
        implemented=True,
        routes=("/locomotion/status", "/uwb/state", "/uwb/ranging"),
    ),
    _cap("uwb.ranging", L1, "主人标签测距/测角流", implemented=True, routes=("/uwb/ranging",)),
    _cap(
        "perception.detections",
        L1,
        "2D 人体检测框流",
        implemented=True,
        routes=("/perception/detections2d",),
    ),
    _cap("perception.poses", L1, "17 关键点姿态流", implemented=True, routes=("/perception/poses",)),
    _cap("slam.status", L1, "建图/定位/里程计状态与地图名", implemented=True, routes=("/slam/status", "/odometry")),
    _cap("slam.map_tile", L1, "栅格地图 PNG 预览", implemented=True, routes=("/slam/grid_map/compressed",)),
    _cap("slam.query_map", L1, "地图空间查询（视野/像素）", implemented=True, routes=("/slam/query_map",)),
    _cap("audio.asr", L1, "语音识别结果流", routes=("/speech/asr_result",), implemented=True),
    _cap("audio.events", L1, "语音事件（唤醒/命令词/TTS 起止）", routes=("/voice/event",), implemented=True),
    # ---- 设备写入/交互 ----
    _cap("camera.photo", L2, "JPEG 拍照（single-writer，与图传互斥）", routes=("/get_jpeg_images",), implemented=True),
    _cap(
        "camera.frame_meta",
        L2,
        "等一帧 H.265 并只返回元数据（不含画面）",
        routes=("/image_left_raw/h265_quarter",),
        implemented=True,
    ),
    _cap(
        "camera.stream",
        L2,
        "H.265 帧流（best effort，不解码；落盘由电脑侧负责）",
        routes=("/image_left_raw/h265", "/image_left_raw/h265_half", "/image_left_raw/h265_quarter", "/image_right_raw/h265"),
        implemented=True,
        safety={
            "completion": "commanded_only",
            "note": "相机占用与隐私：需 --allow-write；只有帧数/时长 sidecar 能证明录到了什么",
        },
    ),
    _cap(
        "audio.speak",
        L2,
        "TTS 播报（文本或 wave 资源）；受理不等于播完",
        routes=("/speech/set_speak",),
        implemented=True,
    ),
    _cap(
        "audio.volume",
        L2,
        "设置音量并读取 current_volume",
        routes=("/volume_control",),
        implemented=True,
    ),
    _cap(
        "system.emotion",
        L2,
        "屏幕表情播放（mode 是资源 ID，不是枚举值）",
        routes=("/display_node/play_emotion",),
        implemented=True,
    ),
    _cap(
        "system.emotions",
        L1,
        "查询屏幕支持的表情资源列表",
        routes=("/display_node/get_supported_emotions",),
        implemented=True,
    ),
    _cap(
        "system.light",
        L2,
        "耳灯基础/自定义模式控制",
        routes=("/light_node/control",),
        implemented=True,
    ),
    _cap(
        "system.light_gradient",
        L2,
        "耳灯渐变灯效",
        routes=("/light_node/gradient",),
        implemented=True,
    ),
    _cap(
        "system.display_images",
        L2,
        "屏幕显示图像（ShowImg + duration_ms）",
        routes=("/display_node/display_imgs",),
        implemented=True,
    ),
    _cap(
        "system.display_status",
        L1,
        "屏幕状态只读采样",
        routes=("/display_node/status",),
        implemented=True,
    ),
    _cap(
        "system.light_status",
        L1,
        "耳灯状态只读采样",
        routes=("/light_node/status",),
        implemented=True,
    ),
    _cap(
        "slam.set_mode",
        L2,
        "切换里程计/建图/定位模式",
        implemented=True,
        routes=("/slam/set_slam_mode",),
    ),
    _cap(
        "slam.save_map",
        L2,
        "结束建图并保存地图",
        implemented=True,
        routes=("/slam/set_slam_mode",),
    ),
    _cap(
        "slam.load_map",
        L2,
        "加载地图并定位",
        implemented=True,
        routes=("/slam/set_slam_mode",),
    ),
    # ---- 运动 ----
        _cap(
        "motion.wake",
        L3,
        "退出低功耗",
        implemented=True,
        routes=("/system/power_saving/enable", "/system/sm_status"),
        safety={
            "completion": "completed_signal",
            "field_supervision": "required",
            "note": "受理/启动≠物理完成，完成后用 status/precheck 核对",
        },
    ),

        _cap(
        "motion.stand",
        L3,
        "站起",
        implemented=True,
        routes=("/locomotion/set_run_mode",),
        safety={
            "completion": "action_continues",
            "field_supervision": "required",
            "note": "受理/启动≠物理完成，完成后用 status/precheck 核对",
        },
    ),

        _cap(
        "motion.lie_down",
        L3,
        "趴下",
        implemented=True,
        routes=("/locomotion/lowlevel_action",),
        safety={
            "completion": "completed_signal",
            "field_supervision": "required",
            "note": "受理/启动≠物理完成，完成后用 status/precheck 核对",
        },
    ),

        _cap(
        "motion.velocity",
        L3,
        "速度流控制（20Hz + deadman）",
        implemented=True,
        routes=("/locomotion/velocity_command",),
        safety={
            "completion": "commanded_only",
            "deadman_ms": 200,
            "heartbeat_ms": 250,
            "limits": {"linear_x": 0.5, "linear_y": 0.5, "angular_z": 1.0, "rate_hz": 20},
            "zero_on_exit": True,
            "field_supervision": "required",
        },
    ),

        _cap(
        "motion.safe_stop",
        L3,
        "软件安全停止（非急停）",
        implemented=True,
        routes=("/locomotion/velocity_command", "/locomotion/lowlevel_action"),
        safety={
            "completion": "completed_signal",
            "field_supervision": "required",
            "note": "受理/启动≠物理完成，完成后用 status/precheck 核对",
        },
    ),

        _cap(
        "motion.head",
        L3,
        "头部角度控制",
        implemented=True,
        routes=("/locomotion/head_action",),
        safety={
            "completion": "commanded_only",
            "field_supervision": "required",
            "note": "头部/速度是持续控制量，退出时要归零或释放",
        },
    ),

    _cap(
        "rcp.run",
        L3,
        "RCP 动作/DAG 执行（单 goal 串行）",
        routes=("/rcp/execute_task",),
        implemented=True,
        safety={
            "completion": "commanded_only",
            "field_supervision": "required",
            "note": "未收到 result 不得宣称动作完成；GOAL_BUSY 无法从 ROS 层区分",
        },
    ),
    _cap(
        "follow.set",
        L3,
        "跟随/领航/导航模式开关",
        implemented=True,
        routes=("/function/following",),
        safety={
            "completion": "action_continues",
            "field_supervision": "required",
            "note": "服务受理不代表开始跟随；停止用 target_state=0，现场需能触及电源键",
        },
    ),
    _cap(
        "nav.go_to",
        L3,
        "按目标点导航（NAV_TO_POINT）",
        implemented=True,
        routes=("/function/following", "/slam/get_path_to_target"),
        safety={
            "completion": "action_continues",
            "field_supervision": "required",
            "note": "到达必须靠 slam.status + 现场确认；未定位就绪前不下发",
        },
    ),
)

CAPABILITY_MAP: Dict[str, Capability] = {c.name: c for c in CAPABILITIES}


def get(name: str) -> Optional[Capability]:
    return CAPABILITY_MAP.get(name)


def level_of(name: str) -> Optional[str]:
    cap = CAPABILITY_MAP.get(name)
    return cap.level if cap else None


def by_level(level: str) -> List[Capability]:
    return [c for c in CAPABILITIES if c.level == level]


def implemented() -> List[Capability]:
    return [c for c in CAPABILITIES if c.implemented]


def at_most(level: str) -> List[Capability]:
    limit = _LEVEL_ORDER[level]
    return [c for c in CAPABILITIES if _LEVEL_ORDER[c.level] <= limit]


def names() -> List[str]:
    return [c.name for c in CAPABILITIES]
