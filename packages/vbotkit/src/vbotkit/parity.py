"""App 功能 ↔ 公开接口 parity 矩阵。

这张表是本项目"通过 SSH 复刻 App"的验收清单：每个 App 功能要么落在某个
vbotkit 能力上，要么明确标注为"公开接口未确认"，**不允许**用猜测的接口
填充。状态含义：

``implemented``
    vbotkit 已实现，且有离线测试。
``planned``
    上游 Schema/文档已确认接口存在，vbotkit 尚未接线。
``partial``
    只打通了其中一段（如只读样本可拿，但端到端行为未核实）。
``app_only``
    App 有、当前公开接口无法确认；不做、也不臆造。
``unknown``
    接口或行为尚未核实（例如 OTA 与 Agent 记忆类能力）。
"""

from __future__ import annotations

from typing import Dict, List

STATUS_LABELS: Dict[str, str] = {
    "implemented": "已实现",
    "planned": "待接线",
    "partial": "部分",
    "app_only": "无公开接口",
    "unknown": "未核实",
}

PARITY: List[Dict[str, str]] = [
    # ---- 连接与设备信息 ----
    {
        "id": "connect",
        "app": "网络连接与设备管理",
        "capability": "agent.info",
        "status": "implemented",
        "note": "SSH 通道 + Agent 握手；蓝牙配网属于 App 私有通道",
    },
    {
        "id": "device.version",
        "app": "关于/版本信息",
        "capability": "device.info",
        "status": "implemented",
        "note": "/ota_version 与 /firmware_version/*；版本必须读实测字符串",
    },
    {
        "id": "battery",
        "app": "电量与充电状态",
        "capability": "battery.read",
        "status": "implemented",
        "note": "/bms_state；0% 是合法值，缺失才是失败",
    },
    {
        "id": "status",
        "app": "实时状态（姿态/动作）",
        "capability": "status.subscribe",
        "status": "implemented",
        "note": "/locomotion/status + body/head action status",
    },
    # ---- 运控 ----
    {
        "id": "remote",
        "app": "遥控移动与限速",
        "capability": "motion.velocity",
        "status": "implemented",
        "note": "quickstart 已用 /vel_cmd 验证；vbotkit 已接 motion.velocity（liveliness 与 deadman 未实机验证）",
    },
    {
        "id": "posture",
        "app": "站起/趴下/低功耗唤醒",
        "capability": "motion.stand",
        "status": "implemented",
        "note": "set_run_mode(MANUAL) 与 lowlevel_action(SAFE_LAYDOWN_SEQUENCE)",
    },
    {
        "id": "action",
        "app": "动作表演（预设动作）",
        "capability": "rcp.run",
        "status": "implemented",
        "note": "/rcp/execute_task；bridge 同时只允许一个 goal；未收到 result 不宣称完成",
    },
    {
        "id": "head",
        "app": "头部动作/跟随视线",
        "capability": "motion.head",
        "status": "implemented",
        "note": "/locomotion/head_action ANGLE_CONTROL/STREAM",
    },
    # ---- 视觉与交互 ----
    {
        "id": "video",
        "app": "实时图传（1080p）",
        "capability": "camera.stream",
        "status": "implemented",
        "note": "H.265 裸流 best-effort 落盘（不解码）；1080p 帧率与 App 画质未实机验证",
    },
    {
        "id": "photo",
        "app": "拍照",
        "capability": "camera.photo",
        "status": "implemented",
        "note": "/get_jpeg_images；响应尺寸才是权威",
    },
    {
        "id": "detection",
        "app": "人体检测（看人/离人）",
        "capability": "perception.detections",
        "status": "implemented",
        "note": "/perception/detections2d；只有像素框，无身份/三维位置；空数组=该帧无人",
    },
    {
        "id": "pose",
        "app": "人体关键点（姿态/手势基础）",
        "capability": "perception.poses",
        "status": "implemented",
        "note": "confidence 是 logit；只在 pose 模型下发；手势标签需自研",
    },
    {
        "id": "emotion",
        "app": "屏幕表情",
        "capability": "system.emotion",
        "status": "implemented",
        "note": "play_emotion 的 mode 是资源 ID，不是枚举值",
    },
    {
        "id": "light",
        "app": "耳灯/氛围灯",
        "capability": "system.light",
        "status": "implemented",
        "note": "/light_node/control 与 gradient",
    },
    {
        "id": "speak",
        "app": "语音播报",
        "capability": "audio.speak",
        "status": "implemented",
        "note": "/speech/set_speak；受理不等于播完",
    },
    {
        "id": "asr",
        "app": "语音指令（识别结果/语音事件）",
        "capability": "audio.asr",
        "status": "implemented",
        "note": "/speech/asr_result 与 /voice/event 只读；唤醒词/闲聊开关属 /speech_control（尚未接线）",
    },
    # ---- 空间智能 ----
    {
        "id": "mapping",
        "app": "建图",
        "capability": "slam.set_mode",
        "status": "implemented",
        "note": "MAPPING 模式 + 人看护移动；切换影响共用 SLAM 会话",
    },
    {
        "id": "localization",
        "app": "定位/重定位",
        "capability": "slam.load_map",
        "status": "implemented",
        "note": "LOCALIZATION + map_name；request_reloc 触发重定位",
    },
    {
        "id": "map.manage",
        "app": "地图保存/加载/预览",
        "capability": "slam.save_map",
        "status": "implemented",
        "note": "slam.status 的 map_status 才是完成证据",
    },
    {
        "id": "map.tags",
        "app": "空间标签与地图查询",
        "capability": "slam.query_map",
        "status": "implemented",
        "note": "标签名到世界坐标的映射未公开，只能按视野/像素查询",
    },
    {
        "id": "navigate",
        "app": "按命名地点导航",
        "capability": "nav.go_to",
        "status": "implemented",
        "note": "FollowMode.NAV_TO_POINT；2026-12-02 实机：受理后只动几下就停（前方有障碍），未到达目标；命名点位需 target_name",
    },
    {
        "id": "semantic",
        "app": "语义导航（说一句话就去）",
        "capability": "follow.set",
        "status": "implemented",
        "note": "SYNC/ASYNC_SEMANTIC_NAV + prompt 字段；语义理解质量与 goal_frame 指派未实机验证",
    },
    # ---- 移动智能 ----
    {
        "id": "pilot",
        "app": "领航/探路",
        "capability": "follow.set",
        "status": "partial",
        "note": "FollowMode.ROAMING；quickstart 只验证了跟随开关，未验证领航",
    },
    {
        "id": "follow",
        "app": "跟随/户外伴随（主人标签）",
        "capability": "follow.set",
        "status": "implemented",
        "note": "FOLLOWING 已实机确认物理跟随（2026-12-02，标签静止时机器人走到 0.9 m）；ACCOMPANY 未实机；status.motion 不反映跟随",
    },
    {
        "id": "uwb",
        "app": "主人标签状态与测距",
        "capability": "uwb.ranging",
        "status": "implemented",
        "note": "/uwb/ranging 与 /uwb/state；标签电量可读",
    },
    {
        "id": "speed",
        "app": "5 档速度",
        "capability": "follow.set",
        "status": "planned",
        "note": "max_xvel 字段；档位到速度的映射需实测，不照抄 App 数值",
    },
    {
        "id": "detect",
        "app": "识别人体/打招呼",
        "capability": "perception.detections",
        "status": "implemented",
        "note": "只读 2D 检测；无身份与三维位置",
    },
    # ---- 明确无公开接口 ----
    {
        "id": "ota",
        "app": "OTA 升级",
        "capability": None,
        "status": "app_only",
        "note": "公开接口只有 /ota_version 只读；升级流程不外露",
    },
    {
        "id": "wifi",
        "app": "蓝牙配网",
        "capability": None,
        "status": "app_only",
        "note": "App 私有通道；工作区规约也禁止扫描/改网络",
    },
    {
        "id": "avatar",
        "app": "Avatar 数字替身（蜂窝远程）",
        "capability": None,
        "status": "app_only",
        "note": "云通道未公开；不要用 SSH 模拟成等价能力",
    },
    {
        "id": "tag_button",
        "app": "主人标签按键自定义/蜂鸣找标签",
        "capability": None,
        "status": "app_only",
        "note": "UWB 状态可读，但按键映射与蜂鸣触发未公开",
    },
    {
        "id": "guard",
        "app": "近距离防护",
        "capability": None,
        "status": "app_only",
        "note": "内置安全行为，未见公开开关；不要绕过",
    },
    {
        "id": "agent_chat",
        "app": "Agent 对话/记忆/性格/定时任务",
        "capability": None,
        "status": "unknown",
        "note": "设备内容 API 与 MCP 或许可用，未核实；先不做",
    },
    {
        "id": "level",
        "app": "亲密度/等级/解锁动作",
        "capability": None,
        "status": "app_only",
        "note": "App 业务层，不在设备接口内",
    },
    {
        "id": "follow.detour",
        "app": "跟随遇障绕行（官方跟随之上）",
        "capability": "follow.set",
        "status": "partial",
        "note": (
            "宿主侧检测卡住并给出 local 绕行点，经 NAV_TO_POINT 交回官方跟随，不写速度、不绕过 T0。"
            "离线仿真覆盖正前挡住/两侧空。实机未验证；2026-12-02 的 NAV_TO_POINT 受理后即停，不能把仿真当成已经会绕。"
        ),
    },
    {
        "id": "patrol",
        "app": "巡检（本项目自研 demo）",
        "capability": "nav.go_to",
        "status": "implemented",
        "note": "非 App 原有功能：apps/patrol-demo + vbotkit.patrol（离线验证，实机未验证）",
    },
]


def summary() -> Dict[str, int]:
    counts: Dict[str, int] = {}
    for item in PARITY:
        counts[item["status"]] = counts.get(item["status"], 0) + 1
    return counts


def gaps() -> List[Dict[str, str]]:
    return [item for item in PARITY if item["status"] in ("app_only", "unknown")]
