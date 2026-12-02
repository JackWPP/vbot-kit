# App 功能 ↔ 公开接口 parity

本文件回答用户第一个诉求：**"通过 SSH 复刻 App 的所有功能"**。App 功能从官方介绍、
App Store 页面与公开评测中整理；"可用接口"只列上游 `release/V1.6.0` 的 Schema/文档
里确认过的路由与服务。**表中没有证据的行不写。**

图例：✅ 已实现 · 🟡 待接线（接口已确认） · 🟠 部分（只打通一段） · ⛔ 无公开接口 ·
❔ 未核实。

## 1. 连接与设备信息

| App 功能 | 可用接口 | 状态 | 备注 |
| --- | --- | --- | --- |
| 蓝牙/网络连接与设备管理 | 仅 SSH（非 App 通道） | 🟡 | 蓝牙配网是 App 私有通道，⛔ |
| 关于/应用版本 | `/ota_version`、`/firmware_version/{motor,servo,lidar,uwb}` | ✅ | 版本必须读实测字符串，不硬编码 |
| 电量与充电 | `/bms_state`（`soc_percent`、`voltage_mv`、`current_ma`、充电器状态） | ✅ | `0%` 是合法值 |
| 实时状态 | `/locomotion/status`、`/locomotion/body_action_status`、`/locomotion/head_status` | ✅（status 快照；两个子状态待接线） | `heartbeat_seq` 用于新鲜度 |
| OTA 升级 | 无 | ⛔ | 只有版本只读；不做升级流程 |

## 2. 运控

| App 功能 | 可用接口 | 状态 | 备注 |
| --- | --- | --- | --- |
| 遥控移动/限速 | `/locomotion/velocity_command`（ROS `/vel_cmd`） | 🟡 | quickstart 已实机验证；vbotkit 待接线 |
| 站起/趴下/唤醒 | `/locomotion/set_run_mode`（MANUAL + `traction_user_param`）、`/locomotion/lowlevel_action`（`SAFE_LAYDOWN_SEQUENCE=4`） | 🟡 | 低功耗下站起可能 `SAFETY_REJECTED` |
| 动作表演（预设动作） | `/rcp/execute_task`（`DAG_PRESET_REF`，如 `actions/WAVE.json`） | 🟡 | bridge 同时只允许 1 个 goal |
| 头部动作 | `/locomotion/head_action`（`ANGLE_CONTROL` / `STREAM`） | 🟡 | 角度单位见接口文档 |
| 急停 | `/locomotion/control_enable`（SetBool）= 软停；`safe-stop` 序列 | 🟠 | 不是硬件急停 |

## 3. 视觉与交互

| App 功能 | 可用接口 | 状态 | 备注 |
| --- | --- | --- | --- |
| 实时图传 | `/image_left_raw/h265`、`_half`、`_quarter`、`_undistort`、右侧同构 | ✅ `camera.stream`（H.265 裸流 best-effort 落盘，不解码；帧率与画质未实机验证） | single-writer，与拍照互斥 |
| 拍照 | `/get_jpeg_images` | ✅（未实机验证） | 请求尺寸只是通道选择参考，响应尺寸才是权威 |
| 屏幕表情 | `/display_node/play_emotion`、`/display_node/get_supported_emotions` | ✅（未实机验证） | `mode` 是资源 ID，不是枚举值 |
| 耳灯/氛围灯 | `/light_node/control`、`/light_node/gradient`、`/light/ear_modulation` | ✅（未实机验证） | `ear_modulation` 是亮度乘数，未接线 |
| 语音播报 | `/speech/set_speak`（`HUMAN_VOICE` / `MACHINE_LANGUAGE`） | ✅（未实机验证） | ROS 侧名字是 `/set_speak`；受理不等于播完 |
| 语音指令识别 | `/speech/asr_result`、`/voice/event` | ✅ 已接 `audio.asr`/`audio.events`（只读，未实机） | 唤醒词/闲聊配置在 `/speech_control` |
| 音量 | `/volume_control` | ✅（未实机验证） | 返回 `current_volume` 才是结果 |
| 屏幕显示图片 | `/display_node/display_imgs` | ✅（未实机验证） | 需要编解码与尺寸限制；请求上限 8 MiB |

## 4. 空间智能

| App 功能 | 可用接口 | 状态 | 备注 |
| --- | --- | --- | --- |
| 建图 | `/slam/set_slam_mode`（`MAPPING`） | 🟡 | 需人看护移动；`map_status` 为完成证据 |
| 定位/重定位 | `LOCALIZATION` + `map_name` + `request_reloc` | 🟡 | 重定位失败要显式报告 |
| 地图保存/加载 | `MAPPING`+名字=保存；`LOCALIZATION`+名字=加载 | 🟡 | 等待 `SAVING → READY` |
| 地图预览 | `/slam/grid_map/compressed`（PNG + 分辨率/原点） | 🟡 | 2D 渲染由上层做 |
| 地图查询/空间标签 | `/slam/query_map`（FOV/PIXEL） | 🟠 | **标签名→世界坐标的映射未公开**；只能按视野/像素查点 |
| 命名地点导航 | `FollowMode.NAV_TO_POINT`（x/y/yaw） | 🟡 | 世界坐标需自建"地点表" |
| 语义导航（说一句话就去） | `SYNC_SEMANTIC_NAV` / `ASYNC_SEMANTIC_NAV` + `prompt` | ❔ | 字段存在，效果需实机验证 |
| 3D 地图展示 | 无（只有 2D 栅格图与点云查询） | ⛔ | App 的 3D 渲染是其私有实现 |

## 5. 移动智能

| App 功能 | 可用接口 | 状态 | 备注 |
| --- | --- | --- | --- |
| 领航/探路 | `FollowMode.ROAMING` | 🟠 | quickstart 未验证领航；需实机 |
| 跟随/户外伴随 | `FollowMode.FOLLOWING` / `ACCOMPANY` | 🟠 | `FOLLOWING` 已于 2026-12-02 实机走到标签附近；`ACCOMPANY` 未实机。demo 的 live 路径当天没跑 |
| 跟随遇障绕行 | 仍走 `/function/following`：`NAV_TO_POINT`（local 绕行点）后交回 `FOLLOWING` | 🟠 | 离线仿真。不写速度、不绕过 T0。实机未验证；`NAV_TO_POINT` 2026-12-02 受理后即停 |
| 主人标签状态 | `/uwb/state`、`/uwb/ranging` | 🟡 | 距离/角度/置信度可直接用 |
| 5 档速度 | `max_xvel`（跟随请求字段） | 🟡 | 档位→速度映射需实测，不照抄 App |
| 识别人/打招呼 | `/perception/detections2d`、`/perception/poses` | 🟡 | 无身份、无三维位置 |
| 近距离防护 | 无公开开关 | ⛔ | 内置安全行为，不要绕过 |
| 主人标签按键/蜂鸣找标签 | 无 | ⛔ | 标签固件行为，未公开 |
| 亲密度/等级/解锁动作 | 无 | ⛔ | App 业务层 |

## 6. 明确做不到（⛔/❔）

- **OTA 升级**：只有 `/ota_version` 只读。
- **蓝牙配网**：App 私有通道，工作区规约也禁止扫描/改网络。
- **Avatar 数字替身**：蜂窝远程图传走云通道，公开接口没有对应能力。
- **Agent 对话/记忆/性格/定时任务**：可能有设备内容 API / MCP 路径，但**未核实**，标记 ❔，
  先不做。
- **App 的 3D 地图与"空间标签"编辑体验**：只能自建（建图 + 2D 预览 + 自己的标签表）。

## 7. 对"复刻"的重新定义

严格意义上"复刻 App 所有功能"不成立：一部分是 App 私有通道，一部分是 App 业务层。
可交付的目标是：

> **App 里由公开接口驱动、且不依赖云通道的能力，全部可以通过 `vbot` 命令行与 SDK
> 完成，并可在脚本里组合。**

这条口径写进了 `packages/vbotkit/src/vbotkit/parity.py`（机器可读）与本文件（人类可读），
新增能力时两边同步。

## 8. 证据来源

- `.reference/vbot-lab`（`release/V1.6.0`）：`schemas/ros2/routes.json`、
  `schemas/ros2/*/`、`docs/interfaces/*.zh-CN.md`、`docs/guides/*.zh-CN.md`、
  `catalog/capabilities.json`。
- `vbot-quickstart/README.md` 第 4 节（实机记录：拍照、播报、UWB、跟随、遥控器）。
- App 能力：App Store 页面与公开评测（2026 年产品资料），仅用于确定"App 有什么"，
  **不作为接口证据**。
