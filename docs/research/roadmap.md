# 路线图：从"复刻 App"到"安全帽主人标签 → 跟随/建图/巡检"

## 0. 先回答三个问题

**好做吗？** 分三块看：

| 能力 | 公开接口 | 判断 |
| --- | --- | --- |
| UWB 主人标签跟随 | `/function/following` + `/uwb/ranging` | **好做**。接口完整，quickstart 已实机验证开关与前置条件；剩下是状态机与现场调参 |
| 建图/定位 | `/slam/set_slam_mode` + `/slam/status` + `/odometry` + 栅格图 | **中等**。接口齐全，难点在"什么时候算建好/定位丢没丢"的证据判断与地图命名管理 |
| 巡检 | `NAV_TO_POINT` / `CIVIC_NAV` + 相机 + 感知 + 自定义点位表 | **中等偏难**。导航接口有，但"点位表"要自己建；户外长距离可靠性需实机迭代 |

**现在能做吗？** 能。离线部分（SDK/CLI/状态机/报告）今天就能做；实机部分需要明确的
设备授权与现场人；户外工厂场景需要先做**一轮标注过的实机验证**才能下"可用"结论。

**先做底座吗？** 应该先做，而且已经在做（`packages/vbotkit`）。理由：跟随、建图、巡检
三者共用同一条 SSH 通道、同一套状态订阅、同一套授权与错误语义；不先做底座，三个 demo
会各长一套脚本，后面没人敢改。

## 1. 阶段计划

### P0 底座（已完成骨架）

进度（2026-12-01）：传输 / 协议 / 会话 / 授权 / CLI / SDK 门面 / 设备端 Agent 已落地，
**406 个离线测试全绿（skip 6 个需真机的集成用例）**；接口目录（74 条路由、88 个枚举、
能力覆盖检查）已生成并可离线校验。设备端已注册 28 个能力，覆盖只读、相机、感知、SLAM、
运控与跟随，但**本机没有 rclpy，全部未实机验证**。

分层现状：

| 层 | 状态 |
| --- | --- |
| 传输（SSH、argv 分片运载 Agent、有界读写、超时与 EOF 分类） | 已实现 |
| 协议（JSONL v1、握手、请求关联、流、取消、日志） | 已实现 |
| 授权（L1 默认 / L2 写入 / L3 运动 + safety 约束） | 已实现 |
| 设备端能力 | 28 个已实现（L0 4 / L1 13 / L2 3 / L3 8） |
| 接口目录与交叉检查 | 已实现（离线） |
| 实机验证 | **未开始**（需要设备 + 现场人 + 用户授权） |

交付：
- `packages/vbotkit`：传输/协议/会话/授权/CLI/SDK 骨架；设备端 Agent（惰性 rclpy）。
- 离线测试：协议编解码、分片运载、有界读写、会话超时与授权、CLI 端到端（`--local-agent`）。
- 文档：架构、协议契约、parity 矩阵、本路线图。

验收：`python3 -m unittest discover -s tests` 全绿；`vbot --local-agent doctor` 通过；
`vbot parity` 能列出全部 App 功能与状态。

> 状态：已满足（406 tests OK，`vbot --local-agent doctor` 退出码 0，`vbot catalog` 覆盖检查通过）。

### P1 复刻 App 公开能力（进行中）

按 parity 表中 🟡 逐条接线：

1. 只读：`device.info` ✅、`battery` ✅、`status` ✅、`uwb.state`/`uwb.ranging` ✅、
   `slam.status` ✅、`perception.detections`/`poses` ✅（全部离线验证）。
2. 相机：`camera.photo` ✅（含 SHA256 / JPEG 结构 / 尺寸三重校验，未实机）、`camera.stream`
   （H.265 帧，未开始，single-writer 资源模型未定）。
3. 交互：`speak`、`volume`、`emotion`、`light`、`display_imgs`（能力已登记，设备端未接线）。
4. 运控：`motion.precheck`/`wake`/`stand`/`lie_down`/`safe_stop`/`head`/`velocity` ✅（离线）；
   `rcp.run` 待接线。
5. 空间：`slam.set_mode`/`save_map`/`load_map`/`map_tile`/`query_map` ✅（离线）、
   `follow.precheck`/`follow.set`/`nav.go_to` ✅（离线）。

验收：`vbot` 子命令覆盖 parity 表全部 🟡；每条能力有离线测试；L1 能力在目标设备上有
一次记录在案的实机跑通（版本、命令、输出、时间）。

### P2 安全帽主人标签跟随 demo（脚手架已交付，待实机）

设计要点：
- **测距主循环**：`/uwb/ranging`（距离、角度、置信度）+ `/uwb/state`（连接/测距中）+
  `/bms_state`（标签电量，低于阈值提示）。
- **跟随状态机**：`IDLE → ARMING → FOLLOWING → DEGRADED → STOPPING`；进入 FOLLOWING 前检查
  姿态 `STANDING`、无其他控制方、UWB 新鲜；`DEGRADED` 在标签丢连/置信度低/距离超界时
  降速或停。
- **失联降级**：连续 N 帧无标签 → 停止跟随并原地等待；禁止"盲走寻找"。
- **安全边界**：只用 `FollowMode.FOLLOWING` 与可选 `max_xvel`；不自己写速度控制；
  现场有人、平整开阔、可触及电源键。
- **可观测**：状态机每一步打点（本地 CSV/JSONL），demo 结束生成一份"跟随会话报告"。

进度（2026-12-01）：`packages/vbotkit/src/vbotkit/follow.py`（`FollowSupervisor` 状态机）与
`apps/follow-demo/` 已交付，10 个离线用例全绿；`--simulate` 可演示降级/停止路径；真机未验证。

进度（2026-12-02）：官方 `FOLLOWING` 已在实机确认会走到标签附近。同一天补了绕行层
`vbotkit.detour`：卡住且前方挡住、侧面空时给出绕行点，经 `NAV_TO_POINT` 交回跟随，
不写速度。`--simulate-detour` 与 `tests/test_detour.py` 在离线平面里复现"挡住要绕"。
雷达采样、手持端心跳的真机闭环、以及 `NAV_TO_POINT` 会不会真的走到绕行点，都还没做。

验收：现场 10 分钟连续跟随无失联；失联 3 秒内降级并停下；报告能复盘每一次状态切换。

### P3 建图与定位

- 建图会话：`MAPPING` 开始 → 人看护走一圈 → 检查 `map_status`/`num_keyframes` →
  `MAPPING + map_name` 保存 → 等 `SAVING → READY` → 失败重试上限 1 次。
- 定位会话：`LOCALIZATION + map_name` → 等 `loc_status` 进入 `TRACKING`；必要时
  `request_reloc`；记录 `odom_status` 与 `sensor_timestamp_ns` 新鲜度。
- 地图资产：`/slam/grid_map/compressed` 落盘为 PNG + 元信息（分辨率、原点），供上层渲染；
  地图名只用字母数字下划线连字符。
- **自建"地点表"**：`{名称, 世界坐标 x/y/yaw, 记录时的地图名, 记录时间}`；因为标签名→坐标
  的映射不是公开接口，必须自己维护。

进度（2026-12-01）：`apps/mapping-demo/mapping_demo.py` 把 status/start/save/load/watch
串成流程，离线参数与授权门测试通过；脚本不移动机器人，建图仍需现场用 App 带行；实机未验证。

验收：同一张图连续 3 次"定位 → 走到 A → 回起点"成功；重定位在遮挡 30 秒后能恢复或
明确报失败。

### P4 户外工厂巡检（脚手架已交付，待实机）

- 巡检定义：点位列表（`地点表` 名称 + 停留时间 + 要采集的数据：照片/感知/电量/日志）。
- 执行器：`NAV_TO_POINT` 逐点导航（或语义导航作补充），每点拍照 + 检测结果 + 时间戳。
- 报告：每次巡检一个目录（`reports/<patrol-id>/`），含点位结果表、照片、失败原因、耗时；
  失败必须记录在哪一段（导航/相机/感知）失败。
- 降级：任一点失败不中断全程，记录后继续；连续 2 点失败则中止并回起点。

进度（2026-12-01）：`packages/vbotkit/src/vbotkit/patrol.py`（路线校验 + 执行器 + JSON 报告）与
`apps/patrol-demo/` 已交付，12 个离线用例全绿；报告只写 `commanded/failed`，不宣称到达；
点位坐标必须现场实测，未实机验证。

验收：厂区内 5 点位巡一遍，报告可读、失败可追。

### P5 可选：官方 Aorta SDK + Bazel 独立应用

只有当出现"需要设备自启动长驻、C++ 性能、复杂多数据流、正式交付打包"时才启动；
必须按工作区 AGENTS.md 第 4 节在配套开发容器里做，不在宿主机或设备上构建。

### P6 远程接入（2026-12-04 实机恢复 Tailscale）

- 目标：人不在店里也能通过 4G / 任意网络 SSH 到设备开发。
- 现状（2026-12-04）：
  - **Wi-Fi**：userspace Tailscale 1.104.7 + 看门狗已装自启，Mac 直连 `<TAILNET_IP>`；直连约 10 ms。
  - **4G**：实测为境内白名单（百度通、境外全超时），Tailscale 控制面不可达 → 改用自备境内 VPS 的
    **chisel 反向隧道**（VPS `127.0.0.1:26191` → 狗 22），Mac 经 `ProxyJump` 接入；`vbot doctor/status` 已验证，
    两端均 loop+flock 自启、崩溃自动恢复。
- 工具与步骤：`tools/remote-access/`（probe / 体检 / tailscale / 看门狗 / chisel server+client / autossh 备选）。
- 待验证：4G 单网下 chisel 的可用性与长连接；整机重启后三个自启块是否都生效。
- 已实测（2026-12-04，三次对照）：店内 Wi-Fi 上 Tailscale 直连、自启与看门狗均打通；**内置 4G 是境内可达、
  境外封锁的白名单卡**——境内站点 200、境外控制面（`controlplane.tailscale.com`）超时，`netcheck` 报
  `UDP: false`/`no addr found`，因此 4G 上 Tailscale 无法工作（重启 tailscaled 无效，看门狗已加"控制面不可达
  不重启"门）；VPS 反向隧道（chisel，443/26190）在 Wi-Fi 下已打通并验证；**4G 下 TCP 三入口与 UDP 直连
  全部黑洞（第五次实测：狗端持续发包、VPS 零到达）**，任何自建隧道都不可用。户外要远程接入只能给狗配
  **独立 4G CPE / 手机热点（普通 SIM）**，或让 Wi-Fi 覆盖作业区；整机重启自启仍未验证。
- 证据：[docs/verification/2026-12-04-remote-access.md](../verification/2026-12-04-remote-access.md)。

## 2. 户外工厂场景的风险清单

| 风险 | 影响 | 应对 |
| --- | --- | --- |
| 光照/雨雾/粉尘 | 视觉感知与 SLAM 退化 | 优先用 UWB+激光；感知只作辅助；地图分时段建 |
| 多人与多标签干扰 | UWB 认错标签、跟随跟错人 | 只在 demo 期间单标签；记录 `pos_confidence`；准备多标签过滤 |
| 地面/台阶/叉车 | 运动安全 | 只做"人在旁"的 demo；不进入自动巡检的无人值守模式 |
| Wi-Fi 覆盖不足 | SSH 掉线、SLAM 地图回传慢 | 只传关键帧与缩略图；本地缓存报告 |
| 头盔遮挡天线 | 测距抖动 | 安全帽上调整标签朝向；失联降级必须可靠 |
| 电量与续航 | demo 中断 | 电量阈值检查与换电流程写进 demo 手册 |

## 3. 需要设备/人配合才能推进的事项

1. 目标设备地址与版本确认（`vbot doctor`），以及是否有第二台用于对照。
2. 第一次 L1 实机自检（只读）。
3. 跟随/建图/巡检的现场时间：每项至少一次有人监护的实机窗口。
4. 户外工厂的场地照片/草图（用于点位表设计），以及可以接触的电源与网络条件。
