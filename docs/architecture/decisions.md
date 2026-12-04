# 基座决策记录（ADR）

记录已确认的实现决策，避免后续重复讨论。每条包含：背景 → 决定 → 影响。

## A1 部署模型：设备不落盘，Agent 经 argv 运载

- **背景**：quickstart 用一次性 `python3 -c` 代理，不向设备写文件；常驻 Agent 需要更长的生命周期。
- **决定**：包成 zip（确定性时间戳）→ zlib → base64 → 按 ≤100000 字符分片塞进 SSH 远程
  命令的 argv；设备侧加载器解到 `tempfile.mkdtemp()` 目录，`zipimport` 后运行，
  退出时 `finally` 删除。**不在设备 `/tmp` 留固定文件名，不写 `~/.vbotkit`。**
- **影响**：沿用"不需要设备写入授权"的属性；单条远程命令保守上限 120000 字符。
  `kill -9` 可能留下随机命名的临时目录，属于已接受残留（无敏感数据），不做 sudo 清理。
  需要传大文件/模型时另开受控传输通道，不扩大 argv。

## A2 超时语义：124 + "结果未知" 是唯一契约

- **背景**：quickstart 的超时会归到 `stage=ssh`、退出码 1。
- **决定**：vbotkit 一律 `AGENT_TIMEOUT`/`SERVICE_TIMEOUT` → 退出码 124，message 明确
  "结果未知，不要假定动作未执行"。**不回改 quickstart**（保持其历史行为，差异写在
  `docs/research/quickstart-internals.md`）。
- **影响**：所有调用方拿到 124 必须先查状态；重试是人的决定，不是框架默认。

## A3 双端 SDK

- **决定**：同一个 `vbotkit` 包同时包含电脑端（CLI/SDK）与设备端 Agent；能力表
  `capabilities.py` 是双端唯一命名来源。
- **影响**：改能力名/协议帧/退出码 = 改公共契约，必须同步
  `capabilities.py`、`docs/architecture/protocol.md`、`parity.py` 与测试。

## A4 Python 版本

- **决定**：设备实测 Python 3.10.12，电脑 3.9.6 → 代码必须 **3.9 兼容**、只用标准库。
- **影响**：不用 `match`、`X | Y` 类型语法（运行时求值处）、`tomllib` 等 3.10+ 特性；
  CI/本地默认 3.9 跑测试。

## B5 二进制完整性：进协议，device 给摘要、host 再验

- **决定**：`camera.photo` 结果带 `bytes_b64` + `sha256` + `bytes`；电脑端
  `vbotkit.camera.decode_photo_result` 强制校验 base64、长度、SHA256、JPEG 结构
  （`imaging.validate_jpeg`），并比对"响应尺寸 vs JPEG 实际尺寸"。
- **理由**：帧上限只能防撑爆，不能证明内容完整；SHA256 能让"截断/污染"与
  "相机没出图"分开归因。SHA256 由设备端计算、电脑端复核，不依赖链路 QoS。

## B6 完成度语义：响应里必须能区分"受理"与"完成"

- **决定**：慢能力（运动、RCP、导航、跟随）结果统一带
  `completion` 字段，取值：
  `observation_only`（只读快照）／`commanded_only`（服务已受理，物理动作未确认）／
  `action_continues`（设备会继续执行，需订阅终态）／`completed_signal`（收到匹配
  `req_id` 的终态或明确的物理完成信号）。
- **现状**：协议与文档层先落约定；`motion.*` 实现在实现时按此填写，缺终态时
  不允许返回 `completed_signal`。

## B7 运动安全：框架强制，不靠每个能力自觉

- **决定**：三层 deadman 与双端限幅移植为框架约束——任何 L3 能力必须声明
  `safety` 元数据（`deadman_ms`、`limits`、`zero_on_exit`），缺失即测试失败；
  设备端统一用同一份常量（0.2s 代理侧归零、0.25s 服务端心跳锁、bridge 250ms lease
  属外部不可改）。
- **理由**：quickstart 唯一有实机证据的部分就是这套门；复制到每个新能力必然漏。

## B8 相机资源：single-writer 用能力级令牌

- **决定**：`camera.photo` 与 `camera.stream` 共用设备端相机令牌（同一时刻只允许
  一个持有者），第二个请求返回 `SERVICE_BUSY`；令牌随流/会话关闭释放。
- **现状**：文档与能力注释已写明；实现在 `camera.stream` 落地时一并接线。
  **禁止**在遥控器图传运行时并行跑 photo（quickstart 的实机结论）。

## B9 集成测试

- **决定**：默认测试集永远离线；真实 sshd/设备测试放 `tests/integration/`，
  仅在显式设置 `VBOT_INTEGRATION_HOST` 时运行，否则 skip。
- **理由**：CI 无设备；同时保留"端到端能跑"的可执行证据路径。

## B10 `SAFETY_REJECTED` 不可机器判定

- **决定**：`SERVICE_REJECTED` 标记 `retryable=False`；框架不自动重试，hint 提示
  "先只读确认姿态/低功耗/电量，再决定是否由人重新授权"。
- **理由**：quickstart 历史上是人工判断条件变化后单次重试；机器无法证明条件已变。

## B11 跟随绕行：叠在官方模式上，不写速度

- **背景**：工地 demo 里官方 `FOLLOWING` 会被 T0 停在障碍前，狗不会绕。T0 没有公开开关。
  `NAV_TO_POINT` 在 2026-12-02 实机上受理后只动一下就停，不能当成已经修好。
- **决定**：绕行是 `FollowSupervisor` 之上的宿主策略（`vbotkit.detour`）。只在"正在跟随、
  位姿几乎不动、去标签的方向被挡住、侧面有空隙"时给出机体坐标绕行点，调用方用
  `follow.set(mode=NAV_TO_POINT, goal_frame=local)` 下发，到位后交回 `FOLLOWING`。
  不发布 `/vel_cmd`，不替换 T0。感知缺失不能当成四周空旷。标签降级、急停或手持心跳
  超时都是 `target_state=0`，绕行点不走完。官方跟随没有 deadman，心跳是留给以后手持端的。
- **影响**：离线平面仿真可以证明"挡住就绕 / 两侧都堵就停 / 丢标签就停"。仿真运动模型
  不是可部署的速度控制器。真机绕行、雷达坐标系、UWB 角度符号、`NAV_TO_POINT` 是否真的
  会走到绕行点，都还要单独的现场会话。

## 待定（已知开放项）

- 图传（`camera.stream`）的 H.265 解码方案与带宽策略：需要实机测帧率/延迟后再定。
- 巡检路线的持久化格式（JSON waypoints vs 地图坐标 vs 命名点）：等建图接口实机验证后定。
- 官方 Aorta/Bazel 路径是否作为正式交付形态（当前 SSH 通道优先）。

## 实施状态（2026-12-01）

- B5/B6/B7 已落到代码：设备端所有能力返回 `completion`；L3 能力的 `safety` 元数据在
  `capabilities.py`，并由 `tests/test_capabilities.py` 强制校验（缺 safety / completion 非法直接失败），
  另有 `SafetyDriftTests` 比对 `motion.SAFETY` 与能力元数据，防止两处漂移。
- 能力总数 36、已实现 28（L0 4、L1 13、L2 3、L3 8）；离线测试 408 个全绿（skip 6 个需真机的集成用例）。
- 仍未完成：真实设备的 L1 只读核对、L2 写入、L3 运动/跟随的实机验证；`camera.stream`、`rcp.run`、
  语音播报/表情/耳灯/dsiplay_imgs 的设备端实现；H.265 图传资源模型。
