# vbotkit 架构设计

## 1. 目标与边界

vbotkit 是团队在这台 VBOT EDU（`foot_quadruped`，应用 `V1.6.0-15/-17`）上做二次开发的
基座。目标按优先级排列：

1. **复刻 App 能力**：用 SSH 就能完成 App 里能做且公开接口支持的操作，并可脚本化。
2. **可组合**：跟随（UWB 主人标签）、建图/定位、定点巡检这些"有意思的事"能直接建在
   SDK 上，而不是各自 fork 一份 SSH 脚本。
3. **可验证**：每一层都能离线测试；任何实机结论都必须写清证据级别。

不做的事情：不绕过 deadman/单写者/安全门；不猜接口；不用假数据冒充设备读数；
不把 App 私有通道（OTA、蓝牙配网、蜂窝图传、亲密度体系）伪造为可用能力。

## 2. 分层与职责

| 层 | 文件 | 职责 | 允许知道什么 |
| --- | --- | --- | --- |
| CLI | `cli.py` | 参数、输出格式、退出码 | 能力名、授权级别 |
| SDK | `status/camera/audio/motion/perception/slam/follow/peripherals/rcp` 命名空间 | 面向开发者的类型化方法 | 能力名、编号常量 |
| Session | `session.py` | 握手、请求关联、流通道、授权、超时、结果元数据 | 协议帧 |
| Transport | `transport.py` | argv 分片运载 Agent、ssh 参数、有界行读写、阻塞/EOF 分类 | 进程与字节 |
| Protocol | `protocol.py` | JSONL v1 帧定义与编解码、限制 | 纯数据 |
| Capabilities | `capabilities.py` | 能力名 → 权限级别 → 接口路由 | 接口 ID |
| Catalog | `catalog.py` + `data/interface_catalog.json` | 从上游 schema 抽取的路由/类型枚举 | 只读数据 |
| Device runtime | `device/runtime.py` | 能力注册表、流生命周期、协议 fd、线程池 | 协议帧 |
| Device agent | `device/agent.py` | 设备侧装配与自检 | ROS 运行时 |
| Device ros | `device/ros.py` | rclpy 适配：订阅/新鲜样本、服务调用、数据编码（rclpy 不可用时报 RCLPY_UNAVAILABLE） | ROS 消息类型 |

依赖方向严格单向：`cli → client → session → transport/protocol`，`device/*` 只依赖
`protocol/errors/capabilities`，两端共享 `protocol.py`。

## 3. 传输层关键决策

**决策 1：不区分"一次性代理"与"常驻代理"，统一为常驻 Agent。**
quickstart 的一次性代理用 `python3 -c` 传源码，启动开销约 1–3 秒且无状态。vbotkit 在
设备上跑**同一个** Agent 进程，靠 JSONL 复用连接，代价是必须处理有界队列、超时、
半帧与 EOF；收益是后续相机/音频/SLAM 这些多数据流能力有落脚点。

**决策 2：Agent 代码经 argv 分片运载，不在设备落盘。**
打包流程：模块集合 → 确定性 zip → zlib → base64 → 按 100000 字符切片 →
`python3 -c <loader> <chunk1> <chunk2> ...`。设备侧 loader 写入 `tempfile` 目录，
`zipimport` 运行，退出时 `rmtree`。这样部署仍是 L2 之外的"无持久化"，不依赖 scp/sftp，
也不需要设备写权限。限制：argv 会上限（Linux 单参数 128KiB、`MAX_ARG_LENGTH` 2MiB），
所以加载器做 `payload_fits()` 检查并给明确错误，而不是等 ssh 报 `Argument list too long`。
如果将来需要传大文件（地图、模型、动作文件），走"传输通道"另加，不复用 argv。

**决策 3：协议按行、带版本、带上限。**
单帧上限 8MiB（远低于 quickstart 的 8MB 照片记录上限），超限直接判协议错误而不是截断；
`id` 显式、response 与 request 关联；`_meta` 回填能力名、级别、耗时，便于日志与审计。
二进制走 `data_b64`，避免 JSON 里塞不可见字符。

**决策 4：stdout 只走协议，stderr 是诊断。**
与 quickstart 契约一致。设备端 `claim_protocol_fd()` 先复制 fd 1，再把 fd 1 重定向到
stderr，之后所有 `print`（含 rclpy 日志）都不会污染协议流。

**决策 5：阻塞与 EOF 分类。**
`BoundedLineReader` 用 `select` + 截止时间，任何阶段（握手、等待响应、流读取）都有界；
超时抛 `AGENT_TIMEOUT` 并明确写"结果未知，不代表失败"，EOF 抛 `AGENT_DISCONNECTED`
并附 stderr 尾部，让"设备掉了/Agent 崩了/ssh 认证失败"三种情况可区分。

## 4. 授权模型

能力级别集中在 `capabilities.py`，`Session` 在**发请求前**检查，Agent 不重复判断业务
授权（只判参数与前置条件）。理由：授权是"人"的决策，应该在最接近人的一侧失效，且
审计日志只在一处记录。L3 的现场安全检查（平整场地、监护、停止方式）无法由程序证明，
所以 `--confirm-motion` 是**声明**，文档与 CLI 帮助必须同时提示人工责任。

## 5. 失败语义

- 超时 ≠ 失败：`AGENT_TIMEOUT` 文案固定为"结果未知"。
- 服务 `success=true` ≠ 动作完成：跟随、播报、表情、站起都要另外看状态流/现场。
- 流空缺（seq 跳号）必须显式计数并暴露 `gaps`，不允许静默补样本。
- 设备能力缺失（如 rclpy 不可用）返回 `RCLPY_UNAVAILABLE`，绝不返回默认值。

## 6. 与 quickstart 的关系

- quickstart 保持不变，仍是"单次操作 + 浏览器遥控"的轻量入口。
- vbotkit 复用它的 SSH 选项、设备环境块、照片记录协议与错误分层经验。
- 两者共享同一套安全不变量（`/vel_cmd` 限幅、三重 deadman、single-writer 相机占用）；
  vbotkit 实现这些能力时必须逐条对齐，不做"新一套约定"。

## 7. 演进路线

1. **P1（进行中）**：SDK + CLI 复刻 App 公开能力；离线测试全覆盖；真机 L1 自检。
2. **P2**：UWB 主人标签跟随 demo（安全帽场景），含测距/状态机/失联降级。
3. **P3**：建图与定位（SLAM 会话管理、地图保存/加载、状态证据）。
4. **P4**：巡检 demo（点位导航 + 拍照 + 感知 + 报告）。
5. **P5**：需要独立部署/长驻/C++ 时才引入官方 Aorta SDK + Bazel 应用路径。

## 8. 团队约定

- 能力名是公共契约：新增/改名要同步 `capabilities.py`、CLI、SDK、`parity.py`、测试和本文。
- 设备端代码 Python 3.9 兼容（设备 Humble 环境）；host 侧同样保持 3.9 兼容。
- 不引入第三方运行期依赖；测试用标准库 `unittest`。
- 所有实机结论要在交付说明里标注：本机 / 容器 / 设备只读 / 设备写入 / 现场物理确认。

## 11. 部署形态：控制器还是本体？

三层边界（讨论结论，尚未实现）：

| 层 | 位置 | 职责 | 变更频率 |
| --- | --- | --- | --- |
| T0 本体控制 | 设备 FSM（厂商） | 步态、安全门、避障、deadman；**不可绕过** | 随固件 |
| T1 编排/开发基座 | 宿主机（当前）；可下沉到 `/userdata/vbot` | vbotkit 协议与能力层、状态机、报告、数据采集 | 每周 |
| T2 智能/大模型 | 宿主机或伴随算力；验证后再上 S100 BPU | 视觉跟踪、VLA、语义导航 | 每月 |

原则：**安全留在 T0，编排在 T1，智能可换位置**。vbotkit 的 JSONL 协议与传输解耦
（现在走 SSH+stdio，将来同一协议走本机 unix socket/TCP 即为"下沉"），能力名、CLI、SDK 不变。

设备侧可用的受支持通道（上游文档）：`/userdata/vbot` 开发者目录、`init.sh` 开机自启
（vbot 用户）、`192.168.127.2:18080` 的 HTTP MCP 服务、设备 Skill/AGENTS.md 内容 API。
**没有**公开的"自定义模型上 BPU"接口——S100 的 BPU 需要 OpenExplorer 编译的 `.hbm`，
属于自担风险的工程路径。
