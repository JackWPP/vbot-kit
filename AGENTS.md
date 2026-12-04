# VBOT 机器狗开发 Wiki 与 Agent 工作规约

本文件是整个工作区的长期入口，同时供人类开发者与 Coding Agent 使用。子目录可补充更具体的
`AGENTS.md`，但不得削弱本文的安全、证据和隐私要求。

- 当前目标：VBOT EDU/DEV「大头」，`robot_type=foot_quadruped`。
- 当前上游基线：[`VitaDynamics/vbot-lab` 的 `release/V1.6.0`](https://github.com/VitaDynamics/vbot-lab/tree/release/V1.6.0)。
- 入门依据：[官方 Agent 新手指南](https://forum.vbot.cn/t/agent/159)。
- 最近核对本文：2026-11-30。OTA、上游分支或设备更换后，重新核对版本与在线能力。
- 本文是**开发工作区**规约，不是要注入机器狗运行时 AGENTS.md；后者使用独立的设备内容 API。

## 1. 不可违反的原则

1. **默认离线。** 阅读仓库、写代码、静态检查、单元测试和合成数据预览，不连接机器狗。
2. **权限随任务，不随技术能力。** App、历史对话、已保存 SSH 密钥、`--confirm-motion` 或接口可调用，
   都不构成设备写入、拍照、播报或运动授权。
3. **先确认设备，再核对版本，再发现接口。** 不扫描局域网寻找设备；用户给出或选定实际 IP/SSH 别名后，
   仍须确认它就是目标设备。
4. **不猜接口。** 路由、消息类型、字段、枚举、单位、QoS、坐标系、资源占用和完成条件必须来自
   匹配版本的 Schema/接口文档，并经目标设备按需核对。
5. **发现不等于可用。** 路由列出、类型可加载、收到样本、服务受理、任务终态、现场动作完成是不同证据，
   不得互相替代。
6. **不用假数据掩盖失败。** 传感器读取失败必须明确报错；模拟值只能用于明确标注的离线测试，
   不能作为实机读数或触发电机、语音等真实行为。
7. **不为跑通而削弱保护。** 不关闭 SSH 主机密钥检查，不修改设备 ACL/权限/配额，不重启系统服务，
   不移除 deadman、单写者、状态前置或运动确认门。
8. **保护人与数据。** 运动前必须有人现场监护；照片、音频、位置、日志可能含隐私，默认不上传、不公开、
   不提交到 Git。

## 2. 每次任务的标准路径

### 2.1 先给任务定级

| 级别 | 例子 | 默认行为 |
| --- | --- | --- |
| L0 本地离线 | 阅读、编码、单元测试、本地 JPEG selftest、Recipe 离线预览 | 可直接执行；不连接设备 |
| L1 设备只读 | SSH 身份核对、版本查询、路由发现、单帧状态/电池采样 | 任务明确需要且目标已选定才执行；使用有界超时 |
| L2 设备交互或配置 | 拍照、播报、部署文件、安装公钥、自启动、设备 Skill/MCP 配置 | 需要该具体操作的明确授权；先备份并保留已有配置 |
| L3 运动或可能影响运动 | 退出低功耗、站起、趴下、速度控制、RCP 动作、导航/跟随 | 除明确授权外，还需完成第 8 节现场安全检查 |

仅实现代码不等于获准运行 L1–L3。构建成功也不等于获准部署或控制。

### 2.2 开发顺序

1. 阅读本文件、目标子目录的 `AGENTS.md`/`README.md` 和相关源码，保留用户已有修改。
2. 明确目标、执行位置、级别、目标设备、应用版本、输入输出、停止方式和验收证据。
3. 按第 10 节只读取相关能力文档；先查能力索引，再读 Schema、接口契约和对应 Recipe。
4. 先完成 L0 实现与最小相关测试，再按需进入 L1；L2/L3 必须单独满足授权和前置条件。
5. 在线异常先按层定位，不盲目重试、不自动重启、不扩大操作范围。
6. 交付时列出实际运行过的命令与结果，把未实机验证的内容明确写成未验证。

## 3. 当前工作区与目录约定

```text
.
├── AGENTS.md                         # 本文件：共享规约与 Wiki 入口
├── .gitignore                        # 忽略 .venv、.reference、photos、缓存等
├── apps/                             # 演示/应用脚手架（每个应用自带 README 与离线测试）
│   ├── follow-demo/                  # UWB 主人标签跟随（状态机 + 会话脚本）
│   ├── mapping-demo/                 # 建图/定位会话（不移动机器人）
│   └── patrol-demo/                  # 巡检点位表执行器 + JSON 报告
├── docs/                             # 跨应用文档
│   ├── architecture/                 # 基座架构与协议契约（proposal/design）
│   ├── reference/                    # 接口参考（目录生成）
│   ├── research/                     # App parity 矩阵与路线图
│   └── verification/                 # 验证记录（离线/实机分开写）
├── packages/vbotkit/                 # 二次开发基座：SDK + CLI + 设备端 Agent（SSH 通道）
│   ├── src/vbotkit/                  # transport / session / protocol / cli / device
│   ├── tests/                        # 离线测试，默认不联系设备
│   └── README.md                     # 安装、授权模型、快速开始
├── tools/                            # 跨应用工具
│   ├── vbotkit/                      # 接口目录生成等开发工具
│   └── remote-access/                # 远程接入脚本（jump host / tailscale / 看门狗 / chisel 反向隧道）
└── vbot-quickstart/                  # 已有电脑端命令行与浏览器遥控器
    ├── vbot_demo.py                  # SSH、记录协议、CLI、照片、电量与运动命令
    ├── vbot_teleop.py                # 本机浏览器遥控、图传、RCP 预设
    ├── device/vbot_device_agent.py   # 设备端 rclpy 代理
    ├── tests/test_vbot_demo.py       # 本地假设备测试，默认不联系实机
    ├── tests/fixtures/sample.jpeg    # 离线照片链路夹具
    └── README.md                     # 详细用法及历史实机记录
```

后续应用约定：

- 新应用默认放在 `apps/<app-name>/`（按需创建），不要都堆进 `vbot-quickstart/`。
- 共享底座放在 `packages/`：`packages/vbotkit` 是团队二次开发的公共 SDK/CLI/设备端 Agent。
  新应用优先调用它的能力，而不是各自复制 SSH 脚本；改共享契约（能力名、协议帧、退出码）
  要同步 `capabilities.py`、`docs/architecture/` 与 `parity.py`。
- 与现有 CLI 同一生命周期的小功能可扩展 `vbot-quickstart`；独立、长驻、多数据流或正式交付应用，
  从上游 Blueprint/Template/Recipe 建立独立工作区。
- 每个应用至少包含：用途与风险、依赖、执行位置、运行/停止命令、最小离线测试、实机验证状态。
  不要在根 Wiki 重复维护完整字段表。
- `.reference/vbot-lab/` 是可选的完整上游只读参考克隆，已被 `.gitignore` 排除；应用输出不得写进该目录。
- `photos/` 是运行时产物，不是测试 fixtures；不得把实机照片、音频、凭据或隐私日志提交到仓库。
- `vbot-quickstart/README.md` 中的绝对路径、`.venv` 状态、IP、设备数量、密钥安装状态、版本和
  “已核实”章节都是编写时记录，不是当前环境证明。每次任务以当前文件、当前目标和本次证据为准。

### 现有 quickstart 架构

电脑端仅使用 Python 标准库，通过 SSH 启动设备上已有的 `rclpy` 与 ROS 2 bridge 消息类型。
一次性代理由 `python3 -c` 经 argv 传入内存执行，不在设备安装文件；常驻会话建立后才用 stdin 传 JSON
控制记录。电脑不是 ROS 2 bridge 的远程节点。

这条路径适合轻量工具和已有项目迭代，不替代官方 SDK/Bazel 工作流。需要独立部署、复杂数据流、
C++、稳定打包或长驻服务时，使用第 4 节的官方应用路径。

## 4. 三种开发路径与执行位置

| 路径 | 适用场景 | 电脑/宿主机 | 配套开发容器 | 设备 `vbot` shell |
| --- | --- | --- | --- | --- |
| 现有 SSH + ROS 2 bridge | quickstart、小型命令行工具、已有代理扩展 | Python 3.9+ 标准库、SSH、离线测试 | 不需要 | 执行代理；使用交付的 rclpy/bridge |
| 官方 Aorta Python/C++ 应用 | 独立应用、多数据流、Recipe/Blueprint、正式部署 | 仓库只读检查、调用容器、传输制品 | SDK 安装/检查、Bazel、预览、测试、打包 | 只运行部署后的 ARM64 应用 |
| 设备 Agent / MCP / 内容注入 | 设备 Skill、运行时 AGENTS.md、外部 MCP 工具 | 编写与离线校验内容 | 视所选应用而定 | 使用专用 HTTP 内容/MCP API；不是本地 `.agents/skills` |

严格区分 `[电脑]`、`[开发容器]`、`[设备 SSH]`。在设备 SSH 终端时先 `exit` 回电脑，才能运行标注为
`[电脑]` 的命令。不要在机器狗上构建、打包或准备开发依赖。

官方 SDK 路径中，Bazel 构建/测试、Recipe 预览、SDK 执行检查、依赖准备与打包只能在配套开发容器内；
上下文不满足时报告阻塞，不改到宿主机工具链。设备 C++ 产物使用 ARM64 SDK 与
`bazel build --config=arm64`；不要把电脑 venv 或错误架构的原生库复制到设备。

## 5. 上游参考与 Coding Agent Skills

需要完整本地参考时，在工作区根目录执行以下**本地准备**命令；它们不连接机器狗：

```bash
mkdir -p .reference
git clone --branch release/V1.6.0 \
  https://github.com/VitaDynamics/vbot-lab.git .reference/vbot-lab
```

已有克隆时先检查分支和本地修改，不擅自切到 `main`、tag 或其他分支，不覆盖任何修改：

```bash
git -C .reference/vbot-lab status --short --branch
```

V1.6.0 开发使用 `release/V1.6.0`；`main` 的存在不代表适配当前设备。上游仓库是参考资料，
不是本工作区的设备运行时。

需要 Skills 时，从**完整 checkout** 只链接所需工作流到 `.agents/skills/` 或 `.claude/skills/`：

- `vbot-dev-setup`：环境清点与搭建。
- `vbot-app-dev`：创建/扩展 Python 或 C++ 应用。
- `vbot-diagnose`：已有应用的分层诊断。

规则：保留已有 Skills；同名条目已存在就停止核对；不要用整个目录链接替换应用的 Skills 目录；
不要只复制 `SKILL.md`，否则会丢失其相对资源；不要用上游 `AGENTS.md` 覆盖本文件。
Codex 用 `$vbot-app-dev` 形式显式调用，Claude Code 用 `/vbot-app-dev`。其他 Agent 按自身发现机制；
无法发现时可直接阅读完整 checkout 中对应的 `skills/<name>/SKILL.md` 及其引用。

## 6. 连接、身份与设备环境

### 6.1 网络

| 方式 | 配置 | 注意事项 |
| --- | --- | --- |
| Wi-Fi（官方入门推荐） | App 配网；电脑与设备接入同一可互通局域网；从 App「设置 → 关于」取得当前 IP | 无线流程要求最新版 App、设备 OTA 1.6+；DHCP 地址可变；访客网络/AP 隔离会阻断连接 |
| USB-C 有线备用 | 设备 `192.168.126.2`；电脑对应网卡建议 `192.168.126.100/24`；网关和 DNS 留空 | 电脑绝不能占用 `.2`；只改连接设备的网卡；先解决 VPN/路由冲突 |

使用用户选定的地址或 SSH 别名。现有代码中的 `DEFAULT_HOST` 只是历史默认值，不是设备身份证明；
新任务显式设置 `VBOT_HOST` 或 `--host`，不要把 DHCP 地址硬编码进新应用。

```bash
# [电脑] 先替换地址，再检查已配置的公钥登录；失败就停止排查，不自动改用密码。
export VBOT_HOST='vbot@REPLACE_WITH_DEVICE_IP'
ssh -o BatchMode=yes -o ConnectTimeout=5 "$VBOT_HOST" 'whoami'
```

预期输出 `vbot`。首次密码、改密码和公钥安装步骤见[官方连接指南](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/docs/robots/quadruped-common/connection.zh-CN.md)。
只安装 `.pub` 公钥，追加而非覆盖 `authorized_keys`；私钥不进入仓库或设备。主机密钥变化先核实身份，
不设置 `StrictHostKeyChecking=no`。不要把 SSH 或设备服务暴露到互联网。

### 6.2 非交互 shell 环境

非交互 SSH、自启动和 Agent 工具 shell 可能不读取 `.bashrc`。每个需要 ROS 2/Aorta 的进程都要显式加载：

```bash
# [设备 SSH 或由电脑 SSH 执行的远程 Bash]
set +u  # Humble setup.bash 可能读取未定义的 COLCON_TRACE
export PATH="/opt/vita/aorta/bin:$PATH"
export ZENOH_SESSION_CONFIG_URI=/opt/vita/aorta/edu/edu_session.json5
source /opt/vita/ros/humble/setup.bash >&2 || exit 90
source /opt/vita/aorta/ros/local_setup.bash >&2 || exit 90
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=178
export ROS_LOCALHOST_ONLY=1
```

quickstart 的权威实现是 `vbot_demo.py::DEVICE_ENV_BLOCK` 与 `build_remote_command()`；修改环境时同步检查
调用方与测试，不另造一套约定。关键边界：

- 先 ROS 基础环境，后 bridge overlay；任一 `source` 失败就停止。
- 一次性代理源码不能经 stdin 送入：密码认证可能把它当成密码输入。当前实现用 argv，常驻控制通道另论。
- ROS 2 DDS 发现限设备本机；在电脑设置相同 domain 或只改 `ROS_LOCALHOST_ONLY` 都不能建立受支持的远程访问。
- 不自行启动 bridge，不修改交付的会话配置，不用 root/sudo、权限修改或服务重启绕过缺失路径。

## 7. 版本与事实来源

当前上游明确适配的应用版本只有 **`V1.6.0-15` 和 `V1.6.0-17`**，且只针对
`foot_quadruped` EDU。这是离散列表，不是最低版本或连续区间；其他机型、硬件相似或 SSH 可连接
都不证明软件兼容。

| 要确认的事实 | 权威来源 |
| --- | --- |
| 当前机器人应用版本 | 目标设备 `/ota_version` 的实际样本；保留完整字符串，比较 `~` 前的应用标识 |
| 系统镜像、CLI、Router 版本 | 分别记录 `/etc/version`、`aorta --version`、`zenohd --version`；不得冒充应用版本 |
| 字段、类型、枚举、单位 | 匹配版本的 `schemas/` 与公开 Schema |
| 路由映射、QoS、限制、单写者/deadman | `schemas/ros2/routes.json` 与对应接口契约 |
| 行为、安全前置、完成条件 | 对应 `docs/interfaces/`、`docs/guides/` |
| SDK/镜像/Schema/示例配套 | `docs/compatibility.zh-CN.md`、`catalog/release.json`、SDK Release manifest 与校验和 |
| 在线能力 | 当前目标上的有界发现、类型加载、实际样本及必要的状态检查 |
| 本工作区实现 | 当前源码和测试；README 的实机章节只作历史记录 |

选定设备后，可用 quickstart 做有界只读核对：

```bash
# [电脑 / L1] 会连接设备并读取版本、路由、类型和一帧电池；不拍照、不播报、不运动。
cd vbot-quickstart
python3 vbot_demo.py --host "$VBOT_HOST" doctor
python3 vbot_demo.py --host "$VBOT_HOST" posture
```

版本未确认或超出适配列表时，明确列出已核实和未核实能力；不要把“能发现”扩展成“可安全使用”。

## 8. 实机安全契约

### 8.1 所有 L2/L3 操作

- 先核对目标设备、版本、接口、电量、当前状态、操作范围与停止方式。
- 拍照/录音前考虑在场人员同意与数据去向；播报前确认环境适合发声。
- 部署、改密钥、自启动、内容注入前备份现有内容，写入后读回比对，并提供停用/恢复方法。
- 设备写入或动作超时代表**结果未知**，不代表失败或已停止；先查状态，不盲目重发。

### 8.2 所有运动、退出低功耗、RCP 与导航

必须同时满足：

1. 用户对本次具体操作明确授权；程序要求的 `--confirm-motion` 也不能替代人的授权。
2. 设备置于平整、开阔、无台阶和障碍的区域，有人现场监护，儿童和宠物远离。
3. 确认 App、遥控器、其他 SSH 程序、浏览器遥控和自主任务没有争抢控制权。
4. 操作者知道停止方式并能触及机身电源键/App；`safe-stop` 只是软件安全停止序列，**不是紧急停机**。
5. 先建立状态/报告订阅并确认数据新鲜，再发请求；发送后按 `req_id` 等匹配终态。
6. 服务 `success` 仅表示受理；控制器启动不等于物理动作完成；最终姿态和稳定性还要现场确认。
7. 退出或异常时发送零速度、停止接收新动作、等待相关终态并释放资源；关闭终端不等于取消设备任务。

低功耗可能令站起返回 `SAFETY_REJECTED`。正确路径是先只读确认状态，再经授权退出低功耗；
不得删除安全门或反复提交站起。程序退出后控制器可能继续运行。

### 8.3 当前 quickstart 的运动不变量

- 速度使用 ROS 2 `/vel_cmd`，以 20 Hz 发布；`linear.x/y` 限 `[-0.5, 0.5]` m/s，
  `angular.z` 限 `[-1, 1]` rad/s，其余三个分量精确为 0。
- 不使用当前项目未定义轴映射的 `/joy`，不使用已废弃的 `/vbot/sportmode_cmd`。
- 浏览器松键发零；服务端超过 0.25 s 无心跳就归零并锁定；设备代理超过 0.2 s 无新设定就归零；
  bridge 另有 250 ms 保护。这些是当前实现值，不是可随意放大的调参建议。
- 只有现场姿态为 `STANDING` 且显式 ARM 后才接受移动；窗口失焦、会话断开和动作执行中都应锁定。
- RCP bridge 同时只允许一个 goal；动作串行，取消也要等待终态。
- `/get_jpeg_images` 的 single-writer 占用按会话持有。图传开启时截图复用图传会话，
  不并行启动一次性 `photo` 抢占相机。
- 当前 ROS `LocomotionStatus` 实现以 `header.stamp` 推进判断状态流新鲜；`stamp_ns` 是状态快照时间。
  不假定 ROS 侧存在 Aorta 的 `heartbeat_seq`。换版本后重新核对 Schema，不照搬这一实测差异。

任何新控制器都必须阅读匹配版本的接口表，独立核对 QoS、liveliness 和 lease；不要只复制 Twist 示例。

## 9. 现有命令速查

先显式设置目标；以下均在 `vbot-quickstart/` 的**电脑本地终端**运行：

```bash
export VBOT_HOST='vbot@REPLACE_WITH_DEVICE_IP'
```

| 命令 | 级别与用途 |
| --- | --- |
| `python3 vbot_demo.py --help` | L0，查看完整 CLI |
| `python3 -m unittest discover -s tests -v` | L0，现有本地假设备测试 |
| `python3 vbot_demo.py selftest --jpeg tests/fixtures/sample.jpeg --output ./photos` | L0，用本地 JPEG 验证记录、校验和保存；会写本地照片 |
| `python3 vbot_demo.py doctor` | L1，版本/路由/类型/电池只读核对 |
| `python3 vbot_demo.py posture` | L1，只读姿态与状态流新鲜度 |
| `python3 vbot_demo.py battery` | L1，读取真实电量，不发声 |
| `python3 vbot_demo.py battery --speak` | L2，读取并播报同一电量；失败不得用默认值 |
| `python3 vbot_demo.py photo --output ./photos` | L2，实机拍照并传回电脑；不与图传并行 |
| `python3 vbot_demo.py wake --confirm-motion` | L3，退出低功耗，可能恢复控制循环和电机通信 |
| `python3 vbot_demo.py stand --confirm-motion` | L3，站起 |
| `python3 vbot_demo.py lie-down --confirm-motion` | L3，趴下 |
| `python3 vbot_demo.py safe-stop --confirm-motion` | L3，软件安全停止；不是紧急停机 |
| `python3 vbot_teleop.py` | L3，启动图传和速度会话并开放本机遥控器；初始锁定不等于可以无授权启动 |

遥控器默认只绑定 `127.0.0.1:8765`。`Ctrl+C` 是正常停止路径，但仍须现场确认设备状态。
`photo` 的 `--width/--height` 只是通道选择参考；响应尺寸与请求不同可以正常，响应尺寸与 JPEG
实际解码尺寸不同才是错误。

## 10. 能力路由：按需读什么

若有 `.reference/vbot-lab`，以下 GitHub 路径也可映射到该本地 checkout。先运行能力索引定位资料：

```bash
# [电脑 / L0] 在 .reference/vbot-lab 仓库根目录；只查询本地索引，不证明在线可用。
python3 tools/vbot_catalog.py --robot-type foot_quadruped --capability robot.state.subscribe
python3 tools/vbot_catalog.py --summary
```

将示例 capability 替换为任务对应项，并检查输出中的 `decision`、`availability`、`verification`、
`requires_sdk` 和 `reference`。`requires_device_verification` 不是可选建议。

| 任务 | 首读资料 |
| --- | --- |
| 环境检查或首次搭建 | [快速开始](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/docs/getting-started/README.zh-CN.md)、[设备环境](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/docs/getting-started/device-environment.zh-CN.md) |
| 版本、SDK、镜像选择 | [兼容性](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/docs/compatibility.zh-CN.md)、[发布配置](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/catalog/release.zh-CN.md) |
| 创建独立应用 | [Agent 接入](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/docs/agents/README.zh-CN.md)、[健康监测 Blueprint](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/blueprints/health-monitor/README.zh-CN.md)、[Recipes](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/recipes/README.zh-CN.md) |
| 电池、IMU、雷达、舵机等 | [传感器](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/docs/interfaces/sensors.zh-CN.md) |
| JPEG、H.265、标定、AprilTag | [相机](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/docs/interfaces/cameras.zh-CN.md) |
| 人体检测、关键点、见人交互 | [Perception](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/docs/interfaces/perception.zh-CN.md) |
| 音频帧、ASR、语音事件 | [Audio](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/docs/interfaces/audio.zh-CN.md) |
| 姿态、站趴、速度、跟随/导航 | [运动](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/docs/interfaces/locomotion.zh-CN.md)、[控制路径](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/docs/guides/control-paths.zh-CN.md) |
| 表情、显示、耳灯、系统状态 | [系统与外设](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/docs/interfaces/system-peripherals.zh-CN.md) |
| 动作 DAG、预设、取消与追踪 | [RCP DAG](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/docs/guides/rcp-dag.zh-CN.md)、[RCP 接口](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/docs/interfaces/rcp.zh-CN.md) |
| 建图、定位、地图保存 | [建图与定位](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/docs/guides/mapping-localization.zh-CN.md) |
| 长驻程序开机启动 | [用户程序自启动](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/docs/guides/user-autostart.zh-CN.md) |
| 设备 Skill、运行时 AGENTS.md | [设备内容 API](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/docs/interfaces/agent/content-api.zh-CN.md) |
| 外部 MCP 工具接入 | [Agent 接入指南](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/docs/guides/agent-integration.zh-CN.md)、[HTTP MCP 契约](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/docs/interfaces/agent/http-mcp.zh-CN.md) |
| 已有应用失败 | [分层诊断](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/docs/development/diagnostics.zh-CN.md)、[故障索引](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/docs/troubleshooting/README.zh-CN.md) |

社区[网页版课程](https://zhangzhenyao.com/vbot-docs/)适合补充架构理解与案例灵感，但接口和版本仍以
匹配的上游 Schema/官方文档及目标设备核对为准。

## 11. quickstart 数据与错误契约

修改现有照片、电量、遥控或记录协议时保持以下行为：

- stdout 只输出规定记录或成功结果，日志统一 stderr；设备库可能写 stdout，因此代理先复制专用协议 fd，
  再把普通 stdout 重定向到 stderr。
- JPEG 使用带 `BEGIN/END` 标记的 Base64 记录，校验响应 `status`、记录边界、字节长度、SHA256、
  JPEG 标记结构和实际尺寸；允许 EOI (`FFD9`) 后的零填充，拒绝非零尾部垃圾和截断。
- 错误按 SSH、设备环境、相机响应、照片传输、本地保存、电量读取、语音播报、运动控制和设备输出协议
  分类；保留真实失败阶段，不用笼统“设备异常”。
- 所有订阅、服务和 action 都有有界超时；`timeout` 退出码 124 或未收到样本不是成功，也不能单独证明
  传感器损坏、ACL 拒绝或固件不支持。
- 电量 `0%` 是合法值；缺失、非数值、NaN/Inf、超范围才是失败。显示与播报使用同一次有效读数。
- 服务接受播报不代表扬声器已经播完；服务接受运动不代表动作完成。
- 文件保存不得覆盖已有照片；测试产物与真实采集数据分开管理。

## 12. 验证、诊断与交付

### 12.1 最小验证

- 文档/纯重命名：检查链接、命令和相关静态检查，不接触设备。
- 现有 quickstart 行为修改：运行 `python3 -m unittest discover -s tests -v` 中最小相关测试；
  涉及共享协议、CLI 或多个调用方时再运行该文件全部测试。新增测试仍须默认不联系设备。
- 照片离线链路：使用现有 fixture 跑 `selftest`，不要为了本地测试触发实机拍照。
- 浏览器遥控：除逻辑测试外，还必须在真实浏览器验证按键、失焦、锁定、零速度和断开会话；
  实机运动仍需单独 L3 授权。
- 官方 SDK 应用：按第 4 节在配套容器跑对应 Bazel/Recipe/应用测试；设备只运行部署制品。
- 不用全量慢测试代替相关测试，也不把上游仓库检查当成本应用或实机验证。

### 12.2 分层诊断顺序

1. **本地/容器**：代码、依赖、SDK wheel、ABI、架构、Bazel 目标、合成输入。
2. **SSH/设备 shell**：目标身份、公开路径、环境变量、消息类型可加载性。
3. **发现与采样**：Aorta/ROS 2 路由、QoS、单路有界样本；先单流再测多流带宽。
4. **应用行为**：订阅回调、队列、解码、请求 ID、终态和资源清理。
5. **物理结果**：由现场人员确认，不能只凭遥测宣称站起、导航或停止已完成。

只有列表没有数据时，报告“观察窗口内未收到”，不要猜原因。不要通过重启服务、修改权限、扩大 ACL、
无限重试或换用未文档化接口来让错误消失。

### 12.3 交付说明必须包含

- 修改的应用与文件、运行入口、依赖和所属执行位置。
- 实际执行的检查及结果；本地、容器、设备只读、设备写入、现场物理确认分开写。
- 目标设备与完整应用版本（若本次实际读取）；未连接设备就明确写“实机未验证”。
- 已知限制、并发/资源冲突、数据保存位置、停止方法。
- 新应用更新自己的 README；只有跨应用约定、常见风险或事实来源变化时才更新根 `AGENTS.md`。

## 13. 参考资料

1. [官方新手 Agent 指南：拍照与电量播报](https://forum.vbot.cn/t/agent/159)
2. [VBOT Lab `release/V1.6.0`](https://github.com/VitaDynamics/vbot-lab/tree/release/V1.6.0)
3. [上游中文 Agent 规约](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/AGENTS.zh-CN.md)
4. [Agent 快速开始](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/docs/agents/README.zh-CN.md)
5. [版本与兼容性](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/docs/compatibility.zh-CN.md)
6. [开发流程与执行位置](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/docs/development/README.zh-CN.md)
7. [能力目录](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/catalog/README.zh-CN.md)
8. [开放接口索引](https://github.com/VitaDynamics/vbot-lab/blob/release/V1.6.0/docs/interfaces/README.zh-CN.md)
9. [补充课程与案例](https://zhangzhenyao.com/vbot-docs/)

问题反馈先整理最小复现、完整应用版本、执行位置、命令、退出码和脱敏错误；不公开发布 SN、密码、
私钥、令牌、个人信息或原始敏感日志，不未经请求自动发帖。
