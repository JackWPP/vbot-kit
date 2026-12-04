<p align="center">
  <img src="docs/assets/banner.svg" alt="vbotkit — SSH-first control, SDK & safety layer for VBOT robots" width="100%">
</p>

<p align="center">
  <img alt="tests" src="https://img.shields.io/badge/tests-694%20passing-2ea44f?style=flat-square">
  <img alt="python" src="https://img.shields.io/badge/python-3.9%2B-3776ab?style=flat-square">
  <img alt="deps" src="https://img.shields.io/badge/dependencies-0%20(stdlib)-lightgrey?style=flat-square">
  <img alt="license" src="https://img.shields.io/badge/license-Apache--2.0-blue?style=flat-square">
  <img alt="status" src="https://img.shields.io/badge/status-alpha-orange?style=flat-square">
  <img alt="device" src="https://img.shields.io/badge/device-VBOT%20EDU%20%C2%B7%20foot__quadruped-0e1c30?style=flat-square">
</p>

<h3 align="center">把 VBOT 机器狗变成可编程的机器人平台</h3>

<p align="center">
  一条 SSH 命令、一个 Python SDK、一套安全门 —— 读状态、拍照片、播报、建图、跟随、巡检，<br>
  全部可以直接写进脚本、定时任务和 Agent 工作流。
</p>

---

## 这是什么

**vbotkit** 是给 [VBOT EDU](docs/research/roadmap.md)（`robot_type=foot_quadruped`，应用 `V1.6.0-15/-17`）
做的二次开发基座。它不重新发明机器人，而是把官方 App 里"能用"的能力，变成开发者随手可调的
**CLI + Python SDK + 设备端 Agent**：

- **SSH 即可用**：电脑端零依赖，标准库就能跑；设备端不落文件（内存 zipimport，退出即清理）。
- **能力先于脚本**：43 个能力统一注册、统一授权级别（L0 离线 / L1 只读 / L2 交互 / L3 运动）。
- **安全是结构，不是注释**：单写者、deadman、状态新鲜度、运动前置检查、退出归零。
- **离线可验证**：694 个测试默认不碰真机；实机结论只在 `docs/verification/` 里写，并标明证据级别。

> 和官方 SDK 的关系：官方 Aorta/Bazel 路径适合做**独立部署的正式应用**；
> vbotkit 适合做**研发、联调、数据采集、多机编排**——两者互补，不互相替代。

```text
$ vbot doctor            # 版本 / 路由 / 类型 / 电量，一次只读体检
$ vbot photo             # 拍一张 JPEG 回传，校验 SHA256
$ vbot slam status       # 建图/定位状态（只读）
$ vbot follow --on       # UWB 主人标签跟随（L3，需现场监护）
$ vbot video --seconds 5 # H.265 图传落盘（实测 ~29 fps）
```

## 架构

```mermaid
flowchart LR
    subgraph Host["宿主机（Mac / Linux）"]
        CLI["vbot CLI"]
        SDK["Python SDK<br/>status · camera · motion · slam · follow · rcp"]
        SESS["Session<br/>请求关联 · 流 · 授权 · 超时"]
        PROTO["Protocol<br/>JSONL v1"]
        TRANS["Transport<br/>SSH · argv 分片 · 有界 IO"]
    end
    subgraph Robot["VBOT EDU（S100）"]
        AGENT["Device Agent<br/>rclpy · 能力注册表 · 线程池"]
        ROS["ROS 2 bridge（受支持子集）"]
        FSM["本体 FSM<br/>步态 · 避障 · 安全门"]
    end
    CLI --> SDK --> SESS --> PROTO --> TRANS -->|"SSH / stdio"| AGENT --> ROS --> FSM
    FSM -. "状态 / 报告 / 服务" .-> ROS
```

- 电脑不是 ROS 2 节点，也不需要装 DDS；协议和传输解耦，将来同一套帧可以走本机 socket 下沉到设备。
- 设备端 Agent 只是"能力服务器"，不接管步态；安全门和 deadman 始终在本体。

## 快速开始

```bash
git clone https://github.com/JackWPP/vbot-kit.git && cd vbot-kit

# 1) 安装（纯标准库，无第三方依赖）
python3 -m pip install -e packages/vbotkit

# 2) 指向你的设备（IP 从 App「设置 → 关于」读取）
export VBOT_HOST='vbot@<DEVICE_IP>'

# 3) 只读体检：版本、路由、类型、电量
vbot doctor
vbot status
vbot battery
```

进入 L2（拍照/播报/图传）需要显式写入授权，L3（站起/跟随/导航/RCP）还需要现场监护：

```bash
vbot --allow-write photo --output ./photos
vbot --allow-write --confirm-motion motion stand
vbot --allow-write --confirm-motion follow --on --stop-distance 1.5
```

### Python SDK

```python
from vbotkit import connect
from vbotkit.sdk import Device

with connect("vbot@192.168.126.2", allow_write=True) as session:
    d = Device(session)
    print(d.battery()["battery"])        # 电量
    print(d.status()["status"])          # 姿态 / 运动 / 动作
    d.say("你好，我是大头")               # 语音播报（L2）
```

## 核心能力

| 类别 | 能力 | 级别 |
| --- | --- | --- |
| 诊断 | `doctor`、`ping`、`caps`、`catalog`、`parity` | L0 |
| 状态 | 电池、IMU、姿态/动作状态、UWB 标签/测距、SLAM 状态 | L1 |
| 视觉 | JPEG 拍照、H.265 图传、人体检测/关键点、地图瓦片与点云查询 | L1/L2 |
| 交互 | 语音播报、音量、屏幕表情、耳灯、屏幕图片 | L2 |
| 建图 | 建图 / 保存 / 加载 / 定位状态、地图导出、路径查询 | L2 |
| 运动 | 站起/趴下/退出低功耗、速度控制、头部动作、安全停止 | L3 |
| 行为 | RCP 预设与 DAG、UWB 跟随、定点导航 | L3 |
| 语音输入 | ASR 结果、语音事件 | L1 |

完整列表：`vbot caps`；App ↔ 接口对照：`vbot parity` 或 [docs/research/app-parity.md](docs/research/app-parity.md)。

## 实机验证

以下均在真实 VBOT EDU 上执行过，证据在 [docs/verification/2026-12-02-live.md](docs/verification/2026-12-02-live.md)：

| 能力 | 结果 |
| --- | --- |
| 只读体检 / 电量 / 姿态 / UWB 测距 | ✅ |
| 拍照回传（1920×1080，SHA256 校验） | ✅ |
| H.265 图传（146 帧 / 5 s，≈29 fps） | ✅ |
| 语音播报 / 音量 / 表情 / 耳灯 | ✅ |
| 站起、RCP `actions/WAVE.json` | ✅ |
| UWB 跟随（`FOLLOWING`，物理跟随） | ✅ |
| 建图 → 保存 `shop_20261202` → 定位 `TRACKING` | ✅ |
| `NAV_TO_POINT` 自主导航 | ⚠️ 服务受理，但只短暂动作后停下，根因排查中 |

未实机验证的内容一律在文档里标"未验证"——这是仓库的硬约定，不用别的项目的结果替代。

## 项目结构

```text
.
├── packages/vbotkit/        # 基座：传输 / 协议 / SDK / CLI / 设备端 Agent
│   ├── src/vbotkit/         #   纯标准库，Python 3.9+
│   └── tests/               #   627 个离线测试（集成用例默认 skip）
├── apps/                    # 基于 vbotkit 的应用脚手架
│   ├── follow-demo/         #   UWB 跟随状态机 + 会话脚本
│   ├── mapping-demo/        #   建图/定位会话
│   └── patrol-demo/         #   巡检点位执行器 + JSON 报告
├── docs/
│   ├── architecture/        #   架构与协议契约
│   ├── reference/           #   从上游 Schema 生成的接口目录
│   ├── research/            #   App parity、路线图、quickstart 解剖
│   └── verification/        #   离线 / 实机验证记录（分开写）
├── tools/vbotkit/           # 接口目录抽取工具
└── vbot-quickstart/         # 早期 SSH 遥控器与浏览器遥控（67 个离线测试）
```

## 安全与隐私

这个仓库刻意不包含：设备凭据、SSH 私钥、实机照片/视频/地图、个人 IP 与主机名。

运行时的约定（详见 [AGENTS.md](AGENTS.md)）：

- **默认离线**：读代码、跑测试不需要设备；`--local-agent` 可跑本地假 Agent。
- **权限随任务**：`--allow-write` 只解锁 L2，`--confirm-motion` 只解锁 L3，都不代替人的现场授权。
- **不猜接口**：路由/字段/枚举来自匹配版本的 Schema，并在目标设备上核对。
- **发现 ≠ 可用**：服务受理、控制器启动、物理完成是三件事，交付时分开写。
- **结果未知**：设备写入/动作超时代表结果未知，先查状态，不盲目重发。

## 路线图

| 阶段 | 内容 | 状态 |
| --- | --- | --- |
| P0 | 基座：传输 / 协议 / 会话 / 授权 / CLI / SDK | ✅ |
| P1 | 复刻 App 公开能力（43 项，42 项已实现） | ✅ 实机抽验 |
| P2 | 安全帽主人标签跟随 demo | ✅ 实机跟通，待场景化 |
| P3 | 建图 / 定位 | ✅ 实机打通 |
| P4 | 户外工厂巡检 | 🚧 脚手架就绪，导航链路待解 |
| P5 | 端侧智能（S100 BPU）与视觉跟踪融合 | 🔬 调研中 |
| P6 | 远程接入（4G / Tailscale / chisel 反向隧道） | ✅ Wi-Fi 双路径可用（tailnet 直连 + 境内 VPS chisel），自启已装；4G 单网待验证 |

详见 [docs/research/roadmap.md](docs/research/roadmap.md)。

## 文档

- [架构与协议](docs/architecture/README.md) · [协议契约](docs/architecture/protocol.md)
- [接口参考目录](docs/reference/device-interfaces.md)（从上游 74 条路由生成）
- [App 能力对照](docs/research/app-parity.md) · [quickstart 解剖](docs/research/quickstart-internals.md)
- [远程接入方案](docs/research/remote-access.md) · [接入工具](tools/remote-access/README.md)
- [离线验证记录](docs/verification/2026-12-01-offline.md) · [实机验证记录](docs/verification/2026-12-02-live.md)
- [远程接入验证](docs/verification/2026-12-04-remote-access.md)
- [quickstart 使用说明](vbot-quickstart/README.md)

## 参与

欢迎 issue / PR：新能力、设备兼容性、文档纠错都算。动手前请读 [CONTRIBUTING.md](CONTRIBUTING.md)，
测试默认不连接真实设备。安全问题请私下联系维护者，不要公开贴设备日志。

## License

[Apache-2.0](LICENSE) © vbotkit contributors
