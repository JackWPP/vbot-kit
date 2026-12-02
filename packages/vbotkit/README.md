# vbotkit

VBOT EDU 二次开发基座：**电脑端 Python SDK + 命令行 + 设备端常驻 Agent**，全部经 SSH
通道工作，默认只做离线与只读操作。

```text
电脑                                                        设备（ssh: vbot@<ip>）
┌──────────────────────────────┐   SSH stdin/stdout(stderr)  ┌──────────────────┐
│ vbotkit.cli  (vbot ...)      │ ─── JSONL 协议 (proto v1) ──▶│ vbotkit.device   │
│ vbotkit.client SDK           │ ◀── hello / response / 流 ── │   ├─ runtime     │
│ vbotkit.session 授权&超时     │                              │   ├─ ros 适配层  │
│ vbotkit.transport 有界行读写  │                              │   └─ rclpy       │
└──────────────────────────────┘                              └──────────────────┘
```

## 当前状态

| 层 | 状态 |
| --- | --- |
| 传输（SSH、argv 分片运载 Agent、有界读写、阻塞与超时） | 已实现 |
| 协议（JSONL v1、握手、请求关联、流通道、取消、日志） | 已实现 |
| 授权模型（L1 默认 / L2 写入 / L3 运动） | 已实现 |
| 设备端 Agent（runtime、能力注册表、`ping/agent.info/caps.list`、`stream.echo`） | 已实现 |
| L1 只读能力：`device.info`（版本+固件）、`battery.read`、`status.subscribe` | 已实现（本机无 rclpy，仅离线验证） |
| L1 感知：`perception.detections`、`perception.poses`（logit→概率、空数组=该帧无人） | 已实现（离线验证） |
| L1 标签：`uwb.state`、`uwb.ranging`、`follow.precheck` | 已实现（离线验证） |
| L1 SLAM：`slam.status`、`slam.map_tile`、`slam.query_map` | 已实现（离线验证） |
| L1 语音与外设：`audio.asr`、`audio.events`、`system.light_status`、`system.display_status`、`system.emotions` | 已实现（离线验证） |
| L2 能力：`camera.photo`（SHA256/JPEG 结构/尺寸三重校验）、`camera.stream`（H.265 裸流 + sidecar，不解码）、`slam.set_mode/save_map/load_map`、`audio.speak`、`audio.volume`、`system.emotion`、`system.light`、`system.light_gradient`、`system.display_images` | 已实现（未实机验证） |
| L2 交互：`audio.speak` / `audio.volume` / `system.emotion` / `system.light` / `system.light_gradient` / `system.display_images` | 已实现（未实机验证；受理≠完成） |
| L3 动作：`rcp.run`（预设/DAG/cancel/trace，单 goal 串行） | 已实现，**实机验证**（`actions/WAVE.json` → SUCCEEDED） |
| L1 外设只读：`system.emotions` / `system.display_status` / `system.light_status` | 已实现（未实机验证） |
| L3 运控：`motion.wake/stand/lie_down/safe_stop/head/velocity`（三层 deadman、零速收尾） | 已实现；`stand` **实机验证**，其余离线验证 |
| L3 跟随：`follow.set`、`nav.go_to`（FollowMode 全枚举、warning 原样暴露） | 已实现；`follow.set(FOLLOWING, pre_check=False)` **实机确认物理跟随**；`nav.go_to` 需先建图定位、未实机 |
| SDK 门面 `vbotkit.sdk.Device`（info/battery/status/photo/perception/uwb/slam/follow/go_to/stand…） | 已实现（与设备端能力同名转发） |
| 已登记但设备端未实现：`imu.read` | 调用返回 `CAPABILITY_UNAVAILABLE`，不伪造成功 |
| 设备端真实 ROS 能力（相机、音频、运动、SLAM、RCP） | 待接线 |
| 跟随 / 建图 / 巡检 demo | 待实现 |

App 功能与公开接口的对照见 [`docs/research/app-parity.md`](../../docs/research/app-parity.md)，
路线图见 [`docs/research/roadmap.md`](../../docs/research/roadmap.md)。

## 安装（电脑本地）

```bash
cd packages/vbotkit
python3 -m venv .venv && . .venv/bin/activate    # 可选，需要 Python 3.9+
python3 -m pip install -e .
```

也可以用 `pip install packages/vbotkit` 直接安装 wheel；运行期无第三方依赖。

## 快速开始（不连设备）

```bash
vbot --local-agent doctor      # 本机启动 Agent，验证传输/协议/授权链路
vbot --local-agent echo --count 3
vbot caps                      # 能力清单与接口覆盖
vbot parity                    # App 功能 ↔ 接口对照
vbot catalog                   # 校验接口目录
```

## 连接设备（L1 只读）

```bash
export VBOT_HOST='vbot@192.168.126.2'    # 或用 --host 显式传入
vbot --host "$VBOT_HOST" doctor
vbot --host "$VBOT_HOST" --json ping
vbot --host "$VBOT_HOST" battery
vbot --host "$VBOT_HOST" status
vbot --host "$VBOT_HOST" perception --kind detections
vbot --host "$VBOT_HOST" uwb
vbot --host "$VBOT_HOST" follow --precheck
vbot --host "$VBOT_HOST" slam status
vbot --host "$VBOT_HOST" slam map --output photos/map.png
vbot --host "$VBOT_HOST" --allow-write photo --output photos

# L2 交互（受理不等于完成：播报是否播完、灯是否亮起需现场确认）
vbot --host "$VBOT_HOST" --allow-write say "巡检开始"
vbot --host "$VBOT_HOST" --allow-write volume 60
vbot --host "$VBOT_HOST" --allow-write emotion --resource 48
vbot --host "$VBOT_HOST" --allow-write light --mode 1

# L3 动作（需要 --confirm-motion，且现场监护）
vbot --host "$VBOT_HOST" --allow-write --confirm-motion motion stand
vbot --host "$VBOT_HOST" --allow-write --confirm-motion rcp --preset actions/WAVE.json
```

L3 示例（必须已获现场授权、有人监护、场地安全；参数写在子命令之前）：

```bash
vbot --host "$VBOT_HOST" --allow-write --confirm-motion motion stand
vbot --host "$VBOT_HOST" --allow-write --confirm-motion motion move --linear-x 0.2 --duration 1
vbot --host "$VBOT_HOST" --allow-write --confirm-motion follow --on --stop-distance 1.0
vbot --host "$VBOT_HOST" --allow-write --confirm-motion follow --off
vbot --host "$VBOT_HOST" --allow-write --confirm-motion goto --x 1.5 --y 0.0 --yaw 0.0
vbot --host "$VBOT_HOST" --allow-write --confirm-motion slam mode --mode 2
vbot --host "$VBOT_HOST" --allow-write --confirm-motion slam save --map-name factory_a
```

注意：argparse 全局参数（`--json`、`--allow-write`、`--confirm-motion`）必须写在子命令**之前**。

`doctor` 只做：身份核对、版本读取、路由/类型发现、能力握手；不拍照、不播报、不运动。

## Python SDK

```python
from vbotkit import connect
from vbotkit.sdk import Device

session = connect("vbot@192.168.126.2")          # L1：只读
dog = Device(session)
print(dog.battery()["battery"]["soc_percent"])
print(dog.status()["status"]["posture_name"])
photo = dog.photo(save_to="photos", timeout=8.0)
print(photo["path"], photo["photo"]["width"], photo["photo"]["height"])
session.close()
```

L2/L3 需要显式放行，例如 `connect(host, allow_write=True, confirm_motion=True)`；运动类调用
仍需现场监护与人对具体操作的授权。

## 授权模型

能力按 AGENTS.md 的任务级别标注，会话在调用前检查：

| 级别 | 例子 | 额外要求 |
| --- | --- | --- |
| L1 只读 | `status.subscribe`、`battery.read`、`uwb.ranging` | 无 |
| L2 交互/配置 | `camera.photo`、`audio.speak`、`audio.volume`、`system.emotion`、`system.light`、`system.light_gradient`、`system.display_images` | `--allow-write` |
| L3 运动 | `motion.stand`、`follow.set`、`rcp.run`、`nav.go_to` | `--allow-write --confirm-motion` + 现场监护 |

`--confirm-motion` 只是程序门，**不能替代**人对这一次具体操作的授权。慢能力（例如
`motion.stand`）用 60s 超时；超时表示**结果未知**，先查状态，不重发。

## 退出码

| 码 | 含义 |
| --- | --- |
| 0 | 成功 |
| 3 | SSH 不可达 / 认证失败 / 主机密钥变化 |
| 4 | 设备环境失败 |
| 5 | 握手或协议失败 |
| 6 | 本地 IO 失败（保存照片、读取文件） |
| 7 | 能力未知或不可用 |
| 8 | 服务拒绝 / 忙 |
| 10 | 需要授权 |
| 11 | 前置条件不满足 |
| 12 | 请求非法 |
| 13 | Agent 内部错误 |
| 124 | 超时（结果未知） |

## 开发

```bash
python3 -m unittest discover -s tests -v          # 默认不连设备
python3 -m compileall src
```

新增能力：在 `capabilities.py` 注册（唯一命名来源）→ `cli`/SDK 暴露入口 → 设备端
`runtime.register_call/register_stream` → 加离线测试 → 更新 parity 与 README。
