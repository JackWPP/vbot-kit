# vbot-quickstart

在**电脑本地终端**用一条命令让 VBOT EDU 大头（`foot_quadruped`）拍照并存到电脑，
或读取电量并让大头用自己的扬声器播报；也可限时实时监控 UWB 标签相对位置、
标签/本体电量，并在满足运动安全条件时通过程序开关 FOLLOWING 模式。

- 主程序：项目根目录的 `vbot_demo.py`
- 设备侧代理：`device/vbot_device_agent.py`（每次运行时经 SSH 送入，**不在设备上安装任何文件**）
- 参考依据：[VitaDynamics/vbot-lab](https://github.com/VitaDynamics/vbot-lab) 分支 `release/V1.6.0`

---

## 0. 先确认你在哪个终端

> **本文所有命令都在「电脑本地终端」执行。**
> 如果你现在正处在大头的 SSH 终端里（提示符类似 `vbot@ubuntu:~$`），
> 先输入 `exit` 回到电脑，再执行下面的命令。
>
> 判断方法：在电脑终端运行 `hostname`，应返回你 Mac 的名字；
> 若返回 `ubuntu`，说明你还在设备上，请先 `exit`。

本文用 `[电脑]` 标记电脑本地终端命令。本项目**不需要**你手动登录设备执行任何命令。

---

## 1. 依赖

| 位置 | 依赖 | 说明 |
| --- | --- | --- |
| 电脑 | Python **3.9+** | 仅用标准库，**无需 pip 安装任何第三方包** |
| 电脑 | `ssh`（系统自带） | 公钥免密登录设备 |
| 电脑 | `sshpass`（**可选**） | 仅当你不想装公钥、改用密码登录时才需要 |
| 设备 | 已交付的 ROS 2 Humble + Aorta bridge | 无需在设备装 Python SDK、无需 pip、无需 Bazel |

设备侧只用交付自带的 `rclpy` 与 bridge 消息类型，已实机确认可导入（见第 5 节）。

---

## 2. 环境启动（让 `python` 命令可用）

这台 Mac 的系统 Python 只有 `python3`（3.9.6），没有 `python`。
项目已内置一个虚拟环境 `.venv`，激活后即提供 `python` 命令。

**[电脑]** 进入项目目录并激活：

```bash
cd vbot-quickstart
source .venv/bin/activate
```

激活后提示符前会出现 `(vbot-quickstart)` 或 `(.venv)`。验证：

```bash
python -V          # 应输出 Python 3.14.8
```

> **每开一个新终端都要重新 `source` 一次。**
> 不想激活也可以：本项目零第三方依赖，直接用系统 `python3` 跑同样的命令即可，
> 例如 `python3 vbot_demo.py --help`。两种解释器都已通过全部测试。
>
> 重建虚拟环境（例如换机或 `.venv` 被删）：`uv venv .venv --python /opt/homebrew/bin/python3.14`

---

## 3. SSH 连接（推荐公钥）

设备 IP 从 App「设置 → 关于」读取；电脑与设备需在同一可互通局域网（访客网络/AP 隔离会阻断）。

```bash
export VBOT_HOST='vbot@REPLACE_WITH_DEVICE_IP'
ssh -o BatchMode=yes -o ConnectTimeout=5 "$VBOT_HOST" 'whoami'   # 预期输出 vbot
```

首次连接建议先把公钥追加到设备（只追加 `.pub`，不覆盖已有行）：

```bash
ssh-copy-id -i ~/.ssh/id_ed25519.pub "$VBOT_HOST"
```

主机密钥变化时先人工核实身份，**不要**设置 `StrictHostKeyChecking=no`。
USB-C 有线备用：设备固定 `192.168.126.2`，电脑对应网卡建议 `192.168.126.100/24`。

改用其它地址时显式传入即可：

```bash
python vbot_demo.py --host vbot@<DEVICE_IP> battery
# 或
export VBOT_HOST=vbot@<DEVICE_IP>
```

<details>
<summary>不想用公钥时的两种替代方式</summary>

```bash
# 方式一：交互输入密码（ssh 在本地终端提示；battery --speak 会提示两次）
python vbot_demo.py --allow-password photo --output ./photos

# 方式二：环境变量 + sshpass（需要 brew install sshpass；密码会留在 shell 历史）
export VBOT_SSH_PASSWORD='设备密码'
python vbot_demo.py photo --output ./photos
```

推荐仍用公钥。若认证失败，程序会明确报 `错误[SSH 连接/认证]` 并给出下一步，不会静默挂起。
</details>

---

## 4. 两个主命令

### 4.1 拍照并保存到电脑

**[电脑]**

```bash
python vbot_demo.py photo --output ./photos
```

行为：

1. 调用设备 `/get_jpeg_images`（`camera_msgs/srv/GetJpegImages`）拍一张 JPEG。
2. 设备把 JPEG 写成**带明确标记的 Base64 记录**走 stdout，日志走 stderr，两者分离。
3. 电脑端校验相机响应 `status`、记录长度、SHA256、JPEG 结构与实际尺寸。
4. 按**北京时间**命名为 `photo_YYYYMMDD_HHMMSS.jpg`，同名时追加 `_1`、`_2`…（永不覆盖已有文件）。
5. 保存成功后，**stdout 只打印照片的绝对路径**，其余信息都在 stderr。

可选参数：

```bash
python vbot_demo.py photo --output ./photos \
  --channel-id 0 --width 1920 --height 1080 --quality 90 [--undistort]
```

> **关于尺寸**：`--width/--height` 只是**选择参考**。相机会在已启用的 VSE 通道中
> 挑 `|Δw|+|Δh|` 最小的那个，**不保证**返回请求分辨率。请求 1920×1080 而返回别的尺寸
> 是正常通道选择结果，程序只提示不报错；一切以响应实际尺寸为准。
> 但「响应尺寸 ≠ JPEG 实际解码尺寸」会被判为传输/数据一致性错误。

### 4.2 读取电量并播报

**[电脑]**

```bash
# 只显示，不发声
python vbot_demo.py battery

# 显示 + 让大头用扬声器播报同一数值
python vbot_demo.py battery --speak
```

行为：

1. 订阅设备 `/bms_state`（`lowlevel_msg/msg/BmsState`，QoS `transient_local`/depth 1）取一帧。
2. 在终端显示电量百分比，并附原始 `soc_percent`、电压、电流、充电状态。
3. 加 `--speak` 时，调用 `/set_speak`（`function_msgs/srv/SetSpeak`，`mode=1` HUMAN_VOICE）
   播报**与显示完全相同的那个整数**。播报文本会一并打印，便于你核对。

显示与播报共用同一个四舍五入后的整数，例如：

```
电量: 58%
原始 soc_percent=58.00%  电压=41.73 V  电流=-0.85 A  充电状态=1
播报文本: 当前电量百分之五十八
```

> **读取失败一定明确报错，绝不使用默认值或模拟值。**
> `soc_percent` 缺失、为 `None`、非数值、NaN/Inf、或超出 0–100 范围，
> 都会报 `错误[电量读取]` 并以退出码 1 结束，不会播报任何未经确认的数值。
> 注意：`0%` 是合法读数，与「读取失败」严格区分。
>
> 播报走 `/speech/set_speak` 文本合成，不自行生成 PCM。
> 服务返回 `success=true` 只代表**请求被受理**，不等于扬声器已播完。

### 4.3 姿态与运动（站起 / 趴下 / 安全停止）

> **运动会让机器人承重移动。所有运动命令都必须显式加 `--confirm-motion`，
> 表示你确认：现场有人监护、周围空间安全、没有其他控制者（App/遥控器/别的程序）、
> 并且你知道停止方式。缺省该参数时程序直接报错，绝不发请求。**

**[电脑]**

```bash
# 只读看当前姿态（不发任何控制请求）
python vbot_demo.py posture

# 若处于低功耗（POWER_SAVING），先退出，否则站起会被设备安全门拒绝
python vbot_demo.py wake --confirm-motion

# 站起
python vbot_demo.py stand --confirm-motion

# 停止 / 趴下
python vbot_demo.py lie-down --confirm-motion
python vbot_demo.py safe-stop --confirm-motion
```

契约（依据 `docs/interfaces/locomotion.zh-CN.md` 与 `recipes/locomotion`）：

| 命令 | 路由 | 关键请求 |
| --- | --- | --- |
| `stand` | `/locomotion/set_run_mode` | `mode=0`(MANUAL)、`target_state=1`、显式 `has_is_traction_user_param=true` 且 `is_traction_user_param=false`。**不用** `FIXED_STAND` |
| `lie-down` | `/sm/action/lowlevel` | `mode=4`(SAFE_LAYDOWN_SEQUENCE)、`target_state=1` |
| `safe-stop` | `/sm/action/lowlevel` | `mode=3`(SAFE_STOP_SEQUENCE)、`target_state=1` |
| `wake` | `/system/power_saving/enable` | `std_srvs/srv/SetBool`，`data=false` 退出低功耗 |

完成判据分层，不混淆：

1. 发送前先建立报告订阅，并等到 `/locomotion/status` 的 `header.stamp` 推进（证明流新鲜），
   再要求 `motion=IDLE` 且姿态为 STANDING/LYING 之一（`safe-stop` 例外，见下）。
2. service `success/error_code=0` 只表示**受理**。
3. `stand` 还需相同 `req_id` 的 `/locomotion/body/task_report` 达到
   `result_type=LOCOMOTION_TASK_RESULT` 且 `stage=EXECUTE`、`status=0` —— 这表示**控制器已启动**，
   仍不等于物理站起完成。
4. 最后观察连续 3 个推进样本满足 `posture=STANDING`、`motion=IDLE`、`current_action=RL_TROT`。
   状态消息没有 `req_id`，所以这一步明确标注为**观察结果**，不是因果完成报告。
5. `lie-down`/`safe-stop` 等相同 `req_id` 且 `action_family=BODY` 的
   `/locomotion/action_report` 终态 `terminal_status=0`、`error_code=0`。

> **程序退出后控制器仍持续运行。** 实际姿态与稳定性必须现场确认。
> 超时或响应丢失时结果**未知**，设备可能仍在动作：先查状态、用停止方式，不要盲目重发。
>
> `safe-stop` **不是紧急停机工具**。真正急停请用机身电源键或 App。
> `safe-stop` 只要求状态流新鲜、不要求空闲姿态——停止手段不能被它要中断的状态挡住；
> `stand`/`lie-down` 仍要求空闲已知姿态。

### 4.4 实机踩到的第三个坑：低功耗会拒绝站起

首次 `stand` 返回 `success=False, message=SAFETY_REJECTED`。只读查 `/system/sm_status`
发现状态机在 `POWER_SAVING / POWER_SAVING_BASE`、`in_power_saving=true`。
**正确做法是先 `wake` 退出低功耗，再 `stand`**；不要为了让请求受理而削弱任何检查。
退出后状态机回到 `NORMAL / FUNCTION`，站起即被受理并观察到站姿。

另：ROS 侧 `software_msgs/LocomotionStatus` **没有** `heartbeat_seq` 字段（Aorta 侧有），
且 `stamp_ns` 是状态快照时间（状态不变时恒定，实测比系统时间旧数分钟）。
只有 `header.stamp` 每 100ms 推进。因此本程序用 `header.stamp` 证明新鲜度，
用 `stamp_ns` 记录快照时间，二者不混用。

### 4.5 浏览器遥控器（WASD + 动作 + 实时画面）

**[电脑]** 启动服务，然后浏览器打开提示的地址：

```bash
python vbot_teleop.py
# 遥控器已启动: http://127.0.0.1:8765
```

仅绑定 `127.0.0.1`，局域网其他机器访问不到。`Ctrl+C` 停止时会向设备发零指令并关闭会话。

界面与键位：

| 操作 | 效果 |
| --- | --- |
| 解锁（ARM）按钮 | 解锁后才接受移动；要求姿态 STANDING |
| `W` / `S` | 前进 / 后退（linear.x，±0.5 m/s） |
| `A` / `D` | 左转 / 右转（angular.z，±1 rad/s） |
| `Q` / `E` | 左横移 / 右横移（linear.y，±0.5 m/s） |
| `Shift` | 慢速档（0.3×） |
| 空格 | 急停归零并锁定 |
| 松开按键 | 立即归零 |
| 窗口失焦 / 切标签 | 自动急停并锁定 |
| 姿态按钮 | 退出低功耗 / 站起 / 趴下 / 安全停止 |
| 动作按钮 | 挥手 / 坐下 / 握手 / 击掌 / 生日 / 头部回正（RCP 完整预设，串行） |
| 截图 | 存一张 1920×1080 到 `photos/` |

安全与限制（都已实机核实）：

* 速度走 `/vel_cmd`（Twist）。**不用 `/joy`**：其轴映射没有文档，禁止猜测。
  分量上限与「其余分量必须精确为 0」来自 `schemas/ros2/routes.json` 行 25。
* 三重 deadman：浏览器松键发零 → 服务端 >0.25s 无心跳自动锁定 → 设备侧 >0.2s 归零
  （bridge 另有 250ms 归零）。
* `/get_jpeg_images` 的 **single-writer 占用按会话持有**：图传开着时另开一次性拍照会被
  `status=5 REJECTED`。因此截图由图传会话自己拍（`snap` 命令），不要同时跑
  `vbot_demo.py photo` 和遥控器。
* RCP bridge 同时只允许一个 goal；动作执行期间强制归零并锁定，动作按钮串行。
* 设备闲置一段时间会**自己趴下**（NORMAL/FUNCTION、非低功耗下的 idle 行为）。
  解锁门控会拒绝非 STANDING，先点「站起」再解锁。
* 图传默认请求 1280×720（实测启用通道为 1280×720 与 480×270），约 3fps、单帧 ~75KB、
  单帧延迟 ~0.07s。可用 `--fps/--width/--height/--quality` 调整。

### 4.6 UWB 标签位置 / 电量实时监控与跟随开关

这里的“标签”是 **UWB 遥控标签**，不是相机 AprilTag。以下监控命令为 **L1 只读**，
不调用跟随服务、不拍照、不播报、不发送速度指令，默认也不写本地文件：

```bash
# [电脑] 先显式选定本次目标；不要把 README 的历史 IP 当作设备身份证明
export VBOT_HOST='vbot@REPLACE_WITH_DEVICE_IP'

# 默认监控 10 秒、每秒输出 5 条快照
python vbot_demo.py --host "$VBOT_HOST" tag-monitor

# 监控 15 秒并输出 JSON Lines，便于程序消费
python vbot_demo.py --host "$VBOT_HOST" tag-monitor --duration 15 --json
```

每条快照包含：

| 数据 | 来源 | 含义 |
| --- | --- | --- |
| 标签相对位置 | `/uwb/data`，`uwb_location/msg/UWB`，best-effort/depth 5 | 原始/滤波距离（米）、水平角/俯仰角（度）、置信度、RSSI；是**相对极坐标**，不是地图 x/y |
| 标签连接与测距状态 | `/uwb/state`，`uwb_msgs/msg/Status`，transient-local/depth 1 | `IDLE` / `CONNECTED` / `RANGING`；只有 RANGING 且测距新鲜时位置才标为可用 |
| 标签（遥控器）电量 | `/uwb/state` | `battery_percentage` 与充电状态 |
| 狗本体电量 | `/bms_state`，`lowlevel_msg/msg/BmsState` | SOC、电压、电流、充电状态与告警 |

快照还包含本地接收年龄和新鲜度。UWB 测距默认超过 1 秒未更新即标记过期
（`--stale-after` 可调）；状态与电池分别使用至少 3 秒、5 秒的观察期限。
UWB 的 `header.stamp=0` 会被标为源时间未知；还需观察到至少两个递增的源时间戳，
且最近一次推进未超期限，位置才标为可用，不能仅凭持续收到重复包就宣称测量新鲜。
没有样本时显示“无数据”或 JSON `null`，**绝不填 0**；合法 `0%` 电量仍正常显示。
监控是有界会话：`--duration` 为 0.5–300 秒；时长超过 45 秒时，同时把全局
`--timeout` 调到至少“时长 + 15 秒”。`Ctrl+C` 会终止本地 SSH 子进程。
标签未连接或未进入 RANGING 时没有 `/uwb/data` 是可能正常的，不能据此判定传感器损坏。

程序开关 App 功能对应的公开服务为 `/function/following`
（`function_msgs/srv/ControlFollowing`），开启使用 `target_state=1, mode=FOLLOWING(1)`，
关闭使用 `target_state=0, mode=FOLLOWING(1)`。这两个操作都属于 **L3 运动控制**，
必须由用户针对本次操作明确授权，并满足根目录 `AGENTS.md` 的现场安全契约：

```bash
# [电脑 / L3] 可选：仅做 ON 的准备/检查，不请求正式启动；仍需运动确认门
python vbot_demo.py --host "$VBOT_HOST" follow on --confirm-motion --pre-check

# [电脑 / L3] 开启前要求：狗已站立且空闲、本体状态新鲜、标签 CONNECTED/RANGING，
# 且 /uwb/state 有后续更新。本命令不会隐式让狗站起。
# 受理后继续等待 RANGING 和两个递增的 UWB 源时间戳；未确认则退出 1，不重发。
python vbot_demo.py --host "$VBOT_HOST" follow on --confirm-motion

# 可选：覆盖跟停止距离（0=设备默认；否则 0.3–5.0 m，需现场确认不会碰撞）
python vbot_demo.py --host "$VBOT_HOST" follow on --confirm-motion --stop-distance 0.6

# [电脑 / L3] 关闭不依赖标签仍在线，但仍要求本体状态流新鲜
python vbot_demo.py --host "$VBOT_HOST" follow off --confirm-motion

# 可选：相对机身做一次有界小步（0.05–0.5 m，速度 0.05–0.2 m/s），结束强制归零
python vbot_demo.py --host "$VBOT_HOST" step 0.15 --confirm-motion
```

`success=true` 且 `error_code=0` 只表示服务受理。公开路由没有独立的“当前 FOLLOWING
已生效”状态 topic，因此程序不会把受理伪装成跟随已启停。正式 ON 后会核对 RANGING
和位置源时间戳推进，但这只证明测距数据路径，不证明实际跟随运动；仍需 App 与现场交叉确认。
是否和当前 App 按钮的完整行为完全一致、以及 OFF 实机结果，均需另行验证。
请求超时代表**结果未知**，不要盲目重发。`safe-stop` 不是紧急停机；紧急情况下使用机身
电源键或 App。程序退出也不能替代现场确认狗已停止。

---

## 5. 验证命令

### 5.1 本地测试（不连接设备、不拍照、不播报）

**[电脑]**

```bash
python -m unittest discover -s tests -v
```

预期：`Ran 67 tests ... OK`。覆盖 JPEG 完整性（含 EOI 后零填充）、Base64 记录往返、
SHA256/长度校验、错误阶段归类、北京时间命名与同名序号、电量数值拒绝规则，
以及 `photo`、`battery --speak`、`tag-monitor` 与 `follow` 的命令路径。
新增覆盖 META 实时回调、缺失位置保持 null、合法 0% 电量、FOLLOWING ON/OFF 参数、
运动确认门、ON 受理但未确认测距时返回失败，以及 OFF 不接受 pre-check。
测试用本地假设备替换 SSH，**不会联系实机**。

### 5.2 用一张本地 JPEG 验证传输与保存（不触发实机拍照）

**[电脑]**

```bash
python vbot_demo.py selftest --jpeg tests/fixtures/sample.jpeg --output ./photos --padding 64
```

走的是与实机完全相同的记录解析、Base64、SHA256、JPEG 校验和落盘代码，
并额外在 EOI 后附加 64 字节零填充验证兼容性。成功后打印绝对路径。

### 5.3 只读核对实机（不拍照、不播报）

**[电脑]**

```bash
python vbot_demo.py doctor
```

输出 JSON，包含应用版本、系统镜像、公开路径、CLI、消息类型可加载性、
ROS 2 与 Aorta 两侧的路由发现结果（含 UWB 与 `/function/following`）、相关消息类型，
以及一帧真实 `/bms_state` 样本。实时 UWB 数据仍需另跑 `tag-monitor`。

### 5.4 查看帮助

**[电脑]**

```bash
python vbot_demo.py --help
python vbot_demo.py photo --help
python vbot_demo.py battery --help
```

---

## 6. 已核实 / 未核实

### 6.1 版本适配结论

仓库 `release/V1.6.0` 明确列出的适配应用版本只有 **V1.6.0-15** 与 **V1.6.0-17**
（不是连续区间，也不推断其他版本）。

实机 `/ota_version` 实际收到的样本为：

```
V1.6.0-17~2026110122475841317551598000105
```

`~` 前的应用标识是 **V1.6.0-17**，**在仓库明确列出的适配范围内**，未超出。

另需区分：`/etc/version` 是**系统镜像**标识 `v5.0.23-2026092302edu`，
`aorta --version` 为 `0.0.0+unstamped`，两者**都不能**当作应用版本。

### 6.2 已在这台设备上核实（只读）

| 项目 | 结果 |
| --- | --- |
| SSH 免密登录 | 通过（`vbot@ubuntu`，aarch64） |
| 应用版本 | `V1.6.0-17`，在适配范围内 |
| 设备 Python / rclpy | Python 3.10.12，`rclpy` 可导入 |
| 公开路径 | `aorta` 二进制、`edu_session.json5`、`edu_session_peer.json5`、ROS `setup.bash`、Aorta `local_setup.bash` 全部存在可读 |
| ROS 2 发现 | 2026-11-30 本次为 55 个 topic、54 个 service |
| `/bms_state` | 已发现，类型 `lowlevel_msg/msg/BmsState` |
| `/ota_version` | 已发现，类型 `std_msgs/msg/String` |
| `/get_jpeg_images` | 已发现，类型 `camera_msgs/srv/GetJpegImages` |
| `/set_speak` | 已发现，类型 `function_msgs/srv/SetSpeak` |
| 运动路由 | `/locomotion/set_run_mode`、`/sm/action/lowlevel`、`/locomotion/status`、`/locomotion/body/task_report`、`/locomotion/action_report`、`/system/power_saving/enable` 均在服务/话题列表中发现 |
| Aorta 原生侧 | topic 列表含 `/bms_state`、`/uwb/ranging`、`/uwb/state`、`/ota_version`；service 列表含 `/function/following`、`/get_jpeg_images`、`/speech/set_speak` |
| 消息类型可加载 | `GetJpegImages`、`JpegRequest`、`BmsState`、`UWB`、UWB `Status`、`SetSpeak`、`ControlFollowing`、`String` 全部 loadable |
| 电量实际收数 | 收到真实样本：`soc_percent` 58→57 随时间下降、41.7 V 左右、负电流（放电）、未接充电器 |
| `battery`（不带 `--speak`） | 端到端通过，连续 8 次全部成功 |
| `tag-monitor`（2026-11-30） | 10 秒收到 `/uwb/state` 11 次、`/bms_state` 11 次；标签 CONNECTED、电量 32–34%，狗 86% 且接充电器；`/uwb/data` 0 次，因为未进入 RANGING |
| 状态流新鲜度 | `/locomotion/status` 的 `header.stamp` 每 100ms 推进（8s 内 81 个不同值）；`stamp_ns` 恒定，是快照时间 |

### 6.3 已实机执行（经你逐项授权）

| 项目 | 结果 |
| --- | --- |
| 实机拍照 | **成功**。`/get_jpeg_images` 返回 `status=0`、**1920×1080**、328560 字节；与请求尺寸一致 |
| JPEG 零填充 | **实机真的出现**：EOI 后有 1 字节零填充，已剥离后落盘，SHA256 校验通过 |
| 退出低功耗 | `wake` 成功：`Power saving disable accepted`，状态机 `POWER_SAVING_BASE` → `NORMAL/FUNCTION`，`in_power_saving=false` |
| 实机站起 | **成功**。首次因低功耗被 `SAFETY_REJECTED`；`wake` 后受理 `ok` → EXECUTE 终态 `status=0` → 连续 3 个推进样本观察到 `STANDING/IDLE/RL_TROT` |
| `posture` | 站起后只读复核为 `STANDING / IDLE / RL_TROT` |
| 2026-11-30 本次站起 | 首次 LYING/IDLE 时 `stand` 返回 `SAFETY_REJECTED`，且 `/sm/status` 为 NORMAL/FUNCTION、非低功耗。条件变化（充电器断开、99%）后单次重试成功：服务受理 → EXECUTE `status=0` → 连续观察到 STANDING/IDLE/RL_TROT |
| 2026-11-30 跟随预检 | 标签 CONNECTED 时预检通过：`accepted=True, message="Following function is ready"` |
| 2026-11-30 跟随 ON | 服务受理 `Following service executed successfully`；随后标签进入 RANGING，收到 2 个递增源时间戳。样本约 2.52 m、水平 −79.2°、俯仰 +80.0°、置信度 40 |
| 2026-11-30 跟随 OFF | 服务受理 `Following service executed successfully`；5 秒监控显示标签回到 CONNECTED、`/uwb/data` 停止。姿态复核 STANDING/IDLE/RL_TROT |
| 2026-11-30 靠近标签复测 | 标签移到狗右侧后再次 ON：相对距离 1.45 m → 1.14 m → 0.97 m，水平角 72° → 约 0°，置信度多次为 98；随后 OFF 受理，姿态复核 STANDING/IDLE/RL_TROT |

照片文件：`photos/photo_20261125_152715.jpg`（趴下时）、`photos/photo_20261125_153916.jpg`（站起后）。

### 6.4 尚未核实 / 需注意

| 项目 | 状态 |
| --- | --- |
| 实机扬声器播报 | **仍未触发**。`/set_speak` 只核实到路由发现与类型可加载，未实际调用 |
| `lie-down` / `safe-stop` | **未执行**。命令已实现并通过本地测试，留给你作为停止手段 |
| UWB 实时位置 | **已取得 ON 期间的实时样本**，并确认源时间戳推进。角度/置信度仅为单次现场样本，未做精度标定；OFF 后不持续测距 |
| 程序开关标签跟随 | **ON/OFF 服务与测距启停已验证**。仍未能由程序证明“狗实际朝标签移动”，也未证明与 App 按钮的所有内部行为完全等价；需现场观察/App 交叉确认 |
| 充电条件与站起 | 已观察到一次充电器连接状态下站起被拒；断开后成功。但公开文档未把它定义为通用因果规则，不能据此推断所有充电状态都会拒绝站起 |
| 站起的视觉确认 | **照片无法确认**。两张照片都是极近距离的白色织物画面，视角几乎不随姿态变化，相机疑似被罩住或贴着布面。站起证据来自遥测，请现场肉眼确认稳定性 |
| 站起后的持续控制 | 控制器在程序退出后仍运行；本程序不持有也不释放控制权 |

照片传输与保存逻辑另用本地真实 JPEG（1812×664，805595 字节）走同一套代码验证通过；
`photo`、`battery --speak` 与运动命令的逻辑已用本地假设备覆盖测试（57 个）。

### 6.5 对设备做过的写入（均经授权）

1. 向 `~vbot/.ssh/authorized_keys` **追加**一行公钥（0 行 → 1 行），未覆盖已有密钥。
2. 调用 `/system/power_saving/enable` `data=false` **退出低功耗**（站起前置）。
3. 调用 `/locomotion/set_run_mode` **站起**（你已确认现场安全）。

未改权限配置、未安装软件、未改服务、未发布速度/摇杆指令。
设备侧代理程序每次经命令行传入内存执行，**不在设备落任何文件**。
如需恢复低功耗，请先 `lie-down` 再考虑休眠，避免站立时断电机通信。

---

## 7. 出错时怎么读

程序按阶段报错，退出码 1。stdout 只在成功时输出结果。

| 报错前缀 | 含义 | 典型下一步 |
| --- | --- | --- |
| `错误[SSH 连接/认证]` | 连不上或认证被拒 | 核对设备开机、IP、公钥；主机密钥变化时先核实设备身份 |
| `错误[设备环境]` | ROS/Aorta 环境加载失败 | 核对 `/opt/vita/...` 两个 setup 文件 |
| `错误[相机响应]` | 服务未发现/超时，或 `status != 0` | 查相机通道是否启用；**不是**传输或保存问题 |
| `错误[照片传输]` | 标记缺失、Base64 非法、长度/SHA256 不符、JPEG 截断 | 重试；反复出现查链路质量 |
| `错误[本地保存]` | 目录/权限/磁盘/写入失败 | 查 `--output` 路径与写权限、磁盘空间 |
| `错误[电量读取]` | 未收到样本，或 `soc_percent` 缺失/非法/超范围 | 查 BMS 发布者；不会用默认值代替 |
| `错误[UWB 标签读取]` | 未收到状态/测距、数据非有限、时间戳未推进或标签未 RANGING | 先核对路由、发布者、QoS 和标签会话；不要补零或反复开启跟随 |
| `错误[语音播报]` | 服务返回 `success=false` 或超时 | 查语音链路是否运行、音量是否静音 |
| `错误[运动控制]` | 缺 `--confirm-motion`、姿态前置不满足、`SAFETY_REJECTED`、终态失败或超时 | 先 `posture` 看状态；低功耗时先 `wake`；超时结果未知，不要盲目重发 |
| `错误[设备输出协议]` | stdout 出现未标记内容 | 加 `--verbose` 看设备日志 |

加 `--verbose` 可把设备 stderr 日志转发到本地 stderr（前缀 `[device]`）。
照片字节始终只在带标记的 Base64 记录里，日志不会混入。

---

## 8. 传输协议

设备 stdout 只允许出现下列记录，其余一律判为协议错误：

```
VBOT-REC-META {"op":"photo","ok":true,"status":0,"width":...,"height":...}
VBOT-JPEG-BEGIN {"index":0,"status":0,"width":...,"height":...,"nbytes":N,"sha256":"..."}
<76 字符一行的 Base64>
VBOT-JPEG-END {"index":0,"nbytes":N,"sha256":"..."}
VBOT-REC-ERROR {"stage":"camera","message":"...","hint":"..."}
```

设备侧在启动时把真实 stdout 复制一份专用作协议通道，再把 fd 1 指向 stderr，
因此 rclpy / rcutils / DDS 的任何 C 层输出都只会变成日志，不可能污染照片字节。

JPEG 校验：SOI(`FFD8`) 开头 → 标记段长度自洽 → 从 SOF 读出实际宽高 →
剥离 EOI(`FFD9`) 之后的**零填充** → 要求以 EOI 结尾。非零尾部垃圾一律拒绝。

---

## 9. 实机踩到的两个坑（已在代码中规避）

1. **不能用 `set -u`。** ROS Humble 的 `setup.bash` 引用未定义的 `COLCON_TRACE`，
   nounset 下 `source` 直接失败（`COLCON_TRACE: unbound variable`）。载荷用 `set +u`。
2. **程序不能经 stdin 送入。** 用 `sshpass` 密码登录时，抢先写入 stdin 的字节会被 ssh
   当成密码读掉，造成**间歇性** `Permission denied`（实测带并发 stderr 读取时 1/8 失败，
   不带时 0/8）。改为命令行传参、stdin 全程不使用后，连续 8 次 0 失败。

另外：非交互 SSH 不读 `.bashrc`，所以每次运行都显式前置文档要求的环境块
（`PATH`、`ZENOH_SESSION_CONFIG_URI`、两个 `source`、`RMW_IMPLEMENTATION`、
`ROS_DOMAIN_ID=178`、`ROS_LOCALHOST_ONLY=1`）。ROS 2 的 DDS 传输仅限设备本机，
在电脑上设同样 domain 也无法远程访问，因此所有 ROS 调用都在设备侧执行。

---

## 10. 项目结构

```
vbot-quickstart/
├── vbot_demo.py                  # 主程序（电脑端，仅标准库）
├── vbot_teleop.py                # 浏览器遥控器（WASD + 动作 + 实时画面）
├── device/
│   └── vbot_device_agent.py      # 设备侧代理（经 SSH 传入内存执行）
├── tests/
│   ├── test_vbot_demo.py         # 57 个本地测试，不联系实机
│   └── fixtures/sample.jpeg      # 合成 JPEG 夹具，用于验证传输与保存
├── photos/                       # 照片输出目录
├── .venv/                        # 提供 python 命令的虚拟环境
└── README.md
```