# vbot-quickstart 内部实现报告（供 vbotkit 设计）

| 项 | 值 |
| --- | --- |
| 报告用途 | 为 vbotkit 的架构决策提供可核对的现状基线 |
| 核对对象 | `vbot-quickstart/`（`vbot_demo.py` 1209 行、`vbot_teleop.py` 667 行、`device/vbot_device_agent.py` 1490 行、`tests/test_vbot_demo.py` 773 行、`README.md` 560 行） |
| 核对日期 | 2026-12-01 |
| 核对方式 | 逐行阅读源码 + 本地离线运行现有单元测试 + 本地静态测量（字节数/长度）；**未连接设备、未执行 Bazel、未改动任何源码** |
| 路径约定 | 除特别说明，本文所有路径相对工作区根 `<workspace>`；`file:line` 中的行号按本次读到的文件版本 |
| 上游基线 | `VitaDynamics/vbot-lab` `release/V1.6.0`；设备实测应用版本 `V1.6.0-17`（`vbot-quickstart/README.md:410-419`） |
| 对照平台 | `packages/vbotkit`（`src/vbotkit/` + `tests/` 共 3619 行、README 98 行）；§7.4 给出"quickstart 约定 → vbotkit 落点 → 缺口"对照，§8 把开放问题按"已决策/仍开放"分类 |

## 证据分级（本文每条结论都带以下标签之一）

| 标签 | 含义 | 可信度 |
| --- | --- | --- |
| 〔实测〕 | README 或源码注释记录的**真实设备观测**（附 README 行号），或本次在本机实际运行命令得到的输出 | 高：有观测记录；但不等于当前设备仍然如此 |
| 〔代码〕 | 我直接阅读源码确认的实现事实 | 高：可核对行号 |
| 〔验证〕 | 我在本机实际执行、可复现的命令与输出 | 高：但仅代表本机 |
| 〔推断〕 | 我的分析推断，**未在设备上核实** | 中低：设计时必须重新验证 |

> 注意：`vbot-quickstart/README.md` 的绝对路径、IP、`.venv`、版本与"已核实"章节都是**编写时**的记录（`AGENTS.md:74-76` 明确要求每次以当前证据为准）。本报告把它们当作"历史实测记录"引用，而不是当前环境证明。

---

## 0. 结论摘要（TL;DR）

1. **quickstart 是"三进程 + 一条 SSH 管道"模型**：电脑端 CLI（一次性）或遥控器（常驻两条会话），设备端一次性 `python3 -c` 代理，ROS 调用全部在设备侧（`vbot_demo.py:362-385`、`vbot_teleop.py:48-126`）。电脑**永远不是** ROS 2 节点。
2. **代理源码经 argv 传入**不是风格选择，而是避坑：stdin 会被 sshpass 密码流程吞掉（实测 1/8 失败，`vbot_demo.py:369-375`、`README.md:535-537`）。代价是每次调用传输 ~70 KB 源码。
3. **stdout 是纯协议通道**：设备侧先 `dup(1)` 再 `dup2(2,1)`，把所有库的 stdout 污染重定向为日志（`device/vbot_device_agent.py:32-38`）；电脑侧对未标记 stdout 零容忍（`vbot_demo.py:264-267`）。
4. **传输协议是"标记行 + 定长 Base64 + 双端校验"**：BEGIN/END 各带 `nbytes` 与 `sha256`，接收端做长度三方一致 + 摘要实算 + JPEG 结构解析（`vbot_demo.py:202-303`、`:113-195`）。
5. **三层 deadman 是当前唯一可靠的停止保障**：设备代理 0.2 s（`device/vbot_device_agent.py:1333`）、服务端 0.25 s（`vbot_teleop.py:260`）、bridge 250 ms lease（`device/vbot_device_agent.py:1315-1325`）。三层缺一层就有具体失效场景（见 §4.5）。
6. **完成度语义被显式分层**：`acknowledged_only` / `action_started` / `commanded_only` / `observation_only`（`device/vbot_device_agent.py:835`、`:954`、`:1011`、`:1042-1043`）。这是最值得原样搬进 vbotkit 的约定之一。
7. **测试完全离线**，但用的是 monkeypatch `ssh_command` 的**假设备进程**，不是假 SSH 或 PTY（`tests/test_vbot_demo.py:308-317`）。因此真实 ssh 行为、argv 长度、并发竞态全部未覆盖。
8. **`124` 退出码在实现层根本不存在**：全仓库零命中，只出现在 `AGENTS.md:319` 的契约描述里。这是"约定层有、实现层无"的空缺，vbotkit 必须自己定义（见 §1.7；vbotkit 侧已定义为 124，见 §7.4/§8）。
9. **`packages/vbotkit` 已吸收 4 个硬约定**（设备环境块、argv 分片传输、协议 fd、错误分层）并定义了 124；但三层 deadman、速度限幅/零收尾、相机单例、SHA256+JPEG 结构校验仍是缺口——见 §7.4。

---

## 1. 进程/连接模型

### 1.1 拓扑（〔代码〕）

```
电脑                                           设备（SSH 登录后 sh -c）
├─ vbot_demo.py（一次性 CLI 进程）             ├─ python3 -c <70KB 源码>     ← 每次命令一个新进程
│   └─ ssh ───────────────────────────────────┤   └─ rclpy 节点（数秒内退出）
│                                             │        └─ DDS（127.0.0.1, domain 178）
└─ vbot_teleop.py（常驻 HTTP 服务）            │
    ├─ DeviceSession("stream") ── ssh ────────┼─ python3 -c … op=stream   ← 长驻
    ├─ DeviceSession("teleop") ── ssh ────────┼─ python3 -c … op=teleop   ← 长驻
    └─ 一次性命令（stand/photo/…）── ssh ─────┴─ python3 -c … 短命进程
```

- 电脑端只有三种东西：`subprocess.Popen(ssh)`、行解析器、HTTP 服务器（`vbot_teleop.py:634-663`）。
- 设备端没有落盘文件、没有常驻服务、没有自启动；进程退出即资源释放（`vbot_demo.py:365`"不在设备上落任何文件"）。

### 1.2 一次性代理（one-shot）

| 环节 | 实现 | 位置 |
| --- | --- | --- |
| 读入设备端源码 | `load_agent_source()` 读本地 `device/vbot_device_agent.py` | `vbot_demo.py:651-659` |
| 组装远程命令 | `set +u` + 环境块 + 排序后的 `export` + `exec python3 -c <quoted source>` | `vbot_demo.py:362-385` |
| 组装 ssh | `ssh_command(host, remote, allow_password)` | `vbot_demo.py:388-416` |
| 起进程 | `Popen(cmd, stdin=DEVNULL, stdout=PIPE, stderr=PIPE, text=True, bufsize=1)` | `vbot_demo.py:438-445` |
| 收 stdout | 主线程逐行读，`REC_META` 行**流式**回调 `on_meta` | `vbot_demo.py:462-467` |
| 收 stderr | daemon 线程 `pump_stderr`，`--verbose` 时前缀 `[device]` 转本地 stderr | `vbot_demo.py:448-457` |
| 收尾 | `proc.wait(timeout=max(5.0, deadline-now))`，超时 kill | `vbot_demo.py:487` |

- 参数传递靠环境变量：`build_remote_command` 把 `params` 逐项 `export KEY=<shlex.quote(value)>`，按 key 排序保证稳定（`vbot_demo.py:377-385`）。参数名清单见 `cmd_photo`（`vbot_demo.py:662-673`）、`cmd_follow`（`vbot_demo.py:843-905`）。
- 环境变量是**唯一**的参数通道：没有 argv 位置参数、没有临时文件、没有 stdin 配置。

### 1.3 常驻代理（resident）

| 环节 | 一次性 | 常驻 |
| --- | --- | --- |
| 生命周期 | 一条命令一个进程 | 会话建立后一直运行，`{"t":"quit"}` 或 EOF 退出 |
| stdin | `DEVNULL`，全程不使用（`vbot_demo.py:439`） | JSON 行控制通道（`vbot_teleop.py:104-114`） |
| 控制命令解析 | 无 | `_stdin_command()`：`select.select([...], 0.0)` 非阻塞；EOF 抛 `EOFError`；非法 JSON/非 dict 忽略并记日志（`device/vbot_device_agent.py:1194-1211`） |
| 支持控制命令 | — | `quit`、`snap`（仅 stream）、`vel`/`stop`（仅 teleop） |
| 输出 | 一条命令一组记录 | 持续记录流；`RecordParser(allow_multiple=True)` 支持多张 JPEG（`vbot_teleop.py:72`） |
| 失败恢复 | 整条命令重跑 | 会话内降级（`frame_error`/`frame_timeout` 不退出，`device/vbot_device_agent.py:1286-1290`）；会话死掉需人工 `/reconnect`（`vbot_teleop.py:546-549`） |
| deadman 归属 | 设备侧 step 自带（`device/vbot_device_agent.py:946-954`） | 三层同时生效（§4.5） |

- 会话关闭顺序：先发 `{"t":"quit"}` → 关 stdin → `wait(timeout=6)` → 超时 `kill()`（`vbot_teleop.py:116-126`）。这意味着**停止路径依赖设备代理正常处理 quit**；进程被 kill 时兜底只剩设备侧 deadman。
- 常驻会话的两条 ssh 是**互相独立**的进程，相机阻塞不会拖停运动控制（`device/vbot_device_agent.py:1217`）。

### 1.4 为什么源码走 argv，以及长度边界

**原因（〔实测〕+〔代码〕，源码注释与 README 双重记录）**

`vbot_demo.py:369-375` 的 docstring 与 `README.md:533-537` 记录了两条实机教训：

1. **不能用 `set -u`**：ROS Humble 的 `setup.bash` 引用未定义的 `COLCON_TRACE`，`nounset` 下 `source` 直接失败。所以远程命令首行是 `set +u`（`vbot_demo.py:381`）。
2. **程序不能走 stdin**：用 `sshpass` 密码登录时，抢先写入 stdin 的字节会被 ssh 当成密码读掉，造成**间歇性** `Permission denied`——实测**带并发 stderr 读取时 1/8 失败，不带时 0/8**；改成命令行传参后连续 8 次 0 失败（`README.md:535-537`）。
3. 附带收益：不落盘 → 无残留、无需设备写权限、代理版本永远与电脑端同步（`vbot_demo.py:365`）。

**长度实测（〔验证〕本次测量）**

| 量 | 数值 |
| --- | --- |
| `device/vbot_device_agent.py` 原始大小 | 70381 字节 / 65347 字符 |
| `shlex.quote(source)` 后 | 65349 字符 / 70383 字节（仅 +2，源码无单引号） |
| `build_remote_command(src, {"VBOT_OP":"battery"})` 完整远程命令 | 70836 字节 |
| 其中 `DEVICE_ENV_BLOCK` | 406 字节（每次调用都重复） |

**硬边界（〔推断〕，未在设备核实）**

- Linux `execve` 对**单个参数**的限制是 `MAX_ARG_STRLEN = 32 × PAGE_SIZE`。若设备为 4 KB 页（aarch64 Ubuntu 常见配置），则上限 131072 字节 → 当前 70836 字节占 **54%**，余量约 60 KB。
- 同一限制在远端再次生效：sshd 执行 `sh -c <remote command>` 时，整条远程命令仍是**单个参数**。
- OpenSSH 的包上限（256 KB）不是约束；本地 `execve` 才是。
- **本机（macOS）测不出这个边界**：本次在 macOS 上实测单参数 260000 字节仍可 `execve` 成功（macOS `ARG_MAX` = 1 MB），所以"长度是否够"必须在设备上验证，不能凭本地通过下结论。

**结论**：当前余量够用，但（a）代理每增长一倍就吃掉一半余量；（b）每次调用都要传 70 KB，是常驻会话存在的重要动因；（c）vbotkit 若继续这条路，应把"源码大小"纳入构建期检查（§7.2-2）。

### 1.5 SSH 参数（〔代码〕）

`vbot_demo.py:396-416`：

| 参数 | 值 | 作用 |
| --- | --- | --- |
| `ConnectTimeout` | 10 s | TCP + 认证建连上限 |
| `StrictHostKeyChecking` | `yes` | 主机密钥变化直接失败，**不关闭校验**（`vbot_demo.py:542-543` 还专门提示"不要关闭主机密钥检查"） |
| `ServerAliveInterval` | 5 s | 半开连接探测 |
| `ServerAliveCountMax` | 3 | 合计约 15 s 判死 |
| `BatchMode` | `yes`（默认，`allow_password=False` 时） | 认证失败**立即**报错而不是卡在密码提示 |
| sshpass 分支 | `PreferredAuthentications=password`、`PubkeyAuthentication=no`、`NumberOfPasswordPrompts=1` | 密码走 `SSHPASS` 环境变量，不进 argv（`vbot_demo.py:402-413`、`:435`） |

- 注意 `ServerAlive*` 只覆盖"连接建立后沉默"，`ConnectTimeout` 只覆盖建连；两者都不覆盖"设备进程卡死在 spin 里"——那由本地总 deadline 兜底（§1.6）。
- `sshpass` 缺失时抛 `DemoError("ssh", ...)` 并给出三个替代方案（`vbot_demo.py:406-412`）。

### 1.6 超时体系（〔代码〕，四层）

| 层 | 位置 | 值 | 覆盖什么 |
| --- | --- | --- | --- |
| L1 TCP/SSH | `vbot_demo.py:397-401` | 10 s 建连 / 15 s 存活 | 网络与认证 |
| L2 本地总 deadline | `run_on_device(..., timeout)`（`vbot_demo.py:457-467`）；CLI 默认 `--timeout 60.0` | 60 s；teleop 用 70 s（`vbot_teleop.py:568`、`:589`），电量轮询 40 s（`:625`） | 整条命令 |
| L3 设备侧单次 ROS 调用 | `call_service`：`wait_for_service(min(timeout,5.0))` + `spin_until_future_complete(timeout)`（`device/vbot_device_agent.py:121-143`）；`read_one_topic` 自带 deadline（`:146-174`） | 5 s / 5–10 s | 服务发现与响应 |
| L4 收尾宽容 | `proc.wait(timeout=max(5.0, deadline-now))`（`vbot_demo.py:487`） | ≥5 s | 等子进程真正退出 |

- 设备侧每个 op 另有业务超时环境变量：`VBOT_MOTION_TIMEOUT`（stand 25 s、step、rcp 30 s）、`VBOT_SERVICE_TIMEOUT`（默认 5 s）、`VBOT_SAMPLE_TIMEOUT`（battery 10 s）、`VBOT_STREAM_FPS` 等（`device/vbot_device_agent.py:968-969`、`:1406`）。
- **超时语义被显式写成"结果未知"**：`device/vbot_device_agent.py:132-135`"调用超时…结果未知；不要据此断定失败原因"、`:1048-1050`"结果未知，设备可能仍在动作"、`:1442-1444`"任务可能仍在执行；关闭终端不等于取消"。
- `main()` 还强制 `--timeout >= --duration + 15` 保证 tag-monitor 不会被外层提前杀掉（`vbot_demo.py:1196-1197`）。

### 1.7 退出码约定（〔代码〕+〔验证〕）

| 码 | 来源 | 位置 |
| --- | --- | --- |
| 0 | 成功 | `vbot_demo.py:1209`（`raise SystemExit(main())`） |
| 1 | 任何 `DemoError`（含阶段归类的失败） | `vbot_demo.py:1198-1202` |
| 1 | 设备代理内任何失败 | `device/vbot_device_agent.py:1464`、`:1471`、`:1480` |
| 90 | 设备环境 `source` 失败（`exit 90`） | `vbot_demo.py:354-355` |
| 130 | 本地 Ctrl+C | `vbot_demo.py:1203-1205` |
| 255 | ssh 自身认证/连接失败（透传自 ssh） | 被 `_raise_for_ssh_failure` 归类（`vbot_demo.py:524-555`）；测试 `tests/test_vbot_demo.py:356-362` 用 255 模拟认证失败 |
| **124** | **不存在** | 见下 |

**`124` 的空缺（重要）**

- 全仓库检索 `124`：`vbot-quickstart/` 内 **0 命中**（`*.py`、`tests/`、`device/`、`README.md`）。
- `124` 只出现在 `AGENTS.md:319`："所有订阅、服务和 action 都有有界超时；`timeout` 退出码 124 或未收到样本不是成功……"。这是 GNU coreutils `timeout` 的约定，而 quickstart **从不调用 `timeout` 命令**（本次实测 macOS 上 `timeout` 甚至不存在：`bash: timeout: command not found`）。
- 实现层的实际行为：本地 deadline 命中时抛的是 `DemoError("ssh", "等待设备响应超过 N 秒")`（`vbot_demo.py:503-504`），最终退出码 **1**，阶段标记为 **ssh**。
- 〔推断〕这是可改进点：`ssh` 阶段与"本地超时"语义混淆，脚本无法仅凭退出码区分"网络断了"和"设备慢"。vbotkit 应把本地 deadline 单独归类（建议 `124`）并在 stderr 保留阶段名。

---

## 2. 设备环境引导

### 2.1 `DEVICE_ENV_BLOCK` 逐行与顺序（〔代码〕`vbot_demo.py:351-359`）

```bash
# 1
export PATH="/opt/vita/aorta/bin:$PATH"
# 2
export ZENOH_SESSION_CONFIG_URI=/opt/vita/aorta/edu/edu_session.json5
# 3
source /opt/vita/ros/humble/setup.bash >&2 || { echo "VBOT_ENV_FAIL ros_setup" >&2; exit 90; }
# 4
source /opt/vita/aorta/ros/local_setup.bash >&2 || { echo "VBOT_ENV_FAIL aorta_overlay" >&2; exit 90; }
# 5
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# 6
export ROS_DOMAIN_ID=178
# 7
export ROS_LOCALHOST_ONLY=1
```

顺序理由：

| # | 为什么必须在这个位置 | 依据 |
| --- | --- | --- |
| 1 | `aorta` CLI 与 bridge 二进制在 `/opt/vita/aorta/bin`；必须在后续步骤与设备侧 `shutil.which("aorta")`（`device/vbot_device_agent.py:511-514`）之前 | 〔代码〕 |
| 2 | bridge/zenoh 会话配置路径；在任何 ROS 相关进程启动前设定 | 〔代码〕+〔推断〕（`ZENOH_SESSION_CONFIG_URI` 因当前无设备无法确认由谁读取） |
| 3 | ROS 基础环境（Humble）是 **underlay**，必须最先 source | 〔代码〕；overlay 依赖 underlay 的 `AMENT_PREFIX_PATH` 链（〔推断〕通用 ROS 2 约定） |
| 4 | Aorta 的 ROS overlay **后** source，才能在其上覆盖/补全消息类型（`camera_msgs`、`aorta_msgs`、`software_msgs`、`function_msgs`、`lowlevel_msg` 全部来自这一层） | 〔代码〕：`device/vbot_device_agent.py:181-182`、`:1396-1397` |
| 5 | RMW 必须在 `rclpy.init` 前确定，否则 DDS 实现不一致导致发现失败 | 〔代码〕`device/vbot_device_agent.py:117-118` 的报错提示 |
| 6-7 | Domain 178 与"仅本机"是设备交付配置，改任一项都会脱离受支持范围 | 〔代码〕+`README.md:541-542` |

- 环境块**每次调用都重复**（一次性代理无法继承设备 shell 环境），这也是每次调用有固定启动开销的原因之一（〔推断〕约数百毫秒，量级由 `source` 两次决定，未实测）。

### 2.2 失败即停的位置（〔代码〕）

失败即停**在每一行内部**，不是整块之后检查：

- 第 3 行：`source … >&2 || { echo "VBOT_ENV_FAIL ros_setup" >&2; exit 90; }`
- 第 4 行：`source … >&2 || { echo "VBOT_ENV_FAIL aorta_overlay" >&2; exit 90; }`

三个设计细节：

1. **`>&2`**：`source` 自身也可能打印（如环境冲突提示），它必须去 stderr，因为 stdout 是协议通道（§3）。
2. **`exit 90` 是专用退出码**：让电脑端能把"设备环境问题"和"ssh 问题"区分开——`_raise_for_ssh_failure` 靠 stderr 里的 `VBOT_ENV_FAIL` 字符串归类到 `device_env`（`vbot_demo.py:526-532`），并细分 `ros_setup` / `aorta_overlay`。
3. **`||` 而不是 `set -e`**：不能开 `set -e`，否则任何 `rclpy` 无关的非零返回都会终止；这也是为什么只对两条 `source` 做显式检查。

对应测试：`tests/test_vbot_demo.py:364-368` 用 `rc=90 + "VBOT_ENV_FAIL ros_setup"` 断言归类为 `device_env`。

### 2.3 `set +u` 的作用域

`vbot_demo.py:381` 把 `set +u` 放在**远程命令第一行**，覆盖后面所有内容（环境块 + `python3 -c`）。注意这是"显式关闭 nounset"而不是"修复某个变量"——所以任何人往这个命令里加 `set -u` 都会重新引入故障。

### 2.4 为什么电脑侧不能远程接入 ROS 2（〔实测〕+〔代码〕）

`README.md:541-542` 的原话："ROS 2 的 DDS 传输仅限设备本机，在电脑上设同样 domain 也无法远程访问，因此所有 ROS 调用都在设备侧执行。"

拆开是三条独立原因，任何一条都足以否决远程直连：

1. **设备侧把 DDS 绑在 loopback**：`ROS_LOCALHOST_ONLY=1`（`vbot_demo.py:357`）。这不是"发现慢"而是"物理上不出本机网卡"。
2. **电脑不是同一个 ROS graph 的节点**：要当节点，电脑需要（a）匹配的 RMW 实现与版本、（b）`camera_msgs` / `aorta_msgs` / `software_msgs` / `function_msgs` / `lowlevel_msg` 的 typesupport、（c）与设备一致的 DDS 配置。这些类型只存在于 Aorta overlay 里（`device/vbot_device_agent.py:181-182`），电脑上装不到匹配版本；而 quickstart 的设计前提就是"电脑端只用 Python 标准库"（`AGENTS.md:79-81`、`README.md:30`）。
3. **即使桥接也不受支持**：Wi-Fi 上跑 DDS 的发现与可靠性不在文档支持范围内（`README.md:541`），`AGENTS.md:176` 也把它列为禁止的绕过方式。

〔推断〕因此 vbotkit 的边界应该明确写成："**所有 ROS 交互必须在设备侧进程内完成**；电脑端只负责传输、校验、显示与安全门。"这不是临时限制，而是这套交付（loopback DDS + 仅在设备安装的 overlay）的结构性约束。

---

## 3. 记录协议

### 3.1 专用协议 fd 的建立方式（〔代码〕`device/vbot_device_agent.py:32-38`）

```python
_PROTO_FD = os.dup(1)                  # 1) 复制真实 stdout
os.dup2(2, 1)                          # 2) 让 fd 1 指向 stderr
sys.stdout = sys.stderr                # 3) Python 层 stdout 也变日志
_PROTO = os.fdopen(_PROTO_FD, "w", encoding="utf-8", buffering=1)
```

**顺序不可换**：

- 必须先 `dup(1)` 拿到原始 fd，再 `dup2(2,1)` 覆盖 —— 反过来会把协议通道一起指向 stderr。
- `sys.stdout = sys.stderr` 只能覆盖 Python 层的 `print`；`rclpy` / `rcutils` / Fast-DDS 的**C 层**写入走 fd 1，所以必须靠 `dup2` 而不是靠 Python 变量。
- `buffering=1`（行缓冲）保证每条记录即写即 flush；`emit_jpeg` 末尾还有显式 `_PROTO.flush()`（`device/vbot_device_agent.py:98`）。
- 效果（`README.md:523-524`）：**任何库的 stdout 污染都只会变成日志，不可能污染照片字节**。
- 最后一步 `os._exit(exit_code)`（`device/vbot_device_agent.py:1486`）绕过 atexit/GC，防止 `rclpy.shutdown` 之后的析构阶段往 stdout 写东西——〔推断〕这是为了避免进程退出瞬间污染协议流的尾部。

### 3.2 五种记录（〔代码〕`vbot_demo.py:47-50`、`README.md:509-517`）

| 记录 | 语法 | 产生位置 | 说明 |
| --- | --- | --- | --- |
| META | `VBOT-REC-META {json}\n` | `device/vbot_device_agent.py:56-58` | 状态/阶段/样本，可多条 |
| ERROR | `VBOT-REC-ERROR {json}\n` | `:60-63` | `{"stage","message","hint"}`，设备结构化失败 |
| JPEG-BEGIN | `VBOT-JPEG-BEGIN {json}\n` | `:92-93` | `{index,status,width,height,nbytes,sha256}` |
| Base64 体 | 每行 **76 字符** | `:95-96` | 定长换行，便于增量拼装 |
| JPEG-END | `VBOT-JPEG-END {json}\n` | `:97-98` | `{index,nbytes,sha256}` |

- 76 字符 = 57 原始字节/行，与 MIME Base64 惯例一致；接收端不依赖行宽，只 strip 换行后拼接（`vbot_demo.py:222`）。
- stdout 只允许这五类；**其余任何非空行都是协议错误**（`vbot_demo.py:264-267`）。

### 3.3 记录分帧与四层校验

**接收端状态机**（`vbot_demo.py:202-274`）：`idle → jpeg → (idle | done)`，`allow_multiple=False` 时只允许一张。

校验顺序（任何一层失败都抛 `DemoError`，阶段见括号）：

| 层 | 检查 | 失败阶段 | 位置 |
| --- | --- | --- | --- |
| L0 分帧 | jpeg 态遇到 `VBOT-` 新标记 → "记录未闭合" | transport | `vbot_demo.py:235-238` |
| L0 | jpeg 态出现非 Base64 行（`re.fullmatch(r"[A-Za-z0-9+/=]+")` 不匹配） | transport | `:241-244` |
| L0 | 累计 Base64 长度 > `MAX_JPEG_BYTES * 2`（32 MB × 2） | transport | `:246-248` |
| L0 | idle 态出现未标记内容 | **protocol** | `:263-267` |
| L0 | 流结束仍在 jpeg 态 → 缺 `VBOT-JPEG-END` | transport | `:270-274` |
| L0 | 第二张 JPEG | transport | `:258-260` |
| L1 解码 | `base64.b64decode(payload, validate=True)` 失败 | transport | `:222-227` |
| L2 长度 | 缺 `nbytes`；`len(data) != declared`；BEGIN/END 不一致；`> MAX_JPEG_BYTES`；载荷为空 | transport | `:277-290` |
| L3 摘要 | 缺 `sha256`；BEGIN/END 不一致；**实算** hexdigest 比对 | transport | `:293-303` |
| L4 图像 | 空 / 太短 / SOI≠FFD8 / EOI≠FFD9 / 标记段损坏 / 段长<2 / 越过文件尾 / 无 SOF / 宽高为 0 | transport | `vbot_demo.py:113-195` |
| L5 语义 | `status != 0` → **camera** 阶段 | camera | `vbot_demo.py:679-685` |
| L5 | 响应尺寸 vs **解码**尺寸不一致 → transport | transport | `:685-691` |
| L5 | 请求尺寸 vs 响应尺寸不一致 → 只 `log()` 提示，不算错 | — | `:693-696` |

**JPEG 结构解析的细节（〔代码〕`vbot_demo.py:126-191`）**

- 先 `strip_eoi_padding`：只剥尾部 `0x00`，返回 `(clean, padding)`（`:101-110`）。**非零尾部垃圾一律拒绝**（测试 `tests/test_vbot_demo.py:75-78`）。
- 逐标记段：期望 `0xFF`；跳过连续 `0xFF` 填充；`_STANDALONE = {0xD0–0xD9} ∪ {0x01,0xD8,0xD9}` 无长度字段（`:96`）；其余读 2 字节大端 `seg_len`，`seg_len<2` 或越界拒绝；命中 `_SOF_MARKERS`（13 个 SOF 变体，`:97-98`）时按 `pos+3..pos+5`=height、`pos+5..pos+7`=width 取尺寸；遇到 SOS（`0xDA`）后停止解析（熵编码数据不再按段走，`:177`）。
- 〔实测〕"零填充"不是理论问题：实机拍照出现过 **EOI 后 1 字节零填充**，剥离后 SHA256 通过（`README.md:450`）。

### 3.4 JSON 控制通道（常驻会话）

**下行（电脑 → 设备，stdin 一行一个 JSON）**：`vbot_teleop.py:104-114` 写，`device/vbot_device_agent.py:1194-1211` 读。

| `t` | 字段 | 谁处理 | 语义 |
| --- | --- | --- | --- |
| `quit` | — | `op_stream`:1247-1248、`op_teleop`:1344-1345 | 优雅退出循环 |
| `snap` | `width`(默认1920) `height`(默认1080) `quality`(默认90) | `op_stream`:1249-1252 | 让**图传会话自己**拍一张高分辨率帧 |
| `vel` | `vx` `vy` `wz` | `op_teleop`:1346-1354 | 更新设定点并刷新 `last_rx`；**双端限幅**（设备 `:1350-1352`） |
| `stop` | — | `op_teleop`:1355-1357 | 设定点归零并刷新 `last_rx` |

解析契约（`device/vbot_device_agent.py:1194-1211`）：非阻塞 `select`；空行 → `None`；EOF → `EOFError`（外层 break）；非法 JSON → 记日志忽略；非 dict → 忽略。**没有任何 req_id/ack**——控制通道是"发完即忘"，可靠性靠节拍重发（100 ms 心跳）+ deadman，而不是靠确认。

**上行（设备 → 电脑）**：META 记录里的 `phase` 承担状态机语义。复用价值最高的是"完成度分层"：

| 字段 | 取值 | 含义 | 位置 |
| --- | --- | --- | --- |
| `phase` | `submitting` / `service_reply` / `execute_terminal` / `terminal` / `observed` / `activation_check` / `stopped` / `status` / `sample` / `summary` / `started` / `frame_error` / `frame_timeout` | 阶段 | 各 op |
| `completion` | `False`（stand 观察） | 明确"未完成" | `device/vbot_device_agent.py:1042` |
| `completion` | `"commanded_only"`（step） | 只代表指令已发 | `:953` |
| `completion` | `"action_started"`（stand EXECUTE 终态） | 只代表动作已启动 | `:1011` |
| `completion` | `"acknowledged_only"`（follow） | 只代表服务受理 | `:835` |
| `zero_sent` | `True` | 退出前已发零 | `:953`、`:1387` |
| `observation_only` / `action_continues` | `True` | 状态消息无 req_id，观察≠因果 | `:1042-1043` |

### 3.5 `req_id` 语义（〔代码〕）

- `req_id` **由设备侧生成**（电脑端只打印/透传），格式统一前缀 `vbot-quickstart-`：

| 生成处 | 格式 | 用途 |
| --- | --- | --- |
| `op_speak` `:451` | `vbot-quickstart-{int(time.time())}` | 传给 `SetSpeak.req_id`，在 `TaskReport` 里匹配 |
| `op_stand` `:972` | `vbot-quickstart-stand-{uuid4().hex}` | 只接受**相同** req_id 的 EXECUTE 终态（`:997-1016`） |
| `op_follow` `:807` | `vbot-quickstart-follow-{target}-{uuid4().hex}` | 区分 ON/OFF 两次请求 |
| `op_rcp_preset` `:1420` | `vbot-quickstart-rcp-{uuid4().hex}` | 仅日志/日志关联（action 用 goal handle，不靠 req_id） |

- 关键设计：**订阅在发请求之前建立**，这样才能区分"请求前的状态"与"请求后的推进"（`_open_motion_streams` docstring `device/vbot_device_agent.py:632`；`op_follow` 的 `:776-805` 甚至要求提交前出现 ≥2 次状态推进，以排除"transient_local 保留快照"被误判为"刚更新"）。
- **心跳**有两处，别混淆：(a) 浏览器 → 服务端 100 ms 的 `/vel` 心跳（`vbot_teleop.py:456-458`，注释解释了不放它会误触发服务端 deadman）；(b) 设备侧 `/vel_cmd` 的 20 Hz 发布 + `assert_liveliness()`（`device/vbot_device_agent.py:1366-1371`）满足 bridge 的 `MANUAL_BY_TOPIC` lease。
- **ack** 只存在于服务调用（`success`/`error_code`/`message`），且被明确解释为"受理≠完成"（`device/vbot_device_agent.py:988-990`、`:824-837`）。

---

## 4. 代理内部结构

### 4.1 rclpy 节点生命周期（〔代码〕）

- 每个 op 独立 `init_node(name)` → 干活 → `finally: destroy_node() + rclpy.shutdown()`（如 `op_photo` `:181-227`、`op_stand` `:1051-1056`）。
- `init_node` 把两个失败点分开报：`ImportError`（→ `device_env`，提示 source 两个 setup.bash）与 `rclpy.init` 异常（→ `device_env`，提示核对 `ROS_DOMAIN_ID=178` / RMW）（`device/vbot_device_agent.py:105-118`）。
- 常驻 op（`stream` / `teleop`）只 init 一次，循环里手动 `spin_once`；**没有 executor、没有回调组**，因此"背压"完全靠手写节拍（§4.4）。
- 订阅一律在 `finally` 里显式 `destroy_subscription`（`:662-663`、`:1262-1263`），配合进程退出释放 DDS 资源——这一点对 single-writer 释放很关键（§4.6）。

### 4.2 封装层（〔代码〕）

| 封装 | 签名 | 关键行为 | 位置 |
| --- | --- | --- | --- |
| `call_service` | `(node, rclpy, srv_type, route, request, timeout, stage)` | `wait_for_service(min(timeout,5))`；`call_async` + `spin_until_future_complete(timeout)`；未 done → "结果未知"；`exception()` → 抛；空响应 → 抛；`finally destroy_client` | `device/vbot_device_agent.py:121-143` |
| `read_one_topic` | `(node, rclpy, msg_type, route, timeout, stage, transient_local=False, best_effort=False, depth=1)` | QoS 可配；回调只存**第一帧**（`depth=1` 语义）；deadline 循环 `spin_once(min(0.2, 剩余))`；超时提示"未收数不等于传感器故障"；`finally destroy_subscription` | `:146-174` |
| Action | 无封装，`op_rcp_preset` 内联 | `ActionClient` + `wait_for_server(5.0)` + `send_goal_async` + `get_result_async`，两次 `spin_until_future_complete(timeout)` | `:1395-1447` |
| 姿态订阅 | `_open_motion_streams` | **发请求前**建 3 条订阅：`/locomotion/status`(RELIABLE+TRANSIENT_LOCAL depth1)、`/locomotion/body/task_report`、`/locomotion/action_report`(RELIABLE+VOLATILE depth10) | `:631-658` |
| 流新鲜判定 | `_await_live_status(rclpy, node, samples, timeout, require_idle)` | 要求 `header_ns` 出现 **≥2 个不同值**（证明在推进）；`require_idle` 时要求 `motion==0 and posture in (1,2)` | `:667-688` |

**这套 QoS 是实机读出来的，不是抄文档**（`device/vbot_device_agent.py:1315-1316`）：

```
/locomotion/status  PUB: AUTOMATIC liveliness, TRANSIENT_LOCAL
/vel_cmd            SUB: MANUAL_BY_TOPIC lease 250ms, deadline 100ms
```
并明确写"订阅与发布必须分别匹配，不能共用一个 QoSProfile"（`:1315-1316`）——`q_sub`（`:1317-1319`）与 `q_pub`（`:1320-1325`）分开定义。

### 4.3 线程与队列模型（〔代码〕+〔推断〕）

| 端 | 线程 | 队列/缓冲 | 有界性 |
| --- | --- | --- | --- |
| 电脑 | 每次 `run_on_device`：主线程 + 1 stderr pump（`:448-457`） | `stdout_lines` 全量列表（`:456`、`:463`） | 受 `MAX_JPEG_BYTES*2` 与进程生命周期约束 |
| 电脑 | 每个 `DeviceSession`：2 daemon 线程（stdout/stderr）（`vbot_teleop.py:68-69`） | `frame`（只留最新，`frame_cond`）、`log_tail` 只留 40 行（`:100`） | **有界** |
| 电脑 | `watchdog`（50 ms 周期，`:255-267`）、`battery_poller`（15 s 周期，`:619-631`） | — | — |
| 电脑 | `ThreadingHTTPServer` 每请求一线程（`:650`）+ 每客户端一条 MJPEG 长连接线程（`:491-513`） | `events` 只留 60 条（`:158`） | **有界** |
| 设备 | 单线程，无 executor | `read_one_topic` 的 `box`（只存首帧） | **有界** |
| 设备 | 单线程 | `op_tag_monitor`：`latest`/`counts`（`:290-291`） | **有界** |
| 设备 | 单线程 | `op_follow`：`states`/`ranges` 显式 `del [:-20]`（`:755-760`） | **有界** |
| 设备 | 单线程 | `_open_motion_streams` 的 `samples`/`reports`（`:637`、`:644`、`:652`、`:657`） | **无界**（一次性 op 无害） |
| 设备 | 单线程 | **`op_teleop` 的 `samples`（`:1327-1330`）** | **无界且在长驻会话中持续增长** |

〔推断〕`op_teleop` 的 `samples` 是本次发现最明确的内存风险：`/locomotion/status` 每 100 ms 一帧（`README.md:443`），每帧一个 `_status_snapshot` dict（8 个字段，含字符串）。按 10 帧/s 估算，1 小时约 3.6 万个 dict、数十 MB 量级（具体大小未实测），且 `latest = samples[-1]` 只用最后一条（`:1375`）。修复方式与其他 op 一致：改成 `del samples[:-1]` 或环形缓冲。同样的问题在 `op_step`（`:920`）存在但影响有限（秒级进程）。

### 4.4 节拍与背压（〔代码〕）

三处手写节拍，全部是"先算下一次时间，再 spin/sleep"，**没有补偿式追赶**：

| op | 节拍 | 落后时的行为 | 位置 |
| --- | --- | --- | --- |
| `op_stream` | `interval = 1/fps`，`fps` clamp 到 **[0.5, 5.0]**（"bridge 服务限速 5/s"） | `next_capture = now + interval`（不补帧） | `device/vbot_device_agent.py:1223-1225`、`:1264-1271` |
| `op_teleop` | `PERIOD = 0.05`（20 Hz） | `time.sleep(PERIOD)`（不累积） | `:1334`、`:1379-1388` |
| `op_tag_monitor` | `1/rate_hz`，rate 0.5–20 | `next_emit = now + interval`，注释明说不做补偿追赶 | `:406-414` |

背压策略 = **丢旧不排队**：相机慢就降 fps（最多到 0.5）、帧失败只 emit `frame_error`（不清空、不退出，`:1286-1290`）；速度控制宁可少发也不积压（每拍只发当前设定点，`:1362-1371`）。这与"实时控制优先于完整性"的取舍一致。

### 4.5 三层 deadman 归零（关键安全机制）

| 层 | 实现位置 | 阈值 | 触发条件 | 动作 | 失效场景（如果缺这层） |
| --- | --- | --- | --- | --- | --- |
| ① 设备代理 | `device/vbot_device_agent.py:1361-1362`（`DEADMAN = 0.2`，`:1333`） | 0.2 s | `(now - last_rx) > DEADMAN or last_rx == 0.0` | 本拍发零 Twist，但**继续**发布（保持 lease） | 服务端进程崩了/网络断：设备会一直按最后设定点跑 |
| ② 服务端（遥控器） | `vbot_teleop.py:255-267`（watchdog，50 ms 周期） | 0.25 s | `armed and (now - last_vel_ts) > 0.25` | `send_stop(disarm=True)` + 自动锁定 + 事件提示 | 用户松开键但浏览器没发零（JS 卡死/标签页挂起）：设备仍在跑 |
| ③ bridge（QoS lease） | `device/vbot_device_agent.py:1320-1325`（`liveliness_lease_duration=200ms`；bridge 侧 250 ms 归零见 `vbot_teleop.py:16`、`:23`） | 250 ms | 发布者未在 lease 内 `assert_liveliness` | bridge 判定发布者失联并归零 | 设备代理进程被杀（无 finally）：最后一条 Twist 会一直生效 |

配套实现细节：

- 设备侧在**每一拍**都 `pub.assert_liveliness()`（`device/vbot_device_agent.py:1371`，注释："MANUAL_BY_TOPIC 需在 lease 内显式断言"）——注意 `liveliness_lease_duration=200ms` 比 bridge 的 250 ms 更短，是给自己留余量。
- 服务端 watchdog 是**独立于 HTTP 请求**的线程，所以浏览器异常不发请求也能兜底；它同时检测"会话死亡 → 自动锁定"（`vbot_teleop.py:264-267`）。
- 浏览器侧：`blur` / `visibilitychange` / 空格 三条路径都 `keys.clear() + POST /stop + 锁定`（`vbot_teleop.py:426-428`、`:419`）。
- 时序（〔推断〕）：即使三层同时失效，最坏情况也受②的 0.25 s + ①的 0.2 s 约束，但**前提是进程还活着**；进程被 `kill -9` 时只有一层（③）有效。这就是"三层不能减成两层"的理由。

### 4.6 single-writer 占用与释放（〔实测〕+〔代码〕）

- 事实（〔实测〕`README.md:278-279`）：`/get_jpeg_images` 的 **single-writer 占用按会话持有**；图传开着时另开一次性 `photo` 会返回 `status=5 REJECTED`。
- 代码里两处规避：
  1. 遥控器截图不复用一次性 photo，而是给图传会话发 `{"t":"snap"}`，由**同一会话**自己拍高分辨率帧（`vbot_teleop.py:598-616`，注释 `:600-601`；设备侧 `device/vbot_device_agent.py:1249-1252`、`:1280-1285` 先 `snap_begin` 再 JPEG 再 `snap_done`）。
  2. 一次性 `photo` 只在没有图传会话时使用（`vbot_demo.py:662-714`），并且命令一结束进程即退出。
- 释放机制（〔推断〕）：代码里**没有显式 unlock/释放接口**，占用生命周期与 DDS 客户端会话绑定——`node.destroy_client(client)` + `node.destroy_node()` + `rclpy.shutdown()` + 进程 `os._exit`（`device/vbot_device_agent.py:1290-1294`、`:1486`）。这意味着"代理进程被 kill -9 后占用是否立即释放"取决于 bridge 的会话超时，**未验证**，属于必须在 vbotkit 里做实验的点。
- 由此推导的约束（〔推断〕）：任何"并发拍两张"的设计必然失败；正确形态是**相机资源单例 + 请求排队**，这正是 vbotkit 需要补的能力，而不是在调用方各自规避。

### 4.7 错误分类枚举

**电脑侧**：`DemoError(stage, message, hint)`（`vbot_demo.py:68-82`），`STAGE_LABEL` 共 10 项（`:54-65`）：

| stage | 标签 | 典型来源 | 可重试性（〔推断〕） |
| --- | --- | --- | --- |
| `ssh` | SSH 连接/认证 | 建连失败、认证拒绝、主机密钥变化、**本地超时** | 认证/网络问题修好后可重试 |
| `device_env` | 设备环境 | `VBOT_ENV_FAIL`、rclpy 导入/初始化失败、未知退出码 | 需先修环境，不要重试 |
| `camera` | 相机响应 | 服务未发现/超时、`status != 0` | 查通道后重试；`REJECTED` 属资源冲突 |
| `transport` | 照片传输 | 标记缺失、Base64 非法、长度/SHA256 不符、JPEG 结构损坏 | 可重试 |
| `save` | 本地保存 | 目录/权限/磁盘 | 修路径后重试 |
| `battery` | 电量读取 | 无样本、字段缺失/NaN/超范围 | 可重试 |
| `tag` | UWB 标签读取 | 无样本、非有限值、时间戳未推进 | 可重试 |
| `speak` | 语音播报 | `success=false` / 超时 | 可重试（服务受理≠播完） |
| `motion` | 运动控制 | 缺 `--confirm-motion`、姿态前置、`SAFETY_REJECTED`、终态失败、超时 | **不自动重试**（结果未知） |
| `protocol` | 设备输出协议 | stdout 未标记内容 | 需修设备侧输出 |

**设备侧**：`AgentError(stage, message, hint)`（`device/vbot_device_agent.py:41-49`），stage 集合基本对应 `motion`/`camera`/`battery`/`tag`/`speak`/`device_env`；未捕获异常按 op 兜底映射（`:1472-1480`）：

```python
stage = {"photo": "camera", "battery": "battery", "tag_monitor": "tag",
         "speak": "speak", "follow": "motion", "step": "motion"}.get(op, "device_env")
```

- 失败传播链有两处**优先级设计**（很重要）：`run_on_device` 先判 `rc != 0 and not has_stdout` 才做 ssh 归类（`vbot_demo.py:508-510`），再**优先采用设备结构化 stage**（`:512-518`），最后才看 `rc != 0`（`:519-520`）。目的是不让"相机失败"被误报成"设备环境失败"（注释 `:511-512`）。
- 设备侧 `emit_error` 同时往 stderr 写一行 `[device-agent] stage message`（`:60-63`），保证 `--verbose` 与 stderr 尾部摘录都能看到原因。

---

## 5. 安全门

### 5.1 安全门总表（〔代码〕+〔实测〕）

| # | 门 | 实现位置 | 前置条件 | 违反时行为 | 实机证据 |
| --- | --- | --- | --- | --- | --- |
| G1 | 运动确认 | `vbot_demo.py:955-998`（`cmd_motion`）、`:843-905`（`cmd_follow`）、`:908-934`（`cmd_step`）、`:1001-1020`（`cmd_wake`） | `--confirm-motion` | `DemoError("motion")`，**不发起 SSH** | 测试 `tests/test_vbot_demo.py:721-769` 用 spy 证明零 SSH |
| G2 | 姿态前置（设备侧） | `_await_live_status(..., require_idle=True)`（`device/vbot_device_agent.py:667-688`） | `motion==0` 且 `posture∈{1,2}` | `motion` 阶段："先现场查明状态；不要在此状态下站起或趴下" | — |
| G3 | 状态流新鲜 | 同上，要求 `header_ns` ≥2 个不同值 | 流在推进 | `motion`："状态流不新鲜，拒绝发送运动请求" | 〔实测〕8 s 内 81 个不同值（`README.md:443`） |
| G4 | ARM + STANDING（服务端） | `vbot_teleop.py:241-253` | `posture_name == "STANDING"` 且非 `action_busy` 且会话存活 | 返回 `ok=false`，前端 alert | — |
| G5 | 图传/photo 互斥 | `vbot_teleop.py:598-616`；`device/vbot_device_agent.py:1249-1252` | 有图传会话时改用 `snap` | 一次性 photo 会 `status=5 REJECTED` | 〔实测〕`README.md:278-279` |
| G6 | RCP 串行 | `device/vbot_device_agent.py:1428-1431`（`not handle.accepted` → "可能 GOAL_BUSY"）；服务端 `action_busy` 单飞（`vbot_teleop.py:560/575`、`:582/596`） | 无并发 goal | 报 `motion` 并提示"等当前任务终态后再提交；不要并发提交" | 〔实测〕`README.md:281`"RCP 同时只允许一个 goal" |
| G7 | 动作期间强制归零并锁定 | `vbot_teleop.py:560`、`:582`（`send_stop(disarm=True)`） | 每次动作前 | 自动锁定，动作完再解锁 | — |
| G8 | 双端限幅 | 浏览器 `vbot_teleop.py:404-407`（×0.5 / ×1.0，Shift ×0.3）；设备 `device/vbot_device_agent.py:1350-1352`（`max/min`） | — | 超限被 clamp | `AGENTS.md:233-235` |
| G9 | 零速度收尾 | 设备 step 连发 **8** 次零 Twist（`device/vbot_device_agent.py:946-954`）；teleop **6** 次（`:1380-1388`）；服务端 `send_stop`（`vbot_teleop.py:231-239`） | 正常退出/异常退出 | `zero_sent: True` 上报 | — |
| G10 | 仅本机监听 | `vbot_teleop.py:650`（`ThreadingHTTPServer(("127.0.0.1", port))`） | — | 外部不可达 | — |
| G11 | 会话死亡即锁定 | `vbot_teleop.py:264-267` | teleop 会话 `alive=False` | 自动 `send_stop(disarm=True)` | — |
| G12 | 未知姿态拒绝 | `device/vbot_device_agent.py:928-930`（step 要求 `posture==1`） | STANDING | `motion`："先确认站立稳定" | — |

### 5.2 三个值得注意的安全设计细节

1. **"受理 ≠ 完成"被写进每一层**：`op_stand` 在服务受理后**继续**等 `req_id` 匹配的 EXECUTE 终态（`:997-1016`），再观察连续 3 个 `posture==1 && motion==0 && current_action=="RL_TROT"` 样本（`:1023-1049`），并明确标注 `observation_only=True, completion=False, action_continues=True`——因为状态消息**没有 req_id**（`:1023` 注释）。
2. **低功耗是站起的硬前置**：`op_wake` 不满足于 `success=true`，还要在 10 s 内确认 `/sm/status` 的 `active_state_path_names` 不再含 `POWER_SAVING`（`:1160-1186`），否则抛"服务返回成功但状态机仍在 POWER_SAVING"（`:1183-1185`）。〔实测〕首次 stand 返回 `SAFETY_REJECTED`、查 `/sm/status` 发现 `POWER_SAVING`（`README.md:233-238`）；甚至 2026-11-30 非低功耗状态下（NORMAL/FUNCTION）首次 stand 也被 `SAFETY_REJECTED`，条件变化后单次重试成功（`README.md:454`）——**这条规则不是"低功耗才拒绝"那么窄**。
3. **`safe-stop` 不被前置状态挡住**：`op_lowlevel_action` 对 `mode=3`（safe-stop）只要求流新鲜，不要求 idle；`lie_down` 才要求 idle（`device/vbot_device_agent.py:1072-1075`，注释"safe-stop 是安全路径，不被要中断的状态挡住"）。

### 5.3 安全门的缺口（〔推断〕）

| 缺口 | 说明 | 影响 |
| --- | --- | --- |
| 无看门狗式"最后防线"脚本 | 三层 deadman 都依赖某个进程存活 | 设备侧网络完全断开且代理进程被杀时，只能靠 bridge lease（250 ms）兜底 |
| `lie-down` / `safe-stop` 未实机执行 | `README.md:464-466` | 停止路径的实际效果未验证 |
| 遥控器无 CSRF/Origin 校验 | 只靠绑定 127.0.0.1 | 〔推断〕跨站 `fetch` 带 `Content-Type: application/json` 会触发 CORS 预检，因此浏览器侧跨站伪造被"隐性"挡住；但本机其他进程可直接 `curl`。vbotkit 应显式校验，而不是依赖这条副作用 |
| `arm()` 状态只在内存 | `vbot_teleop.py:133-153` | 进程重启即回到锁定（偏安全），但不会给设备发零（设备靠自身 deadman） |
| 相机资源无排队 | §4.6 | 并发请求直接 `REJECTED`，没有队列/公平性 |

---

## 6. 现有测试策略

### 6.1 如何做到默认不接设备（〔代码〕〔验证〕）

**不是**假 SSH 二进制、**不是** PTY、**不是** Docker——而是**monkeypatch 掉 `ssh_command`**，让 `subprocess.Popen` 直接起一个本机 Python 脚本：

```python
V.ssh_command = lambda host, remote, allow_password=False: [sys.executable, script]
```
（`tests/test_vbot_demo.py:316-317`，另见 `:389-390`、`:417-429`、`:584-591`）

- 脚本由测试写入 `tempfile.mkdtemp()`，内容只有三行：`sys.stderr.write(...)`、`sys.stdout.write(<构造好的记录文本>)`、`sys.exit(rc)`（`:308-317`）。
- 好处：零外部依赖、跨平台、无需 sshd、无需设备、测试 4 秒跑完（〔验证〕`Ran 67 tests in 3.972s` → `OK`）。
- 代价：**完全绕过真实 ssh**。引号/转义、`BatchMode`、退出码 255 的细节、stderr 与 stdout 的竞态、argv 长度上限，都不在测试覆盖内。
- 唯一碰真实 shell 的测试是 `test_source_roundtrips_through_shell`（`:285-292`），但它只验证 `shlex.quote` + `bash -c` 的往返，而且**显式跳过**了设备环境块（"设备环境块在 Mac 上不存在，不在此执行"）。
- `TestMotionGates` 用另一种 spy：`V.ssh_command` 直接 `raise AssertionError("运动命令在未确认时不应发起 SSH")`，并断言 `self.calls == []`（`:721-747`）。这是"负面断言"的好范式。
- `TestDeviceAgentSource` 做**源码字符串断言**（`:710-718`），防止跟随生命周期回退到旧实现——这是一种"约束即测试"，但也很脆弱（改注释就可能误判）。

### 6.2 fixtures 与构造器

| 资产 | 位置 | 说明 |
| --- | --- | --- |
| `tests/fixtures/sample.jpeg` | 805595 字节 | 真实相机样张；〔验证〕`validate_jpeg` 解出 **1812×664**，零填充 0 |
| `make_records(...)` | `tests/test_vbot_demo.py:30-49` | 与设备侧一致的记录流工厂：可控 `status/width/height/sha/nbytes/extra_lines/omit_end/b64_corrupt` |
| `_fake_sequence(responses)` | `:413-429` | 按调用序号返回不同 `(stdout, stderr, rc)`，用于"先读电量再播报"的两跳流程 |
| `_monitor_records(position=True)` | `:599-619` | UWB 监控三段记录（started/sample/summary） |

### 6.3 已覆盖行为（〔代码〕+〔验证〕，10 个类 67 个用例）

| 类 | 用例数 | 覆盖内容 |
| --- | --- | --- |
| `TestJpegValidation` | 8 | 有效 fixture、零填充 1/7/64/4096、非零尾部垃圾、截断、空、坏 SOI、全零（`:52-97`） |
| `TestTransport` | 10 | 往返、带填充往返、SHA256 不符、长度不符、缺 END、非 Base64、未标记 stdout→protocol、meta/error 记录、双 JPEG（`:100-165`） |
| `TestSave` | 5 | 北京时间命名（含跨日）、同名 `_1/_2` 序号、已有文件不覆盖、`save` 阶段（`:168-219`） |
| `TestBatteryParsing` | 9 | 合法/四舍五入同源/缺字段/None/NaN/超范围/非数值/**0 合法**/中文数字（`:222-266`） |
| `TestRemoteCommand` | 3 | 无 `set -u`、含 `python3 -c`、含 domain/localhost、环境块在 python 之前；参数 shell 引号；`python3 -c` 往返（`:269-292`） |
| `TestEndToEndWithFakeDevice` | 10 | photo 全链路落盘、camera/transport/battery/speak 阶段、ssh 认证失败提示 ssh-copy-id、`VBOT_ENV_FAIL`→device_env、日志不污染照片、**META 流式回调**（`:295-396`） |
| `TestCommandsWithFakeDevice` | 13 | 用户真实路径 `cmd_photo`/`cmd_battery`：绝对路径打印、零填充剥离、status≠0、响应≠解码尺寸、请求≠响应尺寸允许、save 阶段、电量单次调用、播报同源、读失败绝不播报（`:399-566`） |
| `TestTagMonitorAndFollow` | 6 | 人类可读+JSON Lines、缺失位置为 null、0% 合法、follow ON/OFF 参数、"受理≠生效"（`:569-704`） |
| `TestDeviceAgentSource` | 1 | 源码防回退断言（`:707-718`） |
| `TestMotionGates` | 4 | 确认门零 SSH、main 返回 1、step 越界先拒绝、follow off 拒绝 pre-check（`:721-769`） |

〔验证〕`cd vbot-quickstart && python3 -m unittest discover -s tests -v` → `Ran 67 tests in 3.972s` → `OK`。无网络、无设备、无仓库写入（仅 `tempfile` 与 `__pycache__`）。

> 文档漂移：`README.md:364` 写 67（与实测一致），但 `README.md:475` 与 `:555` 仍写"57 个"。属于过时数字，vbotkit 文档应避免重复计数。

### 6.4 明显缺口（〔推断〕）

| 缺口 | 后果 | 建议（给 vbotkit） |
| --- | --- | --- |
| `vbot_teleop.py` **零测试** | 整条交互链路（HTTP、ARM、deadman、MJPEG、snap）无回归保护 | 至少覆盖 `TeleopState` 状态机（arm/send_vel/watchdog/snapshot）与 `Handler` 路由，用 fake `DeviceSession` |
| 设备代理**从未真实执行** | 1490 行设备代码只被源码字符串断言"测过" | 需要一个不 import rclpy 的协议层单测：把 `emit_jpeg`/`emit_meta`/`_stdin_command` 抽成可导入模块 |
| 真实 ssh 行为零覆盖 | 引号、BatchMode、退出码 255、stderr 竞态 | 加一个可选的"本机 sshd 集成测试"（标 skip 除非环境变量开启） |
| argv 长度边界零覆盖 | 代理增长会静默撞 128 KiB | 把"源码大小 < N"做成构建期/测试期断言（§7.2-2） |
| deadman 时序零覆盖 | 三层阈值改动无保护 | 对 `stale` 判定做纯函数化（把 `now`/`last_rx` 抽参数）后单测 |
| 并发/线程安全零覆盖 | `DeviceSession.alive` 与 `send` 有竞态（§7.3-14） | 需要真实并发测试或改造成队列 + 单写线程 |
| 超时/124 语义零覆盖 | 无法区分"网络断"与"设备慢" | §1.7 |
| 无 RCP/动作测试 | `op_rcp_preset` 的 GOAL_BUSY 分支无保护 | 用 fake ActionClient |

---

## 7. 对 vbotkit 的建议

### 7.1 应原样复用（可直接搬，附位置）

| # | 资产 | 位置 | 为什么原样保留 |
| --- | --- | --- | --- |
| R1 | `DEVICE_ENV_BLOCK` 整个块（含 `>&2`、`exit 90`、行顺序） | `vbot_demo.py:351-359` | 三条实测教训（`set +u`、stderr 改道、退出码）都在里面；顺序与 overlay 依赖关系不能改 |
| R2 | `build_remote_command` 的**结构**（`set +u` + 环境块 + 排序 export + `exec python3 -c`） | `vbot_demo.py:362-385` | 参数排序 → 稳定可 diff；`exec` → 让进程直接替换为 python，信号直达 |
| R3 | `ssh_command` 的参数集（`ConnectTimeout`/`StrictHostKeyChecking=yes`/`ServerAlive*`/`BatchMode`） | `vbot_demo.py:396-416` | 每个参数都对应一个具体失效模式 |
| R4 | 协议 fd 保护三行（`dup` → `dup2(2,1)` → `sys.stdout = sys.stderr`）+ `os._exit` | `device/vbot_device_agent.py:32-38`、`:1486` | 顺序不可换；`os._exit` 防析构期污染 |
| R5 | 记录格式与 76 列 Base64 | `device/vbot_device_agent.py:87-98`、`vbot_demo.py:47-50` | 已被实机验证（含零填充 1 字节） |
| R6 | `RecordParser` 状态机 + 四层校验顺序 | `vbot_demo.py:202-303` | 错误阶段划分与测试一一对应（10 个 transport 用例） |
| R7 | `validate_jpeg` 全函数 | `vbot_demo.py:113-195` | 纯函数、无依赖、13 个 SOF 变体、允许零填充拒绝垃圾——直接作为 vbotkit 的图像校验器 |
| R8 | `save_photo` 的 `O_EXCL` + 序号 + 失败清理 | `vbot_demo.py:564-603` | "绝不覆盖已有照片"是硬契约，`O_EXCL` 是唯一正确做法 |
| R9 | `parse_soc` 的数值门槛（0 合法、NaN/Inf/超范围拒绝、显示与播报同源） | `vbot_demo.py:626-644` | 直接对应"0% 是合法值"的契约 |
| R10 | `DemoError(stage, message, hint)` + `STAGE_LABEL` 10 类 | `vbot_demo.py:54-82` | 阶段化错误是全部诊断能力的基础 |
| R11 | 三层 deadman 的**阈值与归属** | `device/vbot_device_agent.py:1333`、`:1361-1362`；`vbot_teleop.py:260`；`device/vbot_device_agent.py:1320-1325` | 三个数是实机/契约值，不是可调参 |
| R12 | "完成度分层"字段（`completion` / `observation_only` / `action_continues` / `zero_sent`） | `device/vbot_device_agent.py:953`、`:1011`、`:835`、`:1042-1043` | 防止把"受理"当"完成"的唯一机器可读手段 |
| R13 | "订阅先于请求"的时序约定 | `device/vbot_device_agent.py:632`（docstring）、`:776-805` | 否则无法区分保留快照与实时更新 |
| R14 | `_await_live_status` 的"≥2 个不同 header"判活法 | `device/vbot_device_agent.py:667-688` | 比"收到一帧"严谨，且不依赖不存在的 `heartbeat_seq`（`README.md:240-243`） |
| R15 | `--confirm-motion` 门 + "零 SSH"负面测试范式 | `vbot_demo.py:955-998`；`tests/test_vbot_demo.py:721-747` | 门必须在**发起任何 IO 之前** |

### 7.2 应重构（附理由）

| # | 位置 | 问题 | 建议 |
| --- | --- | --- | --- |
| S1 | `vbot_demo.py`（1209 行单文件） | CLI 解析、ssh 传输、记录解析、JPEG 校验、照片/电量/跟随/运动 6 类业务全混一起；`vbot_teleop.py:39` 已经 `import vbot_demo as V` —— 这是事实上的"库"用法，但没有库的边界 | 拆成 `vbotkit/record.py`（RecordParser+RecordStream）、`vbotkit/jpeg.py`（strip/validate）、`vbotkit/transport.py`（build_remote_command/ssh_command/run_on_device）、`vbotkit/device/camera.py` 等；CLI 只做参数映射 |
| S2 | 源码内联传输（`vbot_demo.py:362-385`） | 每次 70 KB + 128 KiB argv 上限 + 无版本协商（无法知道设备上跑的是哪个版本的代理） | 二选一：(a) `exec` 前把源码写到设备 **临时文件**（`/dev/shm` 之类）+ 内容 SHA256 头校验 + `trap` 清理；(b) 常驻 daemon + 版本握手（更彻底，见 §8-1）。若坚持 argv，则在构建期断言 `len(remote_command) < 64 KiB` |
| S3 | `run_on_device` 的超时异常（`vbot_demo.py:503-504`） | 本地超时被归类为 `ssh` 阶段、退出码 1，与网络故障不可区分 | 新增 `stage="timeout"`，退出码 **124**；同时在 stderr 明确"结果未知，先查状态" |
| S4 | `device/vbot_device_agent.py:1327-1330`（teleop `samples`） | 长驻会话内存无界增长（§4.3） | 改环形缓冲或 `del samples[:-1]`；并加"缓冲条目数"到 `phase="status"` meta 便于观测 |
| S5 | `device/vbot_device_agent.py:297`、`:313`、`:339`（回调内 `raise AgentError`） | 〔推断〕rclpy 执行器把回调异常转成错误日志后继续/终止，不保证传播到主线程；这会让"非有限数值/无时间戳"这类失败静默化 | 回调只记录 `error` 状态 + 时间戳，主循环检查后抛；或统一改 `read_one_topic` 式的一次性读取 |
| S6 | 超时 magic number 散落（60/70/40/25/30/12/8/10/5/15） | 无法统一推理"最坏耗时" | 引入 `TimeoutPolicy`（连接/服务/动作/采样/总预算），并让 CLI 只暴露总预算 |
| S7 | `vbot_teleop.py:619-631`（battery_poller） | 每 15 s 起一条**新** ssh：重传 70 KB + 重跑环境块 + 新建 rclpy 节点；〔推断〕单次约 1–3 s、反复启动 ROS 进程 | 复用常驻会话（新增 `{"t":"battery"}` 或让 teleop 会话周期上报电量） |
| S8 | `vbot_teleop.py:305-462`（157 行 HTML/CSS/JS 内嵌在 .py） | 无法 lint/格式化，diff 噪声大 | 移到 `web/index.html`，用 `importlib.resources` 读取 |
| S9 | `vbot_teleop.py:104-114` + `:56`（`alive` 标志） | `send()` 在 `alive` 检查与写 stdin 之间有竞态：读线程可能刚把 `alive=False`，写线程已通过检查 | 用 `threading.Lock` 同时保护状态与写操作，或用队列 + 单写线程 |
| S10 | `vbot_teleop.py:546-549`（`/reconnect`） | 会话死亡后只能人工点按钮；无退避重连、无"重连期间必须保持锁定"的明确断言 | supervisor：指数退避重连、重连成功前强制 `armed=False`、每次重连发零 |
| S11 | `vbot_demo.py:1184-1209`（`main`） | 业务函数 `cmd_*` 直接 `print()` 到 stdout，无法被库调用方捕获 | 让 `cmd_*` 返回数据对象，由 CLI 层渲染 |
| S12 | 设备侧 op 注册表 `OPS`（`device/vbot_device_agent.py:1451-1456`） | 15 个 op 全在一个 1490 行文件里，新增能力继续膨胀，直接撞 argv 上限（S2） | 拆多文件 + 设备侧"按 op 加载"，或转 daemon 后按需 import |

### 7.3 已知坑清单（每条附证据）

| # | 坑 | 证据 | 规避方式（已实现/建议） |
| --- | --- | --- | --- |
| P1 | `set -u` 会让 `source setup.bash` 直接失败 | `README.md:533-534`、`vbot_demo.py:381` | 远程命令首行 `set +u` |
| P2 | 代理不能经 stdin 送入（sshpass 抢 stdin） | `README.md:535-537`（1/8 vs 0/8）、`vbot_demo.py:369-375` | 走 argv；一次性会话 `stdin=DEVNULL` |
| P3 | 非交互 SSH 不读 `.bashrc` | `README.md:539` | 每次显式前置环境块 |
| P4 | 电脑不是 DDS 可达的 ROS 节点 | `README.md:541-542`、`vbot_demo.py:357` | 所有 ROS 调用在设备侧 |
| P5 | 每次调用传 70 KB 源码 + 两次 `source` | 〔验证〕70836 字节；`vbot_demo.py:351-359` | 常驻会话；或改临时文件/daemon |
| P6 | 相机 single-writer 按会话持有，并发直接 `REJECTED` | `README.md:278-279`、`vbot_teleop.py:600-601` | 会话内 `snap`；vbotkit 需要相机单例 |
| P7 | `LocomotionStatus` 无 `heartbeat_seq`，`stamp_ns` 恒定 | `README.md:240-243`、`device/vbot_device_agent.py:609-613` | 用 `header.stamp` 推进判活（§4.2） |
| P8 | 低功耗下 stand → `SAFETY_REJECTED`；**非低功耗也会** | `README.md:233-238`、`:454` | 先 `wake` 并核对 `/sm/status`；失败只允许"条件变化后单次重试" |
| P9 | JPEG 真的会出现 EOI 后零填充（实测 1 字节） | `README.md:450` | `strip_eoi_padding` + 只剥 0x00 |
| P10 | 请求尺寸 ≠ 响应尺寸是正常的（通道选择） | `README.md:141-144`、`vbot_demo.py:693-696` | 只比对"响应 vs 解码" |
| P11 | `/vel_cmd` 需要 `MANUAL_BY_TOPIC` + `assert_liveliness` | `device/vbot_device_agent.py:1320-1325`、`:1371` | 分别定义 sub/pub QoS |
| P12 | RCP 同时一个 goal（`GOAL_BUSY`） | `device/vbot_device_agent.py:1428-1431`、`README.md:281` | 串行 + 服务端 `action_busy` |
| P13 | 服务 `success=true` 只代表受理 | `device/vbot_device_agent.py:988-990`、`:1179-1185` | 三层完成度字段（R12） |
| P14 | macOS 没有 `timeout` 命令 | 〔验证〕`bash: timeout: command not found` | 不要在任何脚本里依赖 `timeout`；用 Python 侧 deadline |
| P15 | 对象释放依赖进程退出（无显式 unlock） | `device/vbot_device_agent.py:1290-1294`、`:1486` | 见 §4.6，需实测 kill -9 后的占用回收时间 |
| P16 | `test_vbot_demo.py` 用 monkeypatch，不覆盖真实 ssh | `tests/test_vbot_demo.py:316-317` | 见 §6.4 |

### 7.4 与已落地的 `packages/vbotkit` 对照（〔验证〕本次读其源码）

`packages/vbotkit` 已不是空白起点：`src/vbotkit/` + `tests/` 共 3619 行，且 `src/vbotkit/transport.py:26-29` 的注释直接声明"与 vbot-quickstart/vbot_demo.py::DEVICE_ENV_BLOCK 保持一致"。因此这里不再给一套并行目录，只做"quickstart 约定 → vbotkit 落点 → 缺口"三列对照（行号均指 `packages/vbotkit/src/vbotkit/` 下文件）。

| quickstart 约定 | vbotkit 落点 | 状态 |
| --- | --- | --- |
| `DEVICE_ENV_BLOCK`（R1，`vbot_demo.py:351-359`） | `transport.py:30` 起的环境块，说明注释在 `:26-29` | **已对齐**：两份文本必须逐字一致，建议加一条"两处相等"的测试，否则最容易悄悄漂移 |
| `set +u` + argv 传代理（R2/P1/P2） | `transport.py:42` `AGENT_LOADER_SOURCE`（zip→zlib→base64→zipimport）、`transport.py:60` `MAX_ARG_CHARS = 100_000`、`bundle.py:9`"切成若干 ≤100 KB 的 argv 分片" | **已解决且优于 quickstart**：分片绕过 128 KiB `MAX_ARG_STRLEN`，§7.2-S2 的长度上限问题在 vbotkit 侧不存在；代价是设备侧要解包到临时目录（`transport.py:46-47` `tempfile.mkdtemp` + `shutil.rmtree`），即 §8-3 的"设备写盘"已被 vbotkit 事实上决定 |
| ssh 参数（R3，`vbot_demo.py:397-416`） | `transport.py:260` `ssh_argv()`；`transport.py:272` 注释"`VBOT_SSH_PASSWORD` + `sshpass` 仅作为显式后备，密码不进 argv" | **需核对**：`BatchMode`/`ConnectTimeout`/`ServerAlive*`/主机密钥校验是否逐项保留 |
| 协议 fd 保护（R4，`device/vbot_device_agent.py:35-38`） | `device/runtime.py:81-86`（flush → `os.dup(1)` → `os.dup2(2,1)` → `sys.stdout = sys.stderr`） | **已对齐**：顺序与 quickstart 一致，且多了一次显式 flush |
| 错误阶段枚举（R10，`vbot_demo.py:54-65`） | `errors.py:17-30` `Stage`（12 值）、`errors.py:33-64` `Code`（28 值）、`errors.py:67-90` `EXIT_CODES` | **已升级**：比 `STAGE_LABEL` 的 10 类更细，并带 `retryable` 标志 |
| 超时 → 124（S3） | `errors.py:78-79`（`Code.AGENT_TIMEOUT`/`SERVICE_TIMEOUT` → 124）；`session.py` 头注释"超时表示**结果未知**" | **已决策**：quickstart 侧仍是 stage=ssh/退出码 1（§1.7），两边不一致；迁移时须明确以哪边为准 |
| 完成度分层（R12，`device/vbot_device_agent.py:835/953/1011/1042-1043`） | 协议帧（`protocol.py`）无对应字段；`session.py` 只有文字约定 | **缺口**：`observation_only`/`action_continues`/`commanded_only` 未进帧，等于丢掉最防"把受理当完成"的机器可读手段 |
| 三层 deadman（R11） | `capabilities.py:96` 摘要写"速度流控制（20Hz + deadman）"；README 状态表标"设备端真实 ROS 能力 待接线" | **缺口**：0.2/0.25/250 ms 三层均无实现、无测试——这是 quickstart 里唯一有实机证据的安全机制 |
| JPEG 记录校验（R6/R7） | `protocol.py:63` `MAX_FRAME_BYTES = 8 * 1024 * 1024`、`protocol.py:8`"二进制一律 base64" | **缺口**：无 SHA256、无 BEGIN/END 标记、无 JPEG 结构校验；`vbot_demo.py:202-303` 的 `RecordParser` 与 `vbot_demo.py:113-195` 的 `validate_jpeg` 都未移植 |
| 相机 single-writer（P6） | `capabilities.py:83` `camera.photo` 摘要注明"single-writer，与图传互斥" | **只有文档化**：无单例/排队实现，`status=5 REJECTED` 仍会原样冒到调用方 |
| 测试隔离（§6.1） | `tests/support.py` 192 行；`transport.py:1-8` 设计"ssh 只是 argv 不同的子进程，离线测试可换成 `python3 -m vbotkit.device.agent`" | **已升级**：比 quickstart 的 monkeypatch 更接近真实代码路径（同一条 `ProcessTransport`） |
| 授权/安全门 G1（`vbot_demo.py:955-998`） | `session.py` 头注释 + README 授权模型（L1 默认 / L2 `--allow-write` / L3 `--confirm-motion`）、退出码 10/11 | **已升级**：按级别细分，比单一 `--confirm-motion` 精确 |
| 限幅与零收尾（G8/G9） | 无 | **缺口**：`device/vbot_device_agent.py:1350-1352`（双端限幅）、`:947-954`（8× 零）、`:1380-1388`（退出零）都未进 vbotkit |

**结论**：vbotkit 已吸收 quickstart 的 4 个硬约定（环境块、argv 传输、协议 fd、错误分层），并把 124 与"结果未知"写进契约；但**运动安全实现（deadman/限幅/零收尾）、相机资源模型、二进制完整性校验**三块仍是空的——恰好是 quickstart 里唯一有实机证据的部分。建议下一步不是重写这三块，而是把 `vbot_demo.py:113-303`、`device/vbot_device_agent.py:1298-1391`、`vbot_teleop.py:231-267` 当作参考实现逐条对照移植，并同时补 §6.4 列出的测试缺口。

---

## 8. 需主代理决策的开放问题

> 按"vbotkit 是否已经决定"分两类：已落地的只留"是否固化/是否反向修 quickstart"，其余才是真正待拍板的问题。

**A. `packages/vbotkit` 已事实上决定（需主代理确认是否固化）**

1. **部署模型 = 设备侧常驻 Agent + 分片载荷**〔已决策，证据 `transport.py:42-60`、`bundle.py:9`〕：不是 quickstart 的"每次一条 70 KB 源码"，而是"loader 分片 + 临时目录解包 + `vbotkit.device.agent` 常驻 + JSONL 协议"。副作用是设备必须有可写临时目录（`transport.py:46-47`），与 quickstart"不落文件"（`vbot_demo.py:365`）相反——需确认 `/tmp` 策略、清理与失败残留。
2. **超时 = 124 + "结果未知"**〔已决策，`errors.py:78-79`〕：契约层已定。**仍开放的是** quickstart 是否跟进（现为 stage=ssh、退出码 1，`vbot_demo.py:503-504`），还是冻结现状、只在新代码生效。
3. **双端 SDK**〔已决策〕：`packages/vbotkit` 同时含电脑侧（`transport.py`/`session.py`）与设备侧（`device/runtime.py`），README 明写"电脑端 SDK + 命令行 + 设备端常驻 Agent"。因此 S7（电量轮询）与 P6（相机单例）应按双端设计，而非纯电脑端封装。
4. **Python 下限 3.9+**〔已决策，`packages/vbotkit/README.md` 安装节"可选，需要 Python 3.9+"〕：设备实测 3.10.12（`vbot-quickstart/README.md:430`），源码用 `.format()` 且 `from __future__ import annotations`，3.9 可跑（〔推断〕未实测）。

**B. 仍开放，需主代理拍板**

5. **二进制完整性校验是否进 vbotkit 协议**：现 `protocol.py` 只有长度（`MAX_FRAME_BYTES`）+ base64，没有 SHA256/JPEG 结构校验；quickstart 有四层（`vbot_demo.py:277-303`）。是把 `validate_jpeg` 原样搬过去，还是认为"JSONL+长度足够"？这决定 `camera.photo`/`camera.stream` 接线后的失败分类。
6. **完成度语义是否进协议帧**：`observation_only`/`action_continues`/`commanded_only` 目前只存在于 quickstart 的 META 记录（`device/vbot_device_agent.py:835/953/1011/1042-1043`）。若 vbotkit 只回 `ok:true`，上层会把"服务受理"显示成"动作完成"。建议至少给 `motion.stand`/`rcp.run` 响应加 `completion` 字段。
7. **三层 deadman 的归属与位置**：设备侧 0.2 s 归零与 bridge 250 ms lease 必须各写一份（`device/vbot_device_agent.py:1333`、`:1361-1362`、`:1320-1325`）。是否把"能力实现必须带 deadman"做成 vbotkit 的框架约束（注册能力时强制声明 deadman 参数）？
8. **相机资源模型**：vbotkit 是否实现"相机单例 + 请求队列"（把 `REJECTED` 降级为内部排队），还是继续让每个能力各自规避（quickstart 现状）？
9. **测试投入**：是否补"真实 sshd 集成测试 + 帧/记录黄金样本"？quickstart 67 个测试全部绕过 ssh（§6.1）；vbotkit 用 `ProcessTransport` 已能覆盖更多真实路径，但仍无真实 ssh 主路径与并发测试（§6.4、S9/S10）。
10. **`SAFETY_REJECTED` 重试策略**：现为"条件变化后单次重试"（`vbot-quickstart/README.md:454`），条件是人工判断。是否机器可判定（读 `/sm/status` + 充电状态 + 电量）？

---

## 附录 A：关键行号索引

**电脑端 `vbot-quickstart/vbot_demo.py`**

| 主题 | 行号 |
| --- | --- |
| 记录标记常量 / 32 MB 上限 | `47-52` |
| 阶段枚举 `STAGE_LABEL` | `54-65` |
| `DemoError` / `log` | `68-82`、`85-88` |
| JPEG 校验 | `92-110`（常量+剥填充）、`113-195`（validate） |
| 记录解析状态机 | `202-274`、`277-303` |
| `RecordStream` | `306-326` |
| `DEVICE_ENV_BLOCK` | `351-359` |
| `build_remote_command` | `362-385` |
| `ssh_command` | `388-416` |
| `run_on_device` | `419-521`（Popen `438-445`、stderr pump `448-457`、主循环 `459-467`、收尾 `485-495`、错误优先级 `508-520`） |
| `_raise_for_ssh_failure` | `524-555` |
| 保存与命名 | `559-603` |
| 电量解析 | `626-644` |
| `load_agent_source` | `651-659` |
| 业务命令 | photo `662-714`、battery `717-762`、tag-monitor `803-840`、follow `843-905`、step `908-934`、posture `937-952`、motion `955-998`、wake `1001-1020`、selftest `1023-1061`、doctor `1064-1071` |
| CLI / main | `1078-1181`、`1184-1209` |

**设备端 `vbot-quickstart/device/vbot_device_agent.py`**

| 主题 | 行号 |
| --- | --- |
| 协议 fd 保护 | `32-38` |
| 记录发射 | `51-98`（`emit_jpeg` `87-98`） |
| rclpy 封装 | `105-174`（init `105-118`、call_service `121-143`、read_one_topic `146-174`） |
| 相机 / 电量 | `181-226`、`229-254` |
| UWB 监控 | `257-435` |
| 语音 | `438-474` |
| doctor | `477-595` |
| 运动契约注释（含实机观测） | `598-614` |
| 姿态/执行器封装 | `616-688`（`_open_motion_streams` `631-658`、`_await_live_status` `667-688`） |
| 只读 posture / follow | `691-708`、`711-892`（activation_check `843-887`） |
| step（20 Hz + 8 次零指令） | `894-958` |
| stand（EXECUTE 终态 + 3 样本观察） | `961-1055` |
| lie_down / safe_stop | `1058-1125` |
| wake（服务后核对状态机） | `1128-1191` |
| stdin 控制解析 | `1194-1211` |
| stream（常驻图传 + snap） | `1214-1295` |
| teleop（常驻速度 + deadman） | `1298-1391` |
| RCP 预设 | `1395-1447` |
| op 注册表 / main / `os._exit` | `1451-1456`、`1459-1490` |

**遥控器 `vbot-quickstart/vbot_teleop.py`**：`DeviceSession 48-126`、`TeleopState 133-298`（`send_vel 220-229`、`send_stop 231-239`、`arm 241-253`、`watchdog 255-267`、`snapshot 269-298`）、HTML/JS `305-462`（键位 `401`、心跳 `456-458`）、`Handler 465-616`（`_run_photo 598-616`）、`battery_poller 619-631`、`main 634-663`。

**测试 `vbot-quickstart/tests/test_vbot_demo.py`**：`make_records 30-49`、假设备 `308-317`/`413-429`/`581-591`、`TestEndToEndWithFakeDevice 295-396`、`TestCommandsWithFakeDevice 399-566`、`TestDeviceAgentSource 707-718`、`TestMotionGates 721-769`。

## 附录 B：方法与限制

**做过的事**
- 逐行阅读 3 个源码文件 + 测试 + README（4694 行）。
- 〔验证〕运行 `python3 -m unittest discover -s tests -v` → `Ran 67 tests in 3.972s` / `OK`。
- 〔验证〕测量 `device/vbot_device_agent.py` 字节/字符数、`shlex.quote` 后长度、`build_remote_command` 完整命令长度、`DEVICE_ENV_BLOCK` 长度。
- 〔验证〕用 `validate_jpeg` 解析 `tests/fixtures/sample.jpeg` → 1812×664、零填充 0（间接由测试断言确认）。
- 〔验证〕全仓库检索 `124` 与 `timeout`，确认 `124` 在 quickstart 内零命中、macOS 无 `timeout` 命令。

**没做的事（因此没有证据的部分）**
- 未连接任何设备、未执行任何 L1–L3 操作（`AGENTS.md:32` 的定级要求）。
- 未运行 Bazel、未运行官方 SDK 路径。
- 未修改任何源码；唯一写入是本文档。
- 设备页大小（4 KB 假设）、rclpy 回调异常传播行为、single-writer 释放时机、常驻会话内存增长量级，均**未实测**，已在正文标〔推断〕。
- 所有"实机已核实"结论都引自 `README.md` 的历史记录，不代表当前设备状态；重新验证前不要当作当前事实。
