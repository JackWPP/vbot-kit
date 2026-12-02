# 协议契约：vbotkit JSONL proto v1

电脑端（host）与设备端（device）之间唯一的数据通道是 SSH 会话的 stdin/stdout。
**stdout 只承载本协议**（每帧一行 JSON + `\n`），stderr 用于诊断；二进制一律 base64。

唯一权威实现是 `src/vbotkit/protocol.py`，本文与之同步演进。

## 1. 公共字段

| 字段 | 类型 | 说明 |
| --- | --- | --- |
| `v` | int | 协议版本，当前 `1`；不匹配即 `UNSUPPORTED_PROTOCOL_VERSION` |
| `id` | str | 请求关联 ID（`r-N`）或流 ID（`s-N`），host 分配、连接内唯一 |
| `op` | str | 请求操作：`call` / `stream.start` / `stream.stop` / `cancel` / `ping` / `shutdown` |
| `event` | str | 设备主动帧：`stream` / `log` |
| `hello` | bool | 首帧标记 |
| `ok` | bool | 响应成功与否 |

单帧上限 `MAX_FRAME_BYTES = 8 MiB`，超限判协议错误，不截断。

## 2. 握手

设备启动后第一帧（也是唯一一次）：

```json
{"v":1,"hello":true,"proto":1,"agent":"vbotkit-agent/0.1.0",
 "device":{"hostname":"vbot","platform":"Linux ...","python":"3.10.12","pid":412,"rclpy":true},
 "caps":[{"name":"ping","level":"L0","implemented":true,"requires_rclpy":false,"kind":"call"}],
 "limits":{}}
```

host 校验：`hello` 为真、`proto` 等于 `PROTOCOL_VERSION`、`agent` 非空、`caps` 可解析。
握手超时默认 25s（设备环境 + ROS 类型加载）。

## 3. 调用（host → device → host）

请求：

```json
{"v":1,"id":"r-3","op":"call","cap":"battery.read","args":{},"timeout_ms":5000}
```

成功响应：

```json
{"v":1,"id":"r-3","ok":true,"result":{"soc_percent":87},
 "meta":{"elapsed_ms":42,"capability":"battery.read","access_level":"L1"}}
```

失败响应：

```json
{"v":1,"id":"r-3","ok":false,
 "error":{"code":"SERVICE_TIMEOUT","message":"...","stage":"service_call",
          "hint":"","retryable":true,"detail":{}}}
```

`error.code`/`stage` 取自 `vbotkit.errors`（`Code` 与 `Stage` 是唯一枚举源；新增错误码要同步 `README.md` 退出码表与 `EXIT_CODES`）。host 在 `result["_meta"]` 里补耗时、能力名、
访问级别；设备端不需要回填这些。

## 4. 流通道

开始（host）：

```json
{"v":1,"id":"r-4","op":"stream.start","cap":"stream.echo","args":{"interval_ms":100},"stream":"s-1","timeout_ms":5000}
```

设备回响应表示**接受**（此后该 `id` 不再使用）；不接受则回 `ok:false`。

数据帧（device → host）：

```json
{"v":1,"event":"stream","stream":"s-1","seq":7,"kind":"text",
 "data_b64":"ZWNobyA3","meta":{"index":7}}
```

- `seq` 从 1 单调递增；host 记录缺口（`Stream.stats()["gaps"]`），**不静默补齐**。
- `kind` 是能力自定义的事件名（`text`、`frame`、`detection`、`status`…）。
- 队列满时 host 丢最旧事件并计数（`dropped`），背压不反压设备。

停止（host）：

```json
{"v":1,"id":"r-5","op":"stream.stop","stream":"s-1"}
```

设备回响应后即停止该流；host 把流里剩余事件消费完后标记关闭。

## 5. 其他帧

| 帧 | 方向 | 说明 |
| --- | --- | --- |
| `{"op":"ping","id":"r-6","ts_ms":0}` | 双向 | 保活/测时延；对端回普通 `ok` 响应 |
| `{"op":"cancel","id":"r-3"}` | host → device | 尽力取消；取消不代表物理动作已停止 |
| `{"op":"shutdown","id":"r-7"}` | host → device | 优雅退出：停流、退出进程 |
| `{"event":"log","level":"info","message":"..."}` | device → host | 诊断日志，不参与请求关联 |

设备端读到 stdin EOF 等同 `shutdown`。

## 6. 生命周期

```text
host                                   device
  │── spawn ssh ──────────────────────────▶│
  │                                        │ 载入设备环境、装配能力
  │◀──────────────────── hello ────────────│
  │── call / stream.start ────────────────▶│
  │◀───────────────── response / stream ───│
  │── stream.stop ────────────────────────▶│
  │◀──────────────────── response ─────────│
  │── shutdown ───────────────────────────▶│
  │ 关闭 stdin，等待退出；必要时 terminate/kill
```

## 7. 限制与默认值

| 项 | 值 | 理由 |
| --- | --- | --- |
| 单帧上限 | 8 MiB | 低于 quickstart 照片记录上限；超限判错 |
| 并发流 | 8（设备端 `MAX_STREAMS`） | 设备资源有限 |
| 线程池 | 8（设备端 `MAX_WORKERS`） | 阻塞调用不占读线程 |
| 单参数长度 | 100000 字符 | Linux 单参数上限 128 KiB 的余量 |
| 远程命令总长 | < 120000 字符 | 多分片叠加仍安全 |
| 默认调用超时 | 5s | 只读能力；L3 慢能力显式放大到 60s |
| 默认握手超时 | 25s | 设备环境加载 |
| 流缓冲 | 64 帧 | 下层消费慢时丢旧帧并计数 |

## 8. 错误映射（host 侧）

| 场景 | code | stage | 可重试 |
| --- | --- | --- | --- |
| ssh 连不上 | `SSH_UNREACHABLE` | `ssh` | 修网络后 |
| 认证失败 | `SSH_AUTH_FAILED` | `ssh` | 否 |
| 主机密钥变化 | `SSH_HOSTKEY_MISMATCH` | `ssh` | 否（先核实身份） |
| setup.bash 失败 | `DEVICE_ENV_FAILED` | `device_env` | 否 |
| Agent 启动异常 | `AGENT_START_FAILED` | `agent_start` | 看 detail |
| 握手超时 | `HANDSHAKE_TIMEOUT` | `handshake` | 是 |
| 能力缺失/未授权 | `CAPABILITY_UNAVAILABLE` / `AUTHORIZATION_REQUIRED` | `capability` | 否 |
| 调用超时 | `AGENT_TIMEOUT` | `transport` | **结果未知，先查状态** |
| 服务拒绝/忙 | `SERVICE_REJECTED` / `SERVICE_BUSY` | `service_call` | 看 message |
| 设备掉线 | `AGENT_DISCONNECTED` | `transport` | 是 |

## 9. 兼容策略

- `v` 只增不减地演进；不兼容改动升 `v` 并在 hello 里拒绝。
- 两端都必须忽略未知 `op`/`event`，便于灰度。
- 能力名是契约（`capabilities.py`），改名视为破坏性变更。
