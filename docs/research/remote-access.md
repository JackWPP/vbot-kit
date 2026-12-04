# 远程接入：4G 物联网 + 跳板机的可行路径

> 状态：**2026-12-04 已在实机恢复并验证**——Tailscale 从设备已有安装拉起，tailnet 直连 SSH 打通，开机自启入口已写入（重启验证待做）。
> 脚本与操作步骤见 [tools/remote-access](../../tools/remote-access/README.md)，完整证据见 [验证记录](../verification/2026-12-04-remote-access.md)。

## 0. 2026-12-04 实机结果（最新）

| 项 | 结果 |
| --- | --- |
| 节点 | `vbot-bighead <TAILNET_IP>`，Mac 侧 `tailscale ping` 经 DERP(cn-bj) 52–64 ms |
| 直连 | Mac `ssh vbot@<TAILNET_IP>` 成功（userspace-networking 支持入站），**不再需要 ProxyJump** |
| 旧安装 | `/userdata/vbot/apps/tailscale/`（1.104.7）仍在，**并非被删**；只是重启后没启动 |
| 自启 | 新建 `/userdata/vbot/init.sh`，标记块调用已有 `apps/tailscale/start.sh`；重复执行只保留 1 个实例（flock 生效） |
| 设备 DNS | 设备上 `pkgs.tailscale.com` 解析失败，安装包需在电脑下载后用 `--from-file` 传入 |
| 4G | **服务白名单，任意 IP 的 TCP/UDP 都是数据黑洞**：百度 200；`<VPS_IP>` 的 443/80/26190 在 SYN 层"可连"、数据层全部读超时；UDP 直连同样零到达 → Tailscale、chisel、frp(QUIC) 在 4G 上均不可用（详见 1.5 第四、五次实验） |
| VPS 中转 | **chisel 反向隧道已落地**：狗 `127.0.0.1:22` → VPS `127.0.0.1:26191`，Mac 经 `ProxyJump` 直连，`vbot doctor/status` 通过（详见 1.7） |
| 待办 | 一次正常重启验证自启；4G 单网下 chisel 可用性（需现场授权） |

## 1. 历史现状（2026-12-04 早些时候，设备关机时）

| 检查 | 结果 |
| --- | --- |
| Tailscale 节点 `vbot-bighead`（<TAILNET_IP>） | 当时 offline，最后在线约 3 天前（12-01） |
| 店内局域网 <DEVICE_LAN_IP> | 当时 ping 不通、ARP `INCOMPLETE`、SSH `No route to host`（开机后同一地址恢复） |
| 店内跳板机 `<jump-host>` | 可用：`<jumpuser>@<JUMP_TAILNET_IP>`、Ubuntu 22.04、<JUMP_LAN_IP>、tailnet 在线、IPv4 出网 200 |
| 跳板机 IPv6 | 有 CERNET 公网 v6 地址，但 v6 出网实测不通（ping6/curl -6 均失败） |

结论：当时设备处于关机/断电状态。按仓库规约未做网段扫描，因此不能排除"换 Wi-Fi 或只用 4G"的情况。

## 1.5 4G 到底能不能用（两次对照实验，2026-12-04）

**第一次（09:52 关 Wi-Fi）**：tailnet 立即断开、SSH 超时，一度判断"内置 4G 没有通用出网"。

**第二次（10:14–10:16 关 Wi-Fi，狗端每 5 秒探测，日志 `/tmp/4g_probe.log`）**：

| 探测项 | 关闭 Wi-Fi 期间的结果 |
| --- | --- |
| `ping 223.5.5.5` | ok |
| DNS（`getent hosts www.baidu.com`） | ok |
| `curl https://www.baidu.com` | **200** |
| 经 tinyproxy（127.0.0.1:8888）CONNECT | **200** |
| 外联 TCP | 仍在：`<VPS_IP>:26101`（腾讯云，疑似厂商云通道）、`192.200.0.116:443`（`controlplane.tailscale.com` 的解析地址） |
| `tailscale ping` 对端 | 全部 `no reply`；Wi-Fi 恢复后立即 pong |

tailscaled 日志给出了原因：`control: lite map update error ... read tcp 192.168.127.2:46740->192.200.0.116:443: read: connection reset by peer`，随后对大量 DERP 节点做探测，但始终没能重新建立可用路径；Wi-Fi 回来后 ~10 秒恢复。

**第三次（11:06 切换瞬间抓样，狗端 `/tmp/probe4g.sh`，日志 `/tmp/4g_probe2.log`）**：同一时刻

| 探测项 | Wi-Fi 上 | 4G 上 |
| --- | --- | --- |
| `https://www.baidu.com` | 200 | **200** |
| `https://controlplane.tailscale.com/health` | 404（可达） | **000（超时）** |
| `https://login.tailscale.com` | 302（可达） | **000** |
| `https://ifconfig.me` / `api.ipify.org`（境外） | 200 / 000 | **000 / 000** |
| `<VPS_IP>:443`（境内 VPS/厂商云） | open | **open（假象：运营商透明代理完成 SYN，数据不流动，见第四次实验）** |
| `tailscaled netcheck` | - | **`UDP: false`、`IPv4: (no addr found)`、`Nearest DERP: unknown`** |

**结论（已修正）**：

- **内置 4G 是白名单型物联网卡**：放行的是厂商云/百度这类服务，而不是"境内任意 IP"；境外 IP（Tailscale 控制面 `192.200.0.x`、ifconfig.me、api.ipify.org）一律超时（详见第四次实验的端口级结论）。
- Tailscale 的**控制面在境外**，4G 上连控制面都建不起来 → 拿不到 netmap → 自建 DERP（境内可达）也用不上；`netcheck` 的 `UDP: false`/`no addr found` 是同一原因的表象。**因此 Tailscale 在内置 4G 上不可能工作，重启 tailscaled 也无效**——这正是 10:50 那次"看门狗重启后仍连不上"的真实原因。
- Wi-Fi 恢复后 tailscaled 可自愈（11:04 恢复 Running/5 peer 在线）；切换瞬间的 RST 只是表象，不是根因。
- 未测：4G 下 22 端口的入站（CGNAT 本来就不可入站）与长连接保持性；4G 套餐的流量配额/限速。

**第四次（13:06–13:10，chisel 客户端实测，端口级最终结论）**：关掉 Wi-Fi 只留 4G，chisel 客户端把三个候选路径依次重试，全部在数据方向超时：

| 路径 | Wi-Fi 上 | 4G 上 |
| --- | --- | --- |
| `https://<VPS_IP>/vbot-tunnel/`（443） | `Connected (Latency 7.7ms)` | `read tcp …:443: i/o timeout`（3 次） |
| `https://<DOMAIN>/vbot-tunnel/`（80） | 腾讯云未备案拦截（302 webblock） | `read tcp …:80: i/o timeout` |
| `http://<VPS_IP>:26190` 直连 | `Connected` | `read tcp …:26190: i/o timeout` |
| `https://www.baidu.com` | 200 | 200 |

`/dev/tcp` 探测里出现的 `tcp 443: open` / `tcp 26190: open` 是**运营商透明代理造成的假象**：SYN/ACK 能完成、应用数据不流动（VPS 侧只看到 `ESTAB` 却永远等不到 chisel 握手）。设备日志（`logs/client.log`）把三种失败都记为 `i/o timeout`，而不是 connection refused/reset——这也是"黑洞"而非"拒绝"的证据。

**第五次（19:22–19:27，UDP 直连实测）**：为排除"TCP 被拦、UDP 也许能走"的可能，狗端每 8 秒向 VPS 的 `UDP 26666` 发 `probe-26666` 并等 echo 回包（日志 `/tmp/udp26666.log`），VPS 侧用一个小 UDP echo 服务记录每次收到的源 IP 与时间：

| 观测 | Wi-Fi（19:22:31–19:22:55） | 4G（19:23:04–19:26:49） |
| --- | --- | --- |
| 狗端 | `udp26666=ok: b'echo:probe-26666'` | `udp26666=none`（全部超时） |
| VPS 侧 | 每 8 秒一条，源 `124.126.96.244` | **0 条**（最后一条 19:22:56） |
| 恢复 | — | 19:29:35 切回 Wi-Fi 后立即恢复 `ok` |

4G 窗口内狗端持续发包、VPS 侧零到达，**UDP 同样被拦**，不存在"换 UDP 绕过"的余地。

**最终结论**：内置 4G 只放行白名单服务（厂商云、百度等），对任意 IP:端口的 **TCP 与 UDP 都是"握手可成、数据黑洞"**；**Tailscale、chisel、frp(QUIC) 以及任何自建隧道在 4G 上都不可用，重启客户端无效**。户外无 Wi-Fi 场景要远程接入，只有：给狗配**独立 4G CPE / 手机热点（普通 SIM）**，或让 Wi-Fi 覆盖作业区。

## 1.6 落地：看门狗 + 现成 DERP

- **DERP 不用自建**：该 tailnet 已有自建 DERP 区 `cn-bj`（`netcheck` 报 `cn-bj: 8.5ms (Beijing Self-Hosted)`），
  且有一个中继节点 `<DERP_PEER_IP>`（`derp-relay`，ping 7 ms 直连）。需要时它会自动生效。
- **看门狗**（已实装）：`tools/remote-access/dog_tailscale_watchdog.sh`，在设备上轮询
  `tailscale ping` 到默认对端（`--interval 20 --failures 2 --cooldown 120`，检查约 40 s 触发），
  重启后 `--grace` 宽限并重试复查；**重启前先探测控制面**（`curl controlplane.tailscale.com/health`），
  不可达（4G 白名单链路）就直接跳过重启并记日志——这种网络重启无效，只会打断 Wi-Fi 恢复后的自愈。
  已写入 `/userdata/vbot/init.sh` 自启块，日志 `apps/tailscale/logs/watchdog.log`，状态 `--status`。
- 真实重启演练通过（tailscaled pid 更换、tailnet 约 5 秒恢复、日志与 `--status` 一致）；10:50 那次失败已定位为
  **重启锁 fd 被子进程继承**（`restart skipped: restart lock busy`），已用 `8>&- 9>&-` 关闭并显式 `flock -u 8` 修复。
- **4G 场景的替代路径**（Tailscale 无效）：已选境内自备 VPS 的 chisel 反向隧道（见 1.7，已落地）；
  备选是给狗配独立 4G CPE/手机热点（普通 SIM，可通境外），或继续只走 Wi-Fi。厂商云是私有协议，不可脚本化。

## 1.7 落地：VPS 反向中转（chisel，2026-12-04）

**为什么不是 `ssh -R`**：这台 VPS 的 sshd 只允许 local forwarding（`AllowTcpForwarding local`），
狗上执行 `ssh -R` 会得到 `Remote: Server has disabled port forwarding.`；`ProxyJump`/`-W` 仍可用。
chisel 走 WebSocket，不受 sshd forwarding 限制，且自带 SSH 层加密与 `--fingerprint` 固定服务端身份。

```text
 狗(任意上行) --ws--> VPS:26190 (chisel server --reverse)
                         └─ 127.0.0.1:26191  ← 隧道内：狗的 22 端口
 Mac --ssh -J <vps-user>@<VPS_IP> -p 26191 vbot@127.0.0.1
     （或 vbotkit: --host vbot@127.0.0.1 --ssh-port 26191 --ssh-option ProxyJump=<vps-user>@<VPS_IP>）
```

- 端口：VPS 防火墙已放行 26101–26191；chisel server 监听 `26190`，隧道出口只在 VPS 本机 `127.0.0.1:26191`，
  **不暴露到公网**；`--auth user:token` + 24 位随机 token（两端 `auth` 文件 600 权限，token 不进 Git）。
- 身份固定：VPS 生成 `server.key`，chisel 打印 fingerprint；狗端 `--fingerprint` 固定后拒绝冒充服务端。
- 自启：VPS `crontab @reboot` 跑 `~/apps/chisel/server.sh`（loop+flock+日志轮转）；狗 `/userdata/vbot/init.sh`
  标记块跑 `apps/chisel/start.sh`（同样 loop+flock，崩溃 5 秒重试）。
- 已验证（Wi-Fi 上行）：SSH 经隧道可用、`vbot doctor` 42 能力、`vbot status` 正常；杀狗端 client 自动重连、
  杀 VPS server 自动重启后隧道恢复；狗端 `ssh-keyscan` 与隧道内指纹一致，Mac `known_hosts` 已 pin
  `[127.0.0.1]:26191`（不关主机密钥校验）。
- **4G 上行已验证不可用**（见 1.5 第四次实验：443/80/26190 全部数据黑洞）；chisel 只在 Wi-Fi 上行可用。
- 脚本：`tools/remote-access/vps_chisel_server.sh`（VPS 侧）、`tools/remote-access/dog_chisel_tunnel.sh`（狗侧）。

## 2. 厂商 4G 的真实边界

公开信息（2026-12 检索）：

- 官方确认机器狗**内置移动网络**，有免费流量额度，采用"类似智能汽车"的套餐模式；DEV 版宣传语明确写"支持 4G，户外也能调试"。
- App 的 **Avatar 数字替身**在蜂窝网络下可远程高清图传与操控，无距离限制——它走的是**厂商云端中转**，与本地网络无关。
- `vbot-lab`（V1.6.0）中**没有**任何 4G/SIM/远程访问/云端接口；Schema 里也没有 network/wwan 路由。云端通道是私有协议。

运营商侧：国内 4G 普遍是 CGNAT，无公网 IPv4，入站连接不可行；部分运营商给 IPv6，但本次实测跳板机的 IPv6 出网不通，所以"用狗的 4G IPv6 直连"这条路从店里走不通（换到有 v6 的网络可能存在，未验证）。

**结论：不能把厂商物联网当成开放通道来用。** 要做到"不依赖店里 Wi-Fi 的远程开发"，只能让狗自己出网，建立属于我们的 overlay 或反向隧道。

## 3. 三个方案

| 方案 | 机制 | 前提 | 评价 |
| --- | --- | --- | --- |
| A. 狗上跑 Tailscale | 用户态 `tailscaled --tun=userspace-networking`，无需 root/TUN | 能 SSH 上去一次；能下载 ~38 MB；能打开一次登录 URL 确认 | **仅 Wi-Fi 可用**：4G 是境内白名单，连不到境外控制面；tailnet 内直连约 10 ms |
| B. 境内 VPS + chisel 反向隧道（**已落地**） | 狗主动 ws 到 VPS:26190，隧道出口 VPS `127.0.0.1:26191` → 狗 22 | 一台境内 VPS（用户已提供，防火墙放行 26101–26191）、chisel 二进制 | **Wi-Fi 上行可用**；4G 上行被黑名单卡黑洞，不可用；Mac 经 `ProxyJump` 接入；需维护 token 与自启 |
| C. 店内跳板机 | 狗与跳板机同 Wi-Fi，跳板机在 tailnet | 狗在店里且连 Wi-Fi | 零改动，仅应急；不覆盖 4G/户外 |

## 4. 执行计划（狗开机后）

1. **确认在线**：跳板机上 `tools/remote-access/probe_jump.sh`（给定 IP/节点名，不扫段）。若 tailnet 直连已恢复，这一步可跳过，直接 `ssh vbot@<TAILNET_IP>`。
2. **只读体检**：`dog_net_report.sh` 确认 `wwan0`/模组线索、出网、IPv6、`/userdata/vbot` 可写、`sudo` 可用性、现有 tailscale 状态。
3. **判断 Tailscale 是否已存在**：
   - 已在 → 直接看 4G 下是否上线（关掉 Wi-Fi 只留 4G 测试，需授权）。
   - 没有 → 方案 A 安装 + 浏览器确认；或方案 B 反连 VPS。
4. **加自启**（可选、需授权）：`dog_tailscale_autostart.sh --install` 或 `dog_chisel_tunnel.sh --install` 写入 `/userdata/vbot/init.sh`（先备份、标记块可移除）。
5. **验证远程开发闭环**：Wi-Fi 下 `ssh vbot@<TAILNET_IP>` 或 `ssh -J <vps-user>@<VPS_IP> -p 26191 vbot@127.0.0.1`，跑 `vbot doctor` / `vbot status`；4G 单网下验证 chisel 隧道（需现场授权）。
6. **记录证据**：把命令、输出摘要、时间写进 `docs/verification/`，并区分"设备只读/设备写入/物理确认"。

## 5. 风险与回滚

- L2 写入仅落在 `/userdata/vbot`，不触碰系统目录；`init.sh` 修改前自动备份，可 `--remove` 撤销标记块。
- Tailscale 是私有 tailnet，需管理员账号确认；不要开启 Funnel/公开共享。
- 4G 按厂商套餐计费；安装包约 38 MB，首次下载注意流量。
- 任何远程运动类操作（L3）仍需现场监护与明确授权，远程接入不等于可远程运动。
- 失败时保留原始错误（`tailscaled.log`、`login.log`），不要反复重试或改设备权限来"跑通"。

## 6. 未决问题

1. 4G 单网下 chisel 已实测不可用（见 1.5）；如需户外远程，需独立 4G CPE/手机热点（普通 SIM），待用户决定是否配置。
2. 整机重启后 `init.sh` 三块自启（tailscale / 看门狗 / chisel）是否都生效（需一次正常重启）。
3. 4G 流量套餐额度与费用（App/厂商页面确认）。
4. 设备 root/sudo 是否存在（EDU 权限更高，但脚本按无 root 设计，不依赖它）。
