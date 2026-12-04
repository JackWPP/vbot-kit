# 远程接入：4G 物联网 + 跳板机的可行路径

> 状态：**2026-12-04 已在实机恢复并验证**——Tailscale 从设备已有安装拉起，tailnet 直连 SSH 打通，开机自启入口已写入（重启验证待做）。
> 脚本与操作步骤见 [tools/remote-access](../../tools/remote-access/README.md)，完整证据见 [验证记录](../verification/2026-12-04-remote-access.md)。

## 0. 2026-12-04 实机结果（最新）

| 项 | 结果 |
| --- | --- |
| 节点 | `vbot-bighead 100.102.146.74`，Mac 侧 `tailscale ping` 经 DERP(cn-bj) 52–64 ms |
| 直连 | Mac `ssh vbot@100.102.146.74` 成功（userspace-networking 支持入站），**不再需要 ProxyJump** |
| 旧安装 | `/userdata/vbot/apps/tailscale/`（1.104.7）仍在，**并非被删**；只是重启后没启动 |
| 自启 | 新建 `/userdata/vbot/init.sh`，标记块调用已有 `apps/tailscale/start.sh`；重复执行只保留 1 个实例（flock 生效） |
| 设备 DNS | 设备上 `pkgs.tailscale.com` 解析失败，安装包需在电脑下载后用 `--from-file` 传入 |
| 4G | 尚未单网验证（设备当前经店内网络出网） |
| 待办 | 一次正常重启验证自启；4G 单网测试（需现场授权） |

## 1. 历史现状（2026-12-04 早些时候，设备关机时）

| 检查 | 结果 |
| --- | --- |
| Tailscale 节点 `vbot-bighead`（100.102.146.74） | 当时 offline，最后在线约 3 天前（12-01） |
| 店内局域网 192.168.31.73 | 当时 ping 不通、ARP `INCOMPLETE`、SSH `No route to host`（开机后同一地址恢复） |
| 店内跳板机 `xgx-MS-7B89` | 可用：`xgx@100.106.242.50`、Ubuntu 22.04、192.168.31.197、tailnet 在线、IPv4 出网 200 |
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
| 外联 TCP | 仍在：`152.136.121.153:26101`（腾讯云，疑似厂商云通道）、`192.200.0.116:443`（`controlplane.tailscale.com` 的解析地址） |
| `tailscale ping` 对端 | 全部 `no reply`；Wi-Fi 恢复后立即 pong |

tailscaled 日志给出了原因：`control: lite map update error ... read tcp 192.168.127.2:46740->192.200.0.116:443: read: connection reset by peer`，随后对大量 DERP 节点做探测，但始终没能重新建立可用路径；Wi-Fi 回来后 ~10 秒恢复。

**修正后的结论**：

- **内置 4G 有通用互联网出口**，不是封闭专网；"App 仍可用"只是因为它同样跑在这条出网上。
- Wi-Fi ⇄ 4G 切换时，Tailscale 的持久控制连接被 RST、P2P 打洞失败、DERP 恢复慢，造成约 1.5 分钟的 tailnet 中断——这是客户端行为问题，不是网络不可用。
- 未测：4G 下 22 端口的放行情况与长连接保持性（缺一次窗口）；4G 套餐的流量配额/限速。

## 1.6 落地：看门狗 + 现成 DERP

- **DERP 不用自建**：该 tailnet 已有自建 DERP 区 `cn-bj`（`netcheck` 报 `cn-bj: 8.5ms (Beijing Self-Hosted)`），
  且有一个中继节点 `100.127.233.70`（`derp-relay`，ping 7 ms 直连）。需要时它会自动生效。
- **看门狗**（已实装）：`tools/remote-access/dog_tailscale_watchdog.sh`，在设备上轮询
  `tailscale ping` 到默认对端，连续 3 次失败（间隔 30 s）就重启 tailscaled，冷却 300 s 防抖；
  已写入 `/userdata/vbot/init.sh` 自启块，日志在 `apps/tailscale/logs/watchdog.log`。
- 真实重启演练通过（tailscaled pid 更换、tailnet 约 5 秒恢复、日志与 `--status` 一致）。
- 备选仍是 autossh/frp 反向隧道；目前 Tailscale + 看门狗已够用，暂不引入。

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
| A. 狗上跑 Tailscale（推荐） | 用户态 `tailscaled --tun=userspace-networking`，无需 root/TUN；Wi-Fi 或 4G 均可上线 | 能 SSH 上去一次；能下载 ~38 MB；能打开一次登录 URL 确认 | 之后任何网络 `ssh vbot@<tailscale-ip>`；断电重启自动恢复（配自启后） |
| B. 反向 SSH 隧道到公网 VPS | 狗 `ssh -R 127.0.0.1:2200:127.0.0.1:22 vps`，Mac 经 VPS 跳 | 一台可用的公网 VPS（如 `xzc-deploy` 47.122.108.88，但那是生产机，需明确同意）；狗上能登录 VPS 的密钥 | 不依赖 tailnet；多一跳，VPS 需常开 |
| C. 店内跳板机 | 狗与跳板机同 Wi-Fi，跳板机在 tailnet | 狗在店里且连 Wi-Fi | 零改动，但不能覆盖 4G/户外 |

## 4. 执行计划（狗开机后）

1. **确认在线**：跳板机上 `tools/remote-access/probe_jump.sh`（给定 IP/节点名，不扫段）。若 tailnet 直连已恢复，这一步可跳过，直接 `ssh vbot@100.102.146.74`。
2. **只读体检**：`dog_net_report.sh` 确认 `wwan0`/模组线索、出网、IPv6、`/userdata/vbot` 可写、`sudo` 可用性、现有 tailscale 状态。
3. **判断 Tailscale 是否已存在**：
   - 已在 → 直接看 4G 下是否上线（关掉 Wi-Fi 只留 4G 测试，需授权）。
   - 没有 → 方案 A 安装 + 浏览器确认；或方案 B 反连 VPS。
4. **加自启**（可选、需授权）：`dog_tailscale_autostart.sh --apply` 写入 `/userdata/vbot/init.sh`（先备份、标记块可移除）。
5. **验证远程开发闭环**：Mac 断开与店里网络的一切关联（用手机热点），`ssh vbot@<tailscale-ip>`，跑 `vbot doctor` / `vbot status` / 拍照，确认端到端可用。
6. **记录证据**：把命令、输出摘要、时间写进 `docs/verification/`，并区分"设备只读/设备写入/物理确认"。

## 5. 风险与回滚

- L2 写入仅落在 `/userdata/vbot`，不触碰系统目录；`init.sh` 修改前自动备份，可 `--remove` 撤销标记块。
- Tailscale 是私有 tailnet，需管理员账号确认；不要开启 Funnel/公开共享。
- 4G 按厂商套餐计费；安装包约 38 MB，首次下载注意流量。
- 任何远程运动类操作（L3）仍需现场监护与明确授权，远程接入不等于可远程运动。
- 失败时保留原始错误（`tailscaled.log`、`login.log`），不要反复重试或改设备权限来"跑通"。

## 6. 未决问题

1. 狗的 4G 是否已激活、是否有可用流量（App 在线状态/4G 图标可确认）。
2. 4G 下 Tailscale 能否自动重连（需实机断电重启验证）。
3. 是否允许在 `xzc-deploy`（生产 VPS）上开反向隧道；若不允许，需要另备一台空 VPS。
4. 设备 root/sudo 是否存在（EDU 权限更高，但脚本按无 root 设计，不依赖它）。
