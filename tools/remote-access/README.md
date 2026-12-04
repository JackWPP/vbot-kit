# remote-access：机器狗远程接入工具

目标：让机器狗在**任意网络**（店里 Wi-Fi 或自带 4G）下都能从外部安全接入，实现"人不在店里也能开发"。

> 现状（2026-12-04）：Tailscale 已在实机恢复，tailnet 直连 SSH 可用，开机自启写入 `init.sh`；
> 网络切换看门狗已安装并完成一次真实重启演练。4G 实测有通用出网，Wi-Fi⇄4G 切换时 tailscaled 需看门狗兜底。
> 证据见 [验证记录](../../docs/verification/2026-12-04-remote-access.md)。

## 本机现状（这台设备）

- 已有安装：`/userdata/vbot/apps/tailscale/`（`tailscale_1.104.7_arm64/` + `start.sh` + `tailscaled.state` + `logs/`），**不要重新下载覆盖**；重启后它不会自己启动，用 `start.sh` 拉起。
- 已创建 `/userdata/vbot/init.sh`：标记块调用上面的 `start.sh`，实现开机自启（删标记块即回滚）。
- 直连：`ssh vbot@<TAILNET_IP>`（Mac 在 tailnet 内；直连约 10 ms，走 DERP 约 50–60 ms）。
- tailnet 已自带自建 DERP（`netcheck` 报 `cn-bj: 8.5ms (Beijing Self-Hosted)`，中继节点 `100.127.233.70 derp-relay`），**不需要再自建**。
- 设备侧 `pkgs.tailscale.com` DNS 解析失败 → 需要重装/升级时在电脑下载后 `scp` 过去，用 `--from-file` 安装。

## 脚本

| 脚本 | 在哪里跑 | 作用 | 级别 |
| --- | --- | --- | --- |
| `probe_jump.sh` | 店内跳板机（同 Wi-Fi / 同 tailnet） | 有界探测：指定 IP 的 ping/ARP/SSH + tailnet 节点状态，不扫描网段 | L0/L1 |
| `dog_net_report.sh` | 机器狗 | 只读体检：接口、默认路由、出网、IPv6、模组线索、ssh 服务、可写目录、tailscale 现状、sudo | L1 |
| `dog_tailscale_up.sh` | 机器狗 | 用户态、非 root 安装并启动 Tailscale（`--tun=userspace-networking`），打印登录 URL | L2 |
| `dog_tailscale_autostart.sh` | 机器狗 | 写 `/userdata/vbot/apps/tailscale/start.sh` + 往 `init.sh` 追加标记块，实现开机自启 | L2 |
| `dog_autossh_tunnel.sh` | 机器狗 | 备选：反向 SSH 隧道到公网 VPS（不依赖 Tailscale） | L2 |
| `dog_tailscale_watchdog.sh` | 机器狗 | 网络切换看门狗：连续 N 次 `tailscale ping` 失败即重启 tailscaled，带冷却防抖；可写 `init.sh` 自启 | L2（重启本机进程） |

## 典型顺序（狗开机、能 SSH 之后）

```bash
# 0) 本机 → 跳板机 → 狗
ssh xgx@<JUMP_HOST>                       # 跳板机
ssh vbot@<DOG_IP>                         # 店内 Wi-Fi 时用 App 显示的 IP

# 1) 只读体检，确认 4G / IPv6 / 可写目录 / 权限
bash -s < tools/remote-access/dog_net_report.sh

# 2) 装 Tailscale（用户态，无需 root）
bash -s -- --check < tools/remote-access/dog_tailscale_up.sh
bash -s -- --hostname vbot-remote < tools/remote-access/dog_tailscale_up.sh
#    → 浏览器打开打印的 login.tailscale.com 链接确认

# 3) 验证：从任意网络直接连
ssh vbot@<TAILSCALE_IP>

# 4) 需要时再加开机自启（先预演，再 --apply）
bash -s -- --dir /userdata/vbot/tailscale < tools/remote-access/dog_tailscale_autostart.sh
bash -s -- --apply < tools/remote-access/dog_tailscale_autostart.sh
```

## 安全与边界

- **L2 写入**：第 2、4 步会在设备 `/userdata/vbot` 下新增文件并启动用户态进程，执行前需要明确授权；不改系统目录、不重启系统服务、不需要 root。
- **不关主机密钥校验**：SSH 使用 `StrictHostKeyChecking=accept-new`，首次为 TOFU，之后固定。
- **可回滚**：`dog_tailscale_up.sh --stop` 停止进程；删除 `/userdata/vbot/tailscale` 即卸载；自启块可用 `dog_tailscale_autostart.sh --remove` 移除（保留备份）。
- **隐私**：Tailscale 是私有 tailnet（仅管理员账号可见），不要开启 Funnel；4G 流量按厂商套餐计费，安装包约 38 MB。
- **不扫段**：`probe_jump.sh` 只查显式给出的地址，符合"不扫描局域网寻找设备"的约定。

## 为什么不能直接用厂商 4G

厂商 4G 是私有云通道（Avatar 远程替身走云端中转），`vbot-lab` 没有任何远程访问接口；运营商 4G 是 CGNAT，没有公网 IPv4，入站 SSH 不可行。所以必须让狗主动出网建立 overlay 或反向隧道——见 [docs/research/remote-access.md](../../docs/research/remote-access.md)。

## 看门狗（Wi-Fi ⇄ 4G 切换兜底）

实测 2026-12-04：4G 有通用出网（百度 200），但切换网络时 tailscaled 的 control 连接会被 RST，
约 1.5 分钟才恢复。看门狗补上这一段。

```bash
# 只读：看一眼当前状态（不改任何东西）
sh /userdata/vbot/apps/tailscale/watchdog.sh --status

# 单次检查：0=健康 1=不健康 2=无法检查
sh /userdata/vbot/apps/tailscale/watchdog.sh --once

# 装自启（幂等，会备份 init.sh）并立刻后台跑起来
sh /userdata/vbot/apps/tailscale/watchdog.sh --install
nohup /bin/sh /userdata/vbot/apps/tailscale/watchdog.sh --daemon >/dev/null 2>&1 &

# 卸载自启块（不影响正在跑的进程）
sh /userdata/vbot/apps/tailscale/watchdog.sh --remove
```

- 参数：`--interval 30`（检查间隔）、`--failures 3`（连续失败次数）、`--cooldown 300`（两次重启最小间隔）、
  `--peer IP`（探活对端，默认 `100.127.233.70 100.106.242.50`）。
- 重启动作：杀掉本目录下的 tailscaled → 等退出 → 用 `start.sh` 重新拉起 → 等 socket 就绪 → 复查健康。
- 日志：`/userdata/vbot/apps/tailscale/logs/watchdog.log`（>512 KB 自动轮转一份 `.1`）。
- 重启演练：2026-12-04 10:39 用不可达 peer 触发，tailscaled 从 pid 793413 换成 1250053，
  tailnet 约 5 秒恢复，两个真实 peer 均 pong。
