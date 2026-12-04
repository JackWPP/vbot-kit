# remote-access：机器狗远程接入工具

目标：让机器狗在**任意网络**（店里 Wi-Fi 或自带 4G）下都能从外部安全接入，实现"人不在店里也能开发"。

> 现状（2026-12-04）：**Wi-Fi 下行走 Tailscale 直连，同时跑一条自备境内 VPS 的 chisel 反向隧道（Mac 经
> `ProxyJump` 接入，`vbotkit` 已验证）。内置 4G 是"服务白名单 + 任意 IP 数据黑洞"：百度 200，但我们的
> VPS 在 443/80/26190 上全部读超时，因此 Tailscale 与 chisel 在 4G 上都不可用（端口级证据见 1.5 第四次实验）。**
> 开机自启（tailscale / 看门狗 / chisel）均写入 `/userdata/vbot/init.sh`，尚未做整机重启验证。
> 户外无 Wi-Fi 场景需要独立 4G CPE/手机热点（普通 SIM）。
> 证据见 [验证记录](../../docs/verification/2026-12-04-remote-access.md)。

## 本机现状（这台设备）

- 已有安装：`/userdata/vbot/apps/tailscale/`（`tailscale_1.104.7_arm64/` + `start.sh` + `tailscaled.state` + `logs/`），**不要重新下载覆盖**；重启后它不会自己启动，用 `start.sh` 拉起。
- 已创建 `/userdata/vbot/init.sh`：标记块调用上面的 `start.sh`，实现开机自启（删标记块即回滚）。
- 直连：`ssh vbot@<TAILNET_IP>`（Mac 在 tailnet 内；直连约 10 ms，走 DERP 约 50–60 ms）。
- tailnet 已自带自建 DERP（`netcheck` 报 `cn-bj: 8.5ms (Beijing Self-Hosted)`，中继节点 `<DERP_PEER_IP> derp-relay`），**不需要再自建**。
- 设备侧 `pkgs.tailscale.com` DNS 解析失败 → 需要重装/升级时在电脑下载后 `scp` 过去，用 `--from-file` 安装。

## 脚本

| 脚本 | 在哪里跑 | 作用 | 级别 |
| --- | --- | --- | --- |
| `probe_jump.sh` | 店内跳板机（同 Wi-Fi / 同 tailnet） | 有界探测：指定 IP 的 ping/ARP/SSH + tailnet 节点状态，不扫描网段 | L0/L1 |
| `dog_net_report.sh` | 机器狗 | 只读体检：接口、默认路由、出网、IPv6、模组线索、ssh 服务、可写目录、tailscale 现状、sudo | L1 |
| `dog_tailscale_up.sh` | 机器狗 | 用户态、非 root 安装并启动 Tailscale（`--tun=userspace-networking`），打印登录 URL | L2 |
| `dog_tailscale_autostart.sh` | 机器狗 | 写 `/userdata/vbot/apps/tailscale/start.sh` + 往 `init.sh` 追加标记块，实现开机自启 | L2 |
| `dog_autossh_tunnel.sh` | 机器狗 | 备选：反向 SSH 隧道到公网 VPS（`ssh -R`；sshd 若禁 remote forwarding 会失败，改用 chisel） | L2 |
| `vps_chisel_server.sh` | 境内 VPS | chisel 中转服务：`--keygen` 生成密钥并打印 fingerprint、`--install-cron` 装 `@reboot` 自启、`--status/--stop` | L2（VPS 上） |
| `dog_chisel_tunnel.sh` | 机器狗 | chisel 客户端：反连 VPS:26190，把狗 22 暴露为 VPS 的 `127.0.0.1:26191`；`--install` 写自启块 | L2 |
| `dog_tailscale_watchdog.sh` | 机器狗 | 网络切换看门狗：连续 N 次 `tailscale ping` 失败即重启 tailscaled，带冷却防抖；可写 `init.sh` 自启 | L2（重启本机进程） |

## 典型顺序（狗开机、能 SSH 之后）

```bash
# 0) 本机 → 跳板机 → 狗
ssh <jumpuser>@<JUMP_HOST>                       # 跳板机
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

厂商 4G 是私有云通道（Avatar 远程替身走云端中转），`vbot-lab` 没有任何远程访问接口；运营商 4G 是 CGNAT，没有公网 IPv4，入站 SSH 不可行。所以必须让狗主动出网建立 overlay 或反向隧道。

但 2026-12-04 的端口级实测进一步证明：**这张卡只放行白名单服务（厂商云、百度），对任意 IP:端口一律
"SYN 能完成（运营商透明代理）、应用数据不流动"**。表现为 `/dev/tcp` 探测显示 open，而 chisel/curl 全部
`i/o timeout`。因此自建隧道在内置 4G 上不可能打通，换 Headscale/DERP 也一样。详见
[docs/research/remote-access.md](../../docs/research/remote-access.md) §1.5。

## 看门狗（Wi-Fi ⇄ 4G 切换兜底）

实测 2026-12-04：切换网络时 tailscaled 的 control 连接会被 RST，约 1.5 分钟才恢复；看门狗补上这一段。
注意 4G 上控制面本身就连不上（白名单），这类重启没有意义，所以看门狗内置"控制面可达"门槛，不可达直接跳过。

chisel 侧的看门狗（`dog_chisel_tunnel.sh` 生成的 `netwatch.sh`，v3）采用更保守的策略：**只在出口 IP 变化，
或从"取不到出口 IP"恢复为"取得到"时重启客户端**；受限上行的黑洞不是重启能解决的，不做周期性重启。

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
  `--peer IP`（探活对端，**必填**：给 tailnet 内可 ping 通的对端，如 DERP 中继或跳板机）。
- 控制面门：重启前先探测 `https://controlplane.tailscale.com/health`；返回 000（4G 白名单链路）时**跳过重启**并记日志，
  因为这种网络下重启 tailscaled 无效，等 Wi-Fi 回来它会自愈。
- 重启动作：杀掉本目录下的 tailscaled → 等退出 → 用 `start.sh` 重新拉起 → 等 socket 就绪 → 复查健康。
- 日志：`/userdata/vbot/apps/tailscale/logs/watchdog.log`（>512 KB 自动轮转一份 `.1`）。
- 重启演练：2026-12-04 10:39 用不可达 peer 触发，tailscaled 从 pid 793413 换成 1250053，
  tailnet 约 5 秒恢复，两个真实 peer 均 pong。

## VPS 反向中转（chisel，已验证）

4G 是境内白名单：百度通，但 Tailscale 控制面（境外 `192.200.0.x`）不可达，Tailscale 在 4G 上不可能工作。
因此用**自备境内 VPS** 做中转：狗主动连 VPS（境内可达），Mac 通过 VPS 跳进来。

```text
 狗 --ws--> VPS:26190 (chisel server --reverse)
                  └─ 127.0.0.1:26191  ← 隧道内：狗的 22 端口
 Mac --ssh -J <vps-user>@<VPS_IP> -p 26191 vbot@127.0.0.1
```

为什么不用 `ssh -R`：这台 VPS 的 sshd 设了 `AllowTcpForwarding local`，remote forwarding 被禁；
chisel 走 WebSocket，不受限，且自带 SSH 层加密 + `--fingerprint` 固定服务端身份。

```bash
# 1) VPS：生成密钥，记下 fingerprint；把 chisel linux-amd64 放到 ~/apps/chisel/chisel
./vps_chisel_server.sh --keygen --port 26190
# 2) VPS：写入 auth（vbot:<token>）并装 @reboot 自启
./vps_chisel_server.sh --port 26190 --auth vbot:<TOKEN> --install-cron

# 3) 狗：把 chisel linux-arm64 放到 /userdata/vbot/apps/chisel/chisel，然后
./dog_chisel_tunnel.sh --vps <VPS_IP> --fingerprint <FPR> --auth vbot:<TOKEN> --install

# 4) Mac：验证
ssh -J <vps-user>@<VPS_IP> -p 26191 vbot@127.0.0.1 'whoami; hostname'
vbot --host vbot@127.0.0.1 --ssh-port 26191      --ssh-option ProxyJump=<vps-user>@<VPS_IP> --identity ~/.ssh/id_ed25519 doctor
```

- 安全：隧道出口只绑 VPS `127.0.0.1`；token 存两端 600 权限文件、不进 Git；`--fingerprint` 固定服务端身份；
  Mac 侧 `known_hosts` pin `[127.0.0.1]:26191`（不关主机密钥校验）。
- 韧性：两端都是 loop+flock 守护（崩溃 5 秒重试、日志 512 KB 轮转）；杀任一端进程会自动恢复。
- 已验证（Wi-Fi 上行）：SSH / `vbot doctor` / `vbot status` 全通；杀 client、杀 server 后隧道自动恢复。
- 待验证：4G 单网下的 chisel 可用性与长连接保持。
