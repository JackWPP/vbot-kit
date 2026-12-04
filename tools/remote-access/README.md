# remote-access：机器狗远程接入工具

目标：让机器狗在**任意网络**（店里 Wi-Fi 或自带 4G）下都能从外部安全接入，实现"人不在店里也能开发"。

> 现状（2026-12-04 上午）：已在实机恢复 Tailscale 并打通 tailnet 直连 SSH，开机自启已写入；重启验证与 4G 单网测试未做。
> 证据见 [验证记录](../../docs/verification/2026-12-04-remote-access.md)。

## 本机现状（这台设备）

- 已有安装：`/userdata/vbot/apps/tailscale/`（`tailscale_1.104.7_arm64/` + `start.sh` + `tailscaled.state` + `logs/`），**不要重新下载覆盖**；重启后它不会自己启动，用 `start.sh` 拉起。
- 已创建 `/userdata/vbot/init.sh`：标记块调用上面的 `start.sh`，实现开机自启（删标记块即回滚）。
- 直连：`ssh vbot@100.102.146.74`（Mac 已在 tailnet 内；走 DERP 时延迟约 50–60 ms）。
- 设备侧 `pkgs.tailscale.com` DNS 解析失败 → 需要重装/升级时在电脑下载后 `scp` 过去，用 `--from-file` 安装。

## 脚本

| 脚本 | 在哪里跑 | 作用 | 级别 |
| --- | --- | --- | --- |
| `probe_jump.sh` | 店内跳板机（同 Wi-Fi / 同 tailnet） | 有界探测：指定 IP 的 ping/ARP/SSH + tailnet 节点状态，不扫描网段 | L0/L1 |
| `dog_net_report.sh` | 机器狗 | 只读体检：接口、默认路由、出网、IPv6、模组线索、ssh 服务、可写目录、tailscale 现状、sudo | L1 |
| `dog_tailscale_up.sh` | 机器狗 | 用户态、非 root 安装并启动 Tailscale（`--tun=userspace-networking`），打印登录 URL | L2 |
| `dog_tailscale_autostart.sh` | 机器狗 | 写 `/userdata/vbot/apps/tailscale/start.sh` + 往 `init.sh` 追加标记块，实现开机自启 | L2 |
| `dog_autossh_tunnel.sh` | 机器狗 | 备选：反向 SSH 隧道到公网 VPS（不依赖 Tailscale） | L2 |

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
