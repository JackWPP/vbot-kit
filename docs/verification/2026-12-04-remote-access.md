# 验证记录：远程接入恢复（2026-12-04）

> 目标设备：VBOT EDU 四足，店内 Wi-Fi；本次**未读取** `/ota_version`（SSH 会话只做了网络/进程层检查，未跑 `vbot doctor` 的版本采样——实际跑过一次 `vbot doctor`，见 §4）。
> 执行位置：Mac（`[电脑]`）+ 跳板机 `xgx@100.106.242.50` + 设备 `vbot@192.168.31.73` / tailnet `100.102.146.74`。
> 级别：L1 只读为主；L2 两项（启动已有 tailscaled、创建 `/userdata/vbot/init.sh` 自启入口），均在用户"机器狗目前开机了，你试试看"的指示下完成。

## 1. 结论

- 之前的 Tailscale **没有被删**：安装在 `/userdata/vbot/apps/tailscale/`（1.104.7 + 状态文件 + 日志），只是**重启后没有自启动**，节点因此显示 offline。
- 手动拉起后节点恢复在线：`vbot-bighead 100.102.146.74`，从 Mac `tailscale ping` 经 DERP(cn-bj) 约 52–64 ms。
- **直接 SSH 打通**：Mac 上 `ssh vbot@100.102.146.74` 成功（userspace-networking 模式支持入站到本机 sshd），不再需要 ProxyJump。
- 已创建 `/userdata/vbot/init.sh`（此前不存在）并写入自启标记块；用"重复执行 init.sh"验证了 flock 会拒绝第二个实例（只保留 1 个 tailscaled）。

## 2. 现场事实

| 检查 | 结果 |
| --- | --- |
| 设备身份 | `hostname=ubuntu`，kernel `6.1.158-rt58 ... aarch64`，device-tree model `VitaDynamics vita01 c_mbbm1.0` |
| 网络接口 | `eth0 192.168.127.2/24`（默认路由 `192.168.127.10`）、`eth1 192.168.125.2/24`（DOWN）、无 wlan 接口；从店内网段经 `192.168.31.73` 可达 |
| 出网 | ping 223.5.5.5 / 1.1.1.1 / baidu 均通；`curl https://...` HTTP 200 |
| 域名解析 | `pkgs.tailscale.com` **DNS 解析失败**（设备侧）；因此安装包改为 Mac 下载后 `scp` 过去 |
| 磁盘 | `/userdata` 73G，已用 15G（22%） |
| 权限 | `uid=1001(vbot)`，`sudo -n` 不可用（用户态方案不需要 root） |
| 历史安装 | `/userdata/vbot/apps/tailscale/`：`tailscale_1.104.7_arm64/`、`start.sh`、`tailscaled.state`、`logs/`（11-30 创建） |
| 4G | 本次未单独验证（设备当前走店内网络，未拔 Wi-Fi） |

## 3. 实际操作与证据

1. 跳板机 → 设备：`ssh -J xgx@100.106.242.50 vbot@192.168.31.73`（旧 `id_ed25519` 仍有效）。
2. 启动已有安装：`/userdata/vbot/apps/tailscale/start.sh`（background），`pgrep` 出现 1 个 tailscaled；日志显示 DNS 配置与 DERP 连接。
3. 设备侧 `tailscale --socket=run/tailscaled.sock status`：`vbot-bighead 100.102.146.74` 在线。
4. Mac 侧 `tailscale ping 100.102.146.74`：`pong ... via DERP(cn-bj) in 64ms / 52ms`。
5. Mac 侧 `ssh vbot@100.102.146.74 'whoami; hostname; uptime'` → `vbot / ubuntu / up 2:01`。
6. 自启：创建 `/userdata/vbot/init.sh`：
   ```
   #!/bin/sh
   # BEGIN vbot-tailscale autostart
   nohup /bin/bash /userdata/vbot/apps/tailscale/start.sh </dev/null >>/userdata/vbot/apps/tailscale/logs/startup.log 2>&1 &
   # END vbot-tailscale autostart
   ```
   `sh -n` 通过；`sh /userdata/vbot/init.sh` 模拟启动 → `startup.log` 输出 `Cannot acquire tailscale lock`，进程仍为 1 个（预期行为）。
7. `vbot doctor`（vbotkit CLI，走 tailnet）：Hello/握手成功（Agent 0.1.0，设备 python 3.10.12、rclpy True，42 个能力注册）；`device.info` 因设备负载较高（load ~16）超过 5s 客户端超时返回 `AGENT_TIMEOUT`，其余输出正常。

## 3.5 4G 单网对照实验（用户关闭/打开狗 Wi-Fi）

| 时间 | 现象 |
| --- | --- |
| 09:51:50–09:52:05 | tailnet 正常（direct，`10.14.62.251`），SSH `alive` |
| 09:52:18 起 | Wi-Fi 关闭：Mac `tailscale ping` no reply、SSH `Operation timed out`；狗侧 `curl -4 https://1.1.1.1` 全部失败、`dns_ok`（模块 DNS 仍答）、`ip route` 不变 |
| 09:53:54–09:54:14 | Wi-Fi 恢复：SSH `alive`、`pong ... in 9–10 ms`，日志出现 `WATCH_DONE` 前恢复正常 |

同期用户说明：Wi-Fi 关掉时 **App 仍能看画面/操控**——内置 4G 是厂商云通道，不给设备通用互联网出口。
结论：自建 tailnet/SSH **不能**依赖内置 4G；无 Wi-Fi 场景需独立 4G CPE/热点作为上行。监控脚本位于两端 `/tmp/netmon.log` 与 `/tmp/tailnet_watch.log`（临时文件，未入库）。

### 3.6 第二次 4G 对照（10:14–10:16，Wi-Fi 关闭）

| 时间 | Mac 侧 | 狗侧探测（`/tmp/4g_probe.log`） |
| --- | --- | --- |
| 10:13:38 | — | `ping=ok dns=ok baidu=200 proxy=200 ext=3`，`tping=pong` |
| 10:14:21–10:16:03 | `tailscale ping` 无应答 | `ping=ok dns=ok baidu=200 proxy=200`；外联保留 `152.136.121.153:26101`、`192.200.0.116:443`；`tping=no reply` |
| 10:16:03 起 | 恢复 `pong` | `tping=pong` |

tailscaled 日志：`control: lite map update error ... read tcp 192.168.127.2:46740->192.200.0.116:443: read: connection reset by peer`（02:17:48 UTC）。

**结论修正**：4G 有通用出网（百度 200、tinyproxy CONNECT 200）；上次"设备无互联网"的判断不成立，失联是 Tailscale 在 Wi-Fi→4G 切换时未及时重连。未测：22 端口放行、长连接保持、流量配额。

### 3.7 看门狗脚本（L2，已实装并演练）

| 项 | 结果 |
| --- | --- |
| 部署 | `tools/remote-access/dog_tailscale_watchdog.sh` → `/userdata/vbot/apps/tailscale/watchdog.sh`（256 行，`sh -n`/`bash -n` 通过） |
| `--status` | 识别 tailscaled pid、socket、BackendState=Running，两个 peer（`100.127.233.70`、`100.106.242.50`）均 `pong` |
| `--once` | 健康时退出码 0 |
| `--install` | 往 `/userdata/vbot/init.sh` 追加标记块（先备份 `init.sh.bak-*`），重复执行不重复追加（1 个块） |
| 重启演练 | 用不可达 peer `100.99.99.99` 触发：日志 `restarting tailscaled` → tailscaled pid `793413` → `1250053`，tailnet 约 5 秒恢复，`run/last-restart` 已写入 |
| 防抖 | 演练后 300 s 冷却内再次触发会被 `cooldown` 跳过（重启锁 `run/restart.lock` 防并发） |
| 守护进程 | `--daemon` 运行中，flock 保证单实例；日志显示 `watchdog started (interval=30s failures=3 cooldown=300s peers=...)` |

## 4. 未验证 / 待办

- **重启后自启**：未重启设备，`init.sh` 是否被系统调用尚待一次正常重启验证。
- **4G 下 22 端口/长连接**：未测（用户未再开窗口）；决定是否需要 autossh 兜底。
- **重启后自启**：`init.sh` 已含 tailscale 与 watchdog 两个标记块，尚未做一次整机重启验证。
- `device.info` 在设备重负载下的 5s 超时：考虑放宽该能力的默认超时，或在文档中提示。
- Mac 与设备间当前走 DERP；若现场 NAT 允许，后续可观察是否升级为 direct。

## 5. 安全与回滚

- 本次没有修改系统目录、没有重启服务、没有改权限；仅新增 `/userdata/vbot/init.sh` 与日志。
- 回滚自启：删除 `init.sh` 中 `# BEGIN vbot-tailscale ... # END vbot-tailscale` 标记块（只影响下次开机）。
- 停止当前实例：`kill <tailscaled pid>` 或 `tailscale --socket=... down`；状态保留，下次启动自动恢复登录。
- 未开启 Funnel，未公开端口；Tailscale 仅 tailnet 内可见。
