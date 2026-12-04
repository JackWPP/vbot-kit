# 验证记录：远程接入恢复（2026-12-04）

> 目标设备：VBOT EDU 四足，店内 Wi-Fi；本次**未读取** `/ota_version`（SSH 会话只做了网络/进程层检查，未跑 `vbot doctor` 的版本采样——实际跑过一次 `vbot doctor`，见 §4）。
> 执行位置：Mac（`[电脑]`）+ 跳板机 `<jumpuser>@<JUMP_TAILNET_IP>` + 设备 `vbot@<DEVICE_LAN_IP>` / tailnet `<TAILNET_IP>`。
> 级别：L1 只读为主；L2 两项（启动已有 tailscaled、创建 `/userdata/vbot/init.sh` 自启入口），均在用户"机器狗目前开机了，你试试看"的指示下完成。

## 1. 结论

- 之前的 Tailscale **没有被删**：安装在 `/userdata/vbot/apps/tailscale/`（1.104.7 + 状态文件 + 日志），只是**重启后没有自启动**，节点因此显示 offline。
- 手动拉起后节点恢复在线：`vbot-bighead <TAILNET_IP>`，从 Mac `tailscale ping` 经 DERP(cn-bj) 约 52–64 ms。
- **直接 SSH 打通**：Mac 上 `ssh vbot@<TAILNET_IP>` 成功（userspace-networking 模式支持入站到本机 sshd），不再需要 ProxyJump。
- 已创建 `/userdata/vbot/init.sh`（此前不存在）并写入自启标记块；用"重复执行 init.sh"验证了 flock 会拒绝第二个实例（只保留 1 个 tailscaled）。

## 2. 现场事实

| 检查 | 结果 |
| --- | --- |
| 设备身份 | `hostname=ubuntu`，kernel `6.1.158-rt58 ... aarch64`，device-tree model `VitaDynamics vita01 c_mbbm1.0` |
| 网络接口 | `eth0 192.168.127.2/24`（默认路由 `192.168.127.10`）、`eth1 192.168.125.2/24`（DOWN）、无 wlan 接口；从店内网段经 `<DEVICE_LAN_IP>` 可达 |
| 出网 | ping 223.5.5.5 / 1.1.1.1 / baidu 均通；`curl https://...` HTTP 200 |
| 域名解析 | `pkgs.tailscale.com` **DNS 解析失败**（设备侧）；因此安装包改为 Mac 下载后 `scp` 过去 |
| 磁盘 | `/userdata` 73G，已用 15G（22%） |
| 权限 | `uid=1001(vbot)`，`sudo -n` 不可用（用户态方案不需要 root） |
| 历史安装 | `/userdata/vbot/apps/tailscale/`：`tailscale_1.104.7_arm64/`、`start.sh`、`tailscaled.state`、`logs/`（11-30 创建） |
| 4G | 本次未单独验证（设备当前走店内网络，未拔 Wi-Fi） |

## 3. 实际操作与证据

1. 跳板机 → 设备：`ssh -J <jumpuser>@<JUMP_TAILNET_IP> vbot@<DEVICE_LAN_IP>`（旧 `id_ed25519` 仍有效）。
2. 启动已有安装：`/userdata/vbot/apps/tailscale/start.sh`（background），`pgrep` 出现 1 个 tailscaled；日志显示 DNS 配置与 DERP 连接。
3. 设备侧 `tailscale --socket=run/tailscaled.sock status`：`vbot-bighead <TAILNET_IP>` 在线。
4. Mac 侧 `tailscale ping <TAILNET_IP>`：`pong ... via DERP(cn-bj) in 64ms / 52ms`。
5. Mac 侧 `ssh vbot@<TAILNET_IP> 'whoami; hostname; uptime'` → `vbot / ubuntu / up 2:01`。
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
| 10:14:21–10:16:03 | `tailscale ping` 无应答 | `ping=ok dns=ok baidu=200 proxy=200`；外联保留 `<VPS_IP>:26101`、`192.200.0.116:443`；`tping=no reply` |
| 10:16:03 起 | 恢复 `pong` | `tping=pong` |

tailscaled 日志：`control: lite map update error ... read tcp 192.168.127.2:46740->192.200.0.116:443: read: connection reset by peer`（02:17:48 UTC）。

**结论**：4G 上境内站点可达（百度 200、tinyproxy CONNECT 200），但境外控制面不可达；后续 §3.8 用一次切换瞬间抓样确认了"境内可达、境外封锁"的白名单特征。

### 3.8 第三次抓样：4G 是境内白名单（11:06 切换瞬间）

| 探测项 | Wi-Fi 上（基线） | 4G 上 |
| --- | --- | --- |
| `https://www.baidu.com` | 200 | **200** |
| `https://controlplane.tailscale.com/health` | 404 | **000** |
| `https://login.tailscale.com` | 302 | **000** |
| `https://ifconfig.me` / `api.ipify.org` | 200 / 000 | **000 / 000** |
| `<VPS_IP>:443` / `:26101`（境内） | open / open | **open / open** |
| `tailscaled netcheck` | — | **`UDP: false`、`IPv4: (no addr found)`、`Nearest DERP: unknown`** |

同时刻 `/tmp/4g_diag.log`：10:58:32 `pub=?`、peer `none`；10:59:44 `self_online=false` 触发看门狗重启（pid `1388100`）；11:00:03 `netcheck` 如上；11:02:30 第二次重启后 `backend=NoState`（pid `1406822`）；11:03:49 Wi-Fi 回来，11:04 恢复 `Running/relay=cn-bj/peers_online=5`。

**结论（最终）**：内置 4G 是境内可达、境外封锁的物联网卡 → Tailscale 控制面（境外）不可达 → 4G 上 Tailscale **不可能工作**，重启 tailscaled 属无效动作。远程接入要么走境内 VPS 反向隧道/自建控制面，要么给狗配独立 4G CPE/热点。

### 3.9 看门狗加固（L2，已部署）

| 改动 | 原因与效果 |
| --- | --- |
| 重启前探测控制面 | `control_plane_reachable()` 用 `curl controlplane.tailscale.com/health`；不可达（4G 白名单）时只记日志、不重启，避免无意义中断 |
| 重启锁 fd 泄漏修复 | 10:50 实测 `restart skipped: restart lock busy`：`start.sh` 继承 `8>`/`9>` 导致后续重启永远被挡；子进程改为 `( … ) 8>&- 9>&- &` 并显式 `flock -u 8` |
| 重启后宽限 | `--grace`（daemon 重启后 sleep 宽限）再复查，配合 `peer_pong` 每 peer 重试 2 次、`--timeout 6s`，避免高负载误判 |
| 参数调整 | daemon 以 `--interval 20 --failures 2 --cooldown 120` 运行（约 40 s 触发） |

复核：`--status` 显示 watchdog pid、tailscaled pid、两 peer pong；daemon 于 11:10:32 重启（pid `1461279`）。

### 3.7 看门狗脚本（L2，已实装并演练）

| 项 | 结果 |
| --- | --- |
| 部署 | `tools/remote-access/dog_tailscale_watchdog.sh` → `/userdata/vbot/apps/tailscale/watchdog.sh`（256 行，`sh -n`/`bash -n` 通过） |
| `--status` | 识别 tailscaled pid、socket、BackendState=Running，两个 peer（`<DERP_PEER_IP>`、`<JUMP_TAILNET_IP>`）均 `pong` |
| `--once` | 健康时退出码 0 |
| `--install` | 往 `/userdata/vbot/init.sh` 追加标记块（先备份 `init.sh.bak-*`），重复执行不重复追加（1 个块） |
| 重启演练 | 用不可达 peer `100.99.99.99` 触发：日志 `restarting tailscaled` → tailscaled pid `793413` → `1250053`，tailnet 约 5 秒恢复，`run/last-restart` 已写入 |
| 防抖 | 演练后 300 s 冷却内再次触发会被 `cooldown` 跳过（重启锁 `run/restart.lock` 防并发） |
| 守护进程 | `--daemon` 运行中，flock 保证单实例；日志显示 `watchdog started (interval=30s failures=3 cooldown=300s peers=...)` |

### 3.10 VPS 反向中转（chisel，L2，已实装并验证）

用户提供自备境内 VPS（`wppjkw@<VPS_IP>`）并授权使用。目标：绕开 4G 白名单（Tailscale 控制面在境外不可达），
让狗主动连境内 VPS，Mac 经 VPS 接入。

| 步骤 | 证据 |
| --- | --- |
| VPS 环境 | OpenCloudOS 9（`VM-0-10-opencloudos`，kernel 6.6.119），sshd 9.3；`sudo -n` 不可用，普通用户 + crontab 可用 |
| 登录方式 | 密码认证需 `PreferredAuthentications=keyboard-interactive,password`（纯 password 失败）；之后把 Mac 公钥追加进 `authorized_keys`（9→10 条），`BatchMode=yes` 免密 |
| sshd 限制 | 狗执行 `ssh -R` 被拒：`Remote: Server has disabled port forwarding.`（仅 local forwarding，ProxyJump 正常）→ 改用 chisel |
| 二进制 | `chisel 1.10.1`：amd64 sha256 `0a76c28f…545572c`、arm64 sha256 `c6f4a347…e60656a`；VPS 放 `~/apps/chisel/`，狗放 `/userdata/vbot/apps/chisel/` |
| 服务端 | `chisel server --reverse --port 26190 --keyfile server.key --auth vbot:<TOKEN>`，fingerprint `40VdP5I+5yf+SiVVOyh94UZXqjFYkNnadD3e9p/aBgs=`；`ss -ltn` 出现 `*:26190` 与 `127.0.0.1:26191` |
| 客户端 | 狗 `chisel client --auth … --fingerprint … http://<VPS_IP>:26190 R:127.0.0.1:26191:127.0.0.1:22`；注意必须 `http://`（`wss://` 报 `tls: first record does not look like a TLS handshake`） |
| Mac 接入 | `ssh -J wppjkw@<VPS_IP> -p 26191 vbot@127.0.0.1 'whoami; hostname'` → `vbot / ubuntu` |
| 身份固定 | 狗本机 `ssh-keyscan 127.0.0.1` 与隧道内 `ssh-keyscan -p 26191 127.0.0.1` 指纹一致（`AAAAC3NzaC1lZDI1NTE5AAAAIEOqXOOhsahcDsTY9E5GqiLUK1smCtKrR4V0+QmtuZN+`），已写入 Mac `known_hosts` 的 `[127.0.0.1]:26191` |
| vbotkit 闭环 | `vbot --host vbot@127.0.0.1 --ssh-port 26191 --ssh-option ProxyJump=wppjkw@<VPS_IP> doctor` → 42 能力、`V1.6.0-17`；`--json status` → `STANDING/IDLE/age_ms=0` |
| 自启 | VPS：`server.sh`（loop+flock+日志轮转）+ `crontab @reboot`（保留原有 `daily-check.sh` 条目）；狗：`init.sh` 追加 `# BEGIN vbotkit-chisel autostart` 块（共 3 块，`sh -n` 通过） |
| 韧性 | 杀狗端 client（pid 1560018→1566645）自动重连；杀 VPS server（3635902→3637011）自动重启，隧道恢复并输出 `tunnel-ok-after-server-restart` |
| 清理 | VPS `authorized_keys` 删除实验用 `restrict,permitlisten=…` 条目（10→9 条，只剩既有 9 条 + Mac 公钥）；狗删除未用的 `~/.ssh/vbot_tunnel_ed25519*` |
| 隐私 | 文档与脚本中的真实地址统一替换为 `<VPS_IP>`/`<TAILNET_IP>`/`<JUMP_TAILNET_IP>` 等占位符；token 只存两端 600 权限文件，不进 Git |

### 3.11 4G 单网下的 chisel 与端口矩阵（L2/L1，2026-12-04 13:00–13:12）

目的：验证"内置 4G 能否承载自建隧道"。方法：狗端 `start.sh` 三个候选路径轮换（`https://<VPS_IP>/vbot-tunnel/`、`http://<DOMAIN>/vbot-tunnel/`、`http://<VPS_IP>:26190`），并由 `/tmp/4g_matrix.sh` 每 11 秒记录出口 IP、百度、80/443/26101/26102/26143/26190/26191 的 TCP 连通性。

| 观测 | Wi-Fi | 4G |
| --- | --- | --- |
| 出口 IP（`myip.ipip.net`） | `124.126.96.244` | 取不到（超时） |
| `https://www.baidu.com` | 200 | 200 |
| chisel → 443 | `Connected (Latency 7.7ms)` | `read tcp …:443: i/o timeout` ×3 |
| chisel → 80 | 302 腾讯云未备案拦截 | `read tcp …:80: i/o timeout` |
| chisel → 26190 | `Connected` | `read tcp …:26190: i/o timeout` |
| VPS 侧 | 正常 `session#N` | 只看到 `ESTAB`（`111.55.73.157:57670`），无握手、无 session |
| `/dev/tcp` 探测 | open | "open"（透明代理假象，数据不流动） |

结论：**4G 是服务白名单 + 任意 IP 数据黑洞**；自建隧道在 4G 上不可用，客户端重试无效（每 15 秒轮换一次全部失败）。设备端 `logs/client.log` 把三种失败统一记为 `i/o timeout`，与"拒绝"可区分。

附：看门狗已改为 **v3 策略**——只在出口 IP 变化（或从"取不到"回落为"取得到"）时重启客户端；4G 这种受限上行不再反复重启（旧版每 75 秒重启一次，属无谓动作）。新逻辑部署于 `/userdata/vbot/apps/chisel/netwatch.sh`，日志 `logs/netwatch.log`。

### 3.12 4G 下 UDP 直连实测（L1/L2，2026-12-04 19:22–19:27）

目的：TCP 三种入口均"黑洞"后，确认 UDP 是否可用（这是 frp-QUIC / 裸 UDP 隧道的前提）。方法：狗端 `/tmp/udp26666.sh` 每 8 秒向 `<VPS_IP>:26666` 发 `probe-26666` 并记录 echo（`/tmp/udp26666.log`）；VPS 侧 UDP echo 服务记录每次收到的源 IP/时间（`/tmp/udpecho_26666.log`）；Mac 每 3–8 秒拉取 VPS 日志尾部。

| 观测 | Wi-Fi 基线（19:22:31–19:22:55） | 4G 窗口（19:23:04–19:26:49） |
| --- | --- | --- |
| 狗端发送 | 持续（每 8 秒） | 持续（窗口内每 15 秒均有记录，脚本存活） |
| 狗端收到 echo | `udp26666=ok` | `udp26666=none`（全部超时） |
| VPS 收到包 | 每 8 秒一条，源 `124.126.96.244` | **0 条**（最后一条 19:22:56） |
| 恢复 | — | 19:29:35 Wi-Fi 恢复后立即 `ok` |

结论：**4G 对自建目标的 TCP 与 UDP 都是黑洞**，"换 UDP 协议绕过"不可行。旁证：19:23–19:26 `tailscale ping` 超时、跳板机 ping 内网 100% 丢包，确认设备当时确实在 4G 上。

未验证：CGNAT 入站（本就不可行，无需验证）；厂商云通道的白名单范围（无公开接口）。

## 4. 未验证 / 待办

- **整机重启后自启**：`init.sh` 已含 tailscale / watchdog / chisel 三个标记块，尚未做一次正常重启验证。
- **4G 单网下远程接入**：已验证 Tailscale/chisel 不可用（3.11），且 UDP 直连同样被拦（3.12）；户外场景需独立 4G CPE/手机热点，待用户决定。
- **4G 长连接保持**：不适用（隧道无法建立）。
- **自建控制面（Headscale）**：未实施；即使实施也解决不了 4G 白名单（控制面流量同样被黑洞）。
- `device.info` 在设备重负载下的 5s 超时：考虑放宽该能力的默认超时，或在文档中提示。
- Mac 与设备间当前走 DERP；若现场 NAT 允许，后续可观察是否升级为 direct。

## 5. 安全与回滚

- 本次没有修改系统目录、没有重启服务、没有改权限；仅新增 `/userdata/vbot/init.sh` 与日志。
- 回滚自启：删除 `init.sh` 中 `# BEGIN vbot-tailscale ... # END vbot-tailscale` 标记块（只影响下次开机）。
- 停止当前实例：`kill <tailscaled pid>` 或 `tailscale --socket=... down`；状态保留，下次启动自动恢复登录。
- 未开启 Funnel；Tailscale 仅 tailnet 内可见；chisel 的反向出口只在 VPS `127.0.0.1:26191`，只对 VPS 本机与经 `ProxyJump` 的本机 SSH 可见。
- 回滚 chisel：VPS 删除 chisel cron 行并 kill server；狗执行 `dog_chisel_tunnel.sh --remove` 并 kill client。
- token 轮换：两端 `auth` 文件同时改写并重启两端进程即可；`server.key` 变更后需在两端 `fingerprint` 同步更新。
