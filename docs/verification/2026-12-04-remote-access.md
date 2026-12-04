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

## 4. 未验证 / 待办

- **重启后自启**：未重启设备，`init.sh` 是否被系统调用尚待一次正常重启验证。
- **4G 单网测试**：关闭店内 Wi-Fi（或带到户外）后 tailnet 是否仍在线、DERP 是否可用，待现场授权。
- `device.info` 在设备重负载下的 5s 超时：考虑放宽该能力的默认超时，或在文档中提示。
- Mac 与设备间当前走 DERP；若现场 NAT 允许，后续可观察是否升级为 direct。

## 5. 安全与回滚

- 本次没有修改系统目录、没有重启服务、没有改权限；仅新增 `/userdata/vbot/init.sh` 与日志。
- 回滚自启：删除 `init.sh` 中 `# BEGIN vbot-tailscale ... # END vbot-tailscale` 标记块（只影响下次开机）。
- 停止当前实例：`kill <tailscaled pid>` 或 `tailscale --socket=... down`；状态保留，下次启动自动恢复登录。
- 未开启 Funnel，未公开端口；Tailscale 仅 tailnet 内可见。
