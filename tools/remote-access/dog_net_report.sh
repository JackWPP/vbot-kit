#!/usr/bin/env bash
# 在机器狗上运行（ssh vbot@<ip> 'bash -s' < dog_net_report.sh）。
# 只读：不修改网络、不启动服务、不安装任何东西。用于判断 4G/物联网是否可用、
# 以及是否具备远程接入条件（IPv6、出网、可写目录、ssh 服务、tailscale 现状）。
#
# 退出码：0 = 报告完成（不代表 4G 可用）；2 = 缺少基础命令。
set -uo pipefail

section() { printf '\n== %s ==\n' "$1"; }

section "host"
hostname 2>/dev/null || true
uname -a 2>/dev/null || true
printf 'uptime: %s\n' "$(uptime 2>/dev/null || echo n/a)"

section "ipv4"
ip -4 -br addr 2>/dev/null || ifconfig 2>/dev/null | head -40

section "ipv6"
ip -6 -br addr 2>/dev/null | head -20 || true
printf 'global v6: '
ip -6 addr 2>/dev/null | grep -c "inet6 2\|inet6 3" || true

section "routes"
ip route 2>/dev/null | head -10 || true

section "default egress (bounded)"
for target in 223.5.5.5 1.1.1.1 www.baidu.com; do
  if ping -c 1 -W 2 "$target" >/dev/null 2>&1; then
    echo "ping $target: ok"
  else
    echo "ping $target: fail"
  fi
done
if command -v curl >/dev/null 2>&1; then
  echo -n "curl http code: "
  timeout 8 curl -s -o /dev/null -w '%{http_code}\n' https://www.baidu.com 2>/dev/null || echo fail
  echo -n "public ip (v4, best effort): "
  timeout 8 curl -s --max-time 6 https://api.ipify.org 2>/dev/null || echo unknown
  echo -n "public ip (v6, best effort): "
  timeout 8 curl -6 -s --max-time 6 https://ifconfig.co 2>/dev/null || echo unknown
fi

section "interfaces / modem hints"
ls -d /sys/class/net/* 2>/dev/null | xargs -n1 basename 2>/dev/null | tr '\n' ' '; echo
lsusb 2>/dev/null | grep -iE "modem|quectel|ec20|ec25|rm500|sim|4g|lte|wwan" || echo "lsusb: 无匹配（可能无 lsusb 或模组走 PCIe）"
command -v mmcli >/dev/null 2>&1 && mmcli -L 2>/dev/null || echo "mmcli: 不可用"
ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | head -5 || true

section "ssh service"
(ss -ltnp 2>/dev/null || netstat -ltn 2>/dev/null) | grep -E ":22\b" | head -3 || echo "ssh listen: 未发现 :22（可能无权限查看）"

section "writable / autostart locations"
for p in /userdata/vbot /userdata /tmp; do
  if [ -d "$p" ] && [ -w "$p" ]; then echo "$p: writable"; else echo "$p: not writable/missing"; fi
done
ls -la /userdata/vbot 2>/dev/null | head -8 || true

section "existing overlay / tunnel"
if command -v tailscale >/dev/null 2>&1; then
  tailscale status 2>&1 | head -5
else
  found=0
  for d in /userdata/vbot/apps/tailscale /userdata/vbot/tailscale; do
    [ -d "$d" ] || continue
    bin="$(ls -d "$d"/tailscale_*_arm64/tailscale "$d"/bin/tailscale 2>/dev/null | head -1)"
    [ -n "$bin" ] || continue
    found=1
    echo "tailscale: 安装于 $bin（不在 PATH）"
    sock="$(ls "$d"/run/tailscaled.sock "$d"/tailscaled.sock 2>/dev/null | head -1)"
    if [ -n "$sock" ] && [ -S "$sock" ]; then
      "$bin" --socket="$sock" status 2>&1 | head -5
    else
      echo "  tailscaled: 未运行（找不到 socket）"
    fi
  done
  [ "$found" = "1" ] || echo "tailscale: not installed"
fi
command -v autossh >/dev/null 2>&1 && echo "autossh: present" || echo "autossh: absent"
pgrep -a -u "$(id -un)" -f tailscaled 2>/dev/null | head -3 || true
ip -br addr 2>/dev/null | grep -iE "tailscale|wg|tun|zt" || echo "overlay iface: none"

section "privilege"
id
sudo -n true 2>/dev/null && echo "sudo: passwordless" || echo "sudo: unavailable/non-interactive denied"

echo
echo "报告完成：以上为只读观察，不代表任何配置已修改。"
