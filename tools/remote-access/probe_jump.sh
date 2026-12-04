#!/usr/bin/env bash
# 在店内跳板机（与机器狗同一局域网、或同一 Tailscale tailnet）上运行。
# 只做有界探测：给定候选地址的 ping/ARP/SSH + Tailscale 节点状态，不做网段扫描。
#
# 用法：
#   ./probe_jump.sh                      # 用默认候选 <DEVICE_LAN_IP> + tailnet 节点名
#   ./probe_jump.sh --ip <DEVICE_LAN_IP>   # 指定候选地址（可重复）
#   ./probe_jump.sh --peer vbot-bighead  # 指定 Tailscale 节点名（可重复）
#   ./probe_jump.sh --json               # 机器可读输出
#
# 退出码：0 = 至少一条在线证据；1 = 全部离线；2 = 参数/环境错误。
set -euo pipefail

IPS=()
PEERS=()
JSON=0

while [ $# -gt 0 ]; do
  case "$1" in
    --ip) IPS+=("$2"); shift 2 ;;
    --peer) PEERS+=("$2"); shift 2 ;;
    --json) JSON=1; shift ;;
    -h|--help) sed -n '2,12p' "$0"; exit 0 ;;
    *) echo "未知参数: $1" >&2; exit 2 ;;
  esac
done

[ "${#IPS[@]}" -gt 0 ] || IPS=("<DEVICE_LAN_IP>")
[ "${#PEERS[@]}" -gt 0 ] || PEERS=("vbot-bighead")

TS_STATUS=""
if command -v tailscale >/dev/null 2>&1; then
  TS_STATUS="$(tailscale status 2>&1 || true)"
fi

found=0
rows=()

# ---- Tailscale 节点 ----
for peer in "${PEERS[@]}"; do
  line="$(printf '%s\n' "$TS_STATUS" | grep -i -- "$peer" | head -1 || true)"
  if [ -z "$line" ]; then
    rows+=("tailscale:$peer|unknown|节点未出现在 tailscale status 中")
  elif printf '%s' "$line" | grep -qi "offline"; then
    rows+=("tailscale:$peer|offline|$line")
  else
    rows+=("tailscale:$peer|online|$line")
    found=1
  fi
done

# ---- 局域网地址 ----
for ip in "${IPS[@]}"; do
  if ping -c 1 -W 1 "$ip" >/dev/null 2>&1; then
    state=online
    found=1
  else
    state=offline
  fi
  neigh="$(ip neigh show "$ip" 2>/dev/null | head -1 || true)"
  ssh_state="untried"
  if [ "$state" = "online" ]; then
    if timeout 5 ssh -o BatchMode=yes -o ConnectTimeout=4 -o StrictHostKeyChecking=accept-new \
        "vbot@$ip" 'whoami' >/dev/null 2>&1; then
      ssh_state="ok"
      found=1
    else
      ssh_state="failed"
    fi
  fi
  rows+=("lan:$ip|$state|arp=${neigh:-<empty>} ssh=$ssh_state")
done

if [ "$JSON" = "1" ]; then
  printf '{\n  "host": "%s",\n  "checked_at": "%s",\n  "online": %s,\n  "rows": [\n' \
    "$(hostname)" "$(date -Iseconds)" "$([ "$found" = "1" ] && echo true || echo false)"
  first=1
  for row in "${rows[@]}"; do
    IFS='|' read -r target state detail <<<"$row"
    [ "$first" = "1" ] || printf ',\n'
    first=0
    printf '    {"target": "%s", "state": "%s", "detail": %s}' \
      "$target" "$state" "$(printf '%s' "$detail" | python3 -c 'import json,sys; print(json.dumps(sys.stdin.read().strip()))')"
  done
  printf '\n  ]\n}\n'
else
  printf '%-28s %-8s %s\n' "TARGET" "STATE" "DETAIL"
  for row in "${rows[@]}"; do
    IFS='|' read -r target state detail <<<"$row"
    printf '%-28s %-8s %s\n' "$target" "$state" "$detail"
  done
fi

[ "$found" = "1" ] && exit 0 || exit 1
