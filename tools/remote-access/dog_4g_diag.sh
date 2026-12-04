#!/bin/sh
# Forward-link diagnostic for the Wi-Fi -> 4G transition (device side, read-only).
#
# Run detached BEFORE turning the dog's Wi-Fi off, let it run ~10 minutes, read the log.
# It answers: does the dog keep a default route / public egress? does tailscaled keep a
# control connection and a DERP path? can it ping the owner's tailnet peers?
#
#   setsid nohup /bin/sh /tmp/4g_diag.sh </dev/null >/dev/null 2>&1 &
#   tail -f /tmp/4g_diag.log
#
# Optional: --minutes N (default 10) --peers "100.127.233.70 100.67.103.118" --interval S (10)
set -u

BASE=/userdata/vbot/apps/tailscale
TS=$(ls "$BASE"/tailscale_*_arm64/tailscale 2>/dev/null | head -1)
SOCK="$BASE/run/tailscaled.sock"
OUT=${VBOT_4G_DIAG_LOG:-/tmp/4g_diag.log}
MINUTES=10
INTERVAL=10
PEERS="100.127.233.70 100.67.103.118"

while [ $# -gt 0 ]; do
    case $1 in
        --minutes) MINUTES=$2; shift ;;
        --interval) INTERVAL=$2; shift ;;
        --peers) PEERS=$2; shift ;;
        --out) OUT=$2; shift ;;
        -h|--help) sed -n '2,14p' "$0"; exit 0 ;;
        *) echo "unknown option: $1" >&2; exit 2 ;;
    esac
    shift
done

jget() { sed -n "s/.*\"$1\": \"\([^\"]*\)\".*/\1/p" | head -1; }
jget_bool() { sed -n "s/.*\"$1\": \(true\|false\).*/\1/p" | head -1; }

public_ip() {
    ip=$(curl -s --max-time 5 https://api.ipify.org 2>/dev/null)
    [ -n "$ip" ] || ip=$(curl -s --max-time 5 https://ifconfig.me 2>/dev/null)
    printf '%s' "${ip:-?}"
}

: >"$OUT"
printf '# start %s  minutes=%s interval=%s peers=%s\n' "$(date '+%Y-%m-%dT%H:%M:%S%z')" "$MINUTES" "$INTERVAL" "$PEERS" >>"$OUT"

loops=$((MINUTES * 60 / INTERVAL))
i=0
while [ $i -lt "$loops" ]; do
    i=$((i + 1))
    ts=$(date '+%H:%M:%S')
    iface=$(ip route get 1.1.1.1 2>/dev/null | sed -n 's/.*dev \([^ ]*\).*/\1/p' | head -1)
    src=$(ip route get 1.1.1.1 2>/dev/null | sed -n 's/.*src \([^ ]*\).*/\1/p' | head -1)
    pubip=$(public_ip)
    http=$(curl -s -o /dev/null -w '%{http_code}' --max-time 6 https://www.baidu.com 2>/dev/null || echo 000)
    stjson=$("$TS" --socket="$SOCK" status --json 2>/dev/null)
    backend=$(printf '%s' "$stjson" | jget BackendState)
    online=$(printf '%s' "$stjson" | jget_bool Online)
    relay=$(printf '%s' "$stjson" | jget Relay)
    peers_online=$(printf '%s' "$stjson" | grep -c '"Online": true' 2>/dev/null | tr -d "\n")
    peers_online=${peers_online:-0}
    tpid=$(pgrep -f 'tailscale_.*/tailscaled' | head -1)
    path=""
    for p in $PEERS; do
        line=$("$TS" --socket="$SOCK" ping -c 1 --timeout 5s "$p" 2>&1 | tail -n 1)
        case $line in
            *"pong from"*) path="$path $p=pong" ;;
            *"timed out"*|*"no reply"*) path="$path $p=none" ;;
            *) path="$path $p=?" ;;
        esac
    done
    printf '%s iface=%s src=%s pub=%s http=%s backend=%s self_online=%s relay=%s peers_online=%s ts_pid=%s%s\n' \
        "$ts" "${iface:-?}" "${src:-?}" "$pubip" "$http" "${backend:-?}" "${online:-?}" "${relay:-?}" \
        "$peers_online" "${tpid:-?}" "$path" >>"$OUT"
    if [ $((i % 6)) -eq 0 ]; then
        {
            printf '%s -- netcheck --\n' "$ts"
            "$TS" --socket="$SOCK" netcheck 2>&1 | grep -E 'UDP|IPv4|Nearest DERP|cn-bj|hkg' | head -6
        } >>"$OUT" 2>&1
    fi
    sleep "$INTERVAL"
done
printf '# done %s\n' "$(date '+%Y-%m-%dT%H:%M:%S%z')" >>"$OUT"
