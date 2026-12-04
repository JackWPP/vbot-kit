#!/usr/bin/env bash
# 机器狗侧 chisel 客户端：主动反连 VPS，把狗的 127.0.0.1:22 暴露为 VPS 的 127.0.0.1:<remote-port>。
#
# 为什么不用 `ssh -R`：云主机 sshd 常设成 AllowTcpForwarding local（ProxyJump 可用），
# 禁掉 remote forwarding，`ssh -R` 会失败；chisel 走 WebSocket，不受此限。
#
# 用法（在狗上）：
#   ./dog_chisel_tunnel.sh --vps <VPS_IP> --fingerprint <FPR> --auth vbot:<TOKEN> --run
#   ./dog_chisel_tunnel.sh --vps <VPS_IP> --fingerprint <FPR> --auth vbot:<TOKEN> --install
#   ./dog_chisel_tunnel.sh --status | --remove
#
# 安装后：/userdata/vbot/apps/chisel/{start.sh,auth,fingerprint} + init.sh 自启块；
# 崩溃 5 秒重试、日志 512KB 轮转、flock 单实例。
# 之后在 Mac 上：ssh -J <user>@<VPS_IP> -p <remote-port> vbot@127.0.0.1
set -euo pipefail

APP="${CHISEL_HOME:-/userdata/vbot/apps/chisel}"
VPS=""
PORT=26190
TUNNEL_PATH=/vbot-tunnel/
DOMAIN=${VBOT_TUNNEL_DOMAIN:-api.wppjkw.online}
REMOTE="127.0.0.1:26191"
AUTH=""
FPR=""
RUN=0
INSTALL=0
REMOVE=0
STATUS=0
INIT="${VBOT_INIT:-/userdata/vbot/init.sh}"
BEGIN='# BEGIN vbotkit-chisel autostart'
END='# END vbotkit-chisel autostart'

while [ $# -gt 0 ]; do
  case "$1" in
    --app) APP="$2"; shift 2 ;;
    --vps) VPS="$2"; shift 2 ;;
    --port) PORT="$2"; shift 2 ;;
    --remote) REMOTE="$2"; shift 2 ;;
    --auth) AUTH="$2"; shift 2 ;;
    --fingerprint) FPR="$2"; shift 2 ;;
    --tunnel-domain) DOMAIN="$2"; shift 2 ;;
    --tunnel-path) TUNNEL_PATH="$2"; shift 2 ;;
    --run) RUN=1; shift ;;
    --install) INSTALL=1; shift ;;
    --remove) REMOVE=1; shift ;;
    --status) STATUS=1; shift ;;
    -h|--help) sed -n '2,20p' "$0"; exit 0 ;;
    *) echo "未知参数: $1" >&2; exit 2 ;;
  esac
done

BIN="$APP/chisel"
if [ "$STATUS" = 1 ]; then
  echo "app    : $APP"
  echo "client : $(ps -eo pid,args | awk -v p="$BIN" 'index($0,p) && / client / {print $1; exit}' || true)"
  echo "init   : $(grep -c "$BEGIN" "$INIT" 2>/dev/null || echo 0) block(s)"
  echo "log    : $( [ -f "$APP/logs/client.log" ] && tail -1 "$APP/logs/client.log" || echo none)"
  exit 0
fi

if [ "$REMOVE" = 1 ]; then
  pids=$(ps -eo pid,args | awk -v p="$BIN" 'index($0,p) && / client / {print $1}')
  [ -n "$pids" ] && kill $pids 2>/dev/null || true
  if [ -f "$INIT" ] && grep -qF "$BEGIN" "$INIT"; then
    cp -p "$INIT" "$INIT.bak-$(date +%Y%m%d-%H%M%S)"
    tmp=$(mktemp)
    awk -v b="$BEGIN" -v e="$END" '$0==b{skip=1;next} $0==e{skip=0;next} skip!=1{print}' "$INIT" >"$tmp"
    sh -n "$tmp" && cat "$tmp" >"$INIT"
    rm -f "$tmp"
    echo "已移除自启块（$INIT）"
  fi
  exit 0
fi

[ -x "$BIN" ] || { echo "缺少 $BIN（下载 chisel linux-arm64 放到该路径）" >&2; exit 1; }
[ -n "$VPS" ] || { echo "必须指定 --vps <IP>" >&2; exit 2; }
case "$PORT$REMOTE" in *[!0-9.:]*) echo "端口/remote 格式不对" >&2; exit 2 ;; esac
mkdir -p "$APP/logs" "$APP/run"
chmod 700 "$APP" 2>/dev/null || true

if [ "$RUN" = 1 ]; then
  [ -n "$AUTH" ] && [ -n "$FPR" ] || { echo "--run 需要 --auth 与 --fingerprint" >&2; exit 2; }
  exec "$BIN" client --auth "$AUTH" --fingerprint "$FPR" --keepalive 10s --tls-skip-verify \
    "https://$VPS$TUNNEL_PATH" "R:$REMOTE:127.0.0.1:22"
fi

[ "$INSTALL" = 1 ] || { echo "预演：将写入 $APP/{start.sh,auth,fingerprint} 并安装 init.sh 自启块；确认后加 --install"; exit 0; }
[ -n "$AUTH" ] && printf '%s' "$AUTH" >"$APP/auth"
[ -n "$FPR" ] && printf '%s' "$FPR" >"$APP/fingerprint"
chmod 600 "$APP/auth" "$APP/fingerprint" 2>/dev/null || true

cat >"$APP/start.sh" <<EOF
#!/bin/sh
# chisel client supervisor (endpoint rotation with bounded retries).
# Why bounded retries + rotation: chisel retries a single URL forever by default,
# so a dead endpoint would never fall through to the next candidate.
set -u
DIR=\$(CDPATH= cd -- "\$(dirname -- "\$0")" && pwd)
VPS=\${VBOT_TUNNEL_VPS:-$VPS}
DOMAIN=\${VBOT_TUNNEL_DOMAIN:-$DOMAIN}
PATH_WS=\${VBOT_TUNNEL_PATH:-$TUNNEL_PATH}
LOG="\$DIR/logs/client.log"
mkdir -p "\$DIR/logs" "\$DIR/run"
exec 9>"\$DIR/run/client.lock"
flock -n 9 || exit 0
log() { echo "\$(date -u +%Y-%m-%dT%H:%M:%SZ) \$*" >> "\$LOG"; }
rotate() {
    [ -f "\$LOG" ] && [ "\$(wc -c < "\$LOG")" -gt 524288 ] || return 0
    [ -f "\$LOG.1" ] && rm -f "\$LOG.1"
    mv "\$LOG" "\$LOG.1"
}
attempt=0
while :; do
    rotate
    attempt=\$((attempt + 1))
    case \$((attempt % 3)) in
        1) URL="https://\$VPS\$PATH_WS"; EXTRA="--tls-skip-verify" ;;
        2) URL="http://\$DOMAIN\$PATH_WS"; EXTRA="" ;;
        0) URL="http://\$VPS:$PORT"; EXTRA="" ;;
    esac
    log "starting (attempt \$attempt): \$URL"
    # shellcheck disable=SC2086
    "\$DIR/chisel" client --auth "\$(cat "\$DIR/auth")" --fingerprint "\$(cat "\$DIR/fingerprint")" \
        --keepalive 10s --max-retry-count 2 --max-retry-interval 5s \$EXTRA "\$URL" \
        "R:$REMOTE:127.0.0.1:22" >> "\$LOG" 2>&1
    log "client exited rc=\$?"
    sleep 4
done
EOF
cat >"$APP/netwatch.sh" <<EOF
#!/bin/sh
# Network watchdog for the pinned chisel reverse tunnel.
#
# Only restarts the client when the observed egress IP changes (or when it comes
# back after an uplink where no IP was observable). A restricted uplink (e.g. the
# vendor 4G SIM: whitelisted domains only, arbitrary IP:port blackholed) cannot be
# fixed by restarts, so no periodic restarts happen.
set -u
APP=$APP
INTERVAL=\${INTERVAL:-20}
UNKNOWN_REPORT_S=\${UNKNOWN_REPORT_S:-300}
LOG="\$APP/logs/netwatch.log"
STATE="\$APP/run/egress.state"
mkdir -p "\$APP/run" "\$APP/logs" 2>/dev/null || true
say() { printf '%s %s\n' "\$(date -u +%Y-%m-%dT%H:%M:%SZ)" "\$*" >> "\$LOG" 2>/dev/null || true; }
get_ip() {
    curl -4 -s --max-time 6 https://myip.ipip.net 2>/dev/null \
        | sed -n 's/^.*IP[：:][[:space:]]*\([0-9][0-9.]*\).*$/\1/p' | head -1
}
restart_client() {
    pid=\$(pgrep -f "^\$APP/chisel client" 2>/dev/null | head -1)
    if [ -n "\$pid" ]; then
        say "restarting client (uplink change, pid=\$pid)"
        kill "\$pid" 2>/dev/null
    fi
    if ! pgrep -f "^/bin/sh \$APP/start.sh" >/dev/null 2>&1; then
        say "start.sh not running, restarting it"
        ( cd "\$APP" && nohup /bin/sh "\$APP/start.sh" >/dev/null 2>&1 & ) </dev/null
    fi
}
say "watchdog start (interval=\${INTERVAL}s)"
unknown_since=0
while :; do
    ip=\$(get_ip 2>/dev/null || true)
    last=""
    [ -f "\$STATE" ] && last=\$(cat "\$STATE" 2>/dev/null || true)
    if [ -z "\$ip" ]; then
        now=\$(date +%s)
        if [ "\$unknown_since" = 0 ]; then unknown_since=\$now; fi
        if [ \$((now - unknown_since)) -ge "\$UNKNOWN_REPORT_S" ]; then
            say "egress IP unknown for >\${UNKNOWN_REPORT_S}s (restricted uplink?) - waiting"
            unknown_since=\$now
        fi
    else
        if [ "\$ip" != "\$last" ]; then
            if [ -n "\$last" ]; then say "egress IP changed: \${last} -> \${ip}"; else say "egress IP known again: \${ip}"; fi
            printf '%s\n' "\$ip" > "\$STATE"
            restart_client
        fi
        unknown_since=0
    fi
    sleep "\$INTERVAL"
done
EOF
chmod +x "$APP/start.sh" "$APP/netwatch.sh"
bash -n "$APP/start.sh"
sh -n "$APP/netwatch.sh"

if [ ! -f "$INIT" ]; then printf '#!/bin/sh\n' >"$INIT"; fi
if ! grep -qF "$BEGIN" "$INIT"; then
  cp -p "$INIT" "$INIT.bak-$(date +%Y%m%d-%H%M%S)"
  { echo "$BEGIN"; echo "nohup /bin/bash $APP/start.sh </dev/null >>$APP/logs/startup.log 2>&1 &"; echo "nohup /bin/sh $APP/netwatch.sh </dev/null >>$APP/logs/startup.log 2>&1 &"; echo "$END"; } >>"$INIT"
  sh -n "$INIT"
  echo "已安装自启块"
else
  echo "自启块已存在，未重复追加"
fi
nohup /bin/bash "$APP/start.sh" </dev/null >>"$APP/logs/startup.log" 2>&1 &
nohup /bin/sh "$APP/netwatch.sh" </dev/null >>"$APP/logs/startup.log" 2>&1 &
echo "已启动；Mac 上验证：ssh -J <user>@$VPS -p ${REMOTE##*:} vbot@127.0.0.1"
