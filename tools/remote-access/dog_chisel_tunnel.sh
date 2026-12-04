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
REMOTE="127.0.0.1:26191"
AUTH=""
FPR=""
RUN=0
INSTALL=0
REMOVE=0
STATUS=0
INIT=/userdata/vbot/init.sh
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
  exec "$BIN" client --auth "$AUTH" --fingerprint "$FPR" "http://$VPS:$PORT" "R:$REMOTE:127.0.0.1:22"
fi

[ "$INSTALL" = 1 ] || { echo "预演：将写入 $APP/{start.sh,auth,fingerprint} 并安装 init.sh 自启块；确认后加 --install"; exit 0; }
[ -n "$AUTH" ] && printf '%s' "$AUTH" >"$APP/auth"
[ -n "$FPR" ] && printf '%s' "$FPR" >"$APP/fingerprint"
chmod 600 "$APP/auth" "$APP/fingerprint" 2>/dev/null || true

cat >"$APP/start.sh" <<EOF
#!/bin/bash
set -u
APP=$APP
exec 9>"\$APP/run/client.lock"
flock -n 9 || exit 0
[ -f "\$APP/logs/client.log" ] && [ "\$(wc -c <"\$APP/logs/client.log")" -gt 524288 ] && mv "\$APP/logs/client.log" "\$APP/logs/client.log.1"
while :; do
  "\$APP/chisel" client --auth "\$(cat "\$APP/auth")" --fingerprint "\$(cat "\$APP/fingerprint")" \\
    "http://$VPS:$PORT" "R:$REMOTE:127.0.0.1:22" >>"\$APP/logs/client.log" 2>&1
  echo "\$(date -u +%FT%TZ) chisel exited rc=\$?; retry in 5s" >>"\$APP/logs/client.log"
  sleep 5
done
EOF
chmod +x "$APP/start.sh"
bash -n "$APP/start.sh"

if [ ! -f "$INIT" ]; then printf '#!/bin/sh\n' >"$INIT"; fi
if ! grep -qF "$BEGIN" "$INIT"; then
  cp -p "$INIT" "$INIT.bak-$(date +%Y%m%d-%H%M%S)"
  { echo "$BEGIN"; echo "nohup /bin/bash $APP/start.sh </dev/null >>$APP/logs/startup.log 2>&1 &"; echo "$END"; } >>"$INIT"
  sh -n "$INIT"
  echo "已安装自启块"
else
  echo "自启块已存在，未重复追加"
fi
nohup /bin/bash "$APP/start.sh" </dev/null >>"$APP/logs/startup.log" 2>&1 &
echo "已启动；Mac 上验证：ssh -J <user>@$VPS -p ${REMOTE##*:} vbot@127.0.0.1"
