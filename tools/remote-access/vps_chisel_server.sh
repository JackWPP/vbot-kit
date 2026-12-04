#!/usr/bin/env bash
# VPS 侧 chisel 中转服务：监听 <port>，接受机器狗的 reverse 隧道请求，
# 把狗的 127.0.0.1:22 暴露到本机 127.0.0.1:<remote-port>。
#
# 背景：很多云主机 sshd 只允许 AllowTcpForwarding local（ProxyJump 可用），
# 禁止 remote forwarding（`ssh -R` 会报 "Server has disabled port forwarding"），
# 所以用 chisel 的 reverse tunnel 代替 `ssh -R`。
#
# 用法（在 VPS 上，普通用户即可，无需 root）：
#   ./vps_chisel_server.sh --port 26190 --keygen              # 生成密钥并打印 fingerprint
#   ./vps_chisel_server.sh --port 26190 --auth vbot:TOKEN     # 前台运行（调试）
#   ./vps_chisel_server.sh --port 26190 --auth-file ./auth --install-cron
#   ./vps_chisel_server.sh --status | --stop
#
# 安全：绑定 0.0.0.0 但必须启用 --auth；通道本身再由 chisel 的 SSH 层加密，
# 客户端用 fingerprint 固定服务端身份。TOKEN 不要写进仓库。
set -euo pipefail

APP="${CHISEL_HOME:-$HOME/apps/chisel}"
PORT=26190
AUTH=""
AUTH_FILE=""
KEYFILE=""
KEYGEN=0
INSTALL_CRON=0
REMOVE_CRON=0
STATUS=0
STOP=0

while [ $# -gt 0 ]; do
  case "$1" in
    --app) APP="$2"; shift 2 ;;
    --port) PORT="$2"; shift 2 ;;
    --auth) AUTH="$2"; shift 2 ;;
    --auth-file) AUTH_FILE="$2"; shift 2 ;;
    --keyfile) KEYFILE="$2"; shift 2 ;;
    --keygen) KEYGEN=1; shift ;;
    --install-cron) INSTALL_CRON=1; shift ;;
    --remove-cron) REMOVE_CRON=1; shift ;;
    --status) STATUS=1; shift ;;
    --stop) STOP=1; shift ;;
    -h|--help) sed -n '2,20p' "$0"; exit 0 ;;
    *) echo "未知参数: $1" >&2; exit 2 ;;
  esac
done

mkdir -p "$APP/logs" "$APP/run"
BIN="$APP/chisel"
[ -x "$BIN" ] || { echo "缺少 $BIN（下载 chisel linux-amd64 放到该路径）" >&2; exit 1; }
KEYFILE="${KEYFILE:-$APP/server.key}"
AUTH_FILE="${AUTH_FILE:-$APP/auth}"

if [ "$KEYGEN" = 1 ]; then
  [ -f "$KEYFILE" ] || "$BIN" server --keygen "$KEYFILE" >/dev/null
  chmod 600 "$KEYFILE"
  echo "keyfile: $KEYFILE"
  rm -f "$APP/fingerprint"
  "$BIN" server --keyfile "$KEYFILE" --port "$PORT" --auth "vbot:$(head -c 16 /dev/urandom | base64 | tr -d '/+=')" \
    >>"$APP/logs/keygen.log" 2>&1 &
  sleep 2
  pkill -f "chisel server --keyfile $KEYFILE" 2>/dev/null || true
  fp=$(grep -o 'Fingerprint [^ ]*' "$APP/logs/keygen.log" | tail -1 | awk '{print $2}')
  [ -n "$fp" ] && printf '%s\n' "$fp" >"$APP/fingerprint"
  echo "fingerprint: ${fp:-<未取到>}"
  exit 0
fi

if [ "$STATUS" = 1 ]; then
  echo "app     : $APP"
  echo "pid     : $(pgrep -f "chisel server --reverse" | head -1 || echo none)"
  echo "listen  : $(ss -ltn 2>/dev/null | awk -v p=":$PORT" '$4 ~ p {print $4}' | head -1 || true)"
  echo "cron    : $(crontab -l 2>/dev/null | grep -c 'vps_chisel_server\|chisel/server.sh' || true)"
  exit 0
fi

if [ "$STOP" = 1 ]; then
  pkill -f "chisel server --reverse" 2>/dev/null || true
  echo "已停止 chisel server（cron 自启仍在，如需彻底停用加 --remove-cron）"
  exit 0
fi

if [ "$REMOVE_CRON" = 1 ]; then
  ( crontab -l 2>/dev/null | grep -v "chisel/server.sh" || true ) | crontab -
  echo "已移除 chisel 自启 cron"
  exit 0
fi

if [ -n "$AUTH" ]; then
  printf '%s' "$AUTH" >"$AUTH_FILE"
  chmod 600 "$AUTH_FILE"
fi
[ -s "$AUTH_FILE" ] || { echo "缺少 auth（--auth user:token 或 --auth-file）" >&2; exit 1; }
[ -f "$KEYFILE" ] || { echo "缺少 $KEYFILE（先 --keygen）" >&2; exit 1; }

if [ "$INSTALL_CRON" = 1 ]; then
  cp -p "$0" "$APP/server.sh" 2>/dev/null || true
  chmod +x "$APP/server.sh"
  line="@reboot /bin/bash $APP/server.sh --port $PORT --auth-file $AUTH_FILE --keyfile $KEYFILE >> $APP/logs/cron.log 2>&1"
  ( crontab -l 2>/dev/null | grep -v "chisel/server.sh" || true ; echo "$line" ) | crontab -
  echo "已安装 @reboot cron：$line"
  exit 0
fi

echo "启动 chisel server: 0.0.0.0:$PORT (auth file: $AUTH_FILE)"
exec "$BIN" server --reverse --port "$PORT" --keyfile "$KEYFILE" --auth "$(cat "$AUTH_FILE")"
