#!/usr/bin/env bash
# 在机器狗上以「用户态 + 非 root」方式安装并启动 Tailscale，让狗在任意网络
# （Wi-Fi 或自带 4G）下都能自动加入 tailnet，从任何地方 SSH。
#
# 运行位置：机器狗（经 SSH 执行，vbot 用户即可；不需要 root/sudo）。
# 级别：L2 设备写入（在 /userdata 下新增文件并启动用户态进程），执行前需要明确授权。
#
# 用法：
#   ./dog_tailscale_up.sh --check                 # 只看环境，不下载不启动
#   ./dog_tailscale_up.sh --from-file /tmp/tailscale_1.106.3_arm64.tgz
#                                                 # 狗上 DNS 不通时，从电脑拷来的包安装
#   ./dog_tailscale_up.sh                         # 安装并启动，打印登录 URL（浏览器确认）
#   ./dog_tailscale_up.sh --auth-key tskey-...    # 非交互登录（需要预先创建 Auth Key）
#   ./dog_tailscale_up.sh --status                # 查询当前状态
#   ./dog_tailscale_up.sh --stop                  # 停止 tailscaled（保留状态，可再次启动）
#
# 目录默认 /userdata/vbot/tailscale（可写、重启后仍在；自启见 dog_autostart.sh）。
# 退出码：0 = 已就绪/已登录；1 = 未就绪；2 = 参数或环境错误；3 = 安全门未通过。
set -euo pipefail

VERSION="${TS_VERSION:-1.106.3}"
BASE="${TS_DIR:-/userdata/vbot/tailscale}"
BIN="$BASE/bin"
STATE="$BASE/tailscaled.state"
SOCK="$BASE/tailscaled.sock"
LOG="$BASE/tailscaled.log"
SOCKS_PORT="${TS_SOCKS_PORT:-1055}"
HOSTNAME_ARG="${TS_HOSTNAME:-vbot-remote}"
AUTH_KEY="${TS_AUTH_KEY:-}"
PKG_SRC="${TS_PKG_FILE:-}"
ACTION="up"

sha_for() { # version -> sha256（只收录已知版本；未知版本必须显式 --sha256）
  case "$1" in
    1.106.3) echo "d02e91069fcb8cb6031cfc00d406db240905adc2f89d5937bd6a5d402ef4f2cb" ;;
    *) echo "" ;;
  esac
}
SHA=""

while [ $# -gt 0 ]; do
  case "$1" in
    --check) ACTION="check"; shift ;;
    --status) ACTION="status"; shift ;;
    --stop) ACTION="stop"; shift ;;
    --auth-key) AUTH_KEY="$2"; shift 2 ;;
    --from-file) PKG_SRC="$2"; shift 2 ;;
    --hostname) HOSTNAME_ARG="$2"; shift 2 ;;
    --dir) BASE="$2"; BIN="$BASE/bin"; STATE="$BASE/tailscaled.state"; SOCK="$BASE/tailscaled.sock"; LOG="$BASE/tailscaled.log"; shift 2 ;;
    --sha256) SHA="$2"; shift 2 ;;
    -h|--help) sed -n '2,18p' "$0"; exit 0 ;;
    *) echo "未知参数: $1" >&2; exit 2 ;;
  esac
done

arch="$(uname -m)"
case "$arch" in
  aarch64|arm64) TSARCH=arm64 ;;
  *) echo "不支持的架构: $arch（本脚本只针对机器狗 ARM64）" >&2; exit 2 ;;
esac

tailscale_bin() { [ -x "$BIN/tailscale" ] && echo "$BIN/tailscale"; }
socket_ready() { [ -S "$SOCK" ]; }
run_ts() { "$BIN/tailscale" --socket="$SOCK" "$@"; }

status_text() {
  if socket_ready && tailscale_bin >/dev/null; then
    run_ts status 2>&1 | head -20
  else
    echo "tailscaled 未运行（socket 不存在: $SOCK）"
  fi
}

case "$ACTION" in
  check)
    echo "arch: $arch"
    echo "dir: $BASE ($([ -w "$(dirname "$BASE")" ] && echo writable || echo NOT-writable))"
    echo "bin: $([ -x "$BIN/tailscaled" ] && echo present || echo absent)"
    echo "socket: $([ -S "$SOCK" ] && echo present || echo absent)"
    command -v curl >/dev/null 2>&1 && echo "curl: yes" || echo "curl: no"
    command -v wget >/dev/null 2>&1 && echo "wget: yes" || echo "wget: no"
    echo "os: $(. /etc/os-release 2>/dev/null && echo "$PRETTY_NAME" || uname -s)"
    # 常见的历史安装位置（例如 apps/tailscale/tailscale_1.x.y_arm64）
    for cand in /userdata/vbot/apps/tailscale; do
      if [ -d "$cand" ]; then
        echo "existing: $cand ($(ls -d "$cand"/tailscale_*_arm64 2>/dev/null | head -1 || echo 'no version dir'))"
      fi
    done
    exit 0
    ;;
  status)
    status_text
    exit 0
    ;;
  stop)
    if socket_ready; then
      run_ts down 2>/dev/null || true
    fi
    pkill -f "$BASE/bin/tailscaled" 2>/dev/null || true
    echo "已停止 tailscaled（状态保留在 $STATE，下次启动自动恢复登录）。"
    exit 0
    ;;
  up) : ;;
esac

# ---- 安全门：不覆盖已有安装，不做破坏性操作 ----
[ -w "$(dirname "$BASE")" ] || { echo "目录不可写: $(dirname "$BASE")" >&2; exit 3; }
mkdir -p "$BIN"

# ---- 下载与校验 ----
if [ ! -x "$BIN/tailscaled" ] || [ ! -x "$BIN/tailscale" ]; then
  [ -n "$SHA" ] || SHA="$(sha_for "$VERSION")"
  [ -n "$SHA" ] || { echo "未知版本 $VERSION 且未提供 --sha256" >&2; exit 3; }
  if [ -n "$PKG_SRC" ]; then
    [ -r "$PKG_SRC" ] || { echo "找不到安装包: $PKG_SRC" >&2; exit 3; }
    echo "从本地安装包复制: $PKG_SRC"
    cp "$PKG_SRC" "$BASE/pkg.tgz"
  else
    URL="https://pkgs.tailscale.com/stable/tailscale_${VERSION}_${TSARCH}.tgz"
    echo "下载 $URL（若狗上 DNS 解析失败，改用 --from-file）"
    if command -v curl >/dev/null 2>&1; then
      curl -fL --max-time 600 -o "$BASE/pkg.tgz" "$URL"
    else
      wget -q -O "$BASE/pkg.tgz" "$URL"
    fi
  fi
  echo "$SHA  $BASE/pkg.tgz" | sha256sum -c - >/dev/null || {
    echo "校验和失败，已中止（可能下载被截断或被篡改）" >&2
    rm -f "$BASE/pkg.tgz"
    exit 3
  }
  tar -xzf "$BASE/pkg.tgz" -C "$BIN" --strip-components=1
  rm -f "$BASE/pkg.tgz"
fi

"$BIN/tailscaled" --version | head -1 || true

# ---- 启动 tailscaled（用户态，无需 root/TUN） ----
if ! socket_ready; then
  mkdir -p "$BASE"
  nohup "$BIN/tailscaled" \
    --tun=userspace-networking \
    --state="$STATE" \
    --socket="$SOCK" \
    --socks5-server="127.0.0.1:$SOCKS_PORT" \
    >>"$LOG" 2>&1 &
  for _ in $(seq 1 30); do socket_ready && break; sleep 1; done
  socket_ready || { echo "tailscaled 未能在 30s 内启动，日志: $LOG" >&2; tail -20 "$LOG" >&2 || true; exit 1; }
fi

# ---- 登录 ----
if tailscale_bin >/dev/null && run_ts status 2>/dev/null | grep -q "100\."; then
  echo "已登录，当前状态："
  status_text
  exit 0
fi

if [ -n "$AUTH_KEY" ]; then
  run_ts up --hostname="$HOSTNAME_ARG" --auth-key="$AUTH_KEY"
  status_text
  exit 0
fi

# 无 Auth Key：后台 up，抓取登录 URL，等待浏览器确认
: >"$BASE/login.log"
nohup "$BIN/tailscale" --socket="$SOCK" up --hostname="$HOSTNAME_ARG" >>"$BASE/login.log" 2>&1 &
for _ in $(seq 1 20); do
  url="$(grep -Eo 'https://login\.tailscale\.com/[a-z0-9/]+' "$BASE/login.log" 2>/dev/null | head -1 || true)"
  [ -n "$url" ] && break
  sleep 1
done

if [ -n "${url:-}" ]; then
  echo
  echo "请在本机浏览器打开下面的链接，用 tailnet 管理员账号确认加入："
  echo "  $url"
  echo
else
  echo "未抓到登录 URL，请查看 $BASE/login.log" >&2
fi

for _ in $(seq 1 60); do
  if run_ts status 2>/dev/null | grep -q "100\."; then
    echo "已加入 tailnet："
    run_ts status | head -5
    echo "tailscale IP: $(run_ts ip -4 2>/dev/null | head -1)"
    exit 0
  fi
  sleep 2
done

echo "等待确认超时（180s）。链接仍有效时，确认后运行：$0 --status" >&2
exit 1
