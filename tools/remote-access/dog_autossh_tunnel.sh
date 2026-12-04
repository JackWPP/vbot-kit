#!/usr/bin/env bash
# 备选远程通道：机器狗主动反连到一台有公网 IP 的 VPS，Mac 经 VPS 跳进狗的 SSH。
# 适合 Tailscale 不能装/不想装的情况；不修改系统，全部文件放在 /userdata/vbot 下。
#
# 前提：
#   1) 狗能出网（Wi-Fi 或 4G）；
#   2) 狗上有一把能登录 VPS 的 SSH 私钥（本脚本可生成，公钥需你手工装到 VPS）；
#   3) VPS 的 sshd 允许反向端口转发（默认允许绑定 127.0.0.1）。
#
# 用法：
#   ./dog_autossh_tunnel.sh --vps root@203.0.113.10 --remote-port 2200 --gen-key
#   ./dog_autossh_tunnel.sh --vps root@203.0.113.10 --remote-port 2200 --run        # 前台保持
#   ./dog_autossh_tunnel.sh --vps root@203.0.113.10 --remote-port 2200 --install    # 写入开机自启
#   ./dog_autossh_tunnel.sh --remove                                                 # 移除自启标记块
#
# 之后在 Mac 上：
#   ssh -J <jumpuser>@<VPS> -p 2200 vbot@127.0.0.1
# 或在 VPS 上：ssh -p 2200 vbot@127.0.0.1
#
# 退出码：0 = 成功；1 = 前置条件不满足；2 = 参数错误。
set -euo pipefail

VPS=""
PORT=2200
KEY="${TS_SSH_KEY:-$HOME/.ssh/vbot_tunnel_ed25519}"
GEN_KEY=0
RUN=0
INSTALL=0
REMOVE=0
APP_DIR="/userdata/vbot/apps/autossh"
INIT="/userdata/vbot/init.sh"
BEGIN_MARK="# BEGIN vbotkit-autossh autostart"
END_MARK="# END vbotkit-autossh autostart"

while [ $# -gt 0 ]; do
  case "$1" in
    --vps) VPS="$2"; shift 2 ;;
    --remote-port) PORT="$2"; shift 2 ;;
    --key) KEY="$2"; shift 2 ;;
    --gen-key) GEN_KEY=1; shift ;;
    --run) RUN=1; shift ;;
    --install) INSTALL=1; shift ;;
    --remove) REMOVE=1; shift ;;
    -h|--help) sed -n '2,24p' "$0"; exit 0 ;;
    *) echo "未知参数: $1" >&2; exit 2 ;;
  esac
done

if [ "$REMOVE" = "1" ]; then
  [ -f "$INIT" ] || { echo "$INIT 不存在"; exit 0; }
  grep -qF "$BEGIN_MARK" "$INIT" || { echo "没有 autossh 标记块"; exit 0; }
  backup="$INIT.bak.$(date +%Y%m%d%H%M%S)"
  cp -p "$INIT" "$backup"
  TMP="$(mktemp)"
  awk -v b="$BEGIN_MARK" -v e="$END_MARK" '$0==b{skip=1;next} $0==e{skip=0;next} skip!=1{print}' "$INIT" >"$TMP"
  sh -n "$TMP" || { echo "语法检查失败，未覆盖；备份 $backup" >&2; exit 1; }
  cat "$TMP" >"$INIT"; rm -f "$TMP"
  echo "已移除 autossh 自启标记块（当前连接不会自动断开）。备份: $backup"
  exit 0
fi

[ -n "$VPS" ] || { echo "必须指定 --vps user@host" >&2; exit 2; }
case "$PORT" in ''|*[!0-9]*) echo "--remote-port 必须是数字" >&2; exit 2 ;; esac
[ "$PORT" -ge 1024 ] && [ "$PORT" -le 65535 ] || { echo "--remote-port 必须在 1024-65535" >&2; exit 2; }

command -v ssh >/dev/null 2>&1 || { echo "狗上没有 ssh 客户端" >&2; exit 1; }

if [ ! -f "$KEY" ]; then
  if [ "$GEN_KEY" = "1" ] || [ "$INSTALL" = "1" ]; then
    mkdir -p "$(dirname "$KEY")"
    ssh-keygen -t ed25519 -N '' -C "vbot-autossh-$(date +%Y%m%d)" -f "$KEY" >/dev/null
    echo "已生成密钥: $KEY"
    echo "请把下面这行追加到 VPS 的 ~/.ssh/authorized_keys（在 VPS 上执行）："
    cat "$KEY.pub"
    echo
  else
    echo "找不到密钥 $KEY；首次使用请加 --gen-key（并安装公钥到 VPS）" >&2
    exit 1
  fi
fi

SSH_OPTS=(-N -T
  -p 22
  -o BatchMode=yes
  -o StrictHostKeyChecking=accept-new
  -o ServerAliveInterval=15
  -o ServerAliveCountMax=3
  -o ExitOnForwardFailure=yes
  -o IdentitiesOnly=yes
  -i "$KEY"
  -R "127.0.0.1:${PORT}:127.0.0.1:22")

if [ "$RUN" = "1" ]; then
  echo "建立反向隧道 ${VPS} 127.0.0.1:${PORT} -> 本机 127.0.0.1:22（Ctrl+C 结束）"
  exec ssh "${SSH_OPTS[@]}" "$VPS"
fi

TUNNEL_LINE="ssh -N -T -o BatchMode=yes -o StrictHostKeyChecking=accept-new -o ServerAliveInterval=15 -o ServerAliveCountMax=3 -o ExitOnForwardFailure=yes -o IdentitiesOnly=yes -i $KEY -R 127.0.0.1:${PORT}:127.0.0.1:22 $VPS"

START_SH_CONTENT="#!/bin/bash
umask 077
KEY='$KEY'
VPS='$VPS'
PORT='$PORT'
exec 9>/userdata/vbot/apps/autossh/tunnel.lock || exit 1
flock -n 9 || exit 1
while :; do
  ssh -N -T -o BatchMode=yes -o StrictHostKeyChecking=accept-new \\
      -o ServerAliveInterval=15 -o ServerAliveCountMax=3 \\
      -o ExitOnForwardFailure=yes -o IdentitiesOnly=yes \\
      -i \"\$KEY\" -R \"127.0.0.1:\${PORT}:127.0.0.1:22\" \"\$VPS\"
  sleep 10
done"

if [ "$INSTALL" != "1" ]; then
  echo "预演：将创建 $APP_DIR/start.sh，内容："
  printf '%s\n' "$START_SH_CONTENT" | sed 's/^/  | /'
  echo
  echo "并将向 $INIT 追加标记块。确认后加 --install 执行。"
  exit 0
fi

mkdir -p "$APP_DIR/logs"
printf '%s\n' "$START_SH_CONTENT" >"$APP_DIR/start.sh"
chmod u+x "$APP_DIR/start.sh"
bash -n "$APP_DIR/start.sh" || { echo "start.sh 语法检查失败" >&2; exit 1; }

if grep -qF "$BEGIN_MARK" "$INIT" 2>/dev/null; then
  echo "$INIT 已包含 autossh 标记块，未重复追加。"
  exit 0
fi

if [ -f "$INIT" ]; then
  backup="$INIT.bak.$(date +%Y%m%d%H%M%S)"
  cp -p "$INIT" "$backup"
  echo "已备份 init.sh: $backup"
else
  printf '#!/bin/sh\n' >"$INIT"
fi

{
  echo "$BEGIN_MARK"
  echo "nohup /bin/bash $APP_DIR/start.sh </dev/null >>$APP_DIR/logs/tunnel.log 2>&1 &"
  echo "$END_MARK"
} >>"$INIT"
sh -n "$INIT" || { echo "init.sh 语法检查失败，请从备份恢复" >&2; exit 1; }

echo "已写入自启标记块。"
echo "在 Mac 上连接：ssh -J <jumpuser>@<VPS> -p $PORT vbot@127.0.0.1"
echo "提示（可选）：在 VPS 的 ~/.ssh/config 添加上跳板条目，避免每次都写 -J。"
