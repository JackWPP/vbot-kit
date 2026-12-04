#!/usr/bin/env bash
# 在机器狗上为 Tailscale 配置「开机自启」（vbot 用户，不改系统、不重启服务）。
#
# 前提：已用 dog_tailscale_up.sh 完成安装并能 `--status` 看到 tailnet 地址。
# 机制：创建 /userdata/vbot/apps/tailscale/start.sh（前台运行 tailscaled + flock 防重复），
#       然后在 /userdata/vbot/init.sh 末尾追加一个标记块（保留原入口内容，先备份）。
#
# 用法：
#   ./dog_tailscale_autostart.sh            # 预演：只打印将要写入的内容
#   ./dog_tailscale_autostart.sh --apply    # 实际写入（L2 设备写入，需要授权）
#   ./dog_tailscale_autostart.sh --remove   # 只删除标记块（不停止正在运行的进程）
#
# 退出码：0 = 成功/预演完成；1 = 前置条件不满足；2 = 参数错误。
set -euo pipefail

BASE="${TS_DIR:-/userdata/vbot/tailscale}"
APP_DIR="/userdata/vbot/apps/tailscale"
INIT="/userdata/vbot/init.sh"
BEGIN_MARK="# BEGIN vbot-tailscale autostart"
END_MARK="# END vbot-tailscale autostart"
APPLY=0
REMOVE=0

while [ $# -gt 0 ]; do
  case "$1" in
    --apply) APPLY=1; shift ;;
    --remove) REMOVE=1; shift ;;
    --dir) BASE="$2"; shift 2 ;;
    -h|--help) sed -n '2,14p' "$0"; exit 0 ;;
    *) echo "未知参数: $1" >&2; exit 2 ;;
  esac
done

# 已有安装（例如 apps/tailscale/start.sh）优先复用，不覆盖
EXISTING_START="/userdata/vbot/apps/tailscale/start.sh"
START_PATH="$APP_DIR/start.sh"
REUSE=0
if [ -r "$EXISTING_START" ]; then
  START_PATH="$EXISTING_START"
  REUSE=1
  echo "复用已有启动脚本: $START_PATH（不覆盖）"
elif [ -x "$BASE/bin/tailscaled" ]; then
  : # 稍后生成 start.sh
else
  echo "找不到 $BASE/bin/tailscaled，也没有 $EXISTING_START，请先运行 dog_tailscale_up.sh" >&2
  exit 1
fi
[ -w /userdata/vbot ] || { echo "/userdata/vbot 不可写" >&2; exit 1; }

START_SH="$(mktemp)"
trap 'rm -f "$START_SH"' EXIT
cat >"$START_SH" <<EOF
#!/bin/bash
umask 077

BASE="$BASE"
mkdir -p "\$BASE" || exit 1
exec 9>"\$BASE/tailscaled.lock" || exit 1
if ! flock -n 9; then
    printf '%s\n' 'tailscaled 已在运行（锁被占用）' >&2
    exit 1
fi
exec "\$BASE/bin/tailscaled" \\
    --tun=userspace-networking \\
    --state="\$BASE/tailscaled.state" \\
    --socket="\$BASE/tailscaled.sock" \\
    --socks5-server=127.0.0.1:1055
EOF

BLOCK="$BEGIN_MARK
nohup /bin/bash $START_PATH </dev/null >>$APP_DIR/logs/startup.log 2>&1 &
$END_MARK"

if [ "$REMOVE" = "1" ]; then
  [ -f "$INIT" ] || { echo "$INIT 不存在，无需移除" >&2; exit 0; }
  if ! grep -qF "$BEGIN_MARK" "$INIT"; then
    echo "$INIT 中没有 vbotkit-tailscale 标记块，未修改。" >&2
    exit 0
  fi
  if [ "$APPLY" != "1" ]; then
    echo "预演：将从 $INIT 删除以下标记块（--apply 才执行）"
    sed -n "/$(printf '%s' "$BEGIN_MARK" | sed 's/[.[\*^$(){}?+|/]/\\&/g')/,/$(printf '%s' "$END_MARK" | sed 's/[.[\*^$(){}?+|/]/\\&/g')/p" "$INIT"
    exit 0
  fi
  backup="$INIT.bak.$(date +%Y%m%d%H%M%S)"
  cp -p "$INIT" "$backup"
  TMP="$(mktemp)"
  awk -v b="$BEGIN_MARK" -v e="$END_MARK" '
    $0==b {skip=1; next}
    $0==e {skip=0; next}
    skip!=1 {print}
  ' "$INIT" >"$TMP"
  sh -n "$TMP" || { echo "删除后语法检查失败，未覆盖（临时文件 $TMP，备份 $backup）" >&2; exit 1; }
  cat "$TMP" >"$INIT"; rm -f "$TMP"
  echo "已移除标记块；备份: $backup（正在运行的 tailscaled 不受影响，用 dog_tailscale_up.sh --stop 停止）"
  exit 0
fi

if grep -qF "$BEGIN_MARK" "$INIT" 2>/dev/null; then
  echo "$INIT 已包含 vbot-tailscale 自启标记块，无需重复写入。"
  exit 0
fi

if [ "$APPLY" != "1" ]; then
  if [ "$REUSE" = "0" ]; then
    echo "预演：将创建 $APP_DIR/start.sh："
    sed 's/^/  | /' "$START_SH"
  fi
  echo
  echo "预演：将向 $INIT 追加："
  printf '%s\n' "$BLOCK" | sed 's/^/  | /'
  echo
  echo "确认后加 --apply 执行。"
  exit 0
fi

mkdir -p "$APP_DIR/logs"
if [ "$REUSE" = "0" ]; then
  cp "$START_SH" "$APP_DIR/start.sh"
  chmod u+x "$APP_DIR/start.sh"
fi
bash -n "$START_PATH" || { echo "start.sh 语法检查失败" >&2; exit 1; }

if grep -qF "$BEGIN_MARK" "$INIT" 2>/dev/null; then
  echo "$INIT 已包含标记块，未重复追加。"
  exit 0
fi

if [ -f "$INIT" ]; then
  backup="$INIT.bak.$(date +%Y%m%d%H%M%S)"
  cp -p "$INIT" "$backup"
  echo "已备份现有 init.sh: $backup"
else
  printf '#!/bin/sh\n' >"$INIT"
  echo "已新建 $INIT"
fi

# 保证追加前有换行，避免与最后一行粘连
tail -c 1 "$INIT" | od -An -c | grep -q '\\n' || printf '\n' >>"$INIT"
printf '%s\n' "$BLOCK" >>"$INIT"
sh -n "$INIT" || { echo "init.sh 语法检查失败，请从备份恢复" >&2; exit 1; }

echo "已写入自启标记块："
grep -nF "$BEGIN_MARK" -A2 "$INIT"
echo
echo "验证方式：重启设备后不要手动启动，执行："
echo "  pgrep -a -u vbot -f '$BASE/bin/tailscaled'"
echo "  $BASE/bin/tailscale --socket=$BASE/tailscaled.sock status | head -3"
