#!/bin/sh
# vbotkt tailscale watchdog for VBOT EDU (device side, no root needed).
#
# Why: the userspace tailscaled does not always recover after the robot switches
# Wi-Fi <-> 4G (observed 2026-12-04: control connection reset by peer, DERP
# probing stayed unhealthy for ~90 s). This watchdog detects that condition and
# restarts tailscaled from the existing start.sh, with a cooldown so it cannot
# flap.
#
# Modes:
#   --once            check once; exit 0 healthy, 1 unhealthy, 2 error
#   --once --restart  check and restart if unhealthy
#   --daemon          loop forever (used from init.sh)
#   --status          human readable state (no restart)
#   --install         copy to $APP_DIR/watchdog.sh and add init.sh autostart
#   --remove          remove the init.sh block (leaves log and script)
#
# Options: --interval N (30) --failures N (3) --cooldown N (300)
#          --peer IP (repeatable; required unless --status: 至少给一个 tailnet 内可探活的对端)
set -u

APP_DIR=${VBOT_TS_APP_DIR:-/userdata/vbot/apps/tailscale}
INIT_SH=${VBOT_INIT_SH:-/userdata/vbot/init.sh}
SOCK="$APP_DIR/run/tailscaled.sock"
LOG_FILE="$APP_DIR/logs/watchdog.log"
LOCK_FILE="$APP_DIR/run/watchdog.lock"
MARK_BEGIN="# BEGIN vbot-tailscale-watchdog"
MARK_END="# END vbot-tailscale-watchdog"
DEFAULT_PEERS=""

MODE=""
DO_RESTART=0
PEERS=""
INTERVAL=30
FAILURES=3
COOLDOWN=300
GRACE=90

log() { ts=$(date '+%Y-%m-%dT%H:%M:%S%z' 2>/dev/null || date); printf '%s %s\n' "$ts" "$*" >>"$LOG_FILE" 2>/dev/null; }
say() { printf '%s\n' "$*"; }

find_ts_bin() {
    for c in "$APP_DIR"/tailscale_*_arm64/tailscale "$APP_DIR"/tailscale*/tailscale; do
        if [ -x "$c" ]; then printf '%s\n' "$c"; return 0; fi
    done
    command -v tailscale 2>/dev/null && return 0
    return 1
}

rotate_log() {
    [ -f "$LOG_FILE" ] || return 0
    size=$(wc -c <"$LOG_FILE" 2>/dev/null || echo 0)
    [ "$size" -gt 524288 ] 2>/dev/null && mv -f "$LOG_FILE" "$LOG_FILE.1"
    return 0
}

backend_state() {
    "$TS_BIN" --socket="$SOCK" status --json 2>/dev/null |
        sed -n 's/^[[:space:]]*"BackendState":[[:space:]]*"\([^"]*\)".*/\1/p' | head -n1
}

peer_pong() {
    # Two attempts: a single lost disco ping under load is not evidence of a dead path.
    i=0
    while [ $i -lt 2 ]; do
        out=$("$TS_BIN" --socket="$SOCK" ping -c 1 --timeout 6s "$1" 2>&1)
        case $out in
            *"pong from"*) return 0 ;;
        esac
        i=$((i + 1))
    done
    return 1
}

check_health() {
    # 0 = healthy, 1 = unhealthy, 2 = cannot check
    [ -n "${TS_BIN:-}" ] || { say "tailscale binary not found under $APP_DIR"; return 2; }
    [ -S "$SOCK" ] || { say "tailscaled socket missing: $SOCK"; return 1; }
    state=$(backend_state)
    [ -n "$state" ] || { say "cannot read tailscale status"; return 1; }
    if [ "$state" != "Running" ]; then
        say "backend state: $state"
        return 1
    fi
    for p in $PEERS; do
        if peer_pong "$p"; then
            say "healthy: state=Running peer=$p"
            return 0
        fi
    done
    say "unhealthy: state=Running but no peer answered ($PEERS)"
    return 1
}

tailscaled_pids() { pgrep -f "$APP_DIR/tailscale_.*/tailscaled" 2>/dev/null; }

control_plane_reachable() {
    # Return 0 when the Tailscale control plane answers. A walled-garden uplink
    # (domestic-only 4G IoT plan) cannot reach it, and restarting cannot help.
    code=$(curl -s -o /dev/null -w '%{http_code}' --max-time 8 https://controlplane.tailscale.com/health 2>/dev/null)
    case $code in
        ''|000) return 1 ;;
        *) return 0 ;;
    esac
}

restart_tailscaled() {
    # Serialize with any other watchdog instance that is also trying to restart.
    exec 8>"$APP_DIR/run/restart.lock" 2>/dev/null || true
    flock -n 8 2>/dev/null || { say "restart skipped: another restart in progress"; log "restart skipped: restart lock busy"; return 2; }
    now=$(date +%s)
    stamp="$APP_DIR/run/last-restart"
    if [ -f "$stamp" ]; then
        last=$(cat "$stamp" 2>/dev/null || echo 0)
        case $last in ''|*[!0-9]*) last=0 ;; esac
        if [ $((now - last)) -lt "$COOLDOWN" ]; then
            say "restart skipped: cooldown ($((now - last))s < ${COOLDOWN}s)"
            log "restart skipped: cooldown"
            return 2
        fi
    fi
    log "restarting tailscaled (state unhealthy)"

    # A restart cannot fix a network that cannot reach the control plane: the built-in
    # 4G plan allows domestic hosts but blocks foreign IPs (controlplane.tailscale.com
    # resolves to 192.200.0.x and times out), so tailscaled can never build a netmap
    # there. Killing it just drops the session that recovers by itself once a usable
    # uplink returns. Observed 2026-12-04 11:00: netcheck "no addr found", backend NoState.
    if ! control_plane_reachable; then
        say "restart skipped: control plane unreachable (walled-garden uplink)"
        log "restart skipped: control plane unreachable (likely 4G domestic-only plan)"
        flock -u 8 2>/dev/null || true
        return 2
    fi

    pids=$(tailscaled_pids)
    if [ -n "$pids" ]; then
        kill $pids 2>/dev/null
        i=0
        while [ $i -lt 10 ] && [ -n "$(tailscaled_pids)" ]; do sleep 1; i=$((i + 1)); done
        [ -n "$(tailscaled_pids)" ] && kill -9 $(tailscaled_pids) 2>/dev/null
    fi
    sleep 1
    [ -d "$APP_DIR/run" ] || mkdir -p "$APP_DIR/run"
    # fd 8 (restart lock) must NOT leak into the new tailscaled: a descendant holding it
    # makes later restarts fail with "restart lock busy" (observed 2026-12-04 10:50).
    # Close BOTH lock fds: restart lock (8) and watchdog singleton lock (9) must not be
    # inherited, or a restarted tailscaled keeps them and blocks every future instance.
    ( cd "$APP_DIR" && exec nohup /bin/bash ./start.sh </dev/null >>"$APP_DIR/logs/startup.log" 2>&1 ) 8>&- 9>&- &
    i=0
    while [ $i -lt 30 ]; do
        [ -S "$SOCK" ] && break
        sleep 1; i=$((i + 1))
    done
    sleep 3
    flock -u 8 2>/dev/null || true
    printf '%s\n' "$(date +%s)" >"$stamp"
    if check_health >/dev/null 2>&1; then
        say "restart ok"
        log "restart ok"
        return 0
    fi
    say "restart finished but health check still failing"
    log "restart finished but health check still failing"
    return 1
}

usage() {
    sed -n '2,30p' "$0" | sed 's/^# \{0,1\}//'
}

mode_install() {
    [ -f "$APP_DIR/start.sh" ] || { say "start.sh not found in $APP_DIR"; exit 2; }
    src=$(readlink -f "$0" 2>/dev/null || printf '%s' "$0")
    dst=$(readlink -f "$APP_DIR/watchdog.sh" 2>/dev/null || printf '%s' "$APP_DIR/watchdog.sh")
    if [ "$src" != "$dst" ]; then
        cp -f "$src" "$APP_DIR/watchdog.sh" || exit 2
    fi
    chmod 755 "$APP_DIR/watchdog.sh"
    mkdir -p "$APP_DIR/logs" "$APP_DIR/run"
    ts=$(date +%Y%m%d-%H%M%S)
    if [ -f "$INIT_SH" ]; then
        cp -f "$INIT_SH" "$INIT_SH.bak-$ts"
        awk -v b="$MARK_BEGIN" -v e="$MARK_END" '
            $0 == b {skip = 1; next}
            $0 == e {skip = 0; next}
            skip != 1 {print}
        ' "$INIT_SH" >"$INIT_SH.tmp-$ts" && mv -f "$INIT_SH.tmp-$ts" "$INIT_SH"
    else
        printf '#!/bin/sh\n' >"$INIT_SH"
    fi
    {
        printf '%s\n' "$MARK_BEGIN"
        printf 'nohup /bin/sh %s/watchdog.sh --daemon </dev/null >>%s/logs/watchdog-boot.log 2>&1 &\n' "$APP_DIR" "$APP_DIR"
        printf '%s\n' "$MARK_END"
    } >>"$INIT_SH"
    chmod 755 "$INIT_SH"
    say "installed: $APP_DIR/watchdog.sh"
    if pgrep -f "$APP_DIR/watchdog.sh --daemon" >/dev/null 2>&1; then
        say "watchdog daemon already running; restart it manually to load this version"
    fi
    say "autostart block appended to $INIT_SH (backup: $INIT_SH.bak-$ts)"
    say "start now with: nohup /bin/sh $APP_DIR/watchdog.sh --daemon >/dev/null 2>&1 &"
}

mode_remove() {
    [ -f "$INIT_SH" ] || { say "no $INIT_SH"; return 0; }
    ts=$(date +%Y%m%d-%H%M%S)
    cp -f "$INIT_SH" "$INIT_SH.bak-$ts"
    awk -v b="$MARK_BEGIN" -v e="$MARK_END" '
        $0 == b {skip = 1; next}
        $0 == e {skip = 0; next}
        skip != 1 {print}
    ' "$INIT_SH" >"$INIT_SH.tmp-$ts" && mv -f "$INIT_SH.tmp-$ts" "$INIT_SH"
    say "removed autostart block from $INIT_SH (backup: $INIT_SH.bak-$ts)"
    say "running watchdog processes were not killed; stop them with: pkill -f watchdog.sh"
}

mode_status() {
    say "app dir   : $APP_DIR"
    say "tailscale : ${TS_BIN:-<missing>}"
    say "socket    : $SOCK $([ -S "$SOCK" ] && echo '(present)' || echo '(missing)')"
    pids=$(tailscaled_pids)
    say "tailscaled: ${pids:-<not running>}"
    wd=$(pgrep -f "$APP_DIR/watchdog.sh --daemon" 2>/dev/null)
    say "watchdog  : ${wd:-<not running>}"
    if [ -f "$APP_DIR/run/last-restart" ]; then
        say "last restart: $(date -d @"$(cat "$APP_DIR/run/last-restart")" '+%Y-%m-%d %H:%M:%S' 2>/dev/null || cat "$APP_DIR/run/last-restart")"
    fi
    if [ -S "$SOCK" ] && [ -n "${TS_BIN:-}" ]; then
        say "state     : $(backend_state)"
        for p in $PEERS; do
            if peer_pong "$p"; then say "peer $p : pong"; else say "peer $p : no reply"; fi
        done
    fi
    [ -f "$LOG_FILE" ] && { say "== last log lines =="; tail -n 8 "$LOG_FILE"; }
}

while [ $# -gt 0 ]; do
    case $1 in
        --once) MODE=once ;;
        --daemon) MODE=daemon ;;
        --status) MODE=status ;;
        --install) MODE=install ;;
        --remove) MODE=remove ;;
        --restart) DO_RESTART=1 ;;
        --interval) INTERVAL=$2; shift ;;
        --failures) FAILURES=$2; shift ;;
        --cooldown) COOLDOWN=$2; shift ;;
        --grace) GRACE=$2; shift ;;
        --peer) PEERS="$2"; shift ;;
        -h|--help) usage; exit 0 ;;
        *) say "unknown option: $1"; usage; exit 2 ;;
    esac
    shift
done

if [ -z "$PEERS" ] && [ "$MODE" != "status" ]; then
    say "--peer 必填：给至少一个 tailnet 内可探活的对端 IP（如 DERP 中继或跳板机）" >&2
    exit 2
fi

TS_BIN=$(find_ts_bin || true)

case $MODE in
    status) mode_status ;;
    install) mode_install ;;
    remove) mode_remove ;;
    once)
        check_health
        rc=$?
        if [ $rc -ne 0 ] && [ "$DO_RESTART" = 1 ]; then
            restart_tailscaled
            rc=$?
        fi
        exit $rc
        ;;
    daemon)
        [ -d "$APP_DIR/run" ] || mkdir -p "$APP_DIR/run"
        exec 9>"$LOCK_FILE" || exit 2
        if ! flock -n 9; then
            say "watchdog already running (lock: $LOCK_FILE)"
            exit 0
        fi
        log "watchdog started (interval=${INTERVAL}s failures=${FAILURES} cooldown=${COOLDOWN}s peers=$PEERS)"
        fails=0
        while :; do
            rotate_log
            if check_health >/dev/null 2>&1; then
                fails=0
            else
                fails=$((fails + 1))
                log "health check failed ($fails/$FAILURES)"
                if [ "$fails" -ge "$FAILURES" ]; then
                    restart_tailscaled >>"$LOG_FILE" 2>&1
                    fails=0
                    log "post-restart grace ${GRACE}s"
                    sleep "$GRACE"
                fi
            fi
            sleep "$INTERVAL"
        done
        ;;
    *)
        usage
        exit 2
        ;;
esac
