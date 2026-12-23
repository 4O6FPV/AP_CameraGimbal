#!/bin/sh
# Z1-Mini overlay supervisor. Stock rcS has loaded AX drivers/network.
# main owns the sensor/ISP; gb_control and camera-app are mutually exclusive.
set -u
umask 077
APP_ROOT=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
CONFIG_ROOT=/opt/ap_cameragimbal
ISP=/opt/bin/gcu/ipc/main
ISP_CONFIG=/opt/bin/gcu/ipc/imx415.json
REQUEST=/tmp/camera-app.request
STARTED=/tmp/camera-app.started
READY=/tmp/camera-app.ready
APP_LOG=/tmp/camera-app.log
WEB_LOG=/tmp/z1mini-web.log
# The package build renames this, with the rest of the script, for each model.
MODEL=z1mini
app_pid=
web_pid=
log_pid=
fan_pid=
card_pid=
native=false
[ ! -x "$APP_ROOT/ax-capture" ] || native=true
WEB_PORT=8080
[ "$native" = false ] || WEB_PORT=80
unset CAMERA_APP_Z1_NATIVE_HELPER

# The lock is a kernel flock, so stale files do not prevent recovery.
exec 9>/tmp/z1mini-service.lock
flock -n 9 || { echo 'Z1-Mini service already running' >&2; exit 1; }
echo $$ >/tmp/z1mini-service.pid

process_alive()
{
    [ -n "$1" ] && [ -r "/proc/$1/status" ] || return 1
    # A zombie thread-group leader can still have live SDK worker threads.
    awk '/^State:/ {zombie=($2 == "Z")} /^Threads:/ {threads=$2}
         END {exit zombie && threads <= 1}' "/proc/$1/status"
}
controller_running()
{
    for pid in $(pidof gb_control camera-app 2>/dev/null); do
        process_alive "$pid" && return 0
    done
    return 1
}
# XFRobot's hotplug script (/etc/mdev.conf) mounts only a card's first
# partition. A card formatted without a partition table, with its filesystem on
# the whole card, is left unmounted: mount it here, once each time one appears.
# Their remove script unmounts /mnt/mmc either way.
CARD_MOUNT=${CARD_MOUNT:-/mnt/mmc}
CARD_SYS=${CARD_SYS:-/sys/block}
CARD_DEV=${CARD_DEV:-/dev}
CARD_MOUNTS=${CARD_MOUNTS:-/proc/mounts}
whole_card=
mount_whole_card()
{
    if awk -v m="$CARD_MOUNT" '$2 == m {found=1} END {exit !found}' "$CARD_MOUNTS"; then
        whole_card=
        return 0
    fi
    for block in "$CARD_SYS"/mmcblk[0-9]; do
        [ "$(cat "$block/device/type" 2>/dev/null)" = SD ] || continue
        name=${block##*/}
        ls -d "$block/${name}p"[0-9]* >/dev/null 2>&1 && continue
        [ "$whole_card" = "$name" ] && return 0
        whole_card=$name
        mkdir -p "$CARD_MOUNT"
        if mount "$CARD_DEV/$name" "$CARD_MOUNT" 2>/dev/null; then
            echo "Mounted microSD card $name, which has no partition table" >&2
            mkdir -p "$CARD_MOUNT/DCIM/record" "$CARD_MOUNT/DCIM/capture"
        else
            echo "microSD card $name has no partition table and no filesystem to mount; format it as FAT32 or exFAT" >&2
        fi
        return 0
    done
    whole_card=
}
# Build e8d70c (December 2026) saved the RGB-only photo scope as "visible";
# it is "rgb" now, and camera-app refuses a value it does not know.
rename_photo_scope()
{
    grep -q '^photo_scope[[:space:]]*=[[:space:]]*visible[[:space:]]*$' "$1" 2>/dev/null || return 0
    sed -i 's/^\(photo_scope[[:space:]]*=[[:space:]]*\)visible[[:space:]]*$/\1rgb/' "$1" &&
        echo 'Photo capture scope "visible" is now "rgb"' >&2
}
# The camera loses power without unmounting its card, so a card left marked "in
# use" makes Windows offer to repair it. Every 5 s while a card is mounted, name
# its filesystem once and sync it: the exFAT driver marks the card clean at a
# sync once nothing is being written (it is marked in use again by the next
# write). Linux marks a FAT32 card in use from mount to unmount.
card_seen=
card_watch()
{
    line=$(awk -v m="$CARD_MOUNT" '$2 == m {print $1, $3; exit}' "$CARD_MOUNTS")
    if [ -z "$line" ]; then
        card_seen=
        return 0
    fi
    if [ "$line" != "$card_seen" ]; then
        card_seen=$line
        echo "microSD card ${line% *} on $CARD_MOUNT: ${line#* }" >&2
        case ${line#* } in
            vfat|msdos) echo 'A FAT32 card stays marked in use while mounted, so Windows offers to repair it after every power-off; an exFAT card is marked clean within 5 s of writing stopping' >&2 ;;
        esac
    fi
    sync
}
# XFRobot's application switches GPIO 75, a fan output, on at 60.0 C and off at
# 55.0 C. The Z2-Mini has no fan inside (XFRobot's manual; its cooling kit has
# its own supply), so this is for a fan connected there: on at start-up, off
# only while the SoC is below 10.0 C, on again from 15.0 C; every two seconds,
# whether or not camera-app is running. A reading that is not a number changes
# nothing.
FAN_GPIO=${FAN_GPIO:-/sys/class/gpio}
SOC_TEMP=${SOC_TEMP:-/sys/class/thermal/thermal_zone0/temp}
fan=
fan_control()
{
    [ "$fan" != missing ] || return 0
    if [ -z "$fan" ]; then
        [ -d "$FAN_GPIO/gpio75" ] || echo 75 >"$FAN_GPIO/export" 2>/dev/null
        if ! { echo out >"$FAN_GPIO/gpio75/direction" && echo 1 >"$FAN_GPIO/gpio75/value"; } 2>/dev/null; then
            echo 'Fan output GPIO 75 unavailable' >&2
            fan=missing
            return 0
        fi
        fan=on
        echo 'Fan output GPIO 75 on at start-up' >&2
    fi
    temperature=$(cat "$SOC_TEMP" 2>/dev/null) || return 0
    case ${temperature#-} in ''|*[!0-9]*) return 0 ;; esac
    if [ "$fan" = on ] && [ "$temperature" -lt 10000 ]; then
        echo 0 >"$FAN_GPIO/gpio75/value" && fan=off &&
            echo "Fan output GPIO 75 off: SoC $((temperature / 1000)) C" >&2
    elif [ "$fan" = off ] && [ "$temperature" -ge 15000 ]; then
        echo 1 >"$FAN_GPIO/gpio75/value" && fan=on &&
            echo "Fan output GPIO 75 on: SoC $((temperature / 1000)) C" >&2
    fi
}
stop_child()
{
    [ -n "$app_pid" ] || return 0
    kill -TERM "$app_pid" 2>/dev/null || true
    for _ in $(seq 1 15); do
        process_alive "$app_pid" || break
        sleep 1
    done
    kill -KILL "$app_pid" 2>/dev/null || true
    # Target BusyBox ash can stall in wait after SIGCHLD already reaped a job.
    # The bounded liveness check above is sufficient; do not explicitly wait.
    app_pid=
    rm -f "$READY"
}
wait_for_restart()
{
    echo 'Camera stopped; web UI remains available for diagnosis and restart' >&2
    while [ "$(cat "$REQUEST" 2>/dev/null || echo 0)" = "$generation" ]; do
        check_web
        mount_whole_card
        sleep 1
    done
}
isp_running()
{
    for pid in $(pidof main 2>/dev/null); do
        process_alive "$pid" && return 0
    done
    return 1
}
start_isp()
{
    if ! isp_running; then
        (cd /opt/bin/gcu/ipc && exec "$ISP" -c "$ISP_CONFIG") </dev/null >>/tmp/z1mini-isp.log 2>&1 9>&- &
    fi
}
stop_isp()
{
    # pidof can stop listing a zombie leader before its workers have exited.
    # Retain the original PIDs throughout teardown rather than re-running pidof.
    isp_pids=$(pidof main 2>/dev/null || true)
    for pid in $isp_pids; do kill -TERM "$pid" 2>/dev/null || true; done
    for _ in $(seq 1 15); do
        isp_busy=false
        for pid in $isp_pids; do process_alive "$pid" && isp_busy=true; done
        [ "$isp_busy" = true ] || return 0
        sleep 1
    done
    echo 'ISP did not stop; refusing native hardware ownership' >&2
    return 1
}

stop()
{
    trap '' INT TERM
    stop_child
    for child in "$web_pid" "$log_pid" "$fan_pid" "$card_pid"; do
        [ -n "$child" ] && kill "$child" 2>/dev/null || true
    done
    rm -f /tmp/z1mini-service.pid "$STARTED"
    # Do not pass the cleanup handler's ignored SIGTERM to the vendor app.
    trap - INT TERM
    exit 0
}
trap stop INT TERM

# Never start with another process owning the gimbal UART.
if controller_running; then
    echo 'A controller is already running; refusing concurrent UART ownership' >&2
    exit 1
fi
# The Z2-Mini's fan output first, before anything that can wait; its loop starts below.
[ "$MODEL" != z2mini ] || fan_control
mkdir -p "$CONFIG_ROOT"
ifconfig lo 127.0.0.1 up
# The vendor mounts its card at /mnt/mmc. Do not create output paths on rootfs.
mount_whole_card
if awk '$1 ~ /^\/dev\/mmcblk/ && $2 == "/mnt/mmc" {found=1} END {exit !found}' /proc/mounts; then
    mkdir -p /mnt/mmc/DCIM/record /mnt/mmc/DCIM/capture
fi
if [ "$native" = true ]; then
    stop_isp || exit 1
else
    start_isp
fi
[ -e "$CONFIG_ROOT/camera.ini" ] || cp "$APP_ROOT/camera.ini.default" "$CONFIG_ROOT/camera.ini"
[ "$MODEL" != z2mini ] || rename_photo_scope "$CONFIG_ROOT/camera.ini"
[ -e "$CONFIG_ROOT/web.pass" ] || cp "$APP_ROOT/web.pass.default" "$CONFIG_ROOT/web.pass"
export CAMERA_APP_CONFIG=$CONFIG_ROOT/camera.ini
export CAMERA_APP_RECORD_ROOT=/mnt/mmc/DCIM/record
export CAMERA_APP_CAPTURE_ROOT=/mnt/mmc/DCIM/capture
export CAMERA_APP_READY_PATH=$READY
export CAMERA_APP_BACKEND=z1mini
export CAMERA_APP_UART=/dev/ttyS3
"$APP_ROOT/z1mini-web" -p "$WEB_PORT" >>"$WEB_LOG" 2>&1 9>&- &
web_pid=$!
(
    while sleep 5; do
        for file in "$APP_LOG" "$WEB_LOG" /tmp/gb_control.log /tmp/z1mini-isp.log /tmp/z1mini-service.log; do
            [ -f "$file" ] || continue
            if [ "$(wc -c <"$file")" -gt 524288 ]; then
                tail -c 131072 "$file" >"$file.1"
                : >"$file"
            fi
        done
    done
) 9>&- &
log_pid=$!
if [ "$MODEL" = z2mini ]; then
    (while :; do fan_control; sleep 2; done) 9>&- &
    fan_pid=$!
fi
# Its own loop: a slow card can hold up a sync, but not the supervisor.
(while :; do card_watch; sleep 5; done) 9>&- &
card_pid=$!

check_web()
{
    if ! process_alive "$web_pid"; then
        "$APP_ROOT/z1mini-web" -p "$WEB_PORT" >>"$WEB_LOG" 2>&1 9>&- &
        web_pid=$!
    fi
}
while true; do
    check_web
    if [ "$native" = false ] && ! isp_running; then
        # ISP recovery owns AX global state; reboot is safer than repeated global
        # teardown/reinitialization until native AX lifecycle is validated.
        echo 'Vendor ISP exited; leaving web UI available for recovery' >&2
        stop_child
        sleep 2
        continue
    fi
    exec 8>/tmp/camera-app.request.lock
    flock -x 8 || exit 1
    generation=$(cat "$REQUEST" 2>/dev/null || echo 0)
    printf '%s\n' "$generation" >"$STARTED.new"
    mv "$STARTED.new" "$STARTED"
    flock -u 8
    exec 8>&-
    if [ "$native" = true ]; then
        if ! stop_isp; then wait_for_restart; continue; fi
        export CAMERA_APP_Z1_NATIVE_HELPER=$APP_ROOT/ax-capture
    fi
        rm -f "$READY"
        "$APP_ROOT/camera-app" --backend z1mini --config "$CAMERA_APP_CONFIG" >>"$APP_LOG" 2>&1 9>&- &
        app_pid=$!
        ok=false
        for _ in $(seq 1 45); do
            [ -f "$READY" ] && ok=true && break
            process_alive "$app_pid" || break
            [ "$(cat "$REQUEST" 2>/dev/null || echo 0)" != "$generation" ] && break
            sleep 1
        done
        if [ "$ok" = false ]; then
            stop_child
            if [ "$(cat "$REQUEST" 2>/dev/null || echo 0)" = "$generation" ]; then
                echo 'Z1-Mini startup failed; entering recovery' >&2
                wait_for_restart
            fi
            continue
        fi
    # A web request can race the fork after its PID scan. Observe the request
    # ourselves as well, so a missed old instance cannot block a switch.
    while process_alive "$app_pid"; do
        check_web
        mount_whole_card
        if [ "$native" = false ] && ! isp_running; then
            stop_child
            break
        fi
        if [ "$(cat "$REQUEST" 2>/dev/null || echo 0)" != "$generation" ]; then
            stop_child
            break
        fi
        sleep 1
    done
    # BusyBox ash reaps exited children through SIGCHLD.
    app_pid=
    rm -f "$READY"
    # An intentional web restart increments REQUEST; other exits await recovery.
    if [ "$(cat "$REQUEST" 2>/dev/null || echo 0)" = "$generation" ]; then
        wait_for_restart
    fi
    sleep 1
done
