#!/system/bin/sh
MODDIR="${0%/*}"
KO="$MODDIR/lkm/susfs_guard_lkm.ko"
LOG="/data/adb/susfs_guard_lkm.log"
STATUS="/data/adb/susfs_guard_lkm.status"
MODULE_PATH="/sys/module/susfs_guard_lkm"

log() {
    echo "[susfs_guard_lkm] $*" >> "$LOG"
}

set_status() {
    echo "$*" > "$STATUS"
    log "$*"
}

if [ -d "$MODULE_PATH" ]; then
    set_status "LOADED"
    exit 0
fi

if [ ! -x /data/adb/ksu/bin/ksud ]; then
    KSUD="$(command -v ksud 2>/dev/null)"
else
    KSUD="/data/adb/ksu/bin/ksud"
fi

if [ -z "$KSUD" ] || [ ! -x "$KSUD" ]; then
    set_status "ERROR: ksud not found"
    exit 1
fi

if [ ! -f "$KO" ]; then
    set_status "ERROR: kernel module missing"
    exit 1
fi

log "Loading kernel module: $KO"
"$KSUD" insmod "$KO" >> "$LOG" 2>&1
RC=$?

if [ -d "$MODULE_PATH" ]; then
    set_status "LOADED"
    exit 0
fi

set_status "FAILED (ksud insmod exit code: $RC)"
exit 1
