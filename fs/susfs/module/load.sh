#!/system/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# Load the fixed susfs_guard_lkm.ko once at boot.

MODDIR=${0%/*}
[ -f "$MODDIR/disable" ] && exit 0
[ -f "$MODDIR/remove" ] && exit 0
[ "$(getprop persist.sys.safemode)" != 1 ] || exit 0
[ "$(getprop ro.sys.safemode)" != 1 ] || exit 0

umask 077

set_description() {
    prop="$MODDIR/module.prop"
    [ -f "$prop" ] || return 0
    sed -i "s#^description=.*#description=$1#" "$prop" 2>/dev/null
}

exec >"$MODDIR/load.log" 2>&1
echo "susfs_guard_lkm loader: $(date)"

BOOT_ID=$(cat /proc/sys/kernel/random/boot_id 2>/dev/null)
REL=$(cat /proc/sys/kernel/osrelease 2>/dev/null)
[ -n "$REL" ] || REL="unknown"

# Do not load twice.
if [ -d /sys/module/susfs_guard_lkm ]; then
    if [ -f "$MODDIR/early_state" ] &&
       [ "$(head -n1 "$MODDIR/early_state" 2>/dev/null)" = "$BOOT_ID" ]; then
        EREL=$(sed -n '2p' "$MODDIR/early_state" 2>/dev/null)
        echo "susfs_guard_lkm was loaded early this boot; nothing to do."
        set_description "✅ early loaded | kernel ${EREL:-$REL}"
    else
        echo "susfs_guard_lkm is already loaded; nothing to do."
        set_description "✅ loaded | kernel $REL"
    fi
    exit 0
fi

# Do not stack on another SUSFS implementation.
if [ -e /proc/susfs_path ]; then
    echo "susfs already present from another source; nothing to do."
    set_description "✅ present (built-in) | kernel $REL"
    exit 0
fi

KO="$MODDIR/lkm/susfs_guard_lkm.ko"

[ -s "$KO" ] || {
    echo "load failed: missing or empty $KO"
    set_description "❌ missing susfs_guard_lkm.ko | kernel $REL"
    exit 1
}

echo "kernel $REL"
echo "module: $KO"

LOAD_TIMEOUT=60
TIMEOUT_LOG=/data/adb/susfsload_timeout.log
TIMEOUT_DMESG_LOG=/data/adb/susfsload_timeout_dmesg.log
TIMEOUT_BIN=""

for candidate in timeout /system/bin/timeout; do
    if command -v "$candidate" >/dev/null 2>&1; then
        TIMEOUT_BIN=$(command -v "$candidate")
        break
    fi
done

DMESG_PID=""

dmesg_stop() {
    if [ -n "$DMESG_PID" ]; then
        kill "$DMESG_PID" 2>/dev/null
        wait "$DMESG_PID" 2>/dev/null
        DMESG_PID=""
    fi
}

dmesg_start() {
    {
        echo "susfs_guard_lkm load dmesg: $(date)"
        echo "kernel: $REL"
        echo "module: $KO"
        echo "limit: ${LOAD_TIMEOUT}s"
        echo "--- dmesg from load start ---"
        exec dmesg -W
    } > "$TIMEOUT_DMESG_LOG" 2>&1 &
    DMESG_PID=$!
}

if [ ! -x /data/adb/ksu/bin/ksud ]; then
    KSUD="$(command -v ksud 2>/dev/null)"
else
    KSUD="/data/adb/ksu/bin/ksud"
fi

if [ -n "$TIMEOUT_BIN" ]; then
    dmesg_start

    # Reuse the pre-computed probe map when available.
    "$TIMEOUT_BIN" "$LOAD_TIMEOUT" \
        "$KSUD" insmod "$KO" expose_proc=1

    rc=$?
else
    echo "load failed: no timeout utility available"
    rc=1
fi

if [ "$rc" = 124 ]; then
    echo "load timed out after ${LOAD_TIMEOUT}s"
    dmesg_stop

    echo "--- load timed out after ${LOAD_TIMEOUT}s ---" \
        >> "$TIMEOUT_DMESG_LOG" 2>/dev/null

    chmod 0600 "$TIMEOUT_DMESG_LOG" 2>/dev/null

    {
        echo "susfs_guard_lkm load timeout: $(date)"
        echo "kernel: $REL"
        echo "module: $KO"
        echo "--- load.log ---"
        cat "$MODDIR/load.log"
    } > "$TIMEOUT_LOG" 2>&1

    chmod 0600 "$TIMEOUT_LOG" 2>/dev/null
    set_description "❌ load timed out after ${LOAD_TIMEOUT}s | kernel $REL"
    exit 124
fi

dmesg_stop
rm -f "$TIMEOUT_DMESG_LOG"

if [ "$rc" = 0 ]; then
    echo "loaded successfully."

    if [ "$SUSFS_LOAD_MODE" = early ]; then
        {
            cat /proc/sys/kernel/random/boot_id 2>/dev/null
            echo "$REL"
        } > "$MODDIR/early_state" 2>/dev/null

        set_description "✅ early loaded | kernel $REL"
    else
        set_description "✅ loaded | kernel $REL"
    fi
else
    echo "ksud insmod failed: $rc"
    set_description "❌ load failed: ksud insmod rc=$rc | kernel $REL"
fi

exit "$rc"
