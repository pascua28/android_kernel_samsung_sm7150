#!/system/bin/sh
MODULE_PATH="/sys/module/susfs_guard_lkm"
STATUS="/data/adb/susfs_guard_lkm.status"
LOG="/data/adb/susfs_guard_lkm.log"

if [ -d "$MODULE_PATH" ]; then
    echo "SUSFS Guard LKM: LOADED"
else
    echo "SUSFS Guard LKM: NOT LOADED"
    if [ -f "$STATUS" ]; then
        echo "Last result: $(cat "$STATUS")"
    fi
    echo "Check $LOG"
fi
