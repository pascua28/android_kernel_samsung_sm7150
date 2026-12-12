#!/system/bin/sh
ui_print "- Installing SUSFS Guard LKM"
[ -f "$MODPATH/lkm/susfs_guard_lkm.ko" ] || abort "! Missing lkm/susfs_guard_lkm.ko"
