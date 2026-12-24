#!/bin/sh
# Z2-Mini recovery from the microSD card.
# XFRobot's /etc/init.d/rcS runs /mnt/mmc/post_action.sh once per boot, before
# the camera software starts. This script:
#   1. gives eth0 the default address 192.168.144.108;
#   2. if z2mini-stock-optbin.tar is also on the card, checks its SHA-256
#      against z2mini-stock-optbin.tar.sha256 beside it, reads it to its end
#      and, if it holds XFRobot's software, puts it back into /opt/bin and
#      removes the AP settings and /opt/post_action.sh;
#   3. writes recovery-log.txt on the card and renames itself to
#      post_action.done, so it runs only once. After a failed restore it stays,
#      and runs again at the next boot.
# Z2_RECOVERY_CARD and Z2_RECOVERY_ROOT stand in for /mnt/mmc and / in tests.
CARD=${Z2_RECOVERY_CARD:-/mnt/mmc}
ROOT=${Z2_RECOVERY_ROOT:-}
LOG=$CARD/recovery-log.txt
BACKUP=$CARD/z2mini-stock-optbin.tar
# The backup's SHA-256: the camera's sha256sum line saved in step 1, or
# certutil's output on Windows. Its first 64-digit hex word counts.
DIGEST=$BACKUP.sha256
LIST=/tmp/z2mini-optbin.list
finished=true
{
    echo "recovery start: $(date)"
    ifconfig eth0 192.168.144.108 netmask 255.255.255.0 up
    route add default gw 192.168.144.1 2>/dev/null
    if [ -f "$BACKUP" ]; then
        # The whole backup is read before /opt/bin is emptied. One without its
        # SHA-256 beside it, with another SHA-256 (damaged, though of full
        # length), cut short (smaller than its own listing, or not ending in a
        # tar's zero blocks), unreadable or not the step 1 backup leaves
        # /opt/bin as it is.
        expected=
        [ -f "$DIGEST" ] && expected=$(tr -d '\r' <"$DIGEST" | tr 'A-F' 'a-f' |
            awk '{for (i = 1; i <= NF; i++) if (length($i) == 64 && $i !~ /[^0-9a-f]/) {print $i; exit}}')
        actual=$(sha256sum "$BACKUP" | awk '{print $1}')
        if [ -z "$expected" ]; then
            echo "BACKUP NOT USED: no SHA-256 in $DIGEST; /opt/bin unchanged"
            finished=false
        elif [ "$actual" != "$expected" ]; then
            echo "BACKUP NOT USED: its SHA-256 $actual does not match $DIGEST ($expected); /opt/bin unchanged"
            finished=false
        elif ! tar -tvf "$BACKUP" >"$LIST" || ! grep -qE ' (\./)?opt/bin/gcu/ipc/main$' "$LIST" ||
           [ "$(awk '{n += 512 + int(($3 + 511) / 512) * 512} END {print n + 1024}' "$LIST")" -gt \
             "$(wc -c <"$BACKUP" | tr -d ' ')" ] ||
           [ "$(tail -c 1024 "$BACKUP" | tr -d '\000' | wc -c | tr -d ' ')" != 0 ]; then
            echo "BACKUP NOT USED: cut short, unreadable or not the step 1 backup; /opt/bin unchanged"
            finished=false
        elif cd "$ROOT/opt/bin" && rm -rf ./* && cd "$ROOT/" && tar -xf "$BACKUP"; then
            rm -f "$ROOT/opt/post_action.sh"
            rm -rf "$ROOT/opt/ap_cameragimbal"
            echo "stock /opt/bin restored"
        else
            echo "RESTORE FAILED"
            finished=false
        fi
        rm -f "$LIST"
    else
        echo "no backup on the card: address set only"
    fi
    ls -l "$ROOT/opt/bin/gcu" "$ROOT/opt/bin/gcu/ipc"
    if [ "$finished" = true ]; then
        mv "$CARD/post_action.sh" "$CARD/post_action.done"
    else
        echo "post_action.sh stays on the card and runs again at the next boot"
    fi
    sync
    echo "recovery end: $(date)"
} >>"$LOG" 2>&1
sync
exit 0
