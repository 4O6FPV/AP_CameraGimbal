#!/bin/sh
# Z2-Mini recovery from the microSD card.
# XFRobot's /etc/init.d/rcS runs /mnt/mmc/post_action.sh once per boot, before
# the camera software starts. This script:
#   1. gives eth0 the default address 192.168.144.108;
#   2. if z2mini-stock-optbin.tar is also on the card, puts that backup back
#      into /opt/bin and removes the AP settings and /opt/post_action.sh;
#   3. writes recovery-log.txt on the card and renames itself to
#      post_action.done, so it runs only once.
CARD=/mnt/mmc
LOG=$CARD/recovery-log.txt
{
    echo "recovery start: $(date)"
    ifconfig eth0 192.168.144.108 netmask 255.255.255.0 up
    route add default gw 192.168.144.1 2>/dev/null
    if [ -f "$CARD/z2mini-stock-optbin.tar" ]; then
        if cd /opt/bin && rm -rf ./* && cd / && tar -xf "$CARD/z2mini-stock-optbin.tar"; then
            rm -f /opt/post_action.sh
            rm -rf /opt/ap_cameragimbal
            echo "stock /opt/bin restored"
        else
            echo "RESTORE FAILED"
        fi
    else
        echo "no backup on the card: address set only"
    fi
    ls -l /opt/bin/gcu /opt/bin/gcu/ipc
    sync
    echo "recovery end: $(date)"
} >>"$LOG" 2>&1
mv "$CARD/post_action.sh" "$CARD/post_action.done"
sync
exit 0
