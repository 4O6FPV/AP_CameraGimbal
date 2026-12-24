#!/usr/bin/env python3
"""The Z1/Z2-Mini supervisor mounts a microSD card that has no partition table,
once each time one appears, and leaves partitioned cards and eMMC alone; a card
whose device node comes late is mounted once it is there. Every 5 s while a
card is mounted it syncs it, so the exFAT driver can mark it clean once nothing
is being written, and names its filesystem once per card."""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
service = (ROOT / 'packaging/z1mini/service.sh').read_text()
match = re.search(r'^CARD_MOUNT=.*?^mount_whole_card\(\)\n\{\n.*?^\}\n', service, re.S | re.M)
assert match, 'mount_whole_card is missing from service.sh'
function = match.group(0)
watch = re.search(r'^card_seen=\ncard_watch\(\)\n\{\n.*?^\}\n', service, re.S | re.M)
assert watch, 'card_watch is missing from service.sh'
assert re.search(r'^\(while :; do card_watch; sleep 5; done\) 9>&- &\ncard_pid=\$!$', service, re.M)
assert '"$fan_pid" "$card_pid"; do' in service, 'stop() leaves the card loop running'

with tempfile.TemporaryDirectory(prefix='z1mini-card-') as directory:
    root = Path(directory)
    fake = root / 'bin'
    fake.mkdir()
    # Records each call; mounts the card unless MOUNT_FAILS is set or, as
    # mount does, its device node is missing.
    (fake / 'mount').write_text('#!/bin/sh\necho "$1 $2" >>"$MOUNT_CALLS"\n'
                                '[ -z "$MOUNT_FAILS" ] && [ -e "$1" ] || exit 32\n'
                                'echo "$1 $2 vfat rw 0 0" >>"$CARD_MOUNTS"\n')
    (fake / 'mount').chmod(0o755)
    (fake / 'sync').write_text('#!/bin/sh\necho sync >>"$SYNC_CALLS"\n')
    (fake / 'sync').chmod(0o755)
    script = function + watch.group(0) + '''
card() { mkdir -p "$CARD_SYS/$1/device" "$CARD_DEV"; echo "$2" >"$CARD_SYS/$1/device/type"; : >"$CARD_DEV/$1"; }
calls() { wc -l <"$MOUNT_CALLS" | tr -d ' '; }
: >"$MOUNT_CALLS"; : >"$CARD_MOUNTS"
# No card: nothing to do.
mount_whole_card; [ "$(calls)" = 0 ] || exit 10
# eMMC and a partitioned SD card are not ours to mount.
card mmcblk0 MMC
card mmcblk1 SD; mkdir "$CARD_SYS/mmcblk1/mmcblk1p1"
mount_whole_card; [ "$(calls)" = 0 ] || exit 11
# A card without a partition table is mounted, once.
rm -r "$CARD_SYS/mmcblk1/mmcblk1p1"
mount_whole_card 2>"$LOG"
[ "$(calls)" = 1 ] && grep -q "^$CARD_DEV/mmcblk1 $CARD_MOUNT\\$" "$MOUNT_CALLS" || exit 12
[ -d "$CARD_MOUNT/DCIM/record" ] && [ -d "$CARD_MOUNT/DCIM/capture" ] || exit 13
grep -q 'Mounted microSD card mmcblk1' "$LOG" || exit 14
mount_whole_card; mount_whole_card; [ "$(calls)" = 1 ] || exit 15
# Removed and unmounted: a new card is tried again; one without a filesystem
# is reported once, not retried every second.
: >"$CARD_MOUNTS"; rm -r "$CARD_SYS/mmcblk1"; rm "$CARD_DEV/mmcblk1"
mount_whole_card; card mmcblk1 SD
MOUNT_FAILS=1 mount_whole_card 2>"$LOG"
MOUNT_FAILS=1 mount_whole_card 2>>"$LOG"
[ "$(calls)" = 2 ] || exit 16
[ "$(grep -c 'no partition table and no filesystem' "$LOG")" = 1 ] || exit 17
# A card whose device node comes after its block entry: nothing tried until
# the node is there, then mounted.
: >"$CARD_MOUNTS"; rm -r "$CARD_SYS/mmcblk1"; rm "$CARD_DEV/mmcblk1"
mount_whole_card; card mmcblk1 SD; rm "$CARD_DEV/mmcblk1"
mount_whole_card 2>"$LOG"; mount_whole_card 2>>"$LOG"
[ "$(calls)" = 2 ] && [ ! -s "$LOG" ] || exit 18
: >"$CARD_DEV/mmcblk1"
mount_whole_card 2>"$LOG"
[ "$(calls)" = 3 ] && grep -q 'Mounted microSD card mmcblk1' "$LOG" || exit 19
# No card mounted: no sync and nothing said.
syncs() { wc -l <"$SYNC_CALLS" | tr -d ' '; }
: >"$CARD_MOUNTS"; : >"$SYNC_CALLS"; : >"$LOG"
card_watch 2>>"$LOG"; [ "$(syncs)" = 0 ] && [ ! -s "$LOG" ] || exit 20
# An exFAT card: synced every time, named once.
echo "/dev/mmcblk1 $CARD_MOUNT exfat rw,relatime 0 0" >"$CARD_MOUNTS"
card_watch 2>>"$LOG"; card_watch 2>>"$LOG"; card_watch 2>>"$LOG"
[ "$(syncs)" = 3 ] || exit 21
[ "$(grep -c "^microSD card /dev/mmcblk1 on $CARD_MOUNT: exfat\\$" "$LOG")" = 1 ] || exit 22
! grep -q FAT32 "$LOG" || exit 23
# Another card, FAT32: named, with what that means.
echo "/dev/mmcblk1p1 $CARD_MOUNT vfat rw 0 0" >"$CARD_MOUNTS"
card_watch 2>>"$LOG"; card_watch 2>>"$LOG"
[ "$(syncs)" = 5 ] || exit 24
[ "$(grep -c "^microSD card /dev/mmcblk1p1 on $CARD_MOUNT: vfat\\$" "$LOG")" = 1 ] || exit 25
[ "$(grep -c 'A FAT32 card stays marked in use while mounted' "$LOG")" = 1 ] || exit 26
# Taken out and put back: named again. Other mounts are not the card.
echo "/dev/root / ext2 rw 0 0" >"$CARD_MOUNTS"
card_watch 2>>"$LOG"; [ "$(syncs)" = 5 ] || exit 27
echo "/dev/mmcblk1p1 $CARD_MOUNT vfat rw 0 0" >>"$CARD_MOUNTS"
card_watch 2>>"$LOG"
[ "$(syncs)" = 6 ] && [ "$(grep -c ": vfat\\$" "$LOG")" = 2 ] || exit 28
'''
    env = {'PATH': f'{fake}:/usr/bin:/bin', 'CARD_MOUNT': str(root / 'mnt/mmc'),
           'CARD_SYS': str(root / 'sys/block'), 'CARD_DEV': str(root / 'dev'),
           'CARD_MOUNTS': str(root / 'mounts'), 'MOUNT_CALLS': str(root / 'calls'),
           'LOG': str(root / 'log'), 'SYNC_CALLS': str(root / 'syncs')}
    (root / 'sys/block').mkdir(parents=True)
    result = subprocess.run(['sh', '-c', script], env=env, capture_output=True, text=True)
    assert result.returncode == 0, (result.returncode, result.stdout, result.stderr)
print('PASS Z1/Z2-Mini microSD: a card without a partition table is mounted once, also one whose '
      'device node comes late; partitioned cards and eMMC are left to the hotplug script; a mounted card is '
      'synced and its filesystem named once')
