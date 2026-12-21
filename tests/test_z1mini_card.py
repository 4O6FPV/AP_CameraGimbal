#!/usr/bin/env python3
"""The Z1/Z2-Mini supervisor mounts a microSD card that has no partition table,
once each time one appears, and leaves partitioned cards and eMMC alone."""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
service = (ROOT / 'packaging/z1mini/service.sh').read_text()
match = re.search(r'^CARD_MOUNT=.*?^mount_whole_card\(\)\n\{\n.*?^\}\n', service, re.S | re.M)
assert match, 'mount_whole_card is missing from service.sh'
function = match.group(0)

with tempfile.TemporaryDirectory(prefix='z1mini-card-') as directory:
    root = Path(directory)
    fake = root / 'bin'
    fake.mkdir()
    # Records each call; mounts the card unless MOUNT_FAILS is set.
    (fake / 'mount').write_text('#!/bin/sh\necho "$1 $2" >>"$MOUNT_CALLS"\n'
                                '[ -z "$MOUNT_FAILS" ] || exit 32\n'
                                'echo "$1 $2 vfat rw 0 0" >>"$CARD_MOUNTS"\n')
    (fake / 'mount').chmod(0o755)
    script = function + '''
card() { mkdir -p "$CARD_SYS/$1/device"; echo "$2" >"$CARD_SYS/$1/device/type"; }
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
: >"$CARD_MOUNTS"; rm -r "$CARD_SYS/mmcblk1"
mount_whole_card; card mmcblk1 SD
MOUNT_FAILS=1 mount_whole_card 2>"$LOG"
MOUNT_FAILS=1 mount_whole_card 2>>"$LOG"
[ "$(calls)" = 2 ] || exit 16
[ "$(grep -c 'no partition table and no filesystem' "$LOG")" = 1 ] || exit 17
'''
    env = {'PATH': f'{fake}:/usr/bin:/bin', 'CARD_MOUNT': str(root / 'mnt/mmc'),
           'CARD_SYS': str(root / 'sys/block'), 'CARD_DEV': str(root / 'dev'),
           'CARD_MOUNTS': str(root / 'mounts'), 'MOUNT_CALLS': str(root / 'calls'),
           'LOG': str(root / 'log')}
    (root / 'sys/block').mkdir(parents=True)
    result = subprocess.run(['sh', '-c', script], env=env, capture_output=True, text=True)
    assert result.returncode == 0, (result.returncode, result.stdout, result.stderr)
print('PASS Z1/Z2-Mini microSD: a card without a partition table is mounted once; '
      'partitioned cards and eMMC are left to the hotplug script')
