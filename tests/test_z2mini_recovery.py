#!/usr/bin/env python3
"""The Z2-Mini's microSD recovery script, packaging/z2mini/post_action.sh: it
restores the stock /opt/bin from the backup beside it only once the whole
backup has been read and its SHA-256 matches the one saved beside it, and it
stays on the card to run again at the next boot when the restore did not
happen. In a folder standing in for the camera's /, with ifconfig and route
that only log what they were asked."""
import hashlib
import io
import os
from pathlib import Path
import shutil
import subprocess
import tarfile
import tempfile

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT/'packaging'/'z2mini'/'post_action.sh'


def backup(files):
    """A tar of opt/bin as step 1 of the release notes makes it."""
    data = io.BytesIO()
    with tarfile.open(fileobj=data, mode='w', format=tarfile.USTAR_FORMAT) as tar:
        for name in ['opt/bin', 'opt/bin/gcu', 'opt/bin/gcu/ipc']:
            info = tarfile.TarInfo(name)
            info.type, info.mode = tarfile.DIRTYPE, 0o755
            tar.addfile(info)
        for name, content in files.items():
            info = tarfile.TarInfo(name)
            info.size, info.mode = len(content), 0o755
            tar.addfile(info, io.BytesIO(content))
    return data.getvalue()


STOCK = {'opt/bin/gcu/ipc/main': b'\x7fELF stock main' + bytes(20000), 'opt/bin/gcu/ip_info': b'#!/bin/sh\n'}

with tempfile.TemporaryDirectory(prefix='z2mini-recovery-') as directory:
    work = Path(directory)
    tools = work/'tools'
    tools.mkdir()
    for name in ('ifconfig', 'route'):
        (tools/name).write_text(f'#!/bin/sh\necho "{name} $*" >>"{work}/network.log"\n')
        (tools/name).chmod(0o755)

    def camera_digest(archive):
        """The camera's sha256sum line for the backup, as step 1 saves it."""
        return f'{hashlib.sha256(archive).hexdigest()}  /tmp/optbin.tar\n'.encode()

    def boot(case, archive, digest=camera_digest):
        """Runs the script as rcS does, on a card holding it, the backup and the
        backup's SHA-256 file: digest(archive), or none for digest None."""
        card, root = work/case/'card', work/case/'root'
        (root/'opt'/'bin'/'gcu'/'ipc').mkdir(parents=True)
        (root/'opt'/'bin'/'gcu'/'ipc'/'main').write_bytes(b'AP overlay main')
        (root/'opt'/'bin'/'gcu'/'run.sh').write_text('AP overlay\n')
        (root/'opt'/'ap_cameragimbal').mkdir()
        (root/'opt'/'post_action.sh').write_text('ip_info copy\n')
        card.mkdir()
        shutil.copy(SCRIPT, card/'post_action.sh')
        if archive is not None:
            (card/'z2mini-stock-optbin.tar').write_bytes(archive)
            if digest is not None:
                (card/'z2mini-stock-optbin.tar.sha256').write_bytes(digest(archive))
        env = dict(os.environ, PATH=f'{tools}:{os.environ["PATH"]}', Z2_RECOVERY_CARD=str(card),
                   Z2_RECOVERY_ROOT=str(root))
        subprocess.run(['sh', str(card/'post_action.sh')], env=env, check=True, timeout=30)
        return card, root, (card/'recovery-log.txt').read_text()

    # The step 1 backup: /opt/bin is XFRobot's again, the overlay's settings
    # go, and the script renames itself.
    card, root, log = boot('good', backup(STOCK))
    assert 'stock /opt/bin restored' in log, log
    assert (root/'opt'/'bin'/'gcu'/'ipc'/'main').read_bytes() == STOCK['opt/bin/gcu/ipc/main'], log
    assert not (root/'opt'/'bin'/'gcu'/'run.sh').exists(), log
    assert not (root/'opt'/'ap_cameragimbal').exists() and not (root/'opt'/'post_action.sh').exists(), log
    assert (card/'post_action.done').exists() and not (card/'post_action.sh').exists(), log
    assert 'ifconfig eth0 192.168.144.108 netmask 255.255.255.0 up' in (work/'network.log').read_text()

    # The SHA-256 from Windows instead: certutil's output, with CRLF.
    def certutil(archive):
        return (f'SHA256 hash of z2mini-stock-optbin.tar:\r\n{hashlib.sha256(archive).hexdigest()}\r\n'
                'CertUtil: -hashfile command completed successfully.\r\n').encode()
    card, root, log = boot('certutil', backup(STOCK), certutil)
    assert 'stock /opt/bin restored' in log and (card/'post_action.done').exists(), log

    # A backup cut short or damaged in copying, or without its SHA-256: nothing
    # is removed, and the script runs again at the next boot. The SHA-256 is
    # the whole backup's, saved before the copy. A copy of full length whose
    # end is zeros, as a card can keep when writing stopped, lists as a tar
    # with XFRobot's main program: only its SHA-256 shows the damage.
    whole = backup(STOCK)
    start = whole.index(b'\x7fELF stock main')
    zeroed = whole[:start] + bytes(len(whole) - start)
    saved = lambda archive: camera_digest(whole)
    for case, archive, digest in [('truncated', whole[:len(whole) // 2], saved),
                                  ('cut in a run of zeros', whole[:2048 + 8192], saved),
                                  ('cut at a block before the end', whole[:whole.rindex(b'#!/bin/sh') + 512], saved),
                                  ('zeros to the end', zeroed, saved),
                                  ('no SHA-256 file', whole, None),
                                  ('SHA-256 of another backup', whole, lambda archive: camera_digest(zeroed)),
                                  ('not the backup', backup({'opt/bin/other': b'x'}), camera_digest)]:
        card, root, log = boot(case.replace(' ', '-'), archive, digest)
        assert 'BACKUP NOT USED' in log and 'restored' not in log, (case, log)
        assert (root/'opt'/'bin'/'gcu'/'ipc'/'main').read_bytes() == b'AP overlay main', (case, log)
        assert (root/'opt'/'bin'/'gcu'/'run.sh').exists() and (root/'opt'/'ap_cameragimbal').exists(), (case, log)
        assert (card/'post_action.sh').exists() and not (card/'post_action.done').exists(), (case, log)
        assert 'runs again at the next boot' in log, (case, log)

    # No backup: the address only, once.
    card, root, log = boot('address', None)
    assert 'no backup on the card: address set only' in log, log
    assert (root/'opt'/'bin'/'gcu'/'run.sh').exists() and (card/'post_action.done').exists(), log

print('PASS Z2-Mini microSD recovery: the step 1 backup restored with its SHA-256 from the camera or certutil, '
      'a cut-short, zero-filled or wrong one, or one without a matching SHA-256, left unused with the script kept '
      'for the next boot, the address alone without a backup')
