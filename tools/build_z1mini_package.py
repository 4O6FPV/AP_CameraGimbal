#!/usr/bin/env python3
"""Build the XFRobot application's ordinary ZIP overlay, without contacting hardware.

The Z1-Mini and Z2-Mini share the AX620A platform and this overlay layout. Each
package names its camera in the manifest, its web server and its runtime files,
so one camera's web updater refuses the other's package."""
import argparse
import hashlib
import json
import re
from pathlib import Path
from web_assets import HEVC_ASSETS, valid_asset_name
import struct
import subprocess
import zipfile

ROOT = Path(__file__).resolve().parents[1]
MODELS = ('z1mini', 'z2mini')
# The Z2-Mini runs the Z1-Mini supervisor and boot hook under its own names.
# CAMERA_APP_Z1_NATIVE_HELPER is the AX620A helper protocol and stays as is.
MODEL_TEXT = {
    'z2mini': ((b'z1mini', b'z2mini'), (b'Z1-Mini', b'Z2-Mini'),
               (b'/opt/bin/gcu/ipc/imx415.json', b'/opt/bin/gcu/ipc/imx415_mini212_pip.json')),
}


def for_model(data, model):
    for old, new in MODEL_TEXT.get(model, ()):
        data = data.replace(old, new)
    if model != 'z1mini' and re.search(rb'z1mini|Z1-Mini', data):
        raise ValueError(f'{model}: Z1-Mini name left in a shared packaging script')
    return data


def arm_binary(path):
    data = path.read_bytes()
    if (data[:7] != b'\x7fELF\x01\x01\x01' or len(data) < 52 or
            struct.unpack_from('<H', data, 18)[0] != 40 or
            not struct.unpack_from('<I', data, 36)[0] & 0x400):
        raise ValueError(f'{path}: expected ARM ELF32 little-endian hard-float executable')
    versions = subprocess.check_output(['readelf', '--version-info', str(path)], text=True)
    required = [tuple(map(int, v.split('.'))) for v in re.findall(r'Name: GLIBC_([0-9.]+)', versions)]
    if not required or max(required) > (2, 25):
        raise ValueError(f'{path}: symbol requirements exceed camera glibc 2.25: {required}')
    program = subprocess.check_output(['readelf', '-l', str(path)], text=True)
    if '/lib/ld-linux-armhf.so.3' not in program:
        raise ValueError(f'{path}: wrong ARM runtime interpreter')
    return data


def build(output, native_capture=None, model='z1mini'):
    if model not in MODELS:
        raise ValueError(f'unknown XFRobot model: {model}')
    if model != 'z1mini' and native_capture is None:
        # The retained-ISP development package needs the Z1-Mini vendor ISP files.
        raise ValueError(f'{model}: only native-capture packages are supported')
    web = model + '-web'
    payload = {
        'camera-app': arm_binary(ROOT / 'camera_app/build' / model / 'camera-app'),
        web: arm_binary(ROOT / 'web' / web),
        'service.sh': for_model((ROOT / 'packaging/z1mini/service.sh').read_bytes(), model),
        'camera.ini.default': (ROOT / 'packaging' / model / 'camera.ini').read_bytes(),
        'web.pass.default': b'ardupilot\n',
        'README.md': (ROOT / 'packaging' / model / 'README.md').read_bytes(),
    }
    webroot = ROOT / 'web/webroot'
    assets = sorted(path for path in webroot.rglob('*') if path.is_file())
    if not assets:
        raise ValueError(f'{webroot}: missing web assets')
    for path in assets:
        relative = path.relative_to(webroot)
        if path.is_symlink():
            raise ValueError(f'invalid webroot asset: {path}')
        if relative.parts[0] == 'licenses':
            # Old Z1 web updaters only recognize flat manifest names. Keep
            # the complete third-party notices in an existing package member.
            payload['README.md'] += b'\n\n## ' + relative.as_posix().encode() + b'\n\n' + path.read_bytes()
            continue
        if path.name in HEVC_ASSETS:
            continue
        if path.parent != webroot or not valid_asset_name(path.name):
            raise ValueError(f'invalid webroot asset: {path}')
        payload['webroot/' + path.relative_to(webroot).as_posix()] = path.read_bytes()
    if native_capture is not None:
        payload['ax-capture'] = arm_binary(native_capture)
    revision = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip()
    dirty = subprocess.run(['git', 'diff', '--quiet', 'HEAD', '--'], cwd=ROOT).returncode != 0
    payload['manifest.json'] = (json.dumps({
        'format': 1, 'target': 'xfrobot-' + model, 'architecture': 'armv7-hardfloat-glibc',
        'revision': revision, 'dirty': dirty, 'experimental': True,
        'update_type': 'application-overlay', 'vendor_isp_required': native_capture is None,
        'vendor_isp_sha256': 'c50eb60f7d7250262d353adaa59211cb2826ca92a6981abf3fae41da580a9f04',
        'native_vin_isp': native_capture is not None, 'public_xfrobot_sdk': True,
        'protocols': ['MAVLink2', 'XFRobot'], 'web_port': 80 if native_capture is not None else 8080,
    }, indent=2) + '\n').encode()
    payload['SHA256SUMS'] = ''.join(
        f'{hashlib.sha256(data).hexdigest()}  {name}\n' for name, data in sorted(payload.items())
    ).encode()
    members = {'gcu/ap/' + name: data for name, data in payload.items()}
    # Write the startup hook last. Checksums reject partially overlaid payloads
    # on boot, but extraction itself is not power-loss atomic.
    # The vendor updater replaces all of /opt/bin/gcu, so rcS's ipc/run.sh must be supplied.
    members['gcu/ipc/run.sh'] = (ROOT / 'packaging/z1mini/run.sh').read_bytes()
    members['gcu/ipc/camera_gcu.sh'] = for_model((ROOT / 'packaging/z1mini/camera_gcu.sh').read_bytes(), model)
    if native_capture is not None:
        members['gcu/ipc/camera_gcu.sh'] = members['gcu/ipc/camera_gcu.sh'].replace(b'NATIVE=false', b'NATIVE=true')
    output.parent.mkdir(parents=True, exist_ok=True)
    temporary = output.with_suffix(output.suffix + '.tmp')
    with zipfile.ZipFile(temporary, 'w', zipfile.ZIP_DEFLATED, compresslevel=9) as archive:
        for name, data in members.items():
            info = zipfile.ZipInfo(name, (2026, 1, 1, 0, 0, 0))
            info.compress_type = zipfile.ZIP_DEFLATED
            info.create_system = 3
            executable = not name.startswith('gcu/ap/webroot/') and name.endswith(('.sh', '/camera-app', '/' + web, '/ax-capture'))
            info.external_attr = (0o100755 if executable else 0o100644) << 16
            archive.writestr(info, data)
    with zipfile.ZipFile(temporary) as archive:
        if archive.testzip() is not None:
            raise ValueError('ZIP verification failed')
    temporary.replace(output)
    checksum = hashlib.sha256(output.read_bytes()).hexdigest()
    output.with_suffix(output.suffix + '.sha256').write_text(f'{checksum}  {output.name}\n')
    print(f'{output}: {output.stat().st_size} bytes, sha256={checksum}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--native-capture', type=Path, help='include the optional AX capture executable')
    parser.add_argument('--model', choices=MODELS, default='z1mini', help='XFRobot camera (default z1mini)')
    args = parser.parse_args()
    build(args.output, args.native_capture, args.model)
