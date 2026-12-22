#!/usr/bin/env python3
"""Z2-Mini: the flight controller's gimbal commands end manual control in the
browser, end to end: camera-app with a fake native helper, the gimbal
controller on a serial port, the web server, and MAVLink from the flight
controller.

With manual control taken in the browser, a flight controller that only holds
its target leaves it be: the browser keeps control and its arrows move the
gimbal. A setpoint 2 degrees or more away, a rate, or a region of interest
ends it, and is carried out; the browser's next request is answered 409 with
the reason, and the Live page drops its lease and says so. Clearing a region
of interest moves nothing and leaves the browser in control. Control taken
again holds while the flight controller holds its new target."""
import base64
import html
import http.client
import math
import os
from pathlib import Path
import re
import shutil
import socket
import subprocess
import tempfile
import time
from urllib.parse import urlencode
from pymavlink.dialects.v20 import ardupilotmega as mav
from test_z1mini import MCU, ROOT, port, run
import struct

MODEL = 'z2mini'
HELPER = r'''#!/usr/bin/env python3
import os, select, struct, sys, time
from pathlib import Path
assert sys.argv[1:] == ["fd:3", "0"]
root = Path(__file__).parent
frames = [(root/(size + '.h264')).read_bytes() for size in ['1920x1080', '3840x2160', '640x480']]

def send(header, data=b''):
    packet = header + data
    while packet:
        packet = packet[os.write(3, packet):]

count = 0
while True:
    for stream in (1, 0, 2):
        if stream == 1 and count % 2: continue
        send(struct.pack('<IIQII', 0x34363248, len(frames[stream]), 1000000 + count * 100000 // 3, 1, stream),
             frames[stream])
    while select.select([3], [], [], 0)[0]:
        if not os.read(3, 64): sys.exit(0)
    count += 1
    time.sleep(1/30)
'''
TAKEN = 'The flight controller moved the gimbal and has control now. Tick Enable manual gimbal control to take it back.'
# The Live page in a browser: a renewal answered 409 drops the lease, unticks
# the box, disables the arrows and shows the reason, not "Control failed".
BROWSER_SETUP = r"""
window.errors = [];
window.addEventListener('error', event => window.errors.push(event.message));
const fixture = {posts: [], taken: false};
HTMLMediaElement.prototype.load = function() {};
HTMLMediaElement.prototype.play = function() { return Promise.resolve(); };
window.fetch = async (url, options = {}) => {
  if (url === '/live/attitude.json')
    return {ok: true, json: async () => ({roll_deg: null, pitch_deg: null, yaw_deg: null, roll_rate_dps: null,
                                          pitch_rate_dps: null, yaw_rate_dps: null, zoom: 1})};
  if (url === '/live/control') {
    const action = options.body.get('action');
    fixture.posts.push(action + ' ' + options.body.get('lease'));
    if (action === 'acquire') return {ok: true, status: 200, text: async () => '0123456789abcdef0123456789abcdef'};
    if (fixture.taken) return {ok: false, status: 409, text: async () => 'TAKEN'};
    return {ok: true, status: 200, text: async () => 'Command sent'};
  }
  if (url.startsWith('/live/')) return new Promise(() => {});
  throw new Error('Unexpected request ' + url);
};
"""
BROWSER_CHECKS = r"""
const enable = document.getElementById('manual-enable');
const status = document.getElementById('control-status');
const right = document.querySelector('[data-direction=right]');
assert(enable && status && right, 'controls missing');
enable.checked = true; enable.dispatchEvent(new Event('change'));
await wait(() => enable.checked && !right.disabled);
await sleep(1200);
assert(enable.checked && fixture.posts.includes('renew 0123456789abcdef0123456789abcdef'), 'renewal ' + fixture.posts);
fixture.taken = true;
await wait(() => !enable.checked);
assert(status.textContent === 'TAKEN', 'status ' + status.textContent);
assert(right.disabled, 'arrows still enabled');
// Zoom needs no manual control: its slider stays on.
assert(!document.getElementById('live-zoom').disabled, 'zoom slider disabled after the takeover');
assert(fixture.posts.includes('release 0123456789abcdef0123456789abcdef'), 'no release ' + fixture.posts);
assert(!window.errors.length, window.errors.join('; '));
"""


def browser_check(page, script, root):
    browser = shutil.which('google-chrome') or shutil.which('chromium')
    if not browser:
        print('SKIP Z2-Mini Live page in a browser: Chrome not installed')
        return
    document = re.sub(r'<script\b[^>]*>.*?</script>', '', page, flags=re.S)
    document = re.sub(r'<link\b[^>]*>|<img\b[^>]*>', '', document)
    result = """<script>
    (async () => {
      const out = document.createElement('pre'); out.id = 'browser-test-result'; document.body.append(out);
      const assert = (ok, message) => { if (!ok) throw new Error(message); };
      const sleep = ms => new Promise(resolve => setTimeout(resolve, ms));
      const wait = async predicate => { for (let i = 0; i < 400; i++) { if (predicate()) return; await sleep(20); }
                                        throw new Error('condition timed out'); };
      try { CHECKS; out.textContent = 'PASS'; } catch (error) { out.textContent = 'FAIL ' + error.stack; }
    })();</script>""".replace('CHECKS', BROWSER_CHECKS)
    inline = f'<script data-csrf="test" data-zoom-async="1" data-hevc="0" data-zoom-free="1">{script}</script>'
    document = document.replace('</body>', '<script>' + BROWSER_SETUP + '</script>' + inline + result + '</body>')
    fixture = root/'live.html'
    fixture.write_text(document)
    ran = subprocess.run([browser, '--headless', '--no-sandbox', '--disable-gpu', '--disable-dev-shm-usage',
                          '--no-first-run', '--disable-background-networking', '--disable-component-update',
                          '--disable-extensions', '--virtual-time-budget=20000', '--user-data-dir=' + str(root/'chrome'),
                          '--dump-dom', fixture.as_uri()], capture_output=True, timeout=60)
    match = re.search(r'<pre id="browser-test-result">(.*?)</pre>', ran.stdout.decode(), re.S)
    assert ran.returncode == 0 and match, ran.stderr.decode()[-2000:]
    assert html.unescape(match[1]) == 'PASS', html.unescape(match[1])


def attitude(pitch_deg):
    """A quaternion pitching by pitch_deg, level and facing ahead."""
    half = math.radians(pitch_deg) / 2
    return [math.cos(half), 0.0, math.sin(half), 0.0]


with tempfile.TemporaryDirectory(prefix='z2mini-manual-') as directory:
    root = Path(directory)
    for size, color in [('1920x1080', 'blue'), ('3840x2160', 'green'), ('640x480', 'gray')]:
        run('ffmpeg', '-v', 'error', '-f', 'lavfi', '-i', f'color=c={color}:s={size}:r=30',
            '-frames:v', '1', '-c:v', 'libx264', '-preset', 'ultrafast', '-f', 'h264', str(root/(size + '.h264')))
    helper = root/'capture'
    helper.write_text(HELPER)
    helper.chmod(0o755)
    records = root/'records'
    records.mkdir()
    (root/'DCIM').mkdir()
    config = root/'camera.ini'
    mavport = port()
    text = (ROOT/'packaging'/MODEL/'camera.ini').read_text()
    for old, new in [('tcp_port = 16001', 'tcp_port = 0'), ('udp_port = 16001', f'udp_port = {mavport}'),
                     ('position_targeting = false', 'position_targeting = true')]:
        assert old in text, old
        text = text.replace(old, new)
    config.write_text(text)
    ready = root/'ready'
    mcu = MCU()
    env = dict(os.environ, CAMERA_APP_Z1_NATIVE_HELPER=str(helper), CAMERA_APP_RECORD_ROOT=str(records),
               CAMERA_APP_CAPTURE_ROOT=str(root/'DCIM'/'capture'), CAMERA_APP_READY_PATH=str(ready),
               CAMERA_APP_RTSP_PORT=str(port(adjacent=True)), CAMERA_APP_UART2_LINK='none')
    app = subprocess.Popen([str(ROOT/'camera_app/build'/(MODEL + '-host')/'camera-app'), '--uart', mcu.path,
                            '--config', str(config)], env=env, stdout=open(root/'app.log', 'w'),
                           stderr=subprocess.STDOUT)

    def log():
        return (root/'app.log').read_text()

    end = time.monotonic() + 18
    while not ready.exists() and app.poll() is None and time.monotonic() < end:
        time.sleep(.05)
    assert ready.exists(), log()[-3000:]

    # The web server, built as the camera runs it, in a test layout.
    web = root/(MODEL + '-web')
    (root/'web.pass').write_text('test-password\n')
    paths = {'WEBROOT_PATH': ROOT/'web/webroot', 'APP_DIR': root, 'APP_SELECTION_DIR': root, 'MEDIA_ROOT': root,
             'PASSWORD_PATH': root/'web.pass', 'REPLACEMENT_CONFIG_PATH': config,
             'REPLACEMENT_CONFIG_BACKUP_PATH': root/'config.bak', 'SESSION_PATH': root/'sessions',
             'USER_LOCK_PATH': root/'users.lock', 'UPGRADE_LOCK_PATH': root/'upgrade.lock',
             'APP_SELECTION_PATH': root/'selection', 'RUNTIME_DIR': root, 'CAMERA_READY_PATH': ready,
             'VENDOR_CAMERA_PATH': root/'vendor',
             'REPLACEMENT_CAMERA_PATH': ROOT/'camera_app/build'/(MODEL + '-host')/'camera-app',
             'SOC_TEMPERATURE_PATH': root/'soc_temp'}
    run('c++', '-std=gnu++17', '-Wno-missing-field-initializers', '-O2', '-Wall', '-Wextra', '-Werror',
        '-Wno-unused-function', '-Wno-address-of-packed-member', '-DAPCAM_TARGET=APCAM_TARGET_Z2_MINI', '-DMT11_WEB_TEST',
        '-I' + str(ROOT/'camera_app/build/mavlink/all/include'), *[f'-D{k}="{v}"' for k, v in paths.items()],
        str(ROOT/'web/mt11-web.cpp'), '-o', str(web), '-lm')
    auth = 'Basic ' + base64.b64encode(b'admin:test-password').decode()
    webport = port()
    server = subprocess.Popen([str(web), '-p', str(webport)], stdout=open(root/'web.log', 'w'),
                              stderr=subprocess.STDOUT)

    def page(path, form=None):
        connection = http.client.HTTPConnection('127.0.0.1', webport, timeout=10)
        headers = {'Authorization': auth}
        if form is not None:
            headers['Content-Type'] = 'application/x-www-form-urlencoded'
        connection.request('GET' if form is None else 'POST', path, None if form is None else urlencode(form), headers)
        response = connection.getresponse()
        body = response.read().decode()
        connection.close()
        return response.status, body

    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp.bind(('127.0.0.1', 0))
    udp.settimeout(.05)
    encoder = mav.MAVLink(None, srcSystem=1, srcComponent=1)
    parser = mav.MAVLink(None)
    acks = []

    def send(message):
        udp.sendto(message.pack(encoder), ('127.0.0.1', mavport))

    def drain():
        try:
            while True:
                for message in parser.parse_buffer(udp.recv(65536)) or []:
                    if message.get_type() == 'COMMAND_ACK':
                        acks.append((message.command, message.result))
        except socket.timeout:
            pass

    def hold(seconds, q=None, rates=(math.nan, math.nan, math.nan)):
        """The flight controller's setpoint ten times a second, with heartbeats."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            send(mav.MAVLink_heartbeat_message(mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 0,
                                               mav.MAV_STATE_STANDBY, 3))
            send(mav.MAVLink_gimbal_device_set_attitude_message(
                1, 154, mav.GIMBAL_DEVICE_FLAGS_YAW_IN_VEHICLE_FRAME, q or [math.nan] * 4, *rates))
            drain()
            time.sleep(.1)

    def pitch_sent():
        """The pitch of the last angle the gimbal controller was sent, degrees."""
        for frame in reversed(mcu.frames):
            if frame[7] == 0x10 and frame[10] == 0:
                return struct.unpack_from('<h', frame, 8)[0] / 100
        return None

    def control(action, lease):
        return page('/live/control', {'csrf': csrf, 'action': action, 'lease': lease,
                                      **({'value': '30', 'seq': '1'} if action == 'right' else {})})

    def acquire():
        status, lease = control('acquire', '')
        assert status == 200 and re.fullmatch(r'[0-9a-f]{32}', lease), (status, lease)
        return lease

    def ended(count):
        return log().count('web manual gimbal control ended: ') == count

    try:
        end = time.monotonic() + 5
        while True:
            try:
                status, live = page('/live')
                break
            except ConnectionRefusedError:
                assert time.monotonic() < end, (root/'web.log').read_text()
                time.sleep(.05)
        assert status == 200, live
        csrf = re.search(r'data-csrf="([0-9a-f]+)"', live)[1]
        # The note under the box says what takes control back, and that zoom needs none.
        assert ('Manual control keeps the gimbal while the flight controller only holds its aim; a flight controller '
                'command that moves the gimbal takes it back. Zoom works without manual control.') in live, live

        # The flight controller holds 30 degrees down; the gimbal goes there.
        hold(1.5, attitude(-30))
        down30 = pitch_sent()
        assert down30 is not None and abs(abs(down30) - 30) < .5, (down30, log()[-2000:])

        # The browser takes control. The flight controller holding its target,
        # or moving it under 2 degrees, leaves the browser in control.
        lease = acquire()
        hold(1.0, attitude(-30))
        assert control('renew', lease)[0] == 200
        assert control('right', lease)[0] == 200
        hold(.6, attitude(-31))
        assert control('renew', lease)[0] == 200 and ended(0), log()[-2000:]
        assert pitch_sent() == down30

        # 60 degrees down: the browser's control ends and the gimbal goes there.
        hold(.6, attitude(-60))
        assert ended(1), log()[-2000:]
        assert 'web manual gimbal control ended: the flight controller moved the gimbal (1/1)' in log()
        assert abs(pitch_sent() - 2 * down30) < .5, (pitch_sent(), down30)
        status, body = control('renew', lease)
        assert (status, body) == (409, TAKEN), (status, body)
        status, body = control('right', lease)
        assert (status, body) == (409, TAKEN), (status, body)

        # Taken again: holds while the flight controller holds 60 down; a
        # rate from it ends it again.
        lease = acquire()
        hold(1.0, attitude(-60))
        assert control('renew', lease)[0] == 200 and ended(1)
        hold(.5, rates=(0.0, 0.2, 0.0))
        assert ended(2) and control('renew', lease)[0] == 409, log()[-2000:]

        # Taken again while the flight controller sends rates of zero, as a
        # stick at rest does: those hold.
        hold(.5, rates=(0.0, 0.0, 0.0))
        lease = acquire()
        hold(1.0, rates=(0.0, 0.0, 0.0))
        assert control('renew', lease)[0] == 200 and ended(2), log()[-2000:]

        # Clearing a region of interest moves nothing: the browser keeps
        # control. Setting one ends it, and is accepted.
        acks.clear()
        send(mav.MAVLink_command_int_message(1, 154, mav.MAV_FRAME_GLOBAL_INT, mav.MAV_CMD_DO_SET_ROI_NONE,
                                             0, 0, 0, 0, 0, 0, 0, 0, 0))
        hold(.5, rates=(0.0, 0.0, 0.0))
        assert (mav.MAV_CMD_DO_SET_ROI_NONE, mav.MAV_RESULT_ACCEPTED) in acks, acks
        assert control('renew', lease)[0] == 200 and ended(2), log()[-2000:]
        send(mav.MAVLink_command_int_message(1, 154, mav.MAV_FRAME_GLOBAL_INT, mav.MAV_CMD_DO_SET_ROI_LOCATION,
                                             0, 0, 0, 0, 0, 0, -351234567, 1491234567, 610.0))
        hold(.5, rates=(0.0, 0.0, 0.0))
        assert (mav.MAV_CMD_DO_SET_ROI_LOCATION, mav.MAV_RESULT_ACCEPTED) in acks, acks
        assert ended(3) and 'web manual gimbal control ended: a region of interest was set' in log(), log()[-2000:]
        assert control('renew', lease)[0] == 409

        # A ground station's denied region of interest ends nothing.
        lease = acquire()
        acks.clear()
        send(mav.MAVLink_command_int_message(1, 154, mav.MAV_FRAME_LOCAL_NED, mav.MAV_CMD_DO_SET_ROI_LOCATION,
                                             0, 0, 0, 0, 0, 0, 1, 2, 3.0))
        hold(.5, rates=(0.0, 0.0, 0.0))
        assert (mav.MAV_CMD_DO_SET_ROI_LOCATION, mav.MAV_RESULT_DENIED) in acks, acks
        assert control('renew', lease)[0] == 200 and ended(3), log()[-2000:]
        control('release', lease)

        status, script = page('/live.js')
        assert status == 200 and 'error.taken = response.status === 409' in script, script[:200]
        browser_check(live, script, root)
        assert app.poll() is None, log()[-3000:]
    finally:
        server.terminate()
        server.wait(10)
        app.terminate()
        app.wait(10)
        mcu.close()

print('PASS Z2-Mini manual control: the flight controller holding its target leaves the browser in control; '
      'a new setpoint, a rate or a region of interest ends it (409 with the reason, the Live page unticks); '
      'clearing a region of interest or a denied one does not')
