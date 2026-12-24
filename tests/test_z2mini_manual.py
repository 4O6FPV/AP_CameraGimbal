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
of interest moves nothing and leaves the browser in control, as does a
setpoint refused for want of the vehicle's attitude. Control taken again holds
while the flight controller holds its new target. Setpoints past straight down
or up, to the gimbal's limits, go there at their own yaw, not half a turn
away; a step of a degree across vertical leaves the browser in control, as
does a step of 0.2 degrees near vertical in a setpoint with roll. Past
vertical with roll, the gimbal goes to the pitch and yaw it can reach, and a
change of roll across half a degree leaves the browser in control. A
quaternion that names no attitude (all zero) is refused: it ends no control,
and is not held as the flight controller's target, so its next setpoint ends
control taken while it was sent. A change from rates to an angle is another
mode, also with the quaternion that came with the rates.

Where a change is expected, the flight controller's setpoint is sent until it
is seen, for at most 4 s, within the browser's 5 s lease; where none should
come, for a fixed time."""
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


def attitude(pitch_deg, yaw_deg=0.0, roll_deg=0.0):
    """A quaternion turning by yaw_deg, then pitching by pitch_deg, then
    rolling by roll_deg, as ArduPilot's from_euler builds it (its gimbal
    setpoints have no roll)."""
    roll, pitch, yaw = (math.radians(angle) / 2 for angle in (roll_deg, pitch_deg, yaw_deg))
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch),
                              math.cos(yaw), math.sin(yaw))
    return [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy]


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

    def hold(seconds, q=None, rates=(math.nan, math.nan, math.nan), flags=mav.GIMBAL_DEVICE_FLAGS_YAW_IN_VEHICLE_FRAME):
        """The flight controller's setpoint ten times a second, with heartbeats."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            send(mav.MAVLink_heartbeat_message(mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 0,
                                               mav.MAV_STATE_STANDBY, 3))
            send(mav.MAVLink_gimbal_device_set_attitude_message(1, 154, flags, q or [math.nan] * 4, *rates))
            drain()
            time.sleep(.1)

    def hold_until(seen, q=None, rates=(math.nan, math.nan, math.nan),
                   flags=mav.GIMBAL_DEVICE_FLAGS_YAW_IN_VEHICLE_FRAME, limit=4.0):
        """The flight controller's setpoint until seen() is true, for at most
        limit seconds, under the browser's 5 s lease; whether it was seen."""
        end = time.monotonic() + limit
        while True:
            hold(.1, q, rates, flags)
            if seen():
                return True
            if time.monotonic() >= end:
                return False

    def pitch_sent():
        """The pitch of the last angle the gimbal controller was sent, degrees."""
        for frame in reversed(mcu.frames):
            if frame[7] == 0x10 and frame[10] == 0:
                return struct.unpack_from('<h', frame, 8)[0] / 100
        return None

    def yaw_sent():
        """The yaw of the last angle the gimbal controller was sent, degrees."""
        for frame in reversed(mcu.frames):
            if frame[7] == 0x10 and frame[10] == 0:
                return struct.unpack_from('<h', frame, 11)[0] / 100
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

        # Setpoints past straight down or up go there, to the gimbal's limits
        # (110 down and 100 up, upright), at their own yaw: read as Euler
        # angles, -110 at yaw 0 was -70 half a turn away, at the yaw limit.
        for pitch, yaw in [(-110, 0), (-95, 0), (-91, 30), (-89, 30), (95, 0), (91, -40), (100, 0), (89, -40)]:
            assert hold_until(lambda: (pitch_sent(), yaw_sent()) == (pitch, yaw), attitude(pitch, yaw)), \
                (pitch, yaw, pitch_sent(), yaw_sent(), log()[-2000:])

        # The flight controller holds 30 degrees down; the gimbal goes there.
        assert hold_until(lambda: pitch_sent() is not None and abs(abs(pitch_sent()) - 30) < .5, attitude(-30)), \
            (pitch_sent(), log()[-2000:])
        down30 = pitch_sent()

        # The browser takes control. The flight controller holding its target,
        # or moving it under 2 degrees, leaves the browser in control.
        lease = acquire()
        hold(1.0, attitude(-30))
        assert control('renew', lease)[0] == 200
        assert control('right', lease)[0] == 200
        hold(.6, attitude(-31))
        assert control('renew', lease)[0] == 200 and ended(0), log()[-2000:]
        assert pitch_sent() == down30
        # A roll rate alone, with neither pitch nor yaw, asks for nothing the
        # gimbal can do: it is refused, and the browser keeps control.
        hold(.5, rates=(0.5, math.nan, math.nan))
        assert control('renew', lease)[0] == 200 and ended(0), log()[-2000:]
        assert pitch_sent() == down30

        # 60 degrees down: the browser's control ends and the gimbal goes there.
        assert hold_until(lambda: ended(1) and abs(pitch_sent() - 2 * down30) < .5, attitude(-60)), \
            (pitch_sent(), down30, log()[-2000:])
        assert 'web manual gimbal control ended: the flight controller moved the gimbal (1/1)' in log()
        status, body = control('renew', lease)
        assert (status, body) == (409, TAKEN), (status, body)
        status, body = control('right', lease)
        assert (status, body) == (409, TAKEN), (status, body)

        # Taken again: holds while the flight controller holds 60 down; a
        # rate from it ends it again.
        lease = acquire()
        hold(1.0, attitude(-60))
        assert control('renew', lease)[0] == 200 and ended(1)
        assert hold_until(lambda: ended(2), rates=(0.0, 0.2, 0.0)), log()[-2000:]
        assert control('renew', lease)[0] == 409

        # Taken again while the flight controller sends rates of zero, as a
        # stick at rest does: those hold.
        hold(1.0, rates=(0.0, 0.0, 0.0))
        lease = acquire()
        hold(1.0, rates=(0.0, 0.0, 0.0))
        assert control('renew', lease)[0] == 200 and ended(2), log()[-2000:]

        # Clearing a region of interest moves nothing: the browser keeps
        # control. Setting one ends it, and is accepted.
        acks.clear()
        send(mav.MAVLink_command_int_message(1, 154, mav.MAV_FRAME_GLOBAL_INT, mav.MAV_CMD_DO_SET_ROI_NONE,
                                             0, 0, 0, 0, 0, 0, 0, 0, 0))
        hold(.5, rates=(0.0, 0.0, 0.0))
        assert hold_until(lambda: (mav.MAV_CMD_DO_SET_ROI_NONE, mav.MAV_RESULT_ACCEPTED) in acks,
                          rates=(0.0, 0.0, 0.0)), acks
        assert control('renew', lease)[0] == 200 and ended(2), log()[-2000:]
        send(mav.MAVLink_command_int_message(1, 154, mav.MAV_FRAME_GLOBAL_INT, mav.MAV_CMD_DO_SET_ROI_LOCATION,
                                             0, 0, 0, 0, 0, 0, -351234567, 1491234567, 610.0))
        assert hold_until(lambda: (mav.MAV_CMD_DO_SET_ROI_LOCATION, mav.MAV_RESULT_ACCEPTED) in acks and ended(3),
                          rates=(0.0, 0.0, 0.0)), (acks, log()[-2000:])
        assert 'web manual gimbal control ended: a region of interest was set' in log(), log()[-2000:]
        assert control('renew', lease)[0] == 409

        # A ground station's denied region of interest ends nothing.
        lease = acquire()
        acks.clear()
        send(mav.MAVLink_command_int_message(1, 154, mav.MAV_FRAME_LOCAL_NED, mav.MAV_CMD_DO_SET_ROI_LOCATION,
                                             0, 0, 0, 0, 0, 0, 1, 2, 3.0))
        hold(.5, rates=(0.0, 0.0, 0.0))
        assert hold_until(lambda: (mav.MAV_CMD_DO_SET_ROI_LOCATION, mav.MAV_RESULT_DENIED) in acks,
                          rates=(0.0, 0.0, 0.0)), acks
        assert control('renew', lease)[0] == 200 and ended(3), log()[-2000:]
        # Nor does a setpoint with its yaw in the earth frame while camera-app
        # has no vehicle attitude (no ATTITUDE here): it is refused, and the
        # browser keeps control and the gimbal its angles.
        before = pitch_sent()
        hold(.6, attitude(-10), flags=mav.GIMBAL_DEVICE_FLAGS_YAW_IN_EARTH_FRAME)
        assert control('renew', lease)[0] == 200 and ended(3), log()[-2000:]
        assert pitch_sent() == before, (pitch_sent(), before)
        # Nor does a roll rate alone: the gimbal has no roll axis.
        hold(.6, rates=(0.5, 0.0, 0.0))
        assert control('renew', lease)[0] == 200 and ended(3), log()[-2000:]
        # A pitch rate of exactly 2 degrees a second moves it, and ends control.
        assert hold_until(lambda: ended(4), rates=(0.0, math.radians(2), 0.0)), log()[-2000:]
        assert control('renew', lease)[0] == 409
        # So does an angle 2 degrees away from straight down.
        assert hold_until(lambda: pitch_sent() == -90, attitude(-90)), pitch_sent()
        lease = acquire()
        hold(.5, attitude(-90))
        assert control('renew', lease)[0] == 200 and ended(4), log()[-2000:]
        assert hold_until(lambda: ended(5), attitude(-88)), log()[-2000:]
        assert control('renew', lease)[0] == 409
        # A step of a degree across straight down, or up, leaves the browser in
        # control; one of 2 degrees from where it took control ends it.
        for count, (near, across, far) in enumerate([(-89.5, -90.5, -91.5), (89.5, 90.5, 91.5)], 6):
            assert hold_until(lambda: (pitch_sent(), yaw_sent()) == (near, 20), attitude(near, 20)), \
                (near, pitch_sent(), yaw_sent())
            lease = acquire()
            hold(.5, attitude(near, 20))
            hold(.5, attitude(across, 20))
            assert control('renew', lease)[0] == 200 and ended(count - 1), (near, log()[-2000:])
            assert hold_until(lambda: ended(count) and (pitch_sent(), yaw_sent()) == (far, 20), attitude(far, 20)), \
                (far, pitch_sent(), yaw_sent(), log()[-2000:])
            assert control('renew', lease)[0] == 409
        # With roll in the setpoint the gimbal goes where the camera points,
        # and a step of 0.2 degrees near straight down leaves the browser in
        # control: read with a roll test that shrank near vertical, -89.4 at
        # 30 degrees of roll was yaw 29.7.
        assert hold_until(lambda: (pitch_sent(), yaw_sent()) == (-89.2, 0), attitude(-89.2, 0, 30)), \
            (pitch_sent(), yaw_sent())
        lease = acquire()
        hold(.5, attitude(-89.2, 0, 30))
        hold(.5, attitude(-89.4, 0, 30))
        assert control('renew', lease)[0] == 200 and ended(7), log()[-2000:]
        assert (pitch_sent(), yaw_sent()) == (-89.2, 0), (pitch_sent(), yaw_sent())

        # A quaternion that names no attitude (all zero) and no rates asks for
        # nothing: it is refused and moves nothing, and the browser keeps
        # control, also taken while the flight controller sent rates.
        hold(.5, [0, 0, 0, 0])
        assert control('renew', lease)[0] == 200 and ended(7), log()[-2000:]
        assert hold_until(lambda: ended(8), attitude(-80)), log()[-2000:]
        assert control('renew', lease)[0] == 409
        hold(1.0, rates=(0.0, 0.0, 0.0))
        lease = acquire()
        hold(.5, rates=(0.0, 0.0, 0.0))
        hold(.5, [0, 0, 0, 0])
        assert control('renew', lease)[0] == 200 and ended(8), log()[-2000:]
        assert pitch_sent() == -80, pitch_sent()
        # Nor is it held as the flight controller's target: control taken
        # while it is sent ends at the next setpoint 2 degrees or more from
        # the last one it held.
        assert hold_until(lambda: ended(9), attitude(-80)), log()[-2000:]
        assert control('renew', lease)[0] == 409
        hold(.5, [0, 0, 0, 0])
        lease = acquire()
        hold(.5, [0, 0, 0, 0])
        assert control('renew', lease)[0] == 200 and ended(9), log()[-2000:]
        assert hold_until(lambda: ended(10) and pitch_sent() == -70, attitude(-70)), (pitch_sent(), log()[-2000:])
        assert control('renew', lease)[0] == 409

        # Past straight down with roll, the gimbal goes to the pitch and yaw
        # it can reach: -110 at yaw 0 with 0.51 degree of roll was read as -70
        # half a turn away, and went to the 145 degree yaw limit. A change of
        # roll across half a degree leaves the browser in control.
        assert hold_until(lambda: (pitch_sent(), yaw_sent()) == (-110, 0), attitude(-110, 0, 0.51)), \
            (pitch_sent(), yaw_sent())
        lease = acquire()
        hold(.5, attitude(-110, 0, 0.51))
        hold(.5, attitude(-110, 0, 0.49))
        assert control('renew', lease)[0] == 200 and ended(10), log()[-2000:]
        assert (pitch_sent(), yaw_sent()) == (-110, 0), (pitch_sent(), yaw_sent())

        # Rates with a quaternion are carried out as rates, so they are
        # another mode than an angle: they end that control, and rates of zero
        # hold the gimbal. Control taken while they are sent ends once the
        # flight controller sends the same quaternion alone, which turns the
        # gimbal there; seen as an angle by its quaternion, it was the same
        # setpoint, and the browser kept control.
        assert hold_until(lambda: ended(11), attitude(-30), rates=(0.0, 0.0, 0.0)), log()[-2000:]
        assert control('renew', lease)[0] == 409
        hold(1.0, attitude(-30), rates=(0.0, 0.0, 0.0))
        assert pitch_sent() == -110, pitch_sent()
        lease = acquire()
        hold(.5, attitude(-30), rates=(0.0, 0.0, 0.0))
        assert control('renew', lease)[0] == 200 and ended(11), log()[-2000:]
        assert hold_until(lambda: ended(12) and pitch_sent() == -30, attitude(-30)), (pitch_sent(), log()[-2000:])
        assert control('renew', lease)[0] == 409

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
      'clearing a region of interest, a denied one, an earth-frame setpoint without vehicle attitude or a roll '
      'rate, also alone, does not; 2 degrees a second does, and 2 degrees from straight down; setpoints past '
      'straight down or up go there at their own yaw, and a degree across vertical keeps the browser in control, '
      'as does 0.2 degrees near vertical with roll; past vertical with roll, the pair the gimbal reaches, and a '
      'roll change across half a degree keeps control; an all-zero quaternion is refused, ends nothing and is not '
      'held; rates to an angle with the same quaternion ends control')
