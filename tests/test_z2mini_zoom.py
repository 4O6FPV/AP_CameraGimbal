#!/usr/bin/env python3
"""Z2-Mini digital zoom and the record button, end to end: camera-app with a
fake native helper that speaks the zoom protocol (see native.h), the web
server and MAVLink.

The web Live page offers the zoom slider up to 8x, with manual gimbal control
or without (digital zoom moves no gimbal; pan and tilt still need it); a zoom
from it, or from a ground station's MAV_CMD_SET_CAMERA_ZOOM (range, step or
continuous, with the browser's manual control held or not), reaches the
helper as one request at a time and shows once the helper has applied it.
A zoom from the slider ends a continuous one, also one that asks for the same
zoom just then. A helper that cannot zoom turns zoom off; one that ends while
zoomed leaves it off. The Photos and Live pages show the record button red
while recording, with the recording's time, whoever started it, and keep the
last state while the camera app does not answer, as while it saves a photo;
after 10 s with no answer, or with a status request unanswered, also while
not recording, the REC badge goes and the page says the state is
unavailable, the button as it was. Live also takes photos. By default the camera does not record at start-up; with Automatic
recording at While armed, the flight controller's arming starts a recording
and disarming stops it."""
import base64
import html
import http.client
import json
import os
from pathlib import Path
import re
import shutil
import socket
import subprocess
import tempfile
import time
from pymavlink.dialects.v20 import ardupilotmega as mav
from test_z1mini import MCU, ROOT, port, run
from urllib.parse import urlencode

MODEL = 'z2mini'
HELPER = r'''#!/usr/bin/env python3
import errno, os, select, struct, sys, time
from pathlib import Path
assert sys.argv[1:] == ["fd:3", "0"]
root = Path(__file__).parent
frames = [(root/(size + '.h264')).read_bytes() for size in ['1920x1080', '3840x2160', '640x480']]
plan = os.environ["TEST_ZOOM_PLAN"]
asked = open(root/'zoom.txt', 'a')

def send(header, data=b''):
    packet = header + data
    while packet:
        packet = packet[os.write(3, packet):]

ZOOM = 0x314d4f5a
send(struct.pack('<IIQII', ZOOM, 0, 2**64 - 2, 80, 0))  # zooms to 8x, before any frame
crash = plan == 'crash' and not (root/'crashed').exists()
pending = b''
tenths, told, answer, error = 10, 10, 0, 0
count = 0
zoomed_frames = 0
while True:
    for stream in (1, 0, 2):
        if stream == 1 and count % 2: continue
        if stream == 0:
            if answer or tenths != told:
                send(struct.pack('<IIQII', ZOOM, 0, answer, error, tenths))
                told, answer = tenths, 0
            if tenths != 10:
                zoomed_frames += 1
        send(struct.pack('<IIQII', 0x34363248, len(frames[stream]), 1000000 + count * 100000 // 3, 1, stream),
             frames[stream])
    if crash and zoomed_frames >= 10:
        (root/'crashed').write_text('')
        os._exit(1)
    while select.select([3], [], [], 0)[0]:
        data = os.read(3, 64)
        if not data: sys.exit(0)
        pending += data
    while len(pending) >= 8:
        record, pending = pending[:8], pending[8:]
        sequence, wanted, kind = struct.unpack('<IBB2x', record)
        if kind != 0x5b: continue
        print(sequence, wanted, file=asked, flush=True)
        if plan == 'fail' and wanted != 10:
            error, tenths = errno.EIO, 10
        elif not error:
            tenths = wanted
        answer = sequence
    count += 1
    time.sleep(1/30)
'''


# The Live page in Chrome, with the scripts the server sends it: the record
# script comes first and live.js after it, as on the page, and both must run.
BROWSER_SETUP = r"""
window.errors = [];
window.addEventListener('error', event => window.errors.push(event.message));
const fixture = {started: performance.now() - 61000, recording: true, zoom: 2.5, posts: [], hung: []};
HTMLMediaElement.prototype.load = function() {};
HTMLMediaElement.prototype.play = function() { return Promise.resolve(); };
window.fetch = async (url, options = {}) => {
  if (url === '/record/status.json') {
    // fixture.hang: no answer until it is cleared, as from a camera without power.
    if (fixture.hang) await new Promise(resolve => fixture.hung.push(resolve));
    return {ok: true, json: async () => fixture.unknown ? {recording: null, saving: false, elapsed_ms: 0} : {
      recording: fixture.recording, saving: false,
      elapsed_ms: fixture.recording ? Math.round(performance.now() - fixture.started) : 0}};
  }
  if (url === '/live/attitude.json')
    return {ok: true, json: async () => ({roll_deg: null, pitch_deg: null, yaw_deg: null, roll_rate_dps: null,
                                          pitch_rate_dps: null, yaw_rate_dps: null, zoom: fixture.zoom})};
  if (url === '/photo/capture') {
    fixture.posts.push(url + ' ' + options.body.get('csrf'));
    if (fixture.photoFails) return {ok: false, status: 503, text: async () => 'No microSD card'};
    return {ok: true, text: async () => 'Photo captured and saved to the microSD card'};
  }
  if (url === '/live/control') {
    fixture.posts.push(options.body.get('action') + ' ' + options.body.get('value') + ' ' + options.body.get('lease'));
    fixture.zoom = Number(options.body.get('value'));
    return {ok: true, status: 200, text: async () => 'Command sent'};
  }
  if (url === '/record/start' || url === '/record/stop') {
    fixture.posts.push(url + ' ' + options.body.get('csrf'));
    fixture.recording = url === '/record/start';
    fixture.started = performance.now();
    return {ok: true, text: async () => 'OK'};
  }
  throw new Error('Unexpected request ' + url);
};
"""
BROWSER_CHECKS = r"""
const badge = document.querySelector('[data-record-badge]');
const button = document.querySelector('form[data-record] .record-toggle');
const state = document.querySelector('form[data-record] .record-state');
await wait(() => !badge.hidden);
assert(window.errors.length === 0, 'script errors: ' + window.errors.join('; '));
assert(/^REC 01:0[12]$/.test(badge.textContent), 'badge ' + badge.textContent);
assert(button.textContent === 'Stop recording' && button.classList.contains('danger'), 'button ' + button.textContent);
assert(button.getAttribute('formaction') === '/sensors/record/stop', 'form action');
await wait(() => state.textContent === 'REC 01:04');
// live.js runs beside it: the zoom from its own poll.
await wait(() => document.getElementById('live-zoom-value').textContent === '2.5x');
// Its zoom slider works with manual gimbal control off, sent with no lease;
// the arrows stay off.
const zoomSlider = document.getElementById('live-zoom');
assert(!document.getElementById('manual-enable').checked && !zoomSlider.disabled, 'zoom slider disabled');
assert(document.querySelector('[data-direction=right]').disabled, 'arrows enabled without manual control');
zoomSlider.value = '4'; zoomSlider.dispatchEvent(new Event('input'));
await wait(() => fixture.posts.includes('zoom 4.0 '));
await sleep(600);
assert(document.getElementById('live-zoom-value').textContent === '4.0x', 'zoom ' + document.getElementById('live-zoom-value').textContent);
assert(document.getElementById('control-status').textContent === 'Command sent', document.getElementById('control-status').textContent);
fixture.posts.length = 0;
button.click();
await wait(() => badge.hidden && button.textContent === 'Start recording' && !button.classList.contains('danger'));
assert(fixture.posts.join() === '/record/stop test', 'posts ' + fixture.posts.join());
assert(state.textContent === '', 'state ' + state.textContent);
button.click();
await wait(() => !badge.hidden && /^REC 00:0/.test(badge.textContent));
// The photo button beside it: the photo is taken and the page says so; a
// failure says why, in red.
const photo = document.querySelector('form[data-photo] .photo-button');
const photoState = document.querySelector('form[data-photo] .photo-state');
fixture.posts.length = 0;
photo.click();
await wait(() => /^Photo captured and saved/.test(photoState.textContent) && !photo.disabled);
assert(fixture.posts.join() === '/photo/capture test', 'photo posts ' + fixture.posts.join());
assert(!photoState.classList.contains('failed'), 'photo state failed');
fixture.photoFails = true;
photo.click();
await wait(() => photoState.textContent === 'Photo failed: No microSD card' && photoState.classList.contains('failed'));
assert(!badge.hidden, 'the recording goes on');
// While the camera app saves a photo it answers late, and the web server
// says it does not know: the button stays Stop, with the recording's time,
// and a click then stops the recording.
fixture.unknown = true;
await sleep(1500);
assert(button.textContent === 'Stop recording' && button.getAttribute('formaction') === '/sensors/record/stop',
       'unknown state: button ' + button.textContent);
assert(!badge.hidden && /^REC 00:0/.test(badge.textContent) && state.textContent === badge.textContent,
       'unknown state: badge ' + badge.textContent + ', state ' + state.textContent);
fixture.posts.length = 0;
button.click();
await wait(() => badge.hidden && button.textContent === 'Start recording');
assert(fixture.posts.join() === '/record/stop test', 'unknown state: posts ' + fixture.posts.join());
fixture.unknown = false;
// Gone for good, as when the camera loses power while it records: answers
// that say nothing for 10 s. The REC badge goes and the page says the state
// is unavailable; the button stays Stop. An answer brings the badge back.
button.click();
await wait(() => !badge.hidden && /^REC 00:0/.test(badge.textContent));
fixture.unknown = true;
await sleep(8000);
assert(!badge.hidden, 'lost camera: badge hidden after 8 s');
await sleep(3000);
assert(badge.hidden && state.textContent === 'Recording state unavailable',
       'lost camera: badge ' + badge.hidden + ' ' + badge.textContent + ', state ' + state.textContent);
assert(button.textContent === 'Stop recording' && button.getAttribute('formaction') === '/sensors/record/stop',
       'lost camera: button ' + button.textContent);
fixture.unknown = false;
await wait(() => !badge.hidden && /^REC 00:1/.test(badge.textContent));
// A status request that gets no answer, as one to a camera that has lost
// power, which holds the next ones back: the same, 10 s after it was sent.
// Its answer, when it comes, brings the badge back.
fixture.hang = true;
await sleep(8000);
assert(!badge.hidden, 'unanswered: badge hidden after 8 s');
await sleep(3500);
assert(badge.hidden && state.textContent === 'Recording state unavailable',
       'unanswered: badge ' + badge.hidden + ' ' + badge.textContent + ', state ' + state.textContent);
assert(button.textContent === 'Stop recording' && button.getAttribute('formaction') === '/sensors/record/stop',
       'unanswered: button ' + button.textContent);
fixture.hang = false;
fixture.hung.splice(0).forEach(resolve => resolve());
await wait(() => !badge.hidden && /^REC 00:2/.test(badge.textContent));
fixture.posts.length = 0;
button.click();
await wait(() => badge.hidden && button.textContent === 'Start recording');
assert(fixture.posts.join() === '/record/stop test', 'lost camera: posts ' + fixture.posts.join());
// Not recording, a status request that gets no answer: the same, the button
// still Start.
fixture.hang = true;
await sleep(8000);
assert(state.textContent === '', 'idle, unanswered: state after 8 s ' + state.textContent);
await sleep(3500);
assert(state.textContent === 'Recording state unavailable' && button.textContent === 'Start recording' &&
       button.getAttribute('formaction') === '/sensors/record/start',
       'idle, unanswered: state ' + state.textContent + ', button ' + button.textContent);
fixture.hang = false;
fixture.hung.splice(0).forEach(resolve => resolve());
await wait(() => state.textContent === '');
assert(window.errors.length === 0, 'script errors: ' + window.errors.join('; '));
"""


def browser_check(page, scripts, root):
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
    inline = ''.join(f'<script data-csrf="test" data-zoom-async="1" data-hevc="0" data-zoom-free="1">{script}</script>'
                     for script in scripts)
    document = document.replace('</body>', '<script>' + BROWSER_SETUP + '</script>' + inline + result + '</body>')
    fixture = root/'live.html'
    fixture.write_text(document)
    run_browser = subprocess.run([browser, '--headless', '--no-sandbox', '--disable-gpu', '--disable-dev-shm-usage',
                                  '--no-first-run', '--disable-background-networking', '--disable-component-update',
                                  '--disable-extensions', '--virtual-time-budget=75000',
                                  '--user-data-dir=' + str(root/'chrome'), '--dump-dom', fixture.as_uri()],
                                 capture_output=True, timeout=60)
    match = re.search(r'<pre id="browser-test-result">(.*?)</pre>', run_browser.stdout.decode(), re.S)
    assert run_browser.returncode == 0 and match, run_browser.stderr.decode()[-2000:]
    assert html.unescape(match[1]) == 'PASS', html.unescape(match[1])


with tempfile.TemporaryDirectory(prefix='z2mini-zoom-') as directory:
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

    def start(plan, autorecord=None):
        config = root/'camera.ini'
        text = (ROOT/'packaging'/MODEL/'camera.ini').read_text()
        assert '\nautorecord = false\n' in text, 'the camera records at start-up by default'
        if autorecord:
            text = text.replace('\nautorecord = false\n', f'\nautorecord = {autorecord}\n')
        mavport = port()
        text = text.replace('tcp_port = 16001', 'tcp_port = 0').replace('udp_port = 16001', f'udp_port = {mavport}')
        config.write_text(text)
        ready = root/'ready'
        ready.unlink(missing_ok=True)
        (root/'zoom.txt').write_text('')
        mcu = MCU()
        env = dict(os.environ, TEST_ZOOM_PLAN=plan, CAMERA_APP_Z1_NATIVE_HELPER=str(helper),
                   CAMERA_APP_RECORD_ROOT=str(records), CAMERA_APP_CAPTURE_ROOT=str(root/'DCIM'/'capture'),
                   CAMERA_APP_READY_PATH=str(ready), CAMERA_APP_RTSP_PORT=str(port(adjacent=True)))
        log = open(root/'app.log', 'a')
        app = subprocess.Popen([str(ROOT/'camera_app/build'/(MODEL + '-host')/'camera-app'), '--uart', mcu.path,
                                '--config', str(config)], env=env, stdout=log, stderr=log)
        end = time.monotonic() + 18
        while not ready.exists() and app.poll() is None and time.monotonic() < end:
            time.sleep(.05)
        assert ready.exists(), (root/'app.log').read_text()
        return app, mcu, mavport

    def stop(app, mcu):
        app.terminate()
        app.wait(10)
        mcu.close()

    def asked():
        return [tuple(map(int, line.split())) for line in (root/'zoom.txt').read_text().splitlines()]

    def log():
        return (root/'app.log').read_text()

    # The web server, built as the camera runs it, in a test layout.
    web = root/(MODEL + '-web')
    (root/'web.pass').write_text('test-password\n')
    paths = {'WEBROOT_PATH': ROOT/'web/webroot', 'APP_DIR': root, 'APP_SELECTION_DIR': root, 'MEDIA_ROOT': root,
             'PASSWORD_PATH': root/'web.pass', 'REPLACEMENT_CONFIG_PATH': root/'camera.ini',
             'REPLACEMENT_CONFIG_BACKUP_PATH': root/'config.bak', 'SESSION_PATH': root/'sessions',
             'USER_LOCK_PATH': root/'users.lock', 'UPGRADE_LOCK_PATH': root/'upgrade.lock',
             'APP_SELECTION_PATH': root/'selection', 'RUNTIME_DIR': root, 'CAMERA_READY_PATH': root/'ready',
             'VENDOR_CAMERA_PATH': root/'vendor', 'REPLACEMENT_CAMERA_PATH': ROOT/'camera_app/build'/(MODEL + '-host')/'camera-app',
             'SOC_TEMPERATURE_PATH': root/'soc_temp'}
    run('c++', '-std=gnu++17', '-Wno-missing-field-initializers', '-O2', '-Wall', '-Wextra', '-Werror',
        '-Wno-unused-function', '-Wno-address-of-packed-member', '-DAPCAM_TARGET=APCAM_TARGET_Z2_MINI', '-DMT11_WEB_TEST',
        '-I' + str(ROOT/'camera_app/build/mavlink/all/include'), *[f'-D{k}="{v}"' for k, v in paths.items()],
        str(ROOT/'web/mt11-web.cpp'), '-o', str(web), '-lm')
    auth = 'Basic ' + base64.b64encode(b'admin:test-password').decode()
    webport = port()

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

    def get_json(path):
        status, body = page(path)
        assert status == 200, (path, status, body)
        return json.loads(body)

    def until(condition, what, wait=6):
        end = time.monotonic() + wait
        while time.monotonic() < end:
            value = condition()
            if value:
                return value
            time.sleep(.05)
        raise AssertionError((what, log()[-3000:]))

    def live_zoom():
        return get_json('/live/attitude.json')['zoom']

    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp.bind(('127.0.0.1', 0))
    udp.settimeout(.3)
    encoder = mav.MAVLink(None, srcSystem=1, srcComponent=1)
    parser = mav.MAVLink(None)

    def send(message, mavport):
        udp.sendto(message.pack(encoder), ('127.0.0.1', mavport))

    def vehicle(mavport):
        send(mav.MAVLink_heartbeat_message(mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 0,
                                           mav.MAV_STATE_STANDBY, 3), mavport)

    def command(mavport, number, *params, wait=4):
        """Send a camera command; its COMMAND_ACK result."""
        params = (list(params) + [0] * 7)[:7]
        end = time.monotonic() + wait
        sent = 0
        while time.monotonic() < end:
            if time.monotonic() >= sent + 1:
                vehicle(mavport)
                send(mav.MAVLink_command_long_message(1, 100, number, 0, *params), mavport)
                sent = time.monotonic()
            try:
                data = udp.recv(65536)
            except socket.timeout:
                continue
            for msg in parser.parse_buffer(data) or []:
                if msg.get_type() == 'COMMAND_ACK' and msg.command == number:
                    return msg.result
        raise AssertionError(('no COMMAND_ACK', number, log()[-3000:]))

    def message(mavport, name, number, wait=6):
        end = time.monotonic() + wait
        while time.monotonic() < end:
            vehicle(mavport)
            send(mav.MAVLink_command_long_message(1, 100, mav.MAV_CMD_REQUEST_MESSAGE, 0, number, 0, 0, 0, 0, 0, 0),
                 mavport)
            try:
                data = udp.recv(65536)
            except socket.timeout:
                continue
            for msg in parser.parse_buffer(data) or []:
                if msg.get_type() == name:
                    return msg
        raise AssertionError(('missing', name))

    app, mcu, mavport = start('ok')
    server = subprocess.Popen([str(web), '-p', str(webport)], stdout=open(root/'web.log', 'w'), stderr=subprocess.STDOUT)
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
        assert 'Z1 native capture helper zooms up to 8.0x' in log(), log()
        # The zoom slider, to 8x, sent as it moves; nothing hides it.
        assert re.search(r'id=live-zoom type=range min=1 max=8 step=\.1', live), live
        assert 'data-zoom-async="1"' in live and '.zoom-row:has(#live-zoom){display:none}' not in live, live
        # It zooms without manual gimbal control, and says so under the box.
        assert 'data-zoom-free="1"' in live and 'Zoom works without manual control.' in live, live
        # The REC badge on the picture, and the record button under it.
        assert '<div class=live-frame><video id=live-video' in live and 'data-record-badge hidden' in live, live
        assert 'class="record-toggle" formaction=/sensors/record/start' in live and '/record.js' in live, live
        csrf = re.search(r'data-csrf="([0-9a-f]+)"', live)[1]
        status, script = page('/record.js')
        # Its strings in a block of their own: live.js on the same page has its own L.
        assert status == 200 and script.startswith('{\nconst L = {') and script.endswith('}\n'), script[:300]
        assert "stop:'Stop recording'" in script, script[:300]
        status, live_script = page('/live.js')
        assert status == 200 and live_script.startswith('const L = {'), live_script[:200]
        assert live.index('/record.js') < live.index('/live.js'), live
        browser_check(live, [script, live_script], root)
        assert live_zoom() == 1.0

        # From the web: zoom needs no manual control, with no lease or a stale
        # one; pan, tilt and centre still need it.
        for action, extra in [('right', {'value': '30', 'seq': '1'}), ('center', {'seq': '2'})]:
            status, body = page('/live/control', {'csrf': csrf, 'action': action, 'lease': '', **extra})
            assert status == 400 and 'Enable manual gimbal control first' in body, (action, status, body)
        status, body = page('/live/control', {'csrf': csrf, 'action': 'zoom', 'value': '2', 'lease': ''})
        assert status == 200, (status, body)
        until(lambda: live_zoom() == 2.0, 'web zoom 2x with no lease')
        assert asked() == [(1, 20)], asked()
        status, body = page('/live/control', {'csrf': csrf, 'action': 'zoom', 'value': '2.5', 'lease': '0' * 32})
        assert status == 200, (status, body)
        until(lambda: live_zoom() == 2.5, 'web zoom 2.5x with a stale lease')
        assert asked() == [(1, 20), (2, 25)], asked()
        assert 'web manual gimbal control acquired' not in log(), log()[-2000:]
        # With manual control taken, zoom works the same.
        status, lease = page('/live/control', {'csrf': csrf, 'action': 'acquire', 'lease': ''})
        assert status == 200 and re.fullmatch(r'[0-9a-f]{32}', lease), (status, lease)
        # Beyond 8x is refused before it reaches the camera.
        status, body = page('/live/control', {'csrf': csrf, 'action': 'zoom', 'value': '8.5', 'lease': lease})
        assert status == 400 and asked() == [(1, 20), (2, 25)], (status, body)
        # Quick slider moves: one request at a time, ending at the last.
        for value in ('3', '3.5', '4', '4.5', '5'):
            assert page('/live/control', {'csrf': csrf, 'action': 'zoom', 'value': value, 'lease': lease})[0] == 200
        until(lambda: live_zoom() == 5.0, 'web zoom 5x')
        assert asked()[-1][1] == 50 and len(asked()) <= 7, asked()
        assert [s for s, _ in asked()] == list(range(1, len(asked()) + 1)), asked()
        # A ground station's zoom while the browser holds manual control: it
        # zooms, and the browser keeps control.
        assert command(mavport, mav.MAV_CMD_SET_CAMERA_ZOOM, mav.ZOOM_TYPE_STEP, 1) == mav.MAV_RESULT_ACCEPTED
        until(lambda: live_zoom() == 5.1, 'MAVLink step with manual control held')
        assert command(mavport, mav.MAV_CMD_SET_CAMERA_ZOOM, mav.ZOOM_TYPE_RANGE, 0) == mav.MAV_RESULT_ACCEPTED
        until(lambda: live_zoom() == 1.0, 'MAVLink range 0% with manual control held')
        assert page('/live/control', {'csrf': csrf, 'action': 'renew', 'lease': lease})[0] == 200
        assert 'web manual gimbal control ended' not in log(), log()[-2000:]
        page('/live/control', {'csrf': csrf, 'action': 'release', 'lease': lease})

        # From a ground station: the camera says it zooms, and a range zoom to
        # 100% is 8x, reported back as 100%.
        info = message(mavport, 'CAMERA_INFORMATION', mav.MAVLINK_MSG_ID_CAMERA_INFORMATION)
        assert info.flags & mav.CAMERA_CAP_FLAGS_HAS_BASIC_ZOOM, info
        assert command(mavport, mav.MAV_CMD_SET_CAMERA_ZOOM, mav.ZOOM_TYPE_RANGE, 100) == mav.MAV_RESULT_ACCEPTED
        until(lambda: live_zoom() == 8.0, 'MAVLink zoom 8x')
        assert asked()[-1][1] == 80, asked()
        settings = until(lambda: (lambda s: s if abs(s.zoomLevel - 100) < .01 else None)(
            message(mavport, 'CAMERA_SETTINGS', mav.MAVLINK_MSG_ID_CAMERA_SETTINGS)), 'zoom level 100%')
        # Two steps out, quicker than the helper answers, add up.
        assert command(mavport, mav.MAV_CMD_SET_CAMERA_ZOOM, mav.ZOOM_TYPE_STEP, -1) == mav.MAV_RESULT_ACCEPTED
        assert command(mavport, mav.MAV_CMD_SET_CAMERA_ZOOM, mav.ZOOM_TYPE_STEP, -1) == mav.MAV_RESULT_ACCEPTED
        until(lambda: live_zoom() == 7.8, 'two steps out')
        # Zooming out continuously goes all the way, not one step.
        assert command(mavport, mav.MAV_CMD_SET_CAMERA_ZOOM, mav.ZOOM_TYPE_CONTINUOUS, -1) == mav.MAV_RESULT_ACCEPTED
        until(lambda: live_zoom() == 1.0, 'continuous zoom out', wait=10)
        values = [t for _, t in asked()]
        assert values[-1] == 10 and len(values) >= 8, values
        assert all(a >= b for a, b in zip(values[values.index(78):], values[values.index(78) + 1:])), values
        # The newest wins: a slider move, with no manual control, stops a
        # continuous zoom in where the slider put it.
        assert command(mavport, mav.MAV_CMD_SET_CAMERA_ZOOM, mav.ZOOM_TYPE_CONTINUOUS, 1) == mav.MAV_RESULT_ACCEPTED
        until(lambda: live_zoom() >= 1.5, 'continuous zoom in', wait=10)
        assert page('/live/control', {'csrf': csrf, 'action': 'zoom', 'value': '3', 'lease': ''})[0] == 200
        until(lambda: live_zoom() == 3.0, 'slider zoom over a continuous one')
        time.sleep(1)
        assert live_zoom() == 3.0 and asked()[-1][1] == 30, (live_zoom(), asked()[-4:])
        # Also when the slider asks for the very zoom the continuous one has
        # just asked for: zooming in at 0.02x a second from 3x asks for 3.0x
        # for 2.5 s, and the slider's 3x stops it there. (It went on to 3.1x.)
        assert command(mavport, mav.MAV_CMD_SET_CAMERA_ZOOM, mav.ZOOM_TYPE_CONTINUOUS, .01) == mav.MAV_RESULT_ACCEPTED
        time.sleep(.3)
        assert page('/live/control', {'csrf': csrf, 'action': 'zoom', 'value': '3', 'lease': ''})[0] == 200
        time.sleep(6)
        assert live_zoom() == 3.0 and asked()[-1][1] == 30, (live_zoom(), asked()[-4:])

        # Recording: the button and the time, from the page or MAVLink.
        assert get_json('/record/status.json') == {'recording': False, 'saving': False, 'elapsed_ms': 0}
        status, sensors = page('/sensors')
        assert status == 200 and 'class="record-toggle" formaction=/sensors/record/start aria-pressed=false' in sensors
        assert '/record.js' in sensors, sensors
        assert page('/record/start', {'csrf': '0' * 64})[0] == 403
        assert not get_json('/record/status.json')['recording']
        status, body = page('/record/start', {'csrf': csrf})
        assert status == 200 and body.strip() == 'Recording started', (status, body)
        state = get_json('/record/status.json')
        assert state['recording'] is True and state['elapsed_ms'] < 1500, state
        time.sleep(1.3)
        state = get_json('/record/status.json')
        assert state['recording'] is True and 1000 <= state['elapsed_ms'] < 5000, state
        status, sensors = page('/sensors')
        assert 'class="record-toggle danger" formaction=/sensors/record/stop aria-pressed=true>Stop recording' in sensors
        assert re.search(r'class="record-state recording" role=status>REC 00:0[1-4]<', sensors), sensors
        status, live = page('/live')
        assert 'class="record-toggle danger" formaction=/sensors/record/stop' in live, live
        status, body = page('/record/stop', {'csrf': csrf})
        assert status == 200 and body.strip() == 'Recording stopped', (status, body)
        assert get_json('/record/status.json')['recording'] is False
        recordings = [f for f in records.rglob('*') if f.is_file() and f.stat().st_size > 0]
        assert recordings, (list(records.rglob('*')), log()[-2000:])
        # Started by a ground station: the pages show it all the same.
        assert command(mavport, mav.MAV_CMD_VIDEO_START_CAPTURE, 0, 0) == mav.MAV_RESULT_ACCEPTED
        until(lambda: get_json('/record/status.json')['recording'], 'MAVLink recording')
        time.sleep(1.1)
        assert get_json('/record/status.json')['elapsed_ms'] >= 1000
        assert command(mavport, mav.MAV_CMD_VIDEO_STOP_CAPTURE, 0) == mav.MAV_RESULT_ACCEPTED
        until(lambda: not get_json('/record/status.json')['recording'], 'MAVLink stop')
        # The Photos page's own form still works without the script.
        status, body = page('/sensors/record/start', {'csrf': csrf})
        assert status == 200 and 'Recording started' in body and 'class="record-toggle danger"' in body, body
        status, body = page('/sensors/record/stop', {'csrf': csrf})
        assert status == 200 and 'Recording stopped' in body and 'class="record-toggle" ' in body, body
    finally:
        stop(app, mcu)

    # No camera app: the state is unknown, said so, and the button is still offered.
    state = get_json('/record/status.json')
    assert state == {'recording': None, 'saving': False, 'elapsed_ms': 0}, state
    status, sensors = page('/sensors')
    assert 'Recording state unavailable' in sensors, sensors

    # Automatic recording at While armed: nothing at start-up; arming starts a
    # recording and disarming stops it, and disarmed, one started by hand stops
    # at the next heartbeat.
    app, mcu, mavport = start('ok', autorecord='while_armed')
    try:
        def heartbeat(armed):
            mode = mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (mav.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0)
            send(mav.MAVLink_heartbeat_message(mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA, mode, 0,
                                               mav.MAV_STATE_ACTIVE if armed else mav.MAV_STATE_STANDBY, 3), mavport)

        def recording_while(armed, wait=6):
            end = time.monotonic() + wait
            while time.monotonic() < end:
                heartbeat(armed)
                if get_json('/record/status.json')['recording'] == armed:
                    return
                time.sleep(.2)
            raise AssertionError(('recording', armed, log()[-3000:]))

        before = {f for f in records.rglob('*') if f.is_file()}
        for _ in range(5):
            heartbeat(False)
            time.sleep(.2)
        assert get_json('/record/status.json')['recording'] is False
        recording_while(True)
        assert 'recording started: vehicle 1 armed' in log(), log()[-2000:]
        for _ in range(8):
            heartbeat(True)
            time.sleep(.2)
        assert get_json('/record/status.json')['recording'] is True
        recording_while(False)
        assert 'recording stopped: vehicle 1 disarmed' in log(), log()[-2000:]
        made = [f for f in records.rglob('*') if f.is_file() and f not in before and f.stat().st_size > 0]
        assert made, (sorted(records.rglob('*')), log()[-2000:])
        status, live = page('/live')
        csrf = re.search(r'data-csrf="([0-9a-f]+)"', live)[1]
        status, body = page('/record/start', {'csrf': csrf})
        assert status == 200 and body.strip() == 'Recording started', (status, body)
        recording_while(False, wait=3)
    finally:
        stop(app, mcu)

    # A helper that cannot zoom: it says why, and zoom is off.
    logged = len(log())
    app, mcu, mavport = start('fail')
    try:
        status, live = page('/live')
        csrf = re.search(r'data-csrf="([0-9a-f]+)"', live)[1]
        status, lease = page('/live/control', {'csrf': csrf, 'action': 'acquire', 'lease': ''})
        assert status == 200 and re.fullmatch(r'[0-9a-f]{32}', lease), (status, lease)
        assert page('/live/control', {'csrf': csrf, 'action': 'zoom', 'value': '2', 'lease': lease})[0] == 200
        until(lambda: 'Z1 zoom failed: Input/output error' in log()[logged:], 'zoom failure logged')
        assert live_zoom() == 1.0 and asked() == [(1, 20)], asked()
        status, body = page('/live/control', {'csrf': csrf, 'action': 'zoom', 'value': '3', 'lease': lease})
        assert status == 400 and 'could not apply' in body and asked() == [(1, 20)], (status, body, asked())
        page('/live/control', {'csrf': csrf, 'action': 'release', 'lease': lease})
    finally:
        stop(app, mcu)

    # A helper that ends while zoomed: video comes back with the whole picture,
    # and zoom stays off until camera-app restarts.
    logged = len(log())
    app, mcu, mavport = start('crash')
    try:
        status, live = page('/live')
        csrf = re.search(r'data-csrf="([0-9a-f]+)"', live)[1]
        status, lease = page('/live/control', {'csrf': csrf, 'action': 'acquire', 'lease': ''})
        assert status == 200 and re.fullmatch(r'[0-9a-f]{32}', lease), (status, lease)
        assert page('/live/control', {'csrf': csrf, 'action': 'zoom', 'value': '2', 'lease': lease})[0] == 200
        until(lambda: 'Z1 native AX capture restarting' in log()[logged:], 'helper restart')
        until(lambda: 'Z1 zoom is off until camera-app restarts' in log()[logged:], 'zoom off')
        until(lambda: log()[logged:].count('Z1 native capture helper zooms up to 8.0x') == 2, 'second helper')
        assert live_zoom() == 1.0
        page('/live/control', {'csrf': csrf, 'action': 'release', 'lease': lease})
        status, lease = page('/live/control', {'csrf': csrf, 'action': 'acquire', 'lease': ''})
        assert status == 200 and re.fullmatch(r'[0-9a-f]{32}', lease), (status, lease)
        status, body = page('/live/control', {'csrf': csrf, 'action': 'zoom', 'value': '2', 'lease': lease})
        assert status == 400 and 'could not apply' in body, (status, body)
        assert page('/live/control', {'csrf': csrf, 'action': 'zoom', 'value': '1', 'lease': lease})[0] == 200
        assert [t for _, t in asked()] == [20], asked()
        # Also after a change of recording resolution, which reopens media and
        # starts another helper.
        page('/live/control', {'csrf': csrf, 'action': 'release', 'lease': lease})
        text = (root/'camera.ini').read_text()
        resized = text.replace('resolution = 1920x1080', 'resolution = 3840x2160', 1)
        assert resized != text
        (root/'camera.ini.tmp').write_text(resized)
        (root/'camera.ini.tmp').replace(root/'camera.ini')
        until(lambda: 'reconfiguring media pipeline' in log()[logged:], 'media reopened')
        until(lambda: log()[logged:].count('Z1 native capture helper zooms up to 8.0x') == 3, 'third helper')
        status, lease = page('/live/control', {'csrf': csrf, 'action': 'acquire', 'lease': ''})
        assert status == 200 and re.fullmatch(r'[0-9a-f]{32}', lease), (status, lease)
        status, body = page('/live/control', {'csrf': csrf, 'action': 'zoom', 'value': '2', 'lease': lease})
        assert status == 400 and 'could not apply' in body, (status, body, log()[-1500:])
        assert [t for _, t in asked()] == [20], asked()
        page('/live/control', {'csrf': csrf, 'action': 'release', 'lease': lease})
    finally:
        stop(app, mcu)
        server.terminate()
        server.wait(5)

print('PASS Z2-Mini zoom and record button: web zoom with or without manual control, MAVLink zoom (range, step, '
      'continuous) with it held or not, one request at a time, a slider zoom ending a continuous one also at its '
      'zoom, zoom failure and a helper ending while zoomed, kept off over a media reopen, '
      'the record button and time from the page or MAVLink, the badge gone after 10 s with no answer or a request '
      'unanswered, the state unavailable then also while not recording, '
      'no recording at start-up by default, and While armed recording from arming to disarming')
