#!/usr/bin/env python3
"""Z2-Mini recording camera, the Live page's photo button and the clock at login.

Recording camera (recording.camera, REC_CAMERA): rgb records the RGB camera as
before; thermal records the thermal camera alone, 640x480, in a file ending _I;
both records the two at once, in two files, and removes the thermal one if no
thermal video came. A thermal-only recording waits for thermal video, and does
not start once that video has stopped; recording at start-up waits for it. A
change saved to camera.ini applies from the next recording, without a restart.
The Live page takes a photo without leaving the page. A login sets the
camera's clock from the browser's when the clock has not been set, and the
browser's own is not before 1 September 2026."""
import base64
import http.client
import json
import os
from pathlib import Path
import re
import subprocess
import tempfile
import time
from test_z1mini import MCU, ROOT, port, run
from urllib.parse import urlencode

MODEL = 'z2mini'
HELPER = r'''#!/usr/bin/env python3
import os, select, struct, sys, time
from pathlib import Path
assert sys.argv[1:] == ["fd:3", "0"]
root = Path(__file__).parent
frames = [(root/(size + '.h264')).read_bytes() for size in ['1920x1080', '3840x2160', '640x480']]
photos = {1: (root/'color.jpg').read_bytes(), 2: (root/'thermal.jpg').read_bytes()}
thermal = os.environ["TEST_THERMAL_VIDEO"] == "1"

def send(header, data=b''):
    packet = header + data
    while packet:
        packet = packet[os.write(3, packet):]

send(struct.pack('<IIQII', 0x3147504a, 0, 2**64 - 2, 3, 0))  # photographs both cameras
pending = b''
count = 0
while True:
    for stream in (1, 0, 2):
        if stream == 1 and count % 2: continue
        if stream == 2 and (not thermal or (root/'thermal-off').exists()): continue
        send(struct.pack('<IIQII', 0x34363248, len(frames[stream]), 1000000 + count * 100000 // 3, 1, stream),
             frames[stream])
    while select.select([3], [], [], 0)[0]:
        data = os.read(3, 64)
        if not data: sys.exit(0)
        pending += data
    while len(pending) >= 8:
        record, pending = pending[:8], pending[8:]
        sequence, lenses, kind = struct.unpack('<IBB2x', record)
        if kind != 0x5a: continue
        for lens in (1, 2):
            if lenses & lens:
                send(struct.pack('<IIQII', 0x3147504a, len(photos[lens]), 1000000 + count * 100000 // 3,
                                 sequence, 2 if lens == 2 else 1), photos[lens])
    count += 1
    time.sleep(1/30)
'''


def video_size(path):
    """Width and height of a recording's video, as ffprobe reads them."""
    result = subprocess.run(['ffprobe', '-v', 'error', '-select_streams', 'v:0', '-show_entries',
                             'stream=width,height,codec_name', '-of', 'json', str(path)],
                            capture_output=True, text=True, check=True)
    stream = json.loads(result.stdout)['streams'][0]
    assert stream['codec_name'] == 'h264', stream
    return stream['width'], stream['height']


with tempfile.TemporaryDirectory(prefix='z2mini-record-') as directory:
    root = Path(directory)
    for size, color in [('1920x1080', 'blue'), ('3840x2160', 'green'), ('640x480', 'gray')]:
        run('ffmpeg', '-v', 'error', '-f', 'lavfi', '-i', f'color=c={color}:s={size}:r=30',
            '-frames:v', '1', '-c:v', 'libx264', '-preset', 'ultrafast', '-f', 'h264', str(root/(size + '.h264')))
    for name, size in [('color', '3840x2160'), ('thermal', '640x480')]:
        run('ffmpeg', '-v', 'error', '-f', 'lavfi', '-i', f'testsrc=s={size}', '-frames:v', '1',
            str(root/(name + '.jpg')))
    helper = root/'capture'
    helper.write_text(HELPER)
    helper.chmod(0o755)
    captures = root/'DCIM'/'capture'
    captures.parent.mkdir()
    records = root/'records'
    records.mkdir()
    config = root/'camera.ini'

    def write_config(camera, autorecord=False):
        text = (ROOT/'packaging'/MODEL/'camera.ini').read_text()
        assert re.search(r'^camera = rgb$', text, re.M), 'the packaged camera.ini names the setting'
        if autorecord:
            assert '\nautorecord = false\n' in text, text
            text = text.replace('\nautorecord = false\n', '\nautorecord = true\n')
        text = text.replace('tcp_port = 16001', 'tcp_port = 0').replace('udp_port = 16001', f'udp_port = {port()}')
        text = re.sub(r'^camera = rgb$', f'camera = {camera}', text, flags=re.M)
        # Written whole, as the web server saves it: camera-app rereads it.
        temporary = root/'camera.ini.tmp'
        temporary.write_text(text)
        temporary.replace(config)

    def start(camera, thermal=True, autorecord=False):
        write_config(camera, autorecord)
        ready = root/'ready'
        ready.unlink(missing_ok=True)
        mcu = MCU()
        env = dict(os.environ, TEST_THERMAL_VIDEO='1' if thermal else '0', CAMERA_APP_Z1_NATIVE_HELPER=str(helper),
                   CAMERA_APP_RECORD_ROOT=str(records), CAMERA_APP_CAPTURE_ROOT=str(captures),
                   CAMERA_APP_READY_PATH=str(ready), CAMERA_APP_RTSP_PORT=str(port(adjacent=True)))
        log = open(root/'app.log', 'a')
        app = subprocess.Popen([str(ROOT/'camera_app/build'/(MODEL + '-host')/'camera-app'), '--uart', mcu.path,
                                '--config', str(config)], env=env, stdout=log, stderr=log)
        end = time.monotonic() + 18
        while not ready.exists() and app.poll() is None and time.monotonic() < end:
            time.sleep(.05)
        assert ready.exists(), (root/'app.log').read_text()
        return app, mcu

    def stop(app, mcu):
        app.terminate()
        app.wait(10)
        mcu.close()

    def log():
        return (root/'app.log').read_text()

    # The web server, as the camera runs it, in a test layout.
    web = root/(MODEL + '-web')
    (root/'web.pass').write_text('test-password\n')
    time_sync = root/'time-sync'
    paths = {'WEBROOT_PATH': ROOT/'web/webroot', 'APP_DIR': root, 'APP_SELECTION_DIR': root, 'MEDIA_ROOT': root,
             'PASSWORD_PATH': root/'web.pass', 'REPLACEMENT_CONFIG_PATH': config,
             'REPLACEMENT_CONFIG_BACKUP_PATH': root/'config.bak', 'SESSION_PATH': root/'sessions',
             'USER_LOCK_PATH': root/'users.lock', 'UPGRADE_LOCK_PATH': root/'upgrade.lock',
             'APP_SELECTION_PATH': root/'selection', 'RUNTIME_DIR': root, 'CAMERA_READY_PATH': root/'ready',
             'VENDOR_CAMERA_PATH': root/'vendor', 'REPLACEMENT_CAMERA_PATH': ROOT/'camera_app/build'/(MODEL + '-host')/'camera-app',
             'SOC_TEMPERATURE_PATH': root/'soc_temp', 'TIME_SYNC_TEST_PATH': time_sync}
    run('c++', '-std=gnu++17', '-Wno-missing-field-initializers', '-O2', '-Wall', '-Wextra', '-Werror',
        '-Wno-unused-function', '-Wno-address-of-packed-member', '-DAPCAM_TARGET=APCAM_TARGET_Z2_MINI', '-DMT11_WEB_TEST',
        '-I' + str(ROOT/'camera_app/build/mavlink/all/include'), *[f'-D{k}="{v}"' for k, v in paths.items()],
        str(ROOT/'web/mt11-web.cpp'), '-o', str(web), '-lm')
    auth = 'Basic ' + base64.b64encode(b'admin:test-password').decode()

    def serve(clock):
        """The web server, with the camera's clock at clock (seconds since 1970)."""
        webport = port()
        env = dict(os.environ, MT11_WEB_TEST_CLOCK_S=str(clock))
        server = subprocess.Popen([str(web), '-p', str(webport)], env=env, stdout=open(root/'web.log', 'a'),
                                  stderr=subprocess.STDOUT)
        end = time.monotonic() + 5
        while True:
            try:
                http.client.HTTPConnection('127.0.0.1', webport, timeout=2).request('GET', '/login')
                return server, webport
            except ConnectionRefusedError:
                assert time.monotonic() < end, (root/'web.log').read_text()
                time.sleep(.05)

    def request(webport, method, path, form=None, headers=None):
        connection = http.client.HTTPConnection('127.0.0.1', webport, timeout=10)
        headers = dict(headers or {})
        if form is not None:
            headers['Content-Type'] = 'application/x-www-form-urlencoded'
        connection.request(method, path, None if form is None else urlencode(form), headers)
        response = connection.getresponse()
        body = response.read().decode()
        connection.close()
        return response.status, response.getheader('Set-Cookie') or '', body

    def page(webport, path, form=None):
        status, _, body = request(webport, 'GET' if form is None else 'POST', path, form, {'Authorization': auth})
        return status, body

    def login(webport, form):
        status, _, body = request(webport, 'GET', '/login')
        assert status == 200, body
        token = re.search(r'name=token value="([0-9a-f]{64})"', body)[1]
        return request(webport, 'POST', '/login', dict(token=token, username='admin', **form))

    def web_log():
        return (root/'web.log').read_text()

    # The login form carries the browser's clock (language.js fills it in).
    language = (ROOT/'web/webroot/language.js').read_text()
    assert "getElementById('login-time-ms')" in language and 'Date.now()' in language, language
    server, webport = serve(0)
    try:
        status, _, body = request(webport, 'GET', '/login')
        assert status == 200 and '<input id=login-time-ms type=hidden name=time_ms>' in body, body
        assert '/language.js' in body, body
        # A wrong password sets nothing.
        status, cookie, _ = login(webport, {'password': 'wrong', 'time_ms': '1797900000123'})
        assert status == 401 and 'session=' not in cookie and not time_sync.exists(), (status, cookie)
        # With the clock unset (1970), a login sets it from the browser's.
        status, cookie, _ = login(webport, {'password': 'test-password', 'time_ms': '1797900000123'})
        assert status in (302, 303) and 'session=' in cookie, (status, cookie)
        assert time_sync.read_text().strip() == '1797900000123', time_sync.read_text()
        assert 'camera time synchronized from browser at login by 127.0.0.1' in web_log(), web_log()
        # A time that cannot be right is not used, and the login still works.
        time_sync.unlink()
        status, cookie, _ = login(webport, {'password': 'test-password', 'time_ms': '12'})
        assert status in (302, 303) and 'session=' in cookie and not time_sync.exists(), (status, cookie)
        assert 'browser time at login not used for 127.0.0.1' in web_log(), web_log()
        # Nor one from a browser whose own clock is before 1 September 2026:
        # the camera's would count as unset all the same. (It was set, and
        # logged as synchronized.)
        status, cookie, _ = login(webport, {'password': 'test-password', 'time_ms': '1777000000000'})
        assert status in (302, 303) and 'session=' in cookie and not time_sync.exists(), (status, cookie)
        assert ("browser time at login not used for 127.0.0.1: the browser's clock is before 1 September 2026"
                in web_log()), web_log()
        # A login without one (a script) leaves the clock alone, quietly.
        lines = web_log().count('browser time at login')
        status, cookie, _ = login(webport, {'password': 'test-password'})
        assert status in (302, 303) and not time_sync.exists() and web_log().count('browser time at login') == lines
        # camera-app sets a login's time when it runs; a ready file left by one
        # that has stopped names a port where nothing listens, and the web
        # server sets the clock itself, as with no camera-app.
        (root/'ready').write_text(f'ready\nmanual_port={port()}\n')
        status, cookie, _ = login(webport, {'password': 'test-password', 'time_ms': '1797900000456'})
        (root/'ready').unlink()
        assert status in (302, 303) and time_sync.read_text().strip() == '1797900000456', (status, web_log()[-1000:])
        time_sync.unlink()
    finally:
        server.terminate()
        server.wait(5)
    # A clock already set, by Sync, the autopilot or an earlier login, stays.
    server, webport = serve(1797900000)
    try:
        status, cookie, _ = login(webport, {'password': 'test-password', 'time_ms': '1797911111000'})
        assert status in (302, 303) and 'session=' in cookie and not time_sync.exists(), (status, cookie)
    finally:
        server.terminate()
        server.wait(5)

    def recordings():
        return sorted(f for f in records.rglob('*.ts') if f.is_file())

    def record(webport, csrf, seconds=1.5):
        """Starts and stops a recording from the record button; the new files."""
        before = set(recordings())
        status, body = page(webport, '/record/start', {'csrf': csrf})
        assert status == 200 and 'Recording started' in body, (status, body, log()[-3000:])
        time.sleep(seconds)
        status, body = page(webport, '/record/stop', {'csrf': csrf})
        assert status == 200 and 'Recording stopped' in body, (status, body, log()[-3000:])
        return sorted(set(recordings()) - before)

    server, webport = serve(1797900000)
    app, mcu = start('rgb')
    try:
        status, live = page(webport, '/live')
        assert status == 200, live
        csrf = re.search(r'data-csrf="([0-9a-f]+)"', live)[1]
        # Live: the photo button beside the record button, and the script.
        assert '<div class=live-actions><form method=post class=record-control data-record>' in live, live
        assert ('<form method=post action=/sensors/capture class=photo-control data-photo>'
                f'<input type=hidden name=csrf value="{csrf}"><button type=submit class=photo-button>'
                'Capture photo</button>') in live, live
        assert live.index('data-photo') < live.index('/record.js') < live.index('/live.js'), live
        status, script = page(webport, '/record.js')
        assert status == 200 and "form[data-photo]" in script and "fetch('/photo/capture'" in script, script[-800:]
        assert "photoSaved:'Photo captured and saved" in script and "photoFailed:'Photo failed: '" in script, script[:900]
        # Its photo: both cameras, the page stays; a forged one takes nothing.
        before = sorted(captures.glob('*/*.jpg'))
        status, body = page(webport, '/photo/capture', {'csrf': csrf})
        assert status == 200 and body.startswith('Photo captured and saved'), (status, body, log()[-2000:])
        new = sorted(set(captures.glob('*/*.jpg')) - set(before))
        assert sorted(f.name[-6:] for f in new) == ['_C.jpg', '_I.jpg'], new
        assert 'photo captured from Live page by 127.0.0.1' in web_log(), web_log()
        status, body = page(webport, '/photo/capture', {'csrf': '0' * 64})
        assert status == 403 and len(list(captures.glob('*/*.jpg'))) == len(before) + 2, (status, body)

        # RGB, the default: one file, the RGB camera's, named by date and time
        # like the photos (the host's clock is set).
        files = record(webport, csrf)
        assert len(files) == 1 and files[0].name.endswith('_C.ts'), files
        assert re.fullmatch(r'20\d\d-\d\d-\d\d_\d\d-\d\d-\d\d_\d{3}_C\.ts', files[0].name), files
        assert video_size(files[0]) == (1920, 1080), files

        # Both, saved while camera-app runs: from the next recording, two files
        # with one name, the thermal one ending _I.
        write_config('both')
        time.sleep(1.5)
        files = record(webport, csrf)
        assert len(files) == 2 and files[0].name.endswith('_C.ts') and files[1].name == files[0].name[:-5] + '_I.ts', files
        assert video_size(files[0]) == (1920, 1080) and video_size(files[1]) == (640, 480), files
        assert f'Z1 recording started: {files[0]} and {files[1]}' in log(), log()[-2000:]

        # Thermal alone.
        write_config('thermal')
        time.sleep(1.5)
        files = record(webport, csrf)
        assert len(files) == 1 and files[0].name.endswith('_I.ts'), files
        assert video_size(files[0]) == (640, 480), files
        # Not once the thermal core has gone quiet, and no empty file is left.
        (root/'thermal-off').touch()
        time.sleep(1.5)
        before = set(recordings())
        status, body = page(webport, '/record/start', {'csrf': csrf})
        assert status == 503 and set(recordings()) == before, (status, body)
        (root/'thermal-off').unlink()
        time.sleep(.5)
        # Saved settings show it, on the Settings page.
        status, params = page(webport, '/parameters')
        assert status == 200 and 'name="recording_camera"' in params, params
        for value, label in [('rgb', 'RGB camera'), ('thermal', 'Thermal camera'), ('both', 'Both cameras')]:
            assert re.search(rf'<option value="?{value}"?[^>]*>{label}</option>', params), (value, params)
    finally:
        stop(app, mcu)

    # No thermal video: a thermal-only recording does not start; beside an RGB
    # one the thermal file goes, the RGB one stays.
    app, mcu = start('thermal', thermal=False)
    try:
        status, live = page(webport, '/live')
        csrf = re.search(r'data-csrf="([0-9a-f]+)"', live)[1]
        before = set(recordings())
        status, body = page(webport, '/record/start', {'csrf': csrf})
        assert status == 503 and set(recordings()) == before, (status, body)
        assert 'No recording: the thermal camera sends no video' in body and 'photo' not in body, body
        write_config('both')
        time.sleep(1.5)
        files = record(webport, csrf)
        assert len(files) == 1 and not files[0].name.endswith('_I.ts'), files
        assert video_size(files[0]) == (1920, 1080), files
        assert 'Z2 thermal recording removed: no thermal video arrived' in log(), log()[-2000:]
        # The card changed during such a recording, and the new one holds a
        # file of the thermal file's name (a copy of the first card): that
        # file stays, as it is not the one opened. (Removed by its name, it
        # went.)
        before = set(recordings())
        status, body = page(webport, '/record/start', {'csrf': csrf})
        assert status == 200 and 'Recording started' in body, (status, body, log()[-3000:])
        thermal_file = next(f for f in set(recordings()) - before if f.name.endswith('_I.ts'))
        copy = thermal_file.with_name('copy.tmp')
        copy.write_bytes(b'a file on another card')
        os.replace(copy, thermal_file)
        time.sleep(1)
        status, body = page(webport, '/record/stop', {'csrf': csrf})
        assert status == 200 and 'Recording stopped' in body, (status, body)
        assert thermal_file.exists() and thermal_file.read_bytes() == b'a file on another card', log()[-2000:]
        assert any(line.startswith('Z2 thermal recording not removed: no thermal video arrived, but ') and
                   thermal_file.name in line for line in log().replace('] camera-app: ', '\n').splitlines()), \
            log()[-2000:]
    finally:
        stop(app, mcu)
        server.terminate()
        server.wait(5)

    # Recording at start-up, thermal alone, with the thermal core's video
    # arriving later: the recording starts once it arrives.
    before = set(recordings())
    (root/'thermal-off').touch()
    app, mcu = start('thermal', autorecord=True)
    try:
        time.sleep(2)
        assert set(recordings()) == before, (recordings(), log()[-2000:])
        (root/'thermal-off').unlink()
        end = time.monotonic() + 5
        while set(recordings()) == before and time.monotonic() < end:
            time.sleep(.1)
        time.sleep(1.5)
    finally:
        stop(app, mcu)
    files = sorted(set(recordings()) - before)
    assert len(files) == 1 and files[0].name.endswith('_I.ts') and video_size(files[0]) == (640, 480), \
        (files, log()[-2000:])

print('PASS Z2-Mini recording camera (RGB, thermal, both, saved while running, no thermal video, its empty '
      'file removed only while it is the file opened, thermal gone quiet, thermal at start-up), the Live page '
      'photo button, and the clock set at login, by the web server itself once camera-app has stopped, never '
      'from a browser clock before September 2026')
