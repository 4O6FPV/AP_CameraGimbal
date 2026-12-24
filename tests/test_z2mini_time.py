#!/usr/bin/env python3
"""Z2-Mini clock: where its time comes from, and the files saved before it.

The camera keeps no time at power-off. Here camera-app runs with a camera
clock of its own (tests/fake_clock.c), unset at start as the camera's is after
power-up. Automatic recording starts at once and a photo is taken. A ground
station's SYSTEM_TIME, relayed by the flight controller, sets the clock; the
recording, still running, and the photos take the names and dates they should
have had. The flight controller's time then corrects the clock, and a ground
station's no longer moves it, until a browser's Sync has set it since. A
login sets an unset clock through camera-app, with the time it waited there,
never over the flight controller's time. Status names what set the time: the
flight controller, a ground station, the browser at login, or, after a
restart, the camera's own clock. A recording whose name is taken, as by a
file of an earlier start in 1970, takes the next millisecond, leaving as it
is a file put by hand in place of the RGB file it gave up; a stop and a
start in one pass, from two pages or an XFRobot client, start the
recording's time again, and so does a Start that waited as a card write
ended the recording, which records the camera saved since; a recording file
put in place of the one recorded, as by hand, is left alone, also when the
recording ends as a re-dating run goes, and so is one put in place of a later
part of a recording split on a FAT card, whose closed files the card
renumbers, as it does a photo's, which are still known and re-dated; a
two-camera recording whose RGB file fails ends when nothing else would be
written."""
import base64
from datetime import datetime, timezone
import http.client
import json
import os
from pathlib import Path
import re
import signal
import socket
import struct
import subprocess
import tempfile
import time
from urllib.parse import urlencode
from pymavlink.dialects.v20 import ardupilotmega as mav
from test_z1mini import MCU, ROOT, crc, port, run

MODEL = 'z2mini'
T1 = 1797900000  # 2026-12-22T00:40:00Z, the time a ground station sends
FC, GCS = (1, 1), (255, 190)
HELPER = r'''#!/usr/bin/env python3
import os, select, struct, sys, time
from pathlib import Path
assert sys.argv[1:] == ["fd:3", "0"]
root = Path(__file__).parent
frames = [(root/(size + '.h264')).read_bytes() for size in ['1920x1080', '3840x2160', '640x480']]
photos = {1: (root/'color.jpg').read_bytes(), 2: (root/'thermal.jpg').read_bytes()}

def send(header, data=b''):
    packet = header + data
    while packet:
        packet = packet[os.write(3, packet):]

send(struct.pack('<IIQII', 0x3147504a, 0, 2**64 - 2, 3, 0))  # photographs both cameras
pending = b''
count = 0
# TEST_HELPER_LIFETIME: seconds of video before it fails, each launch.
lifetime = float(os.environ.get('TEST_HELPER_LIFETIME', 'inf'))
thermal_video = os.environ.get('TEST_THERMAL_FRAMES', '1') == '1'  # 0: a thermal core that never started
thermal_keys = os.environ.get('TEST_THERMAL_KEYS', '1') == '1'  # 0: thermal frames, none of them a key frame
started = time.monotonic()
while time.monotonic() - started < lifetime:
    for stream in (1, 0, 2):
        if stream == 1 and count % 2: continue
        if stream == 2 and not thermal_video: continue
        key = 0 if stream == 2 and not thermal_keys else 1
        send(struct.pack('<IIQII', 0x34363248, len(frames[stream]), 1000000 + count * 100000 // 3, key, stream),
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
sys.exit(1)
'''

# The local commands, numbered as include/apcam/manual_control.h numbers them.
header = (ROOT/'include/apcam/manual_control.h').read_text()
names = re.findall(r'\b(APCAM_[A-Z_]+)\b', re.search(r'enum apcam_manual_action \{(.*?)\};', header, re.S)[1])
ACTION = {name: number for number, name in enumerate(names, 1)}
MAGIC = 0x4d434131
SOURCES = ['unset', 'kept', 'flight controller', 'ground station', 'browser', 'other']


def name_time(path):
    """The UTC time a photo's or recording's name gives (the camera's zone is GMT)."""
    day, clock, ms = path.stem.split('_')[:3]
    when = datetime.strptime(day + '_' + clock, '%Y-%m-%d_%H-%M-%S').replace(tzinfo=timezone.utc)
    return when.timestamp() + int(ms) / 1000


def video_size(path):
    result = subprocess.run(['ffprobe', '-v', 'error', '-select_streams', 'v:0', '-show_entries',
                             'stream=width,height', '-of', 'json', str(path)], capture_output=True, text=True, check=True)
    stream = json.loads(result.stdout)['streams'][0]
    return stream['width'], stream['height']


host_start, monotonic_start = time.time(), time.monotonic()
with tempfile.TemporaryDirectory(prefix='z2mini-time-') as directory:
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
    shim = root/'fake_clock.so'
    run('cc', '-shared', '-fPIC', '-O2', '-Wall', '-Wextra', '-Werror', '-o', str(shim), str(ROOT/'tests/fake_clock.c'),
        '-ldl', '-lpthread')
    captures = root/'DCIM'/'capture'
    captures.parent.mkdir()
    records = root/'records'
    records.mkdir()
    config = root/'camera.ini'
    mavport = port()
    text = (ROOT/'packaging'/MODEL/'camera.ini').read_text()
    for old, new in [('tcp_port = 16001', 'tcp_port = 0'), ('udp_port = 16001', f'udp_port = {mavport}'),
                     ('autorecord = false', 'autorecord = true'), ('camera = rgb', 'camera = both')]:
        assert old in text, old
        text = text.replace(old, new)
    config.write_text(text)
    ready = root/'ready'
    launched = 0.0

    def start(clock, may_set=True, **extra):
        """camera-app with its clock at clock (seconds since 1970) as it starts; a
        host build sets a clock only where it is told it has one of its own.
        extra: more of camera-app's environment."""
        global launched
        ready.unlink(missing_ok=True)
        mcu = MCU()
        env = dict(os.environ, CAMERA_APP_Z1_NATIVE_HELPER=str(helper), CAMERA_APP_RECORD_ROOT=str(records),
                   CAMERA_APP_CAPTURE_ROOT=str(captures), CAMERA_APP_READY_PATH=str(ready),
                   CAMERA_APP_RTSP_PORT=str(port(adjacent=True)), CAMERA_APP_UART2_LINK='none',
                   LD_PRELOAD=str(shim), FAKE_CLOCK_START=str(clock), CAMERA_APP_SET_CLOCK=str(int(may_set)))
        env.update(extra)
        log = open(root/'app.log', 'a')
        launched = time.time()
        app = subprocess.Popen([str(ROOT/'camera_app/build'/(MODEL + '-host')/'camera-app'), '--uart', mcu.path,
                                '--config', str(config)], env=env, stdout=log, stderr=log)
        end = time.monotonic() + 18
        while not ready.exists() and app.poll() is None and time.monotonic() < end:
            time.sleep(.05)
        assert ready.exists(), app_log()[-3000:]
        return app, mcu

    def stop(app, mcu):
        app.terminate()
        app.wait(10)
        mcu.close()

    def app_log():
        return (root/'app.log').read_text()

    def command(action):
        """A local command, as the web server sends it: (result, reply payload)."""
        manual = int(re.search(r'^manual_port=(\d+)$', ready.read_text(), re.M)[1])
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.settimeout(10)
            s.sendto(struct.pack('<II16sfi', MAGIC, ACTION[action], b'', 0, 0), ('127.0.0.1', manual))
            magic, number, payload, _, result = struct.unpack('<II16sfi', s.recv(64))
        assert (magic, number) == (MAGIC, ACTION[action]), (magic, number)
        return result, payload

    def clock_source():
        result, payload = command('APCAM_GET_CLOCK_STATUS')
        assert result == 0, result
        return SOURCES[struct.unpack('<I', payload[:4])[0]]

    link = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    link.bind(('127.0.0.1', 0))
    link.settimeout(.05)
    encoders = {who: mav.MAVLink(None, srcSystem=who[0], srcComponent=who[1]) for who in (FC, GCS)}

    def send(who, message):
        """On the flight controller's link: from it, or from a ground station it relays."""
        link.sendto(message.pack(encoders[who]), ('127.0.0.1', mavport))

    def heartbeats():
        send(FC, mav.MAVLink_heartbeat_message(mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 0,
                                               mav.MAV_STATE_STANDBY, 3))
        send(GCS, mav.MAVLink_heartbeat_message(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0, 3))

    def system_time(who, unix_s):
        send(who, mav.MAVLink_system_time_message(int(round(unix_s * 1e6)), 1000))

    def wait(seconds, until=None):
        """Heartbeats twice a second meanwhile, as on a vehicle; True once until() is."""
        end = time.monotonic() + seconds
        beat = 0
        while time.monotonic() < end:
            if until and until():
                return True
            if time.monotonic() >= beat:
                heartbeats()
                beat = time.monotonic() + .5
            try:
                link.recv(65536)
            except socket.timeout:
                pass
        return bool(until and until())

    def files(folder, pattern):
        return sorted(f for f in folder.rglob(pattern) if f.is_file())

    def log_time(line):
        """The camera's time a line of its log was written (its zone is GMT)."""
        stamp = re.match(r'\[([0-9-]+ [0-9:.]+)\]', line)[1]
        return datetime.strptime(stamp, '%Y-%m-%d %H:%M:%S.%f').replace(tzinfo=timezone.utc).timestamp()

    # The web server, as the camera runs it, in a test layout.
    web = root/(MODEL + '-web')
    (root/'web.pass').write_text('test-password\n')
    time_sync = root/'time-sync'
    paths = {'WEBROOT_PATH': ROOT/'web/webroot', 'APP_DIR': root, 'APP_SELECTION_DIR': root, 'MEDIA_ROOT': root,
             'PASSWORD_PATH': root/'web.pass', 'REPLACEMENT_CONFIG_PATH': config,
             'REPLACEMENT_CONFIG_BACKUP_PATH': root/'config.bak', 'SESSION_PATH': root/'sessions',
             'USER_LOCK_PATH': root/'users.lock', 'UPGRADE_LOCK_PATH': root/'upgrade.lock',
             'APP_SELECTION_PATH': root/'selection', 'RUNTIME_DIR': root, 'CAMERA_READY_PATH': ready,
             'VENDOR_CAMERA_PATH': root/'vendor', 'REPLACEMENT_CAMERA_PATH': ROOT/'camera_app/build'/(MODEL + '-host')/'camera-app',
             'SOC_TEMPERATURE_PATH': root/'soc_temp', 'TIME_SYNC_TEST_PATH': time_sync}
    run('c++', '-std=gnu++17', '-Wno-missing-field-initializers', '-O2', '-Wall', '-Wextra', '-Werror',
        '-Wno-unused-function', '-Wno-address-of-packed-member', '-DAPCAM_TARGET=APCAM_TARGET_Z2_MINI', '-DMT11_WEB_TEST',
        '-I' + str(ROOT/'camera_app/build/mavlink/all/include'), *[f'-D{k}="{v}"' for k, v in paths.items()],
        str(ROOT/'web/mt11-web.cpp'), '-o', str(web), '-lm')
    auth = {'Authorization': 'Basic ' + base64.b64encode(b'admin:test-password').decode()}

    def serve(clock):
        """The web server, with the camera's clock at clock (seconds since 1970) as it sees it."""
        webport = port()
        server = subprocess.Popen([str(web), '-p', str(webport)], env=dict(os.environ, MT11_WEB_TEST_CLOCK_S=str(clock)),
                                  stdout=open(root/'web.log', 'a'), stderr=subprocess.STDOUT)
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

    def login(webport, time_ms):
        """A login from the login page, its form carrying the browser's time."""
        status, _, body = request(webport, 'GET', '/login')
        assert status == 200, body
        token = re.search(r'name=token value="([0-9a-f]{64})"', body)[1]
        return request(webport, 'POST', '/login', dict(token=token, username='admin', password='test-password',
                                                        time_ms=time_ms))

    def status_source(clock):
        """The Status page's 'Time set by', with the web server seeing the clock at clock."""
        server, webport = serve(clock)
        try:
            status, _, body = request(webport, 'GET', '/', headers=auth)
            assert status == 200, body
            found = re.search(r'<tr><th>Time set by</th><td id=clock-source>([^<]*)</td></tr>', body)
            return found[1] if found else None
        finally:
            server.terminate()
            server.wait(5)

    app, mcu = start(100)
    try:
        # Before any time (1970): the automatic recording, a photo, an unset clock.
        assert 'camera clock at start: 1970-01-01 00:01:' in app_log() and 'not set since power-up' in app_log()
        assert wait(15, lambda: len(files(records, '*.ts')) == 2), (files(records, '*.ts'), app_log()[-3000:])
        early_rgb, early_thermal = files(records, '*.ts')
        assert early_rgb.name.startswith('1970-01-01_00-0') and early_rgb.name.endswith('_C.ts'), early_rgb
        assert early_thermal.name == early_rgb.name[:-5] + '_I.ts', (early_rgb, early_thermal)
        assert command('APCAM_CAPTURE_PHOTO')[0] == 0, app_log()[-2000:]
        early_photos = files(captures, '*.jpg')
        assert [p.name[-6:] for p in early_photos] == ['_C.jpg', '_I.jpg'], early_photos
        assert all(p.parent.name == '1970-01-01' for p in early_photos), early_photos
        assert clock_source() == 'unset'
        assert status_source(0) == ('Not set yet. The flight controller sets it once its GPS has a fix, a ground station '
                                    'sets it through the flight controller, and your browser sets it when you log in.')
        # A flight controller without a GPS fix sends no time.
        system_time(FC, 0)
        wait(1)
        assert clock_source() == 'unset' and 'system time set' not in app_log()

        # A ground station relayed by the flight controller: its time sets the clock.
        synced = time.time()
        system_time(GCS, T1)
        assert wait(20, lambda: 'files saved before the clock was set re-dated' in app_log()), app_log()[-3000:]
        log = app_log()
        assert 'system time set from MAVLink SYSTEM_TIME epoch_us=1797900000000000 (ground station 255/190)' in log, log
        assert '4 files saved before the clock was set re-dated (the clock moved +' in log, log[-3000:]
        assert clock_source() == 'ground station'
        # The recording, still running, under the name of when it started; the
        # photos too, in their day's folder; the 1970 ones gone.
        rgb, thermal = files(records, '*.ts')
        photos = files(captures, '*.jpg')
        assert not any(f.exists() for f in [early_rgb, early_thermal, *early_photos]), (rgb, thermal, photos)
        assert not (captures/'1970-01-01').exists() and all(p.parent.name == '2026-12-22' for p in photos), photos
        assert rgb.name.startswith('2026-12-22_00-') and rgb.name.endswith('_C.ts') and \
            thermal.name == rgb.name[:-5] + '_I.ts', (rgb, thermal)
        assert f're-dated recording {early_rgb} as {rgb}' in log and f're-dated recording {early_thermal} as {thermal}' in log
        for old, new in zip(early_photos, photos):
            assert f're-dated photo {old} as {new}' in log, (old, new)
            assert new.name[-6:] == old.name[-6:]
        # One step for all: their spacing is kept to the millisecond, and they
        # end where the clock was when the time arrived.
        for old, new in [(early_thermal, thermal), *zip(early_photos, photos)]:
            assert abs((name_time(new) - name_time(rgb)) - (name_time(old) - name_time(early_rgb))) < 0.0025, (old, new)
        camera_then = 100 + (synced - launched)  # the camera's 1970 clock when the time arrived
        expected = T1 - (camera_then - name_time(early_rgb))
        assert abs(name_time(rgb) - expected) < 1.0, (rgb, expected)
        # Photos: EXIF and XMP dates of the new time.
        for photo in photos:
            data = photo.read_bytes()
            stamp = datetime.fromtimestamp(int(name_time(photo)), timezone.utc)
            assert data.count(stamp.strftime('%Y:%m:%d %H:%M:%S').encode()) == 3, photo
            assert stamp.strftime('xmp:CreateDate="%Y-%m-%dT%H:%M:%S').encode() in data, photo
            assert b'1970:01:01' not in data, photo
            assert abs(photo.stat().st_mtime - name_time(photo)) < 0.002, photo
        # It goes on recording, into the renamed files, and stops cleanly.
        size = rgb.stat().st_size
        wait(1.5)
        assert rgb.stat().st_size > size
        assert command('APCAM_RECORD_STOP')[0] == 0
        stopped = T1 + (time.time() - synced)
        assert files(records, '*.ts') == [rgb, thermal]
        assert video_size(rgb) == (1920, 1080) and video_size(thermal) == (640, 480)
        # Renamed as it recorded, it takes the time it ended once it ends.
        assert wait(15, lambda: app_log().count(' by its end') == 2), app_log()[-2000:]
        assert f'dated recording {rgb} by its end' in app_log() and f'dated recording {thermal} by its end' in app_log()
        assert all(abs(f.stat().st_mtime - stopped) < 1 for f in (rgb, thermal)), (stopped, rgb.stat(), thermal.stat())

        # The flight controller's time: within 2 s the clocks agree; beyond, it
        # wins; after it a ground station's no longer moves the clock.
        camera_now = lambda: T1 + (time.time() - synced)
        system_time(FC, camera_now() + 0.5)
        wait(.6)
        assert 'system time corrected' not in app_log()
        system_time(FC, camera_now() + 100)
        assert wait(3, lambda: 'system time corrected by +' in app_log()), app_log()[-2000:]
        corrected = re.findall(r'system time corrected by \+(\d+\.\d+) s from MAVLink SYSTEM_TIME epoch_us=\d+ '
                               r'\(flight controller 1/1\)', app_log())
        assert len(corrected) == 1 and abs(float(corrected[0]) - 100) < 1, corrected
        assert clock_source() == 'flight controller'
        system_time(GCS, camera_now() + 150)
        wait(1)
        assert app_log().count('system time corrected') == 1 and clock_source() == 'flight controller'
        # A photo now is named by the corrected clock, and kept as saved.
        before = set(files(captures, '*.jpg'))
        assert command('APCAM_CAPTURE_PHOTO')[0] == 0
        new = sorted(set(files(captures, '*.jpg')) - before)
        assert len(new) == 2 and all(abs(name_time(p) - (camera_now() + 100)) < 2 for p in new), new
        wait(1)
        assert not any(f're-dated photo {p}' in app_log() for p in new)

        # Status names it. A login whose web server still saw the clock unset,
        # as when the flight controller set it just before: camera-app, which
        # sets a login's time itself, keeps the flight controller's. (The login
        # overwrote it, and Status named the browser.)
        assert status_source(T1) == 'The flight controller'
        server, webport = serve(0)
        try:
            status, cookie, _ = login(webport, '1797900200000')
            assert status in (302, 303) and 'session=' in cookie and not time_sync.exists(), (status, cookie)
            # A Sync from Status sets the clock from the browser (the test web
            # server records it) and tells camera-app, which then names the
            # browser; a ground station's time corrects it again, as the
            # flight controller may send none. (After the flight controller's
            # time, a ground station's never did.)
            status, _, body = request(webport, 'GET', '/', headers=auth)
            csrf = re.search(r'name=csrf value="([0-9a-f]{64})"', body)[1]
            status, _, body = request(webport, 'POST', '/time/sync', dict(csrf=csrf, time_ms='1797900300000'),
                                      headers=auth)
            assert status == 200 and time_sync.read_text().strip() == '1797900300000', (status, body)
        finally:
            server.terminate()
            server.wait(5)
        web_log = (root/'web.log').read_text()
        assert 'browser time at login not used for 127.0.0.1: camera-app found the clock already set' in web_log
        assert 'browser time at login not used: the camera clock is set by the flight controller' in app_log()
        assert 'camera clock set from a browser by the web server' in app_log()
        assert clock_source() == 'browser' and status_source(T1) == 'Your browser'
        assert 'camera-app not told' not in web_log
        corrections = app_log().count('system time corrected')
        heartbeats()  # the ground station heard again
        system_time(GCS, camera_now() + 150)
        assert wait(3, lambda: app_log().count('system time corrected') == corrections + 1), app_log()[-2000:]
        by = re.findall(r'system time corrected by \+(\d+\.\d+) s from MAVLink SYSTEM_TIME epoch_us=\d+ '
                        r'\(ground station 255/190\)', app_log())
        assert len(by) == 1 and abs(float(by[0]) - 50) < 1 and clock_source() == 'ground station', by
    finally:
        stop(app, mcu)

    # A restart keeps the time (a power-off does not): the camera's own clock,
    # nothing to re-date, the new recording named by it.
    app, mcu = start(T1 + 3600)
    try:
        assert 'camera clock at start: 2026-12-22 01:40:0' in app_log() and 'kept over a restart' in app_log()
        assert clock_source() == 'kept'
        assert status_source(T1) == "The camera's own clock, kept over a restart"
        assert wait(15, lambda: len(files(records, '*.ts')) == 4), files(records, '*.ts')
        latest = files(records, '*.ts')[-2:]
        assert all(f.name.startswith('2026-12-22_01-40-') for f in latest), latest
        assert command('APCAM_RECORD_STOP')[0] == 0
        wait(1)
        assert app_log().count('files saved before the clock was set re-dated') == 1, \
            [line for line in app_log().splitlines() if 'dated' in line]
    finally:
        stop(app, mcu)

    # A new recording resolution before the clock is set: camera-app reopens
    # its video, and the files saved before it still get the right time.
    saved = set(files(records, '*.ts')) | set(files(captures, '*.jpg'))
    app, mcu = start(100)
    try:
        def recording():
            new = set(files(records, '*.ts')) - saved
            return len(new) == 2 and all(f.stat().st_size > 0 for f in new)
        assert wait(15, recording), app_log()[-3000:]
        assert command('APCAM_RECORD_STOP')[0] == 0
        assert command('APCAM_CAPTURE_PHOTO')[0] == 0, app_log()[-2000:]
        early = sorted((set(files(records, '*.ts')) | set(files(captures, '*.jpg'))) - saved)
        assert len(early) == 4 and all(f.name.startswith('1970-01-01') for f in early), early
        logged = len(app_log())
        resized = config.read_text().replace('[recording]\nautorecord = true\nresolution = 1920x1080',
                                             '[recording]\nautorecord = true\nresolution = 3840x2160')
        assert resized != config.read_text()
        (root/'camera.ini.tmp').write_text(resized)
        (root/'camera.ini.tmp').replace(config)
        assert wait(10, lambda: 'Z1 media ready' in app_log()[logged:] and
                    'reconfiguring media pipeline' in app_log()[logged:]), app_log()[-3000:]
        system_time(FC, T1 + 7200)
        assert wait(20, lambda: '4 files saved before the clock was set re-dated' in app_log()[logged:]), \
            app_log()[-3000:]
        now = sorted((set(files(records, '*.ts')) | set(files(captures, '*.jpg'))) - saved)
        assert len(now) == 4 and not any(f.exists() for f in early), (early, now)
        assert all(f.name.startswith('2026-12-22_02-') for f in now), now
    finally:
        stop(app, mcu)

    # One file failing in a two-camera recording started before the clock is
    # set: the other goes on, and each is re-dated once, by its own name, and
    # dated by when it closed.
    failing = root/'fail_writes.so'
    run('cc', '-shared', '-fPIC', '-O2', '-Wall', '-Wextra', '-Werror', '-o', str(failing),
        str(ROOT/'tests/fail_writes.c'), '-ldl')
    for hour, suffix, failure in [(3, '_C.ts', 'Z1 recording write failed'),
                                  (6, '_I.ts', 'Z2 thermal recording write failed')]:
        saved = set(files(records, '*.ts'))
        logged = len(app_log())
        app, mcu = start(100, LD_PRELOAD=f'{shim}:{failing}', FAIL_WRITES_SUFFIX=suffix, FAIL_WRITES_AFTER='1')
        try:
            assert wait(15, lambda: failure in app_log()[logged:]), app_log()[-3000:]
            failed_at = time.time()
            early_rgb, early_thermal = sorted(set(files(records, '*.ts')) - saved)
            assert early_rgb.name.startswith('1970-01-01') and early_thermal.name == early_rgb.name[:-5] + '_I.ts'
            early_on = early_thermal if suffix == '_C.ts' else early_rgb
            size = early_on.stat().st_size
            assert wait(10, lambda: early_on.stat().st_size > size), app_log()[-2000:]
            synced = time.time()
            system_time(FC, T1 + hour * 3600)
            assert wait(20, lambda: 'files saved before the clock was set re-dated' in app_log()[logged:]), \
                app_log()[-3000:]
            rgb, thermal = sorted(set(files(records, '*.ts')) - saved)
            assert rgb.name.startswith(f'2026-12-22_0{hour}-') and thermal.name == rgb.name[:-5] + '_I.ts', \
                (rgb, thermal)
            log = app_log()[logged:]
            assert f're-dated recording {early_rgb} as {rgb}' in log and \
                f're-dated recording {early_thermal} as {thermal}' in log, log[-3000:]
            assert log.count('re-dated recording') == 2 and '2 files saved before the clock was set re-dated' in log, \
                log
            failed, on = (rgb, thermal) if suffix == '_C.ts' else (thermal, rgb)
            size = on.stat().st_size
            assert wait(10, lambda: on.stat().st_size > size), app_log()[-2000:]
            wait(2)
            assert command('APCAM_RECORD_STOP')[0] == 0
            stopped = time.time()
            assert wait(15, lambda: app_log()[logged:].count(' by its end') == 2), app_log()[-2000:]
            # The failed file closed when it failed, the other at the stop.
            for f, closed in [(failed, failed_at), (on, stopped)]:
                assert abs(f.stat().st_mtime - (T1 + hour * 3600 + (closed - synced))) < 1, \
                    (f, f.stat().st_mtime, closed - synced)
        finally:
            stop(app, mcu)

    # A recording of one camera alone whose file fails, started before the
    # clock is set: the recording ends there, and once the clock is set its
    # file takes the name of its start and the time it ended.
    for hour, camera, suffix, failure in [(4, 'rgb', '_C.ts', 'Z1 recording write failed'),
                                          (5, 'thermal', '_I.ts', 'Z2 thermal recording write failed')]:
        text = config.read_text()
        assert text.count('camera = both') == 1
        config.write_text(text.replace('camera = both', f'camera = {camera}'))
        saved = set(files(records, '*.ts'))
        logged = len(app_log())
        app, mcu = start(100, LD_PRELOAD=f'{shim}:{failing}', FAIL_WRITES_SUFFIX=suffix, FAIL_WRITES_AFTER='1')
        try:
            assert wait(15, lambda: failure in app_log()[logged:]), app_log()[-3000:]
            failed_at = time.time()
            early, = sorted(set(files(records, '*.ts')) - saved)
            assert early.name.startswith('1970-01-01') and early.name.endswith(suffix), early
            wait(2)
            synced = time.time()
            system_time(FC, T1 + hour * 3600)
            assert wait(20, lambda: 'files saved before the clock was set re-dated' in app_log()[logged:]), \
                app_log()[-3000:]
            new, = sorted(set(files(records, '*.ts')) - saved)
            assert new.name.startswith(f'2026-12-22_0{hour}-') and new.name.endswith(suffix) and not early.exists(), new
            log = app_log()[logged:]
            assert f're-dated recording {early} as {new}' in log and log.count('re-dated recording') == 1, log[-3000:]
            # Its time: when it ended, 2 s before the clock was set.
            ended = T1 + hour * 3600 - (synced - failed_at)
            assert abs(new.stat().st_mtime - ended) < 1, (camera, new.stat().st_mtime, ended)
        finally:
            stop(app, mcu)
            config.write_text(config.read_text().replace(f'camera = {camera}', 'camera = both'))

    # The RGB file failing in a two-camera recording that has had no thermal
    # frame: without thermal video, the recording ends there, as nothing would
    # be written, and its empty thermal file goes; with thermal video whose key
    # frame never comes, it ends 3 s on. (It went on, its time counting.)
    for thermal_video, keys, why in [('0', '1', 'no thermal video arrives'),
                                     ('1', '0', 'no thermal key frame started its thermal file')]:
        saved = set(files(records, '*.ts'))
        logged = len(app_log())
        app, mcu = start(100, LD_PRELOAD=f'{shim}:{failing}', FAIL_WRITES_SUFFIX='_C.ts', FAIL_WRITES_AFTER='1',
                         TEST_THERMAL_FRAMES=thermal_video, TEST_THERMAL_KEYS=keys)
        try:
            assert wait(15, lambda: 'Z1 recording write failed' in app_log()[logged:]), app_log()[-3000:]
            ended = f'Z2 recording ended: its RGB file failed, and {why}'
            assert wait(15, lambda: ended in app_log()[logged:]), app_log()[-3000:]
            # By the times camera-app logged them, not when this test read them.
            lines = app_log()[logged:].splitlines()
            took = log_time(next(line for line in lines if ended in line)) - \
                log_time(next(line for line in lines if 'Z1 recording write failed' in line))
            assert took < 1 if thermal_video == '0' else 2.9 < took < 4, (why, took)
            # Not recording once the empty thermal file is closed and removed,
            # just after that line.
            def recording_flags():
                result, payload = command('APCAM_GET_RECORDING_STATUS')
                assert result == 0, result
                return struct.unpack('<II', payload[:8])[0]
            assert wait(15, lambda: not recording_flags() & 1), recording_flags()
            rgb, = sorted(set(files(records, '*.ts')) - saved)
            assert rgb.name.endswith('_C.ts') and 'Z2 thermal recording removed: no thermal video arrived' in \
                app_log()[logged:], (rgb, app_log()[-2000:])
        finally:
            stop(app, mcu)
            for f in set(files(records, '*.ts')) - saved:  # later starts in 1970 can take their names
                f.unlink()

    # A name already taken as automatic recording starts, as by a file of an
    # earlier start (until the clock is set every start after a power-off
    # begins in 1970), for the RGB file or the thermal one: the recording takes
    # the next millisecond, the older file stays as it was, and no file of
    # the name given up is left. (It did not start.)
    for suffix in ('_C.ts', '_I.ts'):
        saved = set(files(records, '*.ts'))
        logged = len(app_log())
        app, mcu = start(100, LD_PRELOAD=f'{shim}:{failing}', FAIL_EXCL_SUFFIX=suffix, FAIL_EXCL_COUNT='1')
        made = set()
        try:
            assert wait(15, lambda: 'Z1 recording started' in app_log()[logged:] or
                        'automatic recording could not start' in app_log()[logged:]), app_log()[-3000:]
            log = app_log()[logged:]
            taken = re.search(r'Z1 recording name taken: (\S+); trying the next millisecond', log)
            started = re.search(r'Z1 recording started: (\S+) and (\S+)', log)
            assert taken and started and 'automatic recording could not start' not in log, log[-3000:]
            older, rgb, thermal = Path(taken[1]), Path(started[1]), Path(started[2])
            made = {older, rgb, thermal}
            assert older.name.endswith(suffix) and older.read_text() == 'an older file\n', older
            assert rgb.name.endswith('_C.ts') and thermal.name == rgb.name[:-5] + '_I.ts', (rgb, thermal)
            assert rgb.name[:-5] > older.name[:-5], (older, rgb)
            assert set(files(records, '*.ts')) - saved == made, (made, set(files(records, '*.ts')) - saved)
        finally:
            stop(app, mcu)
            for f in made:
                f.unlink(missing_ok=True)

    # The thermal file's name taken, and a file put by hand in place of the
    # RGB file just made, as the thermal file fails: the RGB file made goes,
    # but that file stays as it is, and the recording takes the next
    # millisecond. (It was removed in place of the RGB file made.)
    saved = set(files(records, '*.ts'))
    logged = len(app_log())
    app, mcu = start(100, LD_PRELOAD=f'{shim}:{failing}', FAIL_EXCL_SUFFIX='_I.ts', FAIL_EXCL_COUNT='1',
                     FAIL_EXCL_REPLACE='_C.ts')
    made = set()
    try:
        assert wait(15, lambda: 'Z1 recording started' in app_log()[logged:] or
                    'automatic recording could not start' in app_log()[logged:]), app_log()[-3000:]
        log = app_log()[logged:]
        taken = re.search(r'Z1 recording name taken: (\S+); trying the next millisecond', log)
        started = re.search(r'Z1 recording started: (\S+) and (\S+)', log)
        assert taken and started and 'automatic recording could not start' not in log, log[-3000:]
        older, rgb, thermal = Path(taken[1]), Path(started[1]), Path(started[2])
        put = older.with_name(older.name[:-5] + '_C.ts')
        made = {older, put, rgb, thermal}
        assert older.name.endswith('_I.ts') and older.read_text() == 'an older file\n', older
        assert put.read_text() == 'a file put in its place\n', put
        assert f'Z1 recording file {put} is no longer the file made: not removed' in log, log[-3000:]
        assert rgb.name[:-5] > put.name[:-5] and thermal.name == rgb.name[:-5] + '_I.ts', (put, rgb, thermal)
        assert set(files(records, '*.ts')) - saved == made, (made, set(files(records, '*.ts')) - saved)
    finally:
        stop(app, mcu)
        for f in made:
            f.unlink(missing_ok=True)

    # A stop and a start from two pages in one pass of camera-app's control
    # loop (camera-app is paused while they are sent, so both wait for the
    # same pass): the new recording's time starts again. (It went on from the
    # old.)
    app, mcu = start(100)
    try:
        def recording_status():
            result, payload = command('APCAM_GET_RECORDING_STATUS')
            assert result == 0, result
            return struct.unpack('<II', payload[:8])
        assert wait(15, lambda: recording_status()[0] & 1), app_log()[-3000:]
        wait(2.5)
        manual = int(re.search(r'^manual_port=(\d+)$', ready.read_text(), re.M)[1])
        pages = [socket.socket(socket.AF_INET, socket.SOCK_DGRAM) for _ in range(2)]
        try:
            app.send_signal(signal.SIGSTOP)
            try:
                for page, action in zip(pages, ('APCAM_RECORD_STOP', 'APCAM_RECORD_START')):
                    page.settimeout(10)
                    page.sendto(struct.pack('<II16sfi', MAGIC, ACTION[action], b'', 0, 0), ('127.0.0.1', manual))
            finally:
                app.send_signal(signal.SIGCONT)
            for page, action in zip(pages, ('APCAM_RECORD_STOP', 'APCAM_RECORD_START')):
                magic, number, _, _, result = struct.unpack('<II16sfi', page.recv(64))
                assert (magic, number, result) == (MAGIC, ACTION[action], 0), (action, magic, number, result)
        finally:
            for page in pages:
                page.close()
        flags, elapsed = recording_status()
        assert flags & 1 and elapsed < 1500, (flags, elapsed)
    finally:
        stop(app, mcu)

    # The same from an XFRobot client (A8 E5 order 0x21 on its UDP port): a
    # stop and a start in one pass, a new file then recording. (It went on
    # from the old one's time.)
    def recording_order(on):
        packet = bytearray(71)
        packet[0:5] = b'\xa8\xe5' + struct.pack('<H', 73) + b'\x02'
        packet[69:71] = bytes([0x21, on])
        return bytes(packet) + struct.pack('>H', crc(packet))
    vendor = port()
    app, mcu = start(100, CAMERA_APP_PORT=str(vendor))
    try:
        assert wait(15, lambda: recording_status()[0] & 1), app_log()[-3000:]
        saved = set(files(records, '*_C.ts'))
        wait(2.5)
        client = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            app.send_signal(signal.SIGSTOP)
            try:
                for on in (0, 1):
                    client.sendto(recording_order(on), ('127.0.0.1', vendor))
            finally:
                app.send_signal(signal.SIGCONT)
        finally:
            client.close()
        assert wait(15, lambda: set(files(records, '*_C.ts')) - saved), app_log()[-3000:]
        flags, elapsed = recording_status()
        assert flags & 1 and elapsed < 1500, (flags, elapsed)
    finally:
        stop(app, mcu)

    # A Start sent while recording, as a write to the card fails and ends
    # that recording: the Start waits (CAMERA_APP_TEST_START_WAIT_MS holds it
    # as the lock would), then starts the next recording with the camera saved
    # since, and the time starts again. (It kept the camera of the one that
    # ended, and its time went on.)
    text = config.read_text()
    assert text.count('camera = both') == 1
    config.write_text(text.replace('camera = both', 'camera = rgb'))
    card_fails = root/'card-fails'
    saved = set(files(records, '*.ts'))
    logged = len(app_log())
    app, mcu = start(T1 + 17 * 3600, LD_PRELOAD=f'{shim}:{failing}', FAIL_WRITES_SUFFIX='_C.ts',
                     FAIL_WRITES_FROM=str(card_fails), CAMERA_APP_TEST_START_WAIT_MS='4000')
    try:
        assert wait(15, lambda: recording_status()[0] & 1), app_log()[-3000:]
        first, = sorted(set(files(records, '*.ts')) - saved)
        assert first.name.endswith('_C.ts'), first
        config.write_text(config.read_text().replace('camera = rgb', 'camera = thermal'))
        wait(3)  # camera-app has read it again
        manual = int(re.search(r'^manual_port=(\d+)$', ready.read_text(), re.M)[1])
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as page:
            page.settimeout(10)
            page.sendto(struct.pack('<II16sfi', MAGIC, ACTION['APCAM_RECORD_START'], b'', 0, 0),
                        ('127.0.0.1', manual))
            assert wait(5, lambda: 'recording start waits 4000 ms first' in app_log()[logged:]), app_log()[-2000:]
            card_fails.touch()
            magic, number, _, _, result = struct.unpack('<II16sfi', page.recv(64))
        assert (magic, number, result) == (MAGIC, ACTION['APCAM_RECORD_START'], 0), (magic, number, result)
        log = app_log()[logged:]
        assert log.index('recording start waits') < log.index('Z1 recording write failed'), log[-2000:]
        flags, elapsed = recording_status()
        assert flags & 1 and elapsed < 1500, (flags, elapsed, app_log()[-2000:])
        new = sorted(set(files(records, '*.ts')) - saved - {first})
        assert len(new) == 1 and new[0].name.endswith('_I.ts'), (new, app_log()[-2000:])
        assert f'Z1 recording started: {new[0]}' in app_log()[logged:], app_log()[-2000:]
    finally:
        stop(app, mcu)
        card_fails.unlink(missing_ok=True)
        config.write_text(re.sub(r'^camera = (rgb|thermal)$', 'camera = both', config.read_text(), flags=re.M))

    # The empty thermal file beside an RGB recording started before the clock
    # is set, with no thermal video, whose name another file takes during the
    # recording, as one put there by hand: that file is neither renamed nor
    # dated, with the clock set during the recording or after it, and the RGB
    # file is re-dated. (Both were.)
    for clock, during in ((T1 + 9 * 3600 - 1800, True), (T1 + 9 * 3600, False)):  # 09:10 and 09:40
        saved = set(files(records, '*.ts'))
        logged = len(app_log())
        app, mcu = start(100, TEST_THERMAL_FRAMES='0')
        early_thermal = None
        try:
            assert wait(15, lambda: len(set(files(records, '*.ts')) - saved) == 2), app_log()[-3000:]
            early_rgb, early_thermal = sorted(set(files(records, '*.ts')) - saved)
            assert early_rgb.name.startswith('1970-01-01') and early_thermal.name == early_rgb.name[:-5] + '_I.ts', \
                (early_rgb, early_thermal)
            wait(1.5)  # the flight controller heard
            put = early_thermal.with_name('put.tmp')
            put.write_bytes(b'a file put in its place')
            os.utime(put, (1000000, 1000000))
            os.replace(put, early_thermal)
            if during:
                system_time(FC, clock)
                assert wait(20, lambda: 'files saved before the clock was set re-dated' in app_log()[logged:]), \
                    app_log()[-3000:]
            wait(1)
            assert command('APCAM_RECORD_STOP')[0] == 0
            if during:
                assert wait(15, lambda: ' by its end' in app_log()[logged:]), app_log()[-2000:]
            else:
                system_time(FC, clock)
                assert wait(20, lambda: 'files saved before the clock was set re-dated' in app_log()[logged:]), \
                    app_log()[-3000:]
            rgb, = sorted(set(files(records, '*_C.ts')) - saved)
            assert rgb.name.startswith('2026-12-22_09-') and not early_rgb.exists(), (rgb, app_log()[-2000:])
            assert sorted(set(files(records, '*_I.ts')) - saved) == [early_thermal], files(records, '*_I.ts')
            assert early_thermal.read_bytes() == b'a file put in its place' and \
                early_thermal.stat().st_mtime == 1000000, (early_thermal.stat(), app_log()[-2000:])
            log = app_log()[logged:]
            assert 'Z2 thermal recording not removed: no thermal video arrived, but ' in log, log[-2000:]
            assert f're-dated recording {early_rgb} as {rgb}' in log and log.count('re-dated recording') == 1, \
                log[-3000:]
            assert '1 files saved before the clock was set re-dated' in log, log[-3000:]
        finally:
            stop(app, mcu)
            if early_thermal:  # later recordings from the same 1970 time take its name
                early_thermal.unlink(missing_ok=True)

    # The same for the RGB file, with thermal video, put in place by hand
    # while it records: it is neither renamed nor dated, and the thermal file
    # is re-dated. (It was renamed and dated.)
    for clock, during in ((T1 + 10 * 3600 - 1800, True), (T1 + 10 * 3600, False)):  # 10:10 and 10:40
        saved = set(files(records, '*.ts'))
        logged = len(app_log())
        app, mcu = start(100)
        early_rgb = None
        try:
            assert wait(15, lambda: len(set(files(records, '*.ts')) - saved) == 2), app_log()[-3000:]
            early_rgb, early_thermal = sorted(set(files(records, '*.ts')) - saved)
            assert early_rgb.name.startswith('1970-01-01') and early_thermal.name == early_rgb.name[:-5] + '_I.ts', \
                (early_rgb, early_thermal)
            wait(1.5)  # the flight controller heard
            put = early_rgb.with_name('put.tmp')
            put.write_bytes(b'a file put in its place')
            os.utime(put, (1000000, 1000000))
            os.replace(put, early_rgb)
            if during:
                system_time(FC, clock)
                assert wait(20, lambda: 'files saved before the clock was set re-dated' in app_log()[logged:]), \
                    app_log()[-3000:]
            wait(1)
            assert command('APCAM_RECORD_STOP')[0] == 0
            if during:
                assert wait(15, lambda: ' by its end' in app_log()[logged:]), app_log()[-2000:]
            else:
                system_time(FC, clock)
                assert wait(20, lambda: 'files saved before the clock was set re-dated' in app_log()[logged:]), \
                    app_log()[-3000:]
            thermal, = sorted(set(files(records, '*_I.ts')) - saved)
            assert thermal.name.startswith('2026-12-22_10-') and not early_thermal.exists(), \
                (thermal, app_log()[-2000:])
            assert sorted(set(files(records, '*_C.ts')) - saved) == [early_rgb], files(records, '*_C.ts')
            assert early_rgb.read_bytes() == b'a file put in its place' and early_rgb.stat().st_mtime == 1000000, \
                (early_rgb.stat(), app_log()[-2000:])
            log = app_log()[logged:]
            assert f'Z1 recording file {early_rgb} is no longer the file recorded: neither renamed nor dated' in log, \
                log[-2000:]
            assert f're-dated recording {early_thermal} as {thermal}' in log and log.count('re-dated recording') == 1, \
                log[-3000:]
            assert '1 files saved before the clock was set re-dated' in log, log[-3000:]
        finally:
            stop(app, mcu)
            if early_rgb:  # later recordings from the same 1970 time take its name
                early_rgb.unlink(missing_ok=True)

    # The same while a run of the re-dating is under way, with the recording
    # open as the run took it (CAMERA_APP_TEST_REDATE_WAIT_MS holds the run
    # there): the recording stops, or its capture helper gives up (four quick
    # stops, camera-app then exiting for the supervisor), before the run goes
    # on. The file put in place is still left alone. (It was renamed.)
    for clock, lifetime, hold in ((T1 + 11 * 3600, None, '4000'), (T1 + 12 * 3600, '2', '20000')):  # 11:40, 12:40
        saved = set(files(records, '*.ts'))
        logged = len(app_log())
        app, mcu = start(100, CAMERA_APP_TEST_REDATE_WAIT_MS=hold,
                         **({'TEST_HELPER_LIFETIME': lifetime} if lifetime else {}))
        early_rgb = None
        try:
            assert wait(15, lambda: len(set(files(records, '*.ts')) - saved) == 2), app_log()[-3000:]
            early_rgb, early_thermal = sorted(set(files(records, '*.ts')) - saved)
            wait(1)  # the flight controller heard
            put = early_rgb.with_name('put.tmp')
            put.write_bytes(b'a file put in its place')
            os.utime(put, (1000000, 1000000))
            os.replace(put, early_rgb)
            system_time(FC, clock)
            assert wait(5, lambda: 're-dating run waits' in app_log()[logged:]), app_log()[-3000:]
            if lifetime:
                assert app.wait(60) is not None
            else:
                assert command('APCAM_RECORD_STOP')[0] == 0
                assert wait(20, lambda: 'files saved before the clock was set re-dated' in app_log()[logged:]), \
                    app_log()[-3000:]
        finally:
            stop(app, mcu)
        log = app_log()[logged:]
        if lifetime:
            assert 'native capture stopped; exiting for supervisor recovery' in log, log[-3000:]
        assert log.index('no longer the file recorded') < log.index('re-dated recording'), log[-3000:]
        thermal, = sorted(set(files(records, '*_I.ts')) - saved)
        assert thermal.name.startswith(datetime.fromtimestamp(clock, timezone.utc).strftime('%Y-%m-%d_%H-')), thermal
        assert sorted(set(files(records, '*_C.ts')) - saved) == [early_rgb], files(records, '*_C.ts')
        assert early_rgb.read_bytes() == b'a file put in its place' and early_rgb.stat().st_mtime == 1000000, \
            (early_rgb.stat(), log[-2000:])
        assert f're-dated recording {early_thermal} as {thermal}' in log and log.count('re-dated recording') == 1, \
            log[-3000:]
        early_rgb.unlink()

    # A recording on a FAT card, in parts (tests/fat_card.c, here of 64 KiB),
    # and a photo on it, before the clock is set. As on a FAT or exFAT card, a
    # closed file has another inode number (the fixture gives it one as its
    # last descriptor closes): told by their contents as they closed, the
    # recording's parts are renamed and dated by when it ended, also with the
    # clock set once it has ended, and the photo is re-dated. A file put by
    # hand in place of a later part of its RGB file, the clock then set during
    # the recording or after it, is neither renamed nor dated, and the parts
    # after a renaming take the new name. (That file was renamed and dated
    # with them; and told by their inodes, the closed parts were taken for
    # files put in their place, so the recording kept its 1970 names.)
    fat = root/'fat_card.so'
    run('cc', '-shared', '-fPIC', '-O2', '-Wall', '-Wextra', '-Werror', '-o', str(fat),
        str(ROOT/'tests/fat_card.c'), '-ldl', '-lpthread')
    for clock, during, put in ((T1 + 15 * 3600, True, True), (T1 + 16 * 3600, False, True),
                               (T1 + 18 * 3600, False, False)):  # 15:40, 16:40, 18:40
        saved = set(files(records, '*.ts'))
        photos_before = set(files(captures, '*.jpg'))
        logged = len(app_log())
        app, mcu = start(100, LD_PRELOAD=f'{shim}:{fat}', FAT_CARD_ROOT=f'{records}:{captures}',
                         CAMERA_APP_RECORD_SEGMENT_BYTES='65536')
        put_part = None
        try:
            def new_files(pattern):
                return sorted(set(files(records, pattern)) - saved)
            assert wait(15, lambda: any(f.name.endswith('_C_part0003.ts') for f in new_files('*.ts'))), \
                app_log()[-3000:]
            early_rgb, = new_files('*_C.ts')
            assert early_rgb.name.startswith('1970-01-01'), early_rgb
            assert command('APCAM_CAPTURE_PHOTO')[0] == 0, app_log()[-2000:]
            early_photos = sorted(set(files(captures, '*.jpg')) - photos_before)
            assert len(early_photos) == 2 and all(p.parent.name == '1970-01-01' for p in early_photos), early_photos
            if put:
                put_part = early_rgb.with_name(early_rgb.name[:-3] + '_part0002.ts')
                put_file = put_part.with_name('put.tmp')
                put_file.write_bytes(b'a file put in its place')
                os.utime(put_file, (1000000, 1000000))
                os.replace(put_file, put_part)
            synced = time.time()
            if during:
                system_time(FC, clock)
                assert wait(20, lambda: 'files saved before the clock was set re-dated' in app_log()[logged:]), \
                    app_log()[-3000:]
                # A part made after the renaming, under the new name.
                renamed = [f.name for f in new_files('*_C*.ts') if not f.name.startswith('1970-01-01')]
                stem = min(renamed)[:-3]
                later = f'{stem}_part{len(renamed) + 2:04}.ts'
                assert wait(10, lambda: (records/later).exists()), (later, renamed, app_log()[-2000:])
            before_stop = time.time()
            assert command('APCAM_RECORD_STOP')[0] == 0
            after_stop = time.time()
            if during:
                assert wait(15, lambda: app_log()[logged:].count(' by its end') == 2), app_log()[-2000:]
            else:
                wait(1)
                synced = time.time()
                system_time(FC, clock)
                assert wait(20, lambda: 'files saved before the clock was set re-dated' in app_log()[logged:]), \
                    app_log()[-3000:]
        finally:
            stop(app, mcu)
        log = app_log()[logged:]
        if put:
            assert put_part.read_bytes() == b'a file put in its place' and put_part.stat().st_mtime == 1000000, \
                (put_part, log[-2000:])
            assert f'recording file {put_part} is no longer the file recorded: neither renamed nor dated' in log, \
                log[-2000:]
        else:
            assert 'is no longer the file recorded' not in log, log[-2000:]
        hour = datetime.fromtimestamp(clock, timezone.utc).strftime('%Y-%m-%d_%H-')
        rgb_parts = [f for f in new_files('*_C*.ts') if f.name.startswith(hour)]
        thermal_parts = [f for f in new_files('*_I*.ts') if f.name.startswith(hour)]
        assert [f for f in new_files('*.ts') if not f.name.startswith(hour)] == ([put_part] if put else []), \
            new_files('*.ts')
        stem = rgb_parts[0].name[:-3]
        assert rgb_parts[0].name.endswith('_C.ts'), rgb_parts
        numbers = range(3, len(rgb_parts) + 2) if put else range(2, len(rgb_parts) + 1)
        assert [f.name for f in rgb_parts[1:]] == [f'{stem}_part{n:04}.ts' for n in numbers], rgb_parts
        assert len(rgb_parts) >= 2 and thermal_parts, (rgb_parts, thermal_parts)
        # Dated by when they closed, the stop: the right time of that moment.
        right = lambda host: clock + (host - synced)
        for f in rgb_parts + thermal_parts:
            assert right(before_stop) - 0.5 < f.stat().st_mtime < right(after_stop) + 0.5, \
                (clock, f, f.stat().st_mtime, right(before_stop), right(after_stop))
        # The photo, on the same card, in its day's folder; the 1970 one gone.
        photos = sorted(set(files(captures, '*.jpg')) - photos_before)
        day = datetime.fromtimestamp(clock, timezone.utc).strftime('%Y-%m-%d')
        assert len(photos) == 2 and not any(p.exists() for p in early_photos), (early_photos, photos)
        assert all(p.parent.name == day for p in photos), photos
        for old, new in zip(early_photos, photos):
            assert f're-dated photo {old} as {new}' in log, (old, new, log[-2000:])
        if put:
            put_part.unlink()

    # A recording started before the clock is set and renamed as it records,
    # ended by camera-app stopping, or by the capture helper giving up (four
    # quick stops), which ends camera-app for the supervisor: its files take
    # the time it ended, once both have closed, before camera-app exits: after
    # camera-app was told to stop, or after its last helper stopped, and before
    # it had exited. (Taken only before the stop, within a second, it failed
    # on a busy disk.)
    for hour, lifetime in [(7, None), (8, '2')]:
        saved = set(files(records, '*.ts'))
        logged = len(app_log())
        app, mcu = start(100, **({'TEST_HELPER_LIFETIME': lifetime} if lifetime else {}))
        try:
            assert wait(10, lambda: len(set(files(records, '*.ts')) - saved) == 2), app_log()[-3000:]
            wait(1)  # the flight controller's heartbeats first
            synced = time.time()
            system_time(FC, T1 + hour * 3600)
            assert wait(20, lambda: 'files saved before the clock was set re-dated' in app_log()[logged:]), \
                app_log()[-3000:]
            rgb, thermal = sorted(set(files(records, '*.ts')) - saved)
            assert rgb.name.startswith(f'2026-12-22_0{hour}-'), rgb
            if lifetime:
                app.wait(60)
            else:
                wait(2)
                stopping = T1 + hour * 3600 + (time.time() - synced)
        finally:
            stop(app, mcu)
        exited = T1 + hour * 3600 + (time.time() - synced)
        log = app_log()[logged:]
        if lifetime:
            assert 'Z2-Mini native capture stopped; exiting for supervisor recovery' in log, log[-3000:]
            last = [line for line in log.splitlines() if 'Z1 native AX capture stopped result=' in line][-1]
            stopping = log_time(last)
        assert f'dated recording {rgb} by its end' in log and f'dated recording {thermal} by its end' in log, \
            log[-3000:]
        for f in (rgb, thermal):
            assert stopping - 0.5 < f.stat().st_mtime < exited + 0.5, (hour, f, f.stat().st_mtime, stopping, exited)

    # A login with the clock unset: camera-app sets it from the browser's
    # time itself (the test web server records none), names the browser, and
    # the recording running since power-up takes the new time. Here
    # camera-app is stopped for 2 s as the login comes, as behind a slow
    # command: the web server does not wait for it, and the time set adds
    # the 2 s, as a photo's name shows.
    saved = set(files(records, '*.ts'))
    logged, web_logged = len(app_log()), len((root/'web.log').read_text())
    app, mcu = start(100)
    try:
        assert wait(15, lambda: len(set(files(records, '*.ts')) - saved) == 2), app_log()[-3000:]
        assert clock_source() == 'unset'
        time_sync.unlink(missing_ok=True)
        at_login = (T1 + 13 * 3600) * 1000  # 13:40
        server, webport = serve(0)
        try:
            app.send_signal(signal.SIGSTOP)
            try:
                sent = time.time()
                status, cookie, _ = login(webport, str(at_login))
                time.sleep(2)
            finally:
                app.send_signal(signal.SIGCONT)
        finally:
            server.terminate()
            server.wait(5)
        assert status in (302, 303) and 'session=' in cookie and not time_sync.exists(), (status, cookie)
        assert 'browser time at login by 127.0.0.1 sent to camera-app, which has not answered yet' in \
            (root/'web.log').read_text()[web_logged:], (root/'web.log').read_text()[-2000:]
        set_line = rf'camera clock set from a browser at login: epoch_ms={at_login}, plus (\d+) ms it waited'
        assert wait(5, lambda: re.search(set_line, app_log()[logged:])), app_log()[-2000:]
        assert 2000 <= int(re.search(set_line, app_log()[logged:])[1]) < 10000, app_log()[-2000:]
        assert clock_source() == 'browser'
        before = set(files(captures, '*.jpg'))
        taken = time.time()
        assert command('APCAM_CAPTURE_PHOTO')[0] == 0, app_log()[-2000:]
        new = sorted(set(files(captures, '*.jpg')) - before)
        assert new and all(abs(name_time(p) - (at_login / 1000 + (taken - sent))) < 1 for p in new), \
            (new, at_login / 1000 + (taken - sent))
        assert wait(20, lambda: '2 files saved before the clock was set re-dated' in app_log()[logged:]), \
            app_log()[-3000:]
        assert all(f.name.startswith('2026-12-22_13-') for f in set(files(records, '*.ts')) - saved), files(records, '*.ts')
        assert command('APCAM_RECORD_STOP')[0] == 0
    finally:
        stop(app, mcu)

    # Not told so, a host build leaves the clock alone, also at a login.
    app, mcu = start(100, may_set=False)
    try:
        wait(1)
        system_time(FC, T1)
        assert wait(3, lambda: 'system time from MAVLink not set: this is not a camera' in app_log()), app_log()[-2000:]
        server, webport = serve(0)
        try:
            status, _, _ = login(webport, str(T1 * 1000))
        finally:
            server.terminate()
            server.wait(5)
        assert status in (302, 303) and 'browser time at login not used for 127.0.0.1: Operation not permitted' in \
            (root/'web.log').read_text(), (root/'web.log').read_text()[-2000:]
        assert clock_source() == 'unset'
    finally:
        stop(app, mcu)

# The computer's own clock never moved.
assert abs((time.time() - host_start) - (time.monotonic() - monotonic_start)) < 1

print('PASS Z2-Mini clock: unset at power-up, set by a ground station through the flight controller, corrected by '
      "the flight controller's time beyond 2 s and not by a ground station after it; the running recording and "
      'the photos saved before re-dated, also after a new recording resolution or with one file failed, '
      'each file dated by when it closed, also a one-camera recording ended by a failed file, and one ended as '
      'camera-app stops or its capture helper gives up; a file put in place of the empty thermal one left alone; '
      'a taken RGB or thermal name giving way to the next millisecond, a file put by hand in place of the RGB '
      'file given up left as it is; the time of a recording stopped and '
      'started in one pass by two pages or an XFRobot client, or started as a card write ended the one before, '
      'with the camera saved since; an RGB file put in its place left alone, also as a stop or the helper '
      'giving up meets a re-dating run, and a later part of one split on a FAT card, whose renumbered closed '
      'parts, and photo, are re-dated; a two-camera recording '
      'whose RGB file fails ended '
      'without thermal video or a thermal key frame; a login setting an unset clock through camera-app, with '
      "the time it waited there, never the flight controller's; a ground station correcting a clock synced "
      'from a browser since; Status names the source (unset, flight controller, browser at login, kept over a '
      'restart)')
