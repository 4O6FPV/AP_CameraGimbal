#!/usr/bin/env python3
"""Z2-Mini photos: MAV_CMD_IMAGE_START_CAPTURE asks the native helper for the
next 4K and thermal frames as JPEGs; camera-app saves them with the vehicle's
position and acknowledges once they are on the card. A thermal core without
frames leaves the 4K photo; a helper that never answers fails the capture, as
does a JPEG encoder that did not start: the 4K one's, or the thermal one's
while thermal video arrives, or both, named as such and not as no video.
The Photos page takes photos and records over the local control channel, with
no flight controller heard (camera-app answers MAVLink only after one), and
says why one fails: no thermal video, a failure the camera reported, or no
video at all, as while the SoC is too hot for it.
A photo that keeps camera-app waiting does not lose a gimbal command."""
import base64
import http.client
import math
import os
from pathlib import Path
import re
import socket
import struct
import subprocess
import tempfile
import time
from pymavlink.dialects.v20 import ardupilotmega as mav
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
# As the real helper, refuse to start this hot (TEST_START_MAX_MC, when given).
soc = os.environ.get('CAMERA_APP_SOC_TEMPERATURE_PATH')
if 'TEST_START_MAX_MC' in os.environ and soc and int(Path(soc).read_text()) >= int(os.environ['TEST_START_MAX_MC']):
    sys.exit(2)
plan = os.environ["TEST_PHOTO_PLAN"].split(',')
thermal_video = os.environ.get('TEST_THERMAL_FRAMES', '1') == '1'  # 0: a thermal core that never started
asked = open(root/'asked.txt', 'a')

def send(header, data=b''):
    packet = header + data
    while packet:
        packet = packet[os.write(3, packet):]

# The lenses this helper can photograph, before any frame: 1 4K, 2 thermal.
send(struct.pack('<IIQII', 0x3147504a, 0, 2**64 - 2, int(os.environ.get('TEST_PHOTO_LENSES', '3')), 0))
pending = b''
count = 0
while True:
    for stream in (1, 0, 2):
        if stream == 1 and count % 2: continue
        if stream == 2 and not thermal_video: continue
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
        step = plan.pop(0) if plan else 'ok'
        print(sequence, lenses, step, file=asked, flush=True)
        if step == 'slow':  # as a slow card can keep camera-app waiting
            time.sleep(.6)
        for lens in (1, 2):
            if not lenses & lens or step == 'silent': continue
            stream = 2 if lens == 2 else 1
            if step == 'nothermal' and lens == 2:
                send(struct.pack('<IIQII', 0x3147504a, 0, 19, sequence, stream))  # ENODEV
            else:
                send(struct.pack('<IIQII', 0x3147504a, len(photos[lens]), 1000000 + count * 100000 // 3,
                                 sequence, stream), photos[lens])
    count += 1
    time.sleep(1/30)
'''


def jpeg_size(data):
    """A JPEG's width and height, from its frame header."""
    at = 2
    while at + 9 <= len(data):
        marker, length = data[at + 1], int.from_bytes(data[at + 2:at + 4], 'big')
        if marker in (0xc0, 0xc1, 0xc2):
            height, width = struct.unpack('>HH', data[at + 5:at + 9])
            return width, height
        at += 2 + length
    raise AssertionError('no JPEG frame header')


def gps(data):
    """A JPEG's position from its EXIF GPS tags, in degrees."""
    tiff = data[data.index(b'Exif\0\0') + 6:]
    order = '<' if tiff[:2] == b'II' else '>'

    def entries(offset):
        count, = struct.unpack_from(order + 'H', tiff, offset)
        for at in range(offset + 2, offset + 2 + 12 * count, 12):
            tag, kind, number, value = struct.unpack_from(order + 'HHII', tiff, at)
            yield tag, kind, number, value, at + 8

    gps_ifd = next(value for tag, _, _, value, _ in entries(struct.unpack_from(order + 'I', tiff, 4)[0])
                   if tag == 0x8825)
    tags = {}
    for tag, kind, number, value, at in entries(gps_ifd):
        if kind == 2 and number <= 4:  # short text, held in the entry
            tags[tag] = tiff[at:at + number].rstrip(b'\0').decode()
        elif kind == 5:  # unsigned rationals
            parts = struct.unpack_from(order + 'I' * 2 * number, tiff, value)
            tags[tag] = [parts[k] / parts[k + 1] for k in range(0, len(parts), 2)]

    def degrees(value, reference):
        result = value[0] + value[1] / 60 + value[2] / 3600
        return -result if reference in ('S', 'W') else result
    return degrees(tags[2], tags[1]), degrees(tags[4], tags[3])


with tempfile.TemporaryDirectory(prefix='z2mini-photo-') as directory:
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
    # As on the card: DCIM there, capture made on the first photo.
    captures = root/'DCIM'/'capture'
    captures.parent.mkdir()
    records = root/'records'
    records.mkdir()

    def start(scope, plan, **extra):
        """extra: more of camera-app's environment."""
        config = root/'camera.ini'
        text = (ROOT/'packaging'/MODEL/'camera.ini').read_text()
        mavport = port()
        text = text.replace('tcp_port = 16001', 'tcp_port = 0').replace('udp_port = 16001', f'udp_port = {mavport}')
        config.write_text(text + f'\n[capture]\nphoto_scope = {scope}\n')
        ready = root/'ready'
        ready.unlink(missing_ok=True)
        mcu = MCU()
        env = dict(os.environ, TEST_PHOTO_PLAN=plan, CAMERA_APP_Z1_NATIVE_HELPER=str(helper),
                   CAMERA_APP_RECORD_ROOT=str(records), CAMERA_APP_CAPTURE_ROOT=str(captures),
                   CAMERA_APP_READY_PATH=str(ready), CAMERA_APP_RTSP_PORT=str(port(adjacent=True)))
        env.update(extra)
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

    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp.bind(('127.0.0.1', 0))
    udp.settimeout(.5)
    encoder = mav.MAVLink(None, srcSystem=1, srcComponent=1)
    parser = mav.MAVLink(None)

    def send(message, mavport):
        udp.sendto(message.pack(encoder), ('127.0.0.1', mavport))

    def vehicle(mavport):
        send(mav.MAVLink_heartbeat_message(mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 0,
                                           mav.MAV_STATE_STANDBY, 3), mavport)
        send(mav.MAVLink_global_position_int_message(1000, -353632610, 1491652300, 650000, 120000, 0, 0, 0,
                                                     9000), mavport)
        send(mav.MAVLink_attitude_message(1000, .1, -.2, 1.5, 0., 0., 0.), mavport)

    def capture(mavport, sequence, wait=8, along=()):
        """The capture's COMMAND_ACK result, its CAMERA_IMAGE_CAPTURED, and how long it took.
        Messages along go just before the command, in the same datagram."""
        vehicle(mavport)
        time.sleep(.1)
        udp.settimeout(0)
        try:
            while udp.recv(65536):  # what earlier captures left
                pass
        except BlockingIOError:
            pass
        udp.settimeout(.5)
        started = time.monotonic()
        command = mav.MAVLink_command_long_message(1, 100, mav.MAV_CMD_IMAGE_START_CAPTURE, 0, 0, 0, 1, sequence,
                                                   0, 0, 0)
        udp.sendto(b''.join(m.pack(encoder) for m in (*along, command)), ('127.0.0.1', mavport))
        ack = captured = None
        end = time.monotonic() + wait
        while time.monotonic() < end and (ack is None or captured is None):
            try:
                data = udp.recv(65536)
            except socket.timeout:
                continue
            for msg in parser.parse_buffer(data) or []:
                if msg.get_type() == 'COMMAND_ACK' and msg.command == mav.MAV_CMD_IMAGE_START_CAPTURE:
                    ack = msg.result
                    took = time.monotonic() - started
                elif msg.get_type() == 'CAMERA_IMAGE_CAPTURED' and msg.image_index == sequence:
                    captured = msg
        assert ack is not None and captured is not None, (ack, captured, (root/'app.log').read_text()[-3000:])
        return ack, captured, took

    def camera_information(mavport):
        end = time.monotonic() + 6
        while time.monotonic() < end:
            vehicle(mavport)
            send(mav.MAVLink_command_long_message(1, 100, mav.MAV_CMD_REQUEST_MESSAGE, 0,
                                                  mav.MAVLINK_MSG_ID_CAMERA_INFORMATION, 0, 0, 0, 0, 0, 0),
                 mavport)
            try:
                data = udp.recv(65536)
            except socket.timeout:
                continue
            for msg in parser.parse_buffer(data) or []:
                if msg.get_type() == 'CAMERA_INFORMATION':
                    return msg
        raise AssertionError('missing CAMERA_INFORMATION')

    def photos():
        """Photos in the order taken: names hold the time, with unpadded milliseconds."""
        def taken(path):
            day, clock, milliseconds, lens = path.name.split('_')
            return day, clock, int(milliseconds), lens
        return sorted(captures.glob('*/*.jpg'), key=taken)

    def asked():
        path = root/'asked.txt'
        return [line.split() for line in path.read_text().splitlines()] if path.exists() else []

    app, mcu, mavport = start('all', 'ok,nothermal,silent,ok,slow')
    try:
        info = camera_information(mavport)
        assert info.flags & mav.CAMERA_CAP_FLAGS_CAPTURE_IMAGE, info
        assert (info.resolution_h, info.resolution_v) == (3840, 2160), info

        # Both cameras: a 4K JPEG (C) and a thermal one (I), with the same time
        # in their names and the vehicle's position in their EXIF.
        ack, captured, took = capture(mavport, 1)
        assert ack == mav.MAV_RESULT_ACCEPTED and captured.capture_result == 1, (ack, captured)
        assert took < 2, took
        files = photos()
        assert [f.name[-6:] for f in files] == ['_C.jpg', '_I.jpg'], files
        assert files[0].name[:-6] == files[1].name[:-6], files
        for file, size in zip(files, [(3840, 2160), (640, 480)]):
            data = file.read_bytes()
            assert data[:2] == b'\xff\xd8' and data[-2:] == b'\xff\xd9' and b'Exif\0\0' in data[:200], file
            assert jpeg_size(data) == size, (file, jpeg_size(data))
            latitude, longitude = gps(data)
            assert abs(latitude + 35.363261) < 1e-4 and abs(longitude - 149.16523) < 1e-4, (latitude, longitude)
        assert asked()[0][1:] == ['3', 'ok'], asked()
        log = (root/'app.log').read_text()
        assert 'Z1 native capture helper takes photos: 4K thermal' in log, log
        assert log.count('Photo saved: ') == 2, log

        # No thermal frames: the 4K photo alone, and the capture succeeds.
        ack, captured, _ = capture(mavport, 2)
        assert ack == mav.MAV_RESULT_ACCEPTED and captured.capture_result == 1, (ack, captured)
        assert [f.name[-6:] for f in photos()] == ['_C.jpg', '_I.jpg', '_C.jpg'], photos()
        assert 'Photo not taken: thermal: no frames from that camera' in (root/'app.log').read_text()

        # A helper that never answers: the capture fails after the wait, with
        # nothing saved, and the next one works again.
        ack, captured, took = capture(mavport, 3)
        assert ack == mav.MAV_RESULT_FAILED and captured.capture_result == -1, (ack, captured)
        assert 2.5 < took < 5, took
        assert len(photos()) == 3, photos()
        assert 'Photo not taken: 4K: no frame in time' in (root/'app.log').read_text()
        ack, captured, _ = capture(mavport, 4)
        assert ack == mav.MAV_RESULT_ACCEPTED and len(photos()) == 5, (ack, photos())

        # A one-shot gimbal command, then a photo that keeps camera-app's main
        # loop waiting longer than the gimbal's feedback stays fresh: the
        # gimbal is still sent the commanded angles.
        pitch, yaw = math.radians(-40), math.radians(20)
        q = [math.cos(pitch / 2) * math.cos(yaw / 2), -math.sin(pitch / 2) * math.sin(yaw / 2),
             math.sin(pitch / 2) * math.cos(yaw / 2), math.cos(pitch / 2) * math.sin(yaw / 2)]
        turn = mav.MAVLink_gimbal_device_set_attitude_message(
            1, 154, mav.GIMBAL_DEVICE_FLAGS_YAW_IN_VEHICLE_FRAME, q, float('nan'), float('nan'), float('nan'))
        sent = struct.unpack_from('<h', mcu.frames[-1], 8)[0], struct.unpack_from('<h', mcu.frames[-1], 11)[0]
        assert abs(sent[0] + 4000) > 100, sent
        ack, captured, took = capture(mavport, 7, along=[turn])
        assert ack == mav.MAV_RESULT_ACCEPTED and captured.capture_result == 1 and took > .5, (ack, captured, took)
        assert asked()[-1][1:] == ['3', 'slow'], asked()
        time.sleep(.3)
        sent = struct.unpack_from('<h', mcu.frames[-1], 8)[0], struct.unpack_from('<h', mcu.frames[-1], 11)[0]
        assert abs(sent[0] + 4000) <= 2 and abs(sent[1] - 2000) <= 2, (sent, (root/'app.log').read_text()[-2000:])
    finally:
        stop(app, mcu)

    # Photo scope "thermal": only the thermal camera is asked for and saved.
    (root/'asked.txt').unlink()
    before = photos()
    app, mcu, mavport = start('thermal', 'ok')
    try:
        info = camera_information(mavport)
        assert (info.resolution_h, info.resolution_v) == (640, 480), info
        ack, captured, _ = capture(mavport, 5)
        assert ack == mav.MAV_RESULT_ACCEPTED and captured.capture_result == 1, (ack, captured)
        new = [f for f in photos() if f not in before]
        assert len(new) == 1 and new[0].name.endswith('_I.jpg'), new
        assert asked()[0][1:] == ['2', 'ok'], asked()
    finally:
        stop(app, mcu)

    # Photo scope "rgb": only the 4K camera is asked for and saved.
    (root/'asked.txt').unlink()
    before = photos()
    app, mcu, mavport = start('rgb', 'ok')
    try:
        assert 'photo_scope=rgb ' in (root/'app.log').read_text(), (root/'app.log').read_text()[-2000:]
        info = camera_information(mavport)
        assert (info.resolution_h, info.resolution_v) == (3840, 2160), info
        ack, captured, _ = capture(mavport, 6)
        assert ack == mav.MAV_RESULT_ACCEPTED and captured.capture_result == 1, (ack, captured)
        new = [f for f in photos() if f not in before]
        assert len(new) == 1 and new[0].name.endswith('_C.jpg'), new
        assert asked()[0][1:] == ['1', 'ok'], asked()
    finally:
        stop(app, mcu)

    # A 4K JPEG encoder that did not start: a photo of all lenses saves the
    # thermal one but fails, and an RGB-only one fails with nothing saved.
    for scope, kept in (('all', ['_I.jpg']), ('rgb', [])):
        before = photos()
        logged = (root/'app.log').stat().st_size
        app, mcu, mavport = start(scope, 'ok', TEST_PHOTO_LENSES='2')
        try:
            ack, captured, _ = capture(mavport, 7)
            assert ack == mav.MAV_RESULT_FAILED and captured.capture_result == -1, (scope, ack, captured)
            assert [f.name[-6:] for f in photos() if f not in before] == kept, (scope, photos())
            assert 'Photo not taken: 4K: its JPEG encoder is not running' in \
                (root/'app.log').read_text()[logged:], (root/'app.log').read_text()[-2000:]
        finally:
            stop(app, mcu)

    # The same for the thermal JPEG encoder, while thermal video arrives: a
    # photo of all lenses saves the 4K one but fails, and a thermal-only one
    # fails with nothing saved; neither says the thermal camera sends no
    # video. (A photo of all lenses saved the 4K one and succeeded.)
    for scope, kept in (('all', ['_C.jpg']), ('thermal', [])):
        before = photos()
        logged = (root/'app.log').stat().st_size
        app, mcu, mavport = start(scope, 'ok', TEST_PHOTO_LENSES='1')
        try:
            ack, captured, _ = capture(mavport, 8)
            assert ack == mav.MAV_RESULT_FAILED and captured.capture_result == -1, (scope, ack, captured)
            assert [f.name[-6:] for f in photos() if f not in before] == kept, (scope, photos())
            text = (root/'app.log').read_text()[logged:]
            assert 'Photo not taken: thermal: its JPEG encoder is not running' in text and \
                'sends no video' not in text, (scope, text[-2000:])
        finally:
            stop(app, mcu)

    # A helper with neither JPEG encoder started, while video, thermal too,
    # arrives: a photo fails naming both, not as if no video ran (it said that
    # video was not running).
    before = photos()
    logged = (root/'app.log').stat().st_size
    app, mcu, mavport = start('all', 'ok', TEST_PHOTO_LENSES='0')
    try:
        ack, captured, _ = capture(mavport, 9)
        assert ack == mav.MAV_RESULT_FAILED and captured.capture_result == -1, (ack, captured)
        assert [f for f in photos() if f not in before] == [], photos()
        text = (root/'app.log').read_text()[logged:]
        assert 'Z1 native capture helper takes photos: none' in text and \
            'Photo not taken: 4K: its JPEG encoder is not running' in text and \
            'Photo not taken: thermal: its JPEG encoder is not running' in text and \
            'video is not running' not in text, text[-2000:]
    finally:
        stop(app, mcu)

    # The Photos page on the bench: no flight controller has been heard, so
    # camera-app is silent on MAVLink, and the page must not depend on it.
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

    before = photos()
    logged = (root/'app.log').stat().st_size
    app, mcu, mavport = start('all', 'ok')
    webport = port()
    server = subprocess.Popen([str(web), '-p', str(webport)], stdout=open(root/'web.log', 'w'), stderr=subprocess.STDOUT)
    try:
        end = time.monotonic() + 5
        while True:
            try:
                status, sensors = page('/sensors')
                break
            except ConnectionRefusedError:
                assert time.monotonic() < end, (root/'web.log').read_text()
                time.sleep(.05)
        assert status == 200, sensors
        # Parameters offers all three photo scopes.
        status, parameters = page('/parameters')
        assert status == 200, parameters
        for value, label in (('all', 'All lenses'), ('rgb', 'RGB only'), ('thermal', 'Thermal only')):
            assert re.search(rf'<option value="?{value}"?[^>]*>{label}</option>', parameters), (value, parameters)
        # One record button: Start while not recording (red Stop while recording).
        for action in ('/sensors/capture', '/sensors/record/start'):
            assert action in sensors, (action, sensors)
        assert '/sensors/record/stop' not in sensors, sensors
        csrf = re.search(r'name=csrf value="([0-9a-f]+)"', sensors)[1]
        status, body = page('/sensors/capture', {'csrf': csrf})
        assert status == 200 and 'Photo captured and saved' in body, (status, body, (root/'app.log').read_text()[-2000:])
        new = [f for f in photos() if f not in before]
        assert [f.name[-6:] for f in new] == ['_C.jpg', '_I.jpg'], new
        # The page lists them, from their date folder.
        assert all(f.name in body for f in new), body
        assert 'MAVLink system ID' not in (root/'app.log').read_text()[logged:]

        status, body = page('/sensors/record/start', {'csrf': csrf})
        assert status == 200 and 'Recording started' in body, (status, body)
        assert 'class="record-toggle danger" formaction=/sensors/record/stop' in body, body
        time.sleep(1.5)
        status, body = page('/sensors/record/stop', {'csrf': csrf})
        assert status == 200 and 'Recording stopped' in body, (status, body)
        recordings = [f for f in records.rglob('*') if f.is_file() and f.stat().st_size > 0]
        assert recordings, (list(records.rglob('*')), (root/'app.log').read_text()[-2000:])
        # A forged form reaches nothing.
        count = len(photos())
        assert page('/sensors/capture', {'csrf': '0' * 64})[0] in (400, 403) and len(photos()) == count
    finally:
        server.terminate()
        server.wait(5)
        stop(app, mcu)

    # The Photos page's messages. A thermal-only photo with no thermal video,
    # from a thermal core that has gone quiet or one that never started (no
    # thermal video, and the helper offers no thermal photos, or none at all):
    # the page says so, not that the microSD card cannot be accessed. A photo
    # from a helper with neither JPEG encoder started: the camera reported a
    # failure. With the SoC too hot for video, a photo and a recording: video
    # is not running. None says that the camera application is not running.
    soc = root/'soc'
    soc.write_text(f'{76 * 1000}\n')  # the Z2-Mini starts no video from 75 C
    hot = {'CAMERA_APP_SOC_TEMPERATURE_PATH': str(soc), 'TEST_START_MAX_MC': '75000'}
    for scope, plan, lenses, video, extra, message in (
            ('thermal', 'nothermal', '3', '1', {}, 'No photo: the thermal camera sends no video'),
            ('thermal', 'ok', '1', '0', {}, 'No photo: the thermal camera sends no video'),
            ('thermal', 'ok', '0', '0', {}, 'No photo: the thermal camera sends no video'),
            ('all', 'ok', '0', '1', {}, 'Camera reported photo capture failure'),
            ('all', 'ok', '3', '1', hot, 'No photo: video is not running')):
        app, mcu, mavport = start(scope, plan, TEST_PHOTO_LENSES=lenses, TEST_THERMAL_FRAMES=video, **extra)
        webport = port()
        server = subprocess.Popen([str(web), '-p', str(webport)], stdout=open(root/'web.log', 'w'),
                                  stderr=subprocess.STDOUT)
        try:
            end = time.monotonic() + 5
            while True:
                try:
                    status, sensors = page('/sensors')
                    break
                except ConnectionRefusedError:
                    assert time.monotonic() < end, (root/'web.log').read_text()
                    time.sleep(.05)
            csrf = re.search(r'name=csrf value="([0-9a-f]+)"', sensors)[1]
            count = len(photos())
            status, body = page('/sensors/capture', {'csrf': csrf})
            assert message in body and 'Cannot access mounted microSD' not in body and \
                'Camera application is not running' not in body, \
                (scope, plan, lenses, video, re.findall(r'<p class="?(?:error|notice)[^>]*>.*?</p>', body),
                 (root/'app.log').read_text()[-1500:])
            assert len(photos()) == count, photos()
            if extra:
                assert 'video waits for the SoC to cool' in (root/'app.log').read_text(), \
                    (root/'app.log').read_text()[-1500:]
                status, body = page('/sensors/record/start', {'csrf': csrf})
                assert 'No recording: video is not running' in body and \
                    'Camera application is not running' not in body, \
                    re.findall(r'<p class="?(?:error|notice)[^>]*>.*?</p>', body)
        finally:
            server.terminate()
            server.wait(5)
            stop(app, mcu)

print('PASS Z2-Mini photos: 4K and thermal JPEGs with GPS, no-thermal fallback, timeout, a slow photo keeping '
      'a gimbal command, thermal-only and RGB-only scopes, a 4K encoder not running fails the photo, as does a '
      'thermal one while thermal video arrives, both named when neither started, Photos page capture and '
      'recording without a flight controller, and its messages for no thermal video, a reported failure and '
      'no video while the SoC is too hot')
