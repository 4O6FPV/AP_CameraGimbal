#!/usr/bin/env python3
"""Z2-Mini camera and gimbal information: the release version, the mounting's
pitch range, the thermal stream running only while its frames arrive, and
few repeats to a ground station relayed by the flight controller. ArduPilot prints each copy it relays ("Camera: ... fw:",
"Mount: ... fw:"), and Mission Planner asks for camera information again
every ~38 seconds; a copy lost on the way is sent again after a while. A copy
that cannot be sent, as with the output full, does not count: the next
request gets it, and an announcement goes at the flight controller's next
heartbeat (tests/fail_writes.c fails a send, FAIL_SENDTO_WHILE).

One UDP socket plays the flight controller and the ground station it relays,
as on the camera's link to it; another plays a ground station on the camera's
own network, which is answered every time."""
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

MODEL = 'z2mini'
HELPER = '''#!/usr/bin/env python3
import os,struct,time
from pathlib import Path
root=Path(__file__).parent
frames=[(root/(size+'.h264')).read_bytes() for size in ['1920x1080','3840x2160','640x480']]
count=0
while True:
    # thermal video (stream 2) only while the test says so
    for stream in (1,0,2):
        if stream==2 and not (root/'thermal').exists(): continue
        data=frames[stream]
        packet=struct.pack('<IIQII',0x34363248,len(data),1000000+count*100000//3,1,stream)+data
        while packet:
            packet=packet[os.write(3,packet):]
    count+=1
    time.sleep(1/30)
'''

# The version this camera-app was built with: MAVLink packs it as
# (patch << 16) | (minor << 8) | major; a build without a release tag sends 1.
header = (ROOT/'camera_app/build/binlog_version.h').read_text()
major, minor, patch = (int(re.search(rf'CA_FIRMWARE_VERSION_{part} (\d+)', header)[1])
                       for part in ('MAJOR', 'MINOR', 'PATCH'))
VERSION = (patch << 16 | minor << 8 | major) or 1
FC, GCS, DIRECT = (1, 1), (255, 190), (255, 191)
QUIET_S = 8  # how long repeats to a relayed ground station go unanswered; 5 minutes on the camera

with tempfile.TemporaryDirectory(prefix='z2mini-info-') as directory:
    root = Path(directory)
    for size, color in [('1920x1080', 'blue'), ('3840x2160', 'green'), ('640x480', 'gray')]:
        run('ffmpeg', '-v', 'error', '-f', 'lavfi', '-i', f'color=c={color}:s={size}:r=30',
            '-frames:v', '1', '-c:v', 'libx264', '-preset', 'ultrafast', '-f', 'h264', str(root/(size + '.h264')))
    helper = root/'capture'
    helper.write_text(HELPER)
    helper.chmod(0o755)
    (root/'records').mkdir()
    failing = root/'fail_writes.so'
    run('cc', '-shared', '-fPIC', '-O2', '-Wall', '-Wextra', '-Werror', '-o', str(failing),
        str(ROOT/'tests/fail_writes.c'), '-ldl')
    # Names a MAVLink message whose next send fails, once.
    lost = root/'lost-send'
    ready = root/'ready'
    note = root/'ready.gimbal'
    mavport = port()
    sockets = {}
    for name in ('fc', 'direct'):
        sockets[name] = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sockets[name].bind(('127.0.0.1', 0))
        sockets[name].settimeout(.05)
    encoders = {who: mav.MAVLink(None, srcSystem=who[0], srcComponent=who[1]) for who in (FC, GCS, DIRECT)}
    parsers = {name: mav.MAVLink(None) for name in sockets}

    def start(orientation):
        text = (ROOT/'packaging'/MODEL/'camera.ini').read_text()
        text = text.replace('orientation = upright', f'orientation = {orientation}')
        text = text.replace('tcp_port = 16001', 'tcp_port = 0').replace('udp_port = 16001', f'udp_port = {mavport}')
        (root/'camera.ini').write_text(text)
        ready.unlink(missing_ok=True)
        mcu = MCU()
        env = dict(os.environ, CAMERA_APP_Z1_NATIVE_HELPER=str(helper), CAMERA_APP_RECORD_ROOT=str(root/'records'),
                   CAMERA_APP_CAPTURE_ROOT=str(root), CAMERA_APP_READY_PATH=str(ready),
                   CAMERA_APP_RTSP_PORT=str(port(adjacent=True)), CAMERA_APP_UART2_LINK='none',
                   CAMERA_APP_RELAYED_QUIET_MS=str(QUIET_S * 1000), LD_PRELOAD=str(failing),
                   FAIL_SENDTO_WHILE=str(lost))
        log = open(root/'app.log', 'a')
        app = subprocess.Popen([str(ROOT/'camera_app/build'/(MODEL + '-host')/'camera-app'), '--uart', mcu.path,
                                '--config', str(root/'camera.ini')], env=env, stdout=log, stderr=log)
        end = time.monotonic() + 18
        while not ready.exists() and app.poll() is None and time.monotonic() < end:
            time.sleep(.05)
        assert ready.exists(), (root/'app.log').read_text()[-3000:]
        return app, mcu

    def stop(app, mcu):
        app.terminate()
        app.wait(10)
        mcu.close()

    def send(name, who, message):
        sockets[name].sendto(message.pack(encoders[who]), ('127.0.0.1', mavport))

    def heartbeat(name, who):
        if who == FC:
            message = mav.MAVLink_heartbeat_message(mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA,
                                                    0, 0, mav.MAV_STATE_STANDBY, 3)
        else:
            message = mav.MAVLink_heartbeat_message(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0, 3)
        send(name, who, message)

    gcs_quiet_until = 0

    def listen(name, seconds, stop_when=None):
        """What reaches a socket; the flight controller and relayed ground
        station keep sending heartbeats meanwhile."""
        got = []
        end = time.monotonic() + seconds
        beat = 0
        while time.monotonic() < end:
            if time.monotonic() >= beat:
                heartbeat('fc', FC)
                if time.monotonic() >= gcs_quiet_until:
                    heartbeat('fc', GCS)
                heartbeat('direct', DIRECT)
                beat = time.monotonic() + .5
            try:
                data = sockets[name].recv(65536)
            except socket.timeout:
                continue
            got += parsers[name].parse_buffer(data) or []
            if stop_when and any(stop_when(m) for m in got):
                break
        return got

    def drain():
        for name in sockets:
            listen(name, .2)

    def ask(name, who, command, component, *params):
        """Send a command; what comes back within 1.5 s: (messages of the asked
        kind, acknowledgement results)."""
        drain()
        params = list(params) + [0] * (7 - len(params))
        send(name, who, mav.MAVLink_command_long_message(1 if component else 0, component, command, 0, *params))
        got = listen(name, 1.5)
        acks = [m.result for m in got if m.get_type() == 'COMMAND_ACK' and m.command == command]
        return got, acks

    def information(got, kind):
        return [m for m in got if m.get_type() == kind]

    def camera_request(name, who, deprecated=False):
        if deprecated:
            got, acks = ask(name, who, mav.MAV_CMD_REQUEST_CAMERA_INFORMATION, 100, 1)
        else:
            got, acks = ask(name, who, mav.MAV_CMD_REQUEST_MESSAGE, 100, mav.MAVLINK_MSG_ID_CAMERA_INFORMATION)
        return information(got, 'CAMERA_INFORMATION'), acks

    def gimbal_request(name, who, component=154):
        got, acks = ask(name, who, mav.MAV_CMD_REQUEST_MESSAGE, component,
                        mav.MAVLINK_MSG_ID_GIMBAL_DEVICE_INFORMATION)
        return information(got, 'GIMBAL_DEVICE_INFORMATION'), acks

    def check_gimbal(info, pitch):
        assert info.firmware_version == VERSION, (hex(info.firmware_version), hex(VERSION))
        limits = (math.degrees(info.pitch_min), math.degrees(info.pitch_max),
                  math.degrees(info.yaw_min), math.degrees(info.yaw_max))
        assert all(abs(a - b) < 1e-3 for a, b in zip(limits, pitch + (-145, 145))), limits
        assert (info.vendor_name, info.model_name) == ('ArduPilot', 'XFRobot Z2-Mini'), info

    def drive(mcu, rate, seconds):
        """Pitch at a rate (rad/s) from the flight controller, as an RC stick does;
        the pitch the gimbal is then sent, in degrees."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            send('fc', FC, mav.MAVLink_gimbal_device_set_attitude_message(
                1, 154, mav.GIMBAL_DEVICE_FLAGS_YAW_IN_VEHICLE_FRAME, [float('nan')] * 4, float('nan'), rate, 0))
            listen('fc', .1)
        return struct.unpack_from('<h', mcu.frames[-1], 8)[0] / 100

    accepted = [mav.MAV_RESULT_ACCEPTED]
    # The announcement at the flight controller's first heartbeat cannot be sent.
    lost.write_text(str(mav.MAVLINK_MSG_ID_GIMBAL_DEVICE_INFORMATION))
    app, mcu = start('upright')
    try:
        # The flight controller's first heartbeat: the camera announces its
        # gimbal once, then answers the flight controller every time. The
        # copy that could not be sent goes at its next heartbeat.
        got = listen('fc', 3, lambda m: m.get_type() == 'GIMBAL_DEVICE_INFORMATION')
        announced = information(got, 'GIMBAL_DEVICE_INFORMATION')
        assert len(announced) == 1 and not lost.exists(), ([m.get_type() for m in got], lost.exists())
        check_gimbal(announced[0], (-110, 100))
        # The note is written just after the announcement is sent.
        written = time.monotonic() + 2
        while not (note.exists() and re.fullmatch(r'[0-9a-f]{8}\n', note.read_text())) and time.monotonic() < written:
            time.sleep(.02)
        assert re.fullmatch(r'[0-9a-f]{8}\n', note.read_text()), note.read_text()
        # Its streams are named as its pages name its cameras: RGB and Thermal.
        got, acks = ask('fc', FC, mav.MAV_CMD_REQUEST_VIDEO_STREAM_INFORMATION, 100, 0)
        names = {m.stream_id: m.name for m in information(got, 'VIDEO_STREAM_INFORMATION')}
        assert acks == accepted and names.get(1, '').startswith('RGB ') and \
            names.get(2, '').startswith('Thermal '), (names, acks)
        assert not any('Visible' in name for name in names.values()), names
        # Each with its encoder's bit rate: thermal video is encoded at 1500 kbit/s.
        thermal = mav.VIDEO_STREAM_STATUS_FLAGS_THERMAL
        rates = {(m.stream_id, bool(m.flags & thermal)): m.bitrate for m in information(got, 'VIDEO_STREAM_INFORMATION')}
        assert (2, True) in rates and all(rate == (1500000 if hot else 4096000) for (_, hot), rate in rates.items()), rates
        got, acks = ask('fc', FC, mav.MAV_CMD_REQUEST_MESSAGE, 100, mav.MAVLINK_MSG_ID_VIDEO_STREAM_STATUS, 2)
        status = information(got, 'VIDEO_STREAM_STATUS')
        assert acks == accepted and [(m.stream_id, m.bitrate) for m in status] == [(2, 1500000)], (status, acks)
        # Thermal video runs, at 25 fps, only while its frames arrive: none
        # yet, as from a thermal camera whose encoder did not start; then
        # frames; then none for more than a second. The RGB stream runs all
        # along, at 30 fps. (Thermal ran at 25 fps without frames.)
        def streams():
            running = mav.VIDEO_STREAM_STATUS_FLAGS_RUNNING
            seen = {}
            for stream in (1, 2):
                got, acks = ask('fc', FC, mav.MAV_CMD_REQUEST_MESSAGE, 100, mav.MAVLINK_MSG_ID_VIDEO_STREAM_STATUS,
                                stream)
                status = information(got, 'VIDEO_STREAM_STATUS')
                got, acks2 = ask('fc', FC, mav.MAV_CMD_REQUEST_VIDEO_STREAM_INFORMATION, 100, stream)
                info = information(got, 'VIDEO_STREAM_INFORMATION')
                assert acks == acks2 == accepted and len(status) == len(info) == 1, (stream, status, info, acks, acks2)
                seen[stream] = [(bool(m.flags & running), m.framerate) for m in (status[0], info[0])]
            return seen
        idle = {1: [(True, 30), (True, 30)], 2: [(False, 0), (False, 0)]}
        assert streams() == idle, streams()
        (root/'thermal').touch()
        time.sleep(1)
        assert streams() == {1: [(True, 30), (True, 30)], 2: [(True, 25), (True, 25)]}, streams()
        (root/'thermal').unlink()
        time.sleep(1.5)
        assert streams() == idle, streams()
        for _ in range(2):
            infos, acks = gimbal_request('fc', FC)
            assert len(infos) == 1 and acks == accepted, (infos, acks)
            infos, acks = camera_request('fc', FC)
            assert len(infos) == 1 and acks == accepted, (infos, acks)
            assert infos[0].firmware_version == VERSION, infos[0]
        log = (root/'app.log').read_text()
        assert 'Z2-Mini gimbal: reports it is mounted hanging down; camera orientation is set to upright' in log, log
        # Hanging down, the gimbal tilts from 110 degrees down to 100 up.
        assert drive(mcu, -1, 3) == -110
        assert drive(mcu, 1, 4.5) == 100

        # A ground station through the flight controller: camera information
        # once, by either request; then, for a while, only the acknowledgement.
        # A copy that cannot be sent does not count: the next request gets it.
        listen('fc', 1)
        lost.write_text(str(mav.MAVLINK_MSG_ID_CAMERA_INFORMATION))
        infos, acks = camera_request('fc', GCS)
        assert len(infos) == 0 and acks == accepted and not lost.exists(), ('not sent', infos, acks)
        first_copy = time.monotonic()
        infos, acks = camera_request('fc', GCS)
        assert len(infos) == 1 and acks == accepted, ('first', infos, acks)
        infos, acks = camera_request('fc', GCS)
        assert len(infos) == 0 and acks == accepted, ('repeated', infos, acks)
        infos, acks = camera_request('fc', GCS, deprecated=True)
        assert len(infos) == 0 and acks == accepted, ('deprecated', infos, acks)
        # Mission Planner asks every component for gimbal information: once,
        # then, for a while, only the acknowledgement, asked so or by name;
        # again, a copy that cannot be sent does not count.
        lost.write_text(str(mav.MAVLINK_MSG_ID_GIMBAL_DEVICE_INFORMATION))
        infos, acks = gimbal_request('fc', GCS, component=0)
        assert len(infos) == 0 and acks == accepted and not lost.exists(), ('broadcast not sent', infos, acks)
        gimbal_copy = time.monotonic()
        infos, acks = gimbal_request('fc', GCS, component=0)
        assert len(infos) == 1 and acks == accepted, ('broadcast', infos, acks)
        infos, acks = gimbal_request('fc', GCS, component=0)
        assert len(infos) == 0 and acks == accepted, ('broadcast again', infos, acks)
        infos, acks = gimbal_request('fc', GCS)
        assert len(infos) == 0 and acks == accepted, ('gimbal by name', infos, acks)

        # A ground station on the camera's own network is answered each time.
        for _ in range(2):
            infos, acks = camera_request('direct', DIRECT)
            assert len(infos) == 1 and acks == accepted, ('direct', infos, acks)
            infos, acks = gimbal_request('direct', DIRECT, component=0)
            assert len(infos) == 1 and acks == accepted, ('direct gimbal', infos, acks)

        # Only for a while: once the quiet time since its copy has passed, the
        # relayed ground station is answered again, in case that copy was lost.
        assert time.monotonic() - first_copy > QUIET_S
        infos, acks = camera_request('fc', GCS)
        assert len(infos) == 1 and acks == accepted, ('after the quiet time', infos, acks)
        infos, acks = camera_request('fc', GCS)
        assert len(infos) == 0 and acks == accepted, ('repeated again', infos, acks)
        # So is a request to every component for gimbal information.
        assert time.monotonic() - gimbal_copy > QUIET_S
        infos, acks = gimbal_request('fc', GCS, component=0)
        assert len(infos) == 1 and acks == accepted, ('broadcast after the quiet time', infos, acks)
        infos, acks = gimbal_request('fc', GCS, component=0)
        assert len(infos) == 0 and acks == accepted, ('broadcast repeated again', infos, acks)

        # The relayed ground station goes quiet, then reconnects: a new session.
        gcs_quiet_until = time.monotonic() + 6.5
        listen('fc', 6.5)
        listen('fc', .6)
        infos, acks = camera_request('fc', GCS)
        assert len(infos) == 1 and acks == accepted, ('reconnected', infos, acks)
    finally:
        stop(app, mcu)

    # A restart: the flight controller has this gimbal information already.
    app, mcu = start('upright')
    try:
        got = listen('fc', 3)
        assert not information(got, 'GIMBAL_DEVICE_INFORMATION'), [m.get_type() for m in got]
        infos, acks = gimbal_request('fc', FC)
        assert len(infos) == 1 and acks == accepted, (infos, acks)
    finally:
        stop(app, mcu)

    # Mounted upside down, the range is mirrored, and announced as changed.
    app, mcu = start('inverted')
    try:
        got = listen('fc', 3, lambda m: m.get_type() == 'GIMBAL_DEVICE_INFORMATION')
        announced = information(got, 'GIMBAL_DEVICE_INFORMATION')
        assert len(announced) == 1, [m.get_type() for m in got]
        check_gimbal(announced[0], (-100, 110))
        log = (root/'app.log').read_text()
        assert 'Z2-Mini gimbal: reports it is mounted hanging down; camera orientation is set to inverted' in log
        # Upside down: 100 degrees down, 110 up. Nadir lies within either.
        assert drive(mcu, -1, 3.5) == -100
        assert drive(mcu, 1, 4.5) == 110
    finally:
        stop(app, mcu)

print(f'PASS Z2-Mini MAVLink information: firmware {VERSION & 255}.{VERSION >> 8 & 255}.{VERSION >> 16 & 255}, '
      'pitch -110..100 hanging and -100..110 inverted, the thermal stream running at 25 fps only while its frames '
      'arrive, repeats to a relayed ground station only after a while, copies that could not be sent sent again')
