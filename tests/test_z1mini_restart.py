#!/usr/bin/env python3
"""A native capture helper that stops is started again; repeated quick stops
end the camera app for the supervisor, as before. A stop with the SoC too hot
to start a helper waits for it to cool, and the app stays up, with MAVLink
reporting the RGB stream not running meanwhile; so does a first
start too hot for the helper, and video starts once the SoC has cooled, with
image tracking once its first tracking frame comes, and an automatic recording
at start-up waits for it however long it takes."""
import argparse
import json
import math
import os
from pathlib import Path
import socket
import struct
import subprocess
import tempfile
import time
from pymavlink.dialects.v20 import ardupilotmega as mav
from test_z1mini import MCU, MODELS, ROOT, port, run

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--model', choices=MODELS, default='z1mini', help='host build from make ... <model>-host')
args = parser.parse_args()

HELPER = '''#!/usr/bin/env python3
import os,struct,sys,time
from pathlib import Path
root=Path(__file__).parent
launches=root/'launches'
launch=int(launches.read_text())+1 if launches.exists() else 1
launches.write_text(str(launch))
# As the real helper, refuse to start this hot (TEST_START_MAX_MC, when given).
soc=os.environ.get('CAMERA_APP_SOC_TEMPERATURE_PATH')
if 'TEST_START_MAX_MC' in os.environ and soc and int(Path(soc).read_text())>=int(os.environ['TEST_START_MAX_MC']):
    sys.exit(2)
# The plan says how many seconds each launch sends video before it fails;
# a launch past the end of the plan runs until it is stopped.
plan=[float(seconds) for seconds in os.environ['TEST_Z1_PLAN'].split(',') if seconds]
lifetime=plan[launch-1] if launch<=len(plan) else None
frames=[(root/(size+'.h264')).read_bytes() for size in ['1920x1080','3840x2160']]
# A 320x180 tracking frame, as the real helper sends with video.
luma=struct.pack('<IIQII',0x314d554c,320*180,0,0,0)
start=time.monotonic();count=0
while lifetime is None or time.monotonic()-start<lifetime:
    for stream in (1,0):
        data=frames[stream]
        packet=struct.pack('<IIQII',0x34363248,len(data),1000000+count*100000//3,1,stream)+data
        if stream==0 and count%3==0:
            packet+=luma[:8]+struct.pack('<Q',int(time.monotonic()*1000))+luma[16:]+bytes(320*180)
        while packet:
            packet=packet[os.write(3,packet):]
    count+=1
    time.sleep(1/30)
sys.exit(1)
'''


def start(root, plan, autorecord=False, **extra):
    (root/'launches').unlink(missing_ok=True)
    records = root/'records'
    records.mkdir(exist_ok=True)
    config = root/'camera.ini'
    text = (ROOT/'packaging'/args.model/'camera.ini').read_text()
    mavport = port()
    text = text.replace('tcp_port = 16001', 'tcp_port = 0').replace('udp_port = 16001', f'udp_port = {mavport}')
    if autorecord:
        assert 'autorecord = false' in text
        text = text.replace('autorecord = false', 'autorecord = true')
    config.write_text(text)
    rtsp_port = port(adjacent=True)
    mcu = MCU()
    ready = root/'ready'
    ready.unlink(missing_ok=True)
    env = dict(os.environ, TEST_Z1_PLAN=plan, CAMERA_APP_Z1_NATIVE_HELPER=str(root/'capture'),
               CAMERA_APP_RECORD_ROOT=str(records), CAMERA_APP_CAPTURE_ROOT=str(root),
               CAMERA_APP_READY_PATH=str(ready), CAMERA_APP_RTSP_PORT=str(rtsp_port), **extra)
    log = open(root/'app.log', 'w')
    app = subprocess.Popen([str(ROOT/'camera_app/build'/(args.model+'-host')/'camera-app'), '--uart', mcu.path,
                            '--config', str(config)], env=env, stdout=log, stderr=log)
    end = time.monotonic()+18
    while not ready.exists() and app.poll() is None and time.monotonic() < end:
        time.sleep(.05)
    assert ready.exists(), (root/'app.log').read_text()
    return app, mcu, log, mavport, rtsp_port


def stop(app, mcu, log):
    if app.poll() is None:
        app.terminate()
        try: app.wait(timeout=10)
        except subprocess.TimeoutExpired: app.kill(); app.wait()
    mcu.close(); log.close()


def launches(root):
    return int((root/'launches').read_text())


def stream_state(mavport, stream=1):
    """(running, frame rate) VIDEO_STREAM_STATUS gives for a stream, as a ground station asks for it."""
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp.bind(('127.0.0.1', 0))
    udp.settimeout(.5)
    encoder, reader = mav.MAVLink(None, srcSystem=1, srcComponent=1), mav.MAVLink(None)
    try:
        udp.sendto(mav.MAVLink_heartbeat_message(mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 0,
                                                 mav.MAV_STATE_STANDBY, 3).pack(encoder), ('127.0.0.1', mavport))
        udp.sendto(mav.MAVLink_command_long_message(1, 100, mav.MAV_CMD_REQUEST_MESSAGE, 0,
                                                    mav.MAVLINK_MSG_ID_VIDEO_STREAM_STATUS, stream, 0, 0, 0, 0, 0)
                   .pack(encoder), ('127.0.0.1', mavport))
        end = time.monotonic() + 3
        while time.monotonic() < end:
            try:
                data = udp.recv(4096)
            except socket.timeout:
                continue
            for msg in reader.parse_buffer(data) or []:
                if msg.get_type() == 'VIDEO_STREAM_STATUS' and msg.stream_id == stream:
                    return bool(msg.flags & mav.VIDEO_STREAM_STATUS_FLAGS_RUNNING), msg.framerate
        raise AssertionError('no VIDEO_STREAM_STATUS')
    finally:
        udp.close()


def stream_becomes(mavport, wanted, seconds=10):
    """stream_state, asked until it is wanted or seconds have passed."""
    end = time.monotonic() + seconds
    while True:
        state = stream_state(mavport)
        if state == wanted or time.monotonic() > end:
            return state
        time.sleep(.2)


with tempfile.TemporaryDirectory(prefix=args.model + '-restart-') as directory:
    root = Path(directory)
    for size, color in [('1920x1080', 'blue'), ('3840x2160', 'green')]:
        run('ffmpeg', '-v', 'error', '-f', 'lavfi', '-i', f'color=c={color}:s={size}:r=30',
            '-frames:v', '1', '-c:v', 'libx264', '-preset', 'ultrafast', '-f', 'h264', str(root/(size+'.h264')))
    helper = root/'capture'
    helper.write_text(HELPER)
    helper.chmod(0o755)

    # One failure while recording: video and the same recording carry on.
    app, mcu, log, mavport, rtsp_port = start(root, '3')
    try:
        udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); udp.bind(('127.0.0.1', 0)); udp.settimeout(.5)
        encoder = mav.MAVLink(None, srcSystem=1, srcComponent=1); reader = mav.MAVLink(None)

        def command(cmd):
            udp.sendto(mav.MAVLink_command_long_message(1, 100, cmd, 0, 0, 0, 0, 0, 0, 0, 0).pack(encoder),
                       ('127.0.0.1', mavport))
            end = time.monotonic()+3
            while time.monotonic() < end:
                try: data = udp.recv(4096)
                except socket.timeout: continue
                for msg in reader.parse_buffer(data) or []:
                    if msg.get_type() == 'COMMAND_ACK' and msg.command == cmd:
                        assert msg.result == mav.MAV_RESULT_ACCEPTED, msg
                        return
            raise AssertionError('missing command acknowledgement')
        udp.sendto(mav.MAVLink_heartbeat_message(mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 0,
                                                 mav.MAV_STATE_STANDBY, 3).pack(encoder), ('127.0.0.1', mavport))
        time.sleep(.1)
        command(mav.MAV_CMD_VIDEO_START_CAPTURE)
        end = time.monotonic()+10
        while launches(root) < 2 and time.monotonic() < end: time.sleep(.1)
        assert launches(root) == 2, (root/'app.log').read_text()
        time.sleep(3)
        assert app.poll() is None, (root/'app.log').read_text()
        # The live stream comes from the new helper.
        with socket.create_connection(('127.0.0.1', rtsp_port+1), timeout=3) as connection:
            connection.sendall(b'\0')
            assert connection.recv(1) == b'\0'
            received = 0; end = time.monotonic()+1
            while time.monotonic() < end: received += len(connection.recv(65536))
            assert received > 10000, received
        command(mav.MAV_CMD_VIDEO_STOP_CAPTURE)
        files = list((root/'records').glob('*.ts'))
        assert len(files) == 1, files
        info = json.loads(subprocess.check_output(['ffprobe', '-v', 'error', '-count_frames', '-select_streams', 'v:0',
                                                   '-show_entries', 'stream=nb_read_frames', '-of', 'json', str(files[0])]))
        frames = int(info['streams'][0]['nb_read_frames'])
        # About 75 frames before the failure and 90 after it, in one file.
        assert frames > 120, frames
        text = (root/'app.log').read_text()
        assert 'capture restarting (1 of 3)' in text, text
        udp.close()
    finally:
        stop(app, mcu, log)
    first_log = (root/'app.log').read_text()

    # Four quick failures: the app gives up and exits for the supervisor.
    for file in (root/'records').glob('*'): file.unlink()
    app, mcu, log, _, _ = start(root, '1,1,1,1')
    try:
        app.wait(timeout=30)
        assert launches(root) == 4, (root/'app.log').read_text()
        assert 'exiting for supervisor recovery' in (root/'app.log').read_text()
    finally:
        stop(app, mcu, log)

    # A helper that stops with the SoC too hot for another: video waits for the
    # SoC to cool, without using up restarts, and the app stays up for the
    # gimbal and MAVLink, which reports the RGB stream not running meanwhile.
    # (It said running at 30 fps.) The Z1-Mini's helper stops itself at 75 C,
    # will not start at 70 C and video restarts below 60 C; the Z2-Mini's at
    # 80, 75, 65.
    stop_c, resume_c = (80, 65) if args.model == 'z2mini' else (75, 60)
    soc = root/'soc-temperature'
    soc.write_text(f'{stop_c + 1}000\n')
    app, mcu, log, mavport, _ = start(root, '2', CAMERA_APP_SOC_TEMPERATURE_PATH=str(soc))
    try:
        assert stream_becomes(mavport, (True, 30), 1.5) == (True, 30)
        end = time.monotonic()+10
        while 'capture paused' not in (root/'app.log').read_text() and time.monotonic() < end: time.sleep(.1)
        text = (root/'app.log').read_text()
        assert f'capture paused: SoC {stop_c + 1}.0 C; video restarts below {resume_c} C' in text, text
        time.sleep(1.5)
        assert stream_state(mavport) == (False, 0), stream_state(mavport)
        soc.write_text(f'{resume_c + 1}000\n')
        time.sleep(4)
        assert launches(root) == 1 and app.poll() is None, (root/'app.log').read_text()
        soc.write_text('52000\n')
        end = time.monotonic()+10
        while launches(root) < 2 and time.monotonic() < end: time.sleep(.1)
        text = (root/'app.log').read_text()
        assert launches(root) == 2 and 'SoC cooled to 52.0 C' in text, text
        assert 'restarting (1 of 3)' in text and app.poll() is None, text
        assert stream_becomes(mavport, (True, 30)) == (True, 30)
    finally:
        stop(app, mcu, log)

    # Too hot for the helper at the first start: camera-app still comes up,
    # answers MAVLink and turns the gimbal, refuses to record, and starts video
    # once the SoC has cooled. The Z2-Mini will not start at 75 C, the Z1-Mini
    # at 70 C.
    start_max_c = 75 if args.model == 'z2mini' else 70
    soc.write_text(f'{start_max_c + 1}000\n')
    app, mcu, log, mavport, rtsp_port = start(root, '', CAMERA_APP_SOC_TEMPERATURE_PATH=str(soc),
                                              TEST_START_MAX_MC=str(start_max_c * 1000))
    try:
        text = (root/'app.log').read_text()
        assert f'capture not started: SoC {start_max_c + 1}.0 C; video starts below {resume_c} C' in text, text
        assert 'video waits for the SoC to cool' in text and launches(root) == 1, text
        udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); udp.bind(('127.0.0.1', 0)); udp.settimeout(.5)
        encoder = mav.MAVLink(None, srcSystem=1, srcComponent=1); reader = mav.MAVLink(None)

        def ask(cmd, *params):
            """The command's acknowledgement, from the flight controller's side."""
            udp.sendto(mav.MAVLink_heartbeat_message(mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 0,
                                                     mav.MAV_STATE_STANDBY, 3).pack(encoder), ('127.0.0.1', mavport))
            params = list(params) + [0] * (7 - len(params))
            udp.sendto(mav.MAVLink_command_long_message(1, 100, cmd, 0, *params).pack(encoder),
                       ('127.0.0.1', mavport))
            end = time.monotonic() + 3
            while time.monotonic() < end:
                try: data = udp.recv(65536)
                except socket.timeout: continue
                for msg in reader.parse_buffer(data) or []:
                    if msg.get_type() == 'COMMAND_ACK' and msg.command == cmd:
                        return msg.result
            raise AssertionError(('no acknowledgement', cmd, (root/'app.log').read_text()[-2000:]))

        def tracking():
            """Whether CAMERA_INFORMATION offers image tracking."""
            udp.sendto(mav.MAVLink_command_long_message(1, 100, mav.MAV_CMD_REQUEST_MESSAGE, 0,
                                                        mav.MAVLINK_MSG_ID_CAMERA_INFORMATION, 0, 0, 0, 0, 0, 0)
                       .pack(encoder), ('127.0.0.1', mavport))
            end = time.monotonic() + 3
            while time.monotonic() < end:
                try: data = udp.recv(65536)
                except socket.timeout: continue
                for msg in reader.parse_buffer(data) or []:
                    if msg.get_type() == 'CAMERA_INFORMATION':
                        return bool(msg.flags & mav.CAMERA_CAP_FLAGS_HAS_TRACKING_RECTANGLE)
            raise AssertionError(('no CAMERA_INFORMATION', (root/'app.log').read_text()[-2000:]))
        assert ask(mav.MAV_CMD_REQUEST_MESSAGE, mav.MAVLINK_MSG_ID_CAMERA_INFORMATION) == mav.MAV_RESULT_ACCEPTED
        # No video yet, so no tracking frames: no tracking.
        assert not tracking()
        pitch = math.radians(-30)
        udp.sendto(mav.MAVLink_gimbal_device_set_attitude_message(
            1, 154, mav.GIMBAL_DEVICE_FLAGS_YAW_IN_VEHICLE_FRAME, [math.cos(pitch / 2), 0, math.sin(pitch / 2), 0],
            float('nan'), float('nan'), float('nan')).pack(encoder), ('127.0.0.1', mavport))
        time.sleep(.3)
        assert abs(struct.unpack_from('<h', mcu.frames[-1], 8)[0] + 3000) <= 2, mcu.frames[-1:]
        assert ask(mav.MAV_CMD_VIDEO_START_CAPTURE) != mav.MAV_RESULT_ACCEPTED
        assert not list((root/'records').glob('*.ts')), list((root/'records').glob('*'))
        time.sleep(2)
        assert app.poll() is None and launches(root) == 1, (root/'app.log').read_text()
        soc.write_text('52000\n')
        end = time.monotonic() + 10
        while launches(root) < 2 and time.monotonic() < end: time.sleep(.1)
        time.sleep(1)
        with socket.create_connection(('127.0.0.1', rtsp_port + 1), timeout=3) as connection:
            connection.sendall(b'\0')
            assert connection.recv(1) == b'\0'
            received = 0; end = time.monotonic() + 1
            while time.monotonic() < end: received += len(connection.recv(65536))
            assert received > 10000, received
        # With video, its tracking frames: the tracker opens with the first.
        assert tracking(), (root/'app.log').read_text()[-2000:]
        assert ask(mav.MAV_CMD_VIDEO_START_CAPTURE) == mav.MAV_RESULT_ACCEPTED
        time.sleep(1)
        assert ask(mav.MAV_CMD_VIDEO_STOP_CAPTURE) == mav.MAV_RESULT_ACCEPTED
        assert len(list((root/'records').glob('*.ts'))) == 1, list((root/'records').glob('*'))
        text = (root/'app.log').read_text()
        assert 'SoC cooled to 52.0 C' in text and app.poll() is None, text
        udp.close()
    finally:
        stop(app, mcu, log)

    # Automatic recording at start-up, too hot for the helper: it waits for the
    # SoC to cool, past the usual wait for video (shortened here to 1 s), and
    # starts with the video.
    for old in (root/'records').glob('*'): old.unlink()
    soc.write_text(f'{start_max_c + 1}000\n')
    app, mcu, log, mavport, rtsp_port = start(root, '', autorecord=True, CAMERA_APP_SOC_TEMPERATURE_PATH=str(soc),
                                              TEST_START_MAX_MC=str(start_max_c * 1000),
                                              CAMERA_APP_AUTORECORD_WAIT_MS='1000')
    try:
        time.sleep(3)
        assert app.poll() is None and launches(root) == 1, (root/'app.log').read_text()
        assert not list((root/'records').glob('*.ts')), list((root/'records').glob('*'))
        soc.write_text('52000\n')
        end = time.monotonic() + 15
        while not list((root/'records').glob('*.ts')) and time.monotonic() < end: time.sleep(.1)
        text = (root/'app.log').read_text()
        assert len(list((root/'records').glob('*.ts'))) == 1 and 'recording started' in text, text
        assert 'automatic recording timed out' not in text, text
    finally:
        stop(app, mcu, log)

    # A stop sent just as the media reopens, for a new recording resolution,
    # ends camera-app: each new RTSP loop set SIGTERM to SIG_IGN until camera-app
    # took it back, up to a second later, and the stop was lost.
    for attempt in range(3):
        app, mcu, log, mavport, rtsp_port = start(root, '')
        try:
            def opened(): return (root/'app.log').read_text().count('Z1 media ready')
            end = time.monotonic() + 10
            while not opened() and time.monotonic() < end: time.sleep(.01)
            before = opened()
            assert before, (root/'app.log').read_text()
            text = (root/'camera.ini').read_text()
            resized = text.replace('resolution = 1920x1080', 'resolution = 3840x2160', 1)
            assert resized != text
            (root/'camera.ini.tmp').write_text(resized)
            (root/'camera.ini.tmp').replace(root/'camera.ini')
            end = time.monotonic() + 10
            while opened() == before and time.monotonic() < end: time.sleep(.005)
            assert 'reconfiguring media pipeline' in (root/'app.log').read_text(), (root/'app.log').read_text()
            app.terminate()
            try: app.wait(timeout=3)
            except subprocess.TimeoutExpired: raise AssertionError('stop lost after a media reopen')
        finally:
            stop(app, mcu, log)
    print('PASS native', MODELS[args.model][1], ': a stopped capture helper restarts and its recording continues;',
          'four quick stops end the app for the supervisor; a stop too hot to restart waits for the SoC to cool,',
          'the RGB stream reported not running meanwhile;',
          'a start too hot for the helper keeps MAVLink and the gimbal, video and tracking start once cool, and an',
          'automatic recording waits for it; a stop just after a media reopen ends the app')
