#!/usr/bin/env python3
"""A native capture helper that stops is started again; repeated quick stops
end the camera app for the supervisor, as before. A stop with the SoC too hot
to start a helper waits for it to cool, and the app stays up."""
import argparse
import json
import os
from pathlib import Path
import socket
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
# The plan says how many seconds each launch sends video before it fails;
# a launch past the end of the plan runs until it is stopped.
plan=[float(seconds) for seconds in os.environ['TEST_Z1_PLAN'].split(',') if seconds]
lifetime=plan[launch-1] if launch<=len(plan) else None
frames=[(root/(size+'.h264')).read_bytes() for size in ['1920x1080','3840x2160']]
start=time.monotonic();count=0
while lifetime is None or time.monotonic()-start<lifetime:
    for stream in (1,0):
        data=frames[stream]
        packet=struct.pack('<IIQII',0x34363248,len(data),1000000+count*100000//3,1,stream)+data
        while packet:
            packet=packet[os.write(3,packet):]
    count+=1
    time.sleep(1/30)
sys.exit(1)
'''


def start(root, plan, **extra):
    (root/'launches').unlink(missing_ok=True)
    records = root/'records'
    records.mkdir(exist_ok=True)
    config = root/'camera.ini'
    text = (ROOT/'packaging'/args.model/'camera.ini').read_text()
    mavport = port()
    text = text.replace('tcp_port = 16001', 'tcp_port = 0').replace('udp_port = 16001', f'udp_port = {mavport}')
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
    # gimbal and MAVLink. The Z1-Mini's helper stops itself at 75 C, will not
    # start at 70 C and video restarts below 60 C; the Z2-Mini's at 80, 75, 65.
    stop_c, resume_c = (80, 65) if args.model == 'z2mini' else (75, 60)
    soc = root/'soc-temperature'
    soc.write_text(f'{stop_c + 1}000\n')
    app, mcu, log, _, _ = start(root, '2', CAMERA_APP_SOC_TEMPERATURE_PATH=str(soc))
    try:
        end = time.monotonic()+10
        while 'capture paused' not in (root/'app.log').read_text() and time.monotonic() < end: time.sleep(.1)
        text = (root/'app.log').read_text()
        assert f'capture paused: SoC {stop_c + 1}.0 C; video restarts below {resume_c} C' in text, text
        soc.write_text(f'{resume_c + 1}000\n')
        time.sleep(4)
        assert launches(root) == 1 and app.poll() is None, (root/'app.log').read_text()
        soc.write_text('52000\n')
        end = time.monotonic()+10
        while launches(root) < 2 and time.monotonic() < end: time.sleep(.1)
        text = (root/'app.log').read_text()
        assert launches(root) == 2 and 'SoC cooled to 52.0 C' in text, text
        assert 'restarting (1 of 3)' in text and app.poll() is None, text
    finally:
        stop(app, mcu, log)
    print('PASS native', MODELS[args.model][1], ': a stopped capture helper restarts and its recording continues;',
          'four quick stops end the app for the supervisor; a stop too hot to restart waits for the SoC to cool')
