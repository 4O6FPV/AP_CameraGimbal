#!/usr/bin/env python3
"""Z1-Mini/Z2-Mini MCU + MAVLink + public XFRobot + independent 4K recording test."""
import argparse
import configparser
import io
import json
import math
import os
from pathlib import Path
import socket
import struct
import subprocess
import sys
import time
os.environ['MAVLINK20'] = '1'
from pymavlink import mavutil
from test_sitl import reserve_port, terminate, verify_rtsp_video, web_request, crc16
from target_properties import TARGETS
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
from video_telemetry import nals, telemetry


def packet(order, values=None, param=None):
    data = bytearray(70)
    data[:2] = b'\xa8\xe5'; data[4] = 2; data[69] = order
    if values:
        struct.pack_into('<hhh', data, 5, *[round(v * 100) for v in values])
        data[11] = 4
    if param is not None:
        data.append(param)
    struct.pack_into('<H', data, 2, len(data) + 2)
    return data + struct.pack('>H', crc16(data))


def receive(sock):
    data = bytearray()
    while len(data) < 73:
        part = sock.recv(73 - len(data))
        assert part, 'public protocol connection closed'
        data.extend(part)
    assert data[:2] == b'\x8a\x5e' and crc16(data) == 0
    return data


def wait_message(link, kind, accept=lambda m: True, timeout=5):
    deadline = time.monotonic() + timeout
    while True:
        remaining = deadline - time.monotonic()
        assert remaining > 0, f'no {kind}'
        message = link.recv_match(type=kind, blocking=True, timeout=remaining)
        if message is not None and accept(message):
            return message


def set_camera_parameter(link, system, name, value):
    """PARAM_EXT_SET, in the wire type the camera reports for the parameter."""
    M = mavutil.mavlink
    link.mav.param_ext_request_read_send(system, 100, name.encode(), -1)
    wire = wait_message(link, 'PARAM_EXT_VALUE', lambda m: m.param_id == name).param_type
    assert wire in (M.MAV_PARAM_EXT_TYPE_UINT8, M.MAV_PARAM_EXT_TYPE_INT32), (name, wire)
    raw = struct.pack('<B' if wire == M.MAV_PARAM_EXT_TYPE_UINT8 else '<i', value)
    link.mav.param_ext_set_send(system, 100, name.encode(), raw.ljust(128, b'\0'), wire)
    ack = wait_message(link, 'PARAM_EXT_ACK', lambda m: m.param_id == name and
                       m.param_result != M.PARAM_ACK_IN_PROGRESS, timeout=30)
    assert ack.param_result == M.PARAM_ACK_ACCEPTED, ack


def z2_thermal_checks(link, system, runtime, rtsp_port):
    """The Z2-Mini simulator: thermal photos, REC_CAMERA's files, and zoom of
    the live RGB stream only."""
    import cv2
    import numpy as np
    M = mavutil.mavlink
    capture, record = runtime/'mnt/DCIM/capture', runtime/'mnt/DCIM/record'
    def command(number):
        link.mav.command_long_send(system, 100, number, 0, 0, 0, 1 if number == M.MAV_CMD_IMAGE_START_CAPTURE else 0,
                                   0, 0, 0, 0)
        ack = wait_message(link, 'COMMAND_ACK', lambda m: m.command == number)
        assert ack.result == M.MAV_RESULT_ACCEPTED, ack
    def photo(scope, expected):
        set_camera_parameter(link, system, 'CAM_PHOTOSCOPE', scope)
        before = set(capture.rglob('*.jpg'))
        command(M.MAV_CMD_IMAGE_START_CAPTURE)
        deadline = time.monotonic() + 5
        while len(set(capture.rglob('*.jpg')) - before) < len(expected) and time.monotonic() < deadline:
            time.sleep(.1)
        time.sleep(.3)  # and nothing more
        new = {path.name[-6:]: cv2.imread(str(path)) for path in set(capture.rglob('*.jpg')) - before}
        assert set(new) == set(expected), (scope, sorted(new))
        for suffix, image in new.items():
            assert image is not None and image.shape[1::-1] == expected[suffix], (suffix, None if image is None else image.shape)
        return new
    # CAM_PHOTOSCOPE 0 thermal, 1 all, 2 RGB. The thermal picture is the 640x480
    # thermal video's, white-hot: grey.
    thermal = photo(0, {'_I.jpg': (640, 480)})['_I.jpg'].astype(int)
    assert abs(thermal[:, :, 0] - thermal[:, :, 2]).mean() < 3 and thermal.std() > 5
    photo(2, {'_C.jpg': (1920, 1080)})
    photo(1, {'_C.jpg': (1920, 1080), '_I.jpg': (640, 480)})
    def recording(camera):
        set_camera_parameter(link, system, 'REC_CAMERA', camera)
        before = set(record.glob('SITL_*.mp4'))
        command(M.MAV_CMD_VIDEO_START_CAPTURE)
        # A recording starts at the next key frame, up to a second in, and a
        # busy machine renders fewer 4K frames: 1.5 s left 9 there, 0.3 s of
        # video. 3 s leaves frames to spare.
        time.sleep(3)
        command(M.MAV_CMD_VIDEO_STOP_CAPTURE)
        files = {}
        for path in set(record.glob('SITL_*.mp4')) - before:
            info = json.loads(subprocess.check_output(['ffprobe', '-v', 'error', '-show_streams', '-of', 'json', str(path)]))
            files[path.name[:7]] = (info['streams'][0]['width'], info['streams'][0]['height'])
        return files
    # REC_CAMERA 0 RGB, 1 thermal, 2 both: SITL_0_ the RGB camera, SITL_1_ the thermal one.
    assert recording(1) == {'SITL_1_': (640, 480)}
    assert recording(2) == {'SITL_0_': (3840, 2160), 'SITL_1_': (640, 480)}
    assert recording(0) == {'SITL_0_': (3840, 2160)}
    # As on the camera, zoom crops the live stream only: 4K recordings and
    # photos keep the whole picture, at zoom 1. Pictures are compared as
    # 96x54 grey copies: the fixture's changes little over time (by about 2
    # on average), its middle eighth differs from it by 50 or more.
    def picture(source, *options, frames=1):
        out = subprocess.run(['ffmpeg', '-v', 'error', *options, '-i', str(source), '-frames:v', str(frames),
                              '-vf', 'scale=96:54', '-f', 'rawvideo', '-pix_fmt', 'gray', '-'],
                             capture_output=True, timeout=20, check=True).stdout
        assert len(out) == frames * 96 * 54, len(out)
        return np.frombuffer(out[-96 * 54:], np.uint8).reshape(54, 96).astype(int)
    def live():
        # the last of 2 s of frames: a new client may start with older ones
        return picture(f'rtsp://127.0.0.1:{rtsp_port}/video1', '-rtsp_transport', 'tcp', frames=40)
    def rgb_photo():
        before = set(capture.rglob('*_C.jpg'))
        photo(2, {'_C.jpg': (1920, 1080)})
        (path,) = set(capture.rglob('*_C.jpg')) - before
        return picture(path), path.read_bytes()
    def rgb_recording():
        before = set(record.glob('SITL_0_*.mp4'))
        assert recording(0) == {'SITL_0_': (3840, 2160)}
        (path,) = set(record.glob('SITL_0_*.mp4')) - before
        data = subprocess.check_output(['ffmpeg', '-v', 'error', '-i', str(path), '-map', '0:v:0', '-c', 'copy',
                                        '-bsf:v', 'h264_mp4toannexb', '-f', 'h264', 'pipe:1'])
        records = [r for n in nals(io.BytesIO(data)) for r in telemetry(n)]
        assert records
        return picture(path), records  # its first frame, a key frame
    def zoom(percent):
        link.mav.command_long_send(system, 100, M.MAV_CMD_SET_CAMERA_ZOOM, 0, M.ZOOM_TYPE_RANGE, percent,
                                   0, 0, 0, 0, 0)
        ack = wait_message(link, 'COMMAND_ACK', lambda m: m.command == M.MAV_CMD_SET_CAMERA_ZOOM)
        assert ack.result == M.MAV_RESULT_ACCEPTED, ack
        time.sleep(.5)  # for frames rendered at this zoom
    whole_live, (whole_photo, _), (whole_recording, _) = live(), rgb_photo(), rgb_recording()
    zoom(100)  # 8x
    assert abs(live() - whole_live).mean() > 30, 'the live stream did not zoom'
    zoomed_photo, jpeg = rgb_photo()
    assert abs(zoomed_photo - whole_photo).mean() < 12, abs(zoomed_photo - whole_photo).mean()
    assert b'apcg:Zoom="1.0"' in jpeg
    zoomed_recording, records = rgb_recording()
    assert abs(zoomed_recording - whole_recording).mean() < 12, abs(zoomed_recording - whole_recording).mean()
    hfov = TARGETS['z2mini']['lens1_fov_h']
    assert all(r['zoom'] == 1 and abs(r['hfov_deg'] - hfov) < .001 for r in records), records[:2]
    # The thermal video and recording are never zoomed either: zoom 1 at the
    # thermal lens's view (they said zoom 8 at it).
    before = set(record.glob('SITL_1_*.mp4'))
    assert recording(1) == {'SITL_1_': (640, 480)}
    (path,) = set(record.glob('SITL_1_*.mp4')) - before
    data = subprocess.check_output(['ffmpeg', '-v', 'error', '-i', str(path), '-map', '0:v:0', '-c', 'copy',
                                    '-bsf:v', 'h264_mp4toannexb', '-f', 'h264', 'pipe:1'])
    recorded = [r for n in nals(io.BytesIO(data)) for r in telemetry(n)]
    data = subprocess.run(['ffmpeg', '-v', 'error', '-rtsp_transport', 'tcp',
                           '-i', f'rtsp://127.0.0.1:{rtsp_port}/video2', '-frames:v', '20', '-c', 'copy',
                           '-f', 'h264', 'pipe:1'], capture_output=True, timeout=20, check=True).stdout
    streamed = [r for n in nals(io.BytesIO(data)) for r in telemetry(n)]
    hfov = TARGETS['z2mini']['lens2_fov_h']
    assert recorded and streamed, (len(recorded), len(streamed))
    assert all(r['zoom'] == 1 and abs(r['hfov_deg'] - hfov) < .001 for r in recorded + streamed), \
        (recorded[:2], streamed[:2])
    set_camera_parameter(link, system, 'REC_CAMERA', 0)
    zoom(0)


def z2_pitch_checks(camera_port, web_port, orientation):
    """Past straight down the Live page shows the gimbal's own angles: read
    from its MAVLink attitude as Euler angles, -95 at yaw 15 was -85 with yaw
    and roll half a turn away. The gimbal stops at its mounting's ends: 110
    down and 100 up hanging, 100 down and 110 up inverted."""
    with socket.create_connection(('127.0.0.1', camera_port), timeout=10) as vendor:
        def pitch():
            vendor.sendall(packet(0))
            return struct.unpack_from('<h', receive(vendor), 20)[0] / 100

        def reaches(command, expected):
            vendor.sendall(packet(0x10, (0, command, 15)))
            assert receive(vendor)[70] == 0
            deadline = time.monotonic() + 10
            while abs(pitch() - expected) >= .5 and time.monotonic() < deadline:
                time.sleep(.2)
            time.sleep(.5)
            assert abs(pitch() - expected) < .5, (orientation, command, pitch(), expected)

        reaches(-95, -95)
        with web_request(web_port, '/live/attitude.json') as response:
            attitude = json.load(response)
        assert (abs(attitude['pitch_deg'] + 95) < .5 and abs(attitude['yaw_deg'] - 15) < .5
                and abs(attitude['roll_deg']) < .5), attitude
        top, bottom = (110, -100) if orientation == 'inverted' else (100, -110)
        reaches(120, top)
        reaches(-120, bottom)
        reaches(-35, -35)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build', type=Path, required=True, help='isolated test build (its configuration is replaced)')
    parser.add_argument('--backend', choices=('z1mini', 'z2mini'), default='z1mini')
    parser.add_argument('--orientation', choices=('upright', 'inverted'), default='upright')
    parser.add_argument('--terrain', action='store_true')
    args = parser.parse_args()
    build = args.build.resolve(); runtime = build/'runtime'
    target = TARGETS[args.backend]
    config = configparser.ConfigParser()
    config.read(runtime/'app/camera.ini')
    if not config.has_section('video'): config.add_section('video')
    config['video']['telemetry'] = 'apcg'  # This test checks MP4 recording compatibility.
    config['recording']['resolution'] = '3840x2160'
    config['recording']['autorecord'] = 'false'
    config['mount']['orientation'] = args.orientation
    if args.backend == 'z2mini':
        # The camera saves CAM_PHOTOSCOPE and REC_CAMERA: each run starts from
        # the defaults.
        config['recording']['camera'] = 'rgb'
        if not config.has_section('capture'): config.add_section('capture')
        config['capture']['photo_scope'] = 'all'
    with (runtime/'app/camera.ini').open('w') as f: config.write(f)
    camera_port, mav_port, web_port = [reserve_port(socket.SOCK_STREAM) for _ in range(3)]
    rtsp_port = reserve_port(socket.SOCK_STREAM, span=2)
    ready = runtime/'run/z1-gimbal.ready'
    ready.unlink(missing_ok=True)
    camera_ready = runtime/'run/camera-app.ready'
    camera_ready.unlink(missing_ok=True)
    processes = []; logs = []
    def start(argv, name, env=None):
        log = (runtime/'run'/name).open('w'); logs.append(log)
        p = subprocess.Popen(argv, env=env, stdout=log, stderr=subprocess.STDOUT)
        processes.append(p); return p
    try:
        start([sys.executable, str(Path(__file__).with_name('gimbal_sim.py')), '--backend', args.backend,
               '--orientation', args.orientation, '--port', '0', '--ready-file', str(ready)], 'gimbal-test.log')
        deadline = time.monotonic()+10
        while not ready.exists() and time.monotonic()<deadline: time.sleep(.05)
        assert ready.exists()
        env = dict(os.environ, CAMERA_APP_BACKEND=args.backend, CAMERA_APP_UART='udp://'+ready.read_text().strip(),
                   CAMERA_APP_PORT=str(camera_port), CAMERA_APP_RTSP_PORT=str(rtsp_port),
                   CAMERA_APP_MAVLINK_TCP_PORT=str(mav_port), CAMERA_APP_MAVLINK_UDP_PORT='0',
                   CAMERA_APP_CONFIG=str(runtime/'app/camera.ini'), CAMERA_APP_READY_PATH=str(camera_ready),
                   CAMERA_APP_RECORD_ROOT=str(runtime/'mnt/DCIM/record'), CAMERA_APP_CAPTURE_ROOT=str(runtime/'mnt/DCIM/capture'),
                   CAMERA_APP_SITL_VIDEO1=str(build/'main.h264'), CAMERA_APP_SITL_VIDEO2=str(build/'sub.h264'),
                   CAMERA_APP_SITL_PHOTO=str(build/'photo.jpg'), MT11_WEB_LIVE_PORT=str(rtsp_port+1))
        if args.terrain:
            env['CAMERA_APP_SITL_TERRAIN'] = str(Path(__file__).with_name('terrain_video.py').resolve())
            env['CAMERA_GIMBAL_SITL_PYTHON'] = sys.executable
        else:
            env.pop('CAMERA_APP_SITL_TERRAIN', None)
        camera = start([str(build/'camera-app')], 'camera-test.log', env)
        deadline = time.monotonic()+60
        while not camera_ready.exists() and time.monotonic()<deadline:
            assert camera.poll() is None, (runtime/'run/camera-test.log').read_text()
            time.sleep(.1)
        assert camera_ready.exists()
        link = mavutil.mavlink_connection(f'tcp:127.0.0.1:{mav_port}', source_system=42, source_component=1)
        # A fresh camera waits for a flight controller before selecting its
        # automatic system ID. Do not depend on a previously saved fixed ID.
        link.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_FIXED_WING,
                                mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 0, 4)
        link.mav.srcSystem, link.mav.srcComponent = 255, 190
        link.mav.command_long_send(0, 100, mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                                   mavutil.mavlink.MAVLINK_MSG_ID_CAMERA_INFORMATION, 0,0,0,0,0,0)
        info = link.recv_match(type='CAMERA_INFORMATION', blocking=True, timeout=5)
        assert info is not None and target['product_name'].encode() in bytes(info.model_name), info
        camera_system = info.get_srcSystem()
        # The camera answers XFRobot orders at once: 10 s only bounds the
        # wait on a busy machine.
        with socket.create_connection(('127.0.0.1', camera_port), timeout=10) as vendor:
            # Fragmented and coalesced TCP frames both have to work.
            command = packet(0x10, (0, -35, 15))
            for part in (command[:3], command[3:19], command[19:]): vendor.sendall(part)
            assert receive(vendor)[70] == 0
            time.sleep(1.5)
            vendor.sendall(packet(0))
            reply = receive(vendor)
            assert abs(struct.unpack_from('<h', reply, 16)[0]/100-15) < .5
            assert abs(struct.unpack_from('<h', reply, 20)[0]/100+35) < .5
            # A yaw request past the camera's limit stops at the limit (Z2-Mini: 145).
            vendor.sendall(packet(0x10, (0, -35, 170)))
            assert receive(vendor)[70] == 0
            expected = min(170, target['gimbal_yaw_max'])
            deadline = time.monotonic() + 8
            while True:
                vendor.sendall(packet(0))
                yaw = struct.unpack_from('<h', receive(vendor), 16)[0]/100
                if abs(yaw - expected) < .5 or time.monotonic() > deadline: break
                time.sleep(.2)
            assert abs(yaw - expected) < .5, (yaw, expected)
            vendor.sendall(packet(0x10, (0, -35, 15)))
            assert receive(vendor)[70] == 0
            deadline = time.monotonic() + 8
            while True:
                vendor.sendall(packet(0))
                yaw = struct.unpack_from('<h', receive(vendor), 16)[0]/100
                if abs(yaw - 15) < .5 or time.monotonic() > deadline: break
                time.sleep(.2)
            assert abs(yaw - 15) < .5, yaw
            vendor.sendall(packet(0x7f))
            assert receive(vendor)[70] == 1, 'unsupported order must fail'
            vendor.sendall(packet(0x21, param=1))
            assert receive(vendor)[70] == 0
            # ffprobe reads about 5 s of the stream; with both cores busy it
            # took up to 10 s, also for the Z1-Mini on master.
            verify_rtsp_video(rtsp_port, 'video1', (1920,1080), timeout=30)
            # The Z2-Mini's /video2 is its thermal camera's.
            verify_rtsp_video(rtsp_port, 'video2', (640,480) if args.backend == 'z2mini' else (1920,1080), timeout=30)
            vendor.sendall(packet(0) * 4)
            for _ in range(4): assert receive(vendor)[70] == 0
            time.sleep(1)
            vendor.sendall(packet(0x21, param=0))
            assert receive(vendor)[70] == 0
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as vendor_udp:
            vendor_udp.bind(('127.0.0.1', 2338))
            vendor_udp.settimeout(.3)
            corrupt = packet(0); corrupt[-1] ^= 1
            vendor_udp.sendto(corrupt, ('127.0.0.1', camera_port))
            try:
                vendor_udp.recv(4096)
                raise AssertionError('bad-CRC vendor request accepted')
            except socket.timeout:
                pass
            vendor_udp.settimeout(10)
            vendor_udp.sendto(packet(0), ('127.0.0.1', camera_port))
            reply = vendor_udp.recv(4096)
            assert len(reply) == 73 and reply[:2] == b'\x8a\x5e' and crc16(reply) == 0
            assert abs(struct.unpack_from('<h', reply, 16)[0]/100-15) < .5
        paths = list((runtime/'mnt/DCIM/record').glob('SITL_0_*.mp4'))
        assert paths
        newest = max(paths, key=lambda p:p.stat().st_mtime)
        info = json.loads(subprocess.check_output(['ffprobe','-v','error','-show_streams','-of','json',str(newest)]))['streams'][0]
        assert (info['width'],info['height']) == (3840,2160), info
        if args.backend == 'z2mini':
            z2_thermal_checks(link, camera_system, runtime, rtsp_port)
        web = start([str(build/(args.backend + '-web')), '-p', str(web_port)], 'web-test.log', env)
        deadline = time.monotonic() + 10
        while True:
            try:
                with web_request(web_port,'/live/attitude.json') as response:
                    attitude = json.load(response)
                break
            except OSError:
                if web.poll() is not None or time.monotonic() >= deadline:
                    raise
                time.sleep(.05)
        assert abs(attitude['yaw_deg'] - 15) < .5 and abs(attitude['pitch_deg'] + 35) < .5, attitude
        if args.backend == 'z2mini':
            z2_pitch_checks(camera_port, web_port, args.orientation)
        with web_request(web_port,'/parameters') as response:
            page = response.read()
        assert b'3840x2160' in page
        link.close()
    finally:
        for p in reversed(processes): terminate(p)
        for log in logs: log.close()
    print('PASS', target['product_name'], args.orientation, 'terrain' if args.terrain else 'simple', 'MCU, MAVLink identity, XFRobot angles/recording, TCP framing, 1080p live + 4K recording, web attitude' +
          (', 640x480 thermal /video2, thermal and RGB photos, REC_CAMERA RGB/thermal/both files, '
           '4K recordings, photos and thermal video unzoomed at 8x, web attitude past straight down, pitch ends of the '
           'mounting' if args.backend == 'z2mini' else ''))


if __name__ == '__main__': main()
