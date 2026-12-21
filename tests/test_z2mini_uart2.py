#!/usr/bin/env python3
"""Z2-Mini UART2: MAVLink through the gimbal controller's framed link.

A PTY stands in for /dev/ttyS4. The test plays the controller: it wraps a
flight controller's MAVLink in A5 C3 frames, as the controller relays UART2,
and checks the camera's replies come back one packet per 5A 3C frame, paced
for UART2's 115200 baud, with S.BUS and corrupt frames ignored."""
import os
from pathlib import Path
import pty
import select
import struct
import subprocess
import tempfile
import threading
import time
import tty

from pymavlink.dialects.v20 import ardupilotmega as mav
from test_z1mini import MCU, ROOT, crc, port, run

UART2_BYTES_PER_S = 11520
AHEAD = 300

HELPER = '''#!/usr/bin/env python3
import os,struct,time
from pathlib import Path
root=Path(__file__).parent
frames=[(root/(size+'.h264')).read_bytes() for size in ['1920x1080','3840x2160']]
count=0
while True:
    for stream in (1,0):
        data=frames[stream]
        packet=struct.pack('<IIQII',0x34363248,len(data),1000000+count*100000//3,1,stream)+data
        while packet:
            packet=packet[os.write(3,packet):]
    count+=1
    time.sleep(1/30)
'''


def controller_frame(kind, data):
    """What the gimbal controller sends Linux: A5 C3, type and length, data, CRC."""
    n = len(data)
    frame = bytes([0xa5, 0xc3, kind | (n & 3) << 6, n >> 2]) + data
    return frame + struct.pack('>H', crc(frame))


class Controller:
    """The far end of the camera's framed UART2 link."""

    def __init__(self):
        self.master, self.slave = pty.openpty()
        tty.setraw(self.slave)
        self.path = os.ttyname(self.slave)
        self.frames = []  # (monotonic time, UART2 bytes)
        self.bad = []
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.work, daemon=True)
        self.thread.start()

    def work(self):
        buffer = b''
        while not self.stop.is_set():
            if not select.select([self.master], [], [], .02)[0]:
                continue
            try:
                buffer += os.read(self.master, 65536)
            except OSError:
                return
            while len(buffer) >= 8:
                start = buffer.find(b'\x5a\x3c')
                if start < 0:
                    self.bad.append(buffer)
                    buffer = b''
                    break
                if start:
                    self.bad.append(buffer[:start])
                    buffer = buffer[start:]
                if len(buffer) < 6:
                    break
                n = buffer[4] >> 6 | buffer[5] << 2
                if len(buffer) < n + 8:
                    break
                frame, buffer = buffer[:n + 8], buffer[n + 8:]
                if frame[2:4] != b'\x00\x20' or frame[4] & 0x3f != 1 or crc(frame):
                    self.bad.append(frame)
                    continue
                with self.lock:
                    self.frames.append((time.monotonic(), frame[6:-2]))

    def send(self, data, split=None):
        """Write controller frames, optionally in two writes to split a frame."""
        if split is None:
            os.write(self.master, data)
        else:
            os.write(self.master, data[:split])
            time.sleep(.03)
            os.write(self.master, data[split:])

    def close(self):
        self.stop.set()
        self.thread.join(2)
        os.close(self.master)
        os.close(self.slave)


with tempfile.TemporaryDirectory(prefix='z2mini-uart2-') as directory:
    root = Path(directory)
    with (root/'build.log').open('w') as log:
        run('make', '-C', str(ROOT/'camera_app'), 'CAMERA_BACKEND=z2mini', 'z2mini-host', stdout=log, stderr=log)
    for size, color in [('1920x1080', 'blue'), ('3840x2160', 'green')]:
        run('ffmpeg', '-v', 'error', '-f', 'lavfi', '-i', f'color=c={color}:s={size}:r=30',
            '-frames:v', '1', '-c:v', 'libx264', '-preset', 'ultrafast', '-f', 'h264', str(root/(size + '.h264')))
    helper = root/'capture'
    helper.write_text(HELPER)
    helper.chmod(0o755)
    records = root/'records'
    records.mkdir()
    config = root/'camera.ini'
    mavport = port()
    config.write_text((ROOT/'packaging'/'z2mini'/'camera.ini').read_text()
                      .replace('tcp_port = 16001', 'tcp_port = 0').replace('udp_port = 16001', f'udp_port = {mavport}'))
    mcu = MCU()
    controller = Controller()
    ready = root/'ready'
    env = dict(os.environ, CAMERA_APP_Z1_NATIVE_HELPER=str(helper), CAMERA_APP_RECORD_ROOT=str(records),
               CAMERA_APP_CAPTURE_ROOT=str(root), CAMERA_APP_READY_PATH=str(ready),
               CAMERA_APP_RTSP_PORT=str(port(adjacent=True)), CAMERA_APP_UART2_LINK=controller.path)
    app_log = open(root/'app.log', 'w')
    app = subprocess.Popen([str(ROOT/'camera_app/build/z2mini-host/camera-app'), '--uart', mcu.path,
                            '--config', str(config)], env=env, stdout=app_log, stderr=app_log)
    fc = mav.MAVLink(None, srcSystem=1, srcComponent=1)
    seen = 0
    messages = []

    def received():
        """Camera messages so far; each frame must hold exactly one packet."""
        global seen
        with controller.lock:
            frames = controller.frames[seen:]
            seen += len(frames)
        for when, data in frames:
            parser = mav.MAVLink(None)
            try:
                parsed = parser.parse_buffer(data) or []
            except mav.MAVError as error:
                raise AssertionError(f'not one MAVLink packet ({error}): {data.hex()}')
            assert len(parsed) == 1 and parser.buf_len() == 0, data.hex()
            messages.append((when, parsed[0]))
        return messages

    def heartbeat():
        controller.send(controller_frame(0, mav.MAVLink_heartbeat_message(
            mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 0, mav.MAV_STATE_STANDBY, 3).pack(fc)))

    def wait_for(match, what, seconds=6):
        end = time.monotonic() + seconds
        next_heartbeat = 0
        while time.monotonic() < end:
            if time.monotonic() >= next_heartbeat:
                heartbeat()
                next_heartbeat = time.monotonic() + 1
            for _, message in received():
                if match(message):
                    return message
            time.sleep(.05)
        raise AssertionError('no ' + what + ' on UART2:\n' + (root/'app.log').read_text()[-3000:])

    def command(cmd, component, *params):
        params = list(params) + [0] * (7 - len(params))
        return mav.MAVLink_command_long_message(1, component, cmd, 0, *params).pack(fc)

    def acked(cmd):
        return any(m.get_type() == 'COMMAND_ACK' and m.command == cmd for _, m in received())

    try:
        end = time.monotonic() + 18
        while not ready.exists() and app.poll() is None and time.monotonic() < end:
            time.sleep(.05)
        assert ready.exists(), (root/'app.log').read_text()
        assert 'uart_protocol=mavlink\n' in ready.read_text(), ready.read_text()
        text = (root/'app.log').read_text()
        assert 'Z2-Mini UART2: MAVLink 2 at 115200 8N1, through the gimbal controller on ' + controller.path in text, text
        assert 'MAVLink 2 UART listening on relayed connector fd:' in text, text

        # The autopilot's heartbeats give the camera its system ID; then the
        # camera asks the autopilot for telemetry, on UART2.
        camera = wait_for(lambda m: m.get_type() == 'HEARTBEAT' and m.get_srcComponent() == 100, 'camera heartbeat')
        assert camera.type == mav.MAV_TYPE_CAMERA and camera.get_srcSystem() == 1, camera
        wait_for(lambda m: m.get_type() == 'COMMAND_LONG' and m.command == mav.MAV_CMD_SET_MESSAGE_INTERVAL
                 and (m.target_system, m.target_component) == (1, 1), 'telemetry request')

        # S.BUS frames and frames with a bad CRC are not UART2 bytes. The camera
        # acknowledges any command, but only the last of these three reaches it:
        # a packet split across two frames, the first of them across two writes.
        bad = bytearray(controller_frame(0, command(31001, 100)))
        bad[10] ^= 0x10
        packet = command(31002, 100)
        before = controller_frame(3, command(31000, 100)) + bytes(bad)
        controller.send(before + controller_frame(0, packet[:7]) + controller_frame(0, packet[7:]),
                        split=len(before) + 5)
        wait_for(lambda m: m.get_type() == 'COMMAND_ACK' and m.command == 31002, 'acknowledgement')
        time.sleep(.5)
        assert not acked(31000) and not acked(31001)

        # Camera and gimbal both answer on UART2.
        controller.send(controller_frame(0, command(mav.MAV_CMD_REQUEST_MESSAGE, 100,
                                                    mav.MAVLINK_MSG_ID_CAMERA_INFORMATION)))
        info = wait_for(lambda m: m.get_type() == 'CAMERA_INFORMATION', 'camera information')
        assert info.get_srcComponent() == 100, info
        controller.send(controller_frame(0, command(mav.MAV_CMD_REQUEST_MESSAGE, 154,
                                                    mav.MAVLINK_MSG_ID_GIMBAL_DEVICE_INFORMATION)))
        gimbal = wait_for(lambda m: m.get_type() == 'GIMBAL_DEVICE_INFORMATION', 'gimbal information')
        assert gimbal.get_srcComponent() == 154, gimbal

        # A parameter list is a burst: it must arrive whole, no faster than UART2 sends.
        controller.send(controller_frame(0, mav.MAVLink_param_request_list_message(1, 100).pack(fc)))
        first = wait_for(lambda m: m.get_type() == 'PARAM_VALUE', 'parameters')
        count = first.param_count
        assert count > 20, first
        end = time.monotonic() + count * 0.02 + 10
        next_heartbeat = 0
        while time.monotonic() < end:
            values = {m.param_index for _, m in received() if m.get_type() == 'PARAM_VALUE'}
            if len(values) == count:
                break
            if time.monotonic() >= next_heartbeat:
                heartbeat()
                next_heartbeat = time.monotonic() + 1
            time.sleep(.2)
        assert len(values) == count, (len(values), count)

        # Twelve requests at once: about 3 kB of replies, written at once by the
        # MAVLink server, must reach the controller whole and spread out.
        with controller.lock:
            burst_start = len(controller.frames)
        controller.send(b''.join(controller_frame(0, command(mav.MAV_CMD_REQUEST_MESSAGE, 100,
                                                             mav.MAVLINK_MSG_ID_CAMERA_INFORMATION))
                                 for _ in range(12)))
        end = time.monotonic() + 8
        while time.monotonic() < end:
            received()
            with controller.lock:
                burst = controller.frames[burst_start:]
            infos = sum(1 for _, data in burst if mav.MAVLink(None).parse_buffer(data)[0].get_type()
                        == 'CAMERA_INFORMATION')
            if infos == 12:
                break
            time.sleep(.1)
        assert infos == 12, infos
        burst_bytes = sum(len(data) for _, data in burst)
        burst_time = burst[-1][0] - burst[0][0]
        assert burst_bytes > 2500 and burst_time >= (burst_bytes - AHEAD - 280) / UART2_BYTES_PER_S - .1, \
            (burst_bytes, burst_time)

        with controller.lock:
            frames = list(controller.frames)
        assert not controller.bad, controller.bad[:3]
        # Over any interval, what was sent fits UART2's rate plus the headroom
        # (and a frame being written), allowing 0.1 s for when this test reads.
        times = [when for when, _ in frames]
        sizes = [len(data) for _, data in frames]
        total = sum(sizes)
        for i in range(len(frames)):
            sent = 0
            for j in range(i, len(frames)):
                sent += sizes[j]
                limit = UART2_BYTES_PER_S * (times[j] - times[i] + 0.1) + AHEAD + 280
                assert sent <= limit, (i, j, sent, limit)
        params = [when for when, m in messages if m.get_type() == 'PARAM_VALUE']
        busiest = max(sum(size for when, size in zip(times, sizes) if start <= when < start + .25) for start in times)
        print(f'UART2: {len(frames)} frames, {total} bytes; {count} parameters in '
              f'{params[-1] - params[0]:.2f} s; {burst_bytes} bytes of replies in {burst_time:.2f} s; '
              f'at most {busiest} bytes in 0.25 s')
        time.sleep(.2)
        assert 'Z2-Mini UART2: receiving' in (root/'app.log').read_text()
    finally:
        if app.poll() is None:
            app.terminate()
            try:
                app.wait(timeout=10)
            except subprocess.TimeoutExpired:
                app.kill()
                app.wait()
        app_log.close()
        controller.close()
        mcu.close()
    assert app.returncode == 0, (root/'app.log').read_text()[-3000:]
    print('z2mini uart2: ok')
