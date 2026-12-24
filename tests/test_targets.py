#!/usr/bin/env python3
"""Independent calibration vectors and consistency of the exported build data."""
import configparser
import json
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from sitl.target_properties import TARGETS, transform
from windows.test_package import check_video_size

assert set(TARGETS) == {'mt11', 'a8', 'zr10', 'z1mini', 'z2mini', 'rpi_libcam_caddx', 'zt30', 'c11', 'c13'}
recording_defaults = {
    'mt11': '3840x2160',
    'c11': '1280x720',
    'zt30': '3840x2160',
    'a8': '3840x2160',
    'zr10': '2560x1440',
    'z1mini': '1920x1080',
    'z2mini': '1920x1080',
    'rpi_libcam_caddx': '1920x1080',
}
resolutions = ('1280x720', '1920x1080', '3840x2160', '2560x1440', '960x540', '854x480',
               '640x360', '426x240', '320x180')
with tempfile.TemporaryDirectory(prefix='apcam-target-test-') as temp:
    for name, target in TARGETS.items():
        binary = str(Path(temp) / name)
        subprocess.run(['c++', '-std=gnu++17', '-Wno-missing-field-initializers', '-Wall', '-Wextra', '-Werror', '-std=gnu++17',
                        '-DAPCAM_TARGET=' + target['target_id'],
                        '-I' + str(ROOT/'include'), '-I' + str(ROOT/'camera_app/include'),
                        str(ROOT/'tests/test_targets.cpp'), str(ROOT/'camera_app/src/config.cpp'), '-lm', '-o', binary], check=True)
        subprocess.run([binary], check=True)
        for role in ('main', 'sub', 'recording'):
            mask = target[role + '_resolutions']
            # C13 fixes the thermal stream and recording sizes, as a thermal
            # second stream fixes its own: nothing to select
            fixed = name == 'c13' or (role == 'sub' and target.get('stream2_thermal'))
            assert (fixed and not mask) or mask & (1 << target['default_' + role + '_resolution'])
        # Fresh firmware installs and SITL use these INI templates; missing
        # settings use the compiled defaults exported into TARGETS instead.
        templates = [ROOT / ('camera_app/camera.ini' if name == 'mt11'
                             else f'packaging/{name}/camera.ini')]
        if name == 'c13':
            templates = []  # no INI template: the overlay starts from compiled defaults
        # ZR10 uses a separate template in the Linux and Windows simulators.
        if name == 'zr10':
            templates.append(ROOT / 'sitl/zr10.ini')
        if name == 'zt30':
            # Development defaults use a different, conservative resolution.
            dev = configparser.ConfigParser()
            assert dev.read(ROOT / 'packaging/zt30/camera.ini.dev')
            assert dev['video']['telemetry'] == 'misb'
        for template in templates:
            config = configparser.ConfigParser()
            assert config.read(template), template
            assert config['video']['telemetry'] == ('apcg' if name == 'c11' else 'misb'), template
            assert config['mavlink']['tracking_method'] == 'rate', template
            assert config['mavlink']['tcp_port'] == config['mavlink']['udp_port'] == '16001', template
            roles = [('main', 'stream.main'), ('sub', 'stream.sub'), ('recording', 'recording')]
            if int(target['num_streams']) < 2:
                roles.remove(('sub', 'stream.sub'))
            for role, section in roles:
                compiled = resolutions[target['default_' + role + '_resolution']]
                assert config[section]['resolution'] == compiled, (template, section)
            assert config['recording']['resolution'] == recording_defaults[name], template
        for lens in range(1, int(target['num_lenses']) + 1):
            fov = target[f'lens{lens}_fov_h']
            assert 0 < fov < 180 or ((name, lens) in (('zt30', 3), ('c13', 2)) and fov == 0)
        for channel in ('feedback', 'private_feedback', 'angle_command', 'rate_command'):
            for inverted in (False, True):
                prefix = 'gimbal_' + channel + ('_inverted' if inverted else '_upright')
                matrix = target[prefix + '_matrix']
                for i in range(3):
                    for j in range(3):
                        assert sum(matrix[3*i+k] * matrix[3*j+k] for k in range(3)) == (i == j)
                for rates in (False, True):
                    vector = (12, -34, 56)
                    converted = transform(target, channel, inverted, vector, rates=rates)
                    recovered = transform(target, channel, inverted, converted, rates=rates, inverse=True)
                    assert list(vector) == recovered
z1, z2 = TARGETS['z1mini'], TARGETS['z2mini']
# The Z2-Mini takes photos, from its native capture helper, zooms its live
# stream digitally, and tilts over XFRobot's own range.
z2_only = {'name', 'product_name', 'model_name', 'target_id', 'gimbal_yaw_min', 'gimbal_yaw_max',
           'have_photo', 'have_zoom', 'gimbal_pitch_min', 'gimbal_pitch_max'}
# The Z2-Mini adds its thermal core: video only, as lens 2 on /video2, whose
# size is fixed, so no sub-stream resolutions.
z2_thermal = {'num_lenses', 'stream2_lens_mask', 'thermal_frame_rate', 'thermal_stream_width',
              'thermal_stream_height', 'sub_resolutions'}
# It also serves MAVLink on UART2, which its gimbal controller relays, and
# records 4K at half the frame rate and bit rate, to run cooler.
# Mounted upside down, it mirrors that range; ArduPilot is told its version,
# and Mission Planner's repeated requests are not echoed through the autopilot.
# Video stops at XFRobot's 80 C; its ISP library's exposure status has one more
# word than the SDK headers.
# Recordings keep its RGB camera, its thermal camera or both. Its clock has no
# battery: the time comes from the flight controller, a ground station or the
# browser, and the files saved before it are re-dated. Its tone mapper is held
# until exposure settles; the flight controller's gimbal commands end manual
# control in the browser, its digital zoom needs no manual control and crops
# the live stream only, and its photos can be the RGB camera's alone. Its
# thermal stream has a fixed bit rate.
z2_added = {'have_thermal_palette', 'have_thermal_video', 'stream2_thermal', 'stream2_thermal_kbps',
            'have_xfrobot_uart2',
            'recording_4k_frame_rate', 'recording_4k_bitrate_kbps', 'gimbal_pitch_min_inverted',
            'gimbal_pitch_max_inverted', 'mavlink_build_version', 'mavlink_quiet_repeats',
            'soc_stop_mc', 'soc_start_max_mc', 'soc_resume_mc', 'ae_status_shutter_shift',
            'have_recording_camera', 'have_clock_sources', 'have_dated_files', 'tone_settle',
            'mavlink_ends_manual', 'zoom_without_manual', 'zoom_live_only', 'have_photo_scope_rgb',
            'rgb_stream_name'} | {
    'lens2_' + key for key in ('fov_h', 'height', 'name', 'optical_zoom_max', 'type', 'width')}
assert set(z1) <= set(z2) and set(z2) - set(z1) == z2_added, set(z2) ^ set(z1)
assert {key for key in z1 if z1[key] != z2[key]} == z2_only | z2_thermal, {key for key in z1 if z1[key] != z2[key]}
assert (z2['gimbal_yaw_min'], z2['gimbal_yaw_max']) == (-145, 145)
assert (z2['num_lenses'], z2['stream2_lens_mask'], z2['stream2_thermal'], z2['have_thermal_video']) == (2, 2, 1, 1)
assert z2['have_xfrobot_uart2'] == 1 and all(not target.get('have_xfrobot_uart2')
                                             for name, target in TARGETS.items() if name != 'z2mini')
assert (z2['lens2_width'], z2['lens2_height'], z2['thermal_stream_width'], z2['thermal_stream_height'],
        z2['thermal_frame_rate']) == (256, 192, 640, 480, 25)
assert (z2['frame_rate'], z2['recording_4k_frame_rate'], z2['recording_4k_bitrate_kbps']) == (30, 15, 12000)
assert (z1['have_photo'], z2['have_photo']) == (0, 1)
# Digital zoom to 8x, without a zoom lens.
assert (z1['have_zoom'], z2['have_zoom'], z2['zoom_max'], z2['have_optical_zoom']) == (0, 1, 8.0, 0)
# Its 4K recordings and photos keep the whole picture: the live stream zooms.
assert z2['zoom_live_only'] == 1 and all(not target.get('zoom_live_only')
                                         for name, target in TARGETS.items() if name != 'z2mini')
assert (z2['gimbal_pitch_min'], z2['gimbal_pitch_max'], z2['gimbal_pitch_min_inverted'],
        z2['gimbal_pitch_max_inverted']) == (-110, 100, -100, 110)
assert (z2['mavlink_build_version'], z2['mavlink_quiet_repeats']) == (1, 1)
assert (z2['soc_stop_mc'], z2['soc_start_max_mc'], z2['soc_resume_mc'], z2['ae_status_shutter_shift']) == \
    (80000, 75000, 65000, 4)
assert z2['have_recording_camera'] == 1 and all(not target.get('have_recording_camera')
                                                for name, target in TARGETS.items() if name != 'z2mini')
assert (z2['have_clock_sources'], z2['have_dated_files']) == (1, 1) and all(
    not target.get('have_clock_sources') and not target.get('have_dated_files')
    for name, target in TARGETS.items() if name != 'z2mini')
assert (z2['tone_settle'], z2['mavlink_ends_manual'], z2['zoom_without_manual'], z2['have_photo_scope_rgb']) == \
    (1, 1, 1, 1) and all(
    not target.get('tone_settle') and not target.get('mavlink_ends_manual') and not target.get('zoom_without_manual')
    and not target.get('have_photo_scope_rgb') for name, target in TARGETS.items() if name != 'z2mini')
print('PASS target compiler exports, profile defaults, orthogonal mappings and known calibration vectors')

# The Windows packaged self-test must accept each native thermal geometry
# for both live video and recordings, and reject the other camera's size.
for name,target in TARGETS.items():
    check_video_size(target,False,1280,720)
    if target['have_thermal']:
        check_video_size(target,True,target['thermal_stream_width'],target['thermal_stream_height'])
        wrong=(1280,720) if name=='zt30' else (640,512)
        try:
            check_video_size(target,True,*wrong)
        except AssertionError:
            pass
        else:
            raise AssertionError((name,'accepted wrong thermal stream geometry',wrong))
