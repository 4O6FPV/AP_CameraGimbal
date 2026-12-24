# XFRobot Z2-Mini application overlay

The Z2-Mini is the Z1-Mini platform with a 256x192 thermal camera added: the
same AX620A processor, IMX415 4K sensor and gimbal MCU link on `/dev/ttyS3`.
This target builds the Z1-Mini backend (`camera_app/src/backends/z1mini`) with
its own header, `include/apcam/target_z2mini.h`.

Install, check and recover the camera with the numbered steps in
`packaging/release/Z2-Mini.md`, the README shipped with each release.

## Status

- Gimbal control, MAVLink (Ethernet and UART2), XFRobot control, 1080p live
  video, 1080p or 4K recording and thermal video pass the Z1-Mini software
  tests for this target.
- On one Z2-Mini (XFRobot's standard `z2mini.gcu` build), installation, live
  video, gimbal control, inverted mounting, a power cycle, thermal video,
  1080p recording to a microSD card without a partition table and MAVLink to
  a flight controller on UART2 work. A 4K recording there in December 2026
  was 3840 x 2160 at 15 fps and 12.3 Mbit/s; long ones need airflow (see
  Cooling).
- 4K recordings take every second sensor frame, 15 fps, at 12 Mbit/s: half
  the Z1-Mini's frame rate and bit rate. Live video stays at 30 fps.
- Photos: each capture saves, in `DCIM/capture` on the card, a JPEG of the
  next 4K frame (`_C.jpg`, 3840 x 2160) and of the next thermal frame
  (`_I.jpg`, 640 x 480), with the vehicle's position in their EXIF GPS tags
  and the gimbal's attitude in XMP. **Photo capture scope**
  (`capture.photo_scope`, MAVLink parameter `CAM_PHOTOSCOPE`) at **RGB only**
  (`rgb`) saves the 4K one alone, and at **Thermal only**
  (`thermal`) the thermal one; the default is **All lenses** (`all`).
  Photos come from the **Photos** and **Live** pages and MAVLink
  (`MAV_CMD_IMAGE_START_CAPTURE`, which ArduPilot's camera trigger sends);
  XFRobot's protocol has no photo command. The capture helper encodes them
  with the SoC's hardware JPEG encoder only when one is asked for. On one
  Z2-Mini a capture from Mission Planner, through the flight controller,
  saved both JPEGs.
- Digital zoom to 8x on the live 1080p stream (`/video1` and the Live page),
  from the Live page's **Zoom** slider, MAVLink (`MAV_CMD_SET_CAMERA_ZOOM`:
  range, step and continuous, as ArduPilot's `RCx_OPTION` 167 sends; the
  `CAM_ZOOM` camera parameter) or a ground station's zoom buttons. Zoom moves
  no gimbal, so none of these needs **Enable manual gimbal control**: the
  slider works with the box unticked while the flight controller aims, and
  MAVLink zoom works whether the box is ticked or not. The slider follows a
  zoom from anywhere, and the newest request wins: a slider move stops a
  continuous MAVLink zoom. The capture helper
  scales the middle of each 4K frame to 1080p with the AX620A's IVPS engine
  (`AX_IVPS_CropResize`), so up to 2x it loses no detail; at 8x it is 480 x
  270 sensor pixels. 1080p recordings record what Live shows; 4K recordings
  and photos always keep the whole picture (their EXIF says zoom 1). The
  stream's field of view in MAVLink and in the video telemetry follows the
  zoom. If the engine fails, zoom turns off and the live stream goes on with
  the whole picture; if the helper ends while zoomed, zoom stays off until
  camera-app restarts. On one Z2-Mini, zoom from the Live page went to 8x
  and back at 30 fps, each crop taking 4 to 8 ms.
- The record button on the Photos and Live pages is red while the camera
  records, whoever started it (the page, MAVLink, XFRobot's protocol or
  automatic recording), with the recording's time, and the Live page shows a
  REC badge on the picture. The Live page also takes photos, so the gimbal
  can be aimed and photographed without leaving manual control: leaving the
  page hands the gimbal back to the flight controller, which points it where
  its own mount mode says (ahead, in RC targeting with no transmitter).
- The flight controller's gimbal commands end manual control on the Live
  page once they move the gimbal: a setpoint (`GIMBAL_DEVICE_SET_ATTITUDE`)
  2 degrees or more from the one it held when the page took control, a rate
  of 2 degrees a second or more, another mode, a region of interest
  (`MAV_CMD_DO_SET_ROI_LOCATION`) or tracking. The command is carried out;
  the page's next request is answered 409 with the reason, and the page
  unticks **Enable manual gimbal control** and says so. While the flight
  controller only holds its target, as it does with the sticks at rest, the
  page keeps control. Clearing a region of interest moves nothing and leaves
  the page in control.
- **Recording camera** (`recording.camera`, MAVLink parameter `REC_CAMERA`):
  `rgb` (default) records the RGB camera at the recording resolution;
  `thermal` records the thermal camera's 640x480 video, in a file ending
  `_I`; `both` records the two at once, in two files with one name, the
  thermal one ending `_I`. A thermal-only recording starts once thermal video
  is running; beside an RGB recording, the thermal file is removed if no
  thermal video came. A file of its name that is not the one recorded, as
  after a card change, stays as it is and is not re-dated. A change applies
  from the next recording. A recording whose RGB file fails before its
  thermal file has a frame ends at once without thermal video, and after 3 s
  without the key frame that starts the thermal file; nothing would be
  written. One that still writes thermal video, or a thermal-only one, stays
  open while thermal video stops, and goes on when it comes back (the helper
  opens a thermal core it lost again 2 s on, then tries every 5 s while it is
  missing).
- The camera loses power without unmounting its microSD card, and a card left
  marked "in use" makes Windows offer to scan and repair it. Recordings are
  synced to the card every 5 s, so after a power cut a card holds every
  recording but its last few seconds, and repairing it or not loses nothing
  more. The supervisor also syncs the card every 5 s, so the exFAT driver
  marks an exFAT card clean within about 5 s of writing stopping: taken out
  after the camera stopped recording, it needs no repair. With **Automatic
  recording** (`recording.autorecord`) at **While Armed**, recording runs from
  arming to disarming (it follows the flight controller's heartbeat, and while
  disarmed it also stops a recording started by hand); the default,
  **Disabled**, records only when asked. On one Z2-Mini in December 2026, an
  exFAT card taken out 10 s after recording stopped needed no repair. Linux
  marks a FAT32 card in use from mount to unmount, so Windows offers to repair
  one after every power-off; format the card exFAT to avoid that.
  `z2mini-service.log` names the card's filesystem.
- The camera keeps no time while off: its clock chip has no battery, so the
  time survives a restart but not a power-off (the system writes the clock to
  the chip every minute, and every start after a power-off began in 1970). The
  time comes from, in order of trust:
  - the flight controller's `SYSTEM_TIME` (its GPS time; camera-app asks for
    it once a second): it sets a clock not set since power-up (before 1
    September 2026) and replaces one more than 2 s away;
  - a ground station's `SYSTEM_TIME`, relayed by the flight controller or
    sent to the camera directly, from a component whose heartbeat says it is
    a ground station: QGroundControl sends it on connecting, Mission Planner
    on Flight Data, Actions, `System_Time`, Do Action. It sets the clock the
    same way, except while the clock is the flight controller's time (set
    since, as by **Sync**, a ground station's corrects it again). With no
    flight controller, camera-app hears no MAVLink until it has a system ID:
    for a ground station connected to the camera directly, set `system_id`
    under `[mavlink]` to 1 (the default 0 waits for a flight controller);
  - the browser: a login sets the clock when it is not set, and **Sync** on
    the Status page sets it at any time. camera-app sets a login's time
    itself, adding any time the login waited for it, in the loop that takes
    `SYSTEM_TIME`, so a flight controller's time that came just before it
    stays; the web server sets it only while camera-app does not run.
  **Status** shows what set it (**Time set by**). Host and SITL builds never
  set the computer's clock (a test gives camera-app a clock of its own with
  `CAMERA_APP_SET_CLOCK=1` and `tests/fake_clock.c`).
- Recordings are named like photos, by local date and time:
  `2026-12-22_00-39-58_879_C.ts` from the RGB camera, `..._I.ts` from the
  thermal camera. Photos and recordings saved while the clock was unset (an
  automatic recording that started before the GPS had a fix) are re-dated in
  the background once the clock is set in the same power-on, while camera-app
  keeps running: the list of them is kept only in memory, so after a restart
  of camera-app they keep their dates. Photos get the name, day folder, EXIF
  and XMP dates and file time of when they were taken; recordings, even one
  still recording, the name of when they started (with their `_partNNNN`
  continuations) and, once ended, each camera's file, all its parts alike,
  the time its last part closed. The per-frame UTC times in a recording's own
  telemetry (MISB KLV) from before the clock was set are left as recorded.
  Files from an earlier power-on that never got the time keep their 1970
  dates.
- The RGB camera's lens has a fixed focus (6 mm, f/1.0): there is no focus
  motor (the ISP's continuous autofocus has no parameters, and the lens
  driver does not open), so close objects are soft whatever the software
  does.
- The capture helper holds the ISP's tone mapper (RLTM) off at start-up. RLTM
  follows the picture over 5-10 s, and starts again from the picture in front
  of it whenever it is switched on or its settings are written. Running from
  the sensor's start, it learns the first frames, nearly black before AE's
  first step, and keeps the shadows of the next 40-50 s lifted: the picture
  starts washed out and grainy (on one camera its mean brightness fell from
  196 at 1 s to 115 at 33 s), although shutter and gain settle within a
  second. The camera has no IMX415 tuning file (the AXERA configuration on it
  names `/opt/etc/imx415_sdr_3840x2160.bin`, which is not there, and the
  `.pro` files in `/opt/etc` are AI noise-reduction models), and its ISP
  libraries are a 2023 build, newer than the public AX620A headers (V0.31).
  Their AE blocks differ from those headers: the status has one more word
  before the shutter, so the exposure log reads the shutter and setpoint 4
  bytes on, and a write to the AE parameters at the headers' offsets stops the
  capture helper, so none is made. RLTM's module switch
  (`AX_ISP_SetModuleControl`) cannot turn it off: the library accepts the
  write and keeps the switches as they were. Its own parameter block can
  (`AX_ISP_IQ_SetRltmParam`, first byte the enable). So the helper holds RLTM
  and dehaze off at start-up, changing only each block's first byte, and turns
  them on once the exposure has held within 6% for two AE polls (0.4 s, from
  0.6 s; at 3 s at the latest). On one Z2-Mini in December 2026 that gave a
  start with no washed-out picture at all; dehaze moved the picture by under
  one level either way. A recording started with the first frames has the
  flatter picture of tone mapping off for its first second or so, then the
  shadows lift once. After the exposure changes 1.5x or more, once AE has
  settled again (three polls), RLTM's settings are written back unchanged, at
  most every 2 s, so it starts from the new picture instead of drifting to it
  for 10 s or more. Each step is logged (`tone:` lines in
  `/tmp/camera-app.log`). A capture helper that stops while holding them
  leaves `/tmp/z2mini-tone-hold`: the next one of the same boot leaves them
  alone.
- The **Photos** page takes photos and starts and stops recording through
  camera-app's local control channel, as on the C11 and C13. Its MAVLink
  answers wait for a flight controller's heartbeat (`system_id = 0`), and a
  camera on the bench has none.
- A photo can keep camera-app waiting for up to 3 s for the capture helper's
  pictures, if the helper is slow to answer, and then while they are saved;
  the gimbal keeps the angles it was last commanded meanwhile.
- Camera and gimbal information carry the release version (ArduPilot prints
  `Camera: ArduPilot XFRobot Z2-Mini fw:1.0.2.0` and `Mount: ...`). A ground
  station relayed by the flight controller gets each again only five minutes
  after the last copy: ArduPilot prints every copy it relays, and Mission
  Planner asks for camera information every ~38 seconds. A copy lost on the
  way is sent again after that time. The flight controller itself is
  answered every time.
- Thermal video is `/video2` (and the Live page's second stream): the capture
  helper reads the core over USB, scales the core's own 8-bit picture (white
  hot) to 640x480 and encodes every second of the core's 50 frames a second,
  an even 25 fps. `VIDEO_STREAM_STATUS` and `VIDEO_STREAM_INFORMATION` report
  a stream running, at its frame rate, while its frames came in the last
  second: neither while the SoC cools or a helper restarts, nor `/video2`
  from a thermal core that sends nothing. There are
  no palettes, raw data or temperatures: the core reports no calibration, and
  XFRobot's software has none either. The frame layout is described in
  `camera_app/src/backends/z1mini/z2_thermal.h`.

## Cooling

XFRobot's Z-2Mini user manual (V1.4, August 2025) shows no fan inside the
pod. It says the pod heats while running and should be well cooled, and
offers a Micro-pod Cooling Kit, sold separately: it screws to the top of the
pod (four M1.6 x 4 mm screws) and takes its own 10-26.4 V supply (0.5 W), so
the camera cannot switch it. The manual's overheat protection lowers video to
5 fps above 80 °C and restores it below 75 °C.

XFRobot's software also switches GPIO 75, on at 60.0 °C and off at 55.0 °C,
which nothing in the manual uses on this pod. The supervisor (`service.sh`)
keeps it on from start-up, off only while the SoC is below 10.0 °C and on
again from 15.0 °C, in case a fan is connected there. It checks every two
seconds, whether or not camera-app runs, and logs each change.

On the bench, in still air at about 18 °C, 4K recording at 30 fps took the SoC
from 54 °C to 75 °C in ten minutes; with a fan blowing on the pod it cooled
quickly. The heat came with recording 4K rather than encoding it: the helper
encodes 4K at all times, and with 1080p recording the SoC stayed near 33 °C.
So 4K now records half the frames at half the bit rate (above), which halves
what is written to the card. A temperature test is meaningful only with the
airflow of flight, a fan on the bench, or the cooling kit.

The capture helper stops video at 80 °C, XFRobot's own limit, and a new one
will not start at 75 °C or more: camera-app then keeps the gimbal and MAVLink
running and restarts video once the SoC is below 65 °C, rather than exiting.
The same holds when camera-app starts that hot: it comes up without video,
refuses to record, and starts video below 65 °C; an automatic recording at
start-up (`autorecord = true`) starts with the video. The Z1-Mini keeps 75, 70
and 60 °C.

## Flight controller

Connect one link, Ethernet or UART2, and set `MNT1_TYPE` 6 and `CAM1_TYPE` 6.

- Ethernet (`ETH`, 4-pin JST SH 1.0 mm): 1 Tx+, 2 Tx-, 3 Rx+, 4 Rx-. Pair the
  camera's Tx with the flight controller's Rx. MAVLink is TCP/UDP 16001 at
  192.168.144.108; the ArduPilot `NET_` settings are in `camera_app/README.md`.
- UART2 (3-pin JST SH 1.0 mm): 1 GND, 2 RX, 3 TX, at 3.3 V. Connect the camera's
  RX to the flight controller's TX, TX to RX and GND to GND, and set that
  port's `SERIALx_PROTOCOL` 2 and `SERIALx_BAUD` 115. UART1 is the gimbal
  controller's firmware port; it carries no MAVLink.

UART2 is not a Linux serial port: the gimbal controller relays it on
`/dev/ttyS4` at 921600, in the frames described in
`camera_app/src/backends/z1mini/z2_uart2.h`. As the stock application does,
camera-app always serves MAVLink on it, sending no faster than UART2's 115200
baud. `CAMERA_APP_UART2_LINK` selects another device, or `none`. While data
flows, the camera log reports `Z2-Mini UART2:` totals each minute.

## Differences from the Z1-Mini

- Pitch and yaw use XFRobot's Z2-Mini settings (`gcu_config.json`): 110
  degrees down to 100 up, and 145 degrees each way. Mounted upside down (the
  camera's orientation set to inverted), pitch runs from 100 down to 110 up,
  as XFRobot's software mirrors it, so the camera looks straight down either
  way. GIMBAL_DEVICE_INFORMATION reports the mounting's range, from which
  ArduPilot takes its `MNT1_PITCH_MIN` and `MNT1_PITCH_MAX` defaults. The
  gimbal reports an upside-down mount itself; the camera log shows it
  (`Z2-Mini gimbal: reports it is mounted ...`).
- Packages are `Z2Mini_AP_*.gcu` with manifest target `xfrobot-z2mini`. Each
  camera's web updater refuses the other's packages.
- The web server is `z2mini-web` and runtime files use `z2mini` names, such
  as `/tmp/z2mini-service.log`. Settings are kept in `/opt/ap_cameragimbal`.

## Camera platform

| XFRobot package | Sensor settings | This overlay |
| --- | --- | --- |
| `z2mini.gcu` | `imx415_mini212_pip.json` | supported |
| `z2minid2.gcu` | `imx415_mini212_pip.json`, other tuning | expected to work |
| `z2minib.gcu` | `sc200ai_mini212.json` | not supported: SC200AI 1080p sensor |

- XFRobot's `/etc/init.d/rcS` switches the internal USB port to host mode,
  where the thermal core appears as `04b4:f7f7`. It then runs
  `post_action.sh` from the microSD card, or else `/opt/post_action.sh`, and
  finally `/opt/bin/gcu/ipc/run.sh`.
- XFRobot's root filesystem sets 192.168.144.108 at boot
  (`/etc/init.d/S40network`). XFRobot's `run.sh` then sets the address in
  `/opt/bin/gcu/ip_info`, which keeps an address changed in XFRobot's
  software. The overlay's `run.sh` does not, so installation copies `ip_info`
  to `/opt/post_action.sh`.
- The flash is a 256 MiB SPI NAND with UBI volumes for the root filesystem,
  `/soc` and `/opt`. The overlay changes only `/opt/bin` and
  `/opt/ap_cameragimbal`.
- `packaging/z2mini/post_action.sh` is a microSD recovery script. It sets
  192.168.144.108 and, with `z2mini-stock-optbin.tar` and its SHA-256
  (`z2mini-stock-optbin.tar.sha256`) beside it on the card, restores that
  backup into `/opt/bin`, then renames itself. It first checks the SHA-256 and
  reads the whole archive: one damaged, cut short, without a matching SHA-256
  or without XFRobot's `gcu/ipc/main` leaves `/opt/bin` as it is, and the
  script stays to run again at the next boot. rcS finds it only on a card's
  first partition: the overlay's mount of a card without a partition table
  starts after it.

## Thermal core probe

`tools/z2mini_thermal_dump.c` reads raw frames from the thermal core over
usbfs, for thermal support work. Build it with
`make -f tools/dev.mk z2mini-thermal-dump`, point the camera at an object of
known temperature, and run it on the camera:

```sh
ssh root@192.168.144.108 "cat > /tmp/z2mini-thermal-dump && chmod 755 /tmp/z2mini-thermal-dump" < build/z2mini/thermal-dump
ssh root@192.168.144.108 "killall main; sleep 2; mkdir -p /tmp/thermal && /tmp/z2mini-thermal-dump -n 5 -o /tmp/thermal" > thermal.txt 2>&1
ssh root@192.168.144.108 "cd /tmp && tar -cf - thermal" > thermal.tar
```

Each frame gives `thermal-N.raw`, the whole 512x193-word transfer;
`thermal-N-image.pgm`, the core's own 256x192 8-bit picture (the odd bytes of
the right half); and `thermal-N-left.pgm`, the raw detector counts as 16-bit
words. On stock firmware `killall main` frees the core; reboot afterwards.
Under the overlay the capture helper holds it, so stop the camera app first.

## Build

```sh
make release RELEASE_TARGETS=Z2-Mini \
    Z1MINI_CROSS_COMPILE=/path/to/arm-none-linux-gnueabihf- \
    Z1MINI_AX_SDK_INCLUDE=/path/to/axpi_bsp_sdk/msp/out/include
```

`make z2mini` builds the package under `build/` with the Z1-Mini toolchain and
AX620A BSP headers. Only the native-capture package exists for this target;
the retained-ISP development package depends on Z1-Mini vendor files.

## Operation

- Web UI: `http://CAMERA/`, initial login **admin / ardupilot**.
- MAVLink: TCP/UDP 16001, and UART2 at 115200 8N1. System ID 0 selects a
  flight controller automatically.
- XFRobot: TCP 2332 and UDP 2337, with replies on UDP 2338.
- RTSP: `rtsp://CAMERA:8554/video1` (RGB) and `/video2` (thermal).
