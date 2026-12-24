# AP_CameraGimbal {version} — XFRobot Z2-Mini

Firmware: **{filename}**. Source revision: `{revision}`.
`BUILD_INFO.json` records whether the build includes uncommitted changes.

This is the Z1-Mini application built for the Z2-Mini: **1080p live video**
and separate **1080p or 4K recording** from the RGB camera, **thermal video**
on `/video2` (black and white, no temperatures), and **photos** from both
cameras. The overlay keeps XFRobot's kernel, root filesystem, AX libraries and
calibration. 4K records at 15 fps and 12 Mbit/s, to keep the camera cool.
Thermal video, 1080p and 4K recording, photos, digital zoom and a flight
controller on UART2 are verified on Z2-Mini hardware; a flight controller on
Ethernet is not yet. Complete the checks in step 4 before flying.

## Before you start

- Give the PC's Ethernet adapter the address 192.168.144.50, mask
  255.255.255.0. The camera answers at 192.168.144.108; SSH login `root`,
  password `123456`.
- On Windows run the commands in Command Prompt. Windows PowerShell 5.1
  corrupts binary data redirected with `>`.
- Check the camera build. The output must name `imx415_mini212_pip.json`; the
  SC200AI build (`sc200ai_mini212.json`, XFRobot's `z2minib.gcu`) is not
  supported.

  ```sh
  ssh root@192.168.144.108 "head -n 4 /opt/bin/gcu/gcu_config.json"
  ```

- Keep XFRobot's GCU upgrade tool: its `firmware/z2mini.gcu` is the factory
  package.

## 1. Back up the camera

XFRobot's updater and this installation both delete everything in
`/opt/bin`. Copy it to the PC first:

```sh
ssh root@192.168.144.108 "cd / && tar -cf /tmp/optbin.tar opt/bin && sha256sum /tmp/optbin.tar"
ssh root@192.168.144.108 "cat /tmp/optbin.tar" > z2mini-stock-optbin.tar
ssh root@192.168.144.108 "sha256sum /tmp/optbin.tar" > z2mini-stock-optbin.tar.sha256
ssh root@192.168.144.108 "rm /tmp/optbin.tar"
```

The local copy's SHA-256 (`sha256sum`, or `certutil -hashfile FILE SHA256` on
Windows) must match the camera's. The third command saves the camera's beside
the backup, as `z2mini-stock-optbin.tar.sha256`, for the microSD recovery.
Keep the two files together. For reference, also keep `/etc`, `/opt` and an
image of the whole flash, which must be 268,435,456 bytes:

```sh
ssh root@192.168.144.108 "cd / && tar -cf - etc opt" > z2mini-stock-etc-opt.tar
ssh root@192.168.144.108 "killall main gb_control >/dev/null 2>&1; sync; cat /dev/mtd0" > z2mini-flash-full.bin
ssh root@192.168.144.108 "reboot"
```

## 2. Keep the network address

XFRobot's startup sets the address with `/opt/bin/gcu/ip_info`, which the
overlay replaces. Copy it to `/opt/post_action.sh`, which XFRobot's startup
script runs at every boot. The output must show the `ifconfig` and `route`
lines.

```sh
ssh root@192.168.144.108 "cp /opt/bin/gcu/ip_info /opt/post_action.sh && chmod 755 /opt/post_action.sh && cat /opt/post_action.sh"
```

## 3. Install

Upload **{filename}** and compare its SHA-256 with `SHA256SUMS`:

```sh
ssh root@192.168.144.108 "cat > /tmp/z2mini.gcu" < {filename}
ssh root@192.168.144.108 "sha256sum /tmp/z2mini.gcu"
```

Install it. Like XFRobot's updater, this stops the camera programs, empties
`/opt/bin`, unpacks the package and reboots. It deletes nothing unless
`/opt/post_action.sh` exists. Keep power connected until the camera restarts.

```sh
ssh root@192.168.144.108 "killall main flow_app gb_control mediamtx; sleep 2; test -x /opt/post_action.sh && cd /opt/bin && rm -rf ./* && unzip -o /tmp/z2mini.gcu -d /opt/bin/ && chmod -R 777 /opt/bin/gcu && sync && reboot"
```

## 4. Check

After two minutes open `http://192.168.144.108/` and log in as
**admin / ardupilot**. Then check:

1. **Status** shows {version} and `{short_revision}`.
2. **Live** shows the RGB camera as `video1` and the thermal camera as
   `video2`; `rtsp://192.168.144.108:8554/video1` and `/video2` play.
3. **Centre** works, yaw stops at 145 degrees each way and pitch reaches 110
   degrees down and 100 up; mounted upside down, 100 down and 110 up. Either
   way the camera looks straight down.
4. With a microSD card in, recordings at 1080p and at 4K, 15 fps
   (**Parameters**), play, **Capture photo** on **Photos** saves a 4K JPEG and
   a thermal JPEG, and **Start recording** there turns red, reads **Stop
   recording** and counts the time, which **Live** shows too, on the picture.
   After a photo, **Live** keeps playing and the gimbal keeps moving.
5. On **Live**, with **Enable manual gimbal control** unticked or ticked, the
   **Zoom** slider zooms the RGB picture up to 8x and back, as does a ground
   station's zoom (`MAV_CMD_SET_CAMERA_ZOOM`), and the slider follows it; a 4K
   photo taken while zoomed shows the whole picture. **Capture photo** on
   **Live** saves both photos and the gimbal stays where it was aimed.
6. With **Recording camera** (**Parameters**) at **Both cameras**, a
   recording saves two files with one name, the thermal one (640x480)
   ending `_I`; at **Thermal camera**, the thermal file alone.
7. After a power cycle, logging in sets the camera's clock: **Status** shows
   the right time without **Sync**, and **Time set by** shows **Your
   browser**. Power cycle the camera again before each of the next two, as a
   clock already set changes only for a time more than 2 s off: with Mission
   Planner connected to the flight controller and no login yet, **Actions**,
   `System_Time`, **Do Action** sets it (**A ground station**); with a GPS
   fix, the flight controller does (**The flight controller**). A recording
   that started by itself before then is renamed to the date and time it
   started.
8. Inverted mounting (**Parameters**, then restart the camera app) gives
   upright video and correct pan and tilt.
9. A flight controller moves the gimbal, connected by Ethernet (MAVLink on
   port 16001, as in `camera_app/README.md`) or by UART2 (MAVLink 2 at 115200:
   `SERIALx_PROTOCOL` 2, `SERIALx_BAUD` 115), with `MNT1_TYPE` 6 and
   `CAM1_TYPE` 6. With **Enable manual gimbal control** ticked on **Live**,
   a flight controller move or **Point Camera Here** turns the gimbal, and
   the box unticks with a message saying the flight controller has control.
10. The pod has no fan inside: 4K recording needs airflow, as in flight, from
    a fan on the bench, or XFRobot's cooling kit (sold separately, with its own
    10-26.4 V supply). With airflow, after 15 minutes of 4K recording the SoC
    temperature on **Status** stays below 75 °C. Video stops at 80 °C and
    restarts by itself below 65 °C, while gimbal control and MAVLink carry on.
11. After a power cycle the camera answers at the same address with the same
    settings.

## Updates

Upload newer `Z2Mini_AP_*.gcu` packages with **Status → Upgrade Firmware…**.
The camera checks the package, installs it and reboots. Settings and web
credentials in `/opt/ap_cameragimbal` are kept. The Z2-Mini updater accepts
only Z2-Mini packages.

## Recovery

- **Web pages missing:** the camera's main URL shows a recovery page. Log in
  with the existing password and upload the complete `.gcu` package.
- **Back to your stock software** from the step 1 backup, in one command: its
  second `ssh`, which cleans up and reboots, runs only if the first restored
  the whole backup. If the copy is cut off, the settings and the address
  script stay and the camera does not reboot: run the command again.

  ```sh
  ssh root@192.168.144.108 "xargs kill < /tmp/z2mini-service.pid 2>/dev/null; sleep 3; killall camera-app z2mini-web ax-capture main gb_control 2>/dev/null; cd /opt/bin && rm -rf ./* && cd / && tar -xf - && sync && echo restored" < z2mini-stock-optbin.tar && ssh root@192.168.144.108 "ls -l /opt/bin/gcu/ip_info /opt/bin/gcu/ipc/main && rm -rf /opt/ap_cameragimbal /opt/post_action.sh && sync && reboot"
  ```

- **XFRobot's factory package**, if the backup is lost. This resets XFRobot's
  settings and the address to 192.168.144.108. The SHA-256 of V6.7's
  `z2mini.gcu` is
  `07ee328db1c39954e863211df838191bce58549fd7449c7d1703d45b690f79e8`.

  ```sh
  ssh root@192.168.144.108 "cat > /tmp/z2mini.gcu" < z2mini.gcu
  ssh root@192.168.144.108 "sha256sum /tmp/z2mini.gcu"
  ssh root@192.168.144.108 "xargs kill < /tmp/z2mini-service.pid 2>/dev/null; sleep 3; killall camera-app z2mini-web ax-capture main gb_control 2>/dev/null; cd /opt/bin && rm -rf ./* && unzip -o /tmp/z2mini.gcu -d /opt/bin/ && chmod -R 777 /opt/bin/gcu && rm -rf /opt/ap_cameragimbal /opt/post_action.sh && sync && reboot"
  ```

- **No network:** copy `packaging/z2mini/post_action.sh` from the source,
  unedited, to the top folder of the camera's microSD card, with
  `z2mini-stock-optbin.tar` and `z2mini-stock-optbin.tar.sha256` beside it to
  restore that backup. A backup saved without the `.sha256` file needs one:
  once the backup's SHA-256 matches the camera's from step 1, run
  `certutil -hashfile z2mini-stock-optbin.tar SHA256 > z2mini-stock-optbin.tar.sha256`
  on Windows, or `sha256sum z2mini-stock-optbin.tar > z2mini-stock-optbin.tar.sha256`.
  The card needs a partition table, with FAT32 or exFAT in its first
  partition, as cards come: XFRobot's system mounts only a first partition,
  and the camera software's own mount of a card without one starts after the
  script. Power on with the card in and wait three minutes. The script sets
  192.168.144.108, restores the backup if present, writes `recovery-log.txt`
  on the card and renames itself `post_action.done`. A backup cut short or
  damaged in copying, or without a matching SHA-256, is not used: `/opt/bin`
  stays as it was, the log says `BACKUP NOT USED`, and the script runs again
  at the next boot.

## Ports

MAVLink TCP/UDP **16001**, and MAVLink 2 on the **UART2** connector (pin 1
GND, 2 RX, 3 TX, 3.3 V) at **115200** 8N1; XFRobot TCP **2332** and UDP
**2337**, with replies on **2338**; RTSP port **8554**, paths `/video1` (RGB)
and `/video2` (thermal). AP startup failure leaves the web UI available for
logs and recovery.
