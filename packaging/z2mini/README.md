# XFRobot Z2-Mini application overlay

The Z2-Mini is the Z1-Mini platform with a 256x192 thermal camera added: the
same AX620A processor, IMX415 4K sensor and internal gimbal MCU link on
`/dev/ttyS3`. XFRobot's own packages for the two cameras ship the same camera
and gimbal programs and differ only in configuration. This target therefore
builds the Z1-Mini backend (`camera_app/src/backends/z1mini`) with its own
target header, `include/apcam/target_z2mini.h`, and the same overlay layout and
installation procedure as the Z1-Mini (see `packaging/z1mini/README.md`).

## Status

- Gimbal control, MAVLink, XFRobot control, 1080p live video and 1080p or 4K
  recording work as on the Z1-Mini.
- The thermal camera is not supported yet. It is a USB device inside the
  camera (ID 04b4:f7f7); this release leaves it idle and offers one RGB lens.
- This target has not yet been verified on Z2-Mini hardware. Check both
  mounting orientations, gimbal limits, video and recording on the bench
  before flying.

## Differences from the Z1-Mini

- Yaw is limited to 145 degrees either way, as in XFRobot's Z2-Mini
  configuration (the Z1-Mini allows 155). Pitch uses the Z1-Mini range of 90
  degrees down to 30 degrees up, inside the Z2-Mini's 110 degrees down.
- Packages are named `Z2Mini_AP_*.gcu` and their manifest target is
  `xfrobot-z2mini`. The Z2-Mini web updater refuses Z1-Mini packages and the
  Z1-Mini updater refuses Z2-Mini packages.
- The web server is `z2mini-web` and runtime files use `z2mini` names, for
  example `/tmp/z2mini-service.log`. Settings are kept in
  `/opt/ap_cameragimbal`, as on the Z1-Mini.

## Build

```sh
make release RELEASE_TARGETS=Z2-Mini \
    Z1MINI_CROSS_COMPILE=/path/to/arm-none-linux-gnueabihf- \
    Z1MINI_AX_SDK_INCLUDE=/path/to/axpi_bsp_sdk/msp/out/include
```

`make z2mini` builds the package under `build/`. It uses the Z1-Mini toolchain
and AX620A BSP headers. Only the native-capture package exists for this
target; the retained-ISP development package depends on Z1-Mini vendor files.

## Installation and recovery

Install and update as on the Z1-Mini: use the XFRobot `.gcu` updater for the
first installation, then the AP web UI's **Status** page. To restore the vendor
application, reinstall XFRobot's `z2mini.gcu` with the XFRobot updater.

## Operation

- Web UI: `http://CAMERA/`, initial login **admin / ardupilot**.
- MAVLink: TCP/UDP 16001. System ID 0 selects a flight controller automatically.
- XFRobot: TCP 2332 and UDP 2337, with replies on UDP 2338.
- RTSP: `rtsp://CAMERA:8554/video1` and `/video2`.
