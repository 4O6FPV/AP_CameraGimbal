# AP_CameraGimbal {version} — XFRobot Z2-Mini

Firmware: **{filename}**. Source revision: `{revision}`.
`BUILD_INFO.json` records whether the build includes uncommitted changes.

This is the native AX620A application overlay, the Z1-Mini application built
for the Z2-Mini: **1080p live video** and a separate **selectable 1080p or 4K
recording** path from the RGB camera. The thermal camera is not supported yet
and stays idle. The overlay retains the installed XFRobot kernel, root
filesystem, AX libraries and calibration. It is not an SD bootloader image.

This target has not yet been verified on Z2-Mini hardware. Check both mounting
orientations, gimbal limits, video and recording on the bench before flying.

## First installation and updates

1. Keep the original XFRobot firmware package available for recovery (the
   XFRobot GCU upgrade tool includes `z2mini.gcu`). Verify this package's
   SHA-256 against `SHA256SUMS`.
2. For a first installation use the XFRobot firmware update tool's `.gcu`
   upload procedure to transfer **{filename}**, then reboot. Keep power
   connected throughout the update. The updater replaces the whole
   `/opt/bin/gcu` directory, removing the vendor camera programs; the package
   includes the boot hook the camera runs. On a camera already running the AP
   application, upload **{filename}** with **Upgrade Firmware…** on the web
   **Status** page instead; the camera verifies and installs it, then reboots.
   The Z2-Mini web updater accepts only Z2-Mini packages.
3. After reboot, open the camera's existing Ethernet IP address in a browser
   on port **80**. Log in as **admin / ardupilot** on a new installation.
4. Check the version/hash on **Status**, then check **Live**. Insert a microSD
   card for recordings. New installations default to 1080p recording, with 4K
   available in Parameters.

If the web interface files are missing, open the camera's main URL. Its
built-in firmware recovery page lets you log in with the existing password and
upload the complete `.gcu` package.

When using the vendor updater on a running AP installation, stop the AP
service first so it does not replace running executables. Existing parameters
and web credentials in `/opt/ap_cameragimbal` survive both update methods.

Copying this `.gcu` to a microSD card does not install it.

Fresh configurations use MAVLink TCP/UDP **16001**; XFRobot control uses TCP **2332**, UDP **2337**
with replies on **2338**. RTSP streams use port **8554**, paths `/video1` and
`/video2`. Yaw is limited to **145 degrees** either way, as in XFRobot's Z2-Mini
configuration. AP startup failure leaves its web UI available for logs and
recovery. Reinstall the original vendor `z2mini.gcu` to restore the vendor
application.
