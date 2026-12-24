#ifndef APCAM_TARGET_Z2MINI_H
#define APCAM_TARGET_Z2MINI_H

/* Target properties shared by firmware, web UI and generated SITL data.
 * The Z2-Mini is the Z1-Mini platform (AX620A, IMX415, internal gimbal MCU on
 * ttyS3) plus a 256x192 USB thermal core. The vendor packages for both cameras
 * ship the same camera and gimbal programs; only their configuration differs.
 * Lens 2 is the thermal core, as video only (no calibrated temperatures): the
 * native capture helper scales the core's own 8-bit picture to the thermal
 * stream size and encodes it as /video2. MAVLink runs on Ethernet and on the
 * UART2 connector.
 * FOV calibration retains the vendor gcu_config values; see README. */
#define APCAM_NAME "z2mini"
#define APCAM_PRODUCT_NAME "Z2-Mini"
#define APCAM_MODEL_NAME "XFRobot Z2-Mini"
#define APCAM_MANUFACTURER "XFRobot"
#define APCAM_NUM_LENSES 2
#define APCAM_NUM_STREAMS 2
#define APCAM_STREAM1_LENS_MASK 1
#define APCAM_STREAM2_LENS_MASK 2
/* JPEG photos of a 4K frame and of the thermal picture, from the native
 * capture helper's hardware JPEG encoder. */
#define APCAM_HAVE_PHOTO 1
/* Camera and gimbal information carry the release version (ArduPilot prints
 * it at start-up), and are not repeated to Mission Planner every ~38 s. */
#define APCAM_MAVLINK_BUILD_VERSION 1
#define APCAM_MAVLINK_QUIET_REPEATS 1
/* Video stops at 80 C, XFRobot's own limit (its firmware drops to 5 fps above
 * 80 C and recovers below 75 C); a helper will not start at 75 C or more, and
 * after a stop that hot video restarts below 65 C. */
#define APCAM_SOC_STOP_MC 80000
#define APCAM_SOC_START_MAX_MC 75000
#define APCAM_SOC_RESUME_MC 65000
/* Its ISP library's AE status has one more word than the public headers
 * before the shutter: the shutter and setpoint lie 4 bytes later. */
#define APCAM_AE_STATUS_SHUTTER_SHIFT 4
/* The tone mapper adapts over 5-10 s: started with the sensor, it learns the
 * nearly black first frames and the picture starts milky for 40-50 s. It is
 * held off until exposure settles, and restarted after large changes. */
#define APCAM_TONE_SETTLE 1
/* The flight controller's gimbal commands end manual control in the browser,
 * once they move the gimbal; it holds while the flight controller only holds
 * its target. */
#define APCAM_MAVLINK_ENDS_MANUAL 1
/* Its zoom is digital (below): the Live page zooms with or without manual
 * gimbal control, while the flight controller aims. */
#define APCAM_ZOOM_WITHOUT_MANUAL 1
/* Photos: both cameras, the thermal one alone, or the RGB one alone. */
#define APCAM_HAVE_PHOTO_SCOPE_RGB 1
/* Its pages and settings call its colour camera RGB; so do its MAVLink streams. */
#define APCAM_RGB_STREAM_NAME "RGB"
/* Digital zoom to 8x on the live 1080p stream: the middle of the 4K picture,
 * scaled by the IVPS engine. Up to 2x it loses no detail. 4K recordings and
 * photos keep the whole picture. */
#define APCAM_HAVE_ZOOM 1
#define APCAM_ZOOM_LIVE_ONLY 1
#define APCAM_NUM_RECORDING_CHANNELS 1
#define APCAM_VENDOR_PROTOCOL APCAM_PROTOCOL_XFROBOT
#define APCAM_HAVE_THERMAL 0
/* Thermal video without module controls, raw data or temperatures. */
#define APCAM_HAVE_THERMAL_VIDEO 1
/* Recordings keep the RGB camera, the thermal camera or both (REC_CAMERA). */
#define APCAM_HAVE_RECORDING_CAMERA 1
/* Its clock chip has no battery: the time is kept over a restart but lost at
 * power-off, so it comes from the flight controller, a ground station or the
 * browser, and files saved before it arrived are re-dated. */
#define APCAM_HAVE_CLOCK_SOURCES 1
#define APCAM_HAVE_DATED_FILES 1
#define APCAM_HAVE_THERMAL_PALETTE 0
#define APCAM_STREAM2_THERMAL 1
#define APCAM_STREAM2_THERMAL_KBPS 1500
#define APCAM_HAVE_LIDAR 0
#define APCAM_ZOOM_NATIVE_RATE 0
#define APCAM_ZOOM_CONTROL_MAX APCAM_ZOOM_MAX
#define APCAM_WEB_CONTROL_MAVLINK 1
#define APCAM_HAVE_OVERLAY_RECORDING_SELECT 0
#define APCAM_HAVE_GIMBAL_RATES 0
#define APCAM_SUPPRESS_DUPLICATE_ANGLES 0
#define APCAM_WEB_CENTER_COMMAND 3
#define APCAM_HAVE_OPTICAL_ZOOM 0
#define APCAM_HAVE_FOCUS 0
#define APCAM_HAVE_IMAGE_CONTROLS 0
#define APCAM_HAVE_EXTERNAL_UART 0
/* UART2 (GND, RX, TX) carries MAVLink at 115200 8N1 through the gimbal
 * controller, which relays it to Linux on /dev/ttyS4 at 921600. */
#define APCAM_HAVE_XFROBOT_UART2 1
#define APCAM_HAVE_SSH_KEYS 0
#define APCAM_HAVE_SOC_TEMPERATURE 1
/* Image tracking frames can feed optical flow. */
#define APCAM_HAVE_FLOW_FRAMES 1
#ifndef SOC_TEMPERATURE_PATH
#define SOC_TEMPERATURE_PATH "/sys/class/thermal/thermal_zone0/temp"
#endif
#define APCAM_VENDOR_PORT 2337
#define APCAM_VENDOR_TCP_PORT 2332
#define APCAM_VENDOR_REPLY_PORT 2338
#define APCAM_WEB_PORT 8080
#define APCAM_LENS1_TYPE APCAM_LENS_TYPE_RGB
#define APCAM_LENS1_NAME "RGB"
#define APCAM_LENS1_FOV_H 54.7f
#define APCAM_LENS1_FOV_H_TELE 0.0f
#define APCAM_LENS1_FOV_MODEL APCAM_FOV_FOCAL_LENGTH
#define APCAM_LENS1_OPTICAL_ZOOM_MAX 1
#define APCAM_LENS1_WIDTH 3840
#define APCAM_LENS1_HEIGHT 2160
/* 256x192 thermal core; the vendor gcu_config gives IrFovh 17.5, IrFovv 13.2. */
#define APCAM_LENS2_TYPE APCAM_LENS_TYPE_THERMAL
#define APCAM_LENS2_NAME "Thermal"
#define APCAM_LENS2_FOV_H 17.5f
#define APCAM_LENS2_OPTICAL_ZOOM_MAX 1
#define APCAM_LENS2_WIDTH 256
#define APCAM_LENS2_HEIGHT 192
#define APCAM_ZOOM_MAX 8.0f
#define APCAM_FRAME_RATE 30
/* 4K recordings take every second sensor frame (15 fps) at half the Z1-Mini's
 * 24 Mbit/s: in still air, recording 4K at 30 fps heated the SoC past 70 C with
 * the fan running, while recording 1080p kept it near 33 C. */
#define APCAM_RECORDING_4K_FRAME_RATE 15
#define APCAM_RECORDING_4K_BITRATE_KBPS 12000
/* IMX415 mounting correction: sensor callback bits 0/1 mirror/flip.
 * Inverting the mount adds a 180-degree rotation to the normal correction. */
#define APCAM_SENSOR_MIRROR_FLIP_UPRIGHT 3
#define APCAM_SENSOR_MIRROR_FLIP_INVERTED 0
/* The core's 4:3 picture scaled 2.5 times. The core sends 50 frames a second;
 * the helper keeps every second one. */
#define APCAM_THERMAL_FRAME_RATE 25
#define APCAM_THERMAL_STREAM_WIDTH 640
#define APCAM_THERMAL_STREAM_HEIGHT 480
#define APCAM_MAIN_RESOLUTIONS 2
/* /video2 is the thermal camera's, always 640x480: no VIDEO_SUB_RES, as on the
 * C13. The backend still takes the default below. */
#define APCAM_SUB_RESOLUTIONS 0
#define APCAM_RECORDING_RESOLUTIONS 6
#define APCAM_STREAM_CODECS 1
#define APCAM_DEFAULT_MAIN_RESOLUTION 1
#define APCAM_DEFAULT_SUB_RESOLUTION 1
#define APCAM_DEFAULT_RECORDING_RESOLUTION APCAM_RES_1080P
#define APCAM_DEFAULT_SYSTEM_ID 0
#define APCAM_DEFAULT_POSITION_TARGETING 0
#define APCAM_DEFAULT_ORIENTATION 1
#define APCAM_DEFAULT_PHOTO_SCOPE 1
#define APCAM_DEFAULT_TIMEZONE "GMT"
/* vendor-compatible RTSP path aliases for /video1 and /video2 */
#define APCAM_DEFAULT_MAIN_ALIAS ""
#define APCAM_DEFAULT_SUB_ALIAS ""
/* XFRobot's gcu_config.json allows 110 degrees down and 100 up, and yaw 145
 * degrees each way (Z1-Mini: 155). The gimbal reports an upside-down mount
 * itself (bit 0 of feedback byte 4), and XFRobot's gb_control then mirrors the
 * pitch range to 100 down and 110 up; camera-app does when its orientation is
 * set to inverted. */
#define APCAM_GIMBAL_PITCH_MIN -110.0f
#define APCAM_GIMBAL_PITCH_MAX 100.0f
#define APCAM_GIMBAL_PITCH_MIN_INVERTED -100.0f
#define APCAM_GIMBAL_PITCH_MAX_INVERTED 110.0f
#define APCAM_GIMBAL_YAW_CONTINUOUS 0
#define APCAM_GIMBAL_YAW_MIN -145.0f
#define APCAM_GIMBAL_YAW_MAX 145.0f
#define APCAM_GIMBAL_RATE_MAX 60.0f
#define APCAM_VENDOR_YAW_RATE_FULL_SCALE 60.0f
#define APCAM_VENDOR_PITCH_RATE_FULL_SCALE 60.0f
#define APCAM_GIMBAL_FEEDBACK_UPRIGHT_MATRIX {1, 0, 0, 0, 1, 0, 0, 0, 1}
#define APCAM_GIMBAL_FEEDBACK_UPRIGHT_OFFSET {0, 0, 0}
#define APCAM_GIMBAL_FEEDBACK_INVERTED_MATRIX {1, 0, 0, 0, 1, 0, 0, 0, 1}
#define APCAM_GIMBAL_FEEDBACK_INVERTED_OFFSET {0, 0, 0}
#define APCAM_GIMBAL_PRIVATE_FEEDBACK_UPRIGHT_MATRIX {1, 0, 0, 0, 1, 0, 0, 0, 1}
#define APCAM_GIMBAL_PRIVATE_FEEDBACK_UPRIGHT_OFFSET {0, 0, 0}
#define APCAM_GIMBAL_PRIVATE_FEEDBACK_INVERTED_MATRIX {1, 0, 0, 0, 1, 0, 0, 0, 1}
#define APCAM_GIMBAL_PRIVATE_FEEDBACK_INVERTED_OFFSET {0, 0, 0}
#define APCAM_GIMBAL_ANGLE_COMMAND_UPRIGHT_MATRIX {1, 0, 0, 0, 1, 0, 0, 0, 1}
#define APCAM_GIMBAL_ANGLE_COMMAND_UPRIGHT_OFFSET {0, 0, 0}
#define APCAM_GIMBAL_ANGLE_COMMAND_INVERTED_MATRIX {1, 0, 0, 0, 1, 0, 0, 0, 1}
#define APCAM_GIMBAL_ANGLE_COMMAND_INVERTED_OFFSET {0, 0, 0}
#define APCAM_GIMBAL_RATE_COMMAND_UPRIGHT_MATRIX {1, 0, 0, 0, 1, 0, 0, 0, 1}
#define APCAM_GIMBAL_RATE_COMMAND_UPRIGHT_OFFSET {0, 0, 0}
#define APCAM_GIMBAL_RATE_COMMAND_INVERTED_MATRIX {1, 0, 0, 0, 1, 0, 0, 0, 1}
#define APCAM_GIMBAL_RATE_COMMAND_INVERTED_OFFSET {0, 0, 0}

/* Cloud upload, in the firmware builds only (they define APCAM_ENABLE_UPLOAD): the credentials and the
 * remembered-files list go with the other settings in /opt/ap_cameragimbal. The web updater only accepts the
 * files it knows, so the CA certificates are built into camera-app instead of installed. */
#ifdef APCAM_ENABLE_UPLOAD
#define APCAM_HAVE_UPLOAD 1
#define APCAM_UPLOAD_EMBED_CA 1
#define APCAM_UPLOAD_CA_FILE ""
#define APCAM_RCLONE_CONFIG "/opt/ap_cameragimbal/rclone.conf"
#endif

/* Platform paths are consumed only by the web service. */
#ifdef APCAM_WEB_BUILD
#define FIRMWARE_PREFIX "Z2Mini_AP_"
#define FIRMWARE_SUFFIX ".gcu"
#ifndef GCU_ROOT
#define GCU_ROOT "/opt/bin/gcu"
#endif
#ifndef APP_SELECTION_DIR
#define APP_SELECTION_DIR "/opt/ap_cameragimbal"
#endif
#ifndef APP_REQUEST_PATH
#define APP_REQUEST_PATH "/tmp/camera-app.request"
#endif
#ifndef APP_REQUEST_LOCK_PATH
#define APP_REQUEST_LOCK_PATH "/tmp/camera-app.request.lock"
#endif
#ifndef APP_STARTED_PATH
#define APP_STARTED_PATH "/tmp/camera-app.started"
#endif
#ifndef SWITCH_LOCK_PATH
#define SWITCH_LOCK_PATH "/tmp/z2mini-web-switch.lock"
#endif
#define APP_STORAGE_PATH APP_DIR
#define SETTINGS_STORAGE_PATH APP_SELECTION_DIR
#ifndef APP_DIR
#define APP_DIR "/opt/bin/gcu/ap"
#endif
#ifndef MEDIA_ROOT
#define MEDIA_ROOT "/mnt/mmc"
#endif
#ifndef CAPTURE_ROOT
#define CAPTURE_ROOT MEDIA_ROOT "/DCIM/capture"
#endif
#ifndef REPLACEMENT_CONFIG_PATH
#define REPLACEMENT_CONFIG_PATH "/opt/ap_cameragimbal/camera.ini"
#endif
#ifndef REPLACEMENT_CONFIG_BACKUP_PATH
#define REPLACEMENT_CONFIG_BACKUP_PATH "/opt/ap_cameragimbal/camera.ini.web.bak"
#endif
#ifndef PASSWORD_PATH
#define PASSWORD_PATH "/opt/ap_cameragimbal/web.pass"
#endif
#ifndef USER_LOCK_PATH
#define USER_LOCK_PATH "/tmp/z2mini-web-users.lock"
#endif
#ifndef UPGRADE_LOCK_PATH
#define UPGRADE_LOCK_PATH "/tmp/z2mini-web-upgrade.lock"
#endif
#ifndef TIME_SYNC_TEST_PATH
#define TIME_SYNC_TEST_PATH "/tmp/z2mini-web-time-sync-test"
#endif
#ifndef RUNTIME_DIR
#define RUNTIME_DIR "/tmp"
#endif
#ifndef CAMERA_READY_PATH
#define CAMERA_READY_PATH "/tmp/camera-app.ready"
#endif
#ifndef SESSION_PATH
#define SESSION_PATH "/tmp/z2mini-web-sessions"
#endif
#ifndef REPLACEMENT_CAMERA_PATH
#define REPLACEMENT_CAMERA_PATH APP_DIR "/camera-app"
#endif
#ifndef WEB_PATH
#define WEB_PATH APP_DIR "/z2mini-web"
#endif
#ifndef REPLACEMENT_LOG_PATH
#define REPLACEMENT_LOG_PATH "/tmp/camera-app.log"
#endif
#ifndef REPLACEMENT_LOG_OLD_PATH
#define REPLACEMENT_LOG_OLD_PATH "/tmp/camera-app.log.1"
#endif
#endif

#endif
