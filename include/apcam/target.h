#ifndef APCAM_TARGET_H
#define APCAM_TARGET_H
#include "target_ids.h"
#ifndef APCAM_TARGET
#error "Set APCAM_TARGET in the build (for example APCAM_TARGET_MT11)"
#endif
#if APCAM_TARGET == APCAM_TARGET_MT11
#include "target_mt11.h"
#elif APCAM_TARGET == APCAM_TARGET_C13
#include "target_c13.h"
#elif APCAM_TARGET == APCAM_TARGET_ZT30
#include "target_zt30.h"
#elif APCAM_TARGET == APCAM_TARGET_A8
#include "target_a8.h"
#elif APCAM_TARGET == APCAM_TARGET_ZR10
#include "target_zr10.h"
#elif APCAM_TARGET == APCAM_TARGET_Z1_MINI
#include "target_z1mini.h"
#elif APCAM_TARGET == APCAM_TARGET_Z2_MINI
#include "target_z2mini.h"
#elif APCAM_TARGET == APCAM_TARGET_RPI_LIBCAM_CADDX
#include "target_rpi_libcam_caddx.h"
#elif APCAM_TARGET == APCAM_TARGET_C11
#include "target_c11.h"
#else
#error "Unsupported APCAM_TARGET"
#endif
/* XFRobot AX620A camera control units (Z1-Mini, Z2-Mini). They share the .gcu
 * overlay installer, native AX capture and the internal gimbal MCU link; use
 * this rather than comparing against one of them. */
#define APCAM_XFROBOT_GCU (APCAM_TARGET == APCAM_TARGET_Z1_MINI || APCAM_TARGET == APCAM_TARGET_Z2_MINI)
#ifndef SOC_TEMPERATURE_FORMAT
#define SOC_TEMPERATURE_FORMAT SocTemperatureFormat::Millidegrees
#endif
#define APCAM_HAVE_SIYI (APCAM_VENDOR_PROTOCOL == APCAM_PROTOCOL_SIYI)
#if APCAM_HAVE_SIYI && !defined(CAMERA_APP_ZT30_RAM)
#define APCAM_HAVE_PRIVATE_RATE 1
#else
#define APCAM_HAVE_PRIVATE_RATE 0
#endif
#define APCAM_HAVE_XFROBOT (APCAM_VENDOR_PROTOCOL == APCAM_PROTOCOL_XFROBOT)
// MT11 forwards vehicle attitude to its gimbal, so the mount offset matters.
#define APCAM_HAVE_MOUNT_CALIBRATION (APCAM_TARGET == APCAM_TARGET_MT11)
#ifndef APCAM_HAVE_SITL
#define APCAM_HAVE_SITL 1
#endif
/* Targets whose gimbal link is optional set this to 1: without a gimbal
 * the camera advertises no gimbal component (ca_backend_has_gimbal()). */
#ifndef APCAM_GIMBAL_OPTIONAL
#define APCAM_GIMBAL_OPTIONAL 0
#endif
/* Targets with selectable photo sizes (needing a sensor mode switch) set this
 * to 1 and define APCAM_PHOTO_{BINNED,FULL}_{WIDTH,HEIGHT,NAME}. */
#ifndef APCAM_HAVE_PHOTO_RESOLUTION
#define APCAM_HAVE_PHOTO_RESOLUTION 0
#endif
/* Targets with a selectable recording resolution (REC_RESOLUTION, offered on the
 * web page). Targets that record the stream they serve set this to 0 and record
 * at the main stream's resolution. */
#ifndef APCAM_HAVE_RECORDING_RESOLUTION
#define APCAM_HAVE_RECORDING_RESOLUTION 1
#endif
#ifndef APCAM_HAVE_EXPOSURE_CONTROLS
#define APCAM_HAVE_EXPOSURE_CONTROLS 1
#endif
#ifndef APCAM_HAVE_SUB_BITRATE
#define APCAM_HAVE_SUB_BITRATE 0
#endif
/* Main stream encoder settings. A target opts in to each separately:
 *   APCAM_HAVE_VIDEO_BITRATE     VIDEO_MAIN_KBPS    ([stream.main] bitrate_kbps)
 *   APCAM_HAVE_VIDEO_FRAME_RATE  VIDEO_MAIN_FPS     ([stream.main] frame_rate)
 * The settings are in struct ca_config as main_bitrate_kbps and main_frame_rate.
 * To adopt one, define its flag, then have the backend read the value where it
 * opens its encoder instead of a fixed rate (the Pi backend does this in
 * rpi_libcam/media.cpp). Both are saved in the ini and applied after a restart,
 * except that a backend can apply a new bitrate while running by acting on it in
 * apply_image(); also add VIDEO_MAIN_KBPS to camera_definition.cpp so ground
 * stations see it as a live setting. A target with a separate sub stream adds the
 * same pair for it. The defaults are APCAM_DEFAULT_MAIN_BITRATE_KBPS and
 * APCAM_FRAME_RATE, which is also the highest frame rate offered.
 * A backend with its own bitrate rule (for example by resolution) can define
 * APCAM_MAIN_BITRATE_MIN_KBPS and APCAM_DEFAULT_MAIN_BITRATE_KBPS as 0, meaning
 * automatic: it then applies its rule when the setting is 0. */
#ifndef APCAM_HAVE_VIDEO_BITRATE
#define APCAM_HAVE_VIDEO_BITRATE 0
#endif
#ifndef APCAM_HAVE_VIDEO_FRAME_RATE
#define APCAM_HAVE_VIDEO_FRAME_RATE 0
#endif
#ifndef APCAM_DEFAULT_MAIN_BITRATE_KBPS
#define APCAM_DEFAULT_MAIN_BITRATE_KBPS 4096
#endif
#ifndef APCAM_MAIN_BITRATE_MIN_KBPS
#define APCAM_MAIN_BITRATE_MIN_KBPS 1000
#endif
#ifndef APCAM_MAIN_BITRATE_MAX_KBPS
#define APCAM_MAIN_BITRATE_MAX_KBPS 20000
#endif
#ifndef APCAM_MAIN_FPS_MIN
#define APCAM_MAIN_FPS_MIN 5
#endif
/* Targets on a host OS which owns networking set this to 0. */
#ifndef APCAM_HAVE_VPN
#define APCAM_HAVE_VPN 0
#endif

#ifndef APCAM_DEFAULT_NETWORK_INTERFACE
#define APCAM_DEFAULT_NETWORK_INTERFACE "eth0"
#endif
#ifndef APCAM_HAVE_NETWORK_CONFIG
#define APCAM_HAVE_NETWORK_CONFIG 1
#endif
/* Targets whose gimbal link can be set in the configuration (RPi only) set this to 1. */
#ifndef APCAM_HAVE_UART_DEVICE_OVERRIDE
#define APCAM_HAVE_UART_DEVICE_OVERRIDE 0
#endif
#ifndef APCAM_MEDIA_ROOT
#define APCAM_MEDIA_ROOT "/mnt"
#endif
/* Targets with flow or image tracking frames set APCAM_HAVE_FLOW_FRAMES to 1.
 * They may set APCAM_HAVE_OPTICAL_FLOW to 1; their simulators have it. */
#ifndef APCAM_HAVE_FLOW_FRAMES
#define APCAM_HAVE_FLOW_FRAMES 0
#endif
#ifndef APCAM_HAVE_OPTICAL_FLOW
#if APCAM_HAVE_FLOW_FRAMES && (defined(CAMERA_APP_SITL) || defined(MT11_WEB_SITL))
#define APCAM_HAVE_OPTICAL_FLOW 1
#else
#define APCAM_HAVE_OPTICAL_FLOW 0
#endif
#elif APCAM_HAVE_OPTICAL_FLOW && !APCAM_HAVE_FLOW_FRAMES
#error "This target has no frames for optical flow"
#endif
#ifndef APCAM_LOG_ROOT
#define APCAM_LOG_ROOT "/mnt/logs"
#endif
/* Keep the camera listener separate from sim_vehicle/MAVProxy GCS outputs. */
#define APCAM_DEFAULT_MAVLINK_PORT 16001
/* CADDX reports a commanded pose, unavailable until its first command. */
#ifndef APCAM_GIMBAL_FEEDBACK_IS_TARGET
#define APCAM_GIMBAL_FEEDBACK_IS_TARGET 0
#endif
#ifndef APCAM_TRACKING_RATE_I
#define APCAM_TRACKING_RATE_I 0.0f
#endif
#ifndef APCAM_TRACKING_MIN_PITCH_RATE
#define APCAM_TRACKING_MIN_PITCH_RATE 0.0f
#endif
#ifndef APCAM_TRACKING_MIN_YAW_RATE
#define APCAM_TRACKING_MIN_YAW_RATE 0.0f
#endif
#ifndef APCAM_PRIVATE_RATE_MIN_RATE
#define APCAM_PRIVATE_RATE_MIN_RATE 0.0f
#endif
#ifndef APCAM_SIM_OPTICAL_ZOOM_STEP
#define APCAM_SIM_OPTICAL_ZOOM_STEP 0.0f
#endif
#if defined(CAMERA_APP_ZT30_RAM)
#define APCAM_CAL_LENSES(X)
#define APCAM_HAVE_CALIBRATION 0
#else
#define APCAM_HAVE_CALIBRATION 1
#if APCAM_TARGET == APCAM_TARGET_MT11 || APCAM_TARGET == APCAM_TARGET_ZT30
#define APCAM_CAL_LENSES(X) X(W, wide, CA_CAL_WIDE) X(Z, zoom, CA_CAL_ZOOM) X(T, thermal, CA_CAL_THERMAL)
#elif APCAM_TARGET == APCAM_TARGET_ZR10
#define APCAM_CAL_LENSES(X) X(Z, zoom, CA_CAL_ZOOM)
#else
#define APCAM_CAL_LENSES(X) X(W, wide, CA_CAL_WIDE)
#endif
#endif

/* Some modules retain zoom independently from the selected RGB source. */
#ifndef APCAM_ZOOM_SELECTS_LENS
#define APCAM_ZOOM_SELECTS_LENS 1
#endif
#ifndef APCAM_DEFAULT_RGB_LENS
#define APCAM_DEFAULT_RGB_LENS 0
#endif
#ifndef APCAM_LENS1_DIGITAL_ZOOM_MAX
#define APCAM_LENS1_DIGITAL_ZOOM_MAX (!APCAM_HAVE_ZOOM || (APCAM_HAVE_OPTICAL_ZOOM && APCAM_NUM_LENSES == 1) ? 1.0f : APCAM_ZOOM_MAX)
#endif
#ifndef APCAM_LENS2_DIGITAL_ZOOM_MAX
#define APCAM_LENS2_DIGITAL_ZOOM_MAX 1.0f
#endif
#ifndef APCAM_LENS2_FOV_MODEL
#define APCAM_LENS2_FOV_MODEL APCAM_FOV_FOCAL_LENGTH
#endif
#ifndef APCAM_LENS2_FOV_H_TELE
#define APCAM_LENS2_FOV_H_TELE 0.0f
#endif
#ifndef APCAM_LENS3_DIGITAL_ZOOM_MAX
#define APCAM_LENS3_DIGITAL_ZOOM_MAX 1.0f
#endif
/* String forms for configuration defaults; numeric IDs remain stable. */
#define APCAM_RESOLUTION_NAME(value) ((value) == APCAM_RES_720P ? "1280x720" : \
    (value) == APCAM_RES_1080P ? "1920x1080" : (value) == APCAM_RES_1440P ? "2560x1440" : \
    (value) == APCAM_RES_540P ? "960x540" : (value) == APCAM_RES_480P ? "854x480" : \
    (value) == APCAM_RES_360P ? "640x360" : (value) == APCAM_RES_240P ? "426x240" : \
    (value) == APCAM_RES_180P ? "320x180" : "3840x2160")
#define APCAM_STRING_VALUE_(value) #value
#define APCAM_STRING_VALUE(value) APCAM_STRING_VALUE_(value)
/* A fixed thermal video stream need not expose module controls or calibrated
 * temperature data (for example the initial native ZT30 backend). */
/* Reports CAMERA_THERMAL_RANGE (minimum and maximum temperature). */
#ifndef APCAM_HAVE_THERMAL_RANGE
#define APCAM_HAVE_THERMAL_RANGE APCAM_HAVE_THERMAL
#endif
#ifndef APCAM_HAVE_RAW_THERMAL
#define APCAM_HAVE_RAW_THERMAL APCAM_HAVE_THERMAL
#endif
#ifndef APCAM_HAVE_THERMAL_PALETTE
#define APCAM_HAVE_THERMAL_PALETTE APCAM_HAVE_THERMAL
#endif
/* The thermal module has a selectable gain. */
#ifndef APCAM_HAVE_THERMAL_GAIN
#define APCAM_HAVE_THERMAL_GAIN 0
#endif
#ifndef APCAM_HAVE_THERMAL_VIDEO
#define APCAM_HAVE_THERMAL_VIDEO APCAM_HAVE_THERMAL
#endif
/* A setting picks the camera a recording keeps: RGB, thermal or both, each in
 * its own file (REC_CAMERA, recording.camera). Cameras that always record the
 * same lenses leave it out. */
#ifndef APCAM_HAVE_RECORDING_CAMERA
#define APCAM_HAVE_RECORDING_CAMERA 0
#endif
/* A camera without a clock battery: its clock comes from the flight
 * controller, from a ground station heard through it (MAVLink SYSTEM_TIME) or
 * from the browser at login, the flight controller's time wins when they
 * differ by more than 2 s, and the Status page says which set it. Otherwise
 * only the flight controller's time is taken, by a clock still unset. */
#ifndef APCAM_HAVE_CLOCK_SOURCES
#define APCAM_HAVE_CLOCK_SOURCES 0
#endif
/* Recordings are named by local date and time like photos, and the photos
 * and recordings of this start saved while the clock was unset take the
 * dates they should have had once it is set. */
#ifndef APCAM_HAVE_DATED_FILES
#define APCAM_HAVE_DATED_FILES 0
#endif
/* /video2 always carries the thermal lens: there is no thermal/main swap. */
#ifndef APCAM_STREAM2_THERMAL
#define APCAM_STREAM2_THERMAL 0
#endif
/* With a thermal second stream, its fixed H.264 bit rate in kbit/s, as its
 * encoder runs and MAVLink reports it; 0 for none. */
#ifndef APCAM_STREAM2_THERMAL_KBPS
#define APCAM_STREAM2_THERMAL_KBPS 0
#endif
/* The XFRobot gimbal controller relays the pod's UART2 connector over a framed
 * serial link (Z2-Mini /dev/ttyS4); camera-app serves MAVLink on it. */
#ifndef APCAM_HAVE_XFROBOT_UART2
#define APCAM_HAVE_XFROBOT_UART2 0
#endif
/* XFRobot AX620A native capture: the frame rate of the 4K stream, which is
 * recorded, as a whole fraction of the sensor's APCAM_FRAME_RATE, and its bit
 * rate. The 1080p live stream always runs at APCAM_FRAME_RATE. */
#ifndef APCAM_RECORDING_4K_FRAME_RATE
#define APCAM_RECORDING_4K_FRAME_RATE APCAM_FRAME_RATE
#endif
#ifndef APCAM_RECORDING_4K_BITRATE_KBPS
#define APCAM_RECORDING_4K_BITRATE_KBPS 24000
#endif
/* Targets that can upload photos and recordings to a cloud service set this to
 * 1, and the default locations of the credentials file (in rclone's format) and
 * of the PEM bundle of CA certificates the service must chain to. */
#ifndef APCAM_HAVE_UPLOAD
#define APCAM_HAVE_UPLOAD 0
#endif
/* 1 when the CA certificates are built into camera-app (no file to install; see tools/embed_ca.py). */
#ifndef APCAM_UPLOAD_EMBED_CA
#define APCAM_UPLOAD_EMBED_CA 0
#endif
#ifndef APCAM_UPLOAD_CA_FILE
#define APCAM_UPLOAD_CA_FILE ""
#endif
#ifndef APCAM_RCLONE_CONFIG
#define APCAM_RCLONE_CONFIG ""
#endif
/* The pitch range when the camera's orientation is set to inverted, for
 * gimbals that mirror their range when mounted upside down.
 * APCAM_GIMBAL_PITCH_MIN and _MAX are the range hanging down. */
#ifndef APCAM_GIMBAL_PITCH_MIN_INVERTED
#define APCAM_GIMBAL_PITCH_MIN_INVERTED APCAM_GIMBAL_PITCH_MIN
#endif
#ifndef APCAM_GIMBAL_PITCH_MAX_INVERTED
#define APCAM_GIMBAL_PITCH_MAX_INVERTED APCAM_GIMBAL_PITCH_MAX
#endif
/* 1: CAMERA_INFORMATION and GIMBAL_DEVICE_INFORMATION report this build's
 * release tag (vMAJOR.MINOR.PATCH) as their firmware version, not 1. */
#ifndef APCAM_MAVLINK_BUILD_VERSION
#define APCAM_MAVLINK_BUILD_VERSION 0
#endif
/* 1: camera and gimbal information is not repeated, unchanged, to a ground
 * station heard through the flight controller within one of its sessions.
 * ArduPilot prints each copy it relays ("Camera: ... fw:", "Mount: ... fw:"),
 * and Mission Planner asks for camera information again every ~38 seconds. */
#ifndef APCAM_MAVLINK_QUIET_REPEATS
#define APCAM_MAVLINK_QUIET_REPEATS 0
#endif
/* SoC temperatures, in millidegrees C, for the native AX capture helper: it
 * stops video at APCAM_SOC_STOP_MC and will not start at APCAM_SOC_START_MAX_MC
 * or more; after a stop that hot, video restarts below APCAM_SOC_RESUME_MC. */
#ifndef APCAM_SOC_STOP_MC
#define APCAM_SOC_STOP_MC 75000
#endif
#ifndef APCAM_SOC_START_MAX_MC
#define APCAM_SOC_START_MAX_MC 70000
#endif
#ifndef APCAM_SOC_RESUME_MC
#define APCAM_SOC_RESUME_MC 60000
#endif
/* Bytes by which the shutter and the exposure-status fields after it lie
 * later in the ISP library's AE status than in the public AX SDK headers, for
 * the native AX capture helper's exposure log. */
#ifndef APCAM_AE_STATUS_SHUTTER_SHIFT
#define APCAM_AE_STATUS_SHUTTER_SHIFT 0
#endif
/* 1: the native AX capture helper holds the tone mapper (RLTM) and dehaze
 * off until AE has settled at start-up, and restarts RLTM once AE settles
 * after a large change of exposure. */
#ifndef APCAM_TONE_SETTLE
#define APCAM_TONE_SETTLE 0
#endif
/* 1: a gimbal command from MAVLink ends the browser's manual gimbal control:
 * a setpoint other than the one the flight controller held when the browser
 * took control, a region of interest, or tracking. 0: MAVLink gimbal commands
 * wait while the browser has control. */
#ifndef APCAM_MAVLINK_ENDS_MANUAL
#define APCAM_MAVLINK_ENDS_MANUAL 0
#endif
/* 1: the Live page zooms without manual gimbal control, for cameras whose
 * zoom moves no gimbal and needs no lens time (digital zoom): any live view
 * may zoom, with the lease or without. 0: zoom needs the lease, like pan and
 * tilt. */
#ifndef APCAM_ZOOM_WITHOUT_MANUAL
#define APCAM_ZOOM_WITHOUT_MANUAL 0
#endif
/* 1: digital zoom crops the live stream only: 4K recordings and photos keep
 * the whole picture, at zoom 1, and a 1080p recording records the live
 * stream. The simulator renders them so. */
#ifndef APCAM_ZOOM_LIVE_ONLY
#define APCAM_ZOOM_LIVE_ONLY 0
#endif
/* 1: Photo capture scope also offers "rgb", the RGB camera alone, beside
 * "all" and "thermal". */
#ifndef APCAM_HAVE_PHOTO_SCOPE_RGB
#define APCAM_HAVE_PHOTO_SCOPE_RGB 0
#endif
/* What MAVLink video stream information calls the RGB camera's streams. */
#ifndef APCAM_RGB_STREAM_NAME
#define APCAM_RGB_STREAM_NAME "Visible"
#endif
#endif
