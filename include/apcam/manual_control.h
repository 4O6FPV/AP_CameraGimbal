#ifndef APCAM_MANUAL_CONTROL_H
#define APCAM_MANUAL_CONTROL_H
#include "compiler.h"
#include <stdint.h>
/* Private loopback IPC shared by the web server and camera app. No persistent
 * state: a new app owns a new socket and issues new random lease tokens. */
#define APCAM_MANUAL_MAGIC UINT32_C(0x4d434131)
#define APCAM_MANUAL_LEASE_MS 5000U
#define APCAM_MANUAL_PULSE_MS 180U
enum apcam_manual_action {
    APCAM_MANUAL_ACQUIRE = 1,
    APCAM_MANUAL_RENEW,
    APCAM_MANUAL_RELEASE,
    APCAM_MANUAL_LEFT,
    APCAM_MANUAL_RIGHT,
    APCAM_MANUAL_UP,
    APCAM_MANUAL_DOWN,
    APCAM_MANUAL_CENTER,
    APCAM_MANUAL_ZOOM,
    APCAM_CAPTURE_PHOTO,
    APCAM_RECORD_START,
    APCAM_RECORD_STOP,
    APCAM_GET_LIVE_STATUS,
    APCAM_MANUAL_STOP,
    APCAM_GYRO_TEMPERATURE,
    APCAM_GYRO_CALIBRATE,
    APCAM_GYRO_STATUS,
    /* The recording state, which needs no lease: whoever started it (the web,
     * MAVLink or automatic recording). */
    APCAM_GET_RECORDING_STATUS,
    /* Where the camera's clock came from (clock.source: enum ca_clock_source),
     * and the web server's note that it set the clock from a browser, with
     * the realtime clock less the boot clock as it left it, in nanoseconds
     * (clock.offset_low and _high; 0 when not known). Neither needs a lease. */
    APCAM_GET_CLOCK_STATUS,
    APCAM_CLOCK_FROM_BROWSER,
    /* A browser's time at a login, for camera-app to set while the clock is
     * still unset (login_time: milliseconds since 1970, and the boot clock in
     * milliseconds as the web server read that time, 0 when not known, so
     * that the time set adds any wait since). It answers -EEXIST when the
     * clock was set meanwhile, as by the flight controller. No lease. */
    APCAM_CLOCK_FROM_LOGIN
};
enum apcam_gyro_result {
    APCAM_GYRO_IDLE,
    APCAM_GYRO_RUNNING,
    APCAM_GYRO_SAVED,
    APCAM_GYRO_ENABLED,
    APCAM_GYRO_MOVING,
    APCAM_GYRO_BUSY,
    APCAM_GYRO_TIMEOUT,
    APCAM_GYRO_FAILED,
    APCAM_GYRO_RESTORE_FAILED
};
#define APCAM_RECORDING_ACTIVE 1U /* a recording is open */
#define APCAM_RECORDING_SAVING 2U /* stopped, its files still closing */
struct apcam_manual_packet {
    uint32_t magic, action;
    union {
        uint8_t token[16];
        struct { float roll, pitch, yaw; uint32_t valid; } attitude; // radians in status replies
        /* APCAM_GET_RECORDING_STATUS replies: APCAM_RECORDING_* flags, and the
         * milliseconds since the recording started. */
        struct { uint32_t flags, elapsed_ms, reserved[2]; } recording;
        struct { uint32_t source, offset_low, offset_high, reserved; } clock;
        struct { uint32_t ms_low, ms_high, boot_ms_low, boot_ms_high; } login_time;
    };
    float value;
    union { int32_t result; uint32_t sequence; }; // reply result or request motion sequence
};
APC_STATIC_ASSERT(sizeof(struct apcam_manual_packet) == 32, "manual control IPC layout");
#endif
