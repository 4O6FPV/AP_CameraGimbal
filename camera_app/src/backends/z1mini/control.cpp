/* XFRobot Z1-Mini AX620A -> gimbal MCU, 115200 8N1.
 * The internal A9 5B/B5 9A link is distinct from the public A8 E5 SDK.
 * Commands use verified angle mode after a zero-rate telemetry wake-up.
 * Requested rates are integrated into angle targets; relative yaw is an angle.
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "camera_app/binlog.h"
#include "camera_app/backend.h"
#include "camera_app/log.h"
#include "camera_app/udp_transport.h"
#include "apcam/gimbal_transform.h"
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>
#if APCAM_HAVE_XFROBOT_UART2
#include "z2_uart2.h"
#include <sys/socket.h>
#endif

#define CD_RAD (3.14159265358979323846f / 18000.0f)
#define FRESH_MS 250U
/* At most this much of each wait between ca_backend_periodic calls counts
 * as time without feedback: see linked(). */
#define PASS_MS 50U
#define RATE_TIMEOUT_MS 300U
#if APCAM_HAVE_XFROBOT_UART2
/* UART2 sends at 115200 8N1. Frames reach the controller eight times faster,
 * so send no more than UART2 drains, with one packet of headroom. */
#define UART2_BYTES_PER_MS 11.52
#define UART2_AHEAD 300.0
#define UART2_REPORT_MS 60000U
struct uart2_bridge {
    int link;   /* /dev/ttyS4, framed */
    int local;  /* bridge end of the socket pair */
    int remote; /* MAVLink server end: plain UART2 bytes */
    const char *device;
    struct ca_z2_uart2_parser parser;
    uint8_t pending[1024]; /* MAVLink bytes from the server, not yet framed */
    size_t pending_used;
    uint8_t frame[CA_Z2_UART2_PAYLOAD_MAX + 8U];
    size_t frame_length, frame_sent;
    double ahead_budget;
    uint64_t budget_ms, report_ms;
    unsigned long received, sent, dropped, reported;
};
#endif
struct ca_backend {
    struct ca_backend_config config;
    int fd;
    uint8_t rx[26];
    size_t used;
    struct ca_gimbal_attitude attitude;
    float pitch, yaw, roll, pitch_rate, yaw_rate;
    uint64_t last_tx, rate_time;
    uint64_t serviced_ms; /* the last ca_backend_periodic call */
    unsigned silent_ms;   /* main-loop time since the last feedback */
    bool initialized, datagram;
    int upside_down; /* as the gimbal last reported it; -1 before its first report */
    uint8_t tx[40];
    size_t tx_pending;
#if APCAM_HAVE_XFROBOT_UART2
    struct uart2_bridge uart2;
#endif
};
/* The configured mounting's pitch range, in radians. */
static float pitch_min(const struct ca_backend *b)
{
    return (b->config.orientation == CA_MOUNT_INVERTED ? APCAM_GIMBAL_PITCH_MIN_INVERTED
                                                        : APCAM_GIMBAL_PITCH_MIN) * 100 * CD_RAD;
}
static float pitch_max(const struct ca_backend *b)
{
    return (b->config.orientation == CA_MOUNT_INVERTED ? APCAM_GIMBAL_PITCH_MAX_INVERTED
                                                        : APCAM_GIMBAL_PITCH_MAX) * 100 * CD_RAD;
}
static uint64_t now_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000U + t.tv_nsec / 1000000U;
}
static uint16_t crc16(const uint8_t *p, size_t n)
{
    uint16_t crc = 0;
    while (n--) {
        crc ^= (uint16_t)*p++ << 8;
        for (unsigned bit = 0; bit < 8; bit++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}
static float angle(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | (uint16_t)p[1] << 8) * CD_RAD;
}
static void put_angle(uint8_t *p, float radians)
{
    int16_t cd = (int16_t)lroundf(radians / CD_RAD);
    p[0] = (uint8_t)cd;
    p[1] = (uint8_t)((uint16_t)cd >> 8);
}
static float clamp(float v, float low, float high)
{
    return fminf(high, fmaxf(low, v));
}
static bool fresh(const struct ca_backend *b)
{
    return b && b->initialized && now_ms() - b->attitude.timestamp_ms <= FRESH_MS;
}
/* The MCU answers each command. Its link is lost after FRESH_MS of commands
 * without feedback. A main loop held up (a photo being saved, say) sent no
 * commands meanwhile, so that wait does not count: the commanded angles stay,
 * and new commands are taken before the next feedback arrives. */
static bool linked(const struct ca_backend *b)
{
    return b && b->initialized && b->silent_ms <= FRESH_MS;
}
#if APCAM_HAVE_XFROBOT_UART2
static void uart2_close(struct uart2_bridge *u)
{
    if (u->link >= 0) close(u->link);
    if (u->local >= 0) close(u->local);
    if (u->remote >= 0) close(u->remote);
    u->link = u->local = u->remote = -1;
}
static void uart2_fail(struct uart2_bridge *u, const char *what)
{
    ca_log(APCAM_PRODUCT_NAME " UART2: %s on %s failed: %s; continuing without UART2",
           what, u->device, strerror(errno));
    uart2_close(u);
}
static void uart2_open(struct uart2_bridge *u)
{
    u->link = u->local = u->remote = -1;
#if defined(CAMERA_APP_SITL) || defined(CAMERA_APP_HOST)
    const char *fallback = NULL; /* tests give a PTY; never open a host's ttyS4 */
#else
    const char *fallback = "/dev/ttyS4";
#endif
    const char *device = getenv("CAMERA_APP_UART2_LINK");
    if (!device || !*device) device = fallback;
    if (!device || !strcmp(device, "none")) return;
    u->device = device;
    struct termios t;
    int pair[2];
    u->link = open(device, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (u->link < 0) { uart2_fail(u, "open"); return; }
    if (flock(u->link, LOCK_EX | LOCK_NB) || tcgetattr(u->link, &t)) { uart2_fail(u, "setup"); return; }
    cfmakeraw(&t);
    t.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS | CSIZE);
    t.c_cflag |= CS8 | CLOCAL | CREAD;
    t.c_cc[VMIN] = 0; t.c_cc[VTIME] = 0;
    if (cfsetispeed(&t, B921600) || cfsetospeed(&t, B921600) ||
        tcsetattr(u->link, TCSANOW, &t)) { uart2_fail(u, "setup"); return; }
    (void)tcflush(u->link, TCIOFLUSH);
    if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0, pair)) {
        uart2_fail(u, "bridge"); return;
    }
    u->local = pair[0];
    u->remote = pair[1];
    /* Hold back about what a UART's driver buffer would, so a full UART2
     * makes the MAVLink server wait instead of queueing seconds of data. */
    int buffer = 4096;
    (void)setsockopt(u->remote, SOL_SOCKET, SO_SNDBUF, &buffer, sizeof(buffer));
    u->budget_ms = u->report_ms = now_ms();
    u->ahead_budget = UART2_AHEAD;
    ca_log(APCAM_PRODUCT_NAME " UART2: MAVLink 2 at 115200 8N1, through the gimbal controller on %s", device);
}
static void uart2_from_controller(struct uart2_bridge *u, unsigned type,
                                  const uint8_t *data, size_t length)
{
    if (type != CA_Z2_UART2_TYPE_DATA || !length) return; /* S.BUS, rangefinder, tracker */
    if (!u->received) ca_log(APCAM_PRODUCT_NAME " UART2: receiving");
    u->received += length;
    ssize_t n;
    do n = send(u->local, data, length, MSG_DONTWAIT | MSG_NOSIGNAL);
    while (n < 0 && errno == EINTR);
    if (n < (ssize_t)length) u->dropped += length - (n > 0 ? (size_t)n : 0U);
}
static void uart2_pump(struct uart2_bridge *u)
{
    if (u->link < 0) return;
    uint64_t now = now_ms();
    for (;;) {
        uint8_t data[1024];
        ssize_t n = read(u->link, data, sizeof(data));
        if (n > 0) {
            ca_z2_uart2_feed(&u->parser, data, (size_t)n,
                [u](unsigned type, const uint8_t *p, size_t length) { uart2_from_controller(u, type, p, length); });
            continue;
        }
        if (n < 0 && errno == EINTR) continue;
        if (n == 0 || errno == EAGAIN || errno == EWOULDBLOCK) break;
        uart2_fail(u, "read");
        return;
    }
    u->ahead_budget += (double)(now - u->budget_ms) * UART2_BYTES_PER_MS;
    if (u->ahead_budget > UART2_AHEAD) u->ahead_budget = UART2_AHEAD;
    u->budget_ms = now;
    for (;;) {
        if (u->frame_sent < u->frame_length) {
            ssize_t n = write(u->link, u->frame + u->frame_sent, u->frame_length - u->frame_sent);
            if (n > 0) { u->frame_sent += (size_t)n; continue; }
            if (n < 0 && errno == EINTR) continue;
            if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) break;
            uart2_fail(u, "write");
            return;
        }
        if (u->pending_used < sizeof(u->pending)) {
            ssize_t n = recv(u->local, u->pending + u->pending_used,
                             sizeof(u->pending) - u->pending_used, MSG_DONTWAIT);
            if (n > 0) u->pending_used += (size_t)n;
        }
        size_t chunk = ca_z2_uart2_chunk(u->pending, u->pending_used);
        if (!chunk || (double)chunk > u->ahead_budget) break;
        u->frame_length = ca_z2_uart2_encode(u->pending, chunk, u->frame, sizeof(u->frame));
        u->frame_sent = 0;
        u->ahead_budget -= (double)chunk;
        u->sent += chunk;
        u->pending_used -= chunk;
        memmove(u->pending, u->pending + chunk, u->pending_used);
    }
    unsigned long total = u->received + u->sent + u->parser.crc_errors + u->dropped;
    if (now - u->report_ms >= UART2_REPORT_MS && total != u->reported) {
        ca_log(APCAM_PRODUCT_NAME " UART2: received=%lu sent=%lu crc_errors=%lu dropped=%lu",
               u->received, u->sent, u->parser.crc_errors, u->dropped);
        u->reported = total;
        u->report_ms = now;
    }
}
int ca_backend_uart2_fd(const struct ca_backend *b) { return b ? b->uart2.remote : -1; }
#endif
int ca_backend_open(struct ca_backend **out, const struct ca_backend_config *c)
{
    /* APCAM_NAME: "z1mini", or "z2mini" when built for the Z2-Mini. */
    if (!out || !c || !c->name || strcmp(c->name, APCAM_NAME)) { errno = EINVAL; return -1; }
    struct ca_backend *b = (struct ca_backend*)(calloc(1, sizeof(*b)));
    if (!b) return -1;
    b->config = *c;
    b->upside_down = -1;
    const char *device = c->uart_device ? c->uart_device : "/dev/ttyS3";
    bool datagram = strncmp(device, "udp://", 6) == 0;
    b->datagram = datagram;
    b->fd = datagram ? ca_open_udp_transport(device) : open(device,
                 O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    struct termios t;
    if (b->fd < 0) goto fail;
    if (!datagram) {
    if (flock(b->fd, LOCK_EX | LOCK_NB) || tcgetattr(b->fd, &t)) goto fail;
    cfmakeraw(&t);
    t.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS | CSIZE);
    t.c_cflag |= CS8 | CLOCAL | CREAD;
    t.c_cc[VMIN] = 0; t.c_cc[VTIME] = 0;
    if (cfsetispeed(&t, B115200) || cfsetospeed(&t, B115200) ||
        tcsetattr(b->fd, TCSANOW, &t)) goto fail;
    }
    *out = b;
    ca_log(APCAM_PRODUCT_NAME " gimbal: requesting MCU feedback with zero pitch/yaw rates");
#if APCAM_HAVE_XFROBOT_UART2
    uart2_open(&b->uart2);
#endif
    return 0;
fail:;
    int saved = errno;
    if (b->fd >= 0) close(b->fd);
    free(b); errno = saved; return -1;
}
int ca_backend_fd(const struct ca_backend *b) { return b ? b->fd : -1; }
int ca_backend_handle_fd(struct ca_backend *b)
{
    uint8_t data[512];
    ssize_t n = read(b->fd, data, sizeof(data));
    if (n < 0) return errno == EAGAIN || errno == EINTR ? 0 : -1;
    for (ssize_t i = 0; i < n; i++) {
        b->rx[b->used++] = data[i];
        while (b->used && (b->rx[0] != 0xb5 ||
               (b->used > 1 && b->rx[1] != 0x9a) ||
               (b->used == sizeof(b->rx) && crc16(b->rx, sizeof(b->rx))))) {
            memmove(b->rx, b->rx + 1, --b->used);
        }
        if (b->used != sizeof(b->rx)) continue;
        ca_binlog_packet(false, CA_PACKET_XFROBOT_MCU, b->datagram ? CA_PACKET_MCU_UDP : CA_PACKET_MCU_UART,
                         0, 0, b->rx, sizeof(b->rx));
#if APCAM_TARGET == APCAM_TARGET_Z2_MINI
        /* Bit 0 of byte 4: the gimbal's own sense of an upside-down mount. XFRobot's
         * gb_control flips the video and mirrors the pitch range by it. */
        if ((b->rx[4] & 1) != b->upside_down) {
            b->upside_down = b->rx[4] & 1;
            const enum ca_mount_orientation setting = b->config.orientation;
            ca_log("Z2-Mini gimbal: reports it is mounted %s; camera orientation is set to %s",
                   b->upside_down ? "upside down" : "hanging down",
                   setting == CA_MOUNT_INVERTED ? "inverted" : setting == CA_MOUNT_UPRIGHT ? "upright" : "auto");
        }
#endif
        bool resync = !linked(b);
        float pose[3] = {angle(b->rx + 12) * (180.0f / 3.14159265358979323846f),
                         angle(b->rx + 14) * (180.0f / 3.14159265358979323846f),
                         angle(b->rx + 22) * (180.0f / 3.14159265358979323846f)};
        apcam_transform(&apcam_feedback[b->config.orientation == CA_MOUNT_INVERTED], pose, pose, false);
        b->attitude.roll_rad = pose[0] * (100.0f * CD_RAD);
        b->attitude.pitch_rad = pose[1] * (100.0f * CD_RAD);
        b->attitude.yaw_rad = pose[2] * (100.0f * CD_RAD);
        /* Gyro axis/sign calibration is still pending; do not report guesses. */
        b->attitude.roll_rate_rad_s = NAN;
        b->attitude.pitch_rate_rad_s = NAN;
        b->attitude.yaw_rate_rad_s = NAN;
        b->attitude.timestamp_ms = now_ms();
        b->silent_ms = 0;
        ca_binlog_feedback(&b->attitude);
        if (resync) {
            b->tx_pending = 0; /* discard an old partial command after link loss */
            b->roll = b->attitude.roll_rad;
            b->pitch = b->attitude.pitch_rad;
            b->yaw = b->attitude.yaw_rad;
            b->pitch_rate = b->yaw_rate = 0;
            b->initialized = true;
        }
        b->used = 0;
    }
    return 0;
}
void ca_backend_periodic(struct ca_backend *b)
{
#if APCAM_HAVE_XFROBOT_UART2
    uart2_pump(&b->uart2);
#endif
    uint64_t now = now_ms();
    if (b->serviced_ms) {
        uint64_t wait = now - b->serviced_ms;
        if (b->silent_ms <= FRESH_MS) b->silent_ms += (unsigned)(wait < PASS_MS ? wait : PASS_MS);
    }
    b->serviced_ms = now;
    bool wake = !linked(b);
    if (wake) b->pitch_rate = b->yaw_rate = 0;
    if (b->tx_pending) {
        ssize_t n = write(b->fd, b->tx + sizeof(b->tx) - b->tx_pending, b->tx_pending);
        if (n > 0) b->tx_pending -= (size_t)n;
        return;
    }
    if (now - b->last_tx < 20) return;
    float dt = fminf((now - b->last_tx) * 0.001f, 0.05f);
    b->last_tx = now;
    if (now - b->rate_time > RATE_TIMEOUT_MS) b->pitch_rate = b->yaw_rate = 0;
    if (b->pitch_rate != 0) b->pitch = clamp(b->pitch + b->pitch_rate * dt, pitch_min(b), pitch_max(b));
    if (b->yaw_rate != 0) b->yaw = clamp(b->yaw + b->yaw_rate * dt, APCAM_GIMBAL_YAW_MIN * 100 * CD_RAD, APCAM_GIMBAL_YAW_MAX * 100 * CD_RAD);
    memset(b->tx, 0, sizeof(b->tx));
    b->tx[0] = 0xa9; b->tx[1] = 0x5b; b->tx[2] = 0x20; b->tx[3] = 0xc0;
    b->tx[4] = b->tx[7] = 0x10; /* absolute roll/pitch, relative yaw */
    float command[3] = {b->roll / (100.0f * CD_RAD), b->pitch / (100.0f * CD_RAD), b->yaw / (100.0f * CD_RAD)};
    apcam_transform(&apcam_angle_command[b->config.orientation == CA_MOUNT_INVERTED], command, command, false);
    put_angle(b->tx + 5, command[0] * (100.0f * CD_RAD));
    if (wake) {
        /* The MCU replies only after a command. The vendor head-follow form
         * with zero pitch/yaw rates wakes telemetry without selecting a new
         * pitch/yaw pose. Verified on Z1-Mini; hold feedback angles afterward. */
        b->tx[7] = 0x50;
        b->tx[10] = 0x40;
    } else {
        put_angle(b->tx + 8, command[1] * (100.0f * CD_RAD));
        put_angle(b->tx + 11, command[2] * (100.0f * CD_RAD));
    }
    /* INS-valid stays clear: no fabricated carrier attitude/acceleration. */
    b->tx[26] = 30; b->tx[27] = 0xf4; b->tx[28] = 1; /* stock optical constants */
    uint16_t crc = crc16(b->tx, 38);
    b->tx[38] = crc >> 8; b->tx[39] = crc;
    b->tx_pending = sizeof(b->tx);
    // Log submission once; retries of a partial nonblocking write are not new packets.
    ca_binlog_packet(true, CA_PACKET_XFROBOT_MCU, b->datagram ? CA_PACKET_MCU_UDP : CA_PACKET_MCU_UART,
                     0, 0, b->tx, sizeof(b->tx));
    ssize_t n = write(b->fd, b->tx, b->tx_pending);
    if (n > 0) b->tx_pending -= (size_t)n;
}
int ca_backend_request_gimbal_attitude(struct ca_backend *b) { return b ? 0 : -1; }
bool ca_backend_gimbal_attitude(const struct ca_backend *b, struct ca_gimbal_attitude *a)
{
    if (!a || !fresh(b)) return false;
    *a = b->attitude; return true;
}
int ca_backend_set_gimbal_angles(struct ca_backend *b, float pitch, float yaw)
{
    if (!linked(b)) { errno = EAGAIN; return -1; }
    if (!isfinite(pitch) || !isfinite(yaw)) { errno = EINVAL; return -1; }
    b->pitch = clamp(pitch, pitch_min(b), pitch_max(b));
    b->yaw = clamp(yaw, APCAM_GIMBAL_YAW_MIN * 100 * CD_RAD, APCAM_GIMBAL_YAW_MAX * 100 * CD_RAD);
    b->pitch_rate = b->yaw_rate = 0;
    CA_BINLOG(CA_LOG_GCMD,ca_log_gcmd,.mode=1,.pitch=b->pitch*57.295779513f,
        .yaw=b->yaw*57.295779513f,.wirep=NAN,.wirey=NAN,.result=0);
    return 0;
}
int ca_backend_set_gimbal_rates(struct ca_backend *b, float pitch, float yaw)
{
    if (!linked(b)) { errno = EAGAIN; return -1; }
    if (!isfinite(pitch) || !isfinite(yaw)) { errno = EINVAL; return -1; }
    b->pitch_rate = clamp(pitch, -6000 * CD_RAD, 6000 * CD_RAD);
    b->yaw_rate = clamp(yaw, -6000 * CD_RAD, 6000 * CD_RAD);
    b->rate_time = now_ms();
    CA_BINLOG(CA_LOG_GCMD,ca_log_gcmd,.mode=2,.pitch=b->pitch_rate*57.295779513f,
        .yaw=b->yaw_rate*57.295779513f,.wirep=NAN,.wirey=NAN,.result=0);
    return 0;
}
int ca_backend_set_gimbal_neutral(struct ca_backend *b) { return ca_backend_set_gimbal_angles(b, 0, 0); }
bool ca_backend_recording(const struct ca_backend *b)
{
    return b && b->config.recording_get && b->config.recording_get(b->config.recording_opaque);
}
const char *ca_backend_name(const struct ca_backend *b) { (void)b; return APCAM_NAME; }
int ca_backend_handle_siyi(struct ca_backend *b, const uint8_t *p, size_t n)
{
    (void)b; (void)p; (void)n; errno = ENOTSUP; return -1;
}
void ca_backend_close(struct ca_backend *b)
{
    if (!b) return;
#if APCAM_HAVE_XFROBOT_UART2
    uart2_close(&b->uart2);
#endif
    close(b->fd);
    free(b);
}

/* Digital zoom is the media's (the capture helper's) on cameras that have it. */
int ca_backend_set_zoom(struct ca_backend *backend, float ratio)
{
#if APCAM_HAVE_ZOOM
    if (backend && backend->config.zoom_set) return backend->config.zoom_set(backend->config.zoom_opaque, ratio);
#endif
    (void)backend; (void)ratio; errno = ENOTSUP; return -1;
}
int ca_backend_set_zoom_rate(struct ca_backend *backend, float rate)
{ (void)backend; (void)rate; errno = ENOTSUP; return -1; }

int ca_backend_write_external_uart(struct ca_backend *backend, const uint8_t *data, size_t length)
{
    (void)backend; (void)data; (void)length; errno = ENOTSUP; return -1;
}
