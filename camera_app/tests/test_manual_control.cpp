/* Exercise the lease protocol without hardware, including stale browser tokens. */
#define clock_gettime manual_test_clock
#include "../src/protocol/manual_control.cpp"
#undef clock_gettime
#include <assert.h>
#include <stdio.h>

static uint64_t clock_ms = 1000;
static float pitch_rate, yaw_rate;
static unsigned suspends;
static bool survey_mode;
bool ca_mavlink_server_survey_owns_gimbal(const ca_mavlink_server *) { return survey_mode; }
int manual_test_clock(clockid_t id, struct timespec *t) noexcept
{
    assert(id == CLOCK_MONOTONIC);
    t->tv_sec = clock_ms / 1000;
    t->tv_nsec = (clock_ms % 1000) * 1000000;
    return 0;
}
bool ca_backend_gimbal_attitude(const ca_backend *, ca_gimbal_attitude *) { return false; }
int ca_backend_set_gimbal_rates(struct ca_backend *b, float p, float y)
{
    (void)b;
    pitch_rate = p;
    yaw_rate = y;
    return 0;
}
int ca_backend_set_gimbal_neutral(struct ca_backend *b)
{
    (void)b;
    return 0;
}
static float zoomed;
static unsigned zooms;
int ca_backend_set_zoom(struct ca_backend *b, float z)
{
    (void)b;
#if !APCAM_ZOOM_WITHOUT_MANUAL
    /* An optical zoom stops a pan/tilt pulse first. */
    assert(pitch_rate == 0 && yaw_rate == 0);
#endif
    zoomed = z;
    zooms++;
    return 0;
}
void ca_mavlink_server_suspend_gimbal(struct ca_mavlink_server *s)
{
    (void)s;
    suspends++;
}
void ca_log(const char *format, ...) { (void)format; }
#if APCAM_HAVE_CLOCK_SOURCES
static enum ca_clock_source clock_source;
void ca_clock_source_note(enum ca_clock_source source) { clock_source = source; }
enum ca_clock_source ca_clock_source_get(void) { return clock_source; }
#endif

static ca_config settings{};
static ca_photo_scope saved_scope;
static bool recording;
const ca_config *ca_media_settings(const ca_media *) { return &settings; }
float ca_media_zoom(const ca_media *) { return 1; }
int ca_media_capture_photo(ca_media *, ca_photo_scope scope)
{
    saved_scope = scope;
    return 0;
}
static bool recording_fails;
int ca_media_set_recording(ca_media *, bool on)
{
    if (recording_fails) { errno = ENODEV; return -1; }
    recording = on;
    return 0;
}
static bool files_open;
static uint32_t recorded_ms;
bool ca_media_recording(const ca_media *) { return recording; }
bool ca_media_recording_files_open(const ca_media *) { return recording || files_open; }
uint32_t ca_mavlink_server_recording_ms(const ca_mavlink_server *) { return recording ? recorded_ms : 0; }
/* What the MAVLink server is told: a local start or stop, which starts the
 * recording's time again, and a slider zoom, which ends its continuous zoom. */
static unsigned recording_notes, zoom_stops;
static bool noted_recording;
void ca_mavlink_server_recording_changed(ca_mavlink_server *, bool on)
{
    recording_notes++;
    noted_recording = on;
}
void ca_mavlink_server_stop_zoom(ca_mavlink_server *) { zoom_stops++; }

static struct apcam_manual_packet exchange(struct ca_manual_control *c, int fd,
                                           struct apcam_manual_packet p)
{
    struct sockaddr_in address = {.sin_family = AF_INET,
                                  .sin_port = htons(c->port),
                                  .sin_addr = {.s_addr = htonl(INADDR_LOOPBACK)}};
    assert(sendto(fd, &p, sizeof(p), 0, (struct sockaddr *)&address, sizeof(address)) == sizeof(p));
    ca_manual_control_update(c);
    assert(recv(fd, &p, sizeof(p), 0) == sizeof(p));
    return p;
}
int main(void)
{
    struct ca_manual_control c = {.fd = -1};
    assert(ca_manual_control_open(&c, NULL, NULL) == 0);
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    assert(fd >= 0);
    struct timeval timeout = {.tv_sec = 1};
    assert(setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) == 0);
    struct apcam_manual_packet p = {.magic = APCAM_MANUAL_MAGIC, .action = APCAM_MANUAL_ACQUIRE};
    // Local capture works before a flight controller connects or a gimbal lease is acquired.
    p.action = APCAM_CAPTURE_PHOTO;
    settings.photo_scope = CA_PHOTO_SCOPE_ALL;
    assert(exchange(&c, fd, p).result == 0 && saved_scope == CA_PHOTO_SCOPE_ALL);
    settings.photo_scope = CA_PHOTO_SCOPE_THERMAL;
    assert(exchange(&c, fd, p).result == 0 && saved_scope == CA_PHOTO_SCOPE_THERMAL);
    p.action = APCAM_GET_RECORDING_STATUS;
    p.value = 7;
    struct apcam_manual_packet state = exchange(&c, fd, p);
    assert(state.result == 0 && state.recording.flags == 0 && state.recording.elapsed_ms == 0 &&
           state.value == 0 && !state.recording.reserved[0] && !state.recording.reserved[1]);
    p.action = APCAM_RECORD_START;
    assert(exchange(&c, fd, p).result == 0 && recording && recording_notes == 1 && noted_recording);
    // The recording's age, as the ground station is told it, needing no lease.
    recorded_ms = 61234;
    p.action = APCAM_GET_RECORDING_STATUS;
    state = exchange(&c, fd, p);
    assert(state.result == 0 && state.recording.flags == APCAM_RECORDING_ACTIVE &&
           state.recording.elapsed_ms == 61234 && state.magic == APCAM_MANUAL_MAGIC &&
           state.action == APCAM_GET_RECORDING_STATUS);
    p.action = APCAM_RECORD_STOP;
    assert(exchange(&c, fd, p).result == 0 && !recording && recording_notes == 2 && !noted_recording);
    // A start that fails tells the server nothing.
    recording_fails = true;
    p.action = APCAM_RECORD_START;
    assert(exchange(&c, fd, p).result == -ENODEV && !recording && recording_notes == 2);
    recording_fails = false;
    // Stopped, but its files still closing.
    files_open = true;
    p.action = APCAM_GET_RECORDING_STATUS;
    state = exchange(&c, fd, p);
    assert(state.result == 0 && state.recording.flags == APCAM_RECORDING_SAVING && !state.recording.elapsed_ms);
    files_open = false;
    assert(exchange(&c, fd, p).recording.flags == 0);
    // Zoom with no lease: digital zoom needs none; an optical one does.
    p.action = APCAM_MANUAL_ZOOM; p.value = 2.5f;
#if APCAM_ZOOM_WITHOUT_MANUAL
    survey_mode = true;
    assert(exchange(&c, fd, p).result == 0 && zooms == 1 && zoomed == 2.5f && !c.active && suspends == 0);
    assert(zoom_stops == 1);
    survey_mode = false;
    p.value = APCAM_ZOOM_CONTROL_MAX + .5f;
    assert(exchange(&c, fd, p).result == -EINVAL && zooms == 1 && zoom_stops == 1);
    p.value = .5f;
    assert(exchange(&c, fd, p).result == -EINVAL && zooms == 1 && zoom_stops == 1);
    p.value = 1;
    assert(exchange(&c, fd, p).result == 0 && zooms == 2 && zoomed == 1 && zoom_stops == 2);
#else
    assert(exchange(&c, fd, p).result == -EACCES && zooms == 0 && zoom_stops == 0);
#endif
    p.action = APCAM_MANUAL_ACQUIRE;
    survey_mode = true;
    assert(exchange(&c, fd, p).result == -EBUSY && !c.active && suspends == 0);
    survey_mode = false;
    p = exchange(&c, fd, p);
    assert(p.result == 0 && c.active && suspends == 1);
    assert(exchange(&c, fd, p).result == -EBUSY);
    p.action = APCAM_MANUAL_RIGHT;
    p.value = 30;
    struct apcam_manual_packet forged = p;
    forged.token[0] ^= 1;
    assert(exchange(&c, fd, forged).result == -EACCES);
    survey_mode = true;
    assert(exchange(&c, fd, p).result == -EBUSY && yaw_rate == 0 && pitch_rate == 0);
    survey_mode = false;
    assert(exchange(&c, fd, p).result == 0 && yaw_rate > 0.5f && pitch_rate == 0);
    clock_ms += APCAM_MANUAL_PULSE_MS + 1;
    ca_manual_control_update(&c);
    assert(yaw_rate == 0 && c.active);
    p.action = APCAM_MANUAL_RIGHT;
    assert(exchange(&c, fd, p).result == 0 && yaw_rate > .5f);
    p.action = APCAM_MANUAL_ZOOM; p.value = APCAM_ZOOM_CONTROL_MAX;
    const unsigned stops_before = zoom_stops;
#if APCAM_ZOOM_WITHOUT_MANUAL
    // A digital zoom leaves the pulse running, and its stop due.
    assert(exchange(&c, fd, p).result == 0 && yaw_rate > .5f && c.stop_ms != 0 && c.active);
    assert(zoom_stops == stops_before + 1);
    assert(zoomed == APCAM_ZOOM_CONTROL_MAX);
    clock_ms += APCAM_MANUAL_PULSE_MS + 1;
    ca_manual_control_update(&c);
    assert(yaw_rate == 0 && !c.stop_ms && c.active);
#else
    assert(exchange(&c, fd, p).result == 0 && yaw_rate == 0 && c.stop_ms == 0 && c.active);
    assert(zoom_stops == stops_before + 1);
#endif
    p.action = APCAM_MANUAL_RIGHT; p.value = 30; p.sequence = 4;
    assert(exchange(&c, fd, p).result == 0 && yaw_rate > .5f);
    p.action = APCAM_MANUAL_STOP; p.sequence = 6;
    assert(exchange(&c, fd, p).result == 0 && yaw_rate == 0);
    p.action = APCAM_MANUAL_RIGHT; p.sequence = 5;
    assert(exchange(&c, fd, p).result == 0 && yaw_rate == 0 && !c.stop_ms);
    for (unsigned i = 0; i < 10; i++) {
        clock_ms += 1000;
        p.action = APCAM_MANUAL_RENEW;
        assert(exchange(&c, fd, p).result == 0 && c.active);
    }
    bool internal = false;
    assert(ca_backend_manual_blocked(&c.active, &internal, 0x07, NULL, 0));
    assert(!ca_backend_manual_blocked(&c.active, &internal, 0x0d, NULL, 0));
    internal = true;
    assert(!ca_backend_manual_blocked(&c.active, &internal, 0x07, NULL, 0));
    clock_ms += APCAM_MANUAL_LEASE_MS + 1;
    assert(exchange(&c, fd, p).result == -EACCES && !c.active);
    p.action = APCAM_MANUAL_ACQUIRE;
    p = exchange(&c, fd, p);
    assert(p.result == 0 && c.active);
    p.action = APCAM_MANUAL_RELEASE;
    assert(exchange(&c, fd, p).result == 0 && !c.active);
    p.action = APCAM_MANUAL_RENEW;
    assert(exchange(&c, fd, p).result == -EACCES);
    p.action = APCAM_MANUAL_ACQUIRE;
    p = exchange(&c, fd, p);
    assert(p.result == 0 && c.active);
    // Another controller (a MAVLink gimbal command) ends the browser's
    // control, the gimbal stopped: that browser is told so, any other lease
    // is not, and a new lease works.
    struct apcam_manual_packet moving = p;
    moving.action = APCAM_MANUAL_RIGHT; moving.value = 30; moving.sequence = 0;
    assert(exchange(&c, fd, moving).result == 0 && yaw_rate > .5f);
    ca_manual_control_end(&c, "the flight controller moved the gimbal");
    assert(!c.active && c.ended && yaw_rate == 0 && !c.stop_ms);
    ca_manual_control_end(&c, "again");
    assert(!c.active && c.ended);
    p.action = APCAM_MANUAL_RENEW;
    assert(exchange(&c, fd, p).result == -EOWNERDEAD);
    p.action = APCAM_MANUAL_RELEASE;
    assert(exchange(&c, fd, p).result == -EOWNERDEAD && !c.active);
#if APCAM_ZOOM_WITHOUT_MANUAL
    // Zoom still works from that browser, with its old lease.
    const unsigned zooms_before = zooms;
    struct apcam_manual_packet zoom = p;
    zoom.action = APCAM_MANUAL_ZOOM; zoom.value = 4;
    const unsigned stops = zoom_stops;
    assert(exchange(&c, fd, zoom).result == 0 && zooms == zooms_before + 1 && zoomed == 4 && !c.active);
    assert(zoom_stops == stops + 1);
#endif
    struct apcam_manual_packet stale = p;
    stale.token[0] ^= 1; stale.action = APCAM_MANUAL_RENEW;
    assert(exchange(&c, fd, stale).result == -EACCES);
    struct apcam_manual_packet ended = p;
    p.action = APCAM_MANUAL_ACQUIRE;
    p = exchange(&c, fd, p);
    assert(p.result == 0 && c.active && !c.ended);
    ended.action = APCAM_MANUAL_RENEW;
    assert(exchange(&c, fd, ended).result == -EACCES);
    p.action = APCAM_MANUAL_RENEW;
    assert(exchange(&c, fd, p).result == 0 && c.active);
    ca_manual_control_close(&c);
    c = (struct ca_manual_control){.fd = -1};
    assert(ca_manual_control_open(&c, NULL, NULL) == 0);
    p.action = APCAM_MANUAL_RENEW;
    assert(exchange(&c, fd, p).result == -EACCES && !c.active);
    ca_manual_control_close(&c);
    close(fd);
    puts(APCAM_ZOOM_WITHOUT_MANUAL ?
         "Manual control: recording state and time, zoom without a lease ending a MAVLink zoom, ownership, renewal, bounded motion, expiry, release, restart and another controller's takeover passed" :
         "Manual control: recording state and time, ownership, renewal, bounded motion, zoom ending a MAVLink zoom, expiry, release, restart and another controller's takeover passed");
    return 0;
}
