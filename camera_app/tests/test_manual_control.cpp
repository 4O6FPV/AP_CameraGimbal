/* Exercise the lease protocol without hardware, including stale browser tokens. */
#define clock_gettime manual_test_clock
#include "../src/protocol/manual_control.cpp"
#undef clock_gettime
#include <assert.h>
#include <stdio.h>
#include <string>
#include <sys/resource.h>

static uint64_t clock_ms = 1000;
static float pitch_rate, yaw_rate;
static unsigned suspends;
static bool survey_mode;
#if HAVE_SIYI_GYRO
static ca_siyi_gyro gyro{};
static bool armed, drive_enabled = true, fail_restore, fail_poll, drop_poll;
static unsigned starts, enables, write_delay_ms;
static uint8_t stored_result; // completion code held by the MCU
uint64_t ca_binlog_time_us() { return clock_ms * 1000; }
void ca_binlog_emit(uint8_t, const void *, size_t) { assert(false); }
bool ca_mavlink_server_armed(const ca_mavlink_server *) { return armed; }
ca_siyi_gyro &ca_backend_gyro(ca_backend *) { return gyro; }
int ca_backend_gyro_command(ca_backend *, uint8_t cmd, uint8_t action)
{
    clock_ms += write_delay_ms;
    if (cmd == CA_GIMBAL_DRIVE) {
        if (action && fail_restore) return -1;
        if (action && ++enables == 1) return 0; // first successful write lost on the wire
        drive_enabled = action;
    } else if (cmd == CA_GYRO_CALIBRATION && action == 1) {
        assert(!drive_enabled);
        starts++;
    } else if (cmd == CA_GYRO_CALIBRATION && action == 0) {
        if (fail_poll) return -1;
        if (drop_poll) return 0;
        const uint8_t reply[] = {0, stored_result != 0, stored_result};
        gyro.receive(cmd, reply, sizeof(reply), clock_ms);
        stored_result = 0;
    }
    return 0;
}
#endif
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
static int64_t browser_offset;  // as the web server's note gave it
void ca_clock_source_note(enum ca_clock_source source) { clock_source = source; }
bool ca_clock_source_note_browser(int64_t offset_ns)
{
    browser_offset = offset_ns;
    clock_source = CA_CLOCK_BROWSER;
    return true;
}
enum ca_clock_source ca_clock_source_get(void) { return clock_source; }
const char *ca_clock_source_name(enum ca_clock_source source) { (void)source; return "?"; }
static int64_t login_ms, login_boot_ms;   // as the login's time gave them
static int login_result;   // what setting it gives
int ca_clock_source_set_from_login(int64_t unix_ms, int64_t boot_ms, int64_t *waited_ms)
{
    login_ms = unix_ms;
    login_boot_ms = boot_ms;
    if (waited_ms) *waited_ms = 25;
    if (login_result == 0) clock_source = CA_CLOCK_BROWSER;
    return login_result;
}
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
/* What the MAVLink server is told: a slider zoom, which ends its continuous
 * zoom. (It follows the recording itself, through the media.) */
static unsigned zoom_stops;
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
    char ready_dir[] = "/tmp/manual-control-XXXXXX";
    assert(mkdtemp(ready_dir));
    const std::string ready = std::string(ready_dir) + "/ready", motors_off = ready + ".motors-off";
    assert(setenv("CAMERA_APP_READY_PATH", ready.c_str(), 1) == 0);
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
#if APCAM_HAVE_CLOCK_SOURCES
    // The web server's note that a browser set the clock carries the clock
    // offset it left, in two words; no lease needed.
    const int64_t left = -INT64_C(1234567890123456789);
    p.action = APCAM_CLOCK_FROM_BROWSER;
    p.clock.offset_low = (uint32_t)(uint64_t)left;
    p.clock.offset_high = (uint32_t)((uint64_t)left >> 32);
    assert(exchange(&c, fd, p).result == 0 && browser_offset == left && clock_source == CA_CLOCK_BROWSER);
    p.action = APCAM_GET_CLOCK_STATUS;
    assert(exchange(&c, fd, p).clock.source == CA_CLOCK_BROWSER);
    p.clock = {};
    // A login's time and the boot clock as the web server read it, each in
    // two words, which camera-app sets itself while its clock is unset, and
    // refuses once the flight controller has set it.
    const int64_t at_login = INT64_C(1797900200123), read_at = INT64_C(4294967296123);
    clock_source = CA_CLOCK_UNSET;
    p.action = APCAM_CLOCK_FROM_LOGIN;
    p.login_time.ms_low = (uint32_t)(uint64_t)at_login;
    p.login_time.ms_high = (uint32_t)((uint64_t)at_login >> 32);
    p.login_time.boot_ms_low = (uint32_t)(uint64_t)read_at;
    p.login_time.boot_ms_high = (uint32_t)((uint64_t)read_at >> 32);
    assert(exchange(&c, fd, p).result == 0 && login_ms == at_login && login_boot_ms == read_at &&
           clock_source == CA_CLOCK_BROWSER);
    clock_source = CA_CLOCK_FLIGHT_CONTROLLER;
    login_result = -EEXIST;
    assert(exchange(&c, fd, p).result == -EEXIST && clock_source == CA_CLOCK_FLIGHT_CONTROLLER);
    p.login_time = {};
#endif
    p.action = APCAM_GET_RECORDING_STATUS;
    p.value = 7;
    struct apcam_manual_packet state = exchange(&c, fd, p);
    assert(state.result == 0 && state.recording.flags == 0 && state.recording.elapsed_ms == 0 &&
           state.value == 0 && !state.recording.reserved[0] && !state.recording.reserved[1]);
    p.action = APCAM_RECORD_START;
    assert(exchange(&c, fd, p).result == 0 && recording);
    // The recording's age, as the ground station is told it, needing no lease.
    recorded_ms = 61234;
    p.action = APCAM_GET_RECORDING_STATUS;
    state = exchange(&c, fd, p);
    assert(state.result == 0 && state.recording.flags == APCAM_RECORDING_ACTIVE &&
           state.recording.elapsed_ms == 61234 && state.magic == APCAM_MANUAL_MAGIC &&
           state.action == APCAM_GET_RECORDING_STATUS);
    p.action = APCAM_RECORD_STOP;
    assert(exchange(&c, fd, p).result == 0 && !recording);
    // A start that fails says why.
    recording_fails = true;
    p.action = APCAM_RECORD_START;
    assert(exchange(&c, fd, p).result == -ENODEV && !recording);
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
#if HAVE_SIYI_GYRO
    p.action = APCAM_GYRO_CALIBRATE;
    armed = true;
    assert(exchange(&c, fd, p).result == -EPERM && !c.active);
    armed = false;
    const auto first = exchange(&c, fd, p);
    assert(first.result == APCAM_GYRO_RUNNING && c.active);
    apcam_manual_packet status{.magic = APCAM_MANUAL_MAGIC, .action = APCAM_GYRO_STATUS};
    const auto running = exchange(&c, fd, status);
    assert(!memcmp(first.token, running.token, sizeof(first.token)));
    assert(exchange(&c, fd, p).result == -EBUSY);
    gyro.checked_motion = gyro.moving = true;
    ca_manual_control_update(&c);
    assert(!c.active && drive_enabled && !starts && c.gyro_result == APCAM_GYRO_MOVING);
    gyro.moving = false;
    // A failed discard leaves the previous success on the MCU.
    stored_result = 1;
    fail_poll = true;
    assert(exchange(&c, fd, p).result == APCAM_GYRO_RUNNING);
    gyro.checked_motion = true;
    ca_manual_control_update(&c);
    fail_poll = false;
    assert(!c.active && drive_enabled && !starts && !enables && stored_result == 1);
    assert(exchange(&c, fd, status).result == APCAM_GYRO_FAILED);
    assert(access(motors_off.c_str(), F_OK) < 0);
    // A successful write can still be lost with an old success on the MCU.
    drop_poll = true;
    gyro.poll_received = true;
    assert(exchange(&c, fd, p).result == APCAM_GYRO_RUNNING);
    gyro.checked_motion = true;
    ca_manual_control_update(&c);
    drop_poll = false;
    const uint8_t invalid[] = {0, 2, 1};
    gyro.receive(CA_GYRO_CALIBRATION, invalid, sizeof(invalid), clock_ms);
    assert(exchange(&c, fd, status).result == APCAM_GYRO_RUNNING);
    assert(drive_enabled && access(motors_off.c_str(), F_OK) < 0);
    clock_ms += 1500;
    assert(exchange(&c, fd, status).result == APCAM_GYRO_TIMEOUT);
    assert(!c.active && drive_enabled && !starts && !enables && stored_result == 1);
    for (int i = 0; i < 3; i++) {
        write_delay_ms = i == 1 ? 900 : 0;
        enables = 0;
        stored_result = i == 1 ? 0 : 1;
        const auto next = exchange(&c, fd, p);
        assert(next.result == APCAM_GYRO_RUNNING);
        assert(memcmp(first.token, next.token, sizeof(first.token)));
        gyro.checked_motion = true;
        ca_manual_control_update(&c);
        assert(drive_enabled && !stored_result);
        ca_manual_control_update(&c);
        assert(!drive_enabled && starts == unsigned(i) && !access(motors_off.c_str(), F_OK));
        clock_ms += 1499;
        ca_manual_control_update(&c);
        assert(starts == unsigned(i));
        clock_ms++;
        ca_manual_control_update(&c);
        assert(starts == unsigned(i + 1));
        // Nor must a late reply.
        gyro.result = 1;
        ca_manual_control_update(&c);
        assert(c.gyro_phase == ca_manual_control::Start);
        clock_ms += 250;
        ca_manual_control_update(&c);
        assert(c.active && !drive_enabled);
        if (i == 0) clock_ms += 10000;
        else gyro.result = i == 1 ? 5 : 1;
        fail_restore = i != 2;
        ca_manual_control_update(&c);
        assert(c.active && !drive_enabled);
        if (i == 0) {
            clock_ms += 2000;
            assert(exchange(&c, fd, status).result == APCAM_GYRO_RESTORE_FAILED);
            assert(exchange(&c, fd, p).result == -EBUSY && c.active);
        }
        fail_restore = false;
        if (i == 2) clock_ms += 2000; // delayed loop between successful writes
        for (unsigned j = enables + 1; j <= 3; j++) {
            clock_ms += i == 0 ? 1000 : 100;
            ca_manual_control_update(&c);
            assert(enables == j && drive_enabled == (j > 1) && c.active == (j < 3));
        }
        assert(access(motors_off.c_str(), F_OK) < 0);
        const auto done = exchange(&c, fd, status);
        assert(!memcmp(next.token, done.token, sizeof(next.token)));
        assert(done.result == (i == 0 ? APCAM_GYRO_RESTORE_FAILED : i == 1 ? APCAM_GYRO_MOVING : APCAM_GYRO_SAVED));
    }
    // A process that dies with the motors released leaves its marker behind.
    gyro.checked_motion = false;
    assert(exchange(&c, fd, p).result == APCAM_GYRO_RUNNING);
    gyro.checked_motion = true;
    ca_manual_control_update(&c);
    ca_manual_control_update(&c);
    assert(!drive_enabled && !access(motors_off.c_str(), F_OK));
    close(c.fd);
    // Recovery must not depend on the web control socket.
    struct rlimit files, none;
    assert(getrlimit(RLIMIT_NOFILE, &files) == 0);
    none = files;
    none.rlim_cur = 0;
    c = (struct ca_manual_control){.fd = -1};
    enables = 0;
    assert(setrlimit(RLIMIT_NOFILE, &none) == 0);
    assert(ca_manual_control_open(&c, NULL, NULL) < 0 && c.fd < 0 && c.active);
    assert(setrlimit(RLIMIT_NOFILE, &files) == 0);
    clock_ms += 100;
    ca_manual_control_update(&c);
    assert(enables == 2 && drive_enabled);
    // Closing cannot confirm the enable, so the marker stays for the next start.
    ca_manual_control_close(&c);
    assert(!access(motors_off.c_str(), F_OK));
    c = (struct ca_manual_control){.fd = -1};
    enables = 0;
    assert(ca_manual_control_open(&c, NULL, NULL) == 0 && c.active);
    assert(exchange(&c, fd, p).result == -EBUSY);
    for (unsigned j = 2; j <= 3; j++) {
        clock_ms += 100;
        ca_manual_control_update(&c);
        assert(enables == j && drive_enabled && c.active == (j < 3));
    }
    assert(access(motors_off.c_str(), F_OK) < 0);
    // Without a marker the motors must stay on.
    assert(setenv("CAMERA_APP_READY_PATH", "/nonexistent/ready", 1) == 0);
    gyro.checked_motion = false;
    assert(exchange(&c, fd, p).result == APCAM_GYRO_RUNNING);
    gyro.checked_motion = true;
    ca_manual_control_update(&c);
    ca_manual_control_update(&c);
    assert(drive_enabled && !c.active && c.gyro_result == APCAM_GYRO_FAILED);
#endif
    ca_manual_control_close(&c);
    close(fd);
    assert(rmdir(ready_dir) == 0);
    puts(APCAM_ZOOM_WITHOUT_MANUAL ?
         "Manual control: the browser's clock note with its offset, the login's time with its boot clock, recording state and time, a failed start, zoom without a lease ending a MAVLink zoom, ownership, renewal, bounded motion, expiry, release, restart and another controller's takeover passed" :
         "Manual control: recording state and time, a failed start, ownership, renewal, bounded motion, zoom ending a MAVLink zoom, expiry, release, restart and another controller's takeover passed");
    return 0;
}
