/* Z2-Mini SYSTEM_TIME (APCAM_HAVE_CLOCK_SOURCES): the real handler, with
 * clocks that cannot alter host time. The flight controller's time sets a
 * clock still unset and replaces one more than 2 s away; a ground station's,
 * heard by its heartbeat, does the same while the clock is not the flight
 * controller's time. Unrelated server functions are discarded by
 * --gc-sections. */
#define clock_gettime test_clock_gettime
#define clock_settime test_clock_settime
#include "../src/protocol/mavlink_server.cpp"
#undef clock_gettime
#undef clock_settime

#include <assert.h>
#include <stdarg.h>
#include <string>
#include <vector>

static struct timespec fake_now, fake_monotonic = {1000, 0};
static unsigned set_calls;
static bool fail_set;
static std::vector<int> notes;
static std::string logs;

int test_clock_gettime(clockid_t clock, struct timespec *value)
{
    assert(clock == CLOCK_REALTIME || clock == CLOCK_MONOTONIC);
    *value = clock == CLOCK_REALTIME ? fake_now : fake_monotonic;
    return 0;
}

int test_clock_settime(clockid_t clock, const struct timespec *value)
{
    assert(clock == CLOCK_REALTIME);
    set_calls++;
    if (fail_set) {
        errno = EPERM;
        return -1;
    }
    fake_now = *value;
    return 0;
}

void ca_log(const char *format, ...)
{
    char line[1024];
    va_list arguments;
    va_start(arguments, format);
    vsnprintf(line, sizeof(line), format, arguments);
    va_end(arguments);
    logs += line;
    logs += '\n';
}

void ca_clock_source_note(enum ca_clock_source source) { notes.push_back(source); }
/* The source the last note gave, as clock_source.cpp keeps it. */
enum ca_clock_source ca_clock_source_get(void)
{
    return notes.empty() ? CA_CLOCK_UNSET : (enum ca_clock_source)notes.back();
}

static void send_time(struct ca_mavlink_server *server, uint8_t system, uint8_t component, uint64_t unix_us)
{
    mavlink_message_t message;
    mavlink_msg_system_time_pack(system, component, &message, unix_us, 1000);
    handle_system_time(server, &message);
}

static void heartbeat(struct ca_mavlink_server *server, uint8_t system, uint8_t component, uint8_t type)
{
    mavlink_message_t message;
    mavlink_msg_heartbeat_pack(system, component, &message, type, MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
    heard_heartbeat_for_clock(server, &message);
}

static void later_ms(unsigned ms)
{
    fake_monotonic.tv_nsec += (long)(ms % 1000U) * 1000000L;
    fake_monotonic.tv_sec += ms / 1000U + fake_monotonic.tv_nsec / 1000000000L;
    fake_monotonic.tv_nsec %= 1000000000L;
}

static uint64_t now_us(void) { return (uint64_t)fake_now.tv_sec * 1000000U + (uint64_t)fake_now.tv_nsec / 1000U; }

static bool logged(const char *text) { return logs.find(text) != std::string::npos; }

int main(void)
{
    const uint64_t valid_us = UINT64_C(1797900000123456);  /* 2026-12-22T00:40:00.123456Z */
    enum { FC = CA_CLOCK_FLIGHT_CONTROLLER, GCS = CA_CLOCK_GROUND_STATION };

    /* Unset (1970): only the flight controller's valid time, which sets it. */
    struct ca_mavlink_server server = {.autopilot_system_id = 42, .autopilot_component_id = 1};
    fake_now = {100, 0};
    send_time(&server, 43, 1, valid_us);  /* neither the flight controller nor a ground station */
    send_time(&server, 42, 100, valid_us);
    send_time(&server, 42, 1, 0);
    send_time(&server, 42, 1, UINT64_C(1788220799999999));
    assert(set_calls == 0 && notes.empty());
    send_time(&server, 42, 1, valid_us);
    assert(set_calls == 1 && fake_now.tv_sec == 1797900000 && fake_now.tv_nsec == 123456000);
    assert(notes == std::vector<int>({FC}));
    assert(logged("system time set from MAVLink SYSTEM_TIME epoch_us=1797900000123456 (flight controller 42/1)"));

    /* Set: within 2 s the clocks agree; beyond, the flight controller's wins,
     * ahead or behind. */
    send_time(&server, 42, 1, now_us() + 1500000);
    send_time(&server, 42, 1, now_us() - 1900000);
    send_time(&server, 42, 1, now_us() + 2000000);
    assert(set_calls == 1);
    send_time(&server, 42, 1, now_us() + 10000000);
    assert(set_calls == 2 && fake_now.tv_sec == 1797900010 && notes.size() == 2 && notes[1] == FC);
    assert(logged("system time corrected by +10.000 s from MAVLink SYSTEM_TIME epoch_us=1797900010123456 "
                  "(flight controller 42/1)"));
    send_time(&server, 42, 1, now_us() - 30000000);
    assert(set_calls == 3 && fake_now.tv_sec == 1797899980);
    assert(logged("system time corrected by -30.000 s"));

    /* A ground station does not replace the flight controller's time. */
    heartbeat(&server, 255, 190, MAV_TYPE_GCS);
    send_time(&server, 255, 190, now_us() + 20000000);
    assert(set_calls == 3);

    /* Without the flight controller's: a ground station's time sets an unset
     * clock (QGroundControl on connecting, Mission Planner's System_Time). */
    struct ca_mavlink_server station = {.autopilot_system_id = 42, .autopilot_component_id = 1};
    fake_now = {100, 0};
    notes.clear();
    send_time(&station, 255, 190, valid_us);  /* no heartbeat yet */
    assert(set_calls == 3);
    heartbeat(&station, 255, 190, MAV_TYPE_GCS);
    send_time(&station, 255, 190, valid_us);
    assert(set_calls == 4 && fake_now.tv_sec == 1797900000 && notes == std::vector<int>({GCS}));
    assert(logged("system time set from MAVLink SYSTEM_TIME epoch_us=1797900000123456 (ground station 255/190)"));
    send_time(&station, 255, 190, now_us() + 1000000);
    assert(set_calls == 4);
    send_time(&station, 255, 190, now_us() + 5000000);
    assert(set_calls == 5 && fake_now.tv_sec == 1797900005 && notes.back() == GCS);
    /* Then the flight controller's, which a ground station's no longer moves. */
    send_time(&station, 42, 1, now_us() + 10000000);
    assert(set_calls == 6 && fake_now.tv_sec == 1797900015 && notes.back() == FC);
    send_time(&station, 255, 190, now_us() + 20000000);
    assert(set_calls == 6);

    /* A ground station counts within 5 s of its heartbeat; another kind of
     * component never; four are remembered, the one heard longest ago goes. */
    struct ca_mavlink_server quiet = {.autopilot_system_id = 42, .autopilot_component_id = 1};
    fake_now = {100, 0};
    heartbeat(&quiet, 255, 190, MAV_TYPE_GCS);
    later_ms(5001);
    send_time(&quiet, 255, 190, valid_us);
    assert(set_calls == 6);
    heartbeat(&quiet, 7, 1, MAV_TYPE_QUADROTOR);
    send_time(&quiet, 7, 1, valid_us);
    assert(set_calls == 6);
    for (uint8_t system = 250; system <= 254; system++) {
        heartbeat(&quiet, system, 190, MAV_TYPE_GCS);
        later_ms(100);
    }
    send_time(&quiet, 250, 190, valid_us);
    assert(set_calls == 6);
    send_time(&quiet, 254, 190, valid_us);
    assert(set_calls == 7 && notes.back() == GCS);
    fake_now = {100, 0};
    send_time(&quiet, 251, 190, valid_us);
    assert(set_calls == 8);

    /* A clock that cannot be set: tried at each message, logged once a minute. */
    struct ca_mavlink_server stuck = {.autopilot_system_id = 42, .autopilot_component_id = 1};
    fake_now = {100, 0};
    fail_set = true;
    logs.clear();
    send_time(&stuck, 42, 1, valid_us);
    later_ms(1000);
    send_time(&stuck, 42, 1, valid_us);
    assert(set_calls == 10 && fake_now.tv_sec == 100);
    size_t failures = 0;
    for (size_t at = logs.find("system time setting from MAVLink failed"); at != std::string::npos;
         at = logs.find("system time setting from MAVLink failed", at + 1)) failures++;
    assert(failures == 1);
    later_ms(60000);
    send_time(&stuck, 42, 1, valid_us);
    assert(logs.find("system time setting from MAVLink failed", logs.find("failed") + 1) != std::string::npos);
    fail_set = false;
    send_time(&stuck, 42, 1, valid_us);
    assert(fake_now.tv_sec == 1797900000);

    /* Once the clock is no longer the flight controller's time, as after a
     * browser's Sync (the web server's note), a ground station's corrects it
     * again: the flight controller may have stopped sending time. */
    struct ca_mavlink_server synced = {.autopilot_system_id = 42, .autopilot_component_id = 1};
    fake_now = {100, 0};
    notes.clear();
    const unsigned calls = set_calls;
    send_time(&synced, 42, 1, valid_us);
    heartbeat(&synced, 255, 190, MAV_TYPE_GCS);
    send_time(&synced, 255, 190, now_us() + 20000000);
    assert(set_calls == calls + 1 && notes.back() == FC);
    fake_now.tv_sec += 3600;  /* a browser an hour out */
    notes.push_back(CA_CLOCK_BROWSER);
    send_time(&synced, 255, 190, valid_us + 5000000);
    assert(set_calls == calls + 2 && fake_now.tv_sec == 1797900005 && notes.back() == GCS);

    puts("PASS Z2-Mini SYSTEM_TIME: flight controller sets and corrects beyond 2 s, ground stations by heartbeat, "
         "never over the flight controller's time, again once another set the clock since, failures logged once a "
         "minute");
    return 0;
}
