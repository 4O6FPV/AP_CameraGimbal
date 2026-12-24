/* Where the camera's clock came from (APCAM_HAVE_CLOCK_SOURCES): unset or kept
 * at start, what camera-app or the web server noted, a browser's time noted
 * only while the clock is as the web server left it, also when the flight
 * controller corrects it just after the web server set it, and a step made
 * elsewhere (more than a second against the boot clock), with clocks the test
 * sets. */
#define clock_gettime test_clock_gettime
#define clock_settime test_clock_settime
#include "../src/clock_source.cpp"
#include "apcam/clock_set.h"
#undef clock_gettime
#undef clock_settime

#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <string>

static struct timespec fake_real, fake_boot;
static std::string logs;

int test_clock_gettime(clockid_t clock, struct timespec *value)
{
    assert(clock == CLOCK_REALTIME || clock == CLOCK_BOOTTIME);
    *value = clock == CLOCK_REALTIME ? fake_real : fake_boot;
    return 0;
}

static unsigned settings;  /* clock_settime calls */
/* The flight controller's correction, in seconds, as camera-app makes it just
 * after the next clock_settime: set and noted. */
static int corrected_after_set;
int test_clock_settime(clockid_t clock, const struct timespec *value)
{
    assert(clock == CLOCK_REALTIME);
    fake_real = *value;
    settings++;
    if (corrected_after_set) {
        fake_real.tv_sec += corrected_after_set;
        corrected_after_set = 0;
        ca_clock_source_note(CA_CLOCK_FLIGHT_CONTROLLER);
    }
    return 0;
}

void ca_log(const char *format, ...)
{
    char line[512];
    va_list arguments;
    va_start(arguments, format);
    vsnprintf(line, sizeof(line), format, arguments);
    va_end(arguments);
    logs += line;
    logs += '\n';
}

/* The realtime clock less the boot clock, as the web server sends it. */
static int64_t offset_now(void)
{
    return ((int64_t)fake_real.tv_sec - (int64_t)fake_boot.tv_sec) * INT64_C(1000000000) +
           (fake_real.tv_nsec - fake_boot.tv_nsec);
}

static void later(long ms)
{
    for (struct timespec *t : {&fake_real, &fake_boot}) {
        t->tv_nsec += (ms % 1000) * 1000000L;
        t->tv_sec += ms / 1000 + t->tv_nsec / 1000000000L;
        t->tv_nsec %= 1000000000L;
    }
}

int main(void)
{
    /* Power-up: 1970, unset; time passing is no step. */
    fake_real = {100, 0};
    fake_boot = {40, 0};
    ca_clock_source_init();
    assert(ca_clock_source_get() == CA_CLOCK_UNSET);
    assert(logs.find("camera clock at start: 1970-01-01 00:01:40 UTC, not set since power-up") != std::string::npos);
    later(10000);
    ca_clock_source_periodic();
    assert(ca_clock_source_get() == CA_CLOCK_UNSET && logs.find("changed") == std::string::npos);

    /* Set elsewhere (the web server, before its note arrives): other. */
    fake_real = {1797900000, 0};
    assert(ca_clock_source_get() == CA_CLOCK_OTHER);
    assert(logs.find("camera clock changed by +1797899890.000 s outside camera-app (it was not set)") !=
           std::string::npos);
    ca_clock_source_note(CA_CLOCK_BROWSER);
    later(5000);
    assert(ca_clock_source_get() == CA_CLOCK_BROWSER);

    /* Set here: the note keeps it from counting as a step made elsewhere. */
    fake_real.tv_sec += 100;
    ca_clock_source_note(CA_CLOCK_FLIGHT_CONTROLLER);
    ca_clock_source_periodic();
    assert(ca_clock_source_get() == CA_CLOCK_FLIGHT_CONTROLLER);
    /* Within a second is no step. */
    fake_real.tv_nsec += 900000000L;
    assert(ca_clock_source_get() == CA_CLOCK_FLIGHT_CONTROLLER);
    /* Back to 1970: unset. */
    fake_real = {500, 0};
    assert(ca_clock_source_get() == CA_CLOCK_UNSET);
    assert(logs.find("(it was set by the flight controller)") != std::string::npos);

    /* The web server sets the clock from a browser, and the flight
     * controller sets it 3 s on before the web server's note is handled:
     * the note leaves the flight controller's source. Without that step the
     * browser's is noted, also after time has passed; and with no offset (an
     * older web server), always. */
    fake_real = {1797910000, 0};
    ca_clock_source_note(CA_CLOCK_GROUND_STATION);
    fake_real.tv_sec += 50;
    int64_t left = offset_now();
    fake_real.tv_sec += 3;
    ca_clock_source_note(CA_CLOCK_FLIGHT_CONTROLLER);
    assert(!ca_clock_source_note_browser(left) && ca_clock_source_get() == CA_CLOCK_FLIGHT_CONTROLLER);
    fake_real.tv_sec += 50;
    left = offset_now();
    later(2000);
    assert(ca_clock_source_note_browser(left) && ca_clock_source_get() == CA_CLOCK_BROWSER);
    /* The note keeps that step from counting as one made elsewhere. */
    later(1000);
    assert(ca_clock_source_get() == CA_CLOCK_BROWSER);
    ca_clock_source_note(CA_CLOCK_FLIGHT_CONTROLLER);
    fake_real.tv_nsec += 900000000L;  /* within a second of the offset left */
    left = offset_now() - 900000000L;
    assert(ca_clock_source_note_browser(left) && ca_clock_source_get() == CA_CLOCK_BROWSER);
    ca_clock_source_note(CA_CLOCK_FLIGHT_CONTROLLER);
    assert(ca_clock_source_note_browser(0) && ca_clock_source_get() == CA_CLOCK_BROWSER);

    /* A login's time sets the clock only while it is unset, and is noted as
     * the browser's, with the time it waited since the web server read it
     * (the boot clock then, 2.5 s ago), none when that is not known or is
     * later than now; once set, as by the flight controller just before, it
     * is refused, and so is a time that cannot be right. */
    fake_real = {700, 0};
    assert(ca_clock_source_get() == CA_CLOCK_UNSET);
    const int64_t boot_ms = (int64_t)fake_boot.tv_sec * 1000 + fake_boot.tv_nsec / 1000000;
    int64_t waited = -1;
    assert(ca_clock_source_set_from_login(INT64_C(1797900200123), boot_ms - 2500, &waited) == 0 &&
           settings == 1 && waited == 2500);
    assert(fake_real.tv_sec == 1797900202 && fake_real.tv_nsec == 623000000L);
    assert(ca_clock_source_get() == CA_CLOCK_BROWSER);
    ca_clock_source_note(CA_CLOCK_FLIGHT_CONTROLLER);
    assert(ca_clock_source_set_from_login(INT64_C(1797900300000), boot_ms, &waited) == -EEXIST && settings == 1 &&
           waited == 0);
    assert(fake_real.tv_sec == 1797900202 && ca_clock_source_get() == CA_CLOCK_FLIGHT_CONTROLLER);
    for (const int64_t read_at : {INT64_C(0), boot_ms + 1000}) {
        fake_real = {700, 0};
        assert(ca_clock_source_set_from_login(INT64_C(1797900200123), read_at, &waited) == 0 && waited == 0);
        assert(fake_real.tv_sec == 1797900200 && fake_real.tv_nsec == 123000000L);
    }
    assert(settings == 3);
    fake_real = {700, 0};
    assert(ca_clock_source_set_from_login(INT64_C(1500000000000), boot_ms, NULL) == -EINVAL);
    assert(ca_clock_source_set_from_login(INT64_C(4102444800000), boot_ms, NULL) == -EINVAL && settings == 3);
    /* Nor a browser whose own clock is before 1 September 2026: the clock
     * would still count as unset. (It was set, and logged as the browser's.) */
    assert(ca_clock_source_set_from_login(INT64_C(1777000000000), boot_ms, NULL) == -EINVAL && settings == 3);
    assert(ca_clock_source_set_from_login(INT64_C(1788220799999), boot_ms, NULL) == -EINVAL && settings == 3);
    assert(fake_real.tv_sec == 700 && ca_clock_source_get() == CA_CLOCK_UNSET);
    assert(ca_clock_source_set_from_login(INT64_C(1788220800000), 0, NULL) == 0 && settings == 4);
    assert(fake_real.tv_sec == 1788220800 && ca_clock_source_get() == CA_CLOCK_BROWSER);

    /* A Sync: the web server sets the clock (apcam_set_clock) and tells
     * camera-app the offset that gave. The flight controller corrects the
     * clock just after the set, before the web server's note arrives: the
     * note leaves the flight controller's time named. Without that, the
     * browser's is. (The web server read the offset back from the clock
     * after the set, with the correction in it, and the browser was named.) */
    ca_clock_source_note(CA_CLOCK_GROUND_STATION);
    int64_t synced = -1;
    corrected_after_set = 5;
    const struct timespec browser = {1797920000, 250000000L};
    assert(apcam_set_clock(&browser, &synced) == 0 && synced != 0);
    assert(fake_real.tv_sec == 1797920005 && ca_clock_source_get() == CA_CLOCK_FLIGHT_CONTROLLER);
    assert(!ca_clock_source_note_browser(synced) && ca_clock_source_get() == CA_CLOCK_FLIGHT_CONTROLLER);
    later(1500);
    const struct timespec browser2 = {1797920100, 0};
    assert(apcam_set_clock(&browser2, &synced) == 0 && synced == offset_now());
    later(2000);
    assert(ca_clock_source_note_browser(synced) && ca_clock_source_get() == CA_CLOCK_BROWSER);

    /* A restart that kept the time. */
    fake_real = {1797903600, 0};
    ca_clock_source_init();
    assert(ca_clock_source_get() == CA_CLOCK_KEPT);
    assert(logs.find("camera clock at start: 2026-12-22 01:40:00 UTC, kept over a restart") != std::string::npos);
    assert(!strcmp(ca_clock_source_name(CA_CLOCK_GROUND_STATION), "set by a ground station"));
    puts("PASS clock source: unset or kept at start, notes, a browser's time noted only as the web server left "
         "the clock, also with the flight controller's correction just after it, a login's time set only on an "
         "unset clock, with the time it waited, and only from 1 September 2026, steps made elsewhere");
    return 0;
}
