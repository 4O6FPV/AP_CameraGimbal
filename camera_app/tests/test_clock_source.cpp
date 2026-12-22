/* Where the camera's clock came from (APCAM_HAVE_CLOCK_SOURCES): unset or kept
 * at start, what camera-app or the web server noted, and a step made elsewhere
 * (more than a second against the boot clock), with clocks the test sets. */
#define clock_gettime test_clock_gettime
#include "../src/clock_source.cpp"
#undef clock_gettime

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

    /* A restart that kept the time. */
    fake_real = {1797903600, 0};
    ca_clock_source_init();
    assert(ca_clock_source_get() == CA_CLOCK_KEPT);
    assert(logs.find("camera clock at start: 2026-12-22 01:40:00 UTC, kept over a restart") != std::string::npos);
    assert(!strcmp(ca_clock_source_name(CA_CLOCK_GROUND_STATION), "set by a ground station"));
    puts("PASS clock source: unset or kept at start, notes, steps made elsewhere");
    return 0;
}
