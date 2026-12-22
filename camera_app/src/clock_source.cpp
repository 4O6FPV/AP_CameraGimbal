#include "camera_app/clock_source.h"
#include "camera_app/log.h"

#include <pthread.h>

/* The clock's source, and the realtime clock's offset from the boot clock
 * when it was last noted: a later change of that offset by more than a second
 * is a step made elsewhere (the boot clock never steps). */
static pthread_mutex_t clock_lock = PTHREAD_MUTEX_INITIALIZER;
static enum ca_clock_source clock_source = CA_CLOCK_UNSET;
static bool have_offset;
static int64_t noted_offset_ns;

static bool clock_offset(int64_t *offset_ns, time_t *realtime_s)
{
    struct timespec real, boot;
    if (clock_gettime(CLOCK_REALTIME, &real) < 0 || clock_gettime(CLOCK_BOOTTIME, &boot) < 0) return false;
    *offset_ns = ((int64_t)real.tv_sec - (int64_t)boot.tv_sec) * INT64_C(1000000000) +
                 ((int64_t)real.tv_nsec - (int64_t)boot.tv_nsec);
    *realtime_s = real.tv_sec;
    return true;
}

/* Under clock_lock. */
static void notice_steps(void)
{
    int64_t offset;
    time_t now;
    if (!clock_offset(&offset, &now)) return;
    if (!have_offset) {
        noted_offset_ns = offset;
        have_offset = true;
        return;
    }
    const int64_t step = offset - noted_offset_ns;
    if (step <= INT64_C(1000000000) && step >= -INT64_C(1000000000)) return;
    const enum ca_clock_source was = clock_source;
    clock_source = ca_clock_valid(now) ? CA_CLOCK_OTHER : CA_CLOCK_UNSET;
    noted_offset_ns = offset;
    ca_log("camera clock changed by %+.3f s outside camera-app (it was %s)", (double)step * 1e-9,
           ca_clock_source_name(was));
}

void ca_clock_source_init(void)
{
    int64_t offset;
    time_t now;
    pthread_mutex_lock(&clock_lock);
    if (clock_offset(&offset, &now)) {
        noted_offset_ns = offset;
        have_offset = true;
        clock_source = ca_clock_valid(now) ? CA_CLOCK_KEPT : CA_CLOCK_UNSET;
        struct tm utc;
        char text[32] = "?";
        if (gmtime_r(&now, &utc) != NULL) strftime(text, sizeof(text), "%Y-%m-%d %H:%M:%S", &utc);
        ca_log("camera clock at start: %s UTC, %s", text,
               clock_source == CA_CLOCK_KEPT ? "kept over a restart" : "not set since power-up");
    }
    pthread_mutex_unlock(&clock_lock);
}

void ca_clock_source_note(enum ca_clock_source source)
{
    int64_t offset;
    time_t now;
    pthread_mutex_lock(&clock_lock);
    if (clock_offset(&offset, &now)) {
        noted_offset_ns = offset;
        have_offset = true;
    }
    clock_source = source;
    pthread_mutex_unlock(&clock_lock);
}

enum ca_clock_source ca_clock_source_get(void)
{
    pthread_mutex_lock(&clock_lock);
    notice_steps();
    const enum ca_clock_source source = clock_source;
    pthread_mutex_unlock(&clock_lock);
    return source;
}

void ca_clock_source_periodic(void)
{
    pthread_mutex_lock(&clock_lock);
    notice_steps();
    pthread_mutex_unlock(&clock_lock);
}

const char *ca_clock_source_name(enum ca_clock_source source)
{
    switch (source) {
    case CA_CLOCK_UNSET: return "not set";
    case CA_CLOCK_KEPT: return "kept over a restart";
    case CA_CLOCK_FLIGHT_CONTROLLER: return "set by the flight controller";
    case CA_CLOCK_GROUND_STATION: return "set by a ground station";
    case CA_CLOCK_BROWSER: return "set from a browser";
    case CA_CLOCK_OTHER: return "set on the camera";
    }
    return "unknown";
}
