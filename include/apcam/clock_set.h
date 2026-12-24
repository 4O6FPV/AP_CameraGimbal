#ifndef APCAM_CLOCK_SET_H
#define APCAM_CLOCK_SET_H

/* The camera's clock set to a browser's time by the web server (Sync), and
 * the offset of the realtime clock from the boot clock that this gives, in
 * nanoseconds, for camera-app to know the browser by: it compares that offset
 * with the one it finds when the web server tells it (see
 * ca_clock_source_note_browser). The offset comes from the time set and the
 * boot clock read just before it: read back from the clock after the set, it
 * could already hold a step made meanwhile, as the flight controller's through
 * camera-app, which camera-app would then put down to the browser. It is 0
 * when the boot clock cannot be read. Returns as clock_settime. */
#include <stdint.h>
#include <time.h>

static inline int apcam_set_clock(const struct timespec *to, int64_t *offset_ns)
{
    struct timespec boot;
    const int booted = clock_gettime(CLOCK_BOOTTIME, &boot) == 0;
    const int result = clock_settime(CLOCK_REALTIME, to);
    if (offset_ns)
        *offset_ns = result == 0 && booted
                         ? ((int64_t)to->tv_sec - (int64_t)boot.tv_sec) * INT64_C(1000000000) +
                               ((int64_t)to->tv_nsec - (int64_t)boot.tv_nsec)
                         : 0;
    return result;
}

#endif
