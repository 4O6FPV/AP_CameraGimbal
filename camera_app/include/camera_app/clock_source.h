#ifndef CAMERA_APP_CLOCK_SOURCE_H
#define CAMERA_APP_CLOCK_SOURCE_H

#include <stdbool.h>
#include <stdint.h>
#include <time.h>

/* Where the camera's clock came from, for a camera whose clock chip has no
 * battery (APCAM_HAVE_CLOCK_SOURCES): kept over a restart, lost at power-off.
 * Main thread only. The values travel to the web server in
 * APCAM_GET_CLOCK_STATUS replies: append, never renumber. */
enum ca_clock_source {
    CA_CLOCK_UNSET = 0,         /* before CA_CLOCK_EARLIEST_VALID */
    CA_CLOCK_KEPT = 1,          /* already set when camera-app started */
    CA_CLOCK_FLIGHT_CONTROLLER = 2,
    CA_CLOCK_GROUND_STATION = 3,
    CA_CLOCK_BROWSER = 4,       /* the web server, from the browser's clock */
    CA_CLOCK_OTHER = 5,         /* set some other way on the camera */
};

/* 2026-09-01T00:00:00Z: a camera clock before this has not been set since
 * power-up. camera-app and the web server use the same date. */
#define CA_CLOCK_EARLIEST_VALID ((time_t)1788220800)

static inline bool ca_clock_valid(time_t seconds) { return seconds >= CA_CLOCK_EARLIEST_VALID; }

/* At start: kept or unset. */
void ca_clock_source_init(void);
/* The clock was just set, by this program or (for CA_CLOCK_BROWSER) the web
 * server. */
void ca_clock_source_note(enum ca_clock_source source);
/* The current source; a step made elsewhere since the last note counts as
 * CA_CLOCK_OTHER (or unset). */
enum ca_clock_source ca_clock_source_get(void);
/* Notices steps made elsewhere; call often. */
void ca_clock_source_periodic(void);
const char *ca_clock_source_name(enum ca_clock_source source);

#endif
