#ifndef CAMERA_APP_EARLY_FILES_H
#define CAMERA_APP_EARLY_FILES_H

#include "camera_app/metadata.h"

#include <stdbool.h>
#include <stddef.h>
#include <time.h>

/* Photos and recordings saved while the camera's clock was unset, re-dated
 * once it is set in the same power-on (APCAM_HAVE_DATED_FILES). Each file's
 * moment is kept on the boot clock, which no clock setting moves, so its
 * right time is that moment plus the realtime clock's offset from the boot
 * clock once the clock is set. Photos take a new name, day folder, EXIF/XMP
 * dates and file time (ca_still_redate_jpeg); recordings new names, and file
 * times once they have ended. The work runs on its own thread. */

/* The camera's clock and the boot clock, read together. */
struct ca_clock_pair {
    struct timespec realtime, boottime;
};
void ca_clock_pair_now(struct ca_clock_pair *pair);

/* A recording's name without its suffix: <root>/<YYYY-MM-DD>_<HH-MM-SS>_<mmm>,
 * local time, as photos are named. */
int ca_recording_base(char *output, size_t size, const char *root, const struct timespec *at);

/* Renames one of a recording's files, from and to full paths. ended, when
 * given, is the time the recording ended, for the file times. The camera
 * backend does it, under its own lock, as its writers may have the file open. */
typedef int (*ca_early_rename_fn)(void *opaque, const char *from, const char *to,
                                  const struct timespec *ended);

struct ca_early_files;
struct ca_early_files *ca_early_files_create(ca_early_rename_fn rename_recording, void *opaque);
/* Waits for re-dating in progress. */
void ca_early_files_destroy(struct ca_early_files *files);
/* A photo ca_still_write_jpeg(root, suffix, ..., &taken->realtime, path, ...,
 * metadata) saved while the clock was unset. */
void ca_early_files_photo(struct ca_early_files *files, const char *root, char suffix, const char *path,
                          const struct ca_clock_pair *taken, const struct ca_metadata *metadata);
/* A recording started while the clock was unset, whose files are named base
 * plus a suffix. Returns its number for ca_early_files_recording_ended, 0 if
 * not kept. */
unsigned ca_early_files_recording(struct ca_early_files *files, const char *root, const char *base,
                                  const char *const *paths, unsigned count, const struct ca_clock_pair *started);
void ca_early_files_recording_ended(struct ca_early_files *files, unsigned number,
                                    const struct ca_clock_pair *ended);
/* Main thread: once the clock is set, re-dates the files on a thread. */
void ca_early_files_periodic(struct ca_early_files *files);
/* Re-dates the files now, on this thread, with these clocks (tests). Returns
 * how many files were re-dated. */
unsigned ca_early_files_run(struct ca_early_files *files, const struct ca_clock_pair *now);

#endif
