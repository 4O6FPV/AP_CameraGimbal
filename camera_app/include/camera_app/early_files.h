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
 * times once they have ended: one still recording as the clock is set is
 * renamed then, and its files dated when it ends, each by when it closed (a
 * write error can close one before the other). After a card swap, files of
 * the same names are left alone: the folder is on another mount by then, or a
 * file's size or the digest of its start is not that of the file saved, or
 * of a recording's file as it closed. So are files on a mount that could not
 * be read as they were saved. The work runs on its own thread. */

/* The camera's clock and the boot clock, read together. */
struct ca_clock_pair {
    struct timespec realtime, boottime;
};
void ca_clock_pair_now(struct ca_clock_pair *pair);

/* A recording's name without its suffix: <root>/<YYYY-MM-DD>_<HH-MM-SS>_<mmm>,
 * local time, as photos are named. */
int ca_recording_base(char *output, size_t size, const char *root, const struct timespec *at);

/* A file's identity (camera_app/mp4.h). */
struct ca_file_id;

/* Renames one of a recording's files, from and to full paths; to the same
 * as from, only the times. ended, when given, is the time its last part
 * closed, the file times of all its parts. parts: how many files it has, with
 * its _partNNNN ones, as it closed; 0 if not known (still recording). ids:
 * those files' identities as they were recorded, parts of them, or null: a
 * part whose name another file has taken since, as by hand, is left alone.
 * The camera backend does it, under its own lock, as its writers may have
 * the file open. EAGAIN: the file has closed, but its part count is not
 * known yet; it is renamed with the recording's end. */
typedef int (*ca_early_rename_fn)(void *opaque, const char *from, const char *to,
                                  const struct timespec *ended, unsigned parts, const struct ca_file_id *ids);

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
/* parts: for each of the recording's paths, how many files it has (count
 * of them); null if not known. ids: for each, those files' identities as
 * they were recorded (ca_mp4_file_ids), as many as its parts; null if not
 * known, for all or for one. */
void ca_early_files_recording_ended(struct ca_early_files *files, unsigned number,
                                    const struct ca_clock_pair *ended, const unsigned *parts,
                                    const struct ca_file_id *const *ids, unsigned count);
/* One of a recording's files closed while the others go on, as after a write
 * error: index, which of the paths given to ca_early_files_recording, not
 * counting empty ones; parts, how many files it has, and ids their
 * identities, as for ca_early_files_recording_ended. It takes the time it
 * closed, not the time the recording ends. */
void ca_early_files_file_ended(struct ca_early_files *files, unsigned number, unsigned index,
                               const struct ca_clock_pair *ended, unsigned parts, const struct ca_file_id *ids);
/* One of a recording's files is not the file recorded: another took its place
 * under its name, as one put there by hand. It is then neither renamed nor
 * dated. index: as for ca_early_files_file_ended. */
void ca_early_files_file_replaced(struct ca_early_files *files, unsigned number, unsigned index);
/* Main thread: once the clock is set, re-dates the files on a thread. */
void ca_early_files_periodic(struct ca_early_files *files);
/* As media closes: waits for re-dating in progress, then, if the clock is set,
 * re-dates on this thread what is ready, so that the files of a recording
 * that ended just as camera-app stops are not left undated. Returns as
 * ca_early_files_run. */
unsigned ca_early_files_finish(struct ca_early_files *files);
/* Re-dates the files now, on this thread, with these clocks (tests). Returns
 * how many files were re-dated, or dated at the end of their recording. */
unsigned ca_early_files_run(struct ca_early_files *files, const struct ca_clock_pair *now);
/* Any thread (the cloud uploader's): whether a file is to be left alone for
 * now, sent neither as it is nor deleted, as re-dating is not done with it:
 * one waiting to be re-dated (a photo, a recording's file or one of its later
 * parts), and any file while a run goes, which copies photos and renames
 * recordings under their new names. */
bool ca_early_files_holds(struct ca_early_files *files, const char *path);

#endif
