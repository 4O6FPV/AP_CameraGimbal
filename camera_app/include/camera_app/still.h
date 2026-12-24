#ifndef CAMERA_APP_STILL_H
#define CAMERA_APP_STILL_H

#include <stddef.h>
#include <stdint.h>
#include <time.h>

struct ca_metadata;

// metadata, when given, is the capture's already calibrated pose.
int ca_still_write_jpeg(const char *root, char suffix,
                        const unsigned char *jpeg, size_t jpeg_length,
                        const struct timespec *captured_at,
                        char *path, size_t path_size, const ca_metadata *metadata=nullptr);

/* The EXIF and XMP segments ca_still_write_jpeg writes for a photo taken at
 * captured_at with metadata, as their length and a digest. Their dates are in
 * the time zone now in effect, so a photo's are taken as it is saved. */
int ca_still_segments_digest(const ca_metadata *metadata, const struct timespec *captured_at,
                             size_t *length, uint64_t *digest);

/* A photo that ca_still_write_jpeg saved at old_path, with the segments that
 * ca_still_segments_digest gave then (old_length, old_digest), saved again as
 * taken at new_time with metadata: the name and day folder of new_time, its
 * EXIF and XMP dates, its file time; the image data after them is copied as it
 * is. The new file, by the descriptor that wrote it, then its folder and root,
 * which holds that folder, are synced before the old file goes, and the old
 * file's folder if that is then empty. Fails, changing nothing, if the old
 * file's EXIF and XMP are no longer as written (errno EILSEQ), or the new file
 * cannot be written or synced. */
int ca_still_redate_jpeg(const char *root, char suffix, const char *old_path,
                         size_t old_length, uint64_t old_digest, const struct timespec *new_time,
                         const ca_metadata *metadata, char *path, size_t path_size);

#endif
