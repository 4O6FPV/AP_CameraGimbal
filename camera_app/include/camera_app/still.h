#ifndef CAMERA_APP_STILL_H
#define CAMERA_APP_STILL_H

#include <stddef.h>
#include <time.h>

struct ca_metadata;

// metadata, when given, is the capture's already calibrated pose.
int ca_still_write_jpeg(const char *root, char suffix,
                        const unsigned char *jpeg, size_t jpeg_length,
                        const struct timespec *captured_at,
                        char *path, size_t path_size, const ca_metadata *metadata=nullptr);

/* A photo that ca_still_write_jpeg saved at old_path with metadata, as taken
 * at old_time, saved again as taken at new_time: the name and day folder of
 * new_time, its EXIF and XMP dates, its file time. The old file goes, and its
 * folder if that is then empty. Fails, changing nothing, if the file is no
 * longer as written (errno EILSEQ). */
int ca_still_redate_jpeg(const char *root, char suffix, const char *old_path,
                         const struct timespec *old_time, const struct timespec *new_time,
                         const ca_metadata *metadata, char *path, size_t path_size);

#endif
