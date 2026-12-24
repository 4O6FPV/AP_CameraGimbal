#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "camera_app/calibration.h"
#include "camera_app/directories.h"
#include "camera_app/still.h"
#include "camera_app/card_writer.h"

#include "camera_app/metadata.h"

#include <errno.h>
#include <stdlib.h>
#include <fcntl.h>
#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

static int write_all(int fd, const unsigned char *data, size_t length)
{
    while (length != 0U) {
        ssize_t written = write(fd, data, length);
        if (written > 0) {
            data += (size_t)written;
            length -= (size_t)written;
            continue;
        }
        if (written < 0 && errno == EINTR) continue;
        if (written == 0) errno = EIO;
        return -1;
    }
    return 0;
}

/* As ca_still_write_jpeg. synced: the file is synced by the descriptor that
 * wrote it before it takes its name, and fails with that descriptor's write
 * error, which another descriptor may never see; otherwise it is synced later. */
static int write_jpeg(const char *root, char suffix,
                      const unsigned char *jpeg, size_t jpeg_length,
                      const struct timespec *captured_at,
                      char *path, size_t path_size, const ca_metadata *capture_metadata, bool synced)
{
    struct tm local;
    char day[16];
    char directory[PATH_MAX];
    char temporary[PATH_MAX];
    unsigned milliseconds;
    struct ca_metadata metadata;
    uint8_t segments[CA_METADATA_SEGMENTS_MAX];
    size_t segments_length;
    int fd = -1;
    int result = -1;

    if (root == NULL || *root == '\0' || jpeg == NULL || jpeg_length < 4U ||
        captured_at == NULL || captured_at->tv_sec < 0 ||
        captured_at->tv_nsec < 0 || captured_at->tv_nsec >= 1000000000L ||
        path == NULL || path_size == 0U ||
        jpeg[0] != 0xffU || jpeg[1] != 0xd8U ||
        jpeg[jpeg_length - 2U] != 0xffU || jpeg[jpeg_length - 1U] != 0xd9U) {
        errno = EINVAL;
        return -1;
    }
    if (localtime_r(&captured_at->tv_sec, &local) == NULL ||
        strftime(day, sizeof(day), "%Y-%m-%d", &local) == 0U) {
        errno = EINVAL;
        return -1;
    }
    milliseconds = (unsigned)(captured_at->tv_nsec / 1000000L);
    if (ca_mkdir_p_mounted(root, 0700) < 0) return -1;
    if (snprintf(directory, sizeof(directory), "%s/%s", root, day) >=
        (int)sizeof(directory)) {
        errno = ENAMETOOLONG;
        return -1;
    }
    if (mkdir(directory, 0700) < 0 && errno != EEXIST) return -1;

    for (unsigned attempt = 0; attempt < 1000U; attempt++) {
        int length;
        if (attempt == 0U) {
            length = snprintf(path, path_size,
                              "%s/%s_%02d-%02d-%02d_%u_%c.jpg", directory,
                              day, local.tm_hour, local.tm_min, local.tm_sec,
                              milliseconds, suffix);
        } else {
            length = snprintf(path, path_size,
                              "%s/%s_%02d-%02d-%02d_%u_%u_%c.jpg", directory,
                              day, local.tm_hour, local.tm_min, local.tm_sec,
                              milliseconds, attempt, suffix);
        }
        if (length < 0 || (size_t)length >= path_size) {
            errno = ENAMETOOLONG;
            return -1;
        }
        if (access(path, F_OK) == 0) continue;
        if (errno != ENOENT) return -1;
        length = snprintf(temporary, sizeof(temporary), "%s.part", path);
        if (length < 0 || (size_t)length >= sizeof(temporary)) {
            errno = ENAMETOOLONG;
            return -1;
        }
        fd = open(temporary, O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
        if (fd >= 0) break;
        if (errno != EEXIST) return -1;
    }
    if (fd < 0) {
        errno = EEXIST;
        return -1;
    }
    /* EXIF/XMP go right after SOI; the rest of the file is untouched */
    // The file suffix names the lens: C the wide (or only) RGB lens, Z zoom, I thermal.
    {
        ca_cal_lens lens = suffix == 'Z' ? CA_CAL_ZOOM : suffix == 'I' ? CA_CAL_THERMAL : CA_CAL_WIDE;
#if APCAM_TARGET == APCAM_TARGET_ZR10
        lens = CA_CAL_ZOOM; // its only lens zooms
#endif
        // the image's pose with its lens calibration; there is no field of view in EXIF/XMP
        if (capture_metadata) {
            metadata = *capture_metadata;
        } else {
            ca_metadata_snapshot(&metadata);
            metadata = ca_optics_from_pose(lens, 0, metadata).pose;
        }
    }
    segments_length = ca_metadata_jpeg_segments(&metadata, captured_at,
                                                segments, sizeof(segments));
    if (write_all(fd, jpeg, 2U) == 0 &&
        write_all(fd, segments, segments_length) == 0 &&
        write_all(fd, jpeg + 2U, jpeg_length - 2U) == 0) {
        const struct timespec times[2] = {*captured_at, *captured_at};
        if (futimens(fd, times) == 0) {
            int ready = 0;
            if (synced) {
                ready = fsync(fd);
                const int fsync_errno = errno;
                if (close(fd) < 0 && ready == 0) ready = -1;
                else errno = fsync_errno;
            } else {
                ca_sync_later(fd);
            }
            fd = -1;
            if (ready == 0 && rename(temporary, path) == 0) result = 0;
        }
    }
    if (result < 0) {
        int saved_errno = errno;
        if (fd >= 0) (void)close(fd);
        (void)unlink(temporary);
        path[0] = '\0';
        errno = saved_errno;
    }
    return result;
}

int ca_still_write_jpeg(const char *root, char suffix,
                        const unsigned char *jpeg, size_t jpeg_length,
                        const struct timespec *captured_at,
                        char *path, size_t path_size, const ca_metadata *capture_metadata)
{
    return write_jpeg(root, suffix, jpeg, jpeg_length, captured_at, path, path_size, capture_metadata, false);
}

/* Photos are a few megabytes; a file this large was not written here. */
#define REDATE_MAX_BYTES (64U << 20)

/* FNV-1a: enough to know a file is as written, not to stop someone forging one. */
static uint64_t digest_of(const unsigned char *data, size_t length)
{
    uint64_t digest = UINT64_C(14695981039346656037);
    for (size_t i = 0; i < length; i++) {
        digest ^= data[i];
        digest *= UINT64_C(1099511628211);
    }
    return digest;
}

int ca_still_segments_digest(const ca_metadata *metadata, const struct timespec *captured_at,
                             size_t *length, uint64_t *digest)
{
    uint8_t segments[CA_METADATA_SEGMENTS_MAX];

    if (metadata == NULL || captured_at == NULL || length == NULL || digest == NULL) {
        errno = EINVAL;
        return -1;
    }
    *length = ca_metadata_jpeg_segments(metadata, captured_at, segments, sizeof(segments));
    if (*length == 0U) {
        errno = EINVAL;
        return -1;
    }
    *digest = digest_of(segments, *length);
    return 0;
}

/* fsync errors of a file system that does not sync a folder by itself. */
static bool folder_sync_unsupported(int error)
{
    switch (error) {
    case EINVAL:
    case ENOSYS:
    case ENOTSUP:
        return true;
    default:
        return error == EOPNOTSUPP;  /* the same as ENOTSUP on Linux */
    }
}

/* A folder's entries on the card. One that cannot be synced by itself, as on
 * some file systems, is synced with everything else. */
static int sync_folder(const char *folder)
{
    int fd, result, saved_errno;

    fd = open(folder, O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (fd < 0) return -1;
    result = fsync(fd);
    saved_errno = errno;
    (void)close(fd);
    if (result < 0 && folder_sync_unsupported(saved_errno)) {
        sync();
        return 0;
    }
    errno = saved_errno;
    return result;
}

/* The folder that holds path, then root, which holds that folder (a day
 * folder made now, its entry in root). */
static int sync_folders(const char *path, const char *root)
{
    char folder[PATH_MAX];
    const char *slash = strrchr(path, '/');

    if (slash == NULL || slash == path || (size_t)(slash - path) >= sizeof(folder)) {
        errno = EINVAL;
        return -1;
    }
    memcpy(folder, path, (size_t)(slash - path));
    folder[slash - path] = '\0';
    return sync_folder(folder) < 0 ? -1 : sync_folder(root);
}

int ca_still_redate_jpeg(const char *root, char suffix, const char *old_path,
                         size_t old_length, uint64_t old_digest, const struct timespec *new_time,
                         const ca_metadata *metadata, char *path, size_t path_size)
{
    unsigned char *data = NULL;
    size_t length = 0;
    struct stat st;
    int result = -1, saved_errno;
    int fd;

    if (root == NULL || old_path == NULL || old_length == 0U || new_time == NULL ||
        metadata == NULL || path == NULL || path_size == 0U) {
        errno = EINVAL;
        return -1;
    }
    path[0] = '\0';
    fd = open(old_path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    if (fstat(fd, &st) < 0) goto done;
    if (!S_ISREG(st.st_mode) || st.st_size < 4 || (uint64_t)st.st_size > REDATE_MAX_BYTES) {
        errno = EILSEQ;
        goto done;
    }
    data = (unsigned char *)malloc((size_t)st.st_size);
    if (data == NULL) goto done;
    while (length < (size_t)st.st_size) {
        ssize_t n = read(fd, data + length, (size_t)st.st_size - length);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) {
            if (n == 0) errno = EILSEQ;
            goto done;
        }
        length += (size_t)n;
    }
    /* The segments written then, after SOI; the camera's own JPEG follows. */
    if (length < 4U + old_length || data[0] != 0xffU || data[1] != 0xd8U ||
        digest_of(data + 2, old_length) != old_digest) {
        errno = EILSEQ;
        goto done;
    }
    memmove(data + 2, data + 2 + old_length, length - 2U - old_length);
    length -= old_length;
    /* The new copy on the card before the old one goes: a power cut or a write
     * error now loses neither. */
    if (write_jpeg(root, suffix, data, length, new_time, path, path_size, metadata, true) < 0) goto done;
    if (sync_folders(path, root) < 0) {
        saved_errno = errno;
        (void)unlink(path);
        path[0] = '\0';
        errno = saved_errno;
        goto done;
    }
    if (unlink(old_path) < 0) {
        /* Never two copies of one photo. */
        saved_errno = errno;
        (void)unlink(path);
        path[0] = '\0';
        errno = saved_errno;
        goto done;
    }
    {
        char folder[PATH_MAX];
        const char *slash = strrchr(old_path, '/');
        if (slash != NULL && (size_t)(slash - old_path) < sizeof(folder)) {
            memcpy(folder, old_path, (size_t)(slash - old_path));
            folder[slash - old_path] = '\0';
            (void)rmdir(folder); /* only when empty */
        }
    }
    result = 0;
done:
    saved_errno = errno;
    if (fd >= 0) (void)close(fd);
    free(data);
    errno = saved_errno;
    return result;
}
