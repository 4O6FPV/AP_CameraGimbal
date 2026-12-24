#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#define _FILE_OFFSET_BITS 64
#include "camera_app/mp4.h"
#include "camera_app/video_metadata.h"

#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include "apcam/atomic.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <sys/vfs.h>
#include <time.h>
#include <unistd.h>
#include "camera_app/calibration.h"

// the frame's field of view as an optical sample with no lens calibration
static const ca_optics *fov(float hfov)
{
    static ca_optics sample;
    sample = ca_optics_uncalibrated(hfov);
    return &sample;
}

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t changed = PTHREAD_COND_INITIALIZER;
static bool hold_sync = true;
static bool fail_sync;
static unsigned sync_calls;
static pthread_t frame_thread;
static atomic_bool closed;
static int close_result;
static bool fat;
static bool hold_first_only;
static int first_sync_fd = -1;
/* A disk on which each sync takes this long, in milliseconds. */
static unsigned slow_sync_ms;

extern "C" int __real_fstatfs64(int fd, struct statfs64 *fs);
extern "C" int __wrap_fstatfs64(int fd, struct statfs64 *fs)
{
    int result = __real_fstatfs64(fd, fs);
    if (result == 0 && fat) fs->f_type = 0x4d44;
    return result;
}

/* A file system that refuses file times, as one mounted read-only. */
static bool fail_times;
extern "C" int __real_utimensat(int directory, const char *path, const struct timespec times[2], int flags);
extern "C" int __wrap_utimensat(int directory, const char *path, const struct timespec times[2], int flags)
{
    if (fail_times) { errno = EPERM; return -1; }
    return __real_utimensat(directory, path, times, flags);
}

/* As access() looks up look_for, a file holding "put" made under put_at, as by
 * hand, just after the look: once. */
static const char *look_for, *put_at;
extern "C" int __real_access(const char *path, int mode);
extern "C" int __wrap_access(const char *path, int mode)
{
    const int result = __real_access(path, mode);
    const int saved = errno;
    if (look_for && put_at && strcmp(path, look_for) == 0) {
        const int fd = open(put_at, O_CREAT | O_EXCL | O_WRONLY | O_CLOEXEC, 0600);
        assert(fd >= 0 && write(fd, "put", 3) == 3 && close(fd) == 0);
        look_for = put_at = NULL;
    }
    errno = saved;
    return result;
}

extern "C" int __real_fdatasync(int fd);
extern "C" int __wrap_fdatasync(int fd)
{
    /* A blocked storage operation must never run on the frame producer. */
    assert(!pthread_equal(pthread_self(), frame_thread));
    pthread_mutex_lock(&lock);
    if (first_sync_fd < 0) first_sync_fd = fd;
    sync_calls++;
    pthread_cond_broadcast(&changed);
    while (hold_sync && (!hold_first_only || fd == first_sync_fd))
        pthread_cond_wait(&changed, &lock);
    bool fail = fail_sync;
    const unsigned slow = slow_sync_ms;
    pthread_mutex_unlock(&lock);
    if (fail) { errno = EIO; return -1; }
    const struct timespec taken = {.tv_sec = 0, .tv_nsec = (long)slow * 1000000L};
    if (slow) nanosleep(&taken, NULL);
    return __real_fdatasync(fd);
}

static void wait_for_sync(void)
{
    struct timespec deadline;
    assert(clock_gettime(CLOCK_REALTIME, &deadline) == 0);
    deadline.tv_sec += 3;
    pthread_mutex_lock(&lock);
    while (sync_calls == 0)
        assert(pthread_cond_timedwait(&changed, &lock, &deadline) == 0);
    pthread_mutex_unlock(&lock);
}

static void *close_writer(void *opaque)
{
    close_result = ca_mp4_close((struct ca_mp4*)(opaque));
    atomic_store(&closed, true);
    return NULL;
}

static void release_sync(void)
{
    pthread_mutex_lock(&lock);
    hold_sync = false;
    pthread_cond_broadcast(&changed);
    pthread_mutex_unlock(&lock);
}

/* Every indexed fragment of a pts-timed recording spans one pts step, or the
 * nominal frame time for the first frame and for each resume after a drop. */
static void check_pts_durations(const char *path, uint32_t step, uint32_t nominal)
{
    struct stat st;
    assert(stat(path, &st) == 0);
    uint8_t *file = (uint8_t*)(malloc((size_t)st.st_size));
    int fd = open(path, O_RDONLY);
    assert(file != NULL && fd >= 0 && read(fd, file, (size_t)st.st_size) == st.st_size);
    close(fd);
    const auto be32 = [](const uint8_t *p) {
        return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
    };
    size_t pos = 0;
    while (pos + 8 <= (size_t)st.st_size && memcmp(file + pos + 4, "sidx", 4)) pos += be32(file + pos);
    assert(pos + 40 <= (size_t)st.st_size);
    const uint8_t *sidx = file + pos;
    unsigned count = ((unsigned)sidx[38] << 8) | sidx[39], resumed = 0, timed = 0;
    for (unsigned i = 0; i < count; i++) {
        uint32_t duration = be32(sidx + 40 + i * 12 + 4);
        assert(duration == step || duration == nominal);
        if (duration == nominal) resumed++; else timed++;
    }
    assert(resumed >= 2 && timed > 50);
    free(file);
}

int main(int argc, char **argv)
{
    struct stat st;
    assert((argc == 2 || argc == 3) && stat(argv[1], &st) == 0 && st.st_size > 0);
    if(argc==3) ca_video_metadata_set_format(CA_VIDEO_TELEMETRY_MISB);
    uint8_t *data = (uint8_t*)(malloc((size_t)st.st_size));
    assert(data != NULL);
    int input = open(argv[1], O_RDONLY);
    assert(input >= 0 && read(input, data, (size_t)st.st_size) == st.st_size);
    close(input);
    size_t frame_length = (size_t)st.st_size;
    size_t scan = 0, nal, length;
    while (ca_annexb_next(data, frame_length, &scan, &nal, &length)) {
        if (length && (data[nal] & 31U) == 9U && nal > 4U) {
            frame_length = nal - (data[nal - 4U] == 0 ? 4U : 3U);
            break;
        }
    }
    char directory[] = "/tmp/mp4-sync-test-XXXXXX";
    assert(mkdtemp(directory) != NULL);
    char path[256];
    assert(snprintf(path, sizeof(path), "%s/video.mp4", directory) > 0);
    frame_thread = pthread_self();
    struct ca_mp4 *writer = NULL;
    assert(ca_mp4_open(&writer, path, 320, 240, 10) == 0);
    assert(ca_mp4_write_video(writer, data, frame_length, 0, true, fov(88)) == 0);
    wait_for_sync();
    /* Keep the sync blocked for longer than the normal interval while many
     * frames arrive. No frame call may wait for it or spawn additional syncs. */
    const struct timespec delay = {.tv_sec = 0, .tv_nsec = 20000000};
    for (unsigned i = 0; i < 60; i++) {
        assert(ca_mp4_write_video(writer, data, frame_length, 0, true, fov(88)) == 0);
        nanosleep(&delay, NULL);
    }
    pthread_mutex_lock(&lock);
    assert(sync_calls == 1);
    pthread_mutex_unlock(&lock);
    /* Files downloads can snapshot the file even during slow sync; the frames
     * since then wait in memory, not in the frame producer. */
    int snapshot = open(path, O_RDONLY);
    assert(snapshot >= 0 && flock(snapshot, LOCK_SH | LOCK_NB) == 0);
    assert(fstat(snapshot, &st) == 0 && st.st_size > 0 && st.st_size < (off_t)(30 * frame_length));
    assert(flock(snapshot, LOCK_UN) == 0);
    pthread_t closer;
    assert(pthread_create(&closer, NULL, close_writer, writer) == 0);
    nanosleep(&delay, NULL);
    assert(!atomic_load(&closed));
    release_sync();
    assert(pthread_join(closer, NULL) == 0);
    assert(close_result == 0 && atomic_load(&closed));
    assert(sync_calls == 2); /* in-flight flush, then one final flush; no backlog */
    assert(fstat(snapshot, &st) == 0 && st.st_size > (off_t)(60 * frame_length));
    close(snapshot);
    unlink(path);

    /* Rollover must keep video moving even when the old file's final sync is
     * stuck. Only one retired file is retained; there is no unbounded queue. */
    fat = true;
    hold_first_only = true;
    first_sync_fd = -1;
    hold_sync = true;
    sync_calls = 0;
    assert(setenv("CAMERA_APP_RECORD_SEGMENT_BYTES", "65536", 1) == 0);
    assert(ca_mp4_open(&writer, path, 320, 240, 10) == 0);
    assert(ca_mp4_write_video(writer, data, frame_length, 0, true, fov(88)) == 0);
    wait_for_sync();
    for (unsigned i = 0; i < 120; i++)
        assert(ca_mp4_write_video(writer, data, frame_length, 0, true, fov(88)) == 0);
    char part2[256], part3[256];
    snprintf(part2, sizeof(part2), "%s/video_part0002.mp4", directory);
    snprintf(part3, sizeof(part3), "%s/video_part0003.mp4", directory);
    assert(stat(part2, &st) == 0);
    assert(access(part3, F_OK) < 0 && errno == ENOENT);
    release_sync();
    assert(ca_mp4_close(writer) == 0);
    assert(stat(part2, &st) == 0 && st.st_size > 65536);
    unlink(path); unlink(part2);
    fat = false;
    hold_first_only = false;
    unsetenv("CAMERA_APP_RECORD_SEGMENT_BYTES");

    /* Re-dating renames an open recording: the parts it has go to the new
     * name, and later parts take it. Closed, the files move with the time
     * given; a name already taken moves nothing; to the same name, only the
     * times change; with its own part count, a leftover part of that name
     * stays where it is. */
    {
        fat = true;
        hold_sync = false;
        /* Each sync takes 20 ms, as on a slow disk: a part starts only once
         * the part before the last has finished its sync, so frames go on,
         * one a millisecond, until the part is there or 5 s have passed. A
         * fixed number of frames could all go before that sync ended. */
        slow_sync_ms = 20;
        const auto frames_until = [&](const char *part) {
            const struct timespec pace = {.tv_sec = 0, .tv_nsec = 1000000};
            struct timespec now, deadline;
            assert(clock_gettime(CLOCK_MONOTONIC, &deadline) == 0);
            deadline.tv_sec += 5;
            while (access(part, F_OK) < 0) {
                assert(clock_gettime(CLOCK_MONOTONIC, &now) == 0);
                if (now.tv_sec > deadline.tv_sec || (now.tv_sec == deadline.tv_sec && now.tv_nsec >= deadline.tv_nsec))
                    return false;
                assert(ca_mp4_write_video(writer, data, frame_length, 0, true, fov(88)) == 0);
                nanosleep(&pace, NULL);
            }
            return true;
        };
        assert(setenv("CAMERA_APP_RECORD_SEGMENT_BYTES", "65536", 1) == 0);
        char dated[256], dated2[256], dated3[256], moved[256], moved2[256], moved3[256], part3_old[256];
        snprintf(dated, sizeof(dated), "%s/2026-12-21_19-22-05_678_C.mp4", directory);
        snprintf(dated2, sizeof(dated2), "%s/2026-12-21_19-22-05_678_C_part0002.mp4", directory);
        snprintf(dated3, sizeof(dated3), "%s/2026-12-21_19-22-05_678_C_part0003.mp4", directory);
        snprintf(moved, sizeof(moved), "%s/moved.mp4", directory);
        snprintf(moved2, sizeof(moved2), "%s/moved_part0002.mp4", directory);
        snprintf(moved3, sizeof(moved3), "%s/moved_part0003.mp4", directory);
        snprintf(part3_old, sizeof(part3_old), "%s/video_part0003.mp4", directory);
        assert(ca_mp4_open(&writer, path, 320, 240, 10) == 0);
        assert(frames_until(part2) && access(part3_old, F_OK) < 0);
        assert(ca_mp4_rename(writer, dated) == 0);
        assert(access(path, F_OK) < 0 && access(part2, F_OK) < 0);
        assert(access(dated, F_OK) == 0 && access(dated2, F_OK) == 0);
        assert(frames_until(dated3) && access(part3_old, F_OK) < 0);
        assert(ca_mp4_parts(writer) == 3);
        assert(ca_mp4_close(writer) == 0);
        slow_sync_ms = 0;
        const struct timespec ended = {1797900000, 250000000};
        assert(ca_mp4_rename_files(dated, moved, 0, &ended, NULL, 0) == 0);
        const char *const moved_files[] = {moved, moved2, moved3};
        for (const char *name : moved_files) {
            assert(stat(name, &st) == 0 && st.st_size > 0);
            assert(st.st_mtim.tv_sec == ended.tv_sec && st.st_mtim.tv_nsec == ended.tv_nsec);
        }
        assert(access(dated, F_OK) < 0 && access(dated2, F_OK) < 0 && access(dated3, F_OK) < 0);
        int taken = open(dated2, O_CREAT | O_WRONLY | O_CLOEXEC, 0600);
        assert(taken >= 0);
        close(taken);
        errno = 0;
        assert(ca_mp4_rename_files(moved, dated, 0, NULL, NULL, 0) < 0 && errno == EEXIST);
        assert(access(moved, F_OK) == 0 && access(moved2, F_OK) == 0 && access(moved3, F_OK) == 0 &&
               access(dated, F_OK) < 0);
        errno = 0;
        assert(ca_mp4_rename_files(path, dated, 0, NULL, NULL, 0) < 0 && errno == ENOENT);
        const struct timespec later = {1797900100, 500000000};
        assert(ca_mp4_rename_files(moved, moved, 3, &later, NULL, 0) == 0);
        for (const char *name : moved_files) {
            assert(stat(name, &st) == 0 && st.st_size > 0);
            assert(st.st_mtim.tv_sec == later.tv_sec && st.st_mtim.tv_nsec == later.tv_nsec);
        }
        /* A time that cannot be set fails the call with its error, so no
         * caller logs a file as dated that is not: the files keep their names
         * and their times. */
        fail_times = true;
        const struct timespec latest = {1797900200, 0};
        errno = 0;
        assert(ca_mp4_rename_files(moved, moved, 3, &latest, NULL, 0) < 0 && errno == EPERM);
        errno = 0;
        unlink(dated2);
        assert(ca_mp4_rename_files(moved, dated, 3, &latest, NULL, 0) < 0 && errno == EPERM);
        fail_times = false;
        assert(access(dated, F_OK) < 0 && access(dated2, F_OK) < 0);
        for (const char *name : moved_files) {
            assert(stat(name, &st) == 0 && st.st_size > 0);
            assert(st.st_mtim.tv_sec == later.tv_sec && st.st_mtim.tv_nsec == later.tv_nsec);
        }
        char moved4[256], dated4[256];
        snprintf(moved4, sizeof(moved4), "%s/moved_part0004.mp4", directory);
        snprintf(dated4, sizeof(dated4), "%s/2026-12-21_19-22-05_678_C_part0004.mp4", directory);
        int leftover = open(moved4, O_CREAT | O_WRONLY | O_CLOEXEC, 0600);
        assert(leftover >= 0);
        close(leftover);
        unlink(dated2);
        assert(ca_mp4_rename_files(moved, dated, 3, NULL, NULL, 0) == 0);
        assert(access(dated, F_OK) == 0 && access(dated2, F_OK) == 0 && access(dated3, F_OK) == 0);
        assert(access(moved4, F_OK) == 0 && access(dated4, F_OK) < 0);
        /* A part missing in the middle, its new name another recording's,
         * and a later part's new name taken: the call fails and undoes only
         * what it renamed, so the other recording's part stays where it is.
         * (Dating first finds the missing part before its new name.) */
        unlink(dated2);
        int other = open(moved2, O_CREAT | O_WRONLY | O_CLOEXEC, 0600);
        assert(other >= 0 && write(other, "other", 5) == 5);
        close(other);
        int blocking = open(moved3, O_CREAT | O_WRONLY | O_CLOEXEC, 0600);
        assert(blocking >= 0);
        close(blocking);
        errno = 0;
        assert(ca_mp4_rename_files(dated, moved, 3, &later, NULL, 0) < 0 && errno == EEXIST);
        assert(access(dated, F_OK) == 0 && access(dated3, F_OK) == 0 && access(moved, F_OK) < 0);
        assert(stat(moved2, &st) == 0 && st.st_size == 5 && access(dated2, F_OK) < 0);
        unlink(dated); unlink(dated3); unlink(moved2); unlink(moved3); unlink(moved4);

        /* A file put under a new name just after the look found it free, as
         * by hand, is not replaced: the call fails (EEXIST), and that file and
         * the recording stay as they are. Nor is one put under an old name
         * before a failure takes a part back there: the part keeps its new
         * name. */
        {
            char race[256], race2[256], raced[256], raced2[256];
            snprintf(race, sizeof(race), "%s/race.mp4", directory);
            snprintf(race2, sizeof(race2), "%s/race_part0002.mp4", directory);
            snprintf(raced, sizeof(raced), "%s/raced.mp4", directory);
            snprintf(raced2, sizeof(raced2), "%s/raced_part0002.mp4", directory);
            const auto make = [](const char *name, const char *text) {
                const int fd = open(name, O_CREAT | O_EXCL | O_WRONLY | O_CLOEXEC, 0600);
                assert(fd >= 0 && write(fd, text, strlen(text)) == (ssize_t)strlen(text) && close(fd) == 0);
            };
            const auto holds = [](const char *name, const char *text) {
                char read_text[16];
                const int fd = open(name, O_RDONLY | O_CLOEXEC);
                if (fd < 0) return false;
                const ssize_t n = read(fd, read_text, sizeof(read_text));
                close(fd);
                return n == (ssize_t)strlen(text) && memcmp(read_text, text, (size_t)n) == 0;
            };
            make(race, "first");
            look_for = put_at = raced;
            errno = 0;
            assert(ca_mp4_rename_files(race, raced, 1, NULL, NULL, 0) < 0 && errno == EEXIST);
            assert(!look_for && holds(race, "first") && holds(raced, "put"));
            assert(unlink(raced) == 0);
            /* The second part's name: the first goes back. */
            make(race2, "second");
            look_for = put_at = raced2;
            errno = 0;
            assert(ca_mp4_rename_files(race, raced, 2, NULL, NULL, 0) < 0 && errno == EEXIST);
            assert(!look_for && holds(race, "first") && holds(race2, "second") && holds(raced2, "put"));
            assert(access(raced, F_OK) < 0);
            /* The second's new name still taken, and a file put under the
             * first's old name as that is looked up. */
            look_for = raced2;
            put_at = race;
            errno = 0;
            assert(ca_mp4_rename_files(race, raced, 2, NULL, NULL, 0) < 0 && errno == EEXIST);
            assert(!look_for && holds(race, "put") && holds(raced, "first") && holds(race2, "second") &&
                   holds(raced2, "put"));
            assert(unlink(race) == 0 && unlink(race2) == 0 && unlink(raced) == 0 && unlink(raced2) == 0);
        }

        /* A later part that another file has taken the place of under its
         * name, as one put there by hand: renaming the open recording, and
         * dating and renaming it once closed, with its files' identities,
         * leave that file as it is, name, contents and time, and do the
         * others. A file under the first part's name renames none (ENOENT).
         * (The put file was renamed and dated with the rest.) */
        slow_sync_ms = 20;
        assert(ca_mp4_open(&writer, path, 320, 240, 10) == 0);
        assert(frames_until(part2) && frames_until(part3_old));
        assert(ca_mp4_parts(writer) == 3);
        struct ca_file_id ids[4] = {};
        assert(ca_mp4_file_ids(writer, ids, 4) == 3 && ids[0].inode && ids[1].inode && ids[2].inode);
        assert(ca_mp4_file_ids(writer, ids, 1) == 3);
        struct stat made;
        assert(stat(part2, &made) == 0 && made.st_ino == ids[1].inode && made.st_dev == ids[1].device);
        const auto put_in_place = [](const char *name, const char *text) {
            char put[300];
            snprintf(put, sizeof(put), "%s.put", name);
            int file = open(put, O_CREAT | O_WRONLY | O_TRUNC | O_CLOEXEC, 0600);
            assert(file >= 0 && write(file, text, strlen(text)) == (ssize_t)strlen(text));
            const struct timespec old[2] = {{1000000, 0}, {1000000, 0}};
            assert(futimens(file, old) == 0);
            close(file);
            assert(rename(put, name) == 0);
        };
        /* Held open, the part's own file keeps its inode: a file made later
         * cannot take that number, as on some file systems once it is free. */
        const int part2_kept = open(part2, O_RDONLY | O_CLOEXEC);
        assert(part2_kept >= 0);
        put_in_place(part2, "a file put in its place");
        assert(!ca_mp4_first_part_replaced(writer));
        assert(ca_mp4_rename(writer, dated) == 0);
        assert(access(path, F_OK) < 0 && access(part3_old, F_OK) < 0);
        assert(access(dated, F_OK) == 0 && access(dated3, F_OK) == 0 && access(dated2, F_OK) < 0);
        assert(stat(part2, &st) == 0 && st.st_size == 23 && st.st_mtim.tv_sec == 1000000);
        char part4_dated[256];
        snprintf(part4_dated, sizeof(part4_dated), "%s/2026-12-21_19-22-05_678_C_part0004.mp4", directory);
        assert(frames_until(part4_dated) && ca_mp4_parts(writer) == 4);
        assert(ca_mp4_file_ids(writer, ids, 4) == 4 && ids[3].inode && !ids[3].closed);
        /* Closed, each part is known by its size and digest as it closed,
         * the second as recorded, not as the file put in its place. */
        unsigned closed_parts = 0;
        assert(ca_mp4_close_ids(writer, ids, 4, &closed_parts) == 0 && closed_parts == 4);
        for (const auto &id : ids) assert(id.closed && id.known && id.size > 23U);
        slow_sync_ms = 0;
        const struct timespec closed_at = {1797900300, 0};
        assert(ca_mp4_rename_files(dated, moved, 4, &closed_at, ids, 4) == 0);
        assert(stat(part2, &st) == 0 && st.st_size == 23 && st.st_mtim.tv_sec == 1000000);
        assert(access(moved2, F_OK) < 0 && access(dated, F_OK) < 0 && access(dated3, F_OK) < 0);
        const char *const recorded[] = {moved, moved3, moved4};
        for (const char *name : recorded) {
            assert(stat(name, &st) == 0 && st.st_size > 0);
            assert(st.st_mtim.tv_sec == closed_at.tv_sec && st.st_mtim.tv_nsec == closed_at.tv_nsec);
        }
        /* Dated again, the same: the put file, and a file put since under the
         * gap its part left, stay; then a part closed before it is put over
         * (the fourth, after the end) stays too. */
        put_in_place(moved2, "another file");
        put_in_place(moved4, "a file put there later");
        const struct timespec again = {1797900400, 0};
        assert(ca_mp4_rename_files(moved, moved, 4, &again, ids, 4) == 0);
        assert(stat(moved2, &st) == 0 && st.st_size == 12 && st.st_mtim.tv_sec == 1000000);
        assert(stat(moved4, &st) == 0 && st.st_size == 22 && st.st_mtim.tv_sec == 1000000);
        assert(stat(moved, &st) == 0 && st.st_mtim.tv_sec == again.tv_sec);
        assert(stat(moved3, &st) == 0 && st.st_mtim.tv_sec == again.tv_sec);
        /* Without the identities, as before: all are dated. */
        assert(ca_mp4_rename_files(moved, moved, 4, &again, NULL, 0) == 0);
        assert(stat(moved2, &st) == 0 && st.st_mtim.tv_sec == again.tv_sec);
        /* Another file under the first part's name: none are renamed. */
        put_in_place(moved, "a file put in place of the first");
        errno = 0;
        assert(ca_mp4_rename_files(moved, dated, 4, &closed_at, ids, 4) < 0 && errno == ENOENT);
        assert(access(moved3, F_OK) == 0 && access(dated, F_OK) < 0 && access(dated3, F_OK) < 0);
        assert(stat(moved, &st) == 0 && st.st_size == 32 && st.st_mtim.tv_sec == 1000000);
        close(part2_kept);
        unlink(part2); unlink(moved); unlink(moved2); unlink(moved3); unlink(moved4);

        /* Closed parts with another inode number, as Linux's FAT and exFAT
         * drivers give a closed file once it drops out of the inode cache:
         * here each is copied over itself, its contents and name as they
         * were. Told by their size and digest as they closed, they are still
         * the recording's, renamed and dated together; a part whose contents
         * are not stays as it is. (Told by their inodes, the first was taken
         * for a file put in its place, and none was renamed.) */
        slow_sync_ms = 20;
        assert(ca_mp4_open(&writer, path, 320, 240, 10) == 0);
        assert(frames_until(part2) && frames_until(part3_old));
        assert(ca_mp4_close_ids(writer, ids, 4, &closed_parts) == 0 && closed_parts == 3);
        slow_sync_ms = 0;
        const auto copy_over = [](const char *name, const char *extra) {
            char copy[300];
            snprintf(copy, sizeof(copy), "%s.copy", name);
            struct stat before;
            assert(stat(name, &before) == 0);
            const int from = open(name, O_RDONLY | O_CLOEXEC), to = open(copy, O_CREAT | O_WRONLY | O_TRUNC | O_CLOEXEC, 0600);
            assert(from >= 0 && to >= 0);
            char buffer[65536];
            for (ssize_t n; (n = read(from, buffer, sizeof(buffer))) > 0;) assert(write(to, buffer, (size_t)n) == n);
            if (extra) assert(write(to, extra, strlen(extra)) == (ssize_t)strlen(extra));
            close(from);
            close(to);
            assert(rename(copy, name) == 0);
            struct stat after;
            assert(stat(name, &after) == 0 && after.st_ino != before.st_ino);
        };
        copy_over(path, nullptr);
        copy_over(part2, nullptr);
        copy_over(part3_old, "and more");
        for (unsigned i = 0; i < 2; i++) {
            const char *name = i ? part2 : path;
            assert(stat(name, &st) == 0 && st.st_ino != ids[i].inode && !ca_file_id_replaced(name, &ids[i]));
        }
        assert(ca_file_id_replaced(part3_old, &ids[2]));
        const struct timespec renumbered_at = {1797900500, 0};
        assert(ca_mp4_rename_files(path, dated, 3, &renumbered_at, ids, 3) == 0);
        assert(access(path, F_OK) < 0 && access(part2, F_OK) < 0 && access(dated3, F_OK) < 0);
        const char *const renumbered[] = {dated, dated2};
        for (const char *name : renumbered) {
            assert(stat(name, &st) == 0 && st.st_size > 0);
            assert(st.st_mtim.tv_sec == renumbered_at.tv_sec && st.st_mtim.tv_nsec == renumbered_at.tv_nsec);
        }
        assert(stat(part3_old, &st) == 0 && st.st_mtim.tv_sec != renumbered_at.tv_sec);
        unlink(dated); unlink(dated2); unlink(part3_old);

        /* The first part put in place of after the recording moved to its
         * next: still told from it, as long as the recording is open. (It was
         * told only as the first part closed.) */
        slow_sync_ms = 20;
        assert(ca_mp4_open(&writer, path, 320, 240, 10) == 0);
        assert(frames_until(part2));
        assert(!ca_mp4_first_part_replaced(writer));
        put_in_place(path, "a file put in its place");
        assert(ca_mp4_first_part_replaced(writer));
        assert(ca_mp4_close(writer) == 0);
        slow_sync_ms = 0;
        unlink(path); unlink(part2); unlink(part3_old);
        fat = false;
        unsetenv("CAMERA_APP_RECORD_SEGMENT_BYTES");
    }

    /* A card that stalls for longer than the limit costs frames, not the
     * recording: the producer never waits and writing resumes at an IDR. */
    hold_sync = true;
    sync_calls = 0;
    assert(setenv("CAMERA_APP_RECORD_STALL_MS", "1500", 1) == 0);
    /* The encoder may deliver SPS/PPS apart from the IDR that needs them:
     * recording must still resume, so split the access unit that way. */
    /* a three-byte start code grows to four: at most twice the input */
    uint8_t *headers = (uint8_t*)(malloc(frame_length * 2)), *picture = (uint8_t*)(malloc(frame_length * 2));
    size_t headers_length = 0, picture_length = 0;
    assert(headers && picture);
    scan = 0;
    while (ca_annexb_next(data, frame_length, &scan, &nal, &length)) {
        if (!length) continue;
        unsigned type = data[nal] & 31U;
        uint8_t *out = type == 7U || type == 8U ? headers : picture;
        size_t *used = type == 7U || type == 8U ? &headers_length : &picture_length;
        memcpy(out + *used, "\0\0\0\1", 4); *used += 4;
        memcpy(out + *used, data + nal, length); *used += length;
    }
    assert(headers_length > 8 && picture_length > 8);
    assert(ca_mp4_open(&writer, path, 320, 240, 10) == 0);
    /* With pts timing the frames lost to the stall must not be charged to
     * the frame that resumes: it restarts at the nominal duration. */
    const bool pts_timing = argc == 2;
    uint64_t pts = 0;
    if (pts_timing) ca_mp4_use_pts_timing(writer);
    assert(ca_mp4_write_video(writer, data, frame_length, 0, true, fov(88)) == 0);
    wait_for_sync();
    for (unsigned i = 0; i < 150; i++) {
        pts += 20000;
        assert(ca_mp4_write_video(writer, headers, headers_length, pts, false, fov(88)) == 0);
        assert(ca_mp4_write_video(writer, picture, picture_length, pts, true, fov(88)) == 0);
        nanosleep(&delay, NULL);
    }
    release_sync();
    /* the queue drains within a write interval; frames then record again */
    const struct timespec settle = {.tv_sec = 1, .tv_nsec = 300000000};
    nanosleep(&settle, NULL);
    for (unsigned i = 0; i < 5; i++) {
        pts += 20000;
        assert(ca_mp4_write_video(writer, headers, headers_length, pts, false, fov(88)) == 0);
        assert(ca_mp4_write_video(writer, picture, picture_length, pts, true, fov(88)) == 0);
    }
    free(headers); free(picture);
    assert(ca_mp4_close(writer) == 0);
    if (pts_timing) check_pts_durations(path, 1800, 9000);
    /* about 1.5 s of the 3 s stall was kept, then the last five frames */
    assert(stat(path, &st) == 0 && st.st_size > (off_t)(60 * frame_length) &&
           st.st_size < (off_t)(120 * frame_length));
    unlink(path);
    unsetenv("CAMERA_APP_RECORD_STALL_MS");

    /* A first frame that arrives long after open is not a stalled card: the
     * header queued at open must not count against the stall limit. */
    hold_sync = false;
    sync_calls = 0;
    assert(setenv("CAMERA_APP_RECORD_STALL_MS", "1000", 1) == 0);
    assert(ca_mp4_open(&writer, path, 320, 240, 10) == 0);
    const struct timespec late_start = {.tv_sec = 1, .tv_nsec = 300000000};
    nanosleep(&late_start, NULL);
    for (unsigned i = 0; i < 10; i++)
        assert(ca_mp4_write_video(writer, data, frame_length, 0, true, fov(88)) == 0);
    /* the first sync is done; the index written at close needs another */
    wait_for_sync();
    nanosleep(&delay, NULL);
    pthread_mutex_lock(&lock);
    unsigned before_close = sync_calls;
    pthread_mutex_unlock(&lock);
    assert(ca_mp4_close(writer) == 0);
    /* MPEG-TS has no index, so its close only syncs if frames were pending */
    assert(argc == 3 ? sync_calls >= before_close : sync_calls == before_close + 1);
    assert(stat(path, &st) == 0 && st.st_size > (off_t)(10 * frame_length));
    unlink(path);
    unsetenv("CAMERA_APP_RECORD_STALL_MS");

    /* An asynchronous I/O failure must still reach the caller at close. */
    sync_calls = 0;
    hold_sync = true;
    fail_sync = true;
    assert(ca_mp4_open(&writer, path, 320, 240, 10) == 0);
    assert(ca_mp4_write_video(writer, data, frame_length, 0, true, fov(88)) == 0);
    wait_for_sync();
    release_sync();
    errno = 0;
    assert(ca_mp4_close(writer) < 0 && errno == EIO);
    unlink(path);

    /* Closing before the first frame also shuts down the waiting worker. */
    fail_sync = false;
    sync_calls = 0;
    assert(ca_mp4_open(&writer, path, 320, 240, 10) == 0);
    assert(ca_mp4_close(writer) == 0 && sync_calls == 1);
    unlink(path);
    rmdir(directory);
    free(data);
    puts("PASS blocked background sync: frame progress, bounded requests, download locks, stall drops, close and I/O failure; renaming a recording and its parts"
         ", leaving alone a file put in place of one, closed parts known by their contents");
    return 0;
}
