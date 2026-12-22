#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "camera_app/early_files.h"
#include "camera_app/clock_source.h"
#include "camera_app/log.h"
#include "camera_app/still.h"

#include <errno.h>
#include <limits.h>
#include <new>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <string>
#include <vector>

/* A clock unset for hours still keeps every file; past these, the rest keep
 * the dates they were saved with. */
#define EARLY_PHOTOS_MAX 2000U
#define EARLY_RECORDINGS_MAX 200U

namespace {
struct early_photo {
    std::string root, path;
    char suffix;
    ca_clock_pair taken;
    ca_metadata metadata;
};
struct early_recording {
    unsigned number;
    std::string root, base;
    std::vector<std::string> paths;
    ca_clock_pair started, ended_at;
    bool ended;
};
int64_t nanoseconds(const timespec &t)
{
    return (int64_t)t.tv_sec * INT64_C(1000000000) + (int64_t)t.tv_nsec;
}
timespec from_nanoseconds(int64_t value)
{
    timespec t;
    t.tv_sec = (time_t)(value / INT64_C(1000000000));
    t.tv_nsec = (long)(value % INT64_C(1000000000));
    if (t.tv_nsec < 0) {
        t.tv_nsec += 1000000000L;
        t.tv_sec--;
    }
    return t;
}
}

struct ca_early_files {
    pthread_mutex_t lock;
    std::vector<early_photo> photos;
    std::vector<early_recording> recordings;
    unsigned next_number = 1;
    bool full_logged = false;
    /* A worker thread exists (worker_done: it has finished, to be joined). */
    bool worker_started = false, worker_done = false, worker_failed_logged = false;
    pthread_t worker;
    ca_early_rename_fn rename_recording = nullptr;
    void *opaque = nullptr;
};

void ca_clock_pair_now(struct ca_clock_pair *pair)
{
    if (!pair) return;
    if (clock_gettime(CLOCK_REALTIME, &pair->realtime) < 0) pair->realtime = {};
    if (clock_gettime(CLOCK_BOOTTIME, &pair->boottime) < 0) pair->boottime = {};
}

int ca_recording_base(char *output, size_t size, const char *root, const struct timespec *at)
{
    struct tm local;
    if (!output || !size || !root || !at || localtime_r(&at->tv_sec, &local) == NULL) {
        errno = EINVAL;
        return -1;
    }
    const int length = snprintf(output, size, "%s/%04d-%02d-%02d_%02d-%02d-%02d_%03ld", root,
                                local.tm_year + 1900, local.tm_mon + 1, local.tm_mday, local.tm_hour,
                                local.tm_min, local.tm_sec, at->tv_nsec / 1000000L);
    if (length < 0 || (size_t)length >= size) {
        errno = ENAMETOOLONG;
        return -1;
    }
    return 0;
}

struct ca_early_files *ca_early_files_create(ca_early_rename_fn rename_recording, void *opaque)
{
    if (!rename_recording) {
        errno = EINVAL;
        return nullptr;
    }
    auto *files = new (std::nothrow) ca_early_files();
    if (!files) return nullptr;
    pthread_mutex_init(&files->lock, NULL);
    files->rename_recording = rename_recording;
    files->opaque = opaque;
    return files;
}

void ca_early_files_destroy(struct ca_early_files *files)
{
    if (!files) return;
    pthread_mutex_lock(&files->lock);
    const bool started = files->worker_started;
    files->worker_started = false;
    pthread_mutex_unlock(&files->lock);
    if (started) pthread_join(files->worker, NULL);
    pthread_mutex_destroy(&files->lock);
    delete files;
}

/* Under files->lock. */
static bool room(struct ca_early_files *files, bool photo)
{
    if (photo ? files->photos.size() < EARLY_PHOTOS_MAX : files->recordings.size() < EARLY_RECORDINGS_MAX)
        return true;
    if (!files->full_logged) {
        files->full_logged = true;
        ca_log("too many files saved before the clock was set: later ones keep their dates");
    }
    return false;
}

void ca_early_files_photo(struct ca_early_files *files, const char *root, char suffix, const char *path,
                          const struct ca_clock_pair *taken, const struct ca_metadata *metadata)
{
    if (!files || !root || !path || !taken || !metadata) return;
    pthread_mutex_lock(&files->lock);
    if (room(files, true)) files->photos.push_back(early_photo{root, path, suffix, *taken, *metadata});
    pthread_mutex_unlock(&files->lock);
}

unsigned ca_early_files_recording(struct ca_early_files *files, const char *root, const char *base,
                                  const char *const *paths, unsigned count, const struct ca_clock_pair *started)
{
    if (!files || !root || !base || !paths || !count || !started) return 0;
    early_recording recording{};
    recording.root = root;
    recording.base = base;
    for (unsigned i = 0; i < count; i++)
        if (paths[i] && *paths[i]) recording.paths.push_back(paths[i]);
    recording.started = *started;
    pthread_mutex_lock(&files->lock);
    unsigned number = 0;
    if (room(files, false)) {
        number = recording.number = files->next_number++;
        if (!files->next_number) files->next_number = 1;
        files->recordings.push_back(recording);
    }
    pthread_mutex_unlock(&files->lock);
    return number;
}

void ca_early_files_recording_ended(struct ca_early_files *files, unsigned number,
                                    const struct ca_clock_pair *ended)
{
    if (!files || !number || !ended) return;
    pthread_mutex_lock(&files->lock);
    for (auto &recording : files->recordings) {
        if (recording.number != number) continue;
        recording.ended = true;
        recording.ended_at = *ended;
    }
    pthread_mutex_unlock(&files->lock);
}

unsigned ca_early_files_run(struct ca_early_files *files, const struct ca_clock_pair *now)
{
    if (!files || !now || !ca_clock_valid(now->realtime.tv_sec)) return 0;
    /* The right time of a moment on the boot clock. */
    const int64_t offset = nanoseconds(now->realtime) - nanoseconds(now->boottime);
    std::vector<early_photo> photos;
    std::vector<early_recording> recordings;
    pthread_mutex_lock(&files->lock);
    photos.swap(files->photos);
    recordings.swap(files->recordings);
    pthread_mutex_unlock(&files->lock);
    if (photos.empty() && recordings.empty()) return 0;
    /* How far the clock moved, for the log. */
    const ca_clock_pair &first = recordings.empty() ? photos.front().taken : recordings.front().started;
    const double step_s = (double)(offset - (nanoseconds(first.realtime) - nanoseconds(first.boottime))) * 1e-9;

    unsigned redated = 0, failed = 0;
    for (const auto &recording : recordings) {
        const timespec started = from_nanoseconds(nanoseconds(recording.started.boottime) + offset);
        const timespec ended = from_nanoseconds(nanoseconds(recording.ended_at.boottime) + offset);
        char base[PATH_MAX];
        if (ca_recording_base(base, sizeof(base), recording.root.c_str(), &started) < 0) {
            ca_log("recording %s not re-dated: %s", recording.base.c_str(), strerror(errno));
            failed += (unsigned)recording.paths.size();
            continue;
        }
        for (const auto &path : recording.paths) {
            if (path.compare(0, recording.base.size(), recording.base) != 0) {
                failed++;
                continue;
            }
            const std::string to = std::string(base) + path.substr(recording.base.size());
            if (files->rename_recording(files->opaque, path.c_str(), to.c_str(),
                                        recording.ended ? &ended : nullptr) == 0) {
                ca_log("re-dated recording %s as %s", path.c_str(), to.c_str());
                redated++;
            } else if (errno != ENOENT) {
                /* Gone is fine: a thermal file without video is removed. */
                ca_log("recording %s not re-dated: %s", path.c_str(), strerror(errno));
                failed++;
            }
        }
    }
    for (const auto &photo : photos) {
        const timespec taken = from_nanoseconds(nanoseconds(photo.taken.boottime) + offset);
        char path[PATH_MAX];
        if (ca_still_redate_jpeg(photo.root.c_str(), photo.suffix, photo.path.c_str(), &photo.taken.realtime,
                                 &taken, &photo.metadata, path, sizeof(path)) == 0) {
            ca_log("re-dated photo %s as %s", photo.path.c_str(), path);
            redated++;
        } else {
            ca_log("photo %s not re-dated: %s", photo.path.c_str(),
                   errno == EILSEQ ? "changed since it was saved" : strerror(errno));
            failed++;
        }
    }
    ca_log("%u files saved before the clock was set re-dated (the clock moved %+.0f s)%s", redated, step_s,
           failed ? "; some not, see above" : "");
    return redated;
}

static void *worker_main(void *opaque)
{
    auto *files = static_cast<ca_early_files *>(opaque);
    ca_clock_pair now;
    ca_clock_pair_now(&now);
    (void)ca_early_files_run(files, &now);
    pthread_mutex_lock(&files->lock);
    files->worker_done = true;
    pthread_mutex_unlock(&files->lock);
    return NULL;
}

void ca_early_files_periodic(struct ca_early_files *files)
{
    if (!files) return;
    bool join = false;
    pthread_mutex_lock(&files->lock);
    if (files->worker_started && files->worker_done) {
        join = true;
        files->worker_started = false;
    }
    const bool pending = !files->photos.empty() || !files->recordings.empty();
    pthread_mutex_unlock(&files->lock);
    if (join) pthread_join(files->worker, NULL);
    if (!pending) return;
    struct timespec now;
    if (clock_gettime(CLOCK_REALTIME, &now) < 0 || !ca_clock_valid(now.tv_sec)) return;
    pthread_mutex_lock(&files->lock);
    if (!files->worker_started) {
        files->worker_done = false;
        const int error = pthread_create(&files->worker, NULL, worker_main, files);
        if (error == 0) files->worker_started = true;
        else if (!files->worker_failed_logged) {
            files->worker_failed_logged = true;
            ca_log("files saved before the clock was set not re-dated yet: %s", strerror(error));
        }
    }
    pthread_mutex_unlock(&files->lock);
}
