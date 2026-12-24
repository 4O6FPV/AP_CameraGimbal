#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "camera_app/early_files.h"
#include "camera_app/clock_source.h"
#include "camera_app/log.h"
#include "camera_app/mp4.h"
#include "camera_app/still.h"

#include <atomic>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <new>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <sys/stat.h>
#include <unistd.h>
#include <vector>

/* A clock unset for hours still keeps every file; past these, the rest keep
 * the dates they were saved with. */
#define EARLY_PHOTOS_MAX 2000U
#define EARLY_RECORDINGS_MAX 200U

namespace {
/* A saved file's size and a digest of its start. With the mount, they tell it
 * from another card's file of the same name: Linux can give the next card the
 * mount ID of the last one. Not its time: a FAT card keeps none before 1980,
 * so a time from before the clock was set reads back as 1980 once the file
 * is read from the card again. */
struct file_mark {
    bool known;
    off_t size;
    uint64_t digest;
};
/* mount: which mount root was on as the file was saved (mount_of); mark: the
 * file as it was saved, marks: a recording's files as each closed. parts: how
 * many files each path has (its _partNNNN ones too), given as it closed, 0 if
 * not known; ids: those files' identities as they were recorded, empty if
 * not known. closed: a file closed before the recording ended, as after a
 * write error, at closed_at; the others close as it ends. replaced: a file
 * another took the place of under its name, left alone. renamed: the clock
 * was set while it recorded, so its files have their new names, and only
 * their times wait for its end. marks, parts, ids, closed, closed_at and
 * replaced hold one entry for each path. */
struct early_photo {
    std::string root, path;
    char suffix;
    ca_clock_pair taken;
    ca_metadata metadata;
    size_t segments_length;
    uint64_t segments_digest, mount;
    file_mark mark;
};
struct early_recording {
    unsigned number;
    /* base: of the names its files have; saved_base: of those they were
     * saved under. */
    std::string root, base, saved_base;
    std::vector<std::string> paths;
    ca_clock_pair started, ended_at;
    bool ended, renamed;
    uint64_t mount;
    std::vector<file_mark> marks;
    std::vector<unsigned> parts;
    std::vector<std::vector<ca_file_id>> ids;
    std::vector<bool> closed;
    std::vector<ca_clock_pair> closed_at;
    std::vector<bool> replaced;
};
/* An end that came while its recording was being re-dated: of the whole
 * recording, or (file) of its file at index alone; or (replaced) word that
 * another file took the place of that one. */
struct late_end {
    unsigned number;
    bool file;
    unsigned index;
    ca_clock_pair ended;
    std::vector<unsigned> parts;
    std::vector<std::vector<ca_file_id>> ids;
    bool replaced = false;
};
/* The file at path now; not known, with errno set, when it cannot be read.
 * The digest is FNV-1a of its first 64 KiB. */
file_mark mark_of(const std::string &path)
{
    file_mark mark{};
    const int fd = open(path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) return mark;
    struct stat st;
    unsigned char buffer[16384];
    uint64_t digest = UINT64_C(14695981039346656037);
    size_t total = 0;
    bool ok = fstat(fd, &st) == 0;
    while (ok && total < 65536U) {
        const ssize_t n = read(fd, buffer, sizeof(buffer));
        if (n < 0 && errno == EINTR) continue;
        if (n < 0) ok = false;
        if (n <= 0) break;
        for (ssize_t i = 0; i < n && total < 65536U; i++, total++) {
            digest ^= buffer[i];
            digest *= UINT64_C(1099511628211);
        }
    }
    const int saved = errno;
    close(fd);
    if (ok) {
        mark.known = true;
        mark.size = st.st_size;
        mark.digest = digest;
    }
    errno = saved;
    return mark;
}
bool same_file(const file_mark &saved, const file_mark &now)
{
    return saved.known && now.known && saved.size == now.size && saved.digest == now.digest;
}
/* What a recording's files have once it ended, but those closed before it:
 * their marks, parts and the parts' identities. */
void end_recording(early_recording &recording, const ca_clock_pair &ended, const std::vector<unsigned> &parts,
                   const std::vector<std::vector<ca_file_id>> &ids)
{
    recording.ended = true;
    recording.ended_at = ended;
    for (size_t i = 0; i < recording.paths.size(); i++) {
        if (recording.closed[i]) continue;
        recording.marks[i] = recording.paths[i].empty() ? file_mark{} : mark_of(recording.paths[i]);
        recording.parts[i] = i < parts.size() ? parts[i] : 0U;
        recording.ids[i] = i < ids.size() ? ids[i] : std::vector<ca_file_id>();
    }
}
/* One of its files, closed while the recording goes on. */
void end_file(early_recording &recording, unsigned index, const ca_clock_pair &ended, unsigned parts,
              const std::vector<ca_file_id> &ids)
{
    if (recording.ended || index >= recording.paths.size() || recording.paths[index].empty()) return;
    recording.closed[index] = true;
    recording.closed_at[index] = ended;
    recording.marks[index] = mark_of(recording.paths[index]);
    recording.parts[index] = parts;
    recording.ids[index] = ids;
}
/* The identities of its files at i, for the camera backend; null if not
 * known. */
const ca_file_id *file_ids(const early_recording &recording, size_t i)
{
    return recording.ids[i].empty() ? nullptr : recording.ids[i].data();
}
/* When its file at i closed: before the recording ended, or as it did. */
const ca_clock_pair &file_end(const early_recording &recording, size_t i)
{
    return recording.closed[i] ? recording.closed_at[i] : recording.ended_at;
}
/* An end, as it came. */
void take_end(early_recording &recording, const late_end &end)
{
    if (end.replaced) {
        if (end.index < recording.replaced.size()) recording.replaced[end.index] = true;
    } else if (end.file) {
        end_file(recording, end.index, end.ended, end.parts.empty() ? 0U : end.parts[0],
                 end.ids.empty() ? std::vector<ca_file_id>() : end.ids[0]);
    } else {
        end_recording(recording, end.ended, end.parts, end.ids);
    }
}
/* Whether a run has work: photos, ended recordings, or ones not renamed yet. */
bool ready(const early_recording &recording)
{
    return recording.ended || !recording.renamed;
}
/* Which mount a folder is on, 0 when it cannot be opened: a card swapped, or
 * remounted, since gives another. Linux names the mount in /proc/self/fdinfo;
 * elsewhere the device number stands in. */
uint64_t mount_of(const std::string &folder)
{
    const int fd = open(folder.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (fd < 0) return 0;
    uint64_t mount = 0;
    char name[64];
    snprintf(name, sizeof(name), "/proc/self/fdinfo/%d", fd);
    if (FILE *info = fopen(name, "r")) {
        char line[128];
        unsigned long long id;
        while (fgets(line, sizeof(line), info))
            if (sscanf(line, "mnt_id: %llu", &id) == 1) {
                mount = ((uint64_t)id << 1) | 1U;
                break;
            }
        fclose(info);
    }
    struct stat st;
    if (!mount && fstat(fd, &st) == 0) mount = ((uint64_t)st.st_dev << 1) + 2U;
    close(fd);
    return mount;
}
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
    std::vector<late_end> late_ends;
    unsigned next_number = 1;
    bool full_logged = false;
    /* A worker thread exists (worker_done: it has finished, to be joined). */
    bool worker_started = false, worker_done = false, worker_failed_logged = false;
    /* Runs going, which hold every file from the uploader (ca_early_files_holds). */
    unsigned running = 0;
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
    /* As written, in the time zone of now; a later one changes nothing. */
    size_t length;
    uint64_t digest;
    if (ca_still_segments_digest(metadata, &taken->realtime, &length, &digest) < 0) return;
    const uint64_t mount = mount_of(root);
    const file_mark mark = mark_of(path);
    pthread_mutex_lock(&files->lock);
    if (room(files, true))
        files->photos.push_back(early_photo{root, path, suffix, *taken, *metadata, length, digest, mount, mark});
    pthread_mutex_unlock(&files->lock);
}

unsigned ca_early_files_recording(struct ca_early_files *files, const char *root, const char *base,
                                  const char *const *paths, unsigned count, const struct ca_clock_pair *started)
{
    if (!files || !root || !base || !paths || !count || !started) return 0;
    early_recording recording{};
    recording.root = root;
    recording.base = base;
    recording.saved_base = base;
    recording.mount = mount_of(root);
    for (unsigned i = 0; i < count; i++)
        if (paths[i] && *paths[i]) recording.paths.push_back(paths[i]);
    recording.marks.assign(recording.paths.size(), file_mark{});
    recording.parts.assign(recording.paths.size(), 0U);
    recording.ids.assign(recording.paths.size(), std::vector<ca_file_id>());
    recording.closed.assign(recording.paths.size(), false);
    recording.closed_at.assign(recording.paths.size(), ca_clock_pair{});
    recording.replaced.assign(recording.paths.size(), false);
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

/* An end of a recording or of one of its files: taken now, its files closed
 * as they will stay; or, if the recording is not queued, being re-dated now
 * or never kept, by the run that holds it as it puts it back. */
static void add_end(struct ca_early_files *files, const late_end &end)
{
    pthread_mutex_lock(&files->lock);
    bool found = false;
    for (auto &recording : files->recordings) {
        if (recording.number != end.number) continue;
        take_end(recording, end);
        found = true;
    }
    if (!found && files->late_ends.size() < EARLY_RECORDINGS_MAX) files->late_ends.push_back(end);
    pthread_mutex_unlock(&files->lock);
}

/* A file's identities, as many as its parts, as given; empty if not. */
static std::vector<ca_file_id> ids_of(const struct ca_file_id *ids, unsigned parts)
{
    return ids ? std::vector<ca_file_id>(ids, ids + parts) : std::vector<ca_file_id>();
}

void ca_early_files_recording_ended(struct ca_early_files *files, unsigned number,
                                    const struct ca_clock_pair *ended, const unsigned *parts,
                                    const struct ca_file_id *const *ids, unsigned count)
{
    if (!files || !number || !ended) return;
    const std::vector<unsigned> counts = parts ? std::vector<unsigned>(parts, parts + count) : std::vector<unsigned>();
    std::vector<std::vector<ca_file_id>> known;
    for (unsigned i = 0; parts && ids && i < count; i++) known.push_back(ids_of(ids[i], parts[i]));
    add_end(files, late_end{number, false, 0U, *ended, counts, known});
}

void ca_early_files_file_ended(struct ca_early_files *files, unsigned number, unsigned index,
                               const struct ca_clock_pair *ended, unsigned parts, const struct ca_file_id *ids)
{
    if (!files || !number || !ended) return;
    add_end(files, late_end{number, true, index, *ended, std::vector<unsigned>{parts},
                            std::vector<std::vector<ca_file_id>>{ids_of(ids, parts)}});
}

void ca_early_files_file_replaced(struct ca_early_files *files, unsigned number, unsigned index)
{
    if (!files || !number) return;
    late_end end{number, true, index, ca_clock_pair{}, std::vector<unsigned>(), {}};
    end.replaced = true;
    add_end(files, end);
}

unsigned ca_early_files_run(struct ca_early_files *files, const struct ca_clock_pair *now)
{
    if (!files || !now || !ca_clock_valid(now->realtime.tv_sec)) return 0;
    /* The right time of a moment on the boot clock. */
    const int64_t offset = nanoseconds(now->realtime) - nanoseconds(now->boottime);
    std::vector<early_photo> photos;
    std::vector<early_recording> recordings, waiting;
    pthread_mutex_lock(&files->lock);
    photos.swap(files->photos);
    /* Renamed recordings still running wait in the queue for their end. */
    for (auto &recording : files->recordings) (ready(recording) ? recordings : waiting).push_back(recording);
    files->recordings.swap(waiting);
    /* Out of the queue, but not done with: held from the uploader as they go
     * (ca_early_files_holds). */
    const bool work = !photos.empty() || !recordings.empty();
    if (work) files->running++;
    pthread_mutex_unlock(&files->lock);
    if (!work) return 0;
#ifdef CAMERA_APP_HOST
    /* Tests: the first run waits CAMERA_APP_TEST_REDATE_WAIT_MS here, with
     * what it took from the queue, so that a recording can end as it goes. */
    static std::atomic<bool> waited{false};
    if (const char *wait = getenv("CAMERA_APP_TEST_REDATE_WAIT_MS"))
        if (atol(wait) > 0 && !waited.exchange(true)) {
            ca_log("re-dating run waits %ld ms first (CAMERA_APP_TEST_REDATE_WAIT_MS)", atol(wait));
            const struct timespec pause = {atol(wait) / 1000, atol(wait) % 1000 * 1000000L};
            (void)nanosleep(&pause, NULL);
        }
#endif
    /* How far the clock moved, for the log. */
    const ca_clock_pair &first = recordings.empty() ? photos.front().taken : recordings.front().started;
    const double step_s = (double)(offset - (nanoseconds(first.realtime) - nanoseconds(first.boottime))) * 1e-9;

    /* dated: files renamed earlier given their times at the end; the log's
     * count is of the others, renamed now. */
    unsigned redated = 0, dated = 0, failed = 0;
    /* A file of that name on another card is not the one saved: why one may
     * not be, or null. A recording still open is its writer's own file. */
    const auto not_saved_file = [](const std::string &root, uint64_t mount) -> const char * {
        if (!mount) return "its card could not be checked";
        return mount_of(root) != mount ? "the card was changed since" : nullptr;
    };
    /* Renamed while they recorded: back in the queue, to be dated at their end. */
    std::vector<early_recording> renamed;
    for (const auto &recording : recordings) {
        if (const char *why = not_saved_file(recording.root, recording.mount)) {
            if (recording.renamed) {
                ca_log("recording %s not dated: %s", recording.base.c_str(), why);
                continue;
            }
            ca_log("recording %s not re-dated: %s", recording.base.c_str(), why);
            failed += (unsigned)recording.paths.size();
            continue;
        }
        const timespec started = from_nanoseconds(nanoseconds(recording.started.boottime) + offset);
        /* The right time its file at i closed. */
        const auto closed_time = [&](size_t i) {
            return from_nanoseconds(nanoseconds(file_end(recording, i).boottime) + offset);
        };
        char base[PATH_MAX];
        if (recording.renamed) {
            /* Renamed as it recorded, and ended since: the times of all its
             * files, and the name of one that closed as it was renamed. */
            for (size_t i = 0; i < recording.paths.size(); i++) {
                const std::string &path = recording.paths[i];
                if (path.empty()) continue;  /* not renamed: gone, or failed */
                if (recording.replaced[i]) {
                    ca_log("recording %s not dated: another file took its place", path.c_str());
                    continue;
                }
                const file_mark now = mark_of(path);
                if (!now.known && errno == ENOENT) continue;
                if (!same_file(recording.marks[i], now)) {
                    ca_log("recording %s not dated: %s", path.c_str(),
                           now.known ? "the card was changed since" : strerror(errno));
                    continue;
                }
                const timespec ended = closed_time(i);
                const bool moved = path.compare(0, recording.base.size(), recording.base) == 0;
                const std::string to = moved ? path : recording.base + path.substr(recording.saved_base.size());
                if (files->rename_recording(files->opaque, path.c_str(), to.c_str(), &ended,
                                            recording.parts[i], file_ids(recording, i)) == 0) {
                    if (moved) {
                        ca_log("dated recording %s by its end", path.c_str());
                        dated++;
                    } else {
                        ca_log("re-dated recording %s as %s", path.c_str(), to.c_str());
                        redated++;
                    }
                } else if (errno != ENOENT) {
                    ca_log("recording %s not %s: %s", path.c_str(), moved ? "dated" : "re-dated", strerror(errno));
                    if (!moved) failed++;
                }
            }
            continue;
        }
        if (ca_recording_base(base, sizeof(base), recording.root.c_str(), &started) < 0) {
            ca_log("recording %s not re-dated: %s", recording.base.c_str(), strerror(errno));
            failed += (unsigned)recording.paths.size();
            continue;
        }
        /* Its paths in the same order, as its end gives their parts; empty
         * for one not renamed. */
        early_recording next = recording;
        next.renamed = true;
        next.base = base;
        next.paths.assign(recording.paths.size(), std::string());
        bool any_renamed = false, deferred = false;
        for (size_t i = 0; i < recording.paths.size(); i++) {
            const std::string &path = recording.paths[i];
            if (recording.replaced[i]) {
                ca_log("recording %s not re-dated: another file took its place", path.c_str());
                continue;
            }
            if (path.compare(0, recording.base.size(), recording.base) != 0) {
                failed++;
                continue;
            }
            /* Closed, it is as it closed, and takes the time it did; open, it
             * is its writer's own file. */
            const bool closed = recording.ended || recording.closed[i];
            if (closed) {
                const file_mark now = mark_of(path);
                if (!now.known && errno == ENOENT) continue;  /* gone: see below */
                if (!same_file(recording.marks[i], now)) {
                    ca_log("recording %s not re-dated: %s", path.c_str(),
                           now.known ? "the card was changed since" : strerror(errno));
                    failed++;
                    continue;
                }
            }
            const std::string to = std::string(base) + path.substr(recording.base.size());
            const timespec ended = closed_time(i);
            if (files->rename_recording(files->opaque, path.c_str(), to.c_str(), closed ? &ended : nullptr,
                                        closed ? recording.parts[i] : 0U,
                                        closed ? file_ids(recording, i) : nullptr) == 0) {
                ca_log("re-dated recording %s as %s", path.c_str(), to.c_str());
                redated++;
                next.paths[i] = to;
                any_renamed = true;
            } else if (errno == EAGAIN && !closed) {
                /* Closed as this run went, without its part count: renamed
                 * with its end, which gives it, not now, when a leftover part
                 * of the same name could go with it. */
                next.paths[i] = path;
                deferred = true;
            } else if (errno != ENOENT) {
                /* Gone is fine: a thermal file without video is removed. */
                ca_log("recording %s not re-dated: %s", path.c_str(), strerror(errno));
                failed++;
            }
        }
        /* Still recording: dated once it ends (ca_early_files_recording_ended),
         * also a file of it closed before. */
        if (!recording.ended && (any_renamed || deferred)) renamed.push_back(next);
    }
    if (!renamed.empty()) {
        pthread_mutex_lock(&files->lock);
        for (auto &recording : renamed) {
            for (const auto &end : files->late_ends)
                if (end.number == recording.number) take_end(recording, end);
            files->recordings.push_back(recording);
        }
        pthread_mutex_unlock(&files->lock);
    }
    for (const auto &photo : photos) {
        const file_mark now = mark_of(photo.path);
        const char *why = not_saved_file(photo.root, photo.mount);
        if (!why && now.known && !same_file(photo.mark, now))
            why = photo.mark.known ? "the card was changed since" : "it could not be checked when saved";
        if (why) {
            ca_log("photo %s not re-dated: %s", photo.path.c_str(), why);
            failed++;
            continue;
        }
        const timespec taken = from_nanoseconds(nanoseconds(photo.taken.boottime) + offset);
        char path[PATH_MAX];
        if (ca_still_redate_jpeg(photo.root.c_str(), photo.suffix, photo.path.c_str(), photo.segments_length,
                                 photo.segments_digest, &taken, &photo.metadata, path, sizeof(path)) == 0) {
            ca_log("re-dated photo %s as %s", photo.path.c_str(), path);
            redated++;
        } else {
            ca_log("photo %s not re-dated: %s", photo.path.c_str(),
                   errno == EILSEQ   ? "changed since it was saved"
                   : errno == ESTALE ? "another file took its place"
                   : errno == EEXIST ? "another file took its new name"
                                     : strerror(errno));
            failed++;
        }
    }
    if (redated || failed)
        ca_log("%u files saved before the clock was set re-dated (the clock moved %+.0f s)%s", redated, step_s,
               failed ? "; some not, see above" : "");
    pthread_mutex_lock(&files->lock);
    files->late_ends.clear();  /* the rest were for recordings not kept */
    files->running--;
    pthread_mutex_unlock(&files->lock);
    return redated + dated;
}

/* Whether name is path, or one of its later parts: <stem>_partNNNN<extension>. */
static bool file_or_part(const std::string &name, const std::string &path)
{
    if (name == path) return true;
    const size_t slash = path.rfind('/');
    size_t dot = path.rfind('.');
    if (dot == std::string::npos || (slash != std::string::npos && dot < slash)) dot = path.size();
    const std::string stem = path.substr(0, dot) + "_part", extension = path.substr(dot);
    if (name.size() <= stem.size() + extension.size() || name.compare(0, stem.size(), stem) != 0 ||
        name.compare(name.size() - extension.size(), extension.size(), extension) != 0)
        return false;
    for (size_t i = stem.size(); i < name.size() - extension.size(); i++)
        if (name[i] < '0' || name[i] > '9') return false;
    return true;
}

bool ca_early_files_holds(struct ca_early_files *files, const char *path)
{
    if (!files || !path) return false;
    const std::string name = path;
    pthread_mutex_lock(&files->lock);
    bool held = files->running > 0;
    for (size_t i = 0; !held && i < files->photos.size(); i++) held = files->photos[i].path == name;
    for (size_t i = 0; !held && i < files->recordings.size(); i++)
        for (const std::string &file : files->recordings[i].paths)
            if (!file.empty() && file_or_part(name, file)) {
                held = true;
                break;
            }
    pthread_mutex_unlock(&files->lock);
    return held;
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

unsigned ca_early_files_finish(struct ca_early_files *files)
{
    if (!files) return 0;
    pthread_mutex_lock(&files->lock);
    const bool started = files->worker_started;
    files->worker_started = false;
    pthread_mutex_unlock(&files->lock);
    if (started) pthread_join(files->worker, NULL);
    struct timespec now;
    if (clock_gettime(CLOCK_REALTIME, &now) < 0 || !ca_clock_valid(now.tv_sec)) return 0;
    ca_clock_pair clocks;
    ca_clock_pair_now(&clocks);
    return ca_early_files_run(files, &clocks);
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
    bool pending = !files->photos.empty();
    for (const auto &recording : files->recordings) pending = pending || ready(recording);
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
