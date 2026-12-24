/* Photos and recordings saved while the clock was unset take the dates they
 * should have had once it is set (Z2-Mini, APCAM_HAVE_DATED_FILES): names,
 * day folders, EXIF and XMP dates, file times; a photo changed since is left
 * alone, one saved before a time zone change is not; a new copy synced, by the
 * descriptor that wrote it, then its folders, before its original goes; a
 * recording still running is renamed, and dated once it ends, each file by
 * when it closed, also ends that come while a run holds the recording; each
 * file's own part count goes with it, and one that closed as it was renamed
 * waits for it; as media closes, what has ended is dated at once; files on a
 * swapped card are left alone, also one mounted with the same ID, and so are
 * files whose mount was unknown, but not files whose time a FAT card changed;
 * a file another took the place of under its name is left alone, also with
 * word of it during a run; nothing happens while the clock is unset; the
 * worker thread. */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "camera_app/early_files.h"
#include "camera_app/metadata.h"
#include "camera_app/mp4.h"
#include "camera_app/still.h"

#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <functional>
#include <initializer_list>
#include <limits.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <tuple>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include <vector>

#if defined(__linux__) && defined(__GLIBC__)
#include <mutex>
#include <sys/syscall.h>
/* fsync and unlink as the code under test calls them, in order; an fsync of a
 * path that contains fail_fsync fails with EIO, with fail_writers_only only by
 * a descriptor open for writing. */
static std::mutex calls_lock;
static std::vector<std::string> calls;
static std::string fail_fsync;
static bool fail_writers_only;
/* As the folder replace_on_sync is synced, files put in place of
 * replace_paths, as by hand: each renamed over one; then on_sync, once. */
static std::string replace_on_sync;
static std::vector<std::string> replace_paths;
static std::function<void()> on_sync;
/* A file of text put under path, as by hand: made beside it, then renamed
 * over it. */
static void put_in_place(const std::string &path, const char *text)
{
    const std::string put = path + ".put";
    FILE *file = fopen(put.c_str(), "w");
    assert(file && fputs(text, file) >= 0 && fclose(file) == 0);
    assert(rename(put.c_str(), path.c_str()) == 0);
}
/* unlink of fail_unlink fails with EACCES, after files are put in place of
 * replace_on_unlink, as by hand; an fsync of fail_sync_of exactly, with EIO
 * (after replace_on_sync's files, if the same). */
static std::string fail_unlink, fail_sync_of;
static std::vector<std::string> replace_on_unlink;
extern "C" int fsync(int fd)
{
    char link[64], target[PATH_MAX];
    snprintf(link, sizeof(link), "/proc/self/fd/%d", fd);
    const ssize_t n = readlink(link, target, sizeof(target) - 1);
    const std::string path = n > 0 ? std::string(target, (size_t)n) : std::string();
    {
        std::lock_guard<std::mutex> hold(calls_lock);
        if (!replace_on_sync.empty() && path == replace_on_sync) {
            for (const std::string &replaced : replace_paths) put_in_place(replaced, "a file put in its place");
            replace_paths.clear();
            if (on_sync) on_sync();
            on_sync = nullptr;
            replace_on_sync.clear();
        }
        if ((!fail_fsync.empty() && path.find(fail_fsync) != std::string::npos &&
             (!fail_writers_only || (fcntl(fd, F_GETFL) & O_ACCMODE) != O_RDONLY)) ||
            (!fail_sync_of.empty() && path == fail_sync_of)) {
            calls.push_back("fsync failed " + path);
            errno = EIO;
            return -1;
        }
        calls.push_back("fsync " + path);
    }
    return (int)syscall(SYS_fsync, fd);
}
extern "C" int unlink(const char *path) noexcept
{
    {
        std::lock_guard<std::mutex> hold(calls_lock);
        calls.push_back(std::string("unlink ") + path);
        if (!fail_unlink.empty() && fail_unlink == path) {
            for (const std::string &replaced : replace_on_unlink) put_in_place(replaced, "a file put in its place");
            replace_on_unlink.clear();
            errno = EACCES;
            return -1;
        }
    }
    return (int)syscall(SYS_unlinkat, AT_FDCWD, path, 0);
}
/* The first such call at or after from. */
static size_t call_index(const std::string &call, size_t from = 0)
{
    std::lock_guard<std::mutex> hold(calls_lock);
    for (size_t i = from; i < calls.size(); i++)
        if (calls[i] == call) return i;
    return std::string::npos;
}
#endif

static std::string logs;
void ca_log(const char *format, ...)
{
    char line[2048];
    va_list arguments;
    va_start(arguments, format);
    vsnprintf(line, sizeof(line), format, arguments);
    va_end(arguments);
    logs += line;
    logs += '\n';
}

static unsigned renames;
static std::vector<std::string> renamed_with_end, renamed_open, dated_only;
static std::vector<unsigned> parts_given;
/* The identities of a file's parts each rename was given, empty for none. */
static std::vector<std::vector<ca_file_id>> ids_given;
/* The ends of a recording that come while a run renames it, from hook_path,
 * sent once by the rename. */
static ca_early_files *hook_files;
static unsigned hook_number;
static std::string hook_path;
static ca_clock_pair hook_file_end, hook_end;
static void send_ends_during_rename(const char *from)
{
    if (hook_path.empty() || hook_path != from) return;
    hook_path.clear();
    ca_early_files_file_ended(hook_files, hook_number, 1, &hook_file_end, 2, nullptr);
    const unsigned parts[] = {4, 2};
    ca_early_files_recording_ended(hook_files, hook_number, &hook_end, parts, nullptr, 2);
}
/* Likewise, word that another file took the place of the second file of
 * replace_hook_number, then its end, sent as replace_hook_path is renamed. */
static unsigned replace_hook_number;
static std::string replace_hook_path;
static ca_clock_pair replace_hook_end;
static void send_replaced_during_rename(const char *from)
{
    if (replace_hook_path.empty() || replace_hook_path != from) return;
    replace_hook_path.clear();
    ca_early_files_file_replaced(hook_files, replace_hook_number, 1);
    const unsigned parts[] = {1, 1};
    ca_early_files_recording_ended(hook_files, replace_hook_number, &replace_hook_end, parts, nullptr, 2);
}
/* As the backend does for closed files: rename, then the end time; to the
 * same name, the time alone. */
/* A file closed as a run renames it, as media reopens: the backend has
 * neither its writer nor its part count. */
static std::string closed_unknown;
/* Asked as a run renames: whether it holds a file it has nothing to do with. */
static ca_early_files *hold_files;
static bool held_in_run;
static int test_rename(void *, const char *from, const char *to, const struct timespec *ended, unsigned parts,
                       const struct ca_file_id *ids)
{
    if (hold_files) held_in_run = held_in_run || ca_early_files_holds(hold_files, "/elsewhere/a file.jpg");
    send_ends_during_rename(from);
    send_replaced_during_rename(from);
    renames++;
    parts_given.push_back(parts);
    ids_given.push_back(ids ? std::vector<ca_file_id>(ids, ids + parts) : std::vector<ca_file_id>());
    if (!ended && !parts && closed_unknown == from) { errno = EAGAIN; return -1; }
    const bool same = strcmp(from, to) == 0;
    if (!same && access(to, F_OK) == 0) { errno = EEXIST; return -1; }
    if (!same && rename(from, to) < 0) return -1;
    if (ended) {
        const struct timespec times[2] = {*ended, *ended};
        assert(utimensat(AT_FDCWD, to, times, 0) == 0);
        (same ? dated_only : renamed_with_end).push_back(to);
    } else {
        assert(!same);
        renamed_open.push_back(to);
    }
    return 0;
}

static std::string read_file(const std::string &path)
{
    FILE *file = fopen(path.c_str(), "rb");
    assert(file);
    std::string data;
    char buffer[4096];
    size_t n;
    while ((n = fread(buffer, 1, sizeof(buffer), file)) > 0) data.append(buffer, n);
    fclose(file);
    return data;
}

static void write_file(const std::string &path, const std::string &data)
{
    FILE *file = fopen(path.c_str(), "wb");
    assert(file && fwrite(data.data(), 1, data.size(), file) == data.size());
    fclose(file);
}

static bool exists(const std::string &path) { return access(path.c_str(), F_OK) == 0; }

static size_t count(const std::string &haystack, const std::string &needle)
{
    size_t found = 0;
    for (size_t at = haystack.find(needle); at != std::string::npos; at = haystack.find(needle, at + 1)) found++;
    return found;
}

static struct timespec at(time_t seconds, long ns) { return {seconds, ns}; }
static ca_clock_pair pair(time_t real_s, long real_ns, time_t boot_s, long boot_ns)
{
    return {at(real_s, real_ns), at(boot_s, boot_ns)};
}

/* The name and dates a photo taken at t should carry, in local time. */
static std::string photo_path(const std::string &root, time_t t, long ns, char suffix)
{
    struct tm local;
    assert(localtime_r(&t, &local));
    char day[16], name[PATH_MAX];
    strftime(day, sizeof(day), "%Y-%m-%d", &local);
    snprintf(name, sizeof(name), "%s/%s/%s_%02d-%02d-%02d_%ld_%c.jpg", root.c_str(), day, day, local.tm_hour,
             local.tm_min, local.tm_sec, ns / 1000000L, suffix);
    return name;
}
static std::string exif_date(time_t t)
{
    struct tm local;
    assert(localtime_r(&t, &local));
    char text[32];
    strftime(text, sizeof(text), "%Y:%m:%d %H:%M:%S", &local);
    return text;
}
static std::string xmp_date(time_t t, long ns)
{
    struct tm local;
    assert(localtime_r(&t, &local));
    char text[32], stamp[96];
    strftime(text, sizeof(text), "%Y-%m-%dT%H:%M:%S", &local);
    snprintf(stamp, sizeof(stamp), "%s.%03ld%c%02ld:%02ld", text, ns / 1000000L, local.tm_gmtoff < 0 ? '-' : '+',
             labs(local.tm_gmtoff) / 3600, (labs(local.tm_gmtoff) % 3600) / 60);
    return stamp;
}

int main(void)
{
    /* A fixed zone west of UTC: the 1970 files fall on 31 December 1969. */
    assert(setenv("TZ", "MST7", 1) == 0);
    tzset();
    char directory[] = "/tmp/early-files-test-XXXXXX";
    assert(mkdtemp(directory));
    const std::string root = directory, captures = root + "/capture", records = root + "/record";
    assert(mkdir(captures.c_str(), 0700) == 0 && mkdir(records.c_str(), 0700) == 0);

    /* The camera's JPEG: SOI, a table, EOI. */
    const unsigned char jpeg[] = {0xff, 0xd8, 0xff, 0xdb, 0x00, 0x04, 0x01, 0x02, 0x55, 0x66, 0xff, 0xd9};
    ca_metadata metadata{};
    snprintf(metadata.model, sizeof(metadata.model), "XFRobot Z2-Mini");
    metadata.have_position = true;
    metadata.lat_e7 = 475000000;
    metadata.lon_e7 = -1141000000;
    metadata.alt_amsl_m = 1000.0f;
    metadata.zoom = 1.0f;

    ca_early_files *files = ca_early_files_create(test_rename, nullptr);
    assert(files);

    /* Two photos 1 min 40 s after power-up (the realtime clock 60 s ahead of
     * the boot clock), and one on a later 1970 day that is changed after. */
    const ca_clock_pair color_taken = pair(100, 250000000, 40, 250000000);
    const ca_clock_pair thermal_taken = pair(101, 500000000, 41, 500000000);
    const ca_clock_pair changed_taken = pair(2 * 86400 + 5, 0, 2 * 86400 - 55, 0);
    char color_old[PATH_MAX], thermal_old[PATH_MAX], changed_old[PATH_MAX];
    assert(ca_still_write_jpeg(captures.c_str(), 'C', jpeg, sizeof(jpeg), &color_taken.realtime, color_old,
                               sizeof(color_old), &metadata) == 0);
    assert(ca_still_write_jpeg(captures.c_str(), 'I', jpeg, sizeof(jpeg), &thermal_taken.realtime, thermal_old,
                               sizeof(thermal_old), &metadata) == 0);
    assert(ca_still_write_jpeg(captures.c_str(), 'C', jpeg, sizeof(jpeg), &changed_taken.realtime, changed_old,
                               sizeof(changed_old), &metadata) == 0);
    assert(std::string(color_old) == photo_path(captures, 100, 250000000, 'C'));
    assert(photo_path(captures, 1797899040, 750000000, 'C') ==
           captures + "/2026-12-21/2026-12-21_17-24-00_750_C.jpg");
    assert(strstr(color_old, "/1969-12-31/1969-12-31_17-01-40_250_C.jpg"));
    {
        std::string data = read_file(changed_old);
        data[30] ^= 0x20;
        write_file(changed_old, data);
    }
    ca_early_files_photo(files, captures.c_str(), 'C', color_old, &color_taken, &metadata);
    ca_early_files_photo(files, captures.c_str(), 'I', thermal_old, &thermal_taken, &metadata);
    ca_early_files_photo(files, captures.c_str(), 'C', changed_old, &changed_taken, &metadata);

    /* A recording, both cameras, ended; and one still open, whose thermal
     * file was removed (no thermal video). */
    const ca_clock_pair started = pair(90, 0, 30, 0), ended = pair(95, 500000000, 35, 500000000);
    char base[PATH_MAX];
    assert(ca_recording_base(base, sizeof(base), records.c_str(), &started.realtime) == 0);
    assert(std::string(base) == records + "/1969-12-31_17-01-30_000");
    const std::string rgb = std::string(base) + "_C.ts", thermal = std::string(base) + "_I.ts";
    write_file(rgb, "rgb video");
    write_file(thermal, "thermal video");
    const char *const both[] = {rgb.c_str(), thermal.c_str()};
    const unsigned number = ca_early_files_recording(files, records.c_str(), base, both, 2, &started);
    assert(number);
    const ca_clock_pair open_started = pair(110, 5000000, 50, 5000000);
    char open_base[PATH_MAX];
    assert(ca_recording_base(open_base, sizeof(open_base), records.c_str(), &open_started.realtime) == 0);
    const std::string open_rgb = std::string(open_base) + "_C.ts", open_thermal = std::string(open_base) + "_I.ts";
    write_file(open_rgb, "still recording");
    const char *const open_paths[] = {open_rgb.c_str(), open_thermal.c_str()};
    const unsigned open_number = ca_early_files_recording(files, records.c_str(), open_base, open_paths, 2,
                                                          &open_started);
    assert(open_number && open_number != number);
    const unsigned one_each[] = {1, 1};
    ca_early_files_recording_ended(files, number, &ended, one_each, nullptr, 2);

    /* Still unset: nothing happens, and nothing is lost. */
    assert(ca_early_files_run(files, nullptr) == 0);
    const ca_clock_pair unset = pair(500, 0, 440, 0);
    assert(ca_early_files_run(files, &unset) == 0 && renames == 0 && exists(color_old) && exists(rgb));

    /* Held from the cloud uploader until re-dated: the photos, and each
     * recording's files with their later parts; not another recording's part,
     * nor any other file. */
    for (const std::string &held : {std::string(color_old), std::string(thermal_old), rgb, thermal,
                                    std::string(base) + "_C_part0002.ts", open_rgb,
                                    std::string(open_base) + "_I_part0012.ts"})
        assert(ca_early_files_holds(files, held.c_str()));
    for (const std::string &other : {captures + "/other.jpg", std::string(base) + "_C_part.ts",
                                     std::string(base) + "_C_partx2.ts", std::string(base) + "_X_part0002.ts",
                                     rgb + ".copy", records + "/another_C_part0002.ts"})
        assert(!ca_early_files_holds(files, other.c_str()));

    /* The clock is set: 2026-12-22 00:40:00.5 UTC at boot-clock 1000 s. As
     * the run goes, it holds every file; after it, only the recording still
     * open, under its new name, until it ends. */
    const ca_clock_pair now = pair(1797900000, 500000000, 1000, 0);
    const time_t offset = 1797900000 - 1000;  /* and 0.5 s */
    hold_files = files;
    assert(ca_early_files_run(files, &now) == 5);
    hold_files = nullptr;
    assert(held_in_run && !ca_early_files_holds(files, "/elsewhere/a file.jpg"));
    for (const std::string &done : {std::string(color_old), std::string(thermal_old), rgb, thermal, open_rgb})
        assert(!ca_early_files_holds(files, done.c_str()));
    {
        char open_new_base[PATH_MAX];
        const struct timespec open_right = at(offset + 50, 505000000);
        assert(ca_recording_base(open_new_base, sizeof(open_new_base), records.c_str(), &open_right) == 0);
        assert(ca_early_files_holds(files, (std::string(open_new_base) + "_C.ts").c_str()));
    }

    /* Photos: named by the right time, in its day's folder; the old ones and
     * their emptied folder gone; the changed one left as it was. */
    const std::string color_new = photo_path(captures, offset + 40, 750000000, 'C');
    const std::string thermal_new = photo_path(captures, offset + 42, 0, 'I');
    assert(exists(color_new) && exists(thermal_new));
    assert(!exists(color_old) && !exists(thermal_old));
#if defined(__linux__) && defined(__GLIBC__)
    /* Each new copy, by the descriptor that wrote it (before it took its name),
     * then its day folder and the capture folder that holds that one, synced
     * before its original went. */
    for (const auto &[old_path, new_path] : {std::pair<std::string, std::string>{color_old, color_new},
                                             std::pair<std::string, std::string>{thermal_old, thermal_new}}) {
        const size_t file = call_index("fsync " + new_path + ".part");
        assert(file != std::string::npos);
        const size_t folder = call_index("fsync " + new_path.substr(0, new_path.rfind('/')), file + 1);
        assert(folder != std::string::npos);
        const size_t capture = call_index("fsync " + captures, folder + 1);
        assert(capture != std::string::npos && call_index("unlink " + old_path) > capture &&
               call_index("unlink " + old_path, capture + 1) != std::string::npos);
    }
#endif
    std::string old_day = color_old;
    old_day = old_day.substr(0, old_day.rfind('/'));
    assert(!exists(old_day));
    assert(exists(changed_old));
    for (const auto &[path, t, ns] : {std::tuple<std::string, time_t, long>{color_new, offset + 40, 750000000},
                                      std::tuple<std::string, time_t, long>{thermal_new, offset + 42, 0}}) {
        const std::string data = read_file(path);
        /* EXIF DateTime, DateTimeOriginal and DateTimeDigitized; XMP; GPS date. */
        assert(count(data, exif_date(t)) == 3);
        assert(count(data, "xmp:CreateDate=\"" + xmp_date(t, ns) + "\"") == 1);
        char unix_time[64];
        snprintf(unix_time, sizeof(unix_time), "apcg:CaptureUnixTime=\"%lld.%03ld\"", (long long)t, ns / 1000000L);
        assert(count(data, unix_time) == 1);
        struct tm utc;
        assert(gmtime_r(&t, &utc));
        char gps_date[16];
        strftime(gps_date, sizeof(gps_date), "%Y:%m:%d", &utc);
        assert(count(data, gps_date) >= 1);
        assert(data.find("1969:12:31") == std::string::npos && data.find("1970:01:01") == std::string::npos);
        /* The camera's own JPEG follows the new segments unchanged. */
        assert(data.size() > sizeof(jpeg) && !memcmp(data.data(), jpeg, 2) &&
               !memcmp(data.data() + data.size() - (sizeof(jpeg) - 2), jpeg + 2, sizeof(jpeg) - 2));
        struct stat st;
        assert(stat(path.c_str(), &st) == 0 && st.st_mtim.tv_sec == t && st.st_mtim.tv_nsec == ns);
    }
    assert(logs.find(std::string("photo ") + changed_old + " not re-dated: changed since it was saved") !=
           std::string::npos);

    /* Recordings: renamed by their start, the ended one dated by its end; the
     * open one renamed without dates, its missing thermal file no failure. */
    char new_base[PATH_MAX], new_open_base[PATH_MAX];
    const struct timespec started_right = at(offset + 30, 500000000), open_right = at(offset + 50, 505000000);
    assert(ca_recording_base(new_base, sizeof(new_base), records.c_str(), &started_right) == 0);
    assert(ca_recording_base(new_open_base, sizeof(new_open_base), records.c_str(), &open_right) == 0);
    assert(strstr(new_base, "/record/2026-12-21_17-23-50_500") && strstr(new_open_base, "/record/2026-12-21_17-24-10_505"));
    const std::string rgb_new = std::string(new_base) + "_C.ts", thermal_new_rec = std::string(new_base) + "_I.ts";
    assert(exists(rgb_new) && exists(thermal_new_rec) && !exists(rgb) && !exists(thermal));
    assert(read_file(rgb_new) == "rgb video" && read_file(thermal_new_rec) == "thermal video");
    for (const auto &path : {rgb_new, thermal_new_rec}) {
        struct stat st;
        assert(stat(path.c_str(), &st) == 0 && st.st_mtim.tv_sec == offset + 36 && st.st_mtim.tv_nsec == 0);
    }
    assert(renamed_with_end.size() == 2 && renamed_open.size() == 1 &&
           renamed_open[0] == std::string(new_open_base) + "_C.ts");
    assert(exists(renamed_open[0]) && !exists(open_rgb));
    /* The ended recording's files went with their own part counts, the open
     * one's with none known yet. */
    assert(parts_given.size() == 4 && parts_given[0] == 1 && parts_given[1] == 1 && parts_given[2] == 0);
    assert(logs.find("5 files saved before the clock was set re-dated (the clock moved +1797898940 s); some not") !=
           std::string::npos);
    /* The open recording waits for its end: a run does nothing to it. */
    const unsigned renames_before_end = renames;
    assert(ca_early_files_run(files, &now) == 0 && renames == renames_before_end);
    /* It ends: its renamed file is dated by that end, with its part count. */
    const unsigned open_parts[] = {3, 1};
    ca_early_files_recording_ended(files, open_number, &ended, open_parts, nullptr, 2);
    assert(ca_early_files_run(files, &now) == 1);
    assert(dated_only.size() == 1 && dated_only[0] == renamed_open[0] && parts_given.back() == 3);
    {
        struct stat st;
        assert(stat(renamed_open[0].c_str(), &st) == 0 && st.st_mtim.tv_sec == offset + 36 &&
               st.st_mtim.tv_nsec == 0);
    }
    assert(logs.find("dated recording " + renamed_open[0] + " by its end") != std::string::npos);
    assert(ca_early_files_run(files, &now) == 0);

    /* A recording's file closed by a write error while the other records on
     * takes the time it closed; the other, the time the recording ended. The
     * right time of boot-clock moment b: offset + b + 0.5 s. */
    const auto modified = [](const std::string &path) {
        struct stat st;
        assert(stat(path.c_str(), &st) == 0);
        return st.st_mtim;
    };
    const auto right = [&](time_t boot) { return at(offset + boot, 500000000); };
    const auto same_time = [](const struct timespec &a, const struct timespec &b) {
        return a.tv_sec == b.tv_sec && a.tv_nsec == b.tv_nsec;
    };
    const auto two_files = [&](time_t real, time_t boot, std::string &rgb_path, std::string &thermal_path) {
        const ca_clock_pair begun = pair(real, 0, boot, 0);
        char begun_base[PATH_MAX];
        assert(ca_recording_base(begun_base, sizeof(begun_base), records.c_str(), &begun.realtime) == 0);
        rgb_path = std::string(begun_base) + "_C.ts";
        thermal_path = std::string(begun_base) + "_I.ts";
        write_file(rgb_path, "rgb video " + std::to_string(real));
        write_file(thermal_path, "thermal video " + std::to_string(real));
        const char *const begun_paths[] = {rgb_path.c_str(), thermal_path.c_str()};
        const unsigned begun_number = ca_early_files_recording(files, records.c_str(), begun_base, begun_paths, 2,
                                                               &begun);
        assert(begun_number);
        return begun_number;
    };
    const auto new_name = [&](const std::string &path, time_t real, time_t boot) {
        const struct timespec begun_right = right(boot);
        char begun_base[PATH_MAX], old_base[PATH_MAX];
        const struct timespec old_start = at(real, 0);
        assert(ca_recording_base(begun_base, sizeof(begun_base), records.c_str(), &begun_right) == 0);
        assert(ca_recording_base(old_base, sizeof(old_base), records.c_str(), &old_start) == 0);
        return std::string(begun_base) + path.substr(strlen(old_base));
    };
    {
        /* Ended before the clock is set: the thermal file closed first. */
        std::string ended_rgb, ended_thermal;
        const unsigned ended_number = two_files(600, 540, ended_rgb, ended_thermal);
        const ca_clock_pair thermal_closed = pair(604, 0, 544, 0), all_ended = pair(611, 0, 551, 0);
        ca_early_files_file_ended(files, ended_number, 1, &thermal_closed, 1, nullptr);
        const unsigned ended_parts[] = {2, 1};
        ca_early_files_recording_ended(files, ended_number, &all_ended, ended_parts, nullptr, 2);
        parts_given.clear();
        assert(ca_early_files_run(files, &now) == 2);
        const std::string rgb_now = new_name(ended_rgb, 600, 540), thermal_now = new_name(ended_thermal, 600, 540);
        assert(exists(rgb_now) && exists(thermal_now) && !exists(ended_rgb) && !exists(ended_thermal));
        assert(same_time(modified(rgb_now), right(551)) && same_time(modified(thermal_now), right(544)));
        assert(parts_given == std::vector<unsigned>({2, 1}));
    }
    {
        /* The clock set as it records, after its RGB file closed: that file
         * is renamed with its time, its part count and its parts' identities,
         * the open one without; as the recording ends, each is dated by its
         * own end, with its own. */
        std::string open_rgb2, open_thermal2;
        const unsigned open_number2 = two_files(620, 560, open_rgb2, open_thermal2);
        const ca_clock_pair rgb_closed = pair(623, 0, 563, 0), all_ended = pair(633, 0, 573, 0);
        const ca_file_id rgb_ids[] = {{7, 11}, {7, 12}, {7, 13}}, thermal_ids[] = {{7, 21}}, other_ids[] = {{7, 99}};
        ca_early_files_file_ended(files, open_number2, 0, &rgb_closed, 3, rgb_ids);
        renamed_with_end.clear();
        renamed_open.clear();
        dated_only.clear();
        parts_given.clear();
        ids_given.clear();
        assert(ca_early_files_run(files, &now) == 2);
        const std::string rgb_now = new_name(open_rgb2, 620, 560), thermal_now = new_name(open_thermal2, 620, 560);
        assert(renamed_with_end == std::vector<std::string>({rgb_now}) &&
               renamed_open == std::vector<std::string>({thermal_now}));
        assert(same_time(modified(rgb_now), right(563)) && parts_given == std::vector<unsigned>({3, 0}));
        write_file(thermal_now, "thermal video 620, recorded on");
        const unsigned open_parts2[] = {3, 1};
        /* The RGB file's entry is passed over: it closed before. */
        const ca_file_id *const ids2[] = {other_ids, thermal_ids};
        ca_early_files_recording_ended(files, open_number2, &all_ended, open_parts2, ids2, 2);
        assert(ca_early_files_run(files, &now) == 2);
        assert(dated_only == std::vector<std::string>({rgb_now, thermal_now}));
        assert(same_time(modified(rgb_now), right(563)) && same_time(modified(thermal_now), right(573)));
        assert(parts_given == std::vector<unsigned>({3, 0, 3, 1}));
        const auto inodes = [](const std::vector<ca_file_id> &ids) {
            std::vector<unsigned long long> numbers;
            for (const ca_file_id &id : ids) numbers.push_back(id.device == 7 ? id.inode : 0);
            return numbers;
        };
        assert(ids_given.size() == 4 && inodes(ids_given[0]) == std::vector<unsigned long long>({11, 12, 13}) &&
               ids_given[1].empty() && inodes(ids_given[2]) == std::vector<unsigned long long>({11, 12, 13}) &&
               inodes(ids_given[3]) == std::vector<unsigned long long>({21}));
    }
    {
        /* Its ends coming while a run renames it: taken as the run puts it
         * back, and the next run dates each file by its own. */
        std::string late_rgb, late_thermal;
        hook_files = files;
        hook_number = two_files(640, 580, late_rgb, late_thermal);
        hook_file_end = pair(642, 0, 582, 0);
        hook_end = pair(649, 0, 589, 0);
        hook_path = late_rgb;
        renamed_open.clear();
        dated_only.clear();
        parts_given.clear();
        assert(ca_early_files_run(files, &now) == 2 && hook_path.empty());
        const std::string rgb_now = new_name(late_rgb, 640, 580), thermal_now = new_name(late_thermal, 640, 580);
        assert(renamed_open == std::vector<std::string>({rgb_now, thermal_now}));
        assert(ca_early_files_run(files, &now) == 2);
        assert(dated_only == std::vector<std::string>({rgb_now, thermal_now}));
        assert(same_time(modified(rgb_now), right(589)) && same_time(modified(thermal_now), right(582)));
        assert(parts_given == std::vector<unsigned>({0, 0, 4, 2}));
        assert(ca_early_files_run(files, &now) == 0);
    }
    {
        /* A file that closed as a run renamed it, its part count not known:
         * left under its name, and renamed with its end, which gives the
         * count, and its time; the file renamed as it recorded is dated. */
        std::string wait_rgb, wait_thermal;
        const unsigned waiting = two_files(680, 620, wait_rgb, wait_thermal);
        closed_unknown = wait_thermal;
        renamed_open.clear();
        renamed_with_end.clear();
        dated_only.clear();
        parts_given.clear();
        assert(ca_early_files_run(files, &now) == 1);
        const std::string rgb_now = new_name(wait_rgb, 680, 620), thermal_now = new_name(wait_thermal, 680, 620);
        assert(renamed_open == std::vector<std::string>({rgb_now}) && exists(wait_thermal) && !exists(thermal_now));
        const ca_clock_pair waiting_end = pair(690, 0, 630, 0);
        const unsigned waiting_parts[] = {1, 2};
        ca_early_files_recording_ended(files, waiting, &waiting_end, waiting_parts, nullptr, 2);
        closed_unknown.clear();
        assert(ca_early_files_run(files, &now) == 2);
        assert(dated_only == std::vector<std::string>({rgb_now}));
        assert(renamed_with_end == std::vector<std::string>({thermal_now}) && !exists(wait_thermal));
        assert(same_time(modified(rgb_now), right(630)) && same_time(modified(thermal_now), right(630)));
        assert(parts_given == std::vector<unsigned>({0, 0, 1, 2}));
        assert(logs.find("re-dated recording " + wait_thermal + " as " + thermal_now) != std::string::npos);
        assert(ca_early_files_run(files, &now) == 0);
    }
    {
        /* As media closes, what has ended is dated there and then, with the
         * clock as it is: a recording that ends as camera-app stops. */
        std::string last_rgb, last_thermal;
        const unsigned last = two_files(660, 600, last_rgb, last_thermal);
        renamed_open.clear();
        assert(ca_early_files_run(files, &now) == 2);
        const std::string rgb_now = new_name(last_rgb, 660, 600), thermal_now = new_name(last_thermal, 660, 600);
        assert(renamed_open == std::vector<std::string>({rgb_now, thermal_now}));
        const ca_clock_pair last_end = pair(670, 0, 610, 0);
        const unsigned last_parts[] = {1, 1};
        ca_early_files_recording_ended(files, last, &last_end, last_parts, nullptr, 2);
        struct timespec real_now, boot_now;
        assert(clock_gettime(CLOCK_REALTIME, &real_now) == 0 && clock_gettime(CLOCK_BOOTTIME, &boot_now) == 0);
        dated_only.clear();
        assert(ca_early_files_finish(files) == 2);
        assert(dated_only == std::vector<std::string>({rgb_now, thermal_now}));
        const double end_now = 610.0 + (double)(real_now.tv_sec - boot_now.tv_sec) +
                               (real_now.tv_nsec - boot_now.tv_nsec) / 1e9;
        for (const std::string &path : {rgb_now, thermal_now}) {
            const struct timespec time = modified(path);
            assert(fabs((double)time.tv_sec + time.tv_nsec / 1e9 - end_now) < 1.0);
        }
        assert(ca_early_files_finish(files) == 0);
    }

#if defined(__linux__) && defined(__GLIBC__)
    /* The new copy cannot be synced: the original stays, the copy goes. */
    {
        const ca_clock_pair unsynced_taken = pair(500, 0, 440, 0);
        char unsynced_old[PATH_MAX];
        assert(ca_still_write_jpeg(captures.c_str(), 'C', jpeg, sizeof(jpeg), &unsynced_taken.realtime,
                                   unsynced_old, sizeof(unsynced_old), &metadata) == 0);
        ca_early_files_photo(files, captures.c_str(), 'C', unsynced_old, &unsynced_taken, &metadata);
        const std::string unsynced_new = photo_path(captures, offset + 440, 500000000, 'C');
        {
            std::lock_guard<std::mutex> hold(calls_lock);
            fail_fsync = unsynced_new.substr(unsynced_new.rfind('/') + 1);
        }
        assert(ca_early_files_run(files, &now) == 0);
        {
            std::lock_guard<std::mutex> hold(calls_lock);
            fail_fsync.clear();
        }
        assert(exists(unsynced_old) && !exists(unsynced_new));
        assert(logs.find(std::string("photo ") + unsynced_old + " not re-dated: Input/output error") !=
               std::string::npos);
    }
    /* A write error that only the descriptor that wrote the copy is told of, as
     * when a sync elsewhere took it first: the original stays, the copy goes. */
    {
        const ca_clock_pair writer_taken = pair(510, 0, 450, 0);
        char writer_old[PATH_MAX];
        assert(ca_still_write_jpeg(captures.c_str(), 'C', jpeg, sizeof(jpeg), &writer_taken.realtime, writer_old,
                                   sizeof(writer_old), &metadata) == 0);
        ca_early_files_photo(files, captures.c_str(), 'C', writer_old, &writer_taken, &metadata);
        const std::string writer_new = photo_path(captures, offset + 450, 500000000, 'C');
        {
            std::lock_guard<std::mutex> hold(calls_lock);
            fail_fsync = writer_new.substr(writer_new.rfind('/') + 1);
            fail_writers_only = true;
        }
        assert(ca_early_files_run(files, &now) == 0);
        {
            std::lock_guard<std::mutex> hold(calls_lock);
            fail_fsync.clear();
            fail_writers_only = false;
        }
        assert(exists(writer_old) && !exists(writer_new));
        assert(logs.find(std::string("photo ") + writer_old + " not re-dated: Input/output error") !=
               std::string::npos);
    }
    /* A file put in place of the photo, as by hand, as it is re-dated (here
     * as the capture folder is synced, the last step before the original
     * goes): that file stays as it is, and the copy goes. */
    {
        const ca_clock_pair put_taken = pair(520, 0, 460, 0);
        char put_old[PATH_MAX];
        assert(ca_still_write_jpeg(captures.c_str(), 'C', jpeg, sizeof(jpeg), &put_taken.realtime, put_old,
                                   sizeof(put_old), &metadata) == 0);
        ca_early_files_photo(files, captures.c_str(), 'C', put_old, &put_taken, &metadata);
        const std::string put_new = photo_path(captures, offset + 460, 500000000, 'C');
        {
            std::lock_guard<std::mutex> hold(calls_lock);
            replace_on_sync = captures;
            replace_paths = {put_old};
        }
        assert(ca_early_files_run(files, &now) == 0);
        {
            std::lock_guard<std::mutex> hold(calls_lock);
            assert(replace_on_sync.empty());
        }
        assert(read_file(put_old) == "a file put in its place" && !exists(put_new));
        assert(logs.find(std::string("photo ") + put_old + " not re-dated: another file took its place") !=
               std::string::npos);
        assert(unlink(put_old) == 0);
    }
    /* A copy goes only while its name still names it. Here another file is
     * put in place of the new copy, as by hand, or one of its name is in a
     * folder swapped in for its day folder, while the copy is synced: that
     * file stays as it is, whether the photo was put in place of too, the
     * folder's sync failed, or the photo could not be removed, the copy put
     * in place of as that failed; and a file put
     * in place of the copy before it took its name, as it failed to sync,
     * stays too. (Each went, in place of the copy.) And the photo goes only
     * while its copy's name still names the copy: one put in place of the
     * copy alone, at the last sync, leaves the photo as it is, the only copy
     * of the picture. (The photo went, and only that file was left.) */
    {
        const auto taken_at = [&](time_t real_s, time_t boot_s, std::string &old_path, std::string &new_path) {
            const ca_clock_pair taken = pair(real_s, 0, boot_s, 0);
            char saved[PATH_MAX];
            assert(ca_still_write_jpeg(captures.c_str(), 'C', jpeg, sizeof(jpeg), &taken.realtime, saved,
                                       sizeof(saved), &metadata) == 0);
            ca_early_files_photo(files, captures.c_str(), 'C', saved, &taken, &metadata);
            old_path = saved;
            new_path = photo_path(captures, offset + boot_s, 500000000, 'C');
        };
        const auto fired = [] {
            std::lock_guard<std::mutex> hold(calls_lock);
            return replace_on_sync.empty();
        };
        std::string old_path, new_path;
        /* The day folder these copies go to. */
        const std::string sample = photo_path(captures, offset + 470, 500000000, 'C');
        const std::string day = sample.substr(0, sample.rfind('/'));
        /* The photo and its copy both put in place of at the last sync. */
        taken_at(530, 470, old_path, new_path);
        {
            std::lock_guard<std::mutex> hold(calls_lock);
            replace_on_sync = captures;
            replace_paths = {old_path, new_path};
        }
        assert(ca_early_files_run(files, &now) == 0 && fired());
        assert(read_file(old_path) == "a file put in its place" && read_file(new_path) == "a file put in its place");
        assert(logs.find("photo " + old_path + " not re-dated: another file took its place") != std::string::npos);
        assert(unlink(old_path.c_str()) == 0 && unlink(new_path.c_str()) == 0);
        /* The copy put in place of as its day folder is synced, which fails. */
        taken_at(540, 480, old_path, new_path);
        assert(new_path.compare(0, day.size() + 1, day + "/") == 0);
        {
            std::lock_guard<std::mutex> hold(calls_lock);
            replace_on_sync = day;
            replace_paths = {new_path};
            fail_sync_of = day;
        }
        assert(ca_early_files_run(files, &now) == 0 && fired());
        {
            std::lock_guard<std::mutex> hold(calls_lock);
            fail_sync_of.clear();
        }
        assert(exists(old_path) && read_file(new_path) == "a file put in its place");
        assert(logs.find("photo " + old_path + " not re-dated: Input/output error") != std::string::npos);
        assert(unlink(old_path.c_str()) == 0 && unlink(new_path.c_str()) == 0);
        /* The photo put in place of, and its copy's day folder swapped for one
         * that holds a file of the copy's name, at the last sync. The day
         * folder comes back after. */
        taken_at(550, 490, old_path, new_path);
        {
            std::lock_guard<std::mutex> hold(calls_lock);
            replace_on_sync = captures;
            replace_paths = {old_path};
            on_sync = [&] {
                assert(rename(day.c_str(), (day + ".away").c_str()) == 0 && mkdir(day.c_str(), 0700) == 0);
                FILE *file = fopen(new_path.c_str(), "w");
                assert(file && fputs("a file of its name in another folder", file) >= 0 && fclose(file) == 0);
            };
        }
        assert(ca_early_files_run(files, &now) == 0 && fired());
        assert(read_file(old_path) == "a file put in its place");
        assert(read_file(new_path) == "a file of its name in another folder");
        assert(logs.find("photo " + old_path + " not re-dated: another file took its place") != std::string::npos);
        const std::string away_copy = day + ".away" + new_path.substr(day.size());
        assert(exists(away_copy));
        assert(unlink(old_path.c_str()) == 0 && unlink(new_path.c_str()) == 0 && rmdir(day.c_str()) == 0);
        assert(rename((day + ".away").c_str(), day.c_str()) == 0 && unlink(new_path.c_str()) == 0);
        /* The copy put in place of as the photo is removed, which fails. */
        taken_at(560, 500, old_path, new_path);
        {
            std::lock_guard<std::mutex> hold(calls_lock);
            fail_unlink = old_path;
            replace_on_unlink = {new_path};
        }
        assert(ca_early_files_run(files, &now) == 0);
        {
            std::lock_guard<std::mutex> hold(calls_lock);
            assert(replace_on_unlink.empty());
            fail_unlink.clear();
        }
        assert(exists(old_path) && read_file(new_path) == "a file put in its place");
        assert(logs.find("photo " + old_path + " not re-dated: Permission denied") != std::string::npos);
        assert(unlink(old_path.c_str()) == 0 && unlink(new_path.c_str()) == 0);
        /* The copy's own file put in place of before it takes its name, as its
         * sync fails. */
        taken_at(570, 510, old_path, new_path);
        const std::string part = new_path + ".part";
        {
            std::lock_guard<std::mutex> hold(calls_lock);
            replace_on_sync = part;
            replace_paths = {part};
            fail_sync_of = part;
        }
        assert(ca_early_files_run(files, &now) == 0 && fired());
        {
            std::lock_guard<std::mutex> hold(calls_lock);
            fail_sync_of.clear();
        }
        assert(exists(old_path) && !exists(new_path) && read_file(part) == "a file put in its place");
        assert(logs.find("photo " + old_path + " not re-dated: Input/output error") != std::string::npos);
        assert(unlink(old_path.c_str()) == 0 && unlink(part.c_str()) == 0);
        /* The copy alone put in place of at the last sync. */
        taken_at(580, 520, old_path, new_path);
        const std::string photo = read_file(old_path);
        {
            std::lock_guard<std::mutex> hold(calls_lock);
            replace_on_sync = captures;
            replace_paths = {new_path};
        }
        assert(ca_early_files_run(files, &now) == 0 && fired());
        assert(read_file(old_path) == photo && read_file(new_path) == "a file put in its place");
        assert(logs.find("photo " + old_path + " not re-dated: another file took its new name") != std::string::npos);
        assert(unlink(old_path.c_str()) == 0 && unlink(new_path.c_str()) == 0);
        /* A file put under the copy's name as the copy is synced, before it
         * takes that name: that file stays as it is, and the copy takes the
         * next free name, the photo going. (The copy took that file's place.) */
        taken_at(590, 530, old_path, new_path);
        const std::string numbered = new_path.substr(0, new_path.size() - strlen("_C.jpg")) + "_1_C.jpg";
        {
            std::lock_guard<std::mutex> hold(calls_lock);
            replace_on_sync = new_path + ".part";
            replace_paths = {new_path};
        }
        assert(ca_early_files_run(files, &now) == 1 && fired());
        assert(read_file(new_path) == "a file put in its place" && !exists(old_path));
        assert(count(read_file(numbered), exif_date(offset + 530)) == 3);
        assert(logs.find("re-dated photo " + old_path + " as " + numbered) != std::string::npos);
        assert(unlink(new_path.c_str()) == 0 && unlink(numbered.c_str()) == 0);
    }
#endif

    /* A time zone set before the clock: a photo saved in the one before is
     * still known as written, and re-dated. */
    {
        const ca_clock_pair zoned_taken = pair(300, 0, 240, 0);
        char zoned_old[PATH_MAX];
        assert(ca_still_write_jpeg(captures.c_str(), 'C', jpeg, sizeof(jpeg), &zoned_taken.realtime, zoned_old,
                                   sizeof(zoned_old), &metadata) == 0);
        ca_early_files_photo(files, captures.c_str(), 'C', zoned_old, &zoned_taken, &metadata);
        assert(setenv("TZ", "UTC0", 1) == 0);
        tzset();
        const std::string zoned_new = photo_path(captures, offset + 240, 500000000, 'C');
        assert(ca_early_files_run(files, &now) == 1);
        assert(!exists(zoned_old) && exists(zoned_new));
        assert(count(read_file(zoned_new), exif_date(offset + 240)) == 3);
        assert(setenv("TZ", "MST7", 1) == 0);
        tzset();
    }

    /* A card swapped before the clock is set: files of the same names on the
     * new card are not the ones saved, and are left alone. The card's folder
     * is a link here, moved to a folder on another mount. */
    {
        char other[] = "/dev/shm/early-files-card-XXXXXX";
        if (mkdtemp(other)) {
            const std::string card = root + "/card", first = root + "/card-a", second = other;
            const std::string photos_root = card + "/capture", records_root = card + "/record";
            assert(mkdir(first.c_str(), 0700) == 0 && symlink(first.c_str(), card.c_str()) == 0);
            assert(mkdir(photos_root.c_str(), 0700) == 0 && mkdir(records_root.c_str(), 0700) == 0);
            const ca_clock_pair swapped_taken = pair(400, 0, 340, 0);
            char swapped_old[PATH_MAX], swapped_base[PATH_MAX];
            assert(ca_still_write_jpeg(photos_root.c_str(), 'C', jpeg, sizeof(jpeg), &swapped_taken.realtime,
                                       swapped_old, sizeof(swapped_old), &metadata) == 0);
            ca_early_files_photo(files, photos_root.c_str(), 'C', swapped_old, &swapped_taken, &metadata);
            assert(ca_recording_base(swapped_base, sizeof(swapped_base), records_root.c_str(),
                                     &swapped_taken.realtime) == 0);
            const std::string swapped_rgb = std::string(swapped_base) + "_C.ts";
            write_file(swapped_rgb, "first card");
            const char *const swapped_paths[] = {swapped_rgb.c_str()};
            assert(ca_early_files_recording(files, records_root.c_str(), swapped_base, swapped_paths, 1,
                                            &swapped_taken));
            const std::string photo_data = read_file(swapped_old);
            std::string day = swapped_old;
            day = day.substr(0, day.rfind('/'));
            assert(unlink(card.c_str()) == 0 && symlink(second.c_str(), card.c_str()) == 0);
            assert(mkdir(photos_root.c_str(), 0700) == 0 && mkdir(records_root.c_str(), 0700) == 0 &&
                   mkdir(day.c_str(), 0700) == 0);
            write_file(swapped_old, photo_data);
            write_file(swapped_rgb, "second card");
            const unsigned before = renames;
            assert(ca_early_files_run(files, &now) == 0);
            assert(renames == before && exists(swapped_old) && read_file(swapped_rgb) == "second card");
            assert(logs.find(std::string("photo ") + swapped_old + " not re-dated: the card was changed since") !=
                   std::string::npos);
            assert(logs.find(std::string("recording ") + swapped_base + " not re-dated: the card was changed since") !=
                   std::string::npos);
            const std::string remove_other = std::string("rm -rf '") + other + "'";
            assert(system(remove_other.c_str()) == 0);
        } else {
            puts("card swap not tested: no /dev/shm");
        }
    }

    /* On a FAT card a time from before 1980 reads back as 1980 once the file
     * is read from the card again: the camera's own files are still re-dated. */
    {
        const ca_clock_pair fat_taken = pair(440, 0, 380, 0), fat_ended = pair(445, 0, 385, 0);
        char fat_old[PATH_MAX], fat_base[PATH_MAX];
        assert(ca_still_write_jpeg(captures.c_str(), 'C', jpeg, sizeof(jpeg), &fat_taken.realtime, fat_old,
                                   sizeof(fat_old), &metadata) == 0);
        ca_early_files_photo(files, captures.c_str(), 'C', fat_old, &fat_taken, &metadata);
        assert(ca_recording_base(fat_base, sizeof(fat_base), records.c_str(), &fat_taken.realtime) == 0);
        const std::string fat_rgb = std::string(fat_base) + "_C.ts";
        write_file(fat_rgb, "fat card");
        const char *const fat_paths[] = {fat_rgb.c_str()};
        const unsigned fat_number = ca_early_files_recording(files, records.c_str(), fat_base, fat_paths, 1,
                                                             &fat_taken);
        assert(fat_number);
        const unsigned one[] = {1};
        ca_early_files_recording_ended(files, fat_number, &fat_ended, one, nullptr, 1);
        const struct timespec fat_epoch[2] = {at(315532800, 0), at(315532800, 0)};  /* 1980-01-01 UTC */
        assert(utimensat(AT_FDCWD, fat_old, fat_epoch, 0) == 0 &&
               utimensat(AT_FDCWD, fat_rgb.c_str(), fat_epoch, 0) == 0);
        assert(ca_early_files_run(files, &now) == 2);
        assert(!exists(fat_old) && !exists(fat_rgb));
    }

    /* A card swapped for one that Linux mounts with the same ID: the files'
     * sizes and the digests of their starts tell them apart. The photo has the
     * saved one's size and other bytes, the recording's file another size. */
    {
        const ca_clock_pair same_taken = pair(420, 0, 360, 0), same_ended = pair(425, 0, 365, 0);
        char same_old[PATH_MAX], same_base[PATH_MAX];
        assert(ca_still_write_jpeg(captures.c_str(), 'C', jpeg, sizeof(jpeg), &same_taken.realtime, same_old,
                                   sizeof(same_old), &metadata) == 0);
        ca_early_files_photo(files, captures.c_str(), 'C', same_old, &same_taken, &metadata);
        assert(ca_recording_base(same_base, sizeof(same_base), records.c_str(), &same_taken.realtime) == 0);
        const std::string same_rgb = std::string(same_base) + "_C.ts";
        write_file(same_rgb, "first card");
        const char *const same_paths[] = {same_rgb.c_str()};
        const unsigned same_number = ca_early_files_recording(files, records.c_str(), same_base, same_paths, 1,
                                                              &same_taken);
        assert(same_number);
        const unsigned one[] = {1};
        ca_early_files_recording_ended(files, same_number, &same_ended, one, nullptr, 1);
        std::string photo_data = read_file(same_old);
        photo_data[photo_data.size() - 4] ^= 0x01;  /* the camera's JPEG table */
        assert(unlink(same_old) == 0);
        write_file(same_old, photo_data);
        write_file(same_rgb, "second card!");
        const unsigned before = renames;
        assert(ca_early_files_run(files, &now) == 0);
        assert(renames == before && read_file(same_old) == photo_data && read_file(same_rgb) == "second card!");
        assert(logs.find(std::string("photo ") + same_old + " not re-dated: the card was changed since") !=
               std::string::npos);
        assert(logs.find(std::string("recording ") + same_rgb + " not re-dated: the card was changed since") !=
               std::string::npos);
    }

    /* A file whose folder could not be opened as it was saved: its card cannot
     * be told from another, so it is left alone. */
    {
        const ca_clock_pair unknown_taken = pair(430, 0, 370, 0);
        char unknown_old[PATH_MAX];
        assert(ca_still_write_jpeg(captures.c_str(), 'C', jpeg, sizeof(jpeg), &unknown_taken.realtime,
                                   unknown_old, sizeof(unknown_old), &metadata) == 0);
        const std::string missing = root + "/not-mounted";
        ca_early_files_photo(files, missing.c_str(), 'C', unknown_old, &unknown_taken, &metadata);
        assert(ca_early_files_run(files, &now) == 0 && exists(unknown_old));
        assert(logs.find(std::string("photo ") + unknown_old + " not re-dated: its card could not be checked") !=
               std::string::npos);
    }

    /* A recording's file that another took the place of under its name, as
     * one put there by hand: neither renamed nor dated, its other file
     * re-dated as usual. */
    {
        const ca_clock_pair put_started = pair(450, 0, 390, 0), put_ended = pair(455, 0, 395, 0);
        char put_base[PATH_MAX], put_new[PATH_MAX];
        assert(ca_recording_base(put_base, sizeof(put_base), records.c_str(), &put_started.realtime) == 0);
        const std::string put_rgb = std::string(put_base) + "_C.ts", put_thermal = std::string(put_base) + "_I.ts";
        write_file(put_rgb, "rgb video");
        write_file(put_thermal, "a file put in its place");
        const struct timespec put_time[2] = {at(1000000, 0), at(1000000, 0)};
        assert(utimensat(AT_FDCWD, put_thermal.c_str(), put_time, 0) == 0);
        const char *const put_paths[] = {put_rgb.c_str(), put_thermal.c_str()};
        const unsigned put_number = ca_early_files_recording(files, records.c_str(), put_base, put_paths, 2,
                                                             &put_started);
        assert(put_number);
        ca_early_files_file_replaced(files, put_number, 1);
        const unsigned one_each_put[] = {1, 1};
        ca_early_files_recording_ended(files, put_number, &put_ended, one_each_put, nullptr, 2);
        assert(ca_early_files_run(files, &now) == 1);
        const struct timespec put_moved = at(offset + 390, 500000000);
        assert(ca_recording_base(put_new, sizeof(put_new), records.c_str(), &put_moved) == 0);
        assert(exists(std::string(put_new) + "_C.ts") && !exists(put_rgb));
        assert(!exists(std::string(put_new) + "_I.ts") && read_file(put_thermal) == "a file put in its place");
        struct stat st;
        assert(stat(put_thermal.c_str(), &st) == 0 && st.st_mtim.tv_sec == 1000000);
        assert(logs.find("recording " + put_thermal + " not re-dated: another file took its place") !=
               std::string::npos);
    }
    /* The same with word of it during a run, which renames the recording as
     * it records: its RGB file is dated at its end, the other is not. */
    {
        const ca_clock_pair late_started = pair(460, 0, 400, 0), late_ended = pair(465, 0, 405, 0);
        char late_base[PATH_MAX], late_new[PATH_MAX];
        assert(ca_recording_base(late_base, sizeof(late_base), records.c_str(), &late_started.realtime) == 0);
        const std::string late_rgb = std::string(late_base) + "_C.ts";
        const std::string late_thermal = std::string(late_base) + "_I.ts";
        write_file(late_rgb, "rgb video");
        write_file(late_thermal, "thermal so far");
        const char *const late_paths[] = {late_rgb.c_str(), late_thermal.c_str()};
        const unsigned late_number = ca_early_files_recording(files, records.c_str(), late_base, late_paths, 2,
                                                              &late_started);
        assert(late_number);
        hook_files = files;
        replace_hook_number = late_number;
        replace_hook_end = late_ended;
        replace_hook_path = late_rgb;
        assert(ca_early_files_run(files, &now) == 2 && replace_hook_path.empty());
        const struct timespec late_moved = at(offset + 400, 500000000);
        assert(ca_recording_base(late_new, sizeof(late_new), records.c_str(), &late_moved) == 0);
        const std::string late_new_rgb = std::string(late_new) + "_C.ts";
        const std::string late_new_thermal = std::string(late_new) + "_I.ts";
        assert(exists(late_new_rgb) && exists(late_new_thermal));
        write_file(late_new_thermal, "a file put in its place");
        const struct timespec put_time[2] = {at(1000000, 0), at(1000000, 0)};
        assert(utimensat(AT_FDCWD, late_new_thermal.c_str(), put_time, 0) == 0);
        assert(ca_early_files_run(files, &now) == 1);
        struct stat st;
        assert(stat(late_new_rgb.c_str(), &st) == 0 && st.st_mtim.tv_sec == offset + 405 &&
               st.st_mtim.tv_nsec == 500000000);
        assert(stat(late_new_thermal.c_str(), &st) == 0 && st.st_mtim.tv_sec == 1000000);
        assert(read_file(late_new_thermal) == "a file put in its place");
        assert(logs.find("recording " + late_new_thermal + " not dated: another file took its place") !=
               std::string::npos);
    }

    /* On the worker thread, with the camera's real clock (set): a photo taken
     * five seconds ago on the boot clock. */
    ca_clock_pair real;
    ca_clock_pair_now(&real);
    assert(real.realtime.tv_sec >= 1788220800);
    const ca_clock_pair recent = {at(200, 0), at(real.boottime.tv_sec - 5, real.boottime.tv_nsec)};
    char recent_old[PATH_MAX];
    assert(ca_still_write_jpeg(captures.c_str(), 'C', jpeg, sizeof(jpeg), &recent.realtime, recent_old,
                               sizeof(recent_old), &metadata) == 0);
    ca_early_files_photo(files, captures.c_str(), 'C', recent_old, &recent, &metadata);
    ca_early_files_periodic(files);
    /* A minute at most: on a busy disk the copy and its syncs take a while. */
    for (unsigned i = 0; i < 6000 && exists(recent_old); i++) usleep(10000);
    assert(!exists(recent_old));
    ca_early_files_periodic(files);  /* joins the finished worker */
    ca_early_files_destroy(files);
    const size_t line = logs.rfind("re-dated photo ");
    assert(line != std::string::npos && logs.compare(line, 15 + strlen(recent_old), std::string("re-dated photo ") + recent_old) == 0);
    {
        /* Five seconds before real, however long the copy took. */
        const std::string name = logs.substr(line + 15 + strlen(recent_old) + 4, logs.find('\n', line) -
                                             (line + 15 + strlen(recent_old) + 4));
        struct stat st;
        assert(stat(name.c_str(), &st) == 0);
        assert(st.st_mtim.tv_sec >= real.realtime.tv_sec - 6 && st.st_mtim.tv_sec <= real.realtime.tv_sec - 4);
        unlink(name.c_str());
    }

    /* Clean up. */
    std::string remove = "rm -rf '" + root + "'";
    assert(system(remove.c_str()) == 0);
    puts("PASS re-dating files saved before the clock was set: photos (names, day folders, EXIF/XMP, file times, "
         "changed ones kept, a time zone set before the clock, the copy and its folders synced first, a writer's "
         "own error, a file put in place of one as it is re-dated left alone, and one put in place of its copy, or "
         "of its name in a folder swapped in, the photo then kept), recordings (ended, and open: renamed, then dated at its end; each "
         "file by when it closed, also with ends that come during a run; their part counts and the parts' "
         "identities), files on a swapped card kept, also one mounted with the same ID, and files of an unknown "
         "mount, files a FAT card re-timed re-dated, a file another took the place of left alone, also with word "
         "of it during a run, unset clock, worker thread, the files held from the uploader");
    return 0;
}
