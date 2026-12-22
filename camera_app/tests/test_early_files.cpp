/* Photos and recordings saved while the clock was unset take the dates they
 * should have had once it is set (Z2-Mini, APCAM_HAVE_DATED_FILES): names,
 * day folders, EXIF and XMP dates, file times; a photo changed since is left
 * alone; nothing happens while the clock is unset; the worker thread. */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "camera_app/early_files.h"
#include "camera_app/metadata.h"
#include "camera_app/still.h"

#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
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
static std::vector<std::string> renamed_with_end, renamed_open;
/* As the backend does for closed files: rename, then the end time. */
static int test_rename(void *, const char *from, const char *to, const struct timespec *ended)
{
    renames++;
    if (access(to, F_OK) == 0) { errno = EEXIST; return -1; }
    if (rename(from, to) < 0) return -1;
    if (ended) {
        const struct timespec times[2] = {*ended, *ended};
        assert(utimensat(AT_FDCWD, to, times, 0) == 0);
        renamed_with_end.push_back(to);
    } else {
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
    ca_early_files_recording_ended(files, number, &ended);

    /* Still unset: nothing happens, and nothing is lost. */
    assert(ca_early_files_run(files, nullptr) == 0);
    const ca_clock_pair unset = pair(500, 0, 440, 0);
    assert(ca_early_files_run(files, &unset) == 0 && renames == 0 && exists(color_old) && exists(rgb));

    /* The clock is set: 2026-12-22 00:40:00.5 UTC at boot-clock 1000 s. */
    const ca_clock_pair now = pair(1797900000, 500000000, 1000, 0);
    const time_t offset = 1797900000 - 1000;  /* and 0.5 s */
    assert(ca_early_files_run(files, &now) == 5);

    /* Photos: named by the right time, in its day's folder; the old ones and
     * their emptied folder gone; the changed one left as it was. */
    const std::string color_new = photo_path(captures, offset + 40, 750000000, 'C');
    const std::string thermal_new = photo_path(captures, offset + 42, 0, 'I');
    assert(exists(color_new) && exists(thermal_new));
    assert(!exists(color_old) && !exists(thermal_old));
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
    assert(logs.find("5 files saved before the clock was set re-dated (the clock moved +1797898940 s); some not") !=
           std::string::npos);
    /* Its end comes after the re-dating: nothing left to do. */
    ca_early_files_recording_ended(files, open_number, &ended);
    assert(ca_early_files_run(files, &now) == 0);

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
    for (unsigned i = 0; i < 200 && exists(recent_old); i++) usleep(10000);
    assert(!exists(recent_old));
    ca_early_files_periodic(files);  /* joins the finished worker */
    ca_early_files_destroy(files);
    const size_t line = logs.rfind("re-dated photo ");
    assert(line != std::string::npos && logs.compare(line, 15 + strlen(recent_old), std::string("re-dated photo ") + recent_old) == 0);
    {
        /* About five seconds ago, today. */
        const std::string name = logs.substr(line + 15 + strlen(recent_old) + 4, logs.find('\n', line) -
                                             (line + 15 + strlen(recent_old) + 4));
        struct stat st;
        assert(stat(name.c_str(), &st) == 0);
        struct timespec wall;
        clock_gettime(CLOCK_REALTIME, &wall);
        assert(st.st_mtim.tv_sec >= wall.tv_sec - 10 && st.st_mtim.tv_sec <= wall.tv_sec - 3);
        unlink(name.c_str());
    }

    /* Clean up. */
    std::string remove = "rm -rf '" + root + "'";
    assert(system(remove.c_str()) == 0);
    puts("PASS re-dating files saved before the clock was set: photos (names, day folders, EXIF/XMP, file times, "
         "changed ones kept), recordings (open and ended), unset clock, worker thread");
    return 0;
}
