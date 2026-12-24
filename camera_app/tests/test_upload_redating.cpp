/* Re-dating and the cloud uploader together, as on a Z2-Mini once its clock
 * is set (APCAM_HAVE_DATED_FILES): both start then. Photos and a recording,
 * in parts, saved before the clock was set are not sent while they wait to be
 * re-dated, nor while a run re-dates them, but only once they have their new
 * names: each is sent once, under its new name, and with "delete after
 * upload" only what was sent is deleted. The uploader is the real one, with a
 * fake service; re-dating is the real one, with the backend's renaming done
 * here. With no hold, the first scan sent the files under their 1970 names
 * and deleted them, and none was re-dated. */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "camera_app/early_files.h"
#include "camera_app/metadata.h"
#include "camera_app/still.h"
#include "camera_app/uploader.h"

#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <mutex>
#include <string>
#include <vector>

static std::mutex lock;
static std::string logs;
void ca_log(const char *format, ...)
{
    char line[2048];
    va_list arguments;
    va_start(arguments, format);
    vsnprintf(line, sizeof(line), format, arguments);
    va_end(arguments);
    std::lock_guard<std::mutex> hold(lock);
    logs += line;
    logs += '\n';
}
static std::string log_text()
{
    std::lock_guard<std::mutex> hold(lock);
    return logs;
}

/* What the service was sent: remote folder and name, and the file's bytes. */
struct sent_file { std::string remote, data; };
static std::vector<sent_file> sent;
static std::vector<sent_file> sent_files()
{
    std::lock_guard<std::mutex> hold(lock);
    return sent;
}
static std::string read_file(const std::string &path)
{
    std::string data;
    FILE *file = fopen(path.c_str(), "rb");
    if (!file) return data;
    char buffer[4096];
    size_t n;
    while ((n = fread(buffer, 1, sizeof(buffer), file)) > 0) data.append(buffer, n);
    fclose(file);
    return data;
}
class Fake : public APC_UploadBackend {
public:
    ca_put_result put(const char *remote_dir, const char *name, const char *local_path,
                      void (*progress)(void *, uint64_t), void *user, char *, size_t) override
    {
        const std::string data = read_file(local_path);
        {
            std::lock_guard<std::mutex> hold(lock);
            sent.push_back({std::string(remote_dir) + "/" + name, data});
        }
        progress(user, data.size());
        return CA_PUT_UPLOADED;
    }
    void set_bandwidth(unsigned) override {}
};
static APC_UploadBackend *make_fake(const struct ca_upload_target *, char *, size_t) { return new Fake(); }

/* The backend's renaming of a closed recording's files, parts and all, as
 * ca_mp4_rename_files does with no identities: dated, then renamed. */
static int rename_closed(void *, const char *from, const char *to, const struct timespec *ended, unsigned parts,
                         const struct ca_file_id *)
{
    for (unsigned part = 1; part <= parts; part++) {
        std::string old_name = from, new_name = to;
        if (part > 1) {
            const auto with_part = [part](std::string name) {
                const size_t dot = name.rfind('.');
                char suffix[16];
                snprintf(suffix, sizeof(suffix), "_part%04u", part);
                return name.insert(dot, suffix);
            };
            old_name = with_part(old_name);
            new_name = with_part(new_name);
        }
        if (ended) {
            const struct timespec times[2] = {*ended, *ended};
            if (utimensat(AT_FDCWD, old_name.c_str(), times, 0) < 0) return -1;
        }
        if (strcmp(from, to) && rename(old_name.c_str(), new_name.c_str()) < 0) return -1;
    }
    return 0;
}

static bool held_by(void *files, const char *path)
{
    return ca_early_files_holds(static_cast<ca_early_files *>(files), path);
}

/* The regular files below folder. */
static void list(const std::string &folder, std::vector<std::string> &out)
{
    const std::string command = "find '" + folder + "' -type f | sort";
    FILE *found = popen(command.c_str(), "r");
    assert(found);
    char line[PATH_MAX];
    while (fgets(line, sizeof(line), found)) {
        line[strcspn(line, "\n")] = '\0';
        out.push_back(line);
    }
    pclose(found);
}

int main(int argc, char **argv)
{
    /* --no-hold: the uploader not told, as before, to show what it does. */
    const bool hold = !(argc > 1 && !strcmp(argv[1], "--no-hold"));
    assert(setenv("TZ", "UTC0", 1) == 0);
    tzset();
    const char *tmp = getenv("TMPDIR");
    char root_name[PATH_MAX];
    snprintf(root_name, sizeof(root_name), "%s/upload-redating-XXXXXX", tmp && *tmp ? tmp : "/tmp");
    assert(mkdtemp(root_name));
    const std::string root = root_name, captures = root + "/capture", records = root + "/record";
    assert(mkdir(captures.c_str(), 0700) == 0 && mkdir(records.c_str(), 0700) == 0);
    {
        FILE *file = fopen((root + "/rclone.conf").c_str(), "w");
        assert(file && fputs("[gdrive]\ntype = drive\n", file) >= 0 && fclose(file) == 0);
        file = fopen((root + "/ca.pem").c_str(), "w");
        assert(file && fputs("not really a certificate\n", file) >= 0 && fclose(file) == 0);
    }

    /* Saved before the clock was set, on 2 January 1970: twenty photos, and
     * a recording in two parts that has ended. Taken ten minutes ago on the
     * boot clock, so that none looks just changed once re-dated. */
    struct timespec boot;
    assert(clock_gettime(CLOCK_BOOTTIME, &boot) == 0);
    const time_t ago = boot.tv_sec > 700 ? boot.tv_sec - 600 : 50;
    ca_early_files *files = ca_early_files_create(rename_closed, nullptr);
    assert(files);
    const unsigned char jpeg[] = {0xff, 0xd8, 0xff, 0xdb, 0x00, 0x04, 0x01, 0x02, 0x55, 0x66, 0xff, 0xd9};
    ca_metadata metadata{};
    std::vector<std::string> early;
    for (unsigned i = 0; i < 20; i++) {
        const ca_clock_pair taken = {{86400 + (time_t)i, 0}, {ago + (time_t)i, 0}};
        char path[PATH_MAX];
        assert(ca_still_write_jpeg(captures.c_str(), 'C', jpeg, sizeof(jpeg), &taken.realtime, path, sizeof(path),
                                   &metadata) == 0);
        ca_early_files_photo(files, captures.c_str(), 'C', path, &taken, &metadata);
        early.push_back(path);
    }
    const ca_clock_pair started = {{86400 + 30, 0}, {ago + 30, 0}}, ended = {{86400 + 40, 0}, {ago + 40, 0}};
    char base[PATH_MAX];
    assert(ca_recording_base(base, sizeof(base), records.c_str(), &started.realtime) == 0);
    const std::string recording = std::string(base) + "_C.mp4", part2 = std::string(base) + "_C_part0002.mp4";
    for (const std::string &name : {recording, part2}) {
        FILE *file = fopen(name.c_str(), "w");
        assert(file && fputs("recorded video", file) >= 0 && fclose(file) == 0);
        const struct timespec times[2] = {ended.realtime, ended.realtime};
        assert(utimensat(AT_FDCWD, name.c_str(), times, 0) == 0);
    }
    const char *const paths[] = {recording.c_str()};
    const unsigned number = ca_early_files_recording(files, records.c_str(), base, paths, 1, &started);
    assert(number);
    const unsigned parts[] = {2};
    ca_early_files_recording_ended(files, number, &ended, parts, nullptr, 1);
    early.push_back(recording);
    early.push_back(part2);

    struct ca_upload_settings settings = {};
    settings.enable = true;
    snprintf(settings.config_path, sizeof(settings.config_path), "%s/rclone.conf", root.c_str());
    snprintf(settings.ca_file, sizeof(settings.ca_file), "%s/ca.pem", root.c_str());
    snprintf(settings.service, sizeof(settings.service), "gdrive");
    snprintf(settings.credentials_section, sizeof(settings.credentials_section), "gdrive");
    snprintf(settings.folder, sizeof(settings.folder), "cam");
    snprintf(settings.capture_root, sizeof(settings.capture_root), "%s", captures.c_str());
    snprintf(settings.record_root, sizeof(settings.record_root), "%s", records.c_str());
    settings.what = CA_UPLOAD_PHOTOS | CA_UPLOAD_RECORDINGS;
    settings.auto_upload = CA_UPLOAD_SCAN_WHEN_DISARMED;
    settings.after_upload = CA_UPLOAD_DELETE;
    settings.low_space_percent = 20;
    settings.scan_minutes = 5;
    struct ca_uploader *uploader = ca_uploader_create();
    assert(uploader);
    ca_uploader_set_backend_factory(uploader, make_fake);
    ca_uploader_configure(uploader, &settings);
    if (hold) ca_uploader_set_hold(uploader, held_by, files);

    /* The uploader's time, stepped 100 ms a pass: a scan with files left
     * looks again 10 s later. */
    uint64_t now = 1000;
    unsigned running = 0; /* passes that found a scan running */
    const auto pass = [&](unsigned count) {
        for (unsigned i = 0; i < count; i++) {
            ca_uploader_periodic(uploader, now, false);
            if (ca_uploader_status(uploader)->state == CA_UPLOAD_RUNNING) running++;
            ca_early_files_periodic(files);
            usleep(5000);
            now += 100;
        }
    };
    const auto count = [](const std::string &text, const char *part) {
        size_t found = 0;
        for (size_t at = text.find(part); at != std::string::npos; at = text.find(part, at + 1)) found++;
        return found;
    };
    const auto scanned = [&] { return ca_uploader_status(uploader)->last_success != 0; };

    /* Waiting to be re-dated: a scan sends none of them. (Here the run has
     * not started: the clock counts as set, and it starts below.) */
    for (unsigned i = 0; i < 2000 && !scanned(); i++) {
        ca_uploader_periodic(uploader, now, false);
        usleep(5000);
    }
    assert(scanned() && ca_uploader_status(uploader)->state == CA_UPLOAD_WAITING);
    if (hold) {
        assert(sent_files().empty());
        for (const std::string &name : early) assert(access(name.c_str(), F_OK) == 0 && held_by(files, name.c_str()));
        assert(!held_by(files, (captures + "/2026-01-01/2026-01-01_00-00-00_0_C.jpg").c_str()));
        assert(!held_by(files, (std::string(base) + "_C_part.mp4").c_str()));
    }

    /* Being re-dated: the run holds what it took for 4 s first, as the
     * uploader looks again, and again. */
    assert(setenv("CAMERA_APP_TEST_REDATE_WAIT_MS", "4000", 1) == 0);
    ca_early_files_periodic(files);
    for (unsigned i = 0; i < 500 && log_text().find("re-dating run waits") == std::string::npos; i++) usleep(10000);
    assert(log_text().find("re-dating run waits 4000 ms first") != std::string::npos);
    assert(held_by(files, (root + "/any/other/file.jpg").c_str())); /* while the run goes, every file */
    running = 0;
    pass(150); /* 15 s of the uploader's time, about 1 s of real time: during the wait */
    assert(log_text().find("re-dated photo") == std::string::npos); /* still waiting */
    if (hold) assert(sent_files().empty() && running > 0);

    /* Then each is sent once, under its new name, and deleted. */
    const auto all_sent = [&] { return sent_files().size() >= early.size(); };
    for (unsigned i = 0; i < 6000 && !all_sent(); i++) pass(1);
    pass(150); /* nothing more is sent */
    const std::vector<sent_file> got = sent_files();
    std::vector<std::string> remotes;
    unsigned old_names = 0;
    for (const auto &file : got) {
        remotes.push_back(file.remote);
        if (file.remote.find("1970-01-02") != std::string::npos) old_names++;
    }
    if (!hold) /* the run's end, for what it could not re-date */
        for (unsigned i = 0; i < 6000 && log_text().find("before the clock was set re-dated") == std::string::npos; i++)
            pass(1);
    const std::string log = log_text();
    if (!hold) {
        printf("no hold: %u of %zu files sent under their 1970 names; %zu photos not re-dated\n", old_names,
               got.size(), count(log, "not re-dated"));
        fputs(log.c_str(), stdout);
        ca_uploader_destroy(uploader);
        ca_early_files_destroy(files);
        return old_names ? 1 : 0;
    }
    std::sort(remotes.begin(), remotes.end());
    assert(got.size() == early.size() && old_names == 0);
    assert(std::unique(remotes.begin(), remotes.end()) == remotes.end());
    unsigned photos = 0, recordings = 0;
    for (const auto &file : got) {
        if (file.remote.compare(0, 7, "photos/") == 0) {
            photos++;
            assert(file.data.find("1970:01:02") == std::string::npos); /* the EXIF of the right time */
        } else {
            assert(file.remote.compare(0, 11, "recordings/") == 0 && file.data == "recorded video");
            recordings++;
        }
    }
    assert(photos == 20 && recordings == 2);
    assert(log.find("not re-dated") == std::string::npos);
    assert(count(log, "re-dated photo ") == 20 && count(log, "re-dated recording ") == 1);
    std::vector<std::string> left;
    list(captures, left);
    list(records, left);
    assert(left.empty());
    assert(!ca_early_files_holds(files, recording.c_str()) && !ca_early_files_holds(files, early[0].c_str()));
    ca_uploader_destroy(uploader);
    ca_early_files_destroy(files);
    const std::string remove = "rm -rf '" + root + "'";
    assert(system(remove.c_str()) == 0);
    puts("PASS re-dating and the uploader: photos and a recording's parts saved before the clock was set are not "
         "sent while they wait, or while a run re-dates them; then each once, under its new name, and deleted");
    return 0;
}
