#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <new>
#include "pipeline.h"
#include "native.h"
#include "camera_app/directories.h"
#include "camera_app/calibration.h"
#include "camera_app/APC_Media_Backend.h"
#include "camera_app/live_video_server.h"
#include "camera_app/rtsp.h"
#include "camera_app/mp4.h"
#include "camera_app/metadata.h"
#include "camera_app/still.h"
#include "camera_app/video_metadata.h"
#include "camera_app/video_fov.h"
#include "camera_app/log.h"
#include "camera_app/clock_source.h"
#include "camera_app/early_files.h"
#include <errno.h>
#include <limits.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

/* Nominal lens HFOV supplied for this camera; both VIN outputs use the full crop. */
#include "apcam/target.h"
#define Z1_HFOV_DEG APCAM_LENS1_FOV_H
/* The Z2-Mini's thermal video arrives from the helper as stream 2 and is served
 * as /video2; on the Z1-Mini /video2 repeats the live RGB stream. */
#if APCAM_HAVE_THERMAL_VIDEO
#define Z1_SUB_WIDTH APCAM_THERMAL_STREAM_WIDTH
#define Z1_SUB_HEIGHT APCAM_THERMAL_STREAM_HEIGHT
#define Z1_SUB_FPS APCAM_THERMAL_FRAME_RATE
#else
#define Z1_SUB_WIDTH 1920U
#define Z1_SUB_HEIGHT 1080U
#define Z1_SUB_FPS 30U
#endif
/* An unexpected end of the native helper restarts it, up to this many times
 * in a row; a helper that ran for a minute starts a new count. */
#define Z1_NATIVE_RESTARTS 3U
/* The capture helper stops at APCAM_SOC_STOP_MC and will not start at
 * APCAM_SOC_START_MAX_MC or more: 75 C and 70 C on the Z1-Mini, 80 C and 75 C
 * on the Z2-Mini. After a stop that hot, wait for the SoC to cool below
 * APCAM_SOC_RESUME_MC instead of spending the restarts: exiting would also
 * take the gimbal and MAVLink down. */
#define Z1_NATIVE_HOT_MC APCAM_SOC_START_MAX_MC
#define Z1_NATIVE_COOLED_MC APCAM_SOC_RESUME_MC
/* A photo is the next frame of each lens, and its JPEG takes tens of
 * milliseconds; the helper answers any lens still waiting after two seconds. */
#define Z1_PHOTO_WAIT_MS 3000U

/* One lens's answer to the latest photo request: its JPEG, or an error. */
struct z1_photo { uint8_t *jpeg; size_t size; int error; };

class APC_Media_Z1Mini;
struct APC_Media_Z1Mini_State {
    struct ca_media_config config;
    struct ca_z1_overlay_control overlay;
    /* Photos: one capture at a time (photo_lock); the receiver thread files the
     * helper's answers under photo_reply_lock. photos[0] is the 4K colour
     * camera's, photos[1] the thermal camera's. */
    struct ca_z1_photo_control photo;
    pthread_mutex_t photo_lock, photo_reply_lock;
    pthread_cond_t photo_replied;
    uint32_t photo_sequence;
    unsigned photo_waiting;
    struct z1_photo photos[2];
    /* Digital zoom of the live stream, in tenths (see native.h). Off for good
     * once a helper has ended unexpectedly while zoomed. */
    struct ca_z1_zoom_control zoom;
    atomic_bool zoom_off;
    atomic_bool stop, ready, recording;
    pthread_t thread;
    bool started, wait_key, have_pts, have_thermal_pts, native;
    unsigned streams_seen;
    pthread_mutex_t lock;
    struct ca_rtsp *rtsp;
    struct ca_live_video_server *live;
    unsigned sub;
    struct ca_mp4 *mp4;
    char path[PATH_MAX];
    /* The thermal camera's recording (Recording camera thermal or both), in
     * its own file ending _I; path is then the thermal file when it is the only
     * one. thermal_frames: frames written to it, an empty one is removed. */
    struct ca_mp4 *thermal_mp4;
    char thermal_path[PATH_MAX];
    bool thermal_wait_key;
    unsigned long thermal_frames;
    atomic_bool thermal_seen;
    uint64_t pts_offset, thermal_pts_offset, last_pts[3];
    struct ca_exposure exposure;
    ca_tracking_frame tracking;
    /* Photos and recordings saved while the clock was unset, re-dated once it
     * is set; early_recording: the open recording's number there, or 0. */
    struct ca_early_files *early = nullptr;
    unsigned early_recording = 0;

    APC_Media_Z1Mini *owner = nullptr;
};

// Driver state is private to this translation unit. The owner survives all
// capture callbacks and joins them before releasing SDK resources.
class APC_Media_Z1Mini final : public APC_Media_Backend {
public:
    ~APC_Media_Z1Mini() override { shutdown(); }
    static std::unique_ptr<APC_Media_Backend> create(const ca_media_config &config)
    {
        auto *driver = new (std::nothrow) APC_Media_Z1Mini();
        if (!driver) { errno = ENOMEM; return nullptr; }
        if (driver->init(&config) < 0) {
            const int saved = errno;
            delete driver;
            errno = saved;
            return nullptr;
        }
        return std::unique_ptr<APC_Media_Backend>(driver);
    }
    bool ready() const override;
    /* While a helper that announced photos runs. */
    bool photo_available() const override {
        return _state && ready() && atomic_load(&_state->photo.supported) != 0U;
    }
    bool tracking_available() const override {
        if(!_state) return false;
        pthread_mutex_lock(&_state->lock);
        const bool ok=_state->tracking.timestamp_ms!=0;
        pthread_mutex_unlock(&_state->lock); return ok;
    }
    bool tracking_frame(ca_tracking_frame &frame) override {
        pthread_mutex_lock(&_state->lock); frame=_state->tracking;
        pthread_mutex_unlock(&_state->lock); return frame.timestamp_ms!=0;
    }
    void recording_settings(const struct ca_config *settings) override;
#if APCAM_HAVE_DATED_FILES
    void periodic(uint64_t) override { if (_state) ca_early_files_periodic(_state->early); }
#endif
    int set_recording(bool active) override;
    bool recording() const override;
    const char * recording_path() const override;
    const char * recording_path_at(unsigned index) const override;
    int set_zoom(float zoom) override;
    float zoom() const override;
    float lens_zoom_command(enum ca_media_lens lens) const override;
    float hfov(bool thermal) const override;
    unsigned frame_rate(bool thermal) const override;
    int set_lens(enum ca_media_lens lens) override;
    enum ca_media_lens lens() const override;
    int set_thermal_main(bool thermal_main) override;
    bool thermal_main() const override;
    int autofocus(uint16_t x, uint16_t y) override;
    int manual_focus(int direction) override;
    int set_focus_percent(float percent) override;
    bool thermal_range(struct ca_thermal_range *range) override;
    int capture_photo(enum ca_photo_scope scope) override;
    int get_thermal_gain(uint8_t *gain) override;
    int set_thermal_gain(uint8_t gain) override;
    int get_thermal_palette(uint8_t *palette) override;
    int set_thermal_palette(uint8_t palette) override;
    int set_inverted(bool inverted) override;
    int exposure(unsigned lens, struct ca_exposure *sample) override;
    int apply_overlay(const struct ca_config *settings) override;
    int apply_image(const struct ca_config *settings) override;
private:
    APC_Media_Z1Mini() = default;
    int init(const ca_media_config *config);
    void shutdown();
    APC_Media_Z1Mini_State *_state = nullptr;
};

static uint64_t monotonic_us(void)
{
    struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000 + t.tv_nsec / 1000;
}
/* The live stream's horizontal field of view at a zoom in tenths: digital
 * zoom narrows the view as a longer lens would. */
static float live_hfov(unsigned tenths)
{
    return tenths <= CA_Z1_ZOOM_NONE ? Z1_HFOV_DEG : ca_lens1_hfov(tenths / 10.0f);
}
/* Closes the thermal recording (m->lock held). Beside an RGB recording, a
 * thermal file that never saw a thermal key frame is removed; a thermal-only
 * recording's file is m->path and stays. */
static int close_thermal_recording(struct APC_Media_Z1Mini_State *m)
{
    if (!m->thermal_mp4) return 0;
    int result = ca_mp4_close(m->thermal_mp4);
    m->thermal_mp4 = NULL;
    if (!m->thermal_frames && m->thermal_path[0]) {
        (void)unlink(m->thermal_path);
        ca_log("Z2 thermal recording removed: no thermal video arrived (%s)", m->thermal_path);
        m->thermal_path[0] = '\0';
    }
    return result;
}
static void consume_native(void *opaque, const uint8_t *data, size_t n, uint64_t pts, bool key, unsigned stream)
{
    struct APC_Media_Z1Mini_State *m = (struct APC_Media_Z1Mini_State*)(opaque);
#if APCAM_HAVE_THERMAL_VIDEO
    if (stream == 2) {
        /* Thermal frames carry the helper's own clock, not the VIN clock. */
        if (!m->have_thermal_pts) { m->thermal_pts_offset = monotonic_us() - pts; m->have_thermal_pts = true; }
        pts += m->thermal_pts_offset;
        if (pts <= m->last_pts[2]) pts = m->last_pts[2] + 1;
        m->last_pts[2] = pts;
        ca_optics thermal = ca_optics_sample(CA_CAL_THERMAL, APCAM_LENS2_FOV_H, 0);
        thermal.pose.zoom = 1.0f;  /* never zoomed */
        (void)ca_rtsp_push_video_timed(m->rtsp, m->sub, data, n, key, &thermal, pts);
        (void)ca_live_video_server_publish(m->live, 1, data, n, pts, key, &thermal);
        atomic_store(&m->thermal_seen, true);
        pthread_mutex_lock(&m->lock);
        if (m->thermal_mp4 && key) m->thermal_wait_key = false;
        if (m->thermal_mp4 && !m->thermal_wait_key) {
            if (ca_mp4_write_video(m->thermal_mp4, data, n, pts, key, &thermal) < 0) {
                ca_log("Z2 thermal recording write failed: %s", strerror(errno));
                (void)close_thermal_recording(m);
                if (!m->mp4) atomic_store(&m->recording, false);
            } else {
                m->thermal_frames++;
            }
        }
        pthread_mutex_unlock(&m->lock);
        return;
    }
#endif
    if (stream > 1) return;
    if (!m->have_pts) { m->pts_offset = monotonic_us() - pts; m->have_pts = true; }
    pts += m->pts_offset;
    if (pts <= m->last_pts[stream]) pts = m->last_pts[stream] + 1;
    m->last_pts[stream] = pts;
    // one pose and field of view for every copy of this frame: the live
    // stream's at the zoom of the frames now arriving (the helper says so before
    // the first of them), the 4K stream's always the whole picture
    const unsigned tenths = stream == 0 ? atomic_load(&m->zoom.applied) : CA_Z1_ZOOM_NONE;
    ca_optics optics = ca_optics_sample(CA_CAL_WIDE, live_hfov(tenths), 0);
    optics.pose.zoom = tenths / 10.0f;
    /* The live RGB stream; on the Z1-Mini /video2 repeats it. */
    if (stream == 0) for (unsigned i = 0; i < (APCAM_HAVE_THERMAL_VIDEO ? 1U : 2U); i++) {
        (void)ca_rtsp_push_video_timed(m->rtsp, i ? m->sub : 0, data, n, key, &optics, pts);
        (void)ca_live_video_server_publish(m->live, i, data, n, pts, key, &optics);
    }
    unsigned recording_stream = m->config.settings.recording_resolution == CA_VIDEO_2160P ? 1 : 0;
    if (stream == recording_stream) {
        pthread_mutex_lock(&m->lock);
        if (m->mp4 && key) m->wait_key = false;
        if (m->mp4 && !m->wait_key && ca_mp4_write_video(m->mp4, data, n, pts, key, &optics) < 0) {
            ca_log("Z1 recording write failed: %s", strerror(errno));
            (void)ca_mp4_close(m->mp4); m->mp4 = NULL;
            /* A thermal recording beside it goes on. */
            if (!m->thermal_mp4) atomic_store(&m->recording, false);
        }
        pthread_mutex_unlock(&m->lock);
    }
    m->streams_seen |= 1U << stream;
    atomic_store(&m->ready, (m->streams_seen & (1U | (1U << recording_stream))) ==
                           (1U | (1U << recording_stream)));
}
static void consume(void *opaque, const uint8_t *data, size_t n, uint64_t pts, bool key)
{
    consume_native(opaque, data, n, pts, key, 0);
}
static void consume_exposure(void *opaque, const struct ca_exposure *sample)
{
    struct APC_Media_Z1Mini_State *m=(struct APC_Media_Z1Mini_State*)(opaque);
    pthread_mutex_lock(&m->lock);
    m->exposure=*sample;
    pthread_mutex_unlock(&m->lock);
}
/* The helper's answer for one lens (receiver thread). Answers to an earlier
 * request, one that timed out, are dropped. */
static void consume_photo(void *opaque, uint32_t sequence, unsigned lens, const uint8_t *jpeg, size_t size,
                          uint64_t pts_or_error)
{
    auto *m = static_cast<APC_Media_Z1Mini_State *>(opaque);
    pthread_mutex_lock(&m->photo_reply_lock);
    if (sequence == m->photo_sequence && (m->photo_waiting & lens)) {
        struct z1_photo &photo = m->photos[lens == CA_Z1_PHOTO_THERMAL ? 1 : 0];
        photo.error = size ? 0 : (int)pts_or_error;
        if (size) {
            photo.jpeg = (uint8_t *)malloc(size);
            if (photo.jpeg) {
                memcpy(photo.jpeg, jpeg, size);
                photo.size = size;
            } else {
                photo.error = ENOMEM;
            }
        }
        m->photo_waiting &= ~lens;
        pthread_cond_broadcast(&m->photo_replied);
    }
    pthread_mutex_unlock(&m->photo_reply_lock);
}
/* The helper has gone: nothing more will answer the request in progress. */
static void abandon_photo(struct APC_Media_Z1Mini_State *m)
{
    pthread_mutex_lock(&m->photo_reply_lock);
    for (unsigned slot = 0; slot < 2; slot++)
        if (m->photo_waiting & (1U << slot)) m->photos[slot].error = EIO;
    m->photo_waiting = 0;
    pthread_cond_broadcast(&m->photo_replied);
    pthread_mutex_unlock(&m->photo_reply_lock);
}
/* SoC temperature in thousandths of a degree, or -1. */
static int soc_millidegrees(void)
{
    const char *path = getenv("CAMERA_APP_SOC_TEMPERATURE_PATH");
#if defined(SOC_TEMPERATURE_PATH) && !defined(CAMERA_APP_HOST) && !defined(CAMERA_APP_SITL)
    if (!path || !*path) path = SOC_TEMPERATURE_PATH;
#endif
    if (!path || !*path) return -1;
    int value = -1;
    FILE *f = fopen(path, "r");
    if (f) {
        if (fscanf(f, "%d", &value) != 1) value = -1;
        fclose(f);
    }
    return value;
}
static void *receiver(void *opaque)
{
    struct APC_Media_Z1Mini_State *m = (struct APC_Media_Z1Mini_State*)(opaque);
    /* Explicit opt-in during AX bring-up. Keep SDK global state and callbacks
     * in an exclusive child process, separate from the direct MCU controller. */
    const char *native_path = getenv("CAMERA_APP_Z1_NATIVE_HELPER");
    if (native_path && *native_path) {
        /* The helper exits on any encoder failure. Start a new one rather than
         * leaving the camera without video until someone restarts it: the
         * helper owns all SDK state, so its exit releases the hardware. While
         * it restarts the camera stays ready and an open recording stays open,
         * continuing from the new helper's first key frame. */
        unsigned restarts = 0;
        for (;;) {
            const uint64_t started = monotonic_us();
            ca_log("Z1 native AX capture starting; exclusive media ownership required");
            int result = ca_z1_native_receive(native_path, &m->stop, consume_native, consume_exposure, m, &m->overlay,
                m->config.settings.orientation == CA_MOUNT_INVERTED,
                [](void *opaque,const ca_tracking_frame &frame) {
                    auto *m=static_cast<APC_Media_Z1Mini_State *>(opaque);
                    pthread_mutex_lock(&m->lock); m->tracking=frame; pthread_mutex_unlock(&m->lock);
                }, &m->photo, consume_photo, &m->zoom);
            abandon_photo(m);
            ca_log("Z1 native AX capture stopped result=%d", result);
            /* A new helper starts with the whole picture. One that ended while
             * zoomed, not stopped and not too hot, may have ended because of
             * zoom: rather than risk that again, zoom stays off. */
            const bool zoomed = atomic_load(&m->zoom.applied) != CA_Z1_ZOOM_NONE;
            atomic_store(&m->zoom.desired, CA_Z1_ZOOM_NONE);
            atomic_store(&m->zoom.applied, CA_Z1_ZOOM_NONE);
            if (zoomed && !atomic_load(&m->stop) && soc_millidegrees() < Z1_NATIVE_HOT_MC &&
                !atomic_exchange(&m->zoom_off, true))
                ca_log("Z1 zoom is off until camera-app restarts: the capture helper ended while zoomed");
            if (monotonic_us() - started >= 60000000ULL) restarts = 0;
            int soc = soc_millidegrees();
            if (soc >= Z1_NATIVE_HOT_MC && !atomic_load(&m->stop) && atomic_load(&m->ready)) {
                ca_log("Z1 native AX capture paused: SoC %.1f C; video restarts below %.0f C",
                       soc / 1000.0, Z1_NATIVE_COOLED_MC / 1000.0);
                while (!atomic_load(&m->stop) && (soc = soc_millidegrees()) >= Z1_NATIVE_COOLED_MC)
                    for (unsigned i = 0; i < 10 && !atomic_load(&m->stop); i++) usleep(100000);
                if (atomic_load(&m->stop)) break;
                ca_log("Z1 native AX capture: SoC cooled to %.1f C", soc / 1000.0);
                restarts = 0;  /* cooling down is not a failure */
            }
            if (atomic_load(&m->stop) || !atomic_load(&m->ready) || ++restarts > Z1_NATIVE_RESTARTS) break;
            ca_log("Z1 native AX capture restarting (%u of %u)", restarts, Z1_NATIVE_RESTARTS);
            pthread_mutex_lock(&m->lock);
            m->wait_key = m->thermal_wait_key = true;
            pthread_mutex_unlock(&m->lock);
            m->have_pts = m->have_thermal_pts = false;  /* a new helper, a new clock */
            /* The new helper starts without the cross: send the setting again. */
            if (atomic_load(&m->overlay.desired)) atomic_store(&m->overlay.applied, -EINPROGRESS);
            for (unsigned i = 0; i < 20 && !atomic_load(&m->stop); i++) usleep(100000);
        }
        atomic_store(&m->ready, false);
        pthread_mutex_lock(&m->lock);
        if (m->mp4) { (void)ca_mp4_close(m->mp4); m->mp4 = NULL; }
        (void)close_thermal_recording(m);
        atomic_store(&m->recording, false);
        pthread_mutex_unlock(&m->lock);
        return NULL;
    }
    while (!atomic_load(&m->stop)) {
        m->have_pts = false;
        if (ca_z1_receive(&m->stop, consume, m) < 0 && !atomic_load(&m->stop)) {
            ca_log("Z1 vendor RTSP unavailable; reconnecting");
            atomic_store(&m->ready, false);
            pthread_mutex_lock(&m->lock);
            m->wait_key = true;
            pthread_mutex_unlock(&m->lock);
            for (unsigned i = 0; i < 10 && !atomic_load(&m->stop); i++) usleep(100000);
        }
    }
    return NULL;
}
#if APCAM_HAVE_DATED_FILES
/* One of a recording's files under a new name (re-dating, ca_early_files): an
 * open file through its writer, which then names later parts after it. */
static int rename_early_recording(void *opaque, const char *from, const char *to, const struct timespec *ended)
{
    auto *m = static_cast<struct APC_Media_Z1Mini_State *>(opaque);
    pthread_mutex_lock(&m->lock);
    struct ca_mp4 *writer = NULL;
    if (m->mp4 && !strcmp(m->path, from)) writer = m->mp4;
    else if (m->thermal_mp4 && ((m->thermal_path[0] && !strcmp(m->thermal_path, from)) ||
                                (!m->mp4 && !strcmp(m->path, from)))) writer = m->thermal_mp4;
    const int result = writer ? ca_mp4_rename(writer, to) : ca_mp4_rename_files(from, to, 0, ended);
    const int saved = errno;
    if (result == 0) {
        if (!strcmp(m->path, from)) snprintf(m->path, sizeof(m->path), "%s", to);
        if (!strcmp(m->thermal_path, from)) snprintf(m->thermal_path, sizeof(m->thermal_path), "%s", to);
    }
    pthread_mutex_unlock(&m->lock);
    errno = saved;
    return result;
}
#endif
int APC_Media_Z1Mini::init(const struct ca_media_config *c)
{
    if (!c || !c->backend || strcmp(c->backend, APCAM_NAME) ||
        !c->record_root || !c->capture_root) { errno = EINVAL; return -1; }
    const char *helper = getenv("CAMERA_APP_Z1_NATIVE_HELPER");
    bool native = helper && *helper;
    /* Do not silently advertise settings which the retained ISP never applied. */
    if (c->settings.main_resolution != CA_VIDEO_1080P ||
        c->settings.sub_resolution != CA_VIDEO_1080P ||
        (c->settings.recording_resolution != CA_VIDEO_1080P &&
         !(native && c->settings.recording_resolution == CA_VIDEO_2160P)) ||
        c->settings.main_codec != CA_VIDEO_H264 || c->settings.sub_codec != CA_VIDEO_H264) {
        ca_log("Z1 media requires 1080p H264 streams and 1080p recording (or 4K with native capture)");
        errno = ENOTSUP; return -1;
    }
    if (c->settings.orientation == CA_MOUNT_INVERTED && !native) {
        ca_log("Z1 inverted mounting requires the native capture helper");
        errno = ENOTSUP; return -1;
    }
    struct APC_Media_Z1Mini_State *m = new (std::nothrow) APC_Media_Z1Mini_State{};
    if (!m) { errno = ENOMEM; return -1; }
    _state = m;
    m->owner = this;
    m->config = *c;
    m->native = native;
    atomic_store(&m->zoom.desired, CA_Z1_ZOOM_NONE);
    atomic_store(&m->zoom.applied, CA_Z1_ZOOM_NONE);
    pthread_mutex_init(&m->lock, NULL);
#if APCAM_HAVE_DATED_FILES
    m->early = ca_early_files_create(rename_early_recording, m);
    if (!m->early) ca_log("files saved before the clock is set will keep their dates: %s", strerror(errno));
#endif
    pthread_mutex_init(&m->photo_lock, NULL);
    pthread_mutex_init(&m->photo_reply_lock, NULL);
    {
        /* Timed on the monotonic clock: the camera's clock is set in flight. */
        pthread_condattr_t monotonic;
        pthread_condattr_init(&monotonic);
        pthread_condattr_setclock(&monotonic, CLOCK_MONOTONIC);
        pthread_cond_init(&m->photo_replied, &monotonic);
        pthread_condattr_destroy(&monotonic);
    }
    int error;
    if (ca_rtsp_open(&m->rtsp, c->rtsp_port, "video1", CA_VIDEO_H264, 30) < 0 ||
        ca_rtsp_add_video(m->rtsp, "video2", CA_VIDEO_H264, Z1_SUB_FPS, &m->sub) < 0 ||
        ca_live_video_server_open(&m->live, c->rtsp_port + 1U) < 0 ||
        ca_live_video_server_configure(m->live, 0, 1920, 1080, 30, true) < 0 ||
        ca_live_video_server_configure(m->live, 1, Z1_SUB_WIDTH, Z1_SUB_HEIGHT, Z1_SUB_FPS, true) < 0) goto fail;
    ca_rtsp_add_config_aliases(m->rtsp, &c->settings);
    if (ca_rtsp_support_proxy(m->rtsp, &c->settings.support) < 0)
        ca_log("Z1 SupportProxy startup failed: %s", strerror(errno));
    error = pthread_create(&m->thread, NULL, receiver, m);
    if (error) { errno = error; goto fail; }
    m->started = true;
    for (unsigned i = 0; i < 150 && !atomic_load(&m->ready); i++) usleep(100000);
    if (!atomic_load(&m->ready)) { errno = ETIMEDOUT; goto fail; }
    ca_log("Z1 media ready: %s -> 1080p live H264, %s recording%s",
           native ? "native AX ISP" : "retained AX ISP",
           c->settings.recording_resolution == CA_VIDEO_2160P ? "4K" : "1080p",
           APCAM_HAVE_THERMAL_VIDEO && native ? ", thermal on /video2" : "");
     return 0;
fail:;
    int saved = errno; m->owner->shutdown(); errno = saved; return -1;
}
int APC_Media_Z1Mini::set_recording(bool active)
{
    auto *m = _state;
    if (!m) { errno = EINVAL; return -1; }
    pthread_mutex_lock(&m->lock);
    int result = 0;
    if (active == atomic_load(&m->recording)) goto done;
    if (active) {
        if (!atomic_load(&m->ready)) { errno = EAGAIN; result = -1; goto done; }
        /* Launcher supplies a directory on a mounted card. Never fill /opt. */
#ifndef CA_Z1_TEST
        FILE *mounts = fopen("/proc/mounts", "r");
        bool mounted = false;
        char line[1024], device[256], path[256];
        if (mounts) {
            while (fgets(line, sizeof(line), mounts)) {
                if (sscanf(line, "%255s %255s", device, path) == 2 &&
                    !strncmp(device, "/dev/mmcblk", 11) && !strcmp(path, "/mnt/mmc")) mounted = true;
            }
            fclose(mounts);
        }
        if (!mounted || strncmp(m->config.record_root, "/mnt/mmc/", 9)) {
            errno = ENODEV; result = -1; goto done;
        }
#endif
        /* The RGB camera, the thermal camera or both (thermal video only). A
         * thermal-only recording waits for thermal video, as an RGB one waits
         * for the RGB streams; beside an RGB recording the thermal file starts
         * at the first thermal key frame, and goes if none arrives. */
        const enum ca_recording_camera camera =
            APCAM_HAVE_RECORDING_CAMERA ? m->config.settings.recording_camera : CA_RECORD_RGB;
        const bool rgb = camera != CA_RECORD_THERMAL, thermal = camera != CA_RECORD_RGB;
        if (!rgb && !atomic_load(&m->thermal_seen)) { errno = ENODATA; result = -1; goto done; }
        if (ca_mkdir_p_mounted(m->config.record_root, 0755) < 0) { result = -1; goto done; }
        char base[PATH_MAX];
#if APCAM_HAVE_DATED_FILES
        /* Named like photos, by local date and time: _C the RGB camera, _I the
         * thermal camera. */
        struct ca_clock_pair started;
        ca_clock_pair_now(&started);
        const struct timespec now = started.realtime;
        int n = ca_recording_base(base, sizeof(base), m->config.record_root, &now) < 0 ? -1 : (int)strlen(base);
        int rgb_n = snprintf(m->path, sizeof(m->path), "%s%s.%s", base, rgb ? "_C" : "_I",
                             ca_video_recording_extension());
#else
        struct timespec now; clock_gettime(CLOCK_REALTIME, &now);
        int n = snprintf(base, sizeof(base), "%s/Z1_%lld_%09ld", m->config.record_root, (long long)now.tv_sec,
                         now.tv_nsec);
        int rgb_n = snprintf(m->path, sizeof(m->path), "%s%s.%s", base, rgb ? "" : "_I",
                             ca_video_recording_extension());
#endif
        int thermal_n = rgb && thermal ? snprintf(m->thermal_path, sizeof(m->thermal_path), "%s_I.%s", base,
                                                  ca_video_recording_extension())
                                       : 0;
        if (n < 0 || n >= (int)sizeof(base) || rgb_n < 0 || rgb_n >= (int)sizeof(m->path) || thermal_n < 0 ||
            thermal_n >= (int)sizeof(m->thermal_path)) {
            m->path[0] = m->thermal_path[0] = '\0';
            errno = ENAMETOOLONG; result = -1; goto done;
        }
        if (!(rgb && thermal)) m->thermal_path[0] = '\0';
        m->thermal_frames = 0;
        if (rgb) {
            unsigned width, height;
            ca_video_resolution_size(m->config.settings.recording_resolution, &width, &height);
            /* 4K records stream 1, 1080p the live stream 0 (see consume_native). */
            const unsigned fps = m->config.settings.recording_resolution == CA_VIDEO_2160P
                                     ? APCAM_RECORDING_4K_FRAME_RATE : APCAM_FRAME_RATE;
            if (ca_mp4_open(&m->mp4, m->path, width, height, fps) < 0) {
                m->thermal_path[0] = '\0'; result = -1; goto done;
            }
            m->wait_key = true;
        }
#if APCAM_HAVE_THERMAL_VIDEO
        if (thermal) {
            const char *path = rgb ? m->thermal_path : m->path;
            if (ca_mp4_open(&m->thermal_mp4, path, APCAM_THERMAL_STREAM_WIDTH, APCAM_THERMAL_STREAM_HEIGHT,
                            APCAM_THERMAL_FRAME_RATE) < 0) {
                const int saved = errno;
                if (m->mp4) { (void)ca_mp4_close(m->mp4); m->mp4 = NULL; (void)unlink(m->path); }
                m->thermal_path[0] = '\0';
                errno = saved; result = -1; goto done;
            }
            m->thermal_wait_key = true;
        }
#endif
        atomic_store(&m->recording, true);
        ca_log("Z1 recording started: %s%s%s", m->path, m->thermal_path[0] ? " and " : "", m->thermal_path);
#if APCAM_HAVE_DATED_FILES
        m->early_recording = 0;
        if (!ca_clock_valid(now.tv_sec)) {
            const char *const paths[2] = {m->path, m->thermal_path};
            m->early_recording = ca_early_files_recording(m->early, m->config.record_root, base, paths,
                                                          m->thermal_path[0] ? 2U : 1U, &started);
        }
#endif
    } else {
        result = m->mp4 ? ca_mp4_close(m->mp4) : 0;
        m->mp4 = NULL;
        if (close_thermal_recording(m) < 0) result = -1;
        atomic_store(&m->recording, false);
#if APCAM_HAVE_DATED_FILES
        if (m->early_recording) {
            struct ca_clock_pair ended;
            ca_clock_pair_now(&ended);
            ca_early_files_recording_ended(m->early, m->early_recording, &ended);
            m->early_recording = 0;
        }
#endif
    }
done:
    pthread_mutex_unlock(&m->lock); return result;
}
void APC_Media_Z1Mini::recording_settings(const struct ca_config *settings)
{
    auto *m = _state;
    if (!m || !settings) return;
    pthread_mutex_lock(&m->lock);
    m->config.settings.recording_camera = settings->recording_camera;
    pthread_mutex_unlock(&m->lock);
}
bool APC_Media_Z1Mini::ready() const
{
    const auto *m = _state; return m && atomic_load(&m->ready); }
bool APC_Media_Z1Mini::recording() const
{
    const auto *m = _state; return m && atomic_load(&m->recording); }
const char * APC_Media_Z1Mini::recording_path() const
{
    const auto *m = _state; return m ? m->path : ""; }
/* The file recording_path() names, then the thermal file beside an RGB one. */
const char * APC_Media_Z1Mini::recording_path_at(unsigned index) const
{
    const auto *m = _state;
    if (!m) return NULL;
    if (index == 0) return m->path[0] ? m->path : NULL;
    return index == 1 && m->thermal_path[0] ? m->thermal_path : NULL;
}
static int unsupported(void) { errno = ENOTSUP; return -1; }
/* Digital zoom, applied by the helper from its next frames: zoom() is what
 * the live stream has now, lens_zoom_command() what was last asked for. */
int APC_Media_Z1Mini::set_zoom(float z)
{
    auto *m = _state;
    if (!m) { errno = EINVAL; return -1; }
    if (!isfinite(z) || z < 1.0f || z > APCAM_ZOOM_MAX + 0.001f) { errno = EINVAL; return -1; }
    const unsigned tenths = (unsigned)lroundf(z * 10.0f);
    if (tenths == CA_Z1_ZOOM_NONE) {
        atomic_store(&m->zoom.desired, tenths);
        return 0;
    }
#if APCAM_HAVE_ZOOM
    if (!atomic_load(&m->zoom_off) && tenths <= atomic_load(&m->zoom.supported)) {
        atomic_store(&m->zoom.desired, tenths);
        return 0;
    }
#endif
    return unsupported();
}
float APC_Media_Z1Mini::zoom() const
{
    const auto *m = _state; return m ? atomic_load(&m->zoom.applied) / 10.0f : 1.0f; }
float APC_Media_Z1Mini::lens_zoom_command(enum ca_media_lens lens) const
{
    const auto *m = _state;
    if (lens != CA_MEDIA_LENS_WIDE) return NAN;
    return m ? atomic_load(&m->zoom.desired) / 10.0f : 1.0f;
}
float APC_Media_Z1Mini::hfov(bool thermal) const
{
    const auto *m = _state;
    const float live = live_hfov(m ? atomic_load(&m->zoom.applied) : CA_Z1_ZOOM_NONE);
#if APCAM_HAVE_THERMAL_VIDEO
    return thermal ? APCAM_LENS2_FOV_H : live; }
#else
    return thermal ? NAN : live; }
#endif
int APC_Media_Z1Mini::set_lens(enum ca_media_lens l)
{
    auto *m = _state; (void)m; return l == CA_MEDIA_LENS_WIDE ? 0 : unsupported(); }
enum ca_media_lens APC_Media_Z1Mini::lens() const
{
    const auto *m = _state; (void)m; return CA_MEDIA_LENS_WIDE; }
int APC_Media_Z1Mini::set_thermal_main(bool t)
{
    auto *m = _state; (void)m; return t ? unsupported() : 0; }
bool APC_Media_Z1Mini::thermal_main() const
{
    const auto *m = _state; (void)m; return false; }
int APC_Media_Z1Mini::autofocus(uint16_t x, uint16_t y)
{
    auto *m = _state; (void)m; (void)x; (void)y; return unsupported(); }
int APC_Media_Z1Mini::manual_focus(int d)
{
    auto *m = _state; (void)m; (void)d; return unsupported(); }
int APC_Media_Z1Mini::set_focus_percent(float p)
{
    auto *m = _state; (void)m; (void)p; return unsupported(); }
bool APC_Media_Z1Mini::thermal_range(struct ca_thermal_range *r)
{
    auto *m = _state; (void)m; (void)r; return false; }
/* A JPEG of the next 4K frame (file suffix C) and of the next thermal frame
 * (suffix I), or one of them alone, tagged with the pose and time of the
 * request. Succeeds if every lens asked for was saved, a thermal core that sends
 * no frames aside. */
int APC_Media_Z1Mini::capture_photo(enum ca_photo_scope s)
{
    auto *m = _state;
    if (!m || (s != CA_PHOTO_SCOPE_ALL && s != CA_PHOTO_SCOPE_THERMAL &&
               !(APCAM_HAVE_PHOTO_SCOPE_VISIBLE && s == CA_PHOTO_SCOPE_VISIBLE))) { errno = EINVAL; return -1; }
    if (!APCAM_HAVE_PHOTO || !m->native) return unsupported();
    pthread_mutex_lock(&m->photo_lock);
    const unsigned supported = atomic_load(&m->photo.supported);
    const unsigned lenses = (s == CA_PHOTO_SCOPE_ALL ? CA_Z1_PHOTO_LENSES :
                             s == CA_PHOTO_SCOPE_VISIBLE ? CA_Z1_PHOTO_COLOR : CA_Z1_PHOTO_THERMAL) & supported;
    if (!lenses) {
        pthread_mutex_unlock(&m->photo_lock);
        /* No helper running (starting, or paused while the SoC cools), or none
         * of these lenses. */
        ca_log("Photo not taken: %s", supported ? "no such camera" : "video is not running");
        errno = supported ? ENODEV : EAGAIN;
        return -1;
    }
    struct timespec captured_at;
#if APCAM_HAVE_DATED_FILES
    struct ca_clock_pair taken;
    ca_clock_pair_now(&taken);
    captured_at = taken.realtime;
#else
    clock_gettime(CLOCK_REALTIME, &captured_at);
#endif
    struct ca_metadata pose;
    ca_metadata_snapshot(&pose);
    pthread_mutex_lock(&m->photo_reply_lock);
    for (auto &photo : m->photos) {
        free(photo.jpeg);
        photo = {};
    }
    if (++m->photo_sequence >= (1U << 30)) m->photo_sequence = 1;  /* fits the request word */
    const uint32_t sequence = m->photo_sequence;
    m->photo_waiting = lenses;
    pthread_mutex_unlock(&m->photo_reply_lock);
    atomic_store(&m->photo.request, sequence << 2 | lenses);

    struct timespec until;
    clock_gettime(CLOCK_MONOTONIC, &until);
    until.tv_sec += Z1_PHOTO_WAIT_MS / 1000U;
    pthread_mutex_lock(&m->photo_reply_lock);
    while (m->photo_waiting &&
           pthread_cond_timedwait(&m->photo_replied, &m->photo_reply_lock, &until) != ETIMEDOUT) {}
    for (unsigned slot = 0; slot < 2; slot++)
        if (m->photo_waiting & (1U << slot)) m->photos[slot].error = ETIMEDOUT;
    m->photo_waiting = 0;
    struct z1_photo photos[2] = {m->photos[0], m->photos[1]};
    m->photos[0] = m->photos[1] = {};
    pthread_mutex_unlock(&m->photo_reply_lock);

    unsigned saved = 0;
    int failure = 0;
    for (unsigned slot = 0; slot < 2; slot++) {
        if (!(lenses & (1U << slot))) continue;
        const char *name = slot ? "thermal" : "4K";
        if (photos[slot].jpeg) {
            struct ca_metadata calibrated =
                ca_optics_from_pose(slot ? CA_CAL_THERMAL : CA_CAL_WIDE, 0, pose).pose;
            calibrated.zoom = 1.0f;  /* a photo is the whole picture, zoomed or not */
            char path[PATH_MAX];
            if (ca_still_write_jpeg(m->config.capture_root, slot ? 'I' : 'C', photos[slot].jpeg,
                                    photos[slot].size, &captured_at, path, sizeof(path), &calibrated) == 0) {
                saved++;
                ca_log("Photo saved: %s (%zu bytes)", path, photos[slot].size);
#if APCAM_HAVE_DATED_FILES
                if (!ca_clock_valid(captured_at.tv_sec))
                    ca_early_files_photo(m->early, m->config.capture_root, slot ? 'I' : 'C', path, &taken,
                                         &calibrated);
#endif
            } else {
                failure = errno;
                ca_log("Photo not saved: %s: %s", name,
                       errno == ENODEV ? "no microSD card mounted" : strerror(errno));
            }
        } else {
            ca_log("Photo not taken: %s: %s", name, ca_z1_photo_failure(photos[slot].error));
            /* A thermal core that sends no frames is not part of the photo. */
            if (photos[slot].error != ENODEV) failure = photos[slot].error;
        }
        free(photos[slot].jpeg);
    }
    pthread_mutex_unlock(&m->photo_lock);
    if (!saved && !failure) failure = ENODEV;
    if (failure) {
        errno = failure;
        return -1;
    }
    return 0;
}
int APC_Media_Z1Mini::get_thermal_gain(uint8_t *g)
{
    auto *m = _state; (void)m; (void)g; return unsupported(); }
int APC_Media_Z1Mini::set_thermal_gain(uint8_t g)
{
    auto *m = _state; (void)m; (void)g; return unsupported(); }
int APC_Media_Z1Mini::get_thermal_palette(uint8_t *p)
{
    auto *m = _state; (void)m; (void)p; return unsupported(); }
int APC_Media_Z1Mini::set_thermal_palette(uint8_t p)
{
    auto *m = _state; (void)m; (void)p; return unsupported(); }
int APC_Media_Z1Mini::set_inverted(bool inverted)
{
    auto *m = _state;
    /* Applied by the helper before the first frame. MOUNT_ORIENT requires an
     * app restart; reapplying the active value during media reopen is harmless. */
    return inverted == (m->config.settings.orientation == CA_MOUNT_INVERTED) ? 0 : unsupported();
}
void APC_Media_Z1Mini::shutdown()
{
    auto *m = _state;
    if (!m) return;
#if APCAM_HAVE_DATED_FILES
    ca_early_files_destroy(m->early);
    m->early = nullptr;
#endif
    atomic_store(&m->stop, true);
    if (m->started) pthread_join(m->thread, NULL);
    if (m->mp4) (void)ca_mp4_close(m->mp4);
    ca_live_video_server_close(m->live); ca_rtsp_close(m->rtsp);
    for (auto &photo : m->photos) free(photo.jpeg);
    pthread_cond_destroy(&m->photo_replied);
    pthread_mutex_destroy(&m->photo_reply_lock);
    pthread_mutex_destroy(&m->photo_lock);
    pthread_mutex_destroy(&m->lock); _state = nullptr; delete m;
}

unsigned APC_Media_Z1Mini::frame_rate(bool thermal) const
{
    const auto *media = _state;
    (void)media;
    return thermal ? APCAM_THERMAL_FRAME_RATE : APCAM_FRAME_RATE;
}

int APC_Media_Z1Mini::apply_image(const struct ca_config *settings)
{
    auto *media = _state;
    (void)media; (void)settings;
    errno = ENOTSUP; return -1;
}

int APC_Media_Z1Mini::exposure(unsigned lens, struct ca_exposure *s)
{
    auto *m = _state;
    if (lens) return -ENOTSUP;
    pthread_mutex_lock(&m->lock);
    struct ca_exposure cached=m->exposure;
    pthread_mutex_unlock(&m->lock);
    if (!cached.time_us) return -ENODATA; /* Also identifies legacy RTSP-only mode. */
    uint64_t now=monotonic_us();
    if (now<cached.time_us || now-cached.time_us>1000000U) return -ETIMEDOUT;
    *s=cached;
    return s->result;
}

int APC_Media_Z1Mini::apply_overlay(const struct ca_config *settings)
{
    auto *m = _state;
    int desired=settings->osd_cross;
    if (atomic_load(&m->overlay.applied)==desired) return 0;
    const char *helper=getenv("CAMERA_APP_Z1_NATIVE_HELPER");
    /* The retained vendor ISP has no overlay control channel.  Keep the
     * setting harmless so it cannot prevent the camera app from starting. */
    if (!helper || !*helper) {
        static atomic_bool warned;
        if (desired && !atomic_exchange(&warned, true))
            ca_log("OSD_CROSS is configured but unavailable with the retained vendor ISP");
        return 0;
    }
    atomic_store(&m->overlay.desired,desired);
    atomic_store(&m->overlay.applied,-EINPROGRESS);
    /* The native receiver acknowledges on its video thread. Waiting here
     * blocks the MAVLink event loop; the receiver retries after three seconds
     * of video if no acknowledgement arrives. */
    return 0;
}

std::unique_ptr<APC_Media_Backend> APC_Media_Backend::create(const ca_media_config &config)
{
    return APC_Media_Z1Mini::create(config);
}
