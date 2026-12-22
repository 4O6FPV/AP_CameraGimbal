/* Z1-Mini IMX415 -> AX ISP -> simultaneous 1080p/4K H264 capture.
 * Requires exclusive ownership: no vendor main/ISP or other AX initializer.
 * Uses installed stock libraries and sensor defaults, never the vendor app.
 * Vendor startup POD configuration is retained for this initial ABI probe.
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "ax_config.h"
#include "apcam/target.h"
#include "camera_app/overlay.h"
#include <sys/socket.h>
#include "ax_venc_api.h"
#include "ax_vin_api.h"
#include "ax_isp_3a_api.h"
#include "ax_sys_api.h"
#if APCAM_HAVE_ZOOM
#include "ax_ivps_api.h"
#endif
#include <errno.h>
#include "native.h"

#if APCAM_TARGET == APCAM_TARGET_Z2_MINI
#include "z2_thermal.h"
#include <linux/usbdevice_fs.h>
#include <sys/ioctl.h>
#endif
#include <dirent.h>
#include <dlfcn.h>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <time.h>
#include <unistd.h>
static atomic_bool stopped;
static atomic_uint overlay_request, overlay_done[2];
static atomic_int overlay_error;
static atomic_uint overlay_sequence;
static unsigned overlay_acked;
static uint8_t overlay_request_bytes[sizeof(struct ca_z1_overlay_request)];
static size_t overlay_request_length;

/* Encoder channels: 0 live 1080p, 1 recording 4K, 2 thermal (Z2-Mini), and the
 * JPEG channels for photos, 3 for 4K frames and 4 for thermal frames. */
#define ENCODER_CHANNELS 5U
static int created, isp_open, vin_started, dev_enabled, stream_on, enc_created[ENCODER_CHANNELS],
    enc_started[ENCODER_CHANNELS];
static pthread_t isp_thread;
static int thread_started;
static pthread_t exposure_thread;
static bool exposure_started;
#if APCAM_TARGET == APCAM_TARGET_Z2_MINI
static pthread_t thermal_thread;
static bool thermal_started;
#endif
static uint64_t mono_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000ULL + t.tv_nsec / 1000000;
}
#ifndef CA_Z1_SOC_TEMPERATURE_PATH
#define CA_Z1_SOC_TEMPERATURE_PATH "/sys/class/thermal/thermal_zone0/temp"
#endif
static int temp(void) {
    int v = 999999;
    FILE *f = fopen(CA_Z1_SOC_TEMPERATURE_PATH, "r");
    if (f) {
        if (fscanf(f, "%d", &v) != 1)
            v = 999999;
        fclose(f);
    }
    return v;
}
static void stop(int sig) {
    (void)sig;
    stopped = 1;
}
static void *sym(const char *n) {
    void *p = dlsym(RTLD_DEFAULT, n);
    if (!p) {
        fprintf(stderr, "missing %s: %s\n", n, dlerror());
        exit(2);
    }
    return p;
}
typedef int (*fn4)(uintptr_t, uintptr_t, uintptr_t, uintptr_t);
static int call(const char *n, uintptr_t a, uintptr_t b, uintptr_t c, uintptr_t d) {
    int r = ((fn4)sym(n))(a, b, c, d);
    if (r || (!strstr(n, "ReleaseYuvFrame") && !strstr(n, "ReleaseStream")))
        printf("%s=%08x\n", n, r);
    return r;
}
#define CALL(n, a, b, c, d)                                                                        \
    do {                                                                                           \
        if (call(#n, (uintptr_t)(a), (uintptr_t)(b), (uintptr_t)(c), (uintptr_t)(d)))              \
            goto cleanup;                                                                          \
    } while (0)
/* An SDK function with its declared prototype, for arguments or results wider
 * than one register (64-bit sizes and addresses), which fn4 would misplace. */
template <typename Function> static Function ax_function(const char *name)
{
    return reinterpret_cast<Function>(sym(name));
}
#define AX_FUNCTION(name) ax_function<decltype(&name)>(#name)

/* The SDK measures the timeouts of its waits (AX_VIN_GetYuvFrame,
 * AX_VENC_SendFrame, AX_VENC_GetStream) on the wall clock. Setting the clock
 * ends a wait in progress at once with "queue empty", "queue full" or "timed
 * out", although the frame is on its way. The camera has no clock battery and
 * starts in 1970, so this happens whenever the time is set: from the web
 * page, or from the autopilot's GPS time (MAVLink SYSTEM_TIME) in flight.
 * Such a result is a failure only if it lasts on the monotonic clock. */
#define AX_WAIT_MS 3000U
static bool ax_wait_again(int result)
{
    const unsigned id = (unsigned)result & 0xffU;
    return ((unsigned)result & 0x80000000U) &&
           (id == AX_ERR_BUF_EMPTY || id == AX_ERR_QUEUE_EMPTY || id == AX_ERR_QUEUE_FULL ||
            id == AX_ERR_TIMED_OUT);
}
template <typename Call> static int ax_wait(const char *name, unsigned channel, Call attempt)
{
    const uint64_t until = mono_ms() + AX_WAIT_MS;
    unsigned retries = 0;
    int result;
    while ((result = attempt()) && ax_wait_again(result) && !stopped && mono_ms() < until) {
        if (!retries++)
            printf("%s channel=%u result=%08x: waiting again\n", name, channel, (unsigned)result);
        usleep(1000);
    }
    if (retries && !result)
        printf("%s channel=%u resumed after %u retr%s\n", name, channel, retries,
               retries == 1 ? "y" : "ies");
    return result;
}
static void *isp_run(void *unused) {
    (void)unused;
    fn4 run = (fn4)(sym("AX_ISP_Run"));
    while (!stopped) {
        int r = run(0, 0, 0, 0);
        if (r && !stopped) {
            printf("ISP_Run=%08x\n", r);
            usleep(10000);
        }
    }
    return NULL;
}
static int exclusive_owner(void) {
    int lock = open("/tmp/z1mini-native.lock", O_CREAT | O_RDWR | O_CLOEXEC, 0600);
    if (lock < 0 || flock(lock, LOCK_EX | LOCK_NB)) {
        if (lock >= 0)
            close(lock);
        return -1;
    }
    DIR *d = opendir("/proc");
    if (!d) {
        close(lock);
        return -1;
    }
    struct dirent *e;
    int result = 0;
    while ((e = readdir(d))) {
        if (!*e->d_name || strspn(e->d_name, "0123456789") != strlen(e->d_name))
            continue;
        char path[300], name[32];
        snprintf(path, sizeof(path), "/proc/%s/comm", e->d_name);
        FILE *f = fopen(path, "r");
        if (!f)
            continue;
        if (fgets(name, sizeof(name), f) &&
            (!strcmp(name, "main\n") || !strcmp(name, "vendor-isp\n"))) {
            // An unreaped, single-thread zombie has released all hardware resources.
            char statpath[300], state[32];
            snprintf(statpath, sizeof(statpath), "/proc/%s/status", e->d_name);
            FILE *status = fopen(statpath, "r");
            bool zombie = false;
            if (status) {
                while (fgets(state, sizeof(state), status))
                    if (!strncmp(state, "State:", 6) && strchr(state, 'Z'))
                        zombie = true;
                fclose(status);
            }
            if (zombie) {
                snprintf(statpath, sizeof(statpath), "/proc/%s/task", e->d_name);
                DIR *tasks = opendir(statpath);
                unsigned count = 0;
                struct dirent *task;
                if (tasks) {
                    while ((task = readdir(tasks)))
                        if (task->d_name[0] != '.')
                            count++;
                    closedir(tasks);
                }
                if (count != 1)
                    zombie = false;
            }
            if (!zombie) {
                fprintf(stderr, "refusing concurrent vendor media PID %s\n", e->d_name);
                result = -1;
            }
        }
        fclose(f);
    }
    closedir(d);
    if (result)
        close(lock);
    // Keep the flock descriptor for the process lifetime on success.
    return result;
}
static pthread_mutex_t output_lock = PTHREAD_MUTEX_INITIALIZER;
#if APCAM_HAVE_PHOTO
/* Photos (see native.h): the hardware JPEG encoder, on channel 3 for 4K frames
 * and channel 4 for thermal frames. A request takes each lens's next frame,
 * before the cross is drawn on it; a lens that has no frames (no thermal core)
 * is answered with ENODEV at once, and one still waiting after
 * PHOTO_TIMEOUT_MS with ETIMEDOUT. Nothing is encoded between photos. */
#define PHOTO_CHANNEL 3U
#define PHOTO_THERMAL_CHANNEL 4U
#define PHOTO_QUALITY 90U
#define PHOTO_TIMEOUT_MS 2000U
/* Thermal frames counted as arriving if the last came this recently. */
#define PHOTO_THERMAL_QUIET_MS 1000U
static pthread_mutex_t photo_lock = PTHREAD_MUTEX_INITIALIZER;
static FILE *photo_out;
static unsigned photo_lenses, photo_pending;
static uint32_t photo_sequence;
static uint64_t photo_asked_ms, photo_thermal_ms;

/* One lens's answer: the JPEG, or no data and an error number. */
static void photo_reply(uint32_t sequence, unsigned lens, const uint8_t *jpeg, size_t size,
                        uint64_t pts_or_error)
{
    struct ca_z1_native_header header = {CA_Z1_NATIVE_PHOTO_MAGIC, (uint32_t)size, pts_or_error,
                                         sequence, ca_z1_photo_stream(lens)};
    pthread_mutex_lock(&output_lock);
    const bool sent = photo_out && fwrite(&header, 1, sizeof(header), photo_out) == sizeof(header) &&
                      (!size || fwrite(jpeg, 1, size, photo_out) == size);
    pthread_mutex_unlock(&output_lock);
    if (!sent) stopped = true;  /* camera-app has gone: the whole helper ends */
    if (size) printf("photo: lens=%u sequence=%u bytes=%zu\n", lens, (unsigned)sequence, size);
    else printf("photo: lens=%u sequence=%u failed: %s\n", lens, (unsigned)sequence,
                ca_z1_photo_failure((int)pts_or_error));
}

/* A request from camera-app: the lenses that have frames wait for the next one. */
static void photo_ask(const struct ca_z1_photo_request *request)
{
    if (!request->sequence || !request->lenses || (request->lenses & ~CA_Z1_PHOTO_LENSES) ||
        request->reserved[0] || request->reserved[1])
        return;
    pthread_mutex_lock(&photo_lock);
    unsigned ready = photo_lenses;
    if (mono_ms() - photo_thermal_ms >= PHOTO_THERMAL_QUIET_MS) ready &= ~CA_Z1_PHOTO_THERMAL;
    const unsigned missing = request->lenses & ~ready;
    photo_sequence = request->sequence;
    photo_pending = request->lenses & ready;
    photo_asked_ms = mono_ms();
    pthread_mutex_unlock(&photo_lock);
    for (unsigned lens = CA_Z1_PHOTO_COLOR; lens <= CA_Z1_PHOTO_THERMAL; lens <<= 1)
        if (missing & lens) photo_reply(request->sequence, lens, NULL, 0, ENODEV);
}

/* Whether lens is waiting for a frame; if so it is this frame's, for sequence. */
static bool photo_take(unsigned lens, uint32_t *sequence)
{
    pthread_mutex_lock(&photo_lock);
    const bool asked = (photo_pending & lens) != 0;
    if (asked) {
        photo_pending &= ~lens;
        *sequence = photo_sequence;
    }
    pthread_mutex_unlock(&photo_lock);
    return asked;
}

/* Answer the lenses still waiting after PHOTO_TIMEOUT_MS. */
static void photo_expire(void)
{
    pthread_mutex_lock(&photo_lock);
    const unsigned late = photo_pending && mono_ms() - photo_asked_ms >= PHOTO_TIMEOUT_MS ? photo_pending : 0U;
    const uint32_t sequence = photo_sequence;
    photo_pending &= ~late;
    pthread_mutex_unlock(&photo_lock);
    for (unsigned lens = CA_Z1_PHOTO_COLOR; lens <= CA_Z1_PHOTO_THERMAL; lens <<= 1)
        if (late & lens) photo_reply(sequence, lens, NULL, 0, ETIMEDOUT);
}

/* A JPEG's length, from its SOI to its last EOI; 0 if it is not one. */
static size_t jpeg_length(const uint8_t *data, size_t size)
{
    if (!data || size < 4 || size >= CA_Z1_NATIVE_MAX_FRAME || data[0] != 0xff || data[1] != 0xd8)
        return 0;
    for (size_t end = size; end >= 4; end--)
        if (data[end - 2] == 0xff && data[end - 1] == 0xd9) return end;
    return 0;
}

/* The JPEG of a frame sent to channel: wait for it and send it as lens's answer. */
static void photo_finish(unsigned channel, uint32_t sequence, unsigned lens)
{
    AX_VENC_STREAM_S stream = {};
    int r = ax_wait("photo GetStream", channel, [&] {
        return ((fn4)sym("AX_VENC_GetStream"))(channel, (uintptr_t)&stream, 1000, 0);
    });
    if (r) {
        printf("photo: GetStream channel=%u result=%08x\n", channel, (unsigned)r);
        photo_reply(sequence, lens, NULL, 0, EIO);
        return;
    }
    const size_t length = jpeg_length(stream.stPack.pu8Addr, stream.stPack.u32Len);
    if (length) photo_reply(sequence, lens, stream.stPack.pu8Addr, length, stream.stPack.u64PTS);
    else {
        printf("photo: channel %u gave %u bytes that are not a JPEG\n", channel, stream.stPack.u32Len);
        photo_reply(sequence, lens, NULL, 0, EBADMSG);
    }
    call("AX_VENC_ReleaseStream", channel, (uintptr_t)&stream, 0, 0);
}

/* Send a frame to channel, then wait for and send its JPEG. */
static void photo_encode(unsigned channel, const AX_VIDEO_FRAME_INFO_S *frame, uint32_t sequence,
                         unsigned lens)
{
    int r = ax_wait("photo SendFrame", channel, [&] {
        return ((fn4)sym("AX_VENC_SendFrame"))(channel, (uintptr_t)frame, 1000, 0);
    });
    if (r) {
        printf("photo: SendFrame channel=%u result=%08x\n", channel, (unsigned)r);
        photo_reply(sequence, lens, NULL, 0, EIO);
        return;
    }
    photo_finish(channel, sequence, lens);
}

/* A JPEG channel for frames of width x height. */
static bool photo_channel(unsigned channel, unsigned width, unsigned height)
{
    AX_VENC_CHN_ATTR_S attr = {};
    attr.stVencAttr.enType = PT_JPEG;
    attr.stVencAttr.u32MaxPicWidth = attr.stVencAttr.u32PicWidthSrc = attr.stVencAttr.u32CropWidth = width;
    attr.stVencAttr.u32MaxPicHeight = attr.stVencAttr.u32PicHeightSrc = attr.stVencAttr.u32CropHeight =
        height;
    attr.stVencAttr.u32BufSize = width * height;  /* more than any JPEG of the frame at this quality */
    attr.stVencAttr.enLinkMode = AX_NONLINK_MODE;
    attr.stVencAttr.u8InFifoDepth = 1;
    attr.stVencAttr.u8OutFifoDepth = 1;
    if (call("AX_VENC_CreateChn", channel, (uintptr_t)&attr, 0, 0)) return false;
    enc_created[channel] = 1;
    /* The quality calls are the only ones video does not also use: without
     * them (sym would end the helper), the encoder's own quality. */
    AX_VENC_JPEG_PARAM_S jpeg = {};
    if (dlsym(RTLD_DEFAULT, "AX_VENC_GetJpegParam") && dlsym(RTLD_DEFAULT, "AX_VENC_SetJpegParam")) {
        if (call("AX_VENC_GetJpegParam", channel, (uintptr_t)&jpeg, 0, 0)) return false;
        jpeg.u32Qfactor = PHOTO_QUALITY;
        if (call("AX_VENC_SetJpegParam", channel, (uintptr_t)&jpeg, 0, 0)) return false;
    } else {
        printf("photo: no JPEG quality setting; channel %u keeps the encoder's own\n", channel);
    }
    AX_VENC_RECV_PIC_PARAM_S recv = {.s32RecvPicNum = -1};
    if (call("AX_VENC_StartRecvFrame", channel, (uintptr_t)&recv, 0, 0)) return false;
    enc_started[channel] = 1;
    return true;
}
#endif
/* Room for the AE parameter and status blocks of any library version. The
 * camera's ISP library is newer than the public headers (9928 and 112 bytes
 * there) and writes its own block into whatever it is given. */
#define AE_BLOCK_CAPACITY 65536U
static union {
    AX_ISP_IQ_AE_PARAM_T param;
    uint8_t bytes[AE_BLOCK_CAPACITY];
} ae_param_block;
static union {
    AX_ISP_IQ_AE_STATUS_T status;
    uint8_t bytes[AE_BLOCK_CAPACITY];
} ae_status_block;

#if APCAM_ISP_STARTUP_TRACE
/* The first minute of the picture, for the milky start, in ISP_TRACE_PATH
 * (/tmp starts empty each boot). Exposure and gain settle within a second;
 * the picture is then bright and flat and takes 40-50 s to clear, while AE's
 * own brightness stays the same: a stage after AE's statistics adapts slowly.
 * Recorded: the ISP library's version and AE blocks at the start; the
 * picture's brightness five times a second, and the AE and AWB status, the
 * module switches and RLTM's curve once a second, for a minute; and at
 * ISP_EARLY_MS and ISP_LATE_MS the parameters of the stages after AE, with
 * what changed between. The writes: the stage test (isp_stage_steps). */
#ifndef ISP_TRACE_PATH
#define ISP_TRACE_PATH "/tmp/z2mini-isp.log"
#endif
/* A restarted helper keeps the trace before it here (still a .log, so the
 * doc's save command takes it). */
#ifndef ISP_TRACE_BEFORE_PATH
#define ISP_TRACE_BEFORE_PATH "/tmp/z2mini-isp-before.log"
#endif
/* There while a helper runs the stage test: a helper that finds it, left by
 * one that stopped during the test, leaves the stages alone, so a write that
 * stops the helper cannot stop each one after it. */
#ifndef ISP_STAGE_MARK_PATH
#define ISP_STAGE_MARK_PATH "/tmp/z2mini-isp-stage-test"
#endif
#define ISP_EARLY_MS 2000U
#define ISP_LATE_MS 45000U
#define ISP_TRACE_MS 60000U
/* Room for any of these blocks of any library version: the public headers'
 * largest, the RLTM parameters, is about 72 KB. A block reaching the end is
 * not used. */
#define ISP_BLOCK_CAPACITY (1024U * 1024U)
#define ISP_DUMP_BYTES 4096U
#define ISP_CHANGES_SHOWN 24U
static uint8_t isp_first[ISP_BLOCK_CAPACITY] __attribute__((aligned(8)));
static uint8_t isp_second[ISP_BLOCK_CAPACITY] __attribute__((aligned(8)));
typedef AX_S32 (*isp_query_fn)(AX_U8, void *);
/* The early snapshot of each block: its bytes, and which of them the library
 * wrote (both reads agree). */
struct isp_block {
    const char *query;
    uint8_t *bytes, *written;
    size_t size;
};
static struct isp_block isp_blocks[] = {
    {"AX_ISP_IQ_GetBlcParam", NULL, NULL, 0},    {"AX_ISP_IQ_GetGblParam", NULL, NULL, 0},
    {"AX_ISP_IQ_GetRltmParam", NULL, NULL, 0},   {"AX_ISP_IQ_GetDehazeParam", NULL, NULL, 0},
    {"AX_ISP_IQ_GetGammaParam", NULL, NULL, 0},  {"AX_ISP_IQ_GetNpuParam", NULL, NULL, 0},
    {"AX_ISP_IQ_GetYcprocParam", NULL, NULL, 0}, {"AX_ISP_IQ_GetWbGainParam", NULL, NULL, 0},
    {"AX_ISP_IQ_GetAwbParam", NULL, NULL, 0},
};
static uint64_t isp_start_ms, isp_next_ms, isp_luma_shown_ms;
static unsigned isp_snapshots;

/* The latest tracking sample's brightness (report_luma), for the trace's
 * lines five times a second: written by the live stream's encode thread,
 * read by exposure_poll. ms 0: none yet. */
static pthread_mutex_t luma_lock = PTHREAD_MUTEX_INITIALIZER;
static struct { uint64_t ms; double mean; unsigned p10, p90; } luma_latest;

/* Which stage keeps the start milky: RLTM (tone mapping) or Dehaze. The
 * module switches cannot show it: this library accepts a write to them and
 * keeps them as they were (RLTM's bit stayed on through the last test). Each
 * stage is switched instead through its own parameter block, whose first byte
 * is its enable (public headers; it reads 1 on the camera): the block is read,
 * that byte alone is changed, and the block is written back. Both are off
 * from the start, before AE's first step, so the first seconds show the
 * picture without them; Dehaze comes back at 4 s and RLTM at 8 s, long after
 * AE has settled; RLTM's block is written back unchanged at 14 s, and RLTM is
 * off for 0.4 s at 20 s, to see whether either resets it; at 50 s RLTM and at
 * 53 s Dehaze are off for a second, to compare their effect on the settled
 * picture. A stage whose enable does not read 1 at the start is left alone.
 * Turning a stage back on is retried each second until accepted, whether or
 * not the trace can be written, and after the minute. While a helper runs the
 * test, ISP_STAGE_MARK_PATH is there: a later helper of the same boot that
 * finds it (the one before stopped during the test) leaves the stages alone. */
enum { STAGE_RLTM, STAGE_DEHAZE, STAGE_COUNT };
enum stage_action { STAGE_OFF, STAGE_ON, STAGE_SAME };
static const struct { const char *name, *get, *set; } isp_stages[STAGE_COUNT] = {
    {"RLTM", "AX_ISP_IQ_GetRltmParam", "AX_ISP_IQ_SetRltmParam"},
    {"Dehaze", "AX_ISP_IQ_GetDehazeParam", "AX_ISP_IQ_SetDehazeParam"},
};
static const struct { uint32_t at_ms; uint8_t stage, action; } isp_steps[] = {
    {0, STAGE_RLTM, STAGE_OFF},       {0, STAGE_DEHAZE, STAGE_OFF},      {4000, STAGE_DEHAZE, STAGE_ON},
    {8000, STAGE_RLTM, STAGE_ON},     {14000, STAGE_RLTM, STAGE_SAME},   {20000, STAGE_RLTM, STAGE_OFF},
    {20400, STAGE_RLTM, STAGE_ON},    {50000, STAGE_RLTM, STAGE_OFF},    {51000, STAGE_RLTM, STAGE_ON},
    {53000, STAGE_DEHAZE, STAGE_OFF}, {54000, STAGE_DEHAZE, STAGE_ON},
};
#define ISP_STEPS (sizeof(isp_steps) / sizeof(isp_steps[0]))
#define STAGE_RETRY_MS 1000U
#define STAGE_LATE_MS 2000U
/* A stage's enable at the start was not 1: not tested. */
#define STAGE_LEFT_ALONE 1
static unsigned isp_steps_done;
/* skipped: the mark was there at the start; marked: this helper made it and
 * has not yet finished the test. */
static bool stage_skipped, stage_marked;
/* tested: its enable read 1 at the start; off: switched off and not yet back
 * on; retry_ms: when a refused "back on" is tried again (0: none due). */
static struct { bool tested, off; uint64_t retry_ms; } stage_state[STAGE_COUNT];
static const char *const stage_action_names[] = {"off", "back on", "written back unchanged"};
typedef AX_S32 (*isp_module_fn)(AX_U8, AX_MODULE_CTRL_T *);

/* Read a stage's block, change its enable as asked (nothing for STAGE_SAME),
 * write it back: 0 or the library's error, STAGE_LEFT_ALONE if first and the
 * enable does not read 1. *was_on: first, and the enable read 1 before the
 * write. *enable: the enable read back afterwards, -1 if unread. */
static int stage_write(unsigned stage, enum stage_action action, bool first, bool *was_on, int *enable)
{
    const auto get = reinterpret_cast<isp_query_fn>(dlsym(RTLD_DEFAULT, isp_stages[stage].get));
    const auto set = reinterpret_cast<isp_query_fn>(dlsym(RTLD_DEFAULT, isp_stages[stage].set));
    *was_on = false;
    *enable = -1;
    if (!get || !set) return -ENOTSUP;
    memset(isp_second, 0, sizeof(isp_second));
    int result = get(0, isp_second);
    if (result) return result;
    if (first) {
        if (isp_second[0] != 1) {
            *enable = isp_second[0];
            return STAGE_LEFT_ALONE;
        }
        *was_on = true;
    }
    if (action != STAGE_SAME) isp_second[0] = action == STAGE_ON ? 1 : 0;
    result = set(0, isp_second);
    memset(isp_second, 0, sizeof(isp_second));
    if (!get(0, isp_second)) *enable = isp_second[0];
    return result;
}
/* One write, its outcome kept and logged (no trace file: not logged). */
static void stage_do(FILE *f, unsigned stage, enum stage_action action, bool first, uint64_t now, double seconds)
{
    auto &st = stage_state[stage];
    bool was_on;
    int enable;
    const int result = stage_write(stage, action, first, &was_on, &enable);
    if (first) st.tested = was_on;
    if (action == STAGE_OFF && !result) st.off = true;
    if (action == STAGE_ON) {
        st.off = result != 0;
        st.retry_ms = st.off ? now + STAGE_RETRY_MS : 0;
    }
    if (!f) return;
    const char *name = isp_stages[stage].name;
    if (result == STAGE_LEFT_ALONE) {
        fprintf(f, "%6.2fs %s left alone: its enable reads %d\n", seconds, name, enable);
        return;
    }
    if (result == -ENOTSUP) {
        fprintf(f, "%6.2fs %s left alone: %s or %s missing\n", seconds, name, isp_stages[stage].get,
                isp_stages[stage].set);
        return;
    }
    if (first && !was_on) {
        fprintf(f, "%6.2fs %s left alone: its block is unread (%08x)\n", seconds, name, (unsigned)result);
        return;
    }
    /* The module switches after the write, to learn this library's bits. */
    const isp_module_fn get = reinterpret_cast<isp_module_fn>(dlsym(RTLD_DEFAULT, "AX_ISP_GetModuleControl"));
    AX_MODULE_CTRL_T modules;
    memset(&modules, 0, sizeof(modules));
    char switches[40] = "";
    if (get && !get(0, &modules))
        snprintf(switches, sizeof(switches), ", modules %016llx", (unsigned long long)modules.u64Key);
    fprintf(f, "%6.2fs %s %s%s (%08x): enable reads %d%s\n", seconds, name, stage_action_names[action],
            action == STAGE_ON && result ? " refused, retrying" : "", (unsigned)result, enable, switches);
}
/* At the start: the mark, or the test is skipped. */
static void isp_stage_start(FILE *f)
{
    stage_skipped = access(ISP_STAGE_MARK_PATH, F_OK) == 0;
    if (stage_skipped) {
        if (f)
            fprintf(f, "Stage test skipped: a capture helper stopped during it since power-up (%s); its trace is %s\n",
                    ISP_STAGE_MARK_PATH, ISP_TRACE_BEFORE_PATH);
        return;
    }
    const int fd = open(ISP_STAGE_MARK_PATH, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    stage_marked = fd >= 0;
    if (fd >= 0) close(fd);
}
/* The steps due by now, then any refused "back on" that is due again; the
 * mark goes once all steps are done and both stages are on. */
static void isp_stage_steps(FILE *f, uint64_t now, uint64_t elapsed)
{
    if (stage_skipped) return;
    while (isp_steps_done < ISP_STEPS && elapsed >= isp_steps[isp_steps_done].at_ms) {
        const auto &step = isp_steps[isp_steps_done++];
        const bool first = step.at_ms == 0;
        const auto &st = stage_state[step.stage];
        if (!first && !st.tested) continue;
        /* Back on only after an accepted off; off again only once back on. */
        if (step.action == STAGE_ON && !st.off) continue;
        if (step.action != STAGE_ON && st.off) continue;
        /* Off, or written back, only near its time: steps that a late call
         * finds long past would only flash the picture. Back on always. */
        if (step.action != STAGE_ON && elapsed > step.at_ms + STAGE_LATE_MS) {
            if (f)
                fprintf(f, "%6.2fs %s %s, due at %.1fs, skipped: late\n", elapsed / 1000.0,
                        isp_stages[step.stage].name, stage_action_names[step.action], step.at_ms / 1000.0);
            continue;
        }
        stage_do(f, step.stage, (enum stage_action)step.action, first, now, elapsed / 1000.0);
    }
    bool off = false;
    for (unsigned s = 0; s < STAGE_COUNT; s++) {
        if (stage_state[s].off && stage_state[s].retry_ms && now >= stage_state[s].retry_ms)
            stage_do(f, s, STAGE_ON, false, now, elapsed / 1000.0);
        off |= stage_state[s].off;
    }
    if (stage_marked && isp_steps_done == ISP_STEPS && !off) {
        stage_marked = false;
        unlink(ISP_STAGE_MARK_PATH);
        if (f) fprintf(f, "%6.2fs stage test done, both stages on\n", elapsed / 1000.0);
    }
}
/* RLTM's first bytes (switches), the U16 that falls as the picture darkens,
 * and points along its curve. */
static void isp_rltm_sample(FILE *f)
{
    static const size_t at[] = {0x1a4, 0x1c0, 0x1e0, 0x200, 0x240, 0x280, 0x2c0, 0x300};
    const auto query = reinterpret_cast<isp_query_fn>(dlsym(RTLD_DEFAULT, "AX_ISP_IQ_GetRltmParam"));
    memset(isp_second, 0, 0x400);
    if (!query || query(0, isp_second)) return;
    uint32_t head;
    memcpy(&head, isp_second, sizeof(head));
    fprintf(f, " rltm %08x", (unsigned)head);
    for (size_t offset : at) {
        uint16_t value;
        memcpy(&value, isp_second + offset, sizeof(value));
        fprintf(f, " %04x", (unsigned)value);
    }
}

/* A query twice, into buffers filled with 0xa5 and with 0x5a: the block ends
 * where neither still holds its fill. 0 if the query fails or is missing, or
 * the block reaches the end of the buffers. */
static size_t isp_read(const char *name, int *result)
{
    const auto query = reinterpret_cast<isp_query_fn>(dlsym(RTLD_DEFAULT, name));
    *result = -ENOTSUP;
    if (!query) return 0;
    memset(isp_first, 0xa5, sizeof(isp_first));
    memset(isp_second, 0x5a, sizeof(isp_second));
    *result = query(0, isp_first);
    if (!*result) *result = query(0, isp_second);
    if (*result) return 0;
    size_t size = ISP_BLOCK_CAPACITY;
    while (size && isp_first[size - 1] == 0xa5 && isp_second[size - 1] == 0x5a) size--;
    return size < ISP_BLOCK_CAPACITY ? size : 0;
}
/* Bytes as little-endian words, a row of 32 per line; '..' for bytes the
 * library left unwritten. */
static void isp_dump(FILE *f, const uint8_t *bytes, const uint8_t *written, size_t from, size_t to)
{
    for (size_t row = from & ~(size_t)31; row < to; row += 32) {
        fprintf(f, "  %05zx:", row);
        for (size_t at = row; at < row + 32 && at < to; at += 4) {
            fputc(' ', f);
            for (size_t i = at + 4; i-- > at;)
                if (i >= to) fputs("  ", f);
                else if (written && !written[i]) fputs("..", f);
                else fprintf(f, "%02x", bytes[i]);
        }
        fputc('\n', f);
    }
}
static uint32_t isp_hash(const uint8_t *bytes, const uint8_t *written, size_t size)
{
    uint32_t hash = 2166136261U;
    for (size_t i = 0; i < size; i++)
        if (!written || written[i]) hash = (hash ^ bytes[i]) * 16777619U;
    return hash;
}
/* Each block: early, kept with what was written; late, compared with it. */
static void isp_snapshot(FILE *f, bool early, double seconds)
{
    for (auto &b : isp_blocks) {
        int result;
        const size_t size = isp_read(b.query, &result);
        if (!size) {
            fprintf(f, "%5.1fs %s: unread (%08x)\n", seconds, b.query, (unsigned)result);
            continue;
        }
        size_t unwritten = 0;
        for (size_t i = 0; i < size; i++) unwritten += isp_first[i] != isp_second[i];
        fprintf(f, "%5.1fs %s: %zu bytes (%zu unwritten), hash %08x\n", seconds, b.query, size, unwritten,
                (unsigned)isp_hash(isp_first, NULL, size));
        if (early) {
            free(b.bytes);
            free(b.written);
            b.bytes = (uint8_t *)malloc(size);
            b.written = (uint8_t *)malloc(size);
            b.size = b.bytes && b.written ? size : 0;
            for (size_t i = 0; i < b.size; i++) {
                b.bytes[i] = isp_first[i];
                b.written[i] = isp_first[i] == isp_second[i];
            }
            isp_dump(f, b.bytes, b.written, 0, b.size < ISP_DUMP_BYTES ? b.size : ISP_DUMP_BYTES);
            continue;
        }
        if (!b.size) continue;
        if (b.size != size) fprintf(f, "  the early block had %zu bytes\n", b.size);
        /* Runs of written bytes that differ from the early block. */
        size_t changed = 0, shown = 0;
        const size_t common = b.size < size ? b.size : size;
        for (size_t i = 0; i < common;) {
            const bool differs = b.written[i] && isp_first[i] == isp_second[i] && isp_first[i] != b.bytes[i];
            if (!differs) { i++; continue; }
            size_t end = i;
            while (end < common && (end - i) < 64 && b.written[end] && isp_first[end] == isp_second[end] &&
                   isp_first[end] != b.bytes[end])
                end++;
            changed += end - i;
            if (shown++ < ISP_CHANGES_SHOWN) {
                fprintf(f, "  changed %05zx-%05zx, was:\n", i, end - 1);
                isp_dump(f, b.bytes, NULL, i, end);
                fputs("  now:\n", f);
                isp_dump(f, isp_first, NULL, i, end);
            }
            i = end;
        }
        fprintf(f, "  %zu bytes changed since %.1fs\n", changed, ISP_EARLY_MS / 1000.0);
    }
}
/* Status words, for the per-second lines. */
static void isp_status(FILE *f, const char *name, const char *label, size_t bytes)
{
    const auto query = reinterpret_cast<isp_query_fn>(dlsym(RTLD_DEFAULT, name));
    memset(isp_second, 0, 4096);
    if (!query || query(0, isp_second)) return;
    fprintf(f, " %s", label);
    for (size_t at = 0; at < bytes; at += 4) {
        uint32_t word;
        memcpy(&word, isp_second + at, sizeof(word));
        fprintf(f, " %08x", (unsigned)word);
    }
}
/* The newest brightness sample not yet shown, on the trace's clock. */
static void isp_luma_line(FILE *f)
{
    pthread_mutex_lock(&luma_lock);
    const auto sample = luma_latest;
    pthread_mutex_unlock(&luma_lock);
    if (!sample.ms || sample.ms == isp_luma_shown_ms) return;
    isp_luma_shown_ms = sample.ms;
    fprintf(f, "%6.2fs luma %.1f p10 %u p90 %u\n", ((double)sample.ms - (double)isp_start_ms) / 1000.0, sample.mean,
            sample.p10, sample.p90);
}
/* Called from exposure_poll, five times a second. */
static void isp_trace(void)
{
    const uint64_t now = mono_ms();
    FILE *f;
    if (!isp_start_ms) {
        isp_start_ms = isp_next_ms = now;
        (void)rename(ISP_TRACE_PATH, ISP_TRACE_BEFORE_PATH);
        f = fopen(ISP_TRACE_PATH, "w");
        if (f) fprintf(f, "Z2-Mini ISP start-up trace; times from the capture helper's start\n");
        /* The stage test starts first, before AE's first step, whether or
         * not the trace can be written. */
        isp_stage_start(f);
        isp_stage_steps(f, now, 0);
        if (!f) return;
        int result;
        const size_t version = isp_read("AX_ISP_GetVersion", &result);
        fprintf(f, "AX_ISP_GetVersion text:");
        for (size_t at = 0, run = 0; at <= version; at++) {
            if (at < version && isp_first[at] >= 0x20 && isp_first[at] < 0x7f) {
                run++;
                continue;
            }
            if (run >= 4) fprintf(f, " \"%.*s\"", (int)run, reinterpret_cast<const char *>(isp_first) + at - run);
            run = 0;
        }
        fputc('\n', f);
        const size_t ae = isp_read("AX_ISP_IQ_GetAeParam", &result);
        fprintf(f, "AX_ISP_IQ_GetAeParam: %zu bytes (%08x)\n", ae, (unsigned)result);
        isp_dump(f, isp_first, NULL, 0, ae < ISP_DUMP_BYTES ? ae : ISP_DUMP_BYTES);
        fclose(f);
    }
    const uint64_t elapsed = now - isp_start_ms;
    /* The trace for a minute; the stage test's steps and retries without a
     * trace file too, and after the minute. */
    f = elapsed <= ISP_TRACE_MS ? fopen(ISP_TRACE_PATH, "a") : NULL;
    isp_stage_steps(f, now, elapsed);
    if (!f) return;
    const bool snapshot = (isp_snapshots == 0 && elapsed >= ISP_EARLY_MS) ||
                          (isp_snapshots == 1 && elapsed >= ISP_LATE_MS);
    if (snapshot) isp_snapshot(f, isp_snapshots++ == 0, elapsed / 1000.0);
    if (now >= isp_next_ms) {
        isp_next_ms = now + 1000U;
        fprintf(f, "%5.1fs", elapsed / 1000.0);
        isp_status(f, "AX_ISP_IQ_GetAeStatus", "ae", 112);
        isp_status(f, "AX_ISP_IQ_GetAwbStatus", "awb", 64);
        const isp_module_fn get = reinterpret_cast<isp_module_fn>(dlsym(RTLD_DEFAULT, "AX_ISP_GetModuleControl"));
        AX_MODULE_CTRL_T modules;
        memset(&modules, 0, sizeof(modules));
        if (get && !get(0, &modules)) fprintf(f, " mod %016llx", (unsigned long long)modules.u64Key);
        isp_rltm_sample(f);
        fputc('\n', f);
    }
    isp_luma_line(f);
    fclose(f);
}
#endif

/* SDK queries run independently of video encoding and gimbal control. */
static void *exposure_poll(void *opaque)
{
    FILE *out=(FILE*)(opaque);
    typedef AX_S32 (*status_fn)(AX_U8, AX_ISP_IQ_AE_STATUS_T *);
    typedef AX_S32 (*param_fn)(AX_U8, AX_ISP_IQ_AE_PARAM_T *);
    status_fn query=(status_fn)dlsym(RTLD_DEFAULT,"AX_ISP_IQ_GetAeStatus");
    param_fn param=(param_fn)dlsym(RTLD_DEFAULT,"AX_ISP_IQ_GetAeParam");
    while (!stopped) {
#if APCAM_ISP_STARTUP_TRACE
        isp_trace();
#endif
        struct ca_exposure s=ca_exposure_empty(0,mono_ms()*1000);
        AX_ISP_IQ_AE_STATUS_T &status=ae_status_block.status;
        memset(&status,0,sizeof(status));
        s.result=query ? query(0,&status) : -ENOTSUP;
        if (!s.result) {
            s.shutter_us=status.tExpStatus.nShutter;
            s.analog_gain=status.tExpStatus.nAGain/1024.0f;
            s.digital_gain=status.tExpStatus.nDgain/1024.0f;
            s.isp_gain=status.tExpStatus.nIspGain/1024.0f;
            s.luma=status.tAlgStatus.nWeightedMeanLuma/1024.0f;
            s.target=status.tExpStatus.nSetPoint/1024.0f;
            s.error=s.target-s.luma;
            s.valid=CA_AE_SHUTTER|CA_AE_AGAIN|CA_AE_DGAIN|CA_AE_IGAIN|
                    CA_AE_LUMA|CA_AE_TARGET|CA_AE_ERROR;
        }
        AX_ISP_IQ_AE_PARAM_T &p=ae_param_block.param;
        memset(&p,0,sizeof(p));
        int r=param ? param(0,&p) : -ENOTSUP;
        if (!r) { s.mode=p.nEnable ? CA_AE_AUTO : CA_AE_MANUAL; s.valid|=CA_AE_MODE; }
        if (!s.result) s.result=r;
        /* No vendor convergence/boundary flag in this SDK; do not invent one. */
        struct ca_z1_native_header h={CA_Z1_NATIVE_AE_MAGIC,sizeof(s),s.time_us,0,0};
        pthread_mutex_lock(&output_lock);
        bool ok=fwrite(&h,1,sizeof(h),out)==sizeof(h) && fwrite(&s,1,sizeof(s),out)==sizeof(s);
        pthread_mutex_unlock(&output_lock);
        if (!ok) { stopped=true; break; }
        usleep(200000);
    }
    return NULL;
}

/* The native AX path already owns uncompressed NV12 frames. Touch only the
 * small cross region, in uncached mappings, before giving the frame to VENC.
 * No full-frame copy, new processing stage or extra frame queue is required. */
static int draw_cross(AX_VIDEO_FRAME_S *frame, const struct ca_overlay_bitmap *b)
{
    void *(*map)(AX_U64,AX_U32)=(void* (*)(AX_U64, AX_U32))(dlsym(RTLD_DEFAULT,"AX_SYS_Mmap"));
    AX_S32 (*unmap)(void *,AX_U32)=(AX_S32 (*)(void*, AX_U32))(dlsym(RTLD_DEFAULT,"AX_SYS_Munmap"));
    unsigned stride=frame->u32PicStride[0];
    unsigned uv_stride=frame->u32PicStride[1] ? frame->u32PicStride[1] : stride;
    if (!map || !unmap || !b->pixels || !b->width || !b->height ||
        ((b->x | b->y | b->width | b->height) & 1U) || stride<frame->u32Width || uv_stride<frame->u32Width ||
        frame->enCompressMode!=AX_COMPRESS_MODE_NONE || frame->u32LeftPadding ||
        b->x>frame->u32Width || b->y>frame->u32Height ||
        b->width>frame->u32Width-b->x || b->height>frame->u32Height-b->y) return ENOTSUP;
    unsigned y_size=(b->height-1)*stride+b->width;
    unsigned uv_size=(b->height/2-1)*uv_stride+b->width;
    AX_U64 uv_base=frame->u64PhyAddr[1] ? frame->u64PhyAddr[1] :
        frame->u64PhyAddr[0]+(AX_U64)stride*frame->u32Height;
    unsigned char *y=(unsigned char*)(map(frame->u64PhyAddr[0]+(AX_U64)b->y*stride+b->x,y_size));
    if (!y || y==(void *)-1) return EIO;
    unsigned char *uv=(unsigned char*)(map(uv_base+(AX_U64)(b->y/2)*uv_stride+b->x,uv_size));
    if (!uv || uv==(void *)-1) { unmap(y,y_size); return EIO; }
    for (unsigned row=0;row<b->height;row++) for (unsigned col=0;col<b->width;col++) {
        uint16_t pixel=b->pixels[row*b->width+col];
        if (!(pixel&0x8000)) continue;
        y[row*stride+col]=(pixel&0x7fff) ? 235 : 16;
        uv[(row/2)*uv_stride+(col&~1U)]=128;
        uv[(row/2)*uv_stride+(col&~1U)+1]=128;
    }
    int result=unmap(uv,uv_size);
    result |= unmap(y,y_size);
    return result ? EIO : 0;
}

static void overlay_control(unsigned channel, AX_VIDEO_FRAME_S *frame, FILE *out,
                            const struct ca_overlay_bitmap *cross, unsigned request)
{
    int error=(request&1) ? (cross ? draw_cross(frame,cross) : ENOMEM) : 0;
    pthread_mutex_lock(&output_lock);
    /* Both the bitmap and this frame belong to the snapshotted request.
     * Never label old work with a sequence received while drawing it. */
    if (request!=atomic_load(&overlay_request)) {
        pthread_mutex_unlock(&output_lock);
        return;
    }
    if (error) atomic_store(&overlay_error,error);
    atomic_store(&overlay_done[channel],request);
    if (request!=overlay_acked && atomic_load(&overlay_done[0])==request &&
        atomic_load(&overlay_done[1])==request) {
        struct ca_z1_native_header h={CA_Z1_NATIVE_OVERLAY_MAGIC,0,
            atomic_load(&overlay_sequence),
            (uint32_t)(atomic_load(&overlay_error)),request&1};
        if (fwrite(&h,1,sizeof(h),out)!=sizeof(h)) stopped=true;
        overlay_acked=request;
    }
    pthread_mutex_unlock(&output_lock);
}

#if APCAM_HAVE_ZOOM
/* Digital zoom (see native.h). The live 1080p stream shows the middle of the
 * 4K picture, scaled by the IVPS engine: the 4K worker crops every 4K frame,
 * before the cross is drawn on it, into a block of the zoom pool and leaves it
 * in a one-frame mailbox, replacing a frame not yet taken. The live worker
 * encodes the newest one in place of its own 1080p frame, with the cross drawn
 * on it and the tracking samples taken from it. The 4K stream and photos keep
 * the whole picture. When the engine fails, zoom is off for the rest of the
 * helper's life: the live stream goes back to its own frames, and camera-app
 * is told. */
#define ZOOM_WIDTH 1920U
#define ZOOM_HEIGHT 1080U
#define ZOOM_FRAME_BYTES (ZOOM_WIDTH * ZOOM_HEIGHT * 3U / 2U)
#define ZOOM_BLOCK_BYTES ((ZOOM_FRAME_BYTES + 4095U) & ~4095U)
/* One in the mailbox, one being filled, one at the live encoder, one spare. */
#define ZOOM_BLOCKS 4U
#define ZOOM_MAX_TENTHS ((unsigned)(APCAM_ZOOM_MAX * 10.0f + 0.5f))
static_assert(ZOOM_MAX_TENTHS > CA_Z1_ZOOM_NONE && ZOOM_MAX_TENTHS <= 255U, "zoom range");
/* The live worker waits this long for the next zoomed frame; that many waits
 * in a row in vain turn zoom off, as do that many failed crops in a row. */
#define ZOOM_WAIT_MS 100U
#define ZOOM_MISSES 20U
#define ZOOM_FAILURES 3U
/* Crops that take longer than this on average, over a second, would hold up
 * the 4K stream and the live one: zoom turns off. */
#define ZOOM_SLOW_US 25000U
typedef AX_S32 (*zoom_crop_fn)(const AX_VIDEO_FRAME_S *, AX_VIDEO_FRAME_S *, const AX_IVPS_ASPECT_RATIO_S *);
typedef AX_S32 (*zoom_call_fn)(AX_VOID);
static zoom_crop_fn zoom_crop_resize;
static zoom_call_fn zoom_init, zoom_deinit;
struct zoom_frame {
    AX_BLK block;
    unsigned tenths;
    AX_VIDEO_FRAME_INFO_S info;
};
static pthread_mutex_t zoom_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t zoom_arrived; /* on the monotonic clock, from zoom_open */
static struct zoom_frame zoom_mailbox;
static bool zoom_full;
/* The zoom asked for, the sequence of the latest request, and why zoom failed. */
static atomic_uint zoom_want{CA_Z1_ZOOM_NONE}, zoom_sequence{0};
static atomic_int zoom_error{0};
/* The 4K worker's own, with the time its crops took since its last report. */
static AX_POOL zoom_pool = AX_INVALID_POOLID;
static bool zoom_ivps, zoom_ready;
static unsigned zoom_failures, zoom_shortages, zoom_crops;
static uint64_t zoom_crop_us;
/* The live worker's own: what it last told camera-app, and its vain waits. */
static unsigned zoom_told = CA_Z1_ZOOM_NONE, zoom_misses;
static uint32_t zoom_told_sequence;
static int zoom_told_error;

/* The IVPS library's crop and scale call; false if the camera lacks it. */
static bool zoom_open(void)
{
    pthread_condattr_t monotonic;
    pthread_condattr_init(&monotonic);
    pthread_condattr_setclock(&monotonic, CLOCK_MONOTONIC); /* see ax_wait */
    pthread_cond_init(&zoom_arrived, &monotonic);
    pthread_condattr_destroy(&monotonic);
    void *library = dlopen("libax_ivps.so", RTLD_LAZY | RTLD_GLOBAL);
    zoom_crop_resize = reinterpret_cast<zoom_crop_fn>(dlsym(RTLD_DEFAULT, "AX_IVPS_CropResize"));
    zoom_init = reinterpret_cast<zoom_call_fn>(dlsym(RTLD_DEFAULT, "AX_IVPS_Init"));
    zoom_deinit = reinterpret_cast<zoom_call_fn>(dlsym(RTLD_DEFAULT, "AX_IVPS_Deinit"));
    if (zoom_crop_resize && zoom_init && zoom_deinit) return true;
    printf("zoom: off: %s\n", library ? "the IVPS library lacks AX_IVPS_CropResize" : dlerror());
    zoom_crop_resize = NULL;
    return false;
}

/* Zoom is off from now on, for this reason; the live worker is woken. */
static void zoom_fail(int error)
{
    int none = 0;
    if (!zoom_error.compare_exchange_strong(none, error)) return;
    atomic_store(&zoom_want, CA_Z1_ZOOM_NONE);
    printf("zoom: off: %s\n", strerror(error));
    pthread_mutex_lock(&zoom_lock);
    pthread_cond_broadcast(&zoom_arrived);
    pthread_mutex_unlock(&zoom_lock);
}

/* A request from camera-app (the live worker, between frames). */
static void zoom_ask(const struct ca_z1_zoom_request *request)
{
    if (!request->sequence || request->tenths < CA_Z1_ZOOM_NONE || request->tenths > ZOOM_MAX_TENTHS ||
        request->reserved[0] || request->reserved[1])
        return;
    if (!zoom_crop_resize && request->tenths != CA_Z1_ZOOM_NONE) zoom_fail(ENOTSUP);
    atomic_store(&zoom_want, atomic_load(&zoom_error) ? CA_Z1_ZOOM_NONE : request->tenths);
    atomic_store(&zoom_sequence, request->sequence);
}

/* The 4K worker: IVPS and the zoom pool, the first time a zoom is wanted.
 * 0, or an error number. */
static int zoom_prepare(void)
{
    if (zoom_ready) return 0;
    const int initialised = zoom_init();
    printf("zoom: AX_IVPS_Init=%08x\n", (unsigned)initialised);
    if (initialised) return EIO;
    zoom_ivps = true;
    AX_POOL_CONFIG_T pool = {};
    APC_STATIC_ASSERT(sizeof(pool) == sizeof(cfg_raw_pool), "pool descriptor ABI");
    memcpy(&pool, cfg_raw_pool, sizeof(pool));
    pool.BlkSize = ZOOM_BLOCK_BYTES;
    pool.BlkCnt = ZOOM_BLOCKS;
    pool.CacheMode = POOL_CACHE_MODE_NONCACHE;
    zoom_pool = AX_FUNCTION(AX_POOL_CreatePool)(&pool);
    printf("zoom: AX_POOL_CreatePool=%08x\n", (unsigned)zoom_pool);
    if (zoom_pool == AX_INVALID_POOLID) return ENOMEM;
    zoom_ready = true;
    return 0;
}

/* A zoomed frame as the live encoder takes it: built afresh, as the thermal
 * frames are, never copied from a VIN frame and its SDK-private fields. */
static void zoom_describe(AX_VIDEO_FRAME_S *d, AX_BLK block, AX_U64 address, void *pixels,
                          const AX_VIDEO_FRAME_S *source)
{
    *d = AX_VIDEO_FRAME_S{};
    d->u32Width = ZOOM_WIDTH;
    d->u32Height = ZOOM_HEIGHT;
    d->enImgFormat = AX_YUV420_SEMIPLANAR;
    d->enCompressMode = AX_COMPRESS_MODE_NONE;
    d->u32PicStride[0] = d->u32PicStride[1] = ZOOM_WIDTH;
    d->u64PhyAddr[0] = address;
    d->u64PhyAddr[1] = address + (AX_U64)ZOOM_WIDTH * ZOOM_HEIGHT;
    d->u64VirAddr[0] = (AX_U64)(uintptr_t)pixels;
    d->u64VirAddr[1] = pixels ? d->u64VirAddr[0] + (AX_U64)ZOOM_WIDTH * ZOOM_HEIGHT : 0U;
    d->u32BlkId[0] = block;
    d->u64PTS = source->u64PTS;
    d->u64SeqNum = source->u64SeqNum;
    d->u32FrameSize = ZOOM_FRAME_BYTES;
}

/* The 4K worker: this frame's middle at the zoom wanted, into the mailbox. */
static void zoom_produce(const AX_VIDEO_FRAME_S *v)
{
    const unsigned tenths = atomic_load(&zoom_want);
    if (tenths <= CA_Z1_ZOOM_NONE || atomic_load(&zoom_error) || !zoom_crop_resize) return;
    if (v->enImgFormat != AX_YUV420_SEMIPLANAR || v->enCompressMode != AX_COMPRESS_MODE_NONE ||
        v->u32LeftPadding || v->u32PicStride[0] < v->u32Width) {
        zoom_fail(ENOTSUP);
        return;
    }
    const int prepared = zoom_prepare();
    if (prepared) {
        zoom_fail(prepared);
        return;
    }
    const AX_BLK block = AX_FUNCTION(AX_POOL_GetBlock)(zoom_pool, ZOOM_BLOCK_BYTES, NULL);
    if (block == AX_INVALID_BLOCKID) {
        /* All out: no zoomed frame this time; the live worker waits for the next. */
        if (!zoom_shortages++) puts("zoom: no free frame buffer");
        return;
    }
    const AX_U64 address = AX_FUNCTION(AX_POOL_Handle2PhysAddr)(block);
    void *pixels = AX_FUNCTION(AX_POOL_GetBlockVirAddr)(block);
    if (!address) {
        AX_FUNCTION(AX_POOL_ReleaseBlock)(block);
        zoom_fail(EIO);
        return;
    }
    const struct ca_z1_crop crop = ca_z1_zoom_crop(v->u32Width, v->u32Height, tenths);
    AX_VIDEO_FRAME_S source = *v;
    source.s16OffsetLeft = (AX_S16)crop.x;
    source.s16OffsetTop = (AX_S16)crop.y;
    source.s16OffsetRight = (AX_S16)(crop.x + crop.width);
    source.s16OffsetBottom = (AX_S16)(crop.y + crop.height);
    struct zoom_frame z = {};
    z.block = block;
    z.tenths = tenths;
    zoom_describe(&z.info.stVFrame, block, address, pixels, v);
    /* Zero is AX_IVPS_ASPECT_RATIO_STRETCH, with room for a longer structure
     * than the public header's. */
    static const uint64_t stretch[32] = {};
    struct timespec began, ended;
    clock_gettime(CLOCK_MONOTONIC, &began);
    const int r = zoom_crop_resize(&source, &z.info.stVFrame, reinterpret_cast<const AX_IVPS_ASPECT_RATIO_S *>(stretch));
    clock_gettime(CLOCK_MONOTONIC, &ended);
    zoom_crop_us += (uint64_t)((ended.tv_sec - began.tv_sec) * 1000000LL + (ended.tv_nsec - began.tv_nsec) / 1000);
    zoom_crops++;
    if (r) {
        AX_FUNCTION(AX_POOL_ReleaseBlock)(block);
        printf("zoom: AX_IVPS_CropResize=%08x crop=%ux%u+%u+%u\n", (unsigned)r, crop.width, crop.height,
               crop.x, crop.y);
        if (++zoom_failures >= ZOOM_FAILURES) zoom_fail(EIO);
        return;
    }
    zoom_failures = 0;
    /* As the encoder must see it, whatever the call left in it. */
    zoom_describe(&z.info.stVFrame, block, address, pixels, v);
    pthread_mutex_lock(&zoom_lock);
    const AX_BLK older = zoom_full ? zoom_mailbox.block : AX_INVALID_BLOCKID;
    zoom_mailbox = z;
    zoom_full = true;
    pthread_cond_broadcast(&zoom_arrived);
    pthread_mutex_unlock(&zoom_lock);
    if (older != AX_INVALID_BLOCKID) AX_FUNCTION(AX_POOL_ReleaseBlock)(older);
}

/* The 4K worker, once a second: how long its crops took on average, for its
 * report; zoom turns off if they would hold the streams up. */
static void zoom_report(char *text, size_t size)
{
    *text = 0;
    if (!zoom_crops) return;
    const uint64_t average = zoom_crop_us / zoom_crops;
    snprintf(text, size, " crop_ms=%.1f", average / 1000.0);
    if (zoom_crops >= 10U && average > ZOOM_SLOW_US) {
        printf("zoom: each crop takes %.1f ms, too long for %u fps\n", average / 1000.0, (unsigned)APCAM_FRAME_RATE);
        zoom_fail(ETIME);
    }
    zoom_crops = 0;
    zoom_crop_us = 0;
}

/* The live worker: the newest zoomed frame, waiting up to ZOOM_WAIT_MS for one. */
static bool zoom_take(struct zoom_frame *z)
{
    struct timespec until;
    clock_gettime(CLOCK_MONOTONIC, &until);
    until.tv_nsec += (long)ZOOM_WAIT_MS * 1000000L;
    if (until.tv_nsec >= 1000000000L) {
        until.tv_sec++;
        until.tv_nsec -= 1000000000L;
    }
    pthread_mutex_lock(&zoom_lock);
    while (!zoom_full && !stopped && !atomic_load(&zoom_error) &&
           pthread_cond_timedwait(&zoom_arrived, &zoom_lock, &until) != ETIMEDOUT) {
    }
    const bool taken = zoom_full;
    if (taken) {
        *z = zoom_mailbox;
        zoom_full = false;
    }
    pthread_mutex_unlock(&zoom_lock);
    return taken;
}

/* A zoomed frame no longer wanted goes back to the pool. */
static void zoom_discard(void)
{
    pthread_mutex_lock(&zoom_lock);
    const AX_BLK older = zoom_full ? zoom_mailbox.block : AX_INVALID_BLOCKID;
    zoom_full = false;
    pthread_mutex_unlock(&zoom_lock);
    if (older != AX_INVALID_BLOCKID) AX_FUNCTION(AX_POOL_ReleaseBlock)(older);
}

/* The live worker, holding output_lock, before a frame of zoom tenths: tell
 * camera-app of another zoom, of a failure, or answer its latest request once
 * the frames have the zoom it asked for. False if the write failed. */
static bool zoom_tell(FILE *out, unsigned tenths)
{
    const uint32_t sequence = atomic_load(&zoom_sequence);
    const int error = atomic_load(&zoom_error);
    const bool answer = sequence != zoom_told_sequence && (error || tenths == atomic_load(&zoom_want));
    if (tenths == zoom_told && error == zoom_told_error && !answer) return true;
    const struct ca_z1_native_header header = {CA_Z1_NATIVE_ZOOM_MAGIC, 0, answer ? sequence : 0U,
                                               (uint32_t)error, tenths};
    if (fwrite(&header, 1, sizeof(header), out) != sizeof(header)) return false;
    zoom_told = tenths;
    zoom_told_error = error;
    if (answer) zoom_told_sequence = sequence;
    return true;
}

/* At the end: a frame left in the mailbox, and IVPS. */
static void zoom_close(void)
{
    zoom_discard();
    if (zoom_ivps) {
        printf("zoom: AX_IVPS_Deinit=%08x\n", (unsigned)zoom_deinit());
        zoom_ivps = false;
    }
}
#endif

static void read_overlay_request(void)
{
    ssize_t bytes=recv(3,overlay_request_bytes+overlay_request_length,
                       sizeof(overlay_request_bytes)-overlay_request_length,MSG_DONTWAIT);
    if (bytes>0) overlay_request_length+=(size_t)bytes;
    if (overlay_request_length!=sizeof(overlay_request_bytes)) return;
    overlay_request_length=0;
#if APCAM_HAVE_PHOTO
    /* A photo request has its kind where an overlay request has its version. */
    if (overlay_request_bytes[offsetof(struct ca_z1_photo_request,kind)]==CA_Z1_NATIVE_PHOTO_KIND) {
        struct ca_z1_photo_request photo;
        memcpy(&photo,overlay_request_bytes,sizeof(photo));
        photo_ask(&photo);
        return;
    }
#endif
#if APCAM_HAVE_ZOOM
    /* So has a zoom request. */
    if (overlay_request_bytes[offsetof(struct ca_z1_zoom_request,kind)]==CA_Z1_NATIVE_ZOOM_KIND) {
        struct ca_z1_zoom_request zoom;
        memcpy(&zoom,overlay_request_bytes,sizeof(zoom));
        zoom_ask(&zoom);
        return;
    }
#endif
    struct ca_z1_overlay_request request;
    memcpy(&request,overlay_request_bytes,sizeof(request));
    if (!request.sequence || request.desired>1 ||
        request.reserved[0]!=CA_Z1_NATIVE_OVERLAY_VERSION || request.reserved[1] || request.reserved[2]) return;
    pthread_mutex_lock(&output_lock);
    unsigned previous=atomic_load(&overlay_request);
    atomic_store(&overlay_error,0);
    atomic_store(&overlay_sequence,request.sequence);
    atomic_store(&overlay_request,((previous&~1U)+2)|request.desired);
    pthread_mutex_unlock(&output_lock);
}

struct overlay_cache {
    struct ca_overlay_bitmap bits[CA_OVERLAY_REGIONS];
    bool enabled;
    unsigned width, height, request;
};

static void overlay_frame(unsigned channel, AX_VIDEO_FRAME_S *frame, FILE *out,
                          struct overlay_cache *cache)
{
    unsigned state=atomic_load(&overlay_request);
    bool enabled=(state&1U)!=0;
    if (enabled!=cache->enabled || (enabled &&
        (cache->width!=frame->u32Width || cache->height!=frame->u32Height ||
         (!cache->bits[0].pixels && cache->request!=state)))) {
        ca_overlay_free(cache->bits);
        cache->enabled=enabled;
        cache->width=frame->u32Width;
        cache->height=frame->u32Height;
        cache->request=state;
        if (enabled) {
            struct ca_overlay_geometry geometry;
            ca_overlay_geometry(&geometry,frame->u32Width,frame->u32Height,true,false,0);
            if (ca_overlay_bitmaps(cache->bits,frame->u32Width,frame->u32Height,&geometry)<0)
                ca_overlay_free(cache->bits);
        }
    }
    overlay_control(channel,frame,out,
                    enabled && cache->bits[0].pixels ? &cache->bits[0] : NULL,state);
}

struct encoder_worker {
    unsigned channel, limit, frames, skipped;
    size_t bytes;
    FILE *out;
    bool framed, failed;
};

/* Stream 1, the recorded 4K stream, runs at APCAM_RECORDING_4K_FRAME_RATE. Of
 * the sensor's APCAM_FRAME_RATE frames, it keeps each one that comes at least
 * UHD_DIVISOR - 1/2 sensor periods after the last one kept: at 15 of 30 fps,
 * every second frame, 66.7 ms apart, and the next one after a frame the sensor
 * dropped. The others go back to the VIN unencoded. */
static_assert(APCAM_RECORDING_4K_FRAME_RATE > 0 &&
                  APCAM_FRAME_RATE % APCAM_RECORDING_4K_FRAME_RATE == 0,
              "the 4K frame rate must be a whole fraction of the sensor's");
#define UHD_DIVISOR (APCAM_FRAME_RATE / APCAM_RECORDING_4K_FRAME_RATE)
#define UHD_MIN_SPACING_US ((2ULL * UHD_DIVISOR - 1ULL) * 1000000ULL / (2ULL * APCAM_FRAME_RATE))
static bool uhd_keep(bool *have, uint64_t *kept_pts, uint64_t pts)
{
    if (*have && pts - *kept_pts < UHD_MIN_SPACING_US) return false;
    *have = true;
    *kept_pts = pts;
    return true;
}

#if APCAM_ISP_STARTUP_TRACE
/* The mean of n samples and their 10th and 90th percentiles. */
static void luma_stats(const uint8_t *luma, size_t n, double *mean, unsigned *p10, unsigned *p90)
{
    size_t histogram[256] = {};
    uint64_t sum = 0;
    for (size_t i = 0; i < n; i++) {
        histogram[luma[i]]++;
        sum += luma[i];
    }
    *mean = n ? (double)sum / (double)n : 0.0;
    *p10 = *p90 = 255;
    size_t seen = 0;
    bool have10 = false, have90 = false;
    for (unsigned value = 0; value < 256; value++) {
        seen += histogram[value];
        if (!have10 && seen * 10 >= n) { *p10 = value; have10 = true; }
        if (!have90 && seen * 10 >= n * 9) { *p90 = value; have90 = true; }
    }
}
static uint64_t luma_start_ms, luma_next_ms;
/* The live picture's brightness from the tracking samples (video levels
 * 0-255): each sample's kept for the ISP trace (luma_latest) through its
 * minute and a little after, and printed each second for the helper's first
 * minute, then each minute. */
static void report_luma(const uint8_t *luma, size_t n)
{
    const uint64_t now = mono_ms();
    if (!luma_start_ms) luma_start_ms = luma_next_ms = now;
    if (!n) return;
    const uint64_t elapsed = now - luma_start_ms;
    const bool trace = elapsed <= ISP_TRACE_MS + 5000U, print = now >= luma_next_ms;
    if (!trace && !print) return;
    double mean;
    unsigned p10, p90;
    luma_stats(luma, n, &mean, &p10, &p90);
    if (trace) {
        pthread_mutex_lock(&luma_lock);
        luma_latest.ms = now;
        luma_latest.mean = mean;
        luma_latest.p10 = p10;
        luma_latest.p90 = p90;
        pthread_mutex_unlock(&luma_lock);
    }
    if (!print) return;
    luma_next_ms = now + (elapsed < 60000U ? 1000U : 60000U);
    printf("luma: %.1fs mean %.1f p10 %u p90 %u\n", elapsed / 1000.0, mean, p10, p90);
}
#endif
static void publish_tracking_luma(AX_VIDEO_FRAME_S *v,FILE *out)
{
    if(v->enCompressMode!=AX_COMPRESS_MODE_NONE || v->u32PicStride[0]<v->u32Width ||
       v->u32LeftPadding || !v->u32Width || !v->u32Height) return;
    auto map=reinterpret_cast<void*(*)(AX_U64,AX_U32)>(sym("AX_SYS_Mmap"));
    auto unmap=reinterpret_cast<int(*)(void*,AX_U32)>(sym("AX_SYS_Munmap"));
    /* Through an uncached mapping every sampled byte is its own bus read,
     * about 12 ms per call on the live stream's encode thread: enough to drop
     * it to 25 fps. Read through the cache instead, invalidated first because
     * the ISP has written this pool buffer since it was last read. Older SDKs
     * without these functions keep the uncached read. */
    typedef void *(*cached_map_fn)(AX_U64, AX_U32);
    typedef AX_S32 (*invalidate_fn)(AX_U64, AX_VOID *, AX_U32);
    static const cached_map_fn map_cached=reinterpret_cast<cached_map_fn>(dlsym(RTLD_DEFAULT,"AX_SYS_MmapCache"));
    static const invalidate_fn invalidate=reinterpret_cast<invalidate_fn>(dlsym(RTLD_DEFAULT,"AX_SYS_MinvalidateCache"));
    const bool cached=map_cached && invalidate;
    const unsigned size=v->u32PicStride[0]*v->u32Height;
    auto *pixels=static_cast<uint8_t *>(cached ? map_cached(v->u64PhyAddr[0],size) : map(v->u64PhyAddr[0],size));
    if(!pixels || pixels==reinterpret_cast<void *>(-1)) return;
    if(cached && invalidate(v->u64PhyAddr[0],pixels,size)) { (void)unmap(pixels,size); return; }
    uint8_t luma[320*180];
    for(unsigned y=0;y<180;y++) for(unsigned x=0;x<320;x++)
        luma[y*320+x]=pixels[(uint64_t(y)*v->u32Height/180)*v->u32PicStride[0]+uint64_t(x)*v->u32Width/320];
    (void)unmap(pixels,size);
#if APCAM_ISP_STARTUP_TRACE
    report_luma(luma,sizeof(luma));
#endif
    const ca_z1_native_header header={CA_Z1_NATIVE_LUMA_MAGIC,sizeof(luma),mono_ms(),0,0};
    pthread_mutex_lock(&output_lock);
    if(fwrite(&header,1,sizeof(header),out)!=sizeof(header) || fwrite(luma,1,sizeof(luma),out)!=sizeof(luma)) stopped=true;
    pthread_mutex_unlock(&output_lock);
}
static void *encode(void *opaque) {
    struct encoder_worker *worker = (encoder_worker*)(opaque);
    unsigned c = worker->channel;
    bool framed = worker->framed;
    int r;
    struct overlay_cache cross= {};
    const unsigned divisor = c ? UHD_DIVISOR : 1U;
    uint64_t deadline = framed ? UINT64_MAX : mono_ms() + 15000ULL * divisor, first_pts = 0, kept_pts = 0;
    bool have_kept = false;
    while (worker->frames < worker->limit && !stopped && mono_ms() < deadline) {
        if (temp() >= APCAM_SOC_STOP_MC) {
            puts("thermal stop");
            goto failed;
        }
        unsigned vin = c ? 0 : 1, w = c ? 3840 : 1920, h = c ? 2160 : 1080;
        union {
            uint64_t align;
            unsigned char raw[2048];
            AX_IMG_INFO_T info;
        } f = {};
        r = ax_wait("GetYuvFrame", vin, [&] {
            return ((fn4)sym("AX_VIN_GetYuvFrame"))(0, vin, (uintptr_t)&f, 1000);
        });
        if (r) {
            printf("GetYuvFrame vin=%u r=%08x\n", vin, r);
            goto failed;
        }
        AX_VIDEO_FRAME_S *v = &f.info.tFrameInfo.stVFrame;
        if (!worker->frames)
            printf("YUV vin=%u %ux%u stride=%u size=%u\n", vin, v->u32Width, v->u32Height,
                   v->u32PicStride[0], v->u32FrameSize);
        if (v->u32Width != w || v->u32Height != h || v->enImgFormat != AX_YUV420_SEMIPLANAR) {
            call("AX_VIN_ReleaseYuvFrame", 0, vin, (uintptr_t)&f, 0);
            goto failed;
        }
#if APCAM_HAVE_ZOOM
        /* The live stream's zoomed frame: every 4K frame's middle, before the
         * photo, the 4K stream's frame skipping and the cross. */
        if (c == 1 && framed) zoom_produce(v);
#endif
#if APCAM_HAVE_PHOTO
        /* A photo takes the next 4K frame, kept for video or not, before the
         * cross is drawn on it. */
        uint32_t photo = 0;
        if (c == 1 && framed && (photo_lenses & CA_Z1_PHOTO_COLOR) && photo_take(CA_Z1_PHOTO_COLOR, &photo))
            photo_encode(PHOTO_CHANNEL, &f.info.tFrameInfo, photo, CA_Z1_PHOTO_COLOR);
#endif
        if (divisor > 1 && !uhd_keep(&have_kept, &kept_pts, v->u64PTS)) {
            worker->skipped++;
            if (call("AX_VIN_ReleaseYuvFrame", 0, vin, (uintptr_t)&f, 0))
                goto failed;
            continue;
        }
        /* What the encoder is given: this frame, or on the live stream when
         * zoomed, the 4K worker's newest crop of the same scene. */
        AX_VIDEO_FRAME_INFO_S *input = &f.info.tFrameInfo;
        AX_VIDEO_FRAME_S *picture = v;
        unsigned tenths = CA_Z1_ZOOM_NONE;
#if APCAM_HAVE_ZOOM
        struct zoom_frame zoomed = {};
        bool have_zoomed = false;
        if (c == 0 && framed) {
            if (atomic_load(&zoom_want) > CA_Z1_ZOOM_NONE && !atomic_load(&zoom_error)) {
                have_zoomed = zoom_take(&zoomed);
                if (have_zoomed) {
                    zoom_misses = 0;
                    input = &zoomed.info;
                    picture = &zoomed.info.stVFrame;
                    tenths = zoomed.tenths;
                } else if (++zoom_misses >= ZOOM_MISSES) {
                    zoom_fail(ETIMEDOUT);  /* and this frame goes out whole */
                } else {
                    /* No frame of the whole picture between zoomed ones: this
                     * frame goes out not at all, and the next a frame later. */
                    worker->skipped++;
                    if (call("AX_VIN_ReleaseYuvFrame", 0, vin, (uintptr_t)&f, 0))
                        goto failed;
                    continue;
                }
            } else {
                zoom_misses = 0;
                zoom_discard();
            }
        }
#endif
        if (framed) {
            if(c==0 && worker->frames%2==0) publish_tracking_luma(picture,worker->out);
            if (c==0) read_overlay_request();
#if APCAM_HAVE_PHOTO
            if (c==0) photo_expire();
#endif
            overlay_frame(c,picture,worker->out,&cross);
        }
        r = ax_wait("SendFrame", c, [&] {
            return ((fn4)sym("AX_VENC_SendFrame"))(c, (uintptr_t)input, 1000, 0);
        });
        int released = call("AX_VIN_ReleaseYuvFrame", 0, vin, (uintptr_t)&f, 0);
#if APCAM_HAVE_ZOOM
        /* The encoder takes its own reference to the block, as to a VIN frame. */
        if (have_zoomed) AX_FUNCTION(AX_POOL_ReleaseBlock)(zoomed.block);
#endif
        if (r || released) {
            printf("SendFrame=%08x\n", r);
            goto failed;
        }
        AX_VENC_STREAM_S stream = {};
        r = ax_wait("GetStream", c, [&] {
            return ((fn4)sym("AX_VENC_GetStream"))(c, (uintptr_t)&stream, 1000, 0);
        });
        if (r) {
            printf("GetStream=%08x\n", r);
            goto failed;
        }
        size_t n = stream.stPack.u32Len;
        uint64_t pts = stream.stPack.u64PTS;
        if (!worker->frames)
            first_pts = pts;
        int good = stream.stPack.pu8Addr && n && n < CA_Z1_NATIVE_MAX_FRAME;
        if (framed)
            pthread_mutex_lock(&output_lock);
#if APCAM_HAVE_ZOOM
        if (good && framed && c == 0) good = zoom_tell(worker->out, tenths);
#endif
        if (good && framed) {
            bool key = false;
            const uint8_t *data = stream.stPack.pu8Addr;
            for (size_t i = 0; i + 3 < n; i++)
                if (data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 1 &&
                    (data[i + 3] & 31) == 5) {
                    key = true;
                    break;
                }
            struct ca_z1_native_header header = {CA_Z1_NATIVE_MAGIC, (uint32_t)n, pts, key, c};
            good = fwrite(&header, 1, sizeof(header), worker->out) == sizeof(header);
        }
        good = good && fwrite(stream.stPack.pu8Addr, 1, n, worker->out) == n;
        if (framed)
            pthread_mutex_unlock(&output_lock);
        r = call("AX_VENC_ReleaseStream", c, (uintptr_t)&stream, 0, 0);
        if (!good || r)
            goto failed;
        worker->frames++;
        worker->bytes += n;
        /* About once a second on each stream, with the live stream's zoom. */
        if (worker->frames % (APCAM_FRAME_RATE / divisor) == 0) {
            char zoom[24] = "";
            if (tenths != CA_Z1_ZOOM_NONE) snprintf(zoom, sizeof(zoom), " zoom=%u.%u", tenths / 10U, tenths % 10U);
#if APCAM_HAVE_ZOOM
            if (c == 1 && framed) zoom_report(zoom, sizeof(zoom));
#endif
            printf("stream=%u frames=%u skipped=%u bytes=%zu temp=%d pts_span_us=%llu%s\n", c,
                   worker->frames, worker->skipped, worker->bytes, temp(),
                   (unsigned long long)(pts - first_pts), zoom);
        }
    }
    ca_overlay_free(cross.bits);
    return NULL;
failed:
    worker->failed = !stopped;
    stopped = true;
    ca_overlay_free(cross.bits);
    return NULL;
}
#if APCAM_TARGET == APCAM_TARGET_Z2_MINI
#define CA_Z2_THERMAL_VIDEO 1
/* Thermal video (Z2-Mini): the USB core's own 8-bit picture, scaled to the
 * thermal stream size, encoded on its own channel and sent as stream 2. It is
 * best effort: a missing core or a failure here is logged and retried, and
 * never stops or slows the RGB streams. */
#define THERMAL_CHANNEL 2U
#define THERMAL_WIDTH APCAM_THERMAL_STREAM_WIDTH
#define THERMAL_HEIGHT APCAM_THERMAL_STREAM_HEIGHT
#define THERMAL_FPS APCAM_THERMAL_FRAME_RATE
/* The encoder can hold three frames (two queued, one encoding); one more is
 * being filled. */
#define THERMAL_BLOCKS 6U
#define THERMAL_BUFFERS 3
/* The Z2-Mini's core sends 50 frames a second. Encoding the newest frame each
 * time kept about 33 of them, unevenly 20 or 40 ms apart. Frames kept at least
 * 30 ms apart give an even 25 fps from a 50 Hz core, and every frame of a core
 * at 33 Hz or less. */
#define THERMAL_MIN_SPACING_US 30000U

struct thermal_worker {
    FILE *out;
    bool inverted;
    AX_POOL pool;
    int fd;
    unsigned interface;
    /* Reader to encoder hand-over: three USB buffers, one being filled, the
     * latest complete frame, and the one being encoded. */
    pthread_mutex_t lock;
    pthread_cond_t changed;
    uint8_t *buffers[THERMAL_BUFFERS];
    int writing, ready, encoding;
    uint64_t ready_us;
    bool reader_done, reader_stop;
    uint64_t kept_us;
    unsigned received, kept, skipped, encoded, failures, failed;
};
static struct thermal_worker thermal;

static uint64_t mono_us(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000000ULL + t.tv_nsec / 1000;
}

/* Whether a frame read at now_us is passed on (see THERMAL_MIN_SPACING_US). */
static bool thermal_keep(uint64_t *kept_us, uint64_t now_us)
{
    if (*kept_us && now_us - *kept_us < THERMAL_MIN_SPACING_US) return false;
    *kept_us = now_us;
    return true;
}

/* Find and claim the core. Quiet while it stays missing. */
static int thermal_open(struct thermal_worker *t, bool *reported_missing)
{
    char path[300] = "";
    struct ca_z2_thermal_interface found = {-1, 0, 0};
    DIR *buses = opendir("/dev/bus/usb");
    struct dirent *bus;
    while (buses && !*path && (bus = readdir(buses))) {
        if (bus->d_name[0] == '.') continue;
        char bus_path[300];
        snprintf(bus_path, sizeof(bus_path), "/dev/bus/usb/%s", bus->d_name);
        DIR *devices = opendir(bus_path);
        struct dirent *device;
        while (devices && !*path && (device = readdir(devices))) {
            if (device->d_name[0] == '.') continue;
            char candidate[600];
            snprintf(candidate, sizeof(candidate), "%s/%s", bus_path, device->d_name);
            int fd = open(candidate, O_RDONLY | O_CLOEXEC);
            if (fd < 0) continue;
            uint8_t descriptors[4096];
            ssize_t length = read(fd, descriptors, sizeof(descriptors));
            close(fd);
            unsigned vid = 0, pid = 0;
            if (length > 0 &&
                ca_z2_thermal_parse_descriptors(descriptors, (size_t)length, &vid, &pid, &found) > 0)
                snprintf(path, sizeof(path), "%.299s", candidate);
        }
        if (devices) closedir(devices);
    }
    if (buses) closedir(buses);
    if (!*path) {
        if (!*reported_missing) puts("thermal: no thermal core on USB; checking every 5 s");
        *reported_missing = true;
        return -1;
    }
    *reported_missing = false;
    int fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        printf("thermal: opening %s: %s\n", path, strerror(errno));
        return -1;
    }
    struct usbdevfs_ioctl detach = {};
    detach.ifno = found.number;
    detach.ioctl_code = USBDEVFS_DISCONNECT;
    if (ioctl(fd, USBDEVFS_IOCTL, &detach) < 0 && errno != ENODATA)
        printf("thermal: detaching the kernel driver: %s\n", strerror(errno));
    unsigned number = (unsigned)found.number;
    if (ioctl(fd, USBDEVFS_CLAIMINTERFACE, &number) < 0) {
        printf("thermal: claiming interface %u: %s\n", number, strerror(errno));
        close(fd);
        return -1;
    }
    printf("thermal: core %s interface %u, endpoint 0x81 max packet %u\n", path, number,
           found.max_packet);
    t->fd = fd;
    t->interface = number;
    return 0;
}

static void thermal_close(struct thermal_worker *t)
{
    if (t->fd < 0) return;
    unsigned number = t->interface;
    ioctl(t->fd, USBDEVFS_RELEASEINTERFACE, &number);
    close(t->fd);
    t->fd = -1;
}

/* Read whole frames into the free buffer; publish each as the latest. */
static void *thermal_read(void *opaque)
{
    struct thermal_worker *t = (struct thermal_worker *)opaque;
    bool first = true;
    for (;;) {
        pthread_mutex_lock(&t->lock);
        const bool stop_reading = t->reader_stop;
        pthread_mutex_unlock(&t->lock);
        if (stopped || stop_reading) break;
        struct usbdevfs_bulktransfer transfer = {};
        transfer.ep = CA_Z2_THERMAL_EP_FRAMES;
        transfer.len = CA_Z2_THERMAL_FRAME_BYTES;
        transfer.timeout = 1000;
        transfer.data = t->buffers[t->writing];
        int n = ioctl(t->fd, USBDEVFS_BULK, &transfer);
        if (n < 0) {
            if (errno == ETIMEDOUT || errno == EINTR) continue;
            printf("thermal: reading the core: %s\n", strerror(errno));
            break;
        }
        pthread_mutex_lock(&t->lock);
        const bool valid = ca_z2_thermal_frame_valid(t->buffers[t->writing], (size_t)n);
        const uint64_t now = mono_us();
        if (!valid || first) {
            t->skipped++;
            if (valid) first = false;  /* the first frame after opening can be corrupt */
        } else {
            t->received++;
            /* A frame too soon after the last kept one is dropped: the next
             * frame is read into the same buffer. */
            if (thermal_keep(&t->kept_us, now)) {
                t->kept++;
                t->ready = t->writing;
                t->ready_us = now;
                for (int i = 0; i < THERMAL_BUFFERS; i++)
                    if (i != t->ready && i != t->encoding) { t->writing = i; break; }
                pthread_cond_signal(&t->changed);
            }
        }
        pthread_mutex_unlock(&t->lock);
    }
    pthread_mutex_lock(&t->lock);
    t->reader_done = true;
    pthread_cond_signal(&t->changed);
    pthread_mutex_unlock(&t->lock);
    return NULL;
}

/* Encode one frame as stream 2. False if it was not sent. */
static bool thermal_encode(struct thermal_worker *t, const uint8_t *frame, uint64_t pts,
                           uint64_t sequence, uint8_t *nv12, uint8_t *scratch)
{
    const size_t size = ca_z2_thermal_nv12_bytes(THERMAL_WIDTH, THERMAL_HEIGHT);
    ca_z2_thermal_nv12(frame, t->inverted, THERMAL_WIDTH, THERMAL_HEIGHT, nv12, scratch);
    AX_BLK block = AX_FUNCTION(AX_POOL_GetBlock)(t->pool, size, NULL);
    if (block == AX_INVALID_BLOCKID) {
        t->failed++;
        if (!t->failures++) puts("thermal: no free frame buffer");
        return false;
    }
    void *pixels = AX_FUNCTION(AX_POOL_GetBlockVirAddr)(block);
    AX_U64 address = AX_FUNCTION(AX_POOL_Handle2PhysAddr)(block);
    if (!pixels || !address) {
        t->failed++;
        if (!t->failures++) puts("thermal: frame buffer has no address");
        AX_FUNCTION(AX_POOL_ReleaseBlock)(block);
        return false;
    }
    memcpy(pixels, nv12, size);
    AX_VIDEO_FRAME_INFO_S input = {};
    AX_VIDEO_FRAME_S *v = &input.stVFrame;
    v->u32Width = THERMAL_WIDTH;
    v->u32Height = THERMAL_HEIGHT;
    v->enImgFormat = AX_YUV420_SEMIPLANAR;
    v->enCompressMode = AX_COMPRESS_MODE_NONE;
    v->u32PicStride[0] = v->u32PicStride[1] = THERMAL_WIDTH;
    v->u64PhyAddr[0] = address;
    v->u64PhyAddr[1] = address + (AX_U64)THERMAL_WIDTH * THERMAL_HEIGHT;
    v->u32BlkId[0] = block;
    v->u64PTS = pts;
    v->u64SeqNum = sequence;
    v->u32FrameSize = (AX_U32)size;
    int r = ax_wait("thermal SendFrame", THERMAL_CHANNEL, [&] {
        return ((fn4)sym("AX_VENC_SendFrame"))(THERMAL_CHANNEL, (uintptr_t)&input, 1000, 0);
    });
#if APCAM_HAVE_PHOTO
    /* A thermal photo is this frame, sent to the JPEG channel too before the
     * block goes back. */
    uint32_t photo = 0;
    const bool photographed = !r && (photo_lenses & CA_Z1_PHOTO_THERMAL) &&
                              photo_take(CA_Z1_PHOTO_THERMAL, &photo);
    const int photo_sent = photographed ? ax_wait("photo SendFrame", PHOTO_THERMAL_CHANNEL, [&] {
        return ((fn4)sym("AX_VENC_SendFrame"))(PHOTO_THERMAL_CHANNEL, (uintptr_t)&input, 1000, 0);
    }) : 0;
#endif
    /* The encoder takes its own reference to a frame it accepts, as it does for
     * VIN frames: return ours either way, or the pool runs dry. (XFRobot's
     * pipeline releases each thermal block after the next stage's SendFrame.) */
    AX_FUNCTION(AX_POOL_ReleaseBlock)(block);
#if APCAM_HAVE_PHOTO
    if (photographed && photo_sent) {
        printf("photo: SendFrame channel=%u result=%08x\n", PHOTO_THERMAL_CHANNEL, (unsigned)photo_sent);
        photo_reply(photo, CA_Z1_PHOTO_THERMAL, NULL, 0, EIO);
    } else if (photographed) {
        photo_finish(PHOTO_THERMAL_CHANNEL, photo, CA_Z1_PHOTO_THERMAL);
    }
#endif
    if (r) {
        t->failed++;
        if (!t->failures++) printf("thermal: SendFrame=%08x\n", (unsigned)r);
        return false;
    }
    AX_VENC_STREAM_S stream = {};
    r = ax_wait("thermal GetStream", THERMAL_CHANNEL, [&] {
        return ((fn4)sym("AX_VENC_GetStream"))(THERMAL_CHANNEL, (uintptr_t)&stream, 1000, 0);
    });
    if (r) {
        t->failed++;
        if (!t->failures++) printf("thermal: GetStream=%08x\n", (unsigned)r);
        return false;
    }
    const size_t n = stream.stPack.u32Len;
    const uint8_t *data = stream.stPack.pu8Addr;
    bool ok = data && n && n < CA_Z1_NATIVE_MAX_FRAME;
    if (ok) {
        bool key = false;
        for (size_t i = 0; i + 3 < n; i++)
            if (data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 1 && (data[i + 3] & 31) == 5) {
                key = true;
                break;
            }
        struct ca_z1_native_header header = {CA_Z1_NATIVE_MAGIC, (uint32_t)n, pts, key,
                                             THERMAL_CHANNEL};
        pthread_mutex_lock(&output_lock);
        if (fwrite(&header, 1, sizeof(header), t->out) != sizeof(header) ||
            fwrite(data, 1, n, t->out) != n)
            stopped = true;  /* camera-app has gone: the whole helper ends */
        pthread_mutex_unlock(&output_lock);
    }
    call("AX_VENC_ReleaseStream", THERMAL_CHANNEL, (uintptr_t)&stream, 0, 0);
    if (ok) {
#if APCAM_HAVE_PHOTO
        pthread_mutex_lock(&photo_lock);
        photo_thermal_ms = mono_ms();  /* frames are arriving: thermal photos can be taken */
        pthread_mutex_unlock(&photo_lock);
#endif
        t->failures = 0;
        t->encoded++;
    } else {
        t->failed++;
        t->failures++;
    }
    return ok;
}

static void *thermal_run(void *opaque)
{
    struct thermal_worker *t = (struct thermal_worker *)opaque;
    const size_t nv12_bytes = ca_z2_thermal_nv12_bytes(THERMAL_WIDTH, THERMAL_HEIGHT);
    uint8_t *nv12 = (uint8_t *)malloc(nv12_bytes);
    uint8_t *scratch = (uint8_t *)malloc((size_t)CA_Z2_THERMAL_HEIGHT * THERMAL_WIDTH);
    for (int i = 0; i < THERMAL_BUFFERS; i++)
        t->buffers[i] = (uint8_t *)malloc(CA_Z2_THERMAL_FRAME_BYTES);
    bool missing = false, memory = nv12 && scratch;
    for (int i = 0; i < THERMAL_BUFFERS; i++) memory = memory && t->buffers[i];
    if (!memory) puts("thermal: out of memory; thermal video off");
    uint64_t sequence = 0;
    while (memory && !stopped) {
        if (thermal_open(t, &missing)) {
            for (unsigned i = 0; i < 50 && !stopped; i++) usleep(100000);
            continue;
        }
        pthread_mutex_lock(&t->lock);
        t->writing = 0;
        t->ready = t->encoding = -1;
        t->kept_us = 0;
        t->reader_done = t->reader_stop = false;
        pthread_mutex_unlock(&t->lock);
        pthread_t reader;
        if (pthread_create(&reader, NULL, thermal_read, t)) {
            thermal_close(t);
            break;
        }
        uint64_t report_at = mono_ms() + 5000;
        unsigned reported_encoded = t->encoded;
        for (;;) {
            pthread_mutex_lock(&t->lock);
            while (t->ready < 0 && !t->reader_done && !stopped) {
                struct timespec until;
                clock_gettime(CLOCK_MONOTONIC, &until);
                until.tv_sec += 1;
                pthread_cond_timedwait(&t->changed, &t->lock, &until);
            }
            if (t->ready < 0) {
                pthread_mutex_unlock(&t->lock);
                break;  /* the reader stopped, or the helper is stopping */
            }
            t->encoding = t->ready;
            t->ready = -1;
            const uint64_t pts = t->ready_us;
            pthread_mutex_unlock(&t->lock);
            const uint8_t *frame = t->buffers[t->encoding];
            thermal_encode(t, frame, pts, ++sequence, nv12, scratch);
            pthread_mutex_lock(&t->lock);
            t->encoding = -1;
            pthread_mutex_unlock(&t->lock);
            if (mono_ms() >= report_at) {
                pthread_mutex_lock(&t->lock);
                const unsigned received = t->received, kept = t->kept, skipped = t->skipped;
                pthread_mutex_unlock(&t->lock);
                printf("thermal: received=%u kept=%u skipped=%u encoded=%u failed=%u fps=%.1f\n",
                       received, kept, skipped, t->encoded, t->failed,
                       (t->encoded - reported_encoded) / 5.0);
                reported_encoded = t->encoded;
                report_at += 5000;
            }
            if (t->failures >= 100) {
                puts("thermal: 100 frames in a row failed; reopening the core");
                break;
            }
        }
        /* The reader ends at its next transfer (at most a second away). */
        pthread_mutex_lock(&t->lock);
        t->reader_stop = true;
        pthread_mutex_unlock(&t->lock);
        pthread_join(reader, NULL);
        thermal_close(t);
        t->failures = 0;
        for (unsigned i = 0; i < 20 && !stopped; i++) usleep(100000);
    }
    free(nv12);
    free(scratch);
    for (int i = 0; i < THERMAL_BUFFERS; i++) free(t->buffers[i]);
    return NULL;
}

/* The thermal encoder channel and its input pool. Any failure leaves thermal
 * video off and RGB unaffected. */
static bool thermal_channel(struct thermal_worker *t)
{
    AX_POOL_CONFIG_T pool = {};
    APC_STATIC_ASSERT(sizeof(pool) == sizeof(cfg_raw_pool), "pool descriptor ABI");
    memcpy(&pool, cfg_raw_pool, sizeof(pool));
    pool.BlkSize = (ca_z2_thermal_nv12_bytes(THERMAL_WIDTH, THERMAL_HEIGHT) + 4095U) & ~(AX_U64)4095U;
    pool.BlkCnt = THERMAL_BLOCKS;
    pool.CacheMode = POOL_CACHE_MODE_NONCACHE;
    t->pool = AX_FUNCTION(AX_POOL_CreatePool)(&pool);
    printf("thermal AX_POOL_CreatePool=%08x\n", (unsigned)t->pool);
    if (t->pool == AX_INVALID_POOLID) return false;
    AX_VENC_CHN_ATTR_S attr = {};
    attr.stVencAttr.enType = PT_H264;
    attr.stVencAttr.u32MaxPicWidth = attr.stVencAttr.u32PicWidthSrc = THERMAL_WIDTH;
    attr.stVencAttr.u32MaxPicHeight = attr.stVencAttr.u32PicHeightSrc = THERMAL_HEIGHT;
    attr.stVencAttr.u32CropWidth = THERMAL_WIDTH;
    attr.stVencAttr.u32CropHeight = THERMAL_HEIGHT;
    attr.stVencAttr.u32BufSize = 2 * THERMAL_WIDTH * THERMAL_HEIGHT;
    attr.stVencAttr.enProfile = VENC_H264_MAIN_PROFILE;
    attr.stVencAttr.enLevel = VENC_H264_LEVEL_4;
    attr.stVencAttr.enLinkMode = AX_NONLINK_MODE;
    attr.stVencAttr.u8InFifoDepth = 2;
    attr.stVencAttr.u8OutFifoDepth = 2;
    attr.stRcAttr.enRcMode = VENC_RC_MODE_H264CBR;
    attr.stRcAttr.s32FirstFrameStartQp = -1;
    attr.stRcAttr.stH264Cbr = (AX_VENC_H264_CBR_S){.u32Gop = THERMAL_FPS,
                                                   .u32StatTime = 1,
                                                   .u32SrcFrameRate = THERMAL_FPS,
                                                   .fr32DstFrameRate = THERMAL_FPS,
                                                   .u32BitRate = 1500,
                                                   .u32MaxQp = 51,
                                                   .u32MinQp = 20,
                                                   .u32MaxIQp = 51,
                                                   .u32MinIQp = 20,
                                                   .u32MaxIprop = 10,
                                                   .u32MinIprop = 1,
                                                   .s32IntraQpDelta = -2};
    if (call("AX_VENC_CreateChn", THERMAL_CHANNEL, (uintptr_t)&attr, 0, 0)) return false;
    enc_created[THERMAL_CHANNEL] = 1;
    AX_VENC_RECV_PIC_PARAM_S recv = {.s32RecvPicNum = -1};
    if (call("AX_VENC_StartRecvFrame", THERMAL_CHANNEL, (uintptr_t)&recv, 0, 0)) return false;
    enc_started[THERMAL_CHANNEL] = 1;
    return true;
}
#endif

static int sensor_orientation(void **sensor, bool inverted)
{
    unsigned mode = inverted ? APCAM_SENSOR_MIRROR_FLIP_INVERTED : APCAM_SENSOR_MIRROR_FLIP_UPRIGHT;
    int result = ((fn4)sensor[10])(0, mode, 0, 0);
    printf("sensor_mirror_flip(%u)=%08x mounting=%s\n", mode, result, inverted ? "inverted" : "upright");
    return result;
}
int main(int argc, char **argv) {
    if ((argc != 3 && argc != 4) || (argc == 4 && strcmp(argv[3], "--inverted"))) {
        fprintf(stderr, "usage: %s {fd:3 0 | output-prefix frame-count} [--inverted]\n", argv[0]);
        return 2;
    }
    bool inverted = argc == 4;
    bool framed = !strcmp(argv[1], "fd:3");
    unsigned limit = (unsigned)atoi(argv[2]);
    if (!limit && framed)
        limit = ~0U;
    else if (!limit || limit > 300)
        return 2;
    setbuf(stdout, NULL);
    signal(SIGINT, stop);
    signal(SIGTERM, stop);
    signal(SIGPIPE, SIG_IGN);
    int result = 1;
    unsigned frames[2] = {};
    size_t bytes[2] = {};
    FILE *out[2] = {NULL, NULL};
    char path[512];
    for (unsigned c = 0; c < 2; c++) {
        snprintf(path, sizeof(path), "%s.%s.h264", argv[1], c ? "4k" : "1080");
        out[c] = framed ? (c ? out[0] : fdopen(3, "wb")) : fopen(path, "wb");
        if (!out[c])
            return 2;
        if (framed)
            setbuf(out[c], NULL);
    }
    if (temp() >= APCAM_SOC_START_MAX_MC) {
        fprintf(stderr, "too hot or sensor unavailable\n");
        return 2;
    }
    if (exclusive_owner())
        return 2;
    const char *libs[] = {"libax_sys.so",
                          "libax_mipi.so",
                          "libax_proton.so",
                          "libax_3a.so",
                          "libax_interpreter_external.so",
                          "libsns_imx415.so",
                          "libax_venc.so"};
    for (unsigned i = 0; i < sizeof(libs) / sizeof(libs[0]); i++)
        if (!dlopen(libs[i], RTLD_LAZY | RTLD_GLOBAL)) {
            fprintf(stderr, "%s: %s\n", libs[i], dlerror());
            return 2;
        }

    {
    unsigned char floorplan[16384] __attribute__((aligned(8))) = {};
    memcpy(floorplan, cfg_common_pools, sizeof(cfg_common_pools));
    // Separate NV12 downscaled buffers prevent wasting scarce 4K blocks.
    uint32_t *small_pool = (uint32_t *)(floorplan + 128);
    small_pool[0] = 4096;
    small_pool[2] = 1920 * 1080 * 3 / 2;
    small_pool[4] = 6;
    unsigned char raw_pool[64] __attribute__((aligned(8)));
    memcpy(raw_pool, cfg_raw_pool, sizeof(raw_pool));
    uint32_t chn[21];
    memcpy(chn, cfg_chn, sizeof(chn));
    // Actual 2023 channel ABI is seven words, including an extra trailing word.
    chn[0] = 1;
    chn[5] = 3;
    chn[8] = 1920;
    chn[9] = 1080;
    chn[10] = 1920;
    chn[12] = 3;
    uint32_t pool_attr[7];
    memcpy(pool_attr, cfg_pool_attr, sizeof(pool_attr));
    uint32_t npumode = 3, bind[8] = {1, 0};
    CALL(AX_SYS_Init, 0, 0, 0, 0);
    CALL(AX_POOL_Exit, 0, 0, 0, 0);
    CALL(AX_VIN_Init, 0, 0, 0, 0);
    CALL(AX_MIPI_RX_Init, 0, 0, 0, 0);
    CALL(AX_NPU_SDK_EX_Init_with_attr, &npumode, 0, 0, 0);
    CALL(AX_POOL_SetConfig, floorplan, 0, 0, 0);
    CALL(AX_POOL_Init, 0, 0, 0, 0);
    // Runtime sensor table is 120 bytes. Reset at +4, bus setter at +44, as
    // recovered from sensor.Base.Reset; older SDK headers omit the reset slot.
    void **sensor = (void**)(sym("gSnsimx415Obj"));
    int r = ((fn4)sensor[11])(0, 0, 0, 0);
    printf("sensor_bus(0)=%08x\n", r);
    if (r)
        goto cleanup;
    r = ((fn4)sensor[1])(0, 0, 0, 0);
    printf("sensor_reset=%08x\n", r);
    if (r)
        goto cleanup;
    CALL(AX_VIN_Create, 0, 0, 0, 0);
    created = 1;
    CALL(AX_VIN_SetRunMode, 0, 0, 0, 0);
    CALL(AX_VIN_RegisterSensor, 0, sensor, 0, 0);
    CALL(AX_VIN_SetSnsAttr, 0, cfg_sns, 0, 0);
    CALL(AX_VIN_OpenSnsClk, 0, 0, 27000000, 0);
    CALL(AX_MIPI_RX_Reset, 0, 0, 0, 0);
    CALL(AX_MIPI_RX_SetAttr, 0, cfg_mipi, 0, 0);
    CALL(AX_VIN_SetDevAttr, 0, cfg_dev, 0, 0);
    CALL(AX_VIN_SetPipeAttr, 0, cfg_pipe, 0, 0);
    CALL(AX_VIN_SetChnAttr, 0, chn, 0, 0);
    CALL(AX_VIN_SetDevBindPipe, 0, bind, 0, 0);
    CALL(AX_ISP_Open, 0, 0, 0, 0);
    isp_open = 1;
    CALL(AX_ISP_ALG_AeRegisterSensor, 0, sensor, 0, 0);
    void *ae[] = {sym("AX_ISP_ALG_AeInit"), sym("AX_ISP_ALG_AeRun"), sym("AX_ISP_ALG_AeDeInit"),
                  sym("AX_ISP_ALG_AeCtrl")};
    void *awb[] = {sym("AX_ISP_ALG_AwbInit"), sym("AX_ISP_ALG_AwbRun"), sym("AX_ISP_ALG_AwbDeInit"),
                   NULL};
    CALL(AX_ISP_RegisterAeLibCallback, 0, ae, 0, 0);
    CALL(AX_ISP_RegisterAwbLibCallback, 0, awb, 0, 0);
    int pool = call("AX_POOL_CreatePool", (uintptr_t)raw_pool, 0, 0, 0);
    if (pool < 0)
        goto cleanup;
    pool_attr[5] = (uint32_t)pool;
    CALL(AX_VIN_SetPoolAttr, 0, pool_attr, 1, 0);
    CALL(AX_VIN_Start, 0, 0, 0, 0);
    vin_started = 1;
    CALL(AX_VIN_EnableDev, 0, 0, 0, 0);
    dev_enabled = 1;
    CALL(AX_VIN_StreamOn, 0, 0, 0, 0);
    stream_on = 1;
    // Rotate at the sensor so both VIN outputs and recordings agree.
    r = sensor_orientation(sensor, inverted);
    if (r)
        goto cleanup;
    if (pthread_create(&isp_thread, NULL, isp_run, NULL))
        goto cleanup;
    thread_started = 1;

#if APCAM_HAVE_PHOTO
    /* The video and JPEG encoders both, for photos; failing that, video alone. */
    AX_VENC_MOD_ATTR_S mod = {.enVencType = VENC_MULTI_ENCODER};
    const bool jpeg_encoder = framed && !call("AX_VENC_Init", (uintptr_t)&mod, 0, 0, 0);
    if (!jpeg_encoder) {
        if (framed) puts("photo: no JPEG encoder; video only");
        mod.enVencType = VENC_VIDEO_ENCODER;
        CALL(AX_VENC_Init, &mod, 0, 0, 0);
    }
#else
    AX_VENC_MOD_ATTR_S mod = {.enVencType = VENC_VIDEO_ENCODER};
    CALL(AX_VENC_Init, &mod, 0, 0, 0);
#endif
    for (unsigned c = 0; c < 2; c++) {
        unsigned w = c ? 3840 : 1920, h = c ? 2160 : 1080;
        AX_VENC_CHN_ATTR_S attr = {};
        attr.stVencAttr.enType = PT_H264;
        attr.stVencAttr.u32MaxPicWidth = w;
        attr.stVencAttr.u32MaxPicHeight = h;
        attr.stVencAttr.u32PicWidthSrc = w;
        attr.stVencAttr.u32PicHeightSrc = h;
        attr.stVencAttr.u32CropWidth = w;
        attr.stVencAttr.u32CropHeight = h;
        attr.stVencAttr.u32BufSize = 2 * w * h;
        attr.stVencAttr.enProfile = VENC_H264_MAIN_PROFILE;
        attr.stVencAttr.enLevel = VENC_H264_LEVEL_5_2;
        attr.stVencAttr.enLinkMode = AX_NONLINK_MODE;
        attr.stVencAttr.u8InFifoDepth = 2;
        attr.stVencAttr.u8OutFifoDepth = 2;
        attr.stRcAttr.enRcMode = VENC_RC_MODE_H264CBR;
        attr.stRcAttr.s32FirstFrameStartQp = -1;
        /* One IDR a second on both streams; the 4K encoder is given only the
         * frames it encodes (see uhd_keep). */
        const AX_U32 fps = c ? APCAM_RECORDING_4K_FRAME_RATE : APCAM_FRAME_RATE;
        attr.stRcAttr.stH264Cbr = (AX_VENC_H264_CBR_S){.u32Gop = fps,
                                                       .u32StatTime = 1,
                                                       .u32SrcFrameRate = fps,
                                                       .fr32DstFrameRate = fps,
                                                       .u32BitRate = (AX_U32)(c ? APCAM_RECORDING_4K_BITRATE_KBPS : 4000),
                                                       .u32MaxQp = 51,
                                                       .u32MinQp = 20,
                                                       .u32MaxIQp = 51,
                                                       .u32MinIQp = 20,
                                                       .u32MaxIprop = 10,
                                                       .u32MinIprop = 1,
                                                       .s32IntraQpDelta = -2};
        CALL(AX_VENC_CreateChn, c, &attr, 0, 0);
        enc_created[c] = 1;
        AX_VENC_RECV_PIC_PARAM_S recv = {.s32RecvPicNum = -1};
        CALL(AX_VENC_StartRecvFrame, c, &recv, 0, 0);
        enc_started[c] = 1;
    }
    if (framed) {
        struct ca_z1_native_header hello={CA_Z1_NATIVE_OVERLAY_MAGIC,0,CA_Z1_NATIVE_OVERLAY_READY,0,0};
        if (fwrite(&hello,1,sizeof(hello),out[0])!=sizeof(hello)) goto cleanup;
    }
#if APCAM_HAVE_PHOTO
    /* Without one, photos of that lens are refused; video carries on. */
    if (jpeg_encoder && photo_channel(PHOTO_CHANNEL, 3840, 2160)) photo_lenses |= CA_Z1_PHOTO_COLOR;
#endif
#ifdef CA_Z2_THERMAL_VIDEO
    bool thermal_encoder = false;
    if (framed) {
        thermal.out = out[0];
        thermal.inverted = inverted;
        thermal.fd = -1;
        pthread_mutex_init(&thermal.lock, NULL);
        pthread_condattr_t monotonic;
        pthread_condattr_init(&monotonic);
        pthread_condattr_setclock(&monotonic, CLOCK_MONOTONIC);  /* see ax_wait */
        pthread_cond_init(&thermal.changed, &monotonic);
        pthread_condattr_destroy(&monotonic);
        thermal_encoder = thermal_channel(&thermal);
        if (!thermal_encoder)
            puts("thermal: encoder unavailable; thermal video off");
#if APCAM_HAVE_PHOTO
        else if (jpeg_encoder && photo_channel(PHOTO_THERMAL_CHANNEL, THERMAL_WIDTH, THERMAL_HEIGHT))
            photo_lenses |= CA_Z1_PHOTO_THERMAL;
#endif
    }
#endif
#if APCAM_HAVE_PHOTO
    /* Before any frame, as the receiver expects of the hello too. */
    if (framed) {
        photo_out = out[0];
        struct ca_z1_native_header photos = {CA_Z1_NATIVE_PHOTO_MAGIC, 0, CA_Z1_NATIVE_PHOTO_READY,
                                             photo_lenses, 0};
        if (fwrite(&photos, 1, sizeof(photos), out[0]) != sizeof(photos)) goto cleanup;
        printf("photo: lenses=%u quality=%u\n", photo_lenses, PHOTO_QUALITY);
    }
#endif
#if APCAM_HAVE_ZOOM
    /* Also before any frame: the zoom this helper can give the live stream. */
    if (framed) {
        const unsigned zoom = zoom_open() ? ZOOM_MAX_TENTHS : 0U;
        struct ca_z1_native_header zooms = {CA_Z1_NATIVE_ZOOM_MAGIC, 0, CA_Z1_NATIVE_ZOOM_READY, zoom, 0};
        if (fwrite(&zooms, 1, sizeof(zooms), out[0]) != sizeof(zooms)) goto cleanup;
        if (zoom) printf("zoom: up to %u.%ux on the live stream\n", zoom / 10U, zoom % 10U);
    }
#endif
#ifdef CA_Z2_THERMAL_VIDEO
    if (thermal_encoder && !pthread_create(&thermal_thread, NULL, thermal_run, &thermal))
        thermal_started = true;
#endif
    if (framed && !pthread_create(&exposure_thread,NULL,exposure_poll,out[0])) exposure_started=true;
    struct encoder_worker workers[2] = {};
    pthread_t encoders[2];
    unsigned started = 0;
    for (unsigned c = 0; c < 2; c++) {
        workers[c] =
            (struct encoder_worker){.channel = c, .limit = limit, .out = out[c], .framed = framed};
        if (pthread_create(&encoders[c], NULL, encode, &workers[c])) {
            stopped = true;
            break;
        }
        started++;
    }
    for (unsigned c = 0; c < started; c++)
        pthread_join(encoders[c], NULL);
    for (unsigned c = 0; c < 2; c++) {
        frames[c] = workers[c].frames;
        bytes[c] = workers[c].bytes;
    }
    result = started == 2 && !workers[0].failed && !workers[1].failed &&
                     ((frames[0] == limit && frames[1] == limit) || (framed && stopped))
                 ? 0
                 : 1;

    }
cleanup:
    stopped = 1;
    if (exposure_started) pthread_join(exposure_thread,NULL);
#if APCAM_HAVE_ZOOM
    zoom_close();
#endif
#ifdef CA_Z2_THERMAL_VIDEO
    if (thermal_started) pthread_join(thermal_thread, NULL);
#endif
    for (unsigned c = 0; c < ENCODER_CHANNELS; c++) {
        if (enc_started[c])
            call("AX_VENC_StopRecvFrame", c, 0, 0, 0);
        if (enc_created[c])
            call("AX_VENC_DestroyChn", c, 0, 0, 0);
    }
    if (stream_on)
        call("AX_VIN_StreamOff", 0, 0, 0, 0);
    if (dev_enabled)
        call("AX_VIN_DisableDev", 0, 0, 0, 0);
    if (vin_started)
        call("AX_VIN_Stop", 0, 0, 0, 0);
    if (thread_started)
        pthread_join(isp_thread, NULL);
    if (isp_open) {
        call("AX_ISP_UnRegisterAeLibCallback", 0, 0, 0, 0);
        call("AX_ISP_UnRegisterAwbLibCallback", 0, 0, 0, 0);
        call("AX_ISP_ALG_AeUnRegisterSensor", 0, 0, 0, 0);
        call("AX_ISP_Close", 0, 0, 0, 0);
    }
    if (created) {
        call("AX_VIN_UnRegisterSensor", 0, 0, 0, 0);
        call("AX_VIN_CloseSnsClk", 0, 0, 0, 0);
        call("AX_VIN_Destory", 0, 0, 0, 0);
    }
    call("AX_VIN_Deinit", 0, 0, 0, 0);
    call("AX_MIPI_RX_DeInit", 0, 0, 0, 0);
    call("AX_POOL_Exit", 0, 0, 0, 0);
    for (unsigned c = 0; c < (framed ? 1U : 2U); c++)
        if (out[c] && fclose(out[c]))
            result = 1;
    printf("RESULT frames=%u,%u bytes=%zu,%zu result=%d temp=%d\n", frames[0], frames[1], bytes[0],
           bytes[1], result, temp());
    return result;
}
