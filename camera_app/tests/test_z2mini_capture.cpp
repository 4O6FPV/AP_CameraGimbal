/* Exercise the native helper without AX hardware: waits that a clock change
 * ends early, the cached tracking read, the Z2-Mini thermal encoder, and the
 * 4K stream at half the sensor's frame rate. */
static char test_soc_path[64] = "/nonexistent";
#define CA_Z1_SOC_TEMPERATURE_PATH test_soc_path
static char test_ae_log[128], test_ae_state[128];
#define Z2_AE_LOG_PATH test_ae_log
#define Z2_AE_STATE_PATH test_ae_state
#define main capture_main
#define dlsym test_dlsym
#include "../src/backends/z1mini/ax_capture.cpp"
#undef dlsym
#undef main
#include <assert.h>
#include <algorithm>
#include <string>
#include <vector>

#define QUEUE_EMPTY ((int)0x80070222U)    /* AX_VENC_GetStream after a clock change */
#define VIN_TIMEOUT ((int)0x80110127U)
#define NOT_PERMITTED ((int)0x80070215U)

/* Results for the next calls of a mocked function, then success. */
static std::vector<int> stream_results, send_results;
static unsigned send_calls, stream_calls, release_stream_calls;
static unsigned pool_gets, pool_releases, pool_outstanding;
static AX_VIDEO_FRAME_INFO_S sent;
static uint8_t pool_memory[THERMAL_WIDTH * THERMAL_HEIGHT * 3 / 2];
static uint8_t encoded[] = {0, 0, 0, 1, 0x67, 0x42, 0, 0, 0, 1, 0x65, 0x88, 0x84};
/* What the JPEG channels give: a JPEG, with padding after its EOI. */
static uint8_t jpeg[] = {0xff, 0xd8, 0xff, 0xe0, 0, 16, 'J', 'F', 'I', 'F', 0, 1, 1, 0, 0, 1, 0, 1, 0, 0,
                         0xff, 0xd9, 0, 0};
#define JPEG_LENGTH (sizeof(jpeg) - 2U)
static bool jpeg_bad;
static bool pool_empty;

static int next_result(std::vector<int> &results)
{
    if (results.empty()) return 0;
    const int result = results.front();
    results.erase(results.begin());
    return result;
}
/* Encoder input per channel: 0 live 1080p, 1 4K, 2 thermal, 3 and 4 JPEG. */
static unsigned channel_sends[ENCODER_CHANNELS], channel_releases[ENCODER_CHANNELS];
static std::vector<uint64_t> channel_pts[ENCODER_CHANNELS];
static int send_frame(uintptr_t channel, uintptr_t frame, uintptr_t timeout, uintptr_t unused)
{
    (void)unused;
    assert(channel < ENCODER_CHANNELS && timeout == 1000);
    send_calls++;
    memcpy(&sent, reinterpret_cast<const void *>(frame), sizeof(sent));
    channel_sends[channel]++;
    channel_pts[channel].push_back(sent.stVFrame.u64PTS);
    return next_result(send_results);
}
static int get_stream(uintptr_t channel, uintptr_t output, uintptr_t timeout, uintptr_t unused)
{
    (void)unused;
    assert(channel < ENCODER_CHANNELS && timeout == 1000);
    stream_calls++;
    const int result = next_result(stream_results);
    if (result) return result;
    auto *stream = reinterpret_cast<AX_VENC_STREAM_S *>(output);
    const bool photo = channel >= PHOTO_CHANNEL;
    stream->stPack.pu8Addr = photo && !jpeg_bad ? jpeg : encoded;
    stream->stPack.u32Len = photo && !jpeg_bad ? sizeof(jpeg) : sizeof(encoded);
    stream->stPack.u64PTS = channel_pts[channel].empty() ? 0 : channel_pts[channel].back();
    return 0;
}
static int release_stream(uintptr_t channel, uintptr_t, uintptr_t, uintptr_t)
{
    assert(channel < ENCODER_CHANNELS);
    release_stream_calls++;
    channel_releases[channel]++;
    return 0;
}
/* The sensor: VIN channel 0 is 4K, 1 is 1080p, both at APCAM_FRAME_RATE.
 * Frame numbers listed in vin_dropped never arrive. */
static unsigned vin_frame[2], vin_gets[2], vin_releases[2];
static std::vector<unsigned> vin_dropped;
static uint64_t vin_pts(unsigned frame) { return 5000000 + frame * 1000000ULL / APCAM_FRAME_RATE; }
static int get_yuv_frame(uintptr_t pipe, uintptr_t channel, uintptr_t output, uintptr_t timeout)
{
    assert(pipe == 0 && channel <= 1 && timeout == 1000);
    while (std::find(vin_dropped.begin(), vin_dropped.end(), vin_frame[channel]) != vin_dropped.end())
        vin_frame[channel]++;
    AX_VIDEO_FRAME_S &v = reinterpret_cast<AX_IMG_INFO_T *>(output)->tFrameInfo.stVFrame;
    v.u32Width = channel ? 1920 : 3840;
    v.u32Height = channel ? 1080 : 2160;
    v.u32PicStride[0] = v.u32Width;
    v.enImgFormat = AX_YUV420_SEMIPLANAR;
    v.u64PTS = vin_pts(vin_frame[channel]++);
    vin_gets[channel]++;
    return 0;
}
static int release_yuv_frame(uintptr_t pipe, uintptr_t channel, uintptr_t, uintptr_t)
{
    assert(pipe == 0 && channel <= 1);
    vin_releases[channel]++;
    return 0;
}
/* Like the SDK's pool: THERMAL_BLOCKS blocks, each out until released. */
static AX_BLK pool_get(AX_POOL pool, AX_U64 size, const AX_S8 *partition)
{
    assert(pool == 3 && size == sizeof(pool_memory) && !partition);
    pool_gets++;
    if (pool_empty || pool_outstanding == THERMAL_BLOCKS) return AX_INVALID_BLOCKID;
    pool_outstanding++;
    return 7;
}
static AX_VOID *pool_address(AX_BLK block) { assert(block == 7); return pool_memory; }
static AX_U64 pool_physical(AX_BLK block) { assert(block == 7); return 0x1234560000ULL; }
static AX_S32 pool_release(AX_BLK block)
{
    assert(block == 7 && pool_outstanding);
    pool_outstanding--;
    pool_releases++;
    return 0;
}

/* The cached luma read */
static uint8_t luma_frame[1920 * 1080];
static unsigned cached_maps, invalidations, uncached_maps, unmaps;
static void *map_cached(AX_U64 address, AX_U32 size)
{
    assert(address == 0x2000000ULL && size == sizeof(luma_frame));
    cached_maps++;
    return luma_frame;
}
static AX_S32 invalidate(AX_U64 address, AX_VOID *pixels, AX_U32 size)
{
    assert(address == 0x2000000ULL && pixels == luma_frame && size == sizeof(luma_frame));
    invalidations++;
    return 0;
}
static void *map_uncached(AX_U64, AX_U32) { uncached_maps++; return luma_frame; }
static AX_S32 unmap(void *pixels, AX_U32 size)
{
    assert(pixels == luma_frame && size == sizeof(luma_frame));
    unmaps++;
    return 0;
}

/* JPEG channel set-up; the quality calls can be missing from the library. */
static AX_VENC_CHN_ATTR_S created_attr;
static unsigned jpeg_quality, started_channels;
static bool quality_calls = true;
static int create_channel(uintptr_t channel, uintptr_t attr, uintptr_t, uintptr_t)
{
    assert(channel == PHOTO_CHANNEL || channel == PHOTO_THERMAL_CHANNEL);
    memcpy(&created_attr, reinterpret_cast<const void *>(attr), sizeof(created_attr));
    return 0;
}
static int get_jpeg(uintptr_t channel, uintptr_t param, uintptr_t, uintptr_t)
{
    assert(channel == PHOTO_CHANNEL);
    reinterpret_cast<AX_VENC_JPEG_PARAM_S *>(param)->u32Qfactor = 50;
    return 0;
}
static int set_jpeg(uintptr_t channel, uintptr_t param, uintptr_t, uintptr_t)
{
    assert(channel == PHOTO_CHANNEL);
    jpeg_quality = reinterpret_cast<const AX_VENC_JPEG_PARAM_S *>(param)->u32Qfactor;
    return 0;
}
static int start_receiving(uintptr_t channel, uintptr_t recv, uintptr_t, uintptr_t)
{
    assert(reinterpret_cast<const AX_VENC_RECV_PIC_PARAM_S *>(recv)->s32RecvPicNum == -1);
    started_channels |= 1U << channel;
    return 0;
}

/* The camera's AE library: GetAeParam writes camera_ae, whatever its size;
 * SetAeParam reads as many bytes, and keeps them if ae_set_keeps. */
static std::vector<uint8_t> camera_ae, camera_ae_set;
static unsigned ae_gets, ae_sets;
static int ae_get_result, ae_set_result;
static bool ae_unstable, ae_set_keeps = true, ae_no_set;
static uint8_t camera_status[112];
static int get_ae_param(AX_U8 pipe, void *block)
{
    assert(pipe == 0);
    ae_gets++;
    if (ae_get_result) return ae_get_result;
    memcpy(block, camera_ae.data(), camera_ae.size());
    if (ae_unstable) static_cast<uint8_t *>(block)[100] = (uint8_t)ae_gets;
    return 0;
}
static int set_ae_param(AX_U8 pipe, void *block)
{
    assert(pipe == 0);
    ae_sets++;
    const uint8_t *bytes = static_cast<const uint8_t *>(block);
    camera_ae_set.assign(bytes, bytes + camera_ae.size());
    if (ae_set_result) return ae_set_result;
    if (ae_set_keeps) camera_ae = camera_ae_set;
    return 0;
}
static int get_ae_status(AX_U8 pipe, void *block)
{
    assert(pipe == 0);
    memcpy(block, camera_status, sizeof(camera_status));
    return 0;
}
static int get_isp_version(AX_U8 pipe, void *block)
{
    assert(pipe == 0);
    uint8_t version[12 + 32 + 64] = {1, 0, 0, 0, 23, 0, 0, 0, 4, 0, 0, 0};
    memcpy(version + 12, "Mar 31 2025 18:51:53", 20);
    memcpy(version + 44, "AX620_ISP_V1.23.4", 17);
    memcpy(block, version, sizeof(version));
    return 0;
}

void *test_dlsym(void *handle, const char *name) noexcept
{
    (void)handle;
    if (!quality_calls && strstr(name, "JpegParam")) return NULL;
    static const struct { const char *name; void *function; } functions[] = {
        {"AX_VENC_CreateChn", reinterpret_cast<void *>(create_channel)},
        {"AX_VENC_GetJpegParam", reinterpret_cast<void *>(get_jpeg)},
        {"AX_VENC_SetJpegParam", reinterpret_cast<void *>(set_jpeg)},
        {"AX_VENC_StartRecvFrame", reinterpret_cast<void *>(start_receiving)},
        {"AX_VENC_SendFrame", reinterpret_cast<void *>(send_frame)},
        {"AX_VENC_GetStream", reinterpret_cast<void *>(get_stream)},
        {"AX_VENC_ReleaseStream", reinterpret_cast<void *>(release_stream)},
        {"AX_VIN_GetYuvFrame", reinterpret_cast<void *>(get_yuv_frame)},
        {"AX_VIN_ReleaseYuvFrame", reinterpret_cast<void *>(release_yuv_frame)},
        {"AX_POOL_GetBlock", reinterpret_cast<void *>(pool_get)},
        {"AX_POOL_GetBlockVirAddr", reinterpret_cast<void *>(pool_address)},
        {"AX_POOL_Handle2PhysAddr", reinterpret_cast<void *>(pool_physical)},
        {"AX_POOL_ReleaseBlock", reinterpret_cast<void *>(pool_release)},
        {"AX_SYS_MmapCache", reinterpret_cast<void *>(map_cached)},
        {"AX_SYS_MinvalidateCache", reinterpret_cast<void *>(invalidate)},
        {"AX_SYS_Mmap", reinterpret_cast<void *>(map_uncached)},
        {"AX_SYS_Munmap", reinterpret_cast<void *>(unmap)},
        {"AX_ISP_IQ_GetAeParam", reinterpret_cast<void *>(get_ae_param)},
        {"AX_ISP_IQ_SetAeParam", reinterpret_cast<void *>(set_ae_param)},
        {"AX_ISP_IQ_GetAeStatus", reinterpret_cast<void *>(get_ae_status)},
        {"AX_ISP_GetVersion", reinterpret_cast<void *>(get_isp_version)},
    };
    if (ae_no_set && !strcmp(name, "AX_ISP_IQ_SetAeParam")) return NULL;
    for (const auto &f : functions)
        if (!strcmp(name, f.name)) return f.function;
    return NULL;
}

static void test_wait_again()
{
    std::vector<int> results{QUEUE_EMPTY, VIN_TIMEOUT};
    unsigned attempts = 0;
    assert(ax_wait("test", 0, [&] { attempts++; return next_result(results); }) == 0);
    assert(attempts == 3);
    /* Any other error is returned at once. */
    attempts = 0;
    results = {NOT_PERMITTED, 0};
    assert(ax_wait("test", 0, [&] { attempts++; return next_result(results); }) == NOT_PERMITTED);
    assert(attempts == 1);
    /* A wait that keeps failing gives up on the monotonic clock. */
    const uint64_t start = mono_ms();
    attempts = 0;
    assert(ax_wait("test", 0, [&] { attempts++; return QUEUE_EMPTY; }) == QUEUE_EMPTY);
    assert(mono_ms() - start >= AX_WAIT_MS && attempts > 1);
    assert(ax_wait_again(QUEUE_EMPTY) && ax_wait_again(VIN_TIMEOUT) && !ax_wait_again(0) &&
           !ax_wait_again(NOT_PERMITTED));
}

static void test_luma()
{
    for (unsigned y = 0; y < 1080; y++)
        for (unsigned x = 0; x < 1920; x++) luma_frame[y * 1920 + x] = (uint8_t)(x / 6 + y / 6);
    AX_VIDEO_FRAME_S frame = {};
    frame.u32Width = 1920;
    frame.u32Height = 1080;
    frame.u32PicStride[0] = frame.u32PicStride[1] = 1920;
    frame.enCompressMode = AX_COMPRESS_MODE_NONE;
    frame.u64PhyAddr[0] = 0x2000000ULL;
    FILE *out = tmpfile();
    publish_tracking_luma(&frame, out);
    assert(cached_maps == 1 && invalidations == 1 && uncached_maps == 0 && unmaps == 1);
    struct ca_z1_native_header header;
    uint8_t luma[320 * 180];
    rewind(out);
    assert(fread(&header, 1, sizeof(header), out) == sizeof(header));
    assert(header.magic == CA_Z1_NATIVE_LUMA_MAGIC && header.size == sizeof(luma));
    assert(fread(luma, 1, sizeof(luma), out) == sizeof(luma));
    for (unsigned y = 0; y < 180; y++)
        for (unsigned x = 0; x < 320; x++) assert(luma[y * 320 + x] == (uint8_t)(x + y));
    fclose(out);
}

/* A synthetic core frame: picture value v(x, y) = x, status row valid. */
static void make_frame(uint8_t *frame)
{
    memset(frame, 0, CA_Z2_THERMAL_FRAME_BYTES);
    for (unsigned y = 0; y < CA_Z2_THERMAL_HEIGHT; y++)
        for (unsigned x = 0; x < CA_Z2_THERMAL_WIDTH; x++) {
            uint8_t *raw = frame + y * CA_Z2_THERMAL_ROW_BYTES + 2 * x;
            raw[0] = (uint8_t)(8000 + x);
            raw[1] = (uint8_t)((8000 + x) >> 8);
            uint8_t *picture = frame + y * CA_Z2_THERMAL_ROW_BYTES + CA_Z2_THERMAL_WIDTH * 2 + 2 * x;
            picture[0] = 128;
            picture[1] = (uint8_t)x;
        }
    uint8_t *status = frame + CA_Z2_THERMAL_HEIGHT * CA_Z2_THERMAL_ROW_BYTES;
    status[0] = 0xaa;
    status[1] = 0x55;
    status[2 * CA_Z2_THERMAL_STATUS_CENTRE] = 42;
}

static void test_frames_and_pictures()
{
    static uint8_t frame[CA_Z2_THERMAL_FRAME_BYTES];
    make_frame(frame);
    assert(ca_z2_thermal_frame_valid(frame, sizeof(frame)));
    assert(!ca_z2_thermal_frame_valid(frame, sizeof(frame) - 512));
    assert(ca_z2_thermal_status_word(frame, CA_Z2_THERMAL_STATUS_CENTRE) == 42);
    assert(ca_z2_thermal_raw(frame, 10, 5) == 8010 && ca_z2_thermal_pixel(frame, 10, 5) == 10);
    frame[CA_Z2_THERMAL_HEIGHT * CA_Z2_THERMAL_ROW_BYTES] = 0;
    assert(!ca_z2_thermal_frame_valid(frame, sizeof(frame)));
    make_frame(frame);
    std::vector<uint8_t> nv12(ca_z2_thermal_nv12_bytes(640, 480)), scratch(192 * 640);
    for (int rotate = 0; rotate < 2; rotate++) {
        ca_z2_thermal_nv12(frame, rotate, 640, 480, nv12.data(), scratch.data());
        /* Limited range, grey, and a horizontal ramp that turns with the mount. */
        for (unsigned y = 0; y < 480; y += 37) {
            const uint8_t *row = nv12.data() + y * 640;
            for (unsigned x = 1; x < 640; x++)
                assert(rotate ? row[x] <= row[x - 1] : row[x] >= row[x - 1]);
            assert(row[rotate ? 639 : 0] == 16 && row[rotate ? 0 : 639] == 235);
        }
        for (size_t i = 640 * 480; i < nv12.size(); i++) assert(nv12[i] == 128);
    }
}

static void test_thermal_encode()
{
    static uint8_t frame[CA_Z2_THERMAL_FRAME_BYTES];
    make_frame(frame);
    std::vector<uint8_t> nv12(ca_z2_thermal_nv12_bytes(THERMAL_WIDTH, THERMAL_HEIGHT));
    std::vector<uint8_t> scratch(CA_Z2_THERMAL_HEIGHT * THERMAL_WIDTH);
    struct thermal_worker t = {};
    t.out = tmpfile();
    t.pool = 3;
    t.fd = -1;
    /* A clock change while waiting for the stream: the frame still goes out. */
    stream_results = {QUEUE_EMPTY};
    assert(thermal_encode(&t, frame, 123456, 1, nv12.data(), scratch.data()));
    assert(send_calls == 1 && stream_calls == 2 && release_stream_calls == 1);
    /* The encoder holds its own reference: the sender returns its block. */
    assert(pool_gets == 1 && pool_releases == 1);
    const AX_VIDEO_FRAME_S &v = sent.stVFrame;
    assert(v.u32Width == THERMAL_WIDTH && v.u32Height == THERMAL_HEIGHT);
    assert(v.enImgFormat == AX_YUV420_SEMIPLANAR && v.enCompressMode == AX_COMPRESS_MODE_NONE);
    assert(v.u32PicStride[0] == THERMAL_WIDTH && v.u32PicStride[1] == THERMAL_WIDTH);
    assert(v.u64PhyAddr[0] == 0x1234560000ULL);
    assert(v.u64PhyAddr[1] == 0x1234560000ULL + THERMAL_WIDTH * THERMAL_HEIGHT);
    assert(v.u32BlkId[0] == 7 && v.u32BlkId[1] == 0 && v.u64PTS == 123456 && v.u64SeqNum == 1);
    assert(v.u32FrameSize == sizeof(pool_memory));
    assert(!memcmp(pool_memory, nv12.data(), nv12.size()));
    rewind(t.out);
    struct ca_z1_native_header header;
    uint8_t data[sizeof(encoded)];
    assert(fread(&header, 1, sizeof(header), t.out) == sizeof(header));
    assert(header.magic == CA_Z1_NATIVE_MAGIC && header.size == sizeof(encoded));
    assert(header.stream == 2 && header.key == 1 && header.pts == 123456);
    assert(fread(data, 1, sizeof(data), t.out) == sizeof(data) && !memcmp(data, encoded, sizeof(data)));
    assert(t.encoded == 1 && t.failures == 0);

    /* A refused frame returns its block and is not fatal. */
    send_results = {NOT_PERMITTED};
    assert(!thermal_encode(&t, frame, 123500, 2, nv12.data(), scratch.data()));
    assert(pool_releases == 2 && t.failures == 1 && t.failed == 1 && !stopped);
    /* No free block: skipped, nothing sent. */
    pool_empty = true;
    const unsigned sends = send_calls;
    assert(!thermal_encode(&t, frame, 123600, 3, nv12.data(), scratch.data()));
    assert(send_calls == sends && pool_releases == 2 && t.failures == 2 && t.failed == 2 && !stopped);
    pool_empty = false;
    assert(thermal_encode(&t, frame, 123700, 4, nv12.data(), scratch.data()));
    assert(pool_releases == 3 && t.failures == 0 && t.failed == 2 && t.encoded == 2 && !stopped);
    /* A steady stream never runs the pool dry: every frame's block comes back. */
    for (unsigned i = 0; i < 3 * THERMAL_BLOCKS; i++)
        assert(thermal_encode(&t, frame, 124000 + i, 5 + i, nv12.data(), scratch.data()));
    assert(pool_outstanding == 0 && t.encoded == 2 + 3 * THERMAL_BLOCKS && t.failures == 0);
    fclose(t.out);
}

/* Kept frames per second for a core at rate_hz, read with up to jitter_us of
 * timing noise, and the shortest and longest spacing between them. */
static unsigned kept_per_second(double rate_hz, unsigned jitter_us, uint64_t *shortest, uint64_t *longest)
{
    uint64_t kept_us = 0, last = 0;
    unsigned kept = 0;
    *shortest = UINT64_MAX;
    *longest = 0;
    for (unsigned i = 0; i < 10 * rate_hz; i++) {
        const uint64_t now = 1000000 + (uint64_t)(i * 1e6 / rate_hz) + (i % 3) * jitter_us / 2;
        if (!thermal_keep(&kept_us, now)) continue;
        if (kept++) {
            *shortest = now - last < *shortest ? now - last : *shortest;
            *longest = now - last > *longest ? now - last : *longest;
        }
        last = now;
    }
    return (kept + 5) / 10;
}

static void test_thermal_spacing()
{
    uint64_t shortest, longest;
    /* The Z2-Mini's 50 Hz core: every second frame, 40 ms apart, also with read jitter. */
    for (unsigned jitter : {0U, 4000U}) {
        assert(kept_per_second(50, jitter, &shortest, &longest) == 25);
        assert(shortest >= 36000 && longest <= 44000);
    }
    /* Slower cores keep every frame; a 60 Hz one is halved. */
    assert(kept_per_second(25, 0, &shortest, &longest) == 25);
    assert(kept_per_second(30, 2000, &shortest, &longest) == 30);
    assert(kept_per_second(60, 0, &shortest, &longest) == 30);
}

/* The 4K stream keeps every second sensor frame. */
static void test_uhd_spacing()
{
    static_assert(APCAM_FRAME_RATE == 30 && APCAM_RECORDING_4K_FRAME_RATE == 15 && UHD_DIVISOR == 2 &&
                      UHD_MIN_SPACING_US == 50000 && APCAM_RECORDING_4K_BITRATE_KBPS == 12000,
                  "Z2-Mini 4K: 15 fps at 12 Mbit/s");
    bool have = false;
    uint64_t kept = 0;
    std::vector<uint64_t> times;
    for (unsigned i = 0; i < 3 * APCAM_FRAME_RATE; i++)
        if (uhd_keep(&have, &kept, vin_pts(i))) times.push_back(vin_pts(i));
    assert(times.size() == 3 * APCAM_RECORDING_4K_FRAME_RATE && times[0] == vin_pts(0));
    for (size_t i = 1; i < times.size(); i++)
        assert(times[i] - times[i - 1] >= 66666 && times[i] - times[i - 1] <= 66667);
    /* The first frame is kept whatever its time, then every second one. */
    have = false;
    assert(uhd_keep(&have, &kept, 0) && !uhd_keep(&have, &kept, 33333) && uhd_keep(&have, &kept, 66667));
    /* After a frame the sensor dropped, the next one; a clock that goes back
     * keeps the frame rather than stalling the stream. */
    assert(uhd_keep(&have, &kept, 166667) && !uhd_keep(&have, &kept, 200000));
    assert(uhd_keep(&have, &kept, 10) && !uhd_keep(&have, &kept, 33343));
}

/* The encoder loop: live 1080p gets every frame; 4K every second one, and every
 * frame goes back to the VIN. */
static void test_uhd_encode()
{
    char path[] = "/tmp/z2mini-soc-XXXXXX";
    const int fd = mkstemp(path);
    assert(fd >= 0 && write(fd, "40000\n", 6) == 6 && close(fd) == 0);
    snprintf(test_soc_path, sizeof(test_soc_path), "%s", path);
    for (unsigned c = 0; c < 2; c++) {
        const unsigned vin = c ? 0 : 1, sends = channel_sends[c];
        channel_pts[c].clear();
        /* The sensor drops frame 12, which the 4K stream would have kept. */
        vin_dropped = {12};
        struct encoder_worker worker = {};
        worker.channel = c;
        worker.limit = 20;
        worker.out = tmpfile();
        worker.framed = false;
        assert(worker.out);
        encode(&worker);
        assert(!worker.failed && !stopped && worker.frames == 20);
        assert(channel_sends[c] - sends == 20 && channel_pts[c].size() == 20);
        assert(vin_releases[vin] == vin_gets[vin] && worker.skipped == vin_gets[vin] - 20);
        /* 1080p: frames 0 to 20 but 12. 4K: 0, 2, ... 10, 13, 15, ... 39. */
        assert(vin_gets[vin] == (c ? 39U : 20U) && worker.skipped == (c ? 19U : 0U));
        unsigned gaps = 0;
        for (size_t i = 1; i < channel_pts[c].size(); i++) {
            const uint64_t gap = channel_pts[c][i] - channel_pts[c][i - 1];
            if (c ? gap >= 66666 && gap <= 66667 : gap >= 33333 && gap <= 33334) continue;
            assert(gap == (c ? 100000U : 66667U));
            gaps++;
        }
        assert(gaps == 1);
        assert(ftell(worker.out) == (long)(20 * sizeof(encoded)));
        fclose(worker.out);
    }
    vin_dropped.clear();
    unlink(path);
}

/* Photos: helpers to read what the helper sent. */
struct sent_message {
    struct ca_z1_native_header header;
    std::vector<uint8_t> data;
};
static std::vector<sent_message> read_messages(FILE *file)
{
    std::vector<sent_message> messages;
    fflush(file);
    rewind(file);
    sent_message m;
    while (fread(&m.header, 1, sizeof(m.header), file) == sizeof(m.header)) {
        m.data.resize(m.header.size);
        assert(!m.header.size || fread(m.data.data(), 1, m.header.size, file) == m.header.size);
        messages.push_back(m);
    }
    return messages;
}
static bool is_photo(const sent_message &m, uint32_t sequence, unsigned stream, uint64_t error)
{
    return m.header.magic == CA_Z1_NATIVE_PHOTO_MAGIC && m.header.key == sequence &&
           m.header.stream == stream &&
           (error ? m.header.size == 0 && m.header.pts == error
                  : m.header.size == JPEG_LENGTH && !memcmp(m.data.data(), jpeg, JPEG_LENGTH));
}
/* The helper reads requests from fd 3; the test writes to the other end. */
static int request_socket = -1;
static void open_request_socket()
{
    int sockets[2];
    assert(!socketpair(AF_UNIX, SOCK_STREAM, 0, sockets));
    /* Clear of fd 3 before it is replaced, whichever numbers these got. */
    request_socket = fcntl(sockets[0], F_DUPFD, 10);
    const int reader = fcntl(sockets[1], F_DUPFD, 10);
    assert(request_socket >= 10 && reader >= 10 && !close(sockets[0]) && !close(sockets[1]));
    assert(dup2(reader, 3) == 3 && !close(reader));
}
static void send_request(const void *record)
{
    assert(write(request_socket, record, 8) == 8);
    read_overlay_request();
}
static void ask_photo(uint32_t sequence, uint8_t lenses)
{
    const struct ca_z1_photo_request request = {sequence, lenses, CA_Z1_NATIVE_PHOTO_KIND, {0, 0}};
    send_request(&request);
}
static void make_soc_file(char *path)
{
    const int fd = mkstemp(path);
    assert(fd >= 0 && write(fd, "40000\n", 6) == 6 && close(fd) == 0);
    snprintf(test_soc_path, sizeof(test_soc_path), "%s", path);
}

/* Requests on the same socket as the overlay's: a lens without frames is
 * answered at once, the others wait, and a wait has a limit. */
static void test_photo_requests()
{
    open_request_socket();
    photo_out = tmpfile();
    photo_lenses = CA_Z1_PHOTO_LENSES;
    photo_thermal_ms = 0;  /* no thermal frames yet */
    ask_photo(7, CA_Z1_PHOTO_LENSES);
    auto messages = read_messages(photo_out);
    assert(messages.size() == 1 && is_photo(messages[0], 7, 2, ENODEV));
    assert(photo_pending == CA_Z1_PHOTO_COLOR && photo_sequence == 7);
    uint32_t sequence = 0;
    assert(!photo_take(CA_Z1_PHOTO_THERMAL, &sequence) && photo_take(CA_Z1_PHOTO_COLOR, &sequence));
    assert(sequence == 7 && photo_pending == 0 && !photo_take(CA_Z1_PHOTO_COLOR, &sequence));
    /* Thermal frames arriving: both lenses wait for their next frame. */
    photo_thermal_ms = mono_ms();
    ask_photo(8, CA_Z1_PHOTO_LENSES);
    assert(photo_pending == CA_Z1_PHOTO_LENSES && read_messages(photo_out).size() == 1);
    photo_expire();
    assert(photo_pending == CA_Z1_PHOTO_LENSES && read_messages(photo_out).size() == 1);
    photo_asked_ms -= PHOTO_TIMEOUT_MS;
    photo_expire();
    messages = read_messages(photo_out);
    assert(photo_pending == 0 && messages.size() == 3);
    assert(is_photo(messages[1], 8, 1, ETIMEDOUT) && is_photo(messages[2], 8, 2, ETIMEDOUT));
    /* Malformed requests change nothing. */
    ask_photo(0, CA_Z1_PHOTO_COLOR);
    ask_photo(9, 0);
    ask_photo(9, 4);
    const struct ca_z1_photo_request reserved = {9, CA_Z1_PHOTO_COLOR, CA_Z1_NATIVE_PHOTO_KIND, {1, 0}};
    send_request(&reserved);
    assert(photo_pending == 0 && photo_sequence == 8 && read_messages(photo_out).size() == 3);
    /* Overlay requests still reach the overlay. */
    const unsigned overlay = atomic_load(&overlay_request);
    const struct ca_z1_overlay_request on = {5, 1, {CA_Z1_NATIVE_OVERLAY_VERSION, 0, 0}};
    send_request(&on);
    assert(atomic_load(&overlay_request) == (((overlay & ~1U) + 2U) | 1U));
    const struct ca_z1_overlay_request off = {6, 0, {CA_Z1_NATIVE_OVERLAY_VERSION, 0, 0}};
    send_request(&off);
    assert(!(atomic_load(&overlay_request) & 1U) && photo_pending == 0);
    /* A JPEG's length ends at its last EOI. */
    assert(jpeg_length(jpeg, sizeof(jpeg)) == JPEG_LENGTH && !jpeg_length(jpeg + 1, sizeof(jpeg) - 1));
    assert(!jpeg_length(jpeg, JPEG_LENGTH - 1) && !jpeg_length(NULL, 10));
    fclose(photo_out);
}

/* A 4K photo is the next 4K frame, before the video encoder has it. */
static void test_photo_4k()
{
    char path[] = "/tmp/z2mini-soc-XXXXXX";
    make_soc_file(path);
    photo_out = tmpfile();
    photo_lenses = CA_Z1_PHOTO_LENSES;
    photo_thermal_ms = 0;
    ask_photo(10, CA_Z1_PHOTO_COLOR);
    const unsigned vin_before = vin_gets[0], releases = vin_releases[0];
    channel_pts[1].clear();
    channel_pts[PHOTO_CHANNEL].clear();
    struct encoder_worker worker = {};
    worker.channel = 1;
    worker.limit = 3;
    worker.out = photo_out;
    worker.framed = true;
    encode(&worker);
    assert(!worker.failed && !stopped && worker.frames == 3);
    assert(channel_pts[PHOTO_CHANNEL].size() == 1 && channel_pts[1].size() == 3);
    assert(channel_pts[PHOTO_CHANNEL][0] == channel_pts[1][0]);  /* the same, first, frame */
    assert(channel_releases[PHOTO_CHANNEL] == 1 && vin_releases[0] - releases == vin_gets[0] - vin_before);
    const auto messages = read_messages(photo_out);
    assert(messages.size() == 4 && is_photo(messages[0], 10, 1, 0));
    assert(messages[0].header.pts == channel_pts[1][0]);
    for (unsigned i = 1; i < 4; i++)
        assert(messages[i].header.magic == CA_Z1_NATIVE_MAGIC && messages[i].header.stream == 1);
    /* Nothing more is encoded as a JPEG without a request. */
    fclose(photo_out);
    photo_out = tmpfile();
    worker.frames = 0;
    worker.out = photo_out;
    encode(&worker);
    assert(channel_pts[PHOTO_CHANNEL].size() == 1 && read_messages(photo_out).size() == 3);
    fclose(photo_out);
    unlink(path);
}

/* A thermal photo is the next thermal frame, on the JPEG channel as well. */
static void test_photo_thermal()
{
    static uint8_t frame[CA_Z2_THERMAL_FRAME_BYTES];
    make_frame(frame);
    std::vector<uint8_t> nv12(ca_z2_thermal_nv12_bytes(THERMAL_WIDTH, THERMAL_HEIGHT));
    std::vector<uint8_t> scratch(CA_Z2_THERMAL_HEIGHT * THERMAL_WIDTH);
    struct thermal_worker t = {};
    t.out = photo_out = tmpfile();
    t.pool = 3;
    t.fd = -1;
    photo_lenses = CA_Z1_PHOTO_LENSES;
    photo_thermal_ms = mono_ms();
    ask_photo(11, CA_Z1_PHOTO_THERMAL);
    const unsigned jpeg_sends = channel_sends[PHOTO_THERMAL_CHANNEL];
    const unsigned releases = pool_releases;
    assert(thermal_encode(&t, frame, 200000, 1, nv12.data(), scratch.data()));
    assert(channel_sends[PHOTO_THERMAL_CHANNEL] == jpeg_sends + 1 && pool_releases == releases + 1);
    assert(pool_outstanding == 0 && photo_pending == 0);
    auto messages = read_messages(photo_out);
    assert(messages.size() == 2 && is_photo(messages[0], 11, 2, 0) && messages[0].header.pts == 200000);
    assert(messages[1].header.magic == CA_Z1_NATIVE_MAGIC && messages[1].header.stream == 2);
    /* Only the asked-for frame. */
    assert(thermal_encode(&t, frame, 240000, 2, nv12.data(), scratch.data()));
    assert(channel_sends[PHOTO_THERMAL_CHANNEL] == jpeg_sends + 1);
    /* The JPEG channel refuses the frame: the photo fails, the video goes on. */
    ask_photo(12, CA_Z1_PHOTO_THERMAL);
    send_results = {0, NOT_PERMITTED};
    assert(thermal_encode(&t, frame, 280000, 3, nv12.data(), scratch.data()));
    /* The encoder gives something that is not a JPEG. */
    ask_photo(13, CA_Z1_PHOTO_THERMAL);
    jpeg_bad = true;
    assert(thermal_encode(&t, frame, 320000, 4, nv12.data(), scratch.data()));
    jpeg_bad = false;
    messages = read_messages(photo_out);
    assert(messages.size() == 7 && is_photo(messages[3], 12, 2, EIO) && is_photo(messages[5], 13, 2, EBADMSG));
    assert(messages[6].header.magic == CA_Z1_NATIVE_MAGIC && pool_outstanding == 0 && !stopped);
    fclose(photo_out);
    photo_out = NULL;
}

/* JPEG channels: a 4K one at quality 90; without the library's quality calls,
 * a channel all the same. */
static void test_photo_channels()
{
    assert(photo_channel(PHOTO_CHANNEL, 3840, 2160));
    const AX_VENC_ATTR_S &a = created_attr.stVencAttr;
    assert(a.enType == PT_JPEG && a.enLinkMode == AX_NONLINK_MODE);
    assert(a.u32PicWidthSrc == 3840 && a.u32PicHeightSrc == 2160 && a.u32MaxPicWidth == 3840);
    assert(a.u32CropWidth == 3840 && a.u32CropHeight == 2160 && a.u32BufSize == 3840 * 2160);
    assert(jpeg_quality == PHOTO_QUALITY && enc_created[PHOTO_CHANNEL] && enc_started[PHOTO_CHANNEL]);
    quality_calls = false;
    jpeg_quality = 0;
    assert(photo_channel(PHOTO_THERMAL_CHANNEL, THERMAL_WIDTH, THERMAL_HEIGHT));
    assert(created_attr.stVencAttr.u32PicWidthSrc == THERMAL_WIDTH && jpeg_quality == 0);
    assert(started_channels == (1U << PHOTO_CHANNEL | 1U << PHOTO_THERMAL_CHANNEL));
    quality_calls = true;
}

/* What run() prints. */
template <typename Run> static std::string printed(Run run)
{
    char path[] = "/tmp/z2-capture-outXXXXXX";
    const int file = mkstemp(path);
    assert(file >= 0);
    const int saved = dup(1);
    assert(saved >= 0 && dup2(file, 1) == 1);
    run();
    assert(dup2(saved, 1) == 1);
    close(saved);
    std::string text;
    char buffer[4096];
    ssize_t n;
    assert(lseek(file, 0, SEEK_SET) == 0);
    while ((n = read(file, buffer, sizeof(buffer))) > 0) text.append(buffer, (size_t)n);
    close(file);
    unlink(path);
    return text;
}
static std::string file_text(const char *path)
{
    std::string text;
    FILE *f = fopen(path, "r");
    if (!f) return text;
    char buffer[4096];
    size_t n;
    while ((n = fread(buffer, 1, sizeof(buffer), f)) > 0) text.append(buffer, n);
    fclose(f);
    return text;
}
static bool has(const std::string &text, const char *part) { return text.find(part) != std::string::npos; }

/* A slow speed block, as the IMX415 driver's might be. */
static z2_ae::Speed slow_speed()
{
    z2_ae::Speed s = {};
    s.to_fast_over = 4096;
    s.to_fast_under = 1024;
    s.to_slow_over = 2048;
    s.to_slow_under = 512;
    s.to_slow_frames = 10;
    s.to_converged_frames = 10;
    const uint32_t fast_luma[] = {20480, 51200, 153600, 262144}, fast_step[] = {10, 20, 40, 870};
    const uint32_t slow_luma[] = {5120, 10240, 262144}, slow_step[] = {5, 5, 10};
    for (unsigned l = 0; l < 4; l++) {
        z2_ae::Knees &k = s.list[l];
        const bool fast = l < 2;
        k.count = fast ? 4 : 3;
        for (unsigned i = 0; i < k.count; i++) {
            k.luma[i] = fast ? fast_luma[i] : slow_luma[i];
            k.step[i] = fast ? fast_step[i] : slow_step[i];
            k.skip[i] = 2;
        }
    }
    return s;
}
/* A camera AE parameter block: the public header's start (enabled, setpoint
 * 32.5, grid weights 1.0), `shift` more bytes before the speed block, and
 * `tail` bytes after it. */
static std::vector<uint8_t> camera_block(size_t shift, size_t tail, const z2_ae::Speed &speed)
{
    std::vector<uint8_t> block(z2_ae::HEADER_SPEED + shift + sizeof(speed) + tail, 0);
    block[0] = 1;
    const uint32_t setpoint = 33280;
    memcpy(&block[80], &setpoint, sizeof(setpoint));
    for (size_t at = 170; at < 170 + 48 * 64 * 2; at += 2) block[at + 1] = 0x04;
    memcpy(&block[6336 + 2], "default", 7);
    memcpy(&block[z2_ae::HEADER_SPEED + shift], &speed, sizeof(speed));
    return block;
}
static long located(const std::vector<uint8_t> &block, const char **why)
{
    return z2_ae::locate(block.data(), block.size(), why);
}

static void test_ae_locate()
{
    const char *why = "unset";
    const z2_ae::Speed slow = slow_speed();
    /* The public header's layout, and the 2023 library's if it adds 4 or 8
     * bytes before the speed block. */
    assert(located(camera_block(0, 0, slow), &why) == 8864 && !*why);
    assert(located(camera_block(4, 0, slow), &why) == 8868 && !*why);
    assert(located(camera_block(8, 0, slow), &why) == 8872 && !*why);
    /* Four bytes of padding after it, as with 8-byte alignment. */
    assert(located(camera_block(4, 4, slow), &why) == 8868 && !*why);
    /* Members after the speed block: its end is something else. */
    assert(located(camera_block(0, 8, slow), &why) < 0 && has(why, "not a speed block"));
    assert(located(camera_block(0, 64, slow), &why) < 0 && has(why, "not a speed block"));
    /* Out of range, or never moving the exposure. */
    z2_ae::Speed bad = slow;
    bad.list[z2_ae::SLOW_OVER].step[1] = 0x401;
    assert(located(camera_block(4, 0, bad), &why) < 0);
    bad = slow;
    bad.to_converged_frames = 11;
    assert(located(camera_block(4, 0, bad), &why) < 0);
    bad = slow;
    bad.list[z2_ae::FAST_UNDER].luma[2] = bad.list[z2_ae::FAST_UNDER].luma[1];
    assert(located(camera_block(4, 0, bad), &why) < 0);
    bad = slow;
    bad.list[z2_ae::FAST_OVER].count = 17;
    assert(located(camera_block(4, 0, bad), &why) < 0);
    const z2_ae::Speed zero = {};
    assert(located(camera_block(4, 0, zero), &why) < 0 && has(why, "not a speed block"));
    /* A block that also reads as one 4 bytes earlier: both ends qualify. */
    z2_ae::Speed sparse = {};
    sparse.to_converged_frames = 2;
    sparse.list[z2_ae::FAST_OVER].count = 2;
    sparse.list[z2_ae::FAST_OVER].luma[0] = 100;
    sparse.list[z2_ae::FAST_OVER].luma[1] = 200;
    sparse.list[z2_ae::FAST_OVER].step[0] = 50;
    sparse.list[z2_ae::FAST_OVER].step[1] = 60;
    assert(z2_ae::well_formed(sparse));
    assert(located(camera_block(4, 0, sparse), &why) < 0 && has(why, "both ends"));
    /* ... or 8 bytes earlier: a neighbour. */
    sparse = {};
    sparse.to_slow_frames = 3;
    sparse.list[z2_ae::FAST_OVER].count = 3;
    for (unsigned i = 0; i < 3; i++) {
        sparse.list[z2_ae::FAST_OVER].luma[i] = 100 * (i + 1);
        sparse.list[z2_ae::FAST_OVER].step[i] = 50 + 10 * i;
    }
    assert(z2_ae::well_formed(sparse));
    assert(located(camera_block(8, 0, sparse), &why) < 0 && has(why, "within 32 bytes"));
    /* Far from the header's place, or a size that is not whole words. */
    assert(located(camera_block(2048, 0, slow), &why) < 0 && has(why, "1024 bytes"));
    std::vector<uint8_t> odd = camera_block(4, 0, slow);
    odd.push_back(0);
    assert(located(odd, &why) < 0 && has(why, "whole number"));
    /* What a query wrote: either buffer's fill byte may be written. */
    uint8_t a[16], b[16];
    memset(a, 0xa5, sizeof(a));
    memset(b, 0x5a, sizeof(b));
    a[0] = b[0] = 1;
    a[5] = b[5] = 0xa5;
    assert(z2_ae::written(a, b, sizeof(a), 0xa5, 0x5a) == 6);
    a[9] = b[9] = 0x5a;
    assert(z2_ae::written(a, b, sizeof(a), 0xa5, 0x5a) == 10);
    /* AXERA's values are themselves a well-formed speed block. */
    z2_ae::Speed axera = slow;
    z2_ae::axera(axera);
    assert(z2_ae::well_formed(axera) && axera.list[z2_ae::FAST_OVER].count == 7 &&
           axera.list[z2_ae::FAST_OVER].step[6] == 819 && axera.list[z2_ae::SLOW_UNDER].luma[0] == 5120 &&
           axera.list[z2_ae::FAST_OVER].skip[0] == 0 && axera.list[z2_ae::FAST_OVER].luma[7] == 0);
    char text[512];
    z2_ae::describe(slow, text, sizeof(text));
    assert(!strcmp(text, "state machine 4096/1024/2048/512/10/10; fast-over 4 knees, steps 0.010-0.850, skip 2; "
                         "fast-under 4 knees, steps 0.010-0.850, skip 2; slow-over 3 knees, steps 0.005-0.010, "
                         "skip 2; slow-under 3 knees, steps 0.005-0.010, skip 2"));
}

static void ae_reset(const std::vector<uint8_t> &block)
{
    ae_offset = -1;
    ae_disagreements = 0;
    camera_ae = block;
    camera_ae_set.clear();
    ae_gets = ae_sets = 0;
    ae_get_result = ae_set_result = 0;
    ae_unstable = ae_no_set = false;
    ae_set_keeps = true;
    ae_set_ms = 0;
    unlink(test_ae_log);
    unlink(test_ae_state);
    for (size_t i = 0; i < sizeof(camera_status); i++) camera_status[i] = (uint8_t)i;
}
static void test_ae_speed()
{
    const z2_ae::Speed slow = slow_speed();
    z2_ae::Speed fast = slow;
    z2_ae::axera(fast);
    /* The 2023 library, 4 bytes larger before the speed block: AXERA's speed
     * goes there, and nothing else in the block changes. */
    const std::vector<uint8_t> original = camera_block(4, 0, slow);
    ae_reset(original);
    bool done = false;
    std::string out = printed([&] { done = ae_speed(); });
    assert(done && ae_sets == 1 && camera_ae_set.size() == original.size());
    assert(!memcmp(camera_ae_set.data(), original.data(), 8868));
    assert(!memcmp(camera_ae_set.data() + 8868, &fast, sizeof(fast)));
    assert(has(out, "ae: parameter block 9932 bytes (public header 9928)\n"));
    assert(has(out, "ae: speed block at byte 8868 (public header 8864); the camera's values: state machine "
                    "4096/1024/2048/512/10/10; fast-over 4 knees"));
    assert(has(out, "ae: setting AXERA's AX620A IPC convergence speed\nae: convergence speed set; the camera reads "
                    "it back unchanged\n"));
    assert(file_text(test_ae_state) == "trying\n");
    std::string log = file_text(test_ae_log);
    assert(has(log, "AX_ISP_GetVersion text: \"Mar 31 2025 18:51:53\" \"AX620_ISP_V1.23.4\"\n"));
    assert(has(log, "AX_ISP_IQ_GetAeStatus: 112 bytes, offset: little-endian words\n00000: 03020100 07060504"));
    assert(has(log, "public header: AX_ISP_IQ_AE_PARAM_T 9928 bytes, speed block at byte 8864\n"
                    "AX_ISP_IQ_GetAeParam: 9932 bytes, offset: little-endian words\n00000: 00000001 00000000"));
    assert(has(log, "\n022a0: 00000000 00001000 00000400 00000800 00000200 0000000a 0000000a 00000004\n"));
    assert(has(log, "speed block: at byte 8868\n") && !has(log, "second read"));
    /* Three seconds on, the helper still runs: the next helper may set it too.
     * The status block goes to the AE log once a second for a minute. */
    ae_set_ms = mono_ms() - AE_SURVIVED_MS;
    out = printed([] { ae_watch(); });
    assert(has(out, "ae: capture still running 3 s after setting the convergence speed; the camera still holds it\n"));
    assert(file_text(test_ae_state) == "ok\n" && has(file_text(test_ae_log), "status  0.0s: 03020100 07060504"));
    out = printed([] { ae_watch(); });
    assert(out.empty());
    /* A library that has put its own values back by then. */
    ae_set_ms = mono_ms() - AE_SURVIVED_MS;
    camera_ae = original;
    out = printed([] { ae_watch(); });
    assert(has(out, "3 s after setting the convergence speed; the camera no longer holds it\n"));

    /* A helper of this boot set it and stopped within 3 s: leave it. */
    ae_reset(original);
    FILE *state = fopen(test_ae_state, "w");
    assert(state);
    fputs("trying\n", state);
    fclose(state);
    out = printed([&] { done = ae_speed(); });
    assert(done && !ae_sets && file_text(test_ae_state) == "trying\n");
    assert(has(out, "ae: the sensor driver's exposure speed stays: the last capture helper stopped within 3 s of "
                    "setting it\n"));
    /* The public layout: the same, at the header's place. */
    ae_reset(camera_block(0, 0, slow));
    out = printed([&] { done = ae_speed(); });
    assert(done && ae_sets == 1 && !memcmp(camera_ae_set.data() + 8864, &fast, sizeof(fast)));
    /* No speed block at the end: nothing is set. */
    ae_reset(camera_block(4, 0, z2_ae::Speed{}));
    out = printed([&] { done = ae_speed(); });
    assert(done && !ae_sets && !file_text(test_ae_state).size());
    assert(has(out, "ae: the sensor driver's exposure speed stays: the end of the parameter block is not a speed "
                    "block; see "));
    assert(has(file_text(test_ae_log), "speed block: not found: the end of the parameter block is not a speed block"));
    ae_reset(camera_block(0, 8, slow));
    out = printed([&] { done = ae_speed(); });
    assert(done && !ae_sets);
    /* Reads that differ (a byte the library does not write, or a changing
     * one) are not trusted. */
    ae_reset(original);
    ae_unstable = true;
    for (unsigned attempt = 1; attempt < AE_READ_ATTEMPTS; attempt++) {
        out = printed([&] { done = ae_speed(); });
        assert(!done && out.empty());
    }
    out = printed([&] { done = ae_speed(); });
    assert(done && !ae_sets && has(out, "two reads of the parameter block differ"));
    assert(has(file_text(test_ae_log), "AX_ISP_IQ_GetAeParam, second read: 9932 bytes"));
    ae_reset(original);
    ae_unstable = true;
    out = printed([&] { done = ae_speed(); });
    assert(!done && out.empty() && !ae_sets);
    ae_unstable = false;
    out = printed([&] { done = ae_speed(); });
    assert(done && ae_sets == 1 && has(out, "convergence speed set; the camera reads it back unchanged"));
    /* Larger than the buffers allow for. */
    ae_reset(std::vector<uint8_t>(AE_BLOCK_CAPACITY - 4092, 1));
    out = printed([&] { done = ae_speed(); });
    assert(done && !ae_sets && has(out, "not the size expected"));
    /* AE not answering yet: try again later, with nothing written. */
    ae_reset(original);
    ae_get_result = (int)0x80000001U;
    out = printed([&] { done = ae_speed(); });
    assert(!done && !ae_sets && out.empty() && !file_text(test_ae_log).size());
    /* The library refuses the speed, or keeps something else. */
    ae_reset(original);
    ae_set_result = (int)0x8000000aU;
    out = printed([&] { done = ae_speed(); });
    assert(done && ae_sets == 1 && file_text(test_ae_state) == "unchanged\n");
    assert(has(out, "ae: AX_ISP_IQ_SetAeParam=8000000a; the sensor driver's speed stays\n"));
    ae_reset(original);
    ae_set_keeps = false;
    out = printed([&] { done = ae_speed(); });
    assert(done && ae_sets == 1 && has(out, "reads back a different block (9932 bytes)"));
    ae_reset(original);
    ae_no_set = true;
    out = printed([&] { done = ae_speed(); });
    assert(done && !ae_sets && has(out, "ae: no AE parameter calls; the sensor driver's speed stays\n"));
    ae_set_ms = 0;
    unlink(test_ae_log);
    unlink(test_ae_state);
}

static void test_luma_stats()
{
    uint8_t samples[100];
    for (unsigned i = 0; i < 100; i++) samples[i] = (uint8_t)(99 - i);
    double mean;
    unsigned p10, p90;
    luma_stats(samples, sizeof(samples), &mean, &p10, &p90);
    assert(mean == 49.5 && p10 == 9 && p90 == 89);
    memset(samples, 200, sizeof(samples));
    luma_stats(samples, sizeof(samples), &mean, &p10, &p90);
    assert(mean == 200.0 && p10 == 200 && p90 == 200);
}

int main(void)
{
    setbuf(stdout, NULL);
    snprintf(test_ae_log, sizeof(test_ae_log), "/tmp/z2-capture-ae-%d.log", (int)getpid());
    snprintf(test_ae_state, sizeof(test_ae_state), "/tmp/z2-capture-ae-%d.state", (int)getpid());
    test_wait_again();
    test_luma();
    test_frames_and_pictures();
    test_thermal_encode();
    test_thermal_spacing();
    test_uhd_spacing();
    test_uhd_encode();
    test_photo_requests();
    test_photo_4k();
    test_photo_thermal();
    test_photo_channels();
    test_ae_locate();
    test_ae_speed();
    test_luma_stats();
    static_assert(APCAM_SOC_STOP_MC == 80000 && APCAM_SOC_START_MAX_MC == 75000, "the Z2-Mini's SoC limits");
    puts("PASS Z2-Mini capture: clock-change waits, cached tracking read, thermal frames, encoder and frame spacing, "
         "4K at 15 fps, 4K and thermal photos, the AE speed block found and set alone, brightness statistics");
    return 0;
}
