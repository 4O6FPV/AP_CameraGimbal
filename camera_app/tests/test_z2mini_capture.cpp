/* Exercise the native helper without AX hardware: waits that a clock change
 * ends early, the cached tracking read, the Z2-Mini thermal encoder, and the
 * 4K stream at half the sensor's frame rate. */
static char test_soc_path[64] = "/nonexistent";
#define CA_Z1_SOC_TEMPERATURE_PATH test_soc_path
static char test_isp_log[128], test_isp_before[128], test_stage_mark[128];
#define ISP_TRACE_PATH test_isp_log
#define ISP_TRACE_BEFORE_PATH test_isp_before
#define ISP_STAGE_MARK_PATH test_stage_mark
#define main capture_main
#define dlsym test_dlsym
#include "../src/backends/z1mini/ax_capture.cpp"
#undef dlsym
#undef main
#include <assert.h>
#include <algorithm>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

/* The workers run on threads of their own in the zoom tests. */
static std::recursive_mutex mock_lock;
#define MOCK std::lock_guard<std::recursive_mutex> mock_guard(mock_lock)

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
static std::vector<AX_BLK> channel_blocks[ENCODER_CHANNELS];
static int send_frame(uintptr_t channel, uintptr_t frame, uintptr_t timeout, uintptr_t unused)
{
    MOCK;
    (void)unused;
    assert(channel < ENCODER_CHANNELS && timeout == 1000);
    send_calls++;
    memcpy(&sent, reinterpret_cast<const void *>(frame), sizeof(sent));
    channel_sends[channel]++;
    channel_pts[channel].push_back(sent.stVFrame.u64PTS);
    channel_blocks[channel].push_back(sent.stVFrame.u32BlkId[0]);
    return next_result(send_results);
}
static int get_stream(uintptr_t channel, uintptr_t output, uintptr_t timeout, uintptr_t unused)
{
    MOCK;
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
    MOCK;
    assert(channel < ENCODER_CHANNELS);
    release_stream_calls++;
    channel_releases[channel]++;
    return 0;
}
/* The sensor: VIN channel 0 is 4K, 1 is 1080p, both at APCAM_FRAME_RATE.
 * Frame numbers listed in vin_dropped never arrive. */
static unsigned vin_frame[2], vin_gets[2], vin_releases[2];
static std::vector<unsigned> vin_dropped;
/* With both workers running, a sensor that takes its time over each frame. */
static unsigned vin_pace_us;
static uint64_t vin_pts(unsigned frame) { return 5000000 + frame * 1000000ULL / APCAM_FRAME_RATE; }
static int get_yuv_frame(uintptr_t pipe, uintptr_t channel, uintptr_t output, uintptr_t timeout)
{
    if (vin_pace_us) usleep(vin_pace_us);
    MOCK;
    assert(pipe == 0 && channel <= 1 && timeout == 1000);
    while (std::find(vin_dropped.begin(), vin_dropped.end(), vin_frame[channel]) != vin_dropped.end())
        vin_frame[channel]++;
    AX_VIDEO_FRAME_S &v = reinterpret_cast<AX_IMG_INFO_T *>(output)->tFrameInfo.stVFrame;
    v.u32Width = channel ? 1920 : 3840;
    v.u32Height = channel ? 1080 : 2160;
    v.u32PicStride[0] = v.u32Width;
    v.enImgFormat = AX_YUV420_SEMIPLANAR;
    v.u64PhyAddr[0] = channel ? 0x2000000ULL : 0x3000000ULL;
    v.u64SeqNum = vin_frame[channel];
    v.u64PTS = vin_pts(vin_frame[channel]++);
    vin_gets[channel]++;
    return 0;
}
static int release_yuv_frame(uintptr_t pipe, uintptr_t channel, uintptr_t, uintptr_t)
{
    MOCK;
    assert(pipe == 0 && channel <= 1);
    vin_releases[channel]++;
    return 0;
}
/* Like the SDK's pool: THERMAL_BLOCKS blocks, each out until released. The
 * zoom pool's ZOOM_BLOCKS blocks are 101 to 104. */
#define ZOOM_POOL 11U
#define ZOOM_BLOCK 101U
#define ZOOM_ADDRESS(block) (0x40000000ULL + ((block) - ZOOM_BLOCK) * (AX_U64)ZOOM_BLOCK_BYTES)
static bool zoom_out[ZOOM_BLOCKS];
static unsigned zoom_gets, zoom_releases, zoom_most_out;
static bool zoom_pool_empty;
static unsigned zoom_blocks_out()
{
    unsigned out = 0;
    for (bool b : zoom_out) out += b;
    return out;
}
static bool zoom_block(AX_BLK block) { return block >= ZOOM_BLOCK && block < ZOOM_BLOCK + ZOOM_BLOCKS; }
static AX_BLK pool_get(AX_POOL pool, AX_U64 size, const AX_S8 *partition)
{
    MOCK;
    if (pool == ZOOM_POOL) {
        assert(size == ZOOM_BLOCK_BYTES && !partition);
        zoom_gets++;
        for (unsigned i = 0; i < ZOOM_BLOCKS && !zoom_pool_empty; i++)
            if (!zoom_out[i]) {
                zoom_out[i] = true;
                zoom_most_out = std::max(zoom_most_out, zoom_blocks_out());
                return ZOOM_BLOCK + i;
            }
        return AX_INVALID_BLOCKID;
    }
    assert(pool == 3 && size == sizeof(pool_memory) && !partition);
    pool_gets++;
    if (pool_empty || pool_outstanding == THERMAL_BLOCKS) return AX_INVALID_BLOCKID;
    pool_outstanding++;
    return 7;
}
static uint8_t zoom_memory[4096];
static AX_VOID *pool_address(AX_BLK block)
{
    MOCK;
    if (zoom_block(block)) return zoom_memory;
    assert(block == 7);
    return pool_memory;
}
static AX_U64 pool_physical(AX_BLK block)
{
    MOCK;
    if (zoom_block(block)) return ZOOM_ADDRESS(block);
    assert(block == 7);
    return 0x1234560000ULL;
}
static AX_S32 pool_release(AX_BLK block)
{
    MOCK;
    if (zoom_block(block)) {
        assert(zoom_out[block - ZOOM_BLOCK]);
        zoom_out[block - ZOOM_BLOCK] = false;
        zoom_releases++;
        return 0;
    }
    assert(block == 7 && pool_outstanding);
    pool_outstanding--;
    pool_releases++;
    return 0;
}
static AX_POOL_CONFIG_T created_pool;
static bool pool_create_fails;
static AX_POOL pool_create(AX_POOL_CONFIG_T *config)
{
    MOCK;
    created_pool = *config;
    return pool_create_fails ? AX_INVALID_POOLID : ZOOM_POOL;
}
/* IVPS: the crops asked for, and the results the next calls give. */
static unsigned ivps_inits, ivps_deinits, crops;
static int ivps_init_result;
static std::vector<int> crop_results;
static AX_VIDEO_FRAME_S crop_source, crop_destination;
static unsigned crop_sleep_us;
static AX_S32 ivps_init(AX_VOID) { MOCK; ivps_inits++; return ivps_init_result; }
static AX_S32 ivps_deinit(AX_VOID) { MOCK; ivps_deinits++; return 0; }
static AX_S32 crop_resize(const AX_VIDEO_FRAME_S *source, AX_VIDEO_FRAME_S *destination,
                          const AX_IVPS_ASPECT_RATIO_S *aspect)
{
    if (crop_sleep_us) usleep(crop_sleep_us);
    MOCK;
    /* Stretched: the whole crop fills the whole destination. */
    assert(aspect && aspect->eMode == AX_IVPS_ASPECT_RATIO_STRETCH);
    crops++;
    crop_source = *source;
    crop_destination = *destination;
    /* What a call may leave in the frame, which the encoder must not see. */
    destination->u64PrivateData = 0xdeadbeef;
    destination->s16OffsetRight = 77;
    return next_result(crop_results);
}

/* The cached luma read */
static uint8_t luma_frame[1920 * 1080];
static unsigned cached_maps, invalidations, uncached_maps, unmaps;
static bool luma_address(AX_U64 address)
{
    return address == 0x2000000ULL ||
           (address >= ZOOM_ADDRESS(ZOOM_BLOCK) && address < ZOOM_ADDRESS(ZOOM_BLOCK + ZOOM_BLOCKS) &&
            (address - ZOOM_ADDRESS(ZOOM_BLOCK)) % ZOOM_BLOCK_BYTES == 0);
}
static unsigned zoomed_luma_reads;
static void *map_cached(AX_U64 address, AX_U32 size)
{
    MOCK;
    assert(luma_address(address) && size == sizeof(luma_frame));
    if (address != 0x2000000ULL) zoomed_luma_reads++;
    cached_maps++;
    return luma_frame;
}
static AX_S32 invalidate(AX_U64 address, AX_VOID *pixels, AX_U32 size)
{
    MOCK;
    assert(luma_address(address) && pixels == luma_frame && size == sizeof(luma_frame));
    invalidations++;
    return 0;
}
static void *map_uncached(AX_U64, AX_U32) { MOCK; uncached_maps++; return luma_frame; }
static AX_S32 unmap(void *pixels, AX_U32 size)
{
    MOCK;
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

/* The camera's ISP library, for the start-up trace: each query writes its
 * block field by field, leaving a padding byte unwritten, and can be missing
 * or fail. */
struct isp_mock { const char *name; std::vector<uint8_t> block; int result; bool missing; unsigned calls; };
static std::vector<isp_mock> isp_mocks;
static isp_mock *isp_find(const char *name)
{
    for (auto &m : isp_mocks)
        if (!strcmp(m.name, name)) return &m;
    return NULL;
}
template <unsigned N> static int isp_query(AX_U8 pipe, void *block)
{
    MOCK;
    assert(pipe == 0 && N < isp_mocks.size());
    isp_mock &m = isp_mocks[N];
    m.calls++;
    if (m.result) return m.result;
    uint8_t *bytes = static_cast<uint8_t *>(block);
    for (size_t i = 0; i < m.block.size(); i++)
        if (i != 5) bytes[i] = m.block[i];  /* byte 5 is padding */
    return 0;
}
static const struct { const char *name; void *function; } isp_functions[] = {
    {"AX_ISP_GetVersion", reinterpret_cast<void *>(isp_query<0>)},
    {"AX_ISP_IQ_GetAeParam", reinterpret_cast<void *>(isp_query<1>)},
    {"AX_ISP_IQ_GetAeStatus", reinterpret_cast<void *>(isp_query<2>)},
    {"AX_ISP_IQ_GetAwbStatus", reinterpret_cast<void *>(isp_query<3>)},
    {"AX_ISP_IQ_GetBlcParam", reinterpret_cast<void *>(isp_query<4>)},
    {"AX_ISP_IQ_GetRltmParam", reinterpret_cast<void *>(isp_query<5>)},
    {"AX_ISP_IQ_GetDehazeParam", reinterpret_cast<void *>(isp_query<6>)},
    {"AX_ISP_IQ_GetGammaParam", reinterpret_cast<void *>(isp_query<7>)},
    {"AX_ISP_IQ_GetNpuParam", reinterpret_cast<void *>(isp_query<8>)},
    {"AX_ISP_IQ_GetYcprocParam", reinterpret_cast<void *>(isp_query<9>)},
    {"AX_ISP_IQ_GetWbGainParam", reinterpret_cast<void *>(isp_query<10>)},
    {"AX_ISP_IQ_GetAwbParam", reinterpret_cast<void *>(isp_query<11>)},
    {"AX_ISP_IQ_GetGblParam", reinterpret_cast<void *>(isp_query<12>)},
};

/* The ISP's module switches: read for the trace, never written (this
 * library keeps them as they were). */
static uint64_t module_key;
static int module_get_result;
static bool modules_missing;
static std::vector<uint64_t> module_sets;
static AX_S32 get_modules(AX_U8 pipe, AX_MODULE_CTRL_T *modules)
{
    MOCK;
    assert(pipe == 0);
    if (module_get_result) return module_get_result;
    modules->u64Key = module_key;
    return 0;
}
static AX_S32 set_modules(AX_U8 pipe, AX_MODULE_CTRL_T *modules)
{
    MOCK;
    assert(pipe == 0);
    module_sets.push_back(modules->u64Key);
    return 0;
}

/* The stage test's writes to RLTM's and Dehaze's blocks: each checked
 * against the block the library gave (only the enable byte may differ, the
 * padding byte written as 0) and kept when accepted; can be refused, accepted
 * and ignored, or missing. */
struct stage_mock { const char *get; std::vector<int> results; std::vector<uint8_t> enables; bool ignores, missing; };
static stage_mock stage_mocks[STAGE_COUNT] = {{"AX_ISP_IQ_GetRltmParam", {}, {}, false, false},
                                              {"AX_ISP_IQ_GetDehazeParam", {}, {}, false, false}};
template <unsigned S> static AX_S32 stage_set(AX_U8 pipe, void *block)
{
    MOCK;
    assert(pipe == 0 && S < STAGE_COUNT);
    stage_mock &m = stage_mocks[S];
    isp_mock *q = isp_find(m.get);
    assert(q && q->block.size() > 5);
    const uint8_t *bytes = static_cast<const uint8_t *>(block);
    for (size_t i = 1; i < q->block.size(); i++) assert(bytes[i] == (i == 5 ? 0 : q->block[i]));
    m.enables.push_back(bytes[0]);
    const int result = next_result(m.results);
    if (!result && !m.ignores) q->block[0] = bytes[0];
    return result;
}

static bool no_ivps;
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
        {"AX_POOL_CreatePool", reinterpret_cast<void *>(pool_create)},
        {"AX_IVPS_Init", reinterpret_cast<void *>(ivps_init)},
        {"AX_IVPS_Deinit", reinterpret_cast<void *>(ivps_deinit)},
        {"AX_IVPS_CropResize", reinterpret_cast<void *>(crop_resize)},
        {"AX_ISP_GetModuleControl", reinterpret_cast<void *>(get_modules)},
        {"AX_ISP_SetModuleControl", reinterpret_cast<void *>(set_modules)},
        {"AX_ISP_IQ_SetRltmParam", reinterpret_cast<void *>(stage_set<STAGE_RLTM>)},
        {"AX_ISP_IQ_SetDehazeParam", reinterpret_cast<void *>(stage_set<STAGE_DEHAZE>)},
    };
    if (no_ivps && strstr(name, "AX_IVPS_")) return NULL;
    if (modules_missing && strstr(name, "ModuleControl")) return NULL;
    if (stage_mocks[STAGE_RLTM].missing && !strcmp(name, "AX_ISP_IQ_SetRltmParam")) return NULL;
    if (stage_mocks[STAGE_DEHAZE].missing && !strcmp(name, "AX_ISP_IQ_SetDehazeParam")) return NULL;
    for (size_t i = 0; i < sizeof(isp_functions) / sizeof(isp_functions[0]); i++)
        if (!strcmp(name, isp_functions[i].name)) {
            const isp_mock *m = isp_find(name);
            return m && !m->missing ? isp_functions[i].function : NULL;
        }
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

/* The trace's state back to before its first call, both stages enabled,
 * the module switches as on the camera. */
static void isp_trace_reset()
{
    isp_start_ms = isp_next_ms = isp_luma_shown_ms = 0;
    isp_snapshots = 0;
    isp_steps_done = 0;
    for (auto &st : stage_state) st = {false, false, 0};
    stage_skipped = stage_marked = false;
    unlink(test_stage_mark);
    unlink(test_isp_before);
    pthread_mutex_lock(&luma_lock);
    luma_latest.ms = 0;
    pthread_mutex_unlock(&luma_lock);
    for (auto &m : stage_mocks) {
        m.results.clear();
        m.enables.clear();
        m.ignores = m.missing = false;
        isp_find(m.get)->block[0] = 1;
        isp_find(m.get)->result = 0;
    }
    module_key = 0x7fef3deULL;
    module_get_result = 0;
    modules_missing = false;
    module_sets.clear();
}
/* The trace's call as if it were that many ms after its start. */
static void isp_trace_at(uint64_t ms)
{
    isp_start_ms = mono_ms() - ms;
    isp_trace();
}
static size_t occurrences(const std::string &text, const char *part)
{
    size_t n = 0;
    for (size_t at = text.find(part); at != std::string::npos; at = text.find(part, at + 1)) n++;
    return n;
}
typedef std::vector<uint8_t> enables;

/* The ISP start-up trace: blocks found whatever their size, what changed
 * between the early and late snapshots, queries that fail; the brightness
 * lines; and the stage test, RLTM and Dehaze switched through their own
 * blocks at their times, nothing else written. */
static void test_isp_trace()
{
    isp_mocks.clear();
    const char *names[] = {"AX_ISP_GetVersion", "AX_ISP_IQ_GetAeParam", "AX_ISP_IQ_GetAeStatus",
                           "AX_ISP_IQ_GetAwbStatus", "AX_ISP_IQ_GetBlcParam", "AX_ISP_IQ_GetRltmParam",
                           "AX_ISP_IQ_GetDehazeParam", "AX_ISP_IQ_GetGammaParam", "AX_ISP_IQ_GetNpuParam",
                           "AX_ISP_IQ_GetYcprocParam", "AX_ISP_IQ_GetWbGainParam", "AX_ISP_IQ_GetAwbParam",
                           "AX_ISP_IQ_GetGblParam"};
    for (const char *name : names) isp_mocks.push_back({name, std::vector<uint8_t>(100, 0x11), 0, false, 0});
    std::vector<uint8_t> &version = isp_find("AX_ISP_GetVersion")->block;
    version.assign(108, 0);
    memcpy(version.data() + 12, "Apr  4 2023 12:06:00", 20);
    memcpy(version.data() + 44, "AX620_ISP_V1.0.0", 16);
    /* Larger than any public header's block, and as large as RLTM's grows. */
    isp_find("AX_ISP_IQ_GetRltmParam")->block.assign(80000, 0x22);
    isp_find("AX_ISP_IQ_GetNpuParam")->result = NOT_PERMITTED;
    isp_find("AX_ISP_IQ_GetGammaParam")->missing = true;
    isp_trace_reset();
    stage_mock &rltm = stage_mocks[STAGE_RLTM], &dehaze = stage_mocks[STAGE_DEHAZE];
    std::vector<uint8_t> &rltm_block = isp_find("AX_ISP_IQ_GetRltmParam")->block;
    std::vector<uint8_t> &dehaze_block = isp_find("AX_ISP_IQ_GetDehazeParam")->block;

    /* Start: both stages off first, then the version and AE blocks, and the
     * first per-second line. The module switches are only read. */
    isp_trace();
    std::string text = file_text(test_isp_log);
    assert(rltm.enables == enables({0}) && dehaze.enables == enables({0}) && !rltm_block[0] && !dehaze_block[0]);
    assert(stage_state[STAGE_RLTM].tested && stage_state[STAGE_RLTM].off && stage_state[STAGE_DEHAZE].off);
    assert(access(test_stage_mark, F_OK) == 0 && stage_marked);
    assert(has(text, "  0.00s RLTM off (00000000): enable reads 0, modules 0000000007fef3de\n") &&
           has(text, "  0.00s Dehaze off (00000000): enable reads 0, modules 0000000007fef3de\n"));
    assert(text.find("Dehaze off") < text.find("AX_ISP_GetVersion"));
    assert(has(text, "\"Apr  4 2023 12:06:00\" \"AX620_ISP_V1.0.0\"") && has(text, "AX_ISP_IQ_GetAeParam: 100 bytes"));
    assert(has(text, "  0.0s ae 11111111") && has(text, " awb 11111111") &&
           has(text, " mod 0000000007fef3de rltm 22222200 2222 2222 2222 2222 2222 2222 2222 2222\n"));
    assert(!has(text, "GetRltmParam:"));

    /* Brightness: each new sample once, on the trace's clock. */
    uint8_t samples[100];
    for (unsigned i = 0; i < 100; i++) samples[i] = (uint8_t)(99 - i);
    report_luma(samples, sizeof(samples));
    isp_trace();
    isp_trace();
    text = file_text(test_isp_log);
    assert(occurrences(text, "s luma 49.5 p10 9 p90 89\n") == 1);

    /* The early snapshot, both stages still off; nothing written before 4 s. */
    isp_trace_at(2100);
    text = file_text(test_isp_log);
    assert(has(text, "AX_ISP_IQ_GetRltmParam: 80000 bytes (1 unwritten)") &&
           has(text, "AX_ISP_IQ_GetGblParam: 100 bytes (1 unwritten)") &&
           has(text, "AX_ISP_IQ_GetBlcParam: 100 bytes (1 unwritten)"));
    assert(has(text, "AX_ISP_IQ_GetNpuParam: unread (80070215)") && has(text, "AX_ISP_IQ_GetGammaParam: unread (ffffffa1)"));
    assert(has(text, "  00000: 11111111 1111..11"));
    isp_trace_at(3900);
    assert(rltm.enables.size() == 1 && dehaze.enables.size() == 1);

    /* 4 s: Dehaze back on. */
    isp_trace_at(4100);
    text = file_text(test_isp_log);
    assert(dehaze.enables == enables({0, 1}) && dehaze_block[0] == 1 && rltm.enables == enables({0}));
    assert(has(text, "s Dehaze back on (00000000): enable reads 1, modules 0000000007fef3de\n"));

    /* 8 s: RLTM back on, refused: tried again each second until accepted. */
    rltm.results = {NOT_PERMITTED, NOT_PERMITTED};
    isp_trace_at(8100);
    text = file_text(test_isp_log);
    assert(rltm.enables == enables({0, 1}) && !rltm_block[0] && stage_state[STAGE_RLTM].off);
    assert(has(text, "s RLTM back on refused, retrying (80070215): enable reads 0, modules 0000000007fef3de\n"));
    isp_trace_at(8600);
    assert(rltm.enables.size() == 2);
    stage_state[STAGE_RLTM].retry_ms = mono_ms();
    isp_trace_at(9200);
    assert(rltm.enables == enables({0, 1, 1}) && !rltm_block[0] && stage_state[STAGE_RLTM].retry_ms > mono_ms());
    stage_state[STAGE_RLTM].retry_ms = mono_ms();
    isp_trace_at(10200);
    text = file_text(test_isp_log);
    assert(rltm.enables == enables({0, 1, 1, 1}) && rltm_block[0] == 1 && !stage_state[STAGE_RLTM].off &&
           !stage_state[STAGE_RLTM].retry_ms);
    assert(occurrences(text, "s RLTM back on refused, retrying (80070215)") == 2 &&
           has(text, "s RLTM back on (00000000): enable reads 1, modules 0000000007fef3de\n"));

    /* 14 s: RLTM's block written back unchanged; 20 s: RLTM off for 0.4 s. */
    isp_trace_at(14100);
    assert(rltm.enables == enables({0, 1, 1, 1, 1}) && rltm_block[0] == 1);
    isp_trace_at(20100);
    assert(rltm.enables.back() == 0 && !rltm_block[0]);
    isp_trace_at(20300);
    assert(rltm.enables.size() == 6);
    isp_trace_at(20500);
    text = file_text(test_isp_log);
    assert(rltm.enables == enables({0, 1, 1, 1, 1, 0, 1}) && rltm_block[0] == 1);
    assert(has(text, "s RLTM written back unchanged (00000000): enable reads 1, modules 0000000007fef3de\n") &&
           occurrences(text, "s RLTM off (00000000): enable reads 0") == 2);

    /* The late snapshot: RLTM's and Dehaze's enables changed since 2 s, as
     * RLTM adapts; the others keep their values. */
    rltm_block[0x1234] = 0x99;
    rltm_block[0x1235] = 0x98;
    rltm_block[60000] = 0x01;
    isp_trace_at(45100);
    text = file_text(test_isp_log);
    assert(has(text, "changed 00000-00000, was:") && has(text, "changed 01234-01235, was:") &&
           has(text, "changed 0ea60-0ea60, was:"));
    assert(has(text, "  4 bytes changed since 2.0s") && has(text, "  1 bytes changed since 2.0s") &&
           has(text, "  0 bytes changed since 2.0s"));

    /* 50 s RLTM, 53 s Dehaze, off for a second; Dehaze's off accepted and
     * ignored by the library, turned back on all the same. */
    dehaze.ignores = true;
    for (const uint64_t at : {50100, 50500, 51100, 53100, 53500, 54100}) isp_trace_at(at);
    text = file_text(test_isp_log);
    assert(rltm.enables == enables({0, 1, 1, 1, 1, 0, 1, 0, 1}) && rltm_block[0] == 1);
    assert(dehaze.enables == enables({0, 1, 0, 1}) && dehaze_block[0] == 1 && !stage_state[STAGE_DEHAZE].off);
    assert(has(text, "s Dehaze off (00000000): enable reads 1, modules"));
    /* All done, both on: the mark goes. */
    assert(has(text, "s stage test done, both stages on\n") && access(test_stage_mark, F_OK) != 0 && !stage_marked);
    assert(text.find("RLTM back on (00000000): enable reads 1, modules 0000000007fef3de\n", text.find(" 51.")) <
           text.find("stage test done"));
    /* The query blocks are only read, the module switches never written. */
    for (const auto &m : isp_mocks) assert(!strstr(m.name, "Set"));
    assert(module_sets.empty());
    /* After the minute nothing more is read, or written. */
    const unsigned calls = isp_find("AX_ISP_IQ_GetAeStatus")->calls, rltm_reads = isp_find(rltm.get)->calls;
    isp_next_ms = 0;
    isp_trace_at(ISP_TRACE_MS + 1000U);
    assert(isp_find("AX_ISP_IQ_GetAeStatus")->calls == calls && isp_find(rltm.get)->calls == rltm_reads);
    assert(rltm.enables.size() == 9 && dehaze.enables.size() == 4);
    for (auto &b : isp_blocks) {
        free(b.bytes);
        free(b.written);
        b = {b.query, NULL, NULL, 0};
    }
    unlink(test_isp_log);

    /* No trace file: the test runs all the same, and a refused "back on" is
     * still tried until accepted. */
    char saved_path[sizeof(test_isp_log)];
    memcpy(saved_path, test_isp_log, sizeof(saved_path));
    snprintf(test_isp_log, sizeof(test_isp_log), "/nonexistent/isp.log");
    isp_trace_reset();
    isp_trace();
    assert(rltm.enables == enables({0}) && dehaze.enables == enables({0}));
    isp_trace_at(4100);
    rltm.results = {NOT_PERMITTED};
    isp_trace_at(8100);
    assert(dehaze.enables == enables({0, 1}) && rltm.enables == enables({0, 1}) && stage_state[STAGE_RLTM].off);
    stage_state[STAGE_RLTM].retry_ms = mono_ms();
    isp_trace_at(9100);
    assert(rltm.enables == enables({0, 1, 1}) && rltm_block[0] == 1 && !stage_state[STAGE_RLTM].off);
    memcpy(test_isp_log, saved_path, sizeof(saved_path));

    /* A call that comes late, after the minute: both stages back on; the
     * offs and the rewrite long past skipped, not run back to back. */
    isp_trace_reset();
    isp_trace();
    isp_trace_at(ISP_TRACE_MS + 1000U);
    assert(rltm.enables == enables({0, 1}) && dehaze.enables == enables({0, 1}));
    assert(rltm_block[0] == 1 && dehaze_block[0] == 1 && !stage_state[STAGE_RLTM].off && !stage_state[STAGE_DEHAZE].off);
    /* Late within the minute: logged as skipped. */
    isp_trace_reset();
    isp_trace();
    isp_trace_at(8100);
    isp_trace_at(17000);
    text = file_text(test_isp_log);
    assert(rltm.enables == enables({0, 1}) && has(text, "s RLTM written back unchanged, due at 14.0s, skipped: late\n"));
    isp_trace_at(20100);
    assert(rltm.enables == enables({0, 1, 0}));
    for (auto &b : isp_blocks) {
        free(b.bytes);
        free(b.written);
        b = {b.query, NULL, NULL, 0};
    }
    unlink(test_isp_log);

    /* A restarted helper keeps the trace before it. One that finds the mark
     * (the helper before stopped during the test) writes nothing, and leaves
     * the mark. */
    isp_trace_reset();
    FILE *old_trace = fopen(test_isp_log, "w");
    assert(old_trace && fputs("the trace before\n", old_trace) >= 0 && !fclose(old_trace));
    FILE *mark = fopen(test_stage_mark, "w");
    assert(mark && !fclose(mark));
    isp_trace();
    for (const uint64_t at : {4100, 8100, 14100, 20100, 20500, 50100, 51100, 53100, 54100}) isp_trace_at(at);
    text = file_text(test_isp_log);
    assert(rltm.enables.empty() && dehaze.enables.empty() && access(test_stage_mark, F_OK) == 0);
    assert(has(text, "Stage test skipped: a capture helper stopped during it since power-up") &&
           !has(text, "RLTM off") && file_text(test_isp_before) == "the trace before\n");
    for (auto &b : isp_blocks) {
        free(b.bytes);
        free(b.written);
        b = {b.query, NULL, NULL, 0};
    }
    unlink(test_isp_log);

    /* Stages left alone, at the start and after: an enable that reads 0, a
     * missing write, a block that cannot be read at the start. */
    for (unsigned which = 0; which < 3; which++) {
        isp_trace_reset();
        if (which == 0) rltm_block[0] = 0;
        if (which == 1) dehaze.missing = true;
        if (which == 2) isp_find(rltm.get)->result = NOT_PERMITTED;
        isp_trace();
        isp_find(rltm.get)->result = 0;
        for (const uint64_t at : {4100, 8100, 14100, 20100, 20500, 50100, 51100, 53100, 54100}) isp_trace_at(at);
        text = file_text(test_isp_log);
        if (which == 0)
            assert(has(text, "  0.00s RLTM left alone: its enable reads 0\n") && rltm.enables.empty() &&
                   dehaze.enables == enables({0, 1, 0, 1}));
        if (which == 1)
            assert(has(text, "  0.00s Dehaze left alone: AX_ISP_IQ_GetDehazeParam or AX_ISP_IQ_SetDehazeParam missing\n") &&
                   dehaze.enables.empty() && rltm.enables == enables({0, 1, 1, 0, 1, 0, 1}));
        if (which == 2)
            assert(has(text, "  0.00s RLTM left alone: its block is unread (80070215)\n") && rltm.enables.empty() &&
                   !stage_state[STAGE_RLTM].tested);
        for (auto &b : isp_blocks) {
            free(b.bytes);
            free(b.written);
            b = {b.query, NULL, NULL, 0};
        }
        unlink(test_isp_log);
    }
    isp_trace_reset();
    assert(module_sets.empty());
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

/* Zoom: the middle of the 4K picture for each magnification. */
static void test_zoom_crop()
{
    for (unsigned tenths = 0; tenths <= 255; tenths++) {
        const struct ca_z1_crop c = ca_z1_zoom_crop(3840, 2160, tenths);
        assert(c.x % 16 == 0 && c.width % 16 == 0 && c.y % 2 == 0 && c.height % 2 == 0);
        assert(c.width >= 16 && c.height >= 2 && c.x + c.width <= 3840 && c.y + c.height <= 2160);
        if (tenths <= CA_Z1_ZOOM_NONE) {
            assert(c.x == 0 && c.y == 0 && c.width == 3840 && c.height == 2160);
            continue;
        }
        /* Centred, 16:9 to within a row, never larger for more zoom. */
        assert(abs((int)(2 * c.x + c.width) - 3840) <= 16 && abs((int)(2 * c.y + c.height) - 2160) <= 2);
        assert(abs((int)(c.height * 16) - (int)(c.width * 9)) <= 16);
        assert(c.width <= ca_z1_zoom_crop(3840, 2160, tenths - 1).width);
        if (tenths <= ZOOM_MAX_TENTHS) {
            const double zoom = 3840.0 / c.width, wanted = tenths / 10.0;
            assert(fabs(zoom - wanted) / wanted <= 0.02 && c.width >= 480);
        }
    }
    const struct ca_z1_crop two = ca_z1_zoom_crop(3840, 2160, 20), eight = ca_z1_zoom_crop(3840, 2160, 80);
    assert(two.x == 960 && two.y == 540 && two.width == 1920 && two.height == 1080);
    assert(eight.x == 1680 && eight.y == 944 && eight.width == 480 && eight.height == 270);
    assert(ZOOM_MAX_TENTHS == 80);
}

static void zoom_reset()
{
    atomic_store(&zoom_want, CA_Z1_ZOOM_NONE);
    atomic_store(&zoom_sequence, 0U);
    atomic_store(&zoom_error, 0);
    zoom_ready = zoom_ivps = zoom_full = false;
    zoom_pool = AX_INVALID_POOLID;
    zoom_failures = zoom_shortages = zoom_misses = 0;
    zoom_told = CA_Z1_ZOOM_NONE;
    zoom_told_sequence = 0;
    zoom_told_error = 0;
}
static void ask_zoom(uint32_t sequence, uint8_t tenths, uint8_t reserved = 0)
{
    const struct ca_z1_zoom_request request = {sequence, tenths, CA_Z1_NATIVE_ZOOM_KIND, {reserved, 0}};
    send_request(&request);
}
static bool is_zoom(const sent_message &m, unsigned tenths, uint64_t sequence, uint32_t error)
{
    return m.header.magic == CA_Z1_NATIVE_ZOOM_MAGIC && !m.header.size && m.header.stream == tenths &&
           m.header.pts == sequence && m.header.key == error;
}

/* Requests on the overlay's socket, only from a helper that can zoom. */
static void test_zoom_requests()
{
    no_ivps = true;
    assert(!zoom_open() && !zoom_crop_resize);
    no_ivps = false;
    assert(zoom_open() && zoom_crop_resize == crop_resize);
    zoom_reset();
    ask_zoom(5, 20);
    assert(atomic_load(&zoom_want) == 20 && atomic_load(&zoom_sequence) == 5);
    /* Malformed requests change nothing. */
    ask_zoom(0, 30);
    ask_zoom(6, CA_Z1_ZOOM_NONE - 1);
    ask_zoom(6, ZOOM_MAX_TENTHS + 1);
    ask_zoom(6, 30, 1);
    assert(atomic_load(&zoom_want) == 20 && atomic_load(&zoom_sequence) == 5 && !atomic_load(&zoom_error));
    ask_zoom(7, ZOOM_MAX_TENTHS);
    assert(atomic_load(&zoom_want) == ZOOM_MAX_TENTHS && atomic_load(&zoom_sequence) == 7);
    ask_zoom(8, CA_Z1_ZOOM_NONE);
    assert(atomic_load(&zoom_want) == CA_Z1_ZOOM_NONE && atomic_load(&zoom_sequence) == 8);
    /* Photo and overlay requests still reach their own. */
    const unsigned overlay = atomic_load(&overlay_request);
    const struct ca_z1_overlay_request on = {9, 1, {CA_Z1_NATIVE_OVERLAY_VERSION, 0, 0}};
    send_request(&on);
    assert(atomic_load(&overlay_request) == (((overlay & ~1U) + 2U) | 1U) && atomic_load(&zoom_sequence) == 8);
    const struct ca_z1_overlay_request off = {10, 0, {CA_Z1_NATIVE_OVERLAY_VERSION, 0, 0}};
    send_request(&off);
    assert(!(atomic_load(&overlay_request) & 1U));
    /* Without IVPS a zoom fails at once; 1x is still answered. */
    zoom_crop_resize = NULL;
    ask_zoom(11, 20);
    assert(atomic_load(&zoom_error) == ENOTSUP && atomic_load(&zoom_want) == CA_Z1_ZOOM_NONE &&
           atomic_load(&zoom_sequence) == 11);
    zoom_crop_resize = crop_resize;
    zoom_reset();
}

static AX_VIDEO_FRAME_S uhd_frame(uint64_t pts)
{
    AX_VIDEO_FRAME_S v = {};
    v.u32Width = 3840;
    v.u32Height = 2160;
    v.u32PicStride[0] = 3840;
    v.enImgFormat = AX_YUV420_SEMIPLANAR;
    v.u64PhyAddr[0] = 0x3000000ULL;
    v.u64PTS = pts;
    v.u64SeqNum = pts / 1000U;
    v.u64PrivateData = 0x1234;  /* a VIN frame's own, never given to the live encoder */
    return v;
}

/* The 4K worker's crops, the mailbox and the failures that turn zoom off. */
static void test_zoom_produce()
{
    zoom_reset();
    const unsigned inits = ivps_inits, releases = zoom_releases, crops_before = crops;
    AX_VIDEO_FRAME_S v = uhd_frame(1000000);
    zoom_produce(&v);
    assert(crops == crops_before && ivps_inits == inits && !zoom_full && !zoom_ready);
    /* 2x: IVPS and the pool start, and the middle quarter fills a 1080p block. */
    atomic_store(&zoom_want, 20U);
    zoom_produce(&v);
    assert(ivps_inits == inits + 1 && zoom_ready && zoom_ivps && zoom_pool == ZOOM_POOL && crops == crops_before + 1);
    assert(created_pool.BlkSize == ZOOM_BLOCK_BYTES && created_pool.BlkCnt == ZOOM_BLOCKS &&
           created_pool.CacheMode == POOL_CACHE_MODE_NONCACHE);
    assert(crop_source.s16OffsetLeft == 960 && crop_source.s16OffsetTop == 540 &&
           crop_source.s16OffsetRight == 2880 && crop_source.s16OffsetBottom == 1620);
    assert(crop_source.u64PhyAddr[0] == 0x3000000ULL && crop_source.u32Width == 3840 && crop_source.u64PTS == 1000000);
    const AX_VIDEO_FRAME_S &d = crop_destination;
    assert(d.u32Width == 1920 && d.u32Height == 1080 && d.u32PicStride[0] == 1920 && d.u32PicStride[1] == 1920);
    assert(d.enImgFormat == AX_YUV420_SEMIPLANAR && d.enCompressMode == AX_COMPRESS_MODE_NONE);
    assert(d.u64PhyAddr[0] == ZOOM_ADDRESS(ZOOM_BLOCK) && d.u64PhyAddr[1] == ZOOM_ADDRESS(ZOOM_BLOCK) + 1920 * 1080);
    assert(d.u64VirAddr[0] == (AX_U64)(uintptr_t)zoom_memory && d.u32BlkId[0] == ZOOM_BLOCK);
    assert(d.u64PTS == 1000000 && d.u64SeqNum == 1000 && !d.u64PrivateData && d.u32FrameSize == ZOOM_FRAME_BYTES);
    /* The encoder's copy is the frame described, not what the call left. */
    assert(zoom_full && zoom_mailbox.block == ZOOM_BLOCK && zoom_mailbox.tenths == 20);
    assert(!zoom_mailbox.info.stVFrame.u64PrivateData && !zoom_mailbox.info.stVFrame.s16OffsetRight &&
           zoom_mailbox.info.stVFrame.u64PhyAddr[0] == ZOOM_ADDRESS(ZOOM_BLOCK));
    /* A frame not taken is replaced, its block returned. */
    v = uhd_frame(1033333);
    zoom_produce(&v);
    assert(zoom_mailbox.block == ZOOM_BLOCK + 1 && zoom_blocks_out() == 1 && zoom_releases == releases + 1);
    /* The live worker takes the newest; then it waits, in vain. */
    struct zoom_frame z;
    assert(zoom_take(&z) && z.block == ZOOM_BLOCK + 1 && z.info.stVFrame.u64PTS == 1033333 && !zoom_full);
    uint64_t start = mono_ms();
    assert(!zoom_take(&z) && mono_ms() - start >= ZOOM_WAIT_MS);
    pool_release(ZOOM_BLOCK + 1);  /* as the live worker does after SendFrame */
    atomic_store(&zoom_want, 80U);
    zoom_produce(&v);
    assert(crop_source.s16OffsetLeft == 1680 && crop_source.s16OffsetRight == 2160 &&
           crop_source.s16OffsetTop == 944 && crop_source.s16OffsetBottom == 1214 && zoom_mailbox.tenths == 80);
    zoom_discard();
    assert(zoom_blocks_out() == 0 && !zoom_full);
    /* No free block: no frame this time, which is no failure. */
    zoom_pool_empty = true;
    zoom_produce(&v);
    assert(!zoom_full && !atomic_load(&zoom_error) && zoom_shortages == 1);
    zoom_pool_empty = false;
    /* A failed crop returns its block; three in a row turn zoom off. */
    crop_results = {NOT_PERMITTED, NOT_PERMITTED};
    zoom_produce(&v);
    zoom_produce(&v);
    assert(!zoom_full && !atomic_load(&zoom_error) && zoom_blocks_out() == 0 && zoom_failures == 2);
    zoom_produce(&v);
    assert(zoom_full && zoom_failures == 0);
    zoom_discard();
    crop_results = {NOT_PERMITTED, NOT_PERMITTED, NOT_PERMITTED};
    for (unsigned i = 0; i < ZOOM_FAILURES; i++) zoom_produce(&v);
    assert(atomic_load(&zoom_error) == EIO && atomic_load(&zoom_want) == CA_Z1_ZOOM_NONE && zoom_blocks_out() == 0);
    /* Off: nothing more is tried, and the live worker is not kept waiting. */
    const unsigned crops_off = crops;
    atomic_store(&zoom_want, 20U);
    zoom_produce(&v);
    assert(crops == crops_off);
    start = mono_ms();
    assert(!zoom_take(&z) && mono_ms() - start < ZOOM_WAIT_MS);
    /* IVPS that will not start, or no room for the pool: zoom off. */
    zoom_reset();
    ivps_init_result = NOT_PERMITTED;
    atomic_store(&zoom_want, 20U);
    zoom_produce(&v);
    assert(atomic_load(&zoom_error) == EIO && !zoom_ivps && !zoom_ready);
    ivps_init_result = 0;
    zoom_reset();
    pool_create_fails = true;
    atomic_store(&zoom_want, 20U);
    zoom_produce(&v);
    assert(atomic_load(&zoom_error) == ENOMEM && zoom_ivps && !zoom_ready);
    pool_create_fails = false;
    const unsigned deinits = ivps_deinits;
    zoom_close();
    assert(ivps_deinits == deinits + 1 && !zoom_ivps);
    /* The once-a-second report: the crops' average time; too slow turns zoom off. */
    zoom_reset();
    zoom_crops = 0;
    zoom_crop_us = 0;
    atomic_store(&zoom_want, 20U);
    char report[24];
    zoom_report(report, sizeof(report));
    assert(!*report);
    for (unsigned i = 0; i < 10; i++) zoom_produce(&v);
    zoom_report(report, sizeof(report));
    assert(!strncmp(report, " crop_ms=0.", 11) && !atomic_load(&zoom_error) && !zoom_crops && !zoom_crop_us);
    crop_sleep_us = ZOOM_SLOW_US + 5000U;
    for (unsigned i = 0; i < 9; i++) zoom_produce(&v);
    zoom_report(report, sizeof(report));
    assert(!atomic_load(&zoom_error));  /* too few to judge */
    for (unsigned i = 0; i < 10; i++) zoom_produce(&v);
    zoom_report(report, sizeof(report));
    crop_sleep_us = 0;
    assert(atomic_load(&zoom_error) == ETIME && atomic_load(&zoom_want) == CA_Z1_ZOOM_NONE);
    zoom_discard();
    assert(zoom_blocks_out() == 0);
    /* A frame the engine cannot crop. */
    zoom_reset();
    atomic_store(&zoom_want, 20U);
    v.enCompressMode = (AX_COMPRESS_MODE_E)1;
    zoom_produce(&v);
    assert(atomic_load(&zoom_error) == ENOTSUP && !zoom_full);
    zoom_reset();
}

/* What camera-app is told, and when. */
static void test_zoom_tell()
{
    zoom_reset();
    FILE *out = tmpfile();
    assert(zoom_tell(out, CA_Z1_ZOOM_NONE) && read_messages(out).empty());
    /* Asked for 2x: frames of the whole picture do not answer; the first at 2x does. */
    atomic_store(&zoom_sequence, 4U);
    atomic_store(&zoom_want, 20U);
    assert(zoom_tell(out, CA_Z1_ZOOM_NONE) && read_messages(out).empty());
    assert(zoom_tell(out, 20U) && zoom_tell(out, 20U));
    auto messages = read_messages(out);
    assert(messages.size() == 1 && is_zoom(messages[0], 20, 4, 0));
    /* Asked for 3x while 2x frames are still coming. */
    atomic_store(&zoom_sequence, 5U);
    atomic_store(&zoom_want, 30U);
    assert(zoom_tell(out, 20U) && zoom_tell(out, 30U) && zoom_tell(out, 30U));
    messages = read_messages(out);
    assert(messages.size() == 2 && is_zoom(messages[1], 30, 5, 0));
    /* Asked again for the zoom it has: answered all the same. */
    atomic_store(&zoom_sequence, 6U);
    assert(zoom_tell(out, 30U));
    messages = read_messages(out);
    assert(messages.size() == 3 && is_zoom(messages[2], 30, 6, 0));
    /* Zoom fails: the whole picture again, said once; a later request is
     * answered with the failure. */
    zoom_fail(EIO);
    assert(zoom_tell(out, CA_Z1_ZOOM_NONE) && zoom_tell(out, CA_Z1_ZOOM_NONE));
    messages = read_messages(out);
    assert(messages.size() == 4 && is_zoom(messages[3], 10, 0, EIO));
    ask_zoom(7, 20);
    assert(atomic_load(&zoom_want) == CA_Z1_ZOOM_NONE);
    assert(zoom_tell(out, CA_Z1_ZOOM_NONE) && zoom_tell(out, CA_Z1_ZOOM_NONE));
    messages = read_messages(out);
    assert(messages.size() == 5 && is_zoom(messages[4], 10, 7, EIO));
    fclose(out);
    /* camera-app gone. */
    zoom_reset();
    atomic_store(&zoom_sequence, 8U);
    FILE *closed = fopen("/dev/null", "r");
    assert(closed && !zoom_tell(closed, CA_Z1_ZOOM_NONE));
    fclose(closed);
    zoom_reset();
}

/* Both workers running: the live stream is all crops of the 4K frames, told
 * before its first frame, and every block and frame goes back. */
static void zoom_run(FILE *out, unsigned live_frames, bool with_uhd)
{
    struct encoder_worker live = {}, uhd = {};
    live.channel = 0;
    live.limit = live_frames;
    live.out = out;
    live.framed = true;
    uhd.channel = 1;
    uhd.limit = ~0U;
    uhd.out = out;
    uhd.framed = true;
    vin_pace_us = 2000;
    std::thread uhd_thread;
    if (with_uhd) uhd_thread = std::thread([&] { encode(&uhd); });
    encode(&live);
    stopped = true;
    if (with_uhd) uhd_thread.join();
    stopped = false;
    vin_pace_us = 0;
    assert(!live.failed && !uhd.failed && live.frames == live_frames);
}
static void test_zoom_stream()
{
    char path[] = "/tmp/z2mini-soc-XXXXXX";
    make_soc_file(path);
    zoom_reset();
    channel_blocks[0].clear();
    const unsigned luma_reads = zoomed_luma_reads;
    FILE *out = tmpfile();
    ask_zoom(12, 20);
    zoom_run(out, 12, true);
    zoom_close();
    assert(zoom_blocks_out() == 0 && zoom_most_out <= ZOOM_BLOCKS);
    assert(vin_releases[0] == vin_gets[0] && vin_releases[1] == vin_gets[1]);
    assert(channel_blocks[0].size() == 12);
    for (AX_BLK block : channel_blocks[0]) assert(zoom_block(block));
    assert(zoomed_luma_reads - luma_reads == 6);
    auto messages = read_messages(out);
    size_t told = messages.size(), first = messages.size();
    for (size_t i = 0; i < messages.size(); i++) {
        if (told == messages.size() && messages[i].header.magic == CA_Z1_NATIVE_ZOOM_MAGIC) told = i;
        if (first == messages.size() && messages[i].header.magic == CA_Z1_NATIVE_MAGIC && messages[i].header.stream == 0)
            first = i;
    }
    assert(told < first && first < messages.size() && is_zoom(messages[told], 20, 12, 0));
    fclose(out);

    /* The engine fails: the live stream goes on with its own frames, at most one
     * frame lost, and camera-app learns why. */
    zoom_reset();
    channel_blocks[0].clear();
    crop_results = {NOT_PERMITTED, NOT_PERMITTED, NOT_PERMITTED};
    out = tmpfile();
    ask_zoom(13, 30);
    zoom_run(out, 8, true);
    zoom_close();
    assert(atomic_load(&zoom_error) == EIO && zoom_blocks_out() == 0 && crop_results.empty());
    assert(channel_blocks[0].size() == 8);
    for (AX_BLK block : channel_blocks[0]) assert(!zoom_block(block));
    messages = read_messages(out);
    unsigned failures = 0;
    for (const auto &m : messages)
        if (m.header.magic == CA_Z1_NATIVE_ZOOM_MAGIC) failures += is_zoom(m, 10, 13, EIO);
    assert(failures == 1);
    fclose(out);

    /* No 4K frames: after ZOOM_MISSES waits the live stream goes on whole. */
    zoom_reset();
    zoom_ready = true;
    zoom_pool = ZOOM_POOL;
    channel_blocks[0].clear();
    out = tmpfile();
    ask_zoom(14, 20);
    const unsigned skipped_before = vin_gets[1];
    const uint64_t start = mono_ms();
    zoom_run(out, 3, false);
    assert(mono_ms() - start >= (ZOOM_MISSES - 1) * ZOOM_WAIT_MS);
    assert(atomic_load(&zoom_error) == ETIMEDOUT && vin_gets[1] - skipped_before == ZOOM_MISSES + 2);
    assert(channel_blocks[0].size() == 3 && vin_releases[1] == vin_gets[1]);
    messages = read_messages(out);
    const auto said = std::find_if(messages.begin(), messages.end(), [](const sent_message &m) {
        return m.header.magic == CA_Z1_NATIVE_ZOOM_MAGIC || m.header.magic == CA_Z1_NATIVE_MAGIC;
    });
    assert(said != messages.end() && is_zoom(*said, 10, 14, ETIMEDOUT));
    fclose(out);
    zoom_reset();
    unlink(path);
}

int main(void)
{
    setbuf(stdout, NULL);
    snprintf(test_isp_log, sizeof(test_isp_log), "/tmp/z2-capture-isp-%d.log", (int)getpid());
    snprintf(test_isp_before, sizeof(test_isp_before), "/tmp/z2-capture-isp-%d-before.log", (int)getpid());
    snprintf(test_stage_mark, sizeof(test_stage_mark), "/tmp/z2-capture-isp-%d-stage", (int)getpid());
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
    test_isp_trace();
    test_luma_stats();
    test_zoom_crop();
    test_zoom_requests();
    test_zoom_produce();
    test_zoom_tell();
    test_zoom_stream();
    static_assert(APCAM_SOC_STOP_MC == 80000 && APCAM_SOC_START_MAX_MC == 75000, "the Z2-Mini's SoC limits");
    puts("PASS Z2-Mini capture: clock-change waits, cached tracking read, thermal frames, encoder and frame spacing, "
         "4K at 15 fps, 4K and thermal photos, the ISP start-up trace with RLTM and Dehaze switched through their own settings, "
         "brightness statistics and lines, "
         "zoom crops, requests, failures and the zoomed live stream");
    return 0;
}
