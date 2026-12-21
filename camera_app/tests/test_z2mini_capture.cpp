/* Exercise the native helper without AX hardware: waits that a clock change
 * ends early, the cached tracking read, and the Z2-Mini thermal encoder. */
#define main capture_main
#define dlsym test_dlsym
#include "../src/backends/z1mini/ax_capture.cpp"
#undef dlsym
#undef main
#include <assert.h>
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
static bool pool_empty;

static int next_result(std::vector<int> &results)
{
    if (results.empty()) return 0;
    const int result = results.front();
    results.erase(results.begin());
    return result;
}
static int send_frame(uintptr_t channel, uintptr_t frame, uintptr_t timeout, uintptr_t unused)
{
    (void)unused;
    assert(channel == THERMAL_CHANNEL && timeout == 1000);
    send_calls++;
    memcpy(&sent, reinterpret_cast<const void *>(frame), sizeof(sent));
    return next_result(send_results);
}
static int get_stream(uintptr_t channel, uintptr_t output, uintptr_t timeout, uintptr_t unused)
{
    (void)unused;
    assert(channel == THERMAL_CHANNEL && timeout == 1000);
    stream_calls++;
    const int result = next_result(stream_results);
    if (result) return result;
    auto *stream = reinterpret_cast<AX_VENC_STREAM_S *>(output);
    stream->stPack.pu8Addr = encoded;
    stream->stPack.u32Len = sizeof(encoded);
    stream->stPack.u64PTS = sent.stVFrame.u64PTS;
    return 0;
}
static int release_stream(uintptr_t channel, uintptr_t, uintptr_t, uintptr_t)
{
    assert(channel == THERMAL_CHANNEL);
    release_stream_calls++;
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

void *test_dlsym(void *handle, const char *name) noexcept
{
    (void)handle;
    static const struct { const char *name; void *function; } functions[] = {
        {"AX_VENC_SendFrame", reinterpret_cast<void *>(send_frame)},
        {"AX_VENC_GetStream", reinterpret_cast<void *>(get_stream)},
        {"AX_VENC_ReleaseStream", reinterpret_cast<void *>(release_stream)},
        {"AX_POOL_GetBlock", reinterpret_cast<void *>(pool_get)},
        {"AX_POOL_GetBlockVirAddr", reinterpret_cast<void *>(pool_address)},
        {"AX_POOL_Handle2PhysAddr", reinterpret_cast<void *>(pool_physical)},
        {"AX_POOL_ReleaseBlock", reinterpret_cast<void *>(pool_release)},
        {"AX_SYS_MmapCache", reinterpret_cast<void *>(map_cached)},
        {"AX_SYS_MinvalidateCache", reinterpret_cast<void *>(invalidate)},
        {"AX_SYS_Mmap", reinterpret_cast<void *>(map_uncached)},
        {"AX_SYS_Munmap", reinterpret_cast<void *>(unmap)},
    };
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

int main(void)
{
    setbuf(stdout, NULL);
    test_wait_again();
    test_luma();
    test_frames_and_pictures();
    test_thermal_encode();
    test_thermal_spacing();
    puts("PASS Z2-Mini capture: clock-change waits, cached tracking read, thermal frames, encoder and frame spacing");
    return 0;
}
