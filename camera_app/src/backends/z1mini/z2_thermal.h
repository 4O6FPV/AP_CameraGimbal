/* XFRobot Z2-Mini USB thermal core (04b4:f7f7, product string "Mars").
 *
 * Shared by the native capture helper, the thermal dump tool
 * (tools/z2mini_thermal_dump.c), camera-app and their host tests, so the code
 * is plain C that also compiles as C++.
 *
 * Each bulk transfer from endpoint 0x81 is one frame of 193 rows of 512
 * little-endian 16-bit words, with no driver commands needed to start it:
 *   rows 0-191, words 0-255    the 256x192 raw detector image (14-bit counts)
 *   rows 0-191, words 256-511  the core's own 8-bit picture, as UYVY: grey,
 *                              so every even byte is 128 and the odd bytes
 *                              are the picture (hot is bright)
 *   row 192                    status, starting 0xaa 0x55; it reports the
 *                              centre, highest, lowest and mean counts and a
 *                              seconds counter, but no calibration
 * A transfer of any other length is a partial frame: skip it. The first frame
 * after the device is opened can be corrupt, so skip that one too.
 */
#ifndef CA_Z2_THERMAL_H
#define CA_Z2_THERMAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define CA_Z2_THERMAL_VID 0x04b4U
#define CA_Z2_THERMAL_PID 0xf7f7U
#define CA_Z2_THERMAL_EP_FRAMES 0x81U
#define CA_Z2_THERMAL_EP_REPLIES 0x83U
#define CA_Z2_THERMAL_EP_COMMANDS 0x02U
#define CA_Z2_THERMAL_WIDTH 256U           /* each half, in pixels */
#define CA_Z2_THERMAL_HEIGHT 192U
#define CA_Z2_THERMAL_ROW_BYTES (CA_Z2_THERMAL_WIDTH * 2U * 2U)
#define CA_Z2_THERMAL_FRAME_BYTES (CA_Z2_THERMAL_ROW_BYTES * (CA_Z2_THERMAL_HEIGHT + 1U))
/* Status row words (little-endian 16-bit), as observed on the bench. */
#define CA_Z2_THERMAL_STATUS_CENTRE 20U

/* camera-app keeps the time of the latest thermal frame in monotonic
 * milliseconds that wrap at 32 bits, with 0 for no frame yet: the frame's own
 * millisecond, with 1 in place of 0. */
static inline unsigned ca_z2_thermal_frame_stamp(unsigned now_ms) { return now_ms ? now_ms : 1U; }

/* Whether that frame came within window_ms of now_ms. A frame at 0 is stamped
 * 1, a millisecond ahead: that age counts as none. */
static inline bool ca_z2_thermal_frame_recent(unsigned stamp, unsigned now_ms, unsigned window_ms)
{
    const unsigned age = now_ms - stamp;
    return stamp && (age <= window_ms || age == ~0U);
}

struct ca_z2_thermal_interface {
    int number;
    unsigned endpoints;     /* bit 0: 0x81, bit 1: 0x83, bit 2: 0x02 */
    unsigned max_packet;    /* endpoint 0x81 */
};

/* Parse usbfs descriptors (device descriptor, then configurations). Returns 1
 * for the thermal core with its three-endpoint interface, 0 for another
 * device, -1 for malformed descriptors. */
static inline int ca_z2_thermal_parse_descriptors(const uint8_t *d, size_t length,
                                                  unsigned *vid, unsigned *pid,
                                                  struct ca_z2_thermal_interface *found)
{
    if (length < 18 || d[0] < 18 || d[1] != 1) return -1;
    *vid = d[8] | (unsigned)d[9] << 8;
    *pid = d[10] | (unsigned)d[11] << 8;
    if (*vid != CA_Z2_THERMAL_VID || *pid != CA_Z2_THERMAL_PID) return 0;
    struct ca_z2_thermal_interface current = {-1, 0, 0};
    found->number = -1;
    for (size_t at = d[0]; at + 2 <= length;) {
        unsigned size = d[at], type = d[at + 1];
        if (size < 2 || at + size > length) return -1;
        if (type == 4 && size >= 9) {               /* interface */
            if (current.number >= 0 && current.endpoints == 7 && found->number < 0) *found = current;
            current.number = d[at + 2];
            current.endpoints = 0;
            current.max_packet = 0;
            if (d[at + 4] != 3) current.number = -2;  /* the stock driver wants three endpoints */
        } else if (type == 5 && size >= 7 && current.number >= 0) {   /* endpoint */
            unsigned address = d[at + 2];
            if (address == CA_Z2_THERMAL_EP_FRAMES) {
                current.endpoints |= 1;
                current.max_packet = (d[at + 4] | (unsigned)d[at + 5] << 8) & 0x7ff;
            } else if (address == CA_Z2_THERMAL_EP_REPLIES) current.endpoints |= 2;
            else if (address == CA_Z2_THERMAL_EP_COMMANDS) current.endpoints |= 4;
        }
        at += size;
    }
    if (current.number >= 0 && current.endpoints == 7 && found->number < 0) *found = current;
    return found->number >= 0 ? 1 : -1;
}

static inline unsigned ca_z2_thermal_status_word(const uint8_t *frame, unsigned word)
{
    const uint8_t *status = frame + (size_t)CA_Z2_THERMAL_HEIGHT * CA_Z2_THERMAL_ROW_BYTES;
    return status[2 * word] | (unsigned)status[2 * word + 1] << 8;
}

/* A complete transfer whose last row is the status row. */
static inline bool ca_z2_thermal_frame_valid(const uint8_t *frame, size_t length)
{
    return frame && length == CA_Z2_THERMAL_FRAME_BYTES &&
           ca_z2_thermal_status_word(frame, 0) == 0x55aaU;
}

/* The core's 8-bit picture at (x, y). */
static inline uint8_t ca_z2_thermal_pixel(const uint8_t *frame, unsigned x, unsigned y)
{
    return frame[(size_t)y * CA_Z2_THERMAL_ROW_BYTES + CA_Z2_THERMAL_WIDTH * 2U + 2U * x + 1U];
}

/* The raw detector count at (x, y). */
static inline unsigned ca_z2_thermal_raw(const uint8_t *frame, unsigned x, unsigned y)
{
    const uint8_t *word = frame + (size_t)y * CA_Z2_THERMAL_ROW_BYTES + 2U * x;
    return word[0] | (unsigned)word[1] << 8;
}

/* Bytes of one width x height NV12 picture (both even). */
static inline size_t ca_z2_thermal_nv12_bytes(unsigned width, unsigned height)
{
    return (size_t)width * height * 3U / 2U;
}

/* Scale the core's 8-bit picture to an NV12 picture of width x height (even,
 * at most 4096) with bilinear filtering, as limited-range grey (white hot).
 * rotate turns it 180 degrees. scratch holds CA_Z2_THERMAL_HEIGHT * width
 * bytes. */
static inline void ca_z2_thermal_nv12(const uint8_t *frame, bool rotate, unsigned width,
                                      unsigned height, uint8_t *nv12, uint8_t *scratch)
{
    enum { W = CA_Z2_THERMAL_WIDTH, H = CA_Z2_THERMAL_HEIGHT };
    uint8_t levels[256];
    for (unsigned v = 0; v < 256; v++) levels[v] = (uint8_t)(16U + (v * 219U + 127U) / 255U);
    /* Source positions of pixel centres in 1/256 pixel: (i + 0.5) * W / width - 0.5. */
    uint16_t x0[4096];
    uint8_t xw[4096];
    for (unsigned x = 0; x < width; x++) {
        long position = (long)(((2L * x + 1) * W * 256L) / (2L * width)) - 128;
        if (position < 0) position = 0;
        if (position > (long)(W - 1) * 256) position = (long)(W - 1) * 256;
        x0[x] = (uint16_t)(position >> 8);
        xw[x] = (uint8_t)(position & 255);
    }
    /* Horizontal pass: each source row, in display orientation. */
    for (unsigned y = 0; y < H; y++) {
        const unsigned sy = rotate ? H - 1 - y : y;
        uint8_t row[W];
        for (unsigned x = 0; x < W; x++)
            row[x] = ca_z2_thermal_pixel(frame, rotate ? W - 1 - x : x, sy);
        uint8_t *out = scratch + (size_t)y * width;
        for (unsigned x = 0; x < width; x++) {
            const unsigned a = row[x0[x]], b = row[x0[x] + (x0[x] + 1U < W)], w = xw[x];
            out[x] = (uint8_t)((a * (256U - w) + b * w + 128U) >> 8);
        }
    }
    /* Vertical pass into the luma plane. */
    for (unsigned y = 0; y < height; y++) {
        long position = (long)(((2L * y + 1) * H * 256L) / (2L * height)) - 128;
        if (position < 0) position = 0;
        if (position > (long)(H - 1) * 256) position = (long)(H - 1) * 256;
        const unsigned y0 = (unsigned)(position >> 8), w = (unsigned)(position & 255);
        const uint8_t *a = scratch + (size_t)y0 * width;
        const uint8_t *b = scratch + (size_t)(y0 + (y0 + 1U < H)) * width;
        uint8_t *out = nv12 + (size_t)y * width;
        for (unsigned x = 0; x < width; x++)
            out[x] = levels[(a[x] * (256U - w) + b[x] * w + 128U) >> 8];
    }
    memset(nv12 + (size_t)width * height, 128, (size_t)width * height / 2U);
}

#endif
