#ifndef CAMERA_APP_Z1MINI_AE_SPEED_H
#define CAMERA_APP_Z1MINI_AE_SPEED_H

/* How fast the Z2-Mini's auto exposure settles.
 *
 * The camera has no IMX415 tuning file (the AXERA configuration on it names
 * /opt/etc/imx415_sdr_3840x2160.bin, which is not there), so AE runs on the
 * sensor driver's own parameters. Video started overexposed and grainy and
 * took some 35 seconds to settle. AXERA's IPC demo for the AX620A sets a
 * faster convergence with AX_ISP_IQ_Get/SetAeParam: the AE state machine and
 * its four knee lists, AX_ISP_IQ_AE_TIME_SMOOTH_PARAM_T.
 *
 * The camera's ISP libraries are a 2023 build, newer than the public AX620A
 * headers (V0.31). Writing that block at the header's offset stopped video,
 * and what was read there fits a block that sits 4 bytes or more further on.
 * So the parameter block is used as the library returns it, the speed block is
 * looked for at its end (its place in the header) and checked, and only a
 * single well-formed candidate is changed: nothing else in the block. */

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace z2_ae {

constexpr unsigned KNEES = 16;
/* One knee list: luma differences (U9.10, ascending), and for each the step
 * and speed-down factors (U1.10) and frames to skip. */
struct Knees {
    uint32_t count;
    uint32_t luma[KNEES];
    uint32_t step[KNEES];
    uint32_t down[KNEES];
    uint32_t skip[KNEES];
};
/* AX_ISP_IQ_AE_TIME_SMOOTH_PARAM_T: the state machine (thresholds U4.10,
 * frame counts), then the fast-over, fast-under, slow-over and slow-under
 * knee lists. */
struct Speed {
    uint32_t to_fast_over, to_fast_under, to_slow_over, to_slow_under;
    uint32_t to_slow_frames, to_converged_frames;
    Knees list[4];
};
static_assert(sizeof(Speed) == 1064, "AX_ISP_IQ_AE_TIME_SMOOTH_PARAM_T has 266 words");
enum { FAST_OVER, FAST_UNDER, SLOW_OVER, SLOW_UNDER };

/* The public header's AX_ISP_IQ_AE_PARAM_T: its size, and the speed block's
 * offset, which is its last member. */
constexpr size_t HEADER_BLOCK = 9928;
constexpr size_t HEADER_SPEED = 8864;
/* The speed block is not taken more than this far from the header's place. */
constexpr size_t MAX_SHIFT = 1024;
/* Well-formed blocks this close to the candidate make its place uncertain. */
constexpr size_t NEIGHBOURS = 32;

/* The end of what a query wrote into buffers a and b, both of `capacity`
 * bytes, filled beforehand with fill_a and fill_b (which differ): a byte the
 * query wrote equal to one fill still differs from the other. */
inline size_t written(const uint8_t *a, const uint8_t *b, size_t capacity, uint8_t fill_a, uint8_t fill_b)
{
    size_t end = capacity;
    while (end && a[end - 1] == fill_a && b[end - 1] == fill_b) end--;
    return end;
}

inline Speed speed_at(const uint8_t *block, size_t offset)
{
    Speed speed;
    memcpy(&speed, block + offset, sizeof(speed));
    return speed;
}

/* Every word within the header's documented range, each list's used luma
 * differences ascending, and at least one list with two or more knees that
 * moves the exposure. */
inline bool well_formed(const Speed &s)
{
    if (s.to_fast_over > 0x2800 || s.to_fast_under > 0x2800 || s.to_slow_over > 0x2800 ||
        s.to_slow_under > 0x2800 || s.to_slow_frames > 10 || s.to_converged_frames > 10)
        return false;
    bool moves = false;
    for (const Knees &k : s.list) {
        if (k.count > KNEES) return false;
        for (unsigned i = 0; i < KNEES; i++)
            if (k.luma[i] > 0x40000 || k.step[i] > 0x400 || k.down[i] > 0x400 || k.skip[i] > 10) return false;
        for (unsigned i = 1; i < k.count; i++)
            if (k.luma[i] <= k.luma[i - 1]) return false;
        if (k.count >= 2)
            for (unsigned i = 0; i < k.count; i++)
                if (k.step[i]) moves = true;
    }
    return moves;
}

/* The speed block's offset in a parameter block of `size` bytes as the
 * library wrote it, or -1 with the reason. It is the block's last 1064 bytes,
 * or the 1064 before 4 bytes of padding; exactly one of those must be well
 * formed, with no other well-formed block within NEIGHBOURS bytes. */
inline long locate(const uint8_t *block, size_t size, const char **why)
{
    if (size % 4 || size < sizeof(Speed) + 8) {
        *why = "the parameter block's size is not a whole number of words";
        return -1;
    }
    long found = -1;
    for (size_t pad = 0; pad <= 4; pad += 4) {
        const size_t offset = size - sizeof(Speed) - pad;
        if (!well_formed(speed_at(block, offset))) continue;
        if (found >= 0) {
            *why = "both ends of the parameter block look like a speed block";
            return -1;
        }
        found = (long)offset;
    }
    if (found < 0) {
        *why = "the end of the parameter block is not a speed block";
        return -1;
    }
    for (long d = -(long)NEIGHBOURS; d <= (long)NEIGHBOURS; d += 4) {
        const long offset = found + d;
        if (!d || offset < 0 || (size_t)offset + sizeof(Speed) > size) continue;
        if (well_formed(speed_at(block, (size_t)offset))) {
            *why = "another speed-like block lies within 32 bytes";
            return -1;
        }
    }
    const long shift = found - (long)HEADER_SPEED;
    if (shift > (long)MAX_SHIFT || shift < -(long)MAX_SHIFT) {
        *why = "the speed block is more than 1024 bytes from the header's place";
        return -1;
    }
    *why = "";
    return found;
}

/* AXERA's values, from its AX620A IPC demo (app/IPCDemo/source/camera/
 * Camera.cpp, CCamera::UpdateAeForHotbalance); unused knees are zero. */
inline void axera(Speed &s)
{
    static const uint32_t fast_luma[] = {10240, 20480, 30720, 51200, 153600, 209920, 262144};
    static const uint32_t fast_over_step[] = {51, 51, 154, 307, 410, 614, 819};
    static const uint32_t fast_over_down[] = {0, 0, 0, 102, 102, 307, 410};
    static const uint32_t fast_under_step[] = {32, 32, 32, 102, 410, 410, 410};
    static const uint32_t fast_under_down[] = {0, 0, 0, 102, 102, 307, 307};
    static const uint32_t slow_luma[] = {5120, 10240, 15360, 20480, 25600, 30720, 262144};
    static const uint32_t slow_step[] = {20, 20, 20, 20, 20, 31, 154};
    static const uint32_t none[7] = {};
    constexpr unsigned n = sizeof(fast_luma) / sizeof(fast_luma[0]);
    s.to_fast_over = 3072;
    s.to_fast_under = 614;
    s.to_slow_over = 1024;
    s.to_slow_under = 307;
    s.to_slow_frames = 5;
    s.to_converged_frames = 5;
    const struct { const uint32_t *luma, *step, *down; } lists[4] = {
        {fast_luma, fast_over_step, fast_over_down},
        {fast_luma, fast_under_step, fast_under_down},
        {slow_luma, slow_step, none},
        {slow_luma, slow_step, none},
    };
    for (unsigned l = 0; l < 4; l++) {
        Knees &k = s.list[l];
        memset(&k, 0, sizeof(k));
        k.count = n;
        for (unsigned i = 0; i < n; i++) {
            k.luma[i] = lists[l].luma[i];
            k.step[i] = lists[l].step[i];
            k.down[i] = lists[l].down[i];
        }
    }
}

/* For the camera log: the state machine, then each list's knees, step
 * factors and the most frames it skips. */
inline void describe(const Speed &s, char *text, size_t size)
{
    static const char *const names[4] = {"fast-over", "fast-under", "slow-over", "slow-under"};
    int n = snprintf(text, size, "state machine %u/%u/%u/%u/%u/%u", (unsigned)s.to_fast_over,
                     (unsigned)s.to_fast_under, (unsigned)s.to_slow_over, (unsigned)s.to_slow_under,
                     (unsigned)s.to_slow_frames, (unsigned)s.to_converged_frames);
    for (unsigned l = 0; l < 4 && n >= 0 && (size_t)n < size; l++) {
        const Knees &k = s.list[l];
        const unsigned count = k.count < KNEES ? k.count : KNEES;
        uint32_t low = count ? UINT32_MAX : 0, high = 0, skip = 0;
        for (unsigned i = 0; i < count; i++) {
            if (k.step[i] < low) low = k.step[i];
            if (k.step[i] > high) high = k.step[i];
            if (k.skip[i] > skip) skip = k.skip[i];
        }
        n += snprintf(text + n, size - (size_t)n, "; %s %u knees, steps %.3f-%.3f, skip %u", names[l],
                      (unsigned)k.count, low / 1024.0, high / 1024.0, (unsigned)skip);
    }
}

}  // namespace z2_ae

#endif
