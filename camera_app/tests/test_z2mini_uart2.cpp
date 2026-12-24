/* Z2-Mini UART2 relay framing (src/backends/z1mini/z2_uart2.h): CRC, the frame
 * the stock application sends, the receive parser and the packet splitter. */
#include "z2_uart2.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vector>

struct received {
    unsigned type;
    std::vector<uint8_t> data;
};

/* A frame as the controller sends it: A5 C3, type and length, data, CRC. */
static std::vector<uint8_t> controller_frame(unsigned type, const std::vector<uint8_t> &data)
{
    const size_t n = data.size();
    std::vector<uint8_t> frame = {0xa5, 0xc3, (uint8_t)(type | (n & 3U) << 6), (uint8_t)(n >> 2)};
    frame.insert(frame.end(), data.begin(), data.end());
    uint16_t crc = ca_z2_uart2_crc(frame.data(), frame.size());
    frame.push_back((uint8_t)(crc >> 8));
    frame.push_back((uint8_t)crc);
    return frame;
}

static std::vector<received> feed(struct ca_z2_uart2_parser *parser, const std::vector<uint8_t> &bytes,
                                  size_t step)
{
    std::vector<received> out;
    for (size_t i = 0; i < bytes.size(); i += step) {
        size_t n = bytes.size() - i < step ? bytes.size() - i : step;
        ca_z2_uart2_feed(parser, bytes.data() + i, n, [&](unsigned type, const uint8_t *p, size_t length) {
            out.push_back({type, std::vector<uint8_t>(p, p + length)});
        });
    }
    return out;
}

static std::vector<uint8_t> pattern(size_t n, uint8_t seed)
{
    std::vector<uint8_t> data(n);
    for (size_t i = 0; i < n; i++) data[i] = (uint8_t)(seed + i * 7U);
    return data;
}

int main()
{
    /* CRC-16/XMODEM check value. */
    assert(ca_z2_uart2_crc((const uint8_t *)"123456789", 9) == 0x31c3);

    /* What comm_end_send writes for a MAVLink heartbeat (MAVLink 2, 21 bytes). */
    const uint8_t heartbeat[21] = {0xfd, 0x09, 0x00, 0x00, 0x05, 0x01, 0x64, 0x00, 0x00, 0x00, 0x00,
                                   0x00, 0x00, 0x00, 0x1e, 0x00, 0x00, 0x04, 0x03, 0x8c, 0x55};
    uint8_t frame[CA_Z2_UART2_PAYLOAD_MAX + 8U];
    size_t length = ca_z2_uart2_encode(heartbeat, sizeof(heartbeat), frame, sizeof(frame));
    assert(length == 29);
    const uint8_t header[6] = {0x5a, 0x3c, 0x00, 0x20, 0x41, 0x05}; /* 21 = 1 | 5 << 2 */
    assert(memcmp(frame, header, sizeof(header)) == 0);
    assert(memcmp(frame + 6, heartbeat, sizeof(heartbeat)) == 0);
    assert(ca_z2_uart2_crc(frame, length) == 0);

    /* The 10-bit length: low two bits in byte 4 above the constant 1, the rest in byte 5. */
    for (size_t n : {0U, 1U, 2U, 3U, 4U, 255U, 279U, 280U}) {
        std::vector<uint8_t> data = pattern(n, 3);
        length = ca_z2_uart2_encode(data.data(), n, frame, sizeof(frame));
        assert(length == n + 8U);
        assert(frame[2] == 0 && frame[3] == 0x20 && (frame[4] & 0x3f) == 1);
        assert(((size_t)(frame[4] >> 6) | (size_t)frame[5] << 2) == n);
        assert(ca_z2_uart2_crc(frame, length) == 0);
    }
    {
        std::vector<uint8_t> data(281);
        assert(ca_z2_uart2_encode(data.data(), data.size(), frame, sizeof(frame)) == 0);
        assert(ca_z2_uart2_encode(data.data(), 10, frame, 17) == 0);
    }

    /* Parser: frames of each length and type arrive whole, however the bytes are split. */
    for (size_t step : {1U, 2U, 3U, 7U, 64U, 4096U}) {
        struct ca_z2_uart2_parser parser = {};
        std::vector<uint8_t> stream = {0x00, 0xa5, 0x11, 0xc3}; /* noise, a false start */
        std::vector<received> expected;
        for (size_t n : {0U, 1U, 2U, 3U, 21U, 255U, 505U}) {
            unsigned type = n == 255U ? 3U : 0U;
            std::vector<uint8_t> data = pattern(n, (uint8_t)n);
            std::vector<uint8_t> bytes = controller_frame(type, data);
            stream.insert(stream.end(), bytes.begin(), bytes.end());
            expected.push_back({type, data});
        }
        std::vector<received> got = feed(&parser, stream, step);
        assert(got.size() == expected.size());
        for (size_t i = 0; i < got.size(); i++) {
            assert(got[i].type == expected[i].type);
            assert(got[i].data == expected[i].data);
        }
        assert(parser.frames == expected.size() && parser.crc_errors == 0);
    }

    /* A repeated A5 still starts a frame; a bad CRC drops one frame only. */
    {
        struct ca_z2_uart2_parser parser = {};
        std::vector<uint8_t> good = controller_frame(0, pattern(9, 1));
        std::vector<uint8_t> bad = controller_frame(0, pattern(9, 2));
        bad[8] ^= 0x40;
        std::vector<uint8_t> stream = {0xa5};
        stream.insert(stream.end(), good.begin(), good.end());
        stream.insert(stream.end(), bad.begin(), bad.end());
        stream.insert(stream.end(), good.begin(), good.end());
        std::vector<received> got = feed(&parser, stream, 5);
        assert(got.size() == 2 && parser.crc_errors == 1);
        assert(got[0].data == pattern(9, 1) && got[1].data == pattern(9, 1));
    }

    /* A header announcing 512 bytes or more is not a frame: the parser looks for the next one. */
    {
        struct ca_z2_uart2_parser parser = {};
        std::vector<uint8_t> stream = {0xa5, 0xc3, (uint8_t)(0U | (506U & 3U) << 6), (uint8_t)(506U >> 2)};
        std::vector<uint8_t> good = controller_frame(0, pattern(30, 9));
        stream.insert(stream.end(), good.begin(), good.end());
        std::vector<received> got = feed(&parser, stream, 1);
        assert(got.size() == 1 && got[0].data == pattern(30, 9));
    }

    /* Splitter: whole MAVLink 1 and 2 packets (signed too), runs of other bytes. */
    {
        uint8_t v1[8 + 9] = {0xfe, 9};
        uint8_t v2[12 + 9] = {0xfd, 9, 0};
        uint8_t signed_v2[12 + 13 + 255] = {0xfd, 255, 1};
        assert(ca_z2_uart2_chunk(v1, sizeof(v1)) == sizeof(v1));
        assert(ca_z2_uart2_chunk(v1, sizeof(v1) - 1) == 0);
        assert(ca_z2_uart2_chunk(v2, 2) == 0);
        assert(ca_z2_uart2_chunk(v2, sizeof(v2)) == sizeof(v2));
        assert(ca_z2_uart2_chunk(signed_v2, sizeof(signed_v2)) == 280);
        assert(ca_z2_uart2_chunk(signed_v2, 279) == 0);
        const uint8_t other[] = {1, 2, 3, 0xfe, 9};
        assert(ca_z2_uart2_chunk(other, sizeof(other)) == 3);
        std::vector<uint8_t> noise(600, 0x55);
        assert(ca_z2_uart2_chunk(noise.data(), noise.size()) == CA_Z2_UART2_PAYLOAD_MAX);
        assert(ca_z2_uart2_chunk(noise.data(), 0) == 0);
    }

    puts("z2mini uart2 framing: ok");
    return 0;
}
