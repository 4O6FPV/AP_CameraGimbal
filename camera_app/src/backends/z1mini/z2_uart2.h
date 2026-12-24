#ifndef CA_Z2_UART2_H
#define CA_Z2_UART2_H
/* XFRobot Z2-Mini UART2: the pod's 3-pin "UART2" connector (GND, RX, TX at
 * 3.3 V), which the vendor manual gives for MAVLink and its private protocol.
 *
 * UART2 is not a Linux serial port. The gimbal controller owns it and relays
 * its bytes to Linux over /dev/ttyS4 at 921600 8N1, in frames that also carry
 * S.BUS, rangefinder and tracker data. This is the stock application's
 * framing (gb_control: user_usart_fun receives, comm_end_send sends MAVLink).
 * Both directions end in a CRC-16/XMODEM (polynomial 0x1021, initial value 0)
 * of everything before it, sent high byte first:
 *
 *   controller -> Linux   A5 C3 h0 h1 data[n] crc
 *       h0 bits 0-2: type (0 UART2 bytes, 1 tracker, 2 rangefinder, 3 S.BUS)
 *       n = h0 >> 6 | h1 << 2; a frame of 512 bytes or more is discarded
 *   Linux -> UART2        5A 3C 00 20 (01 | (n & 3) << 6) (n >> 2) data[n] crc
 *
 * The stock application sends each MAVLink packet in a frame of its own. */
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define CA_Z2_UART2_FRAME_MAX 512U
/* A signed MAVLink 2 packet; also the stock application's send buffer. */
#define CA_Z2_UART2_PAYLOAD_MAX 280U
#define CA_Z2_UART2_TYPE_DATA 0U

static inline uint16_t ca_z2_uart2_crc(const uint8_t *data, size_t length)
{
    uint16_t crc = 0;
    while (length--) {
        crc ^= (uint16_t)(*data++ << 8);
        for (unsigned bit = 0; bit < 8; bit++)
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
    }
    return crc;
}

/* One UART2 output frame for data[0..length); 0 if it does not fit. */
static inline size_t ca_z2_uart2_encode(const uint8_t *data, size_t length,
                                        uint8_t *frame, size_t size)
{
    if (length > CA_Z2_UART2_PAYLOAD_MAX || size < length + 8U) return 0;
    frame[0] = 0x5a;
    frame[1] = 0x3c;
    frame[2] = 0x00;
    frame[3] = 0x20;
    frame[4] = (uint8_t)(0x01U | (length & 3U) << 6);
    frame[5] = (uint8_t)(length >> 2);
    if (length) memcpy(frame + 6, data, length);
    uint16_t crc = ca_z2_uart2_crc(frame, length + 6U);
    frame[length + 6U] = (uint8_t)(crc >> 8);
    frame[length + 7U] = (uint8_t)crc;
    return length + 8U;
}

struct ca_z2_uart2_parser {
    uint8_t frame[CA_Z2_UART2_FRAME_MAX];
    size_t count, total;
    unsigned state; /* 0: A5, 1: C3, 2: rest of the frame */
    unsigned long frames, crc_errors;
};

/* Calls emit(type, data, length) for each received frame whose CRC is good. */
template <typename Emit>
static inline void ca_z2_uart2_feed(struct ca_z2_uart2_parser *parser,
                                    const uint8_t *data, size_t length, Emit emit)
{
    for (size_t i = 0; i < length; i++) {
        const uint8_t byte = data[i];
        if (parser->state == 0) {
            if (byte == 0xa5) parser->state = 1;
            continue;
        }
        if (parser->state == 1) {
            if (byte == 0xc3) {
                parser->frame[0] = 0xa5;
                parser->frame[1] = 0xc3;
                parser->count = 2;
                parser->total = CA_Z2_UART2_FRAME_MAX;
                parser->state = 2;
            } else if (byte != 0xa5) {
                parser->state = 0;
            }
            continue;
        }
        parser->frame[parser->count++] = byte;
        if (parser->count == 4) {
            parser->total = ((size_t)(parser->frame[2] >> 6) | (size_t)parser->frame[3] << 2) + 6U;
            if (parser->total >= CA_Z2_UART2_FRAME_MAX) {
                parser->state = 0;
                continue;
            }
        }
        if (parser->count < 4 || parser->count < parser->total) continue;
        parser->state = 0;
        if (ca_z2_uart2_crc(parser->frame, parser->total) != 0) {
            parser->crc_errors++;
            continue;
        }
        parser->frames++;
        emit((unsigned)(parser->frame[2] & 7U), parser->frame + 4, parser->total - 6U);
    }
}

/* Bytes at the start of data to send in one frame: a whole MAVLink 1 or 2
 * packet, or a run of other bytes up to the next packet start. 0 while a
 * packet's header or body has not all arrived. */
static inline size_t ca_z2_uart2_chunk(const uint8_t *data, size_t length)
{
    if (!length) return 0;
    if (data[0] == 0xfe || data[0] == 0xfd) {
        if (length < 3) return 0;
        size_t packet = data[0] == 0xfe ? (size_t)data[1] + 8U
                                        : (size_t)data[1] + 12U + ((data[2] & 1U) ? 13U : 0U);
        return packet <= length ? packet : 0;
    }
    size_t run = 1;
    while (run < length && run < CA_Z2_UART2_PAYLOAD_MAX && data[run] != 0xfe && data[run] != 0xfd) run++;
    return run;
}

#endif
