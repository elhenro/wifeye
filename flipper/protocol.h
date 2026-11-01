/*
 * Wifeye wire protocol, shared by the ESP32 firmware and the Flipper app.
 *
 * Frame layout (little endian, fixed syntax):
 *
 *   0xA5 0x5A | type:u8 | len:u8 | payload[len] | crc8
 *
 * crc8 is CRC-8/ATM (poly 0x07, init 0x00) over type, len and payload.
 * The 2-byte magic is deliberately outside the CRC so a parser that is
 * mid-frame (or has just seen line noise) can resynchronise on it.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define WIFEYE_PROTO_VERSION_MAJOR 2
#define WIFEYE_PROTO_VERSION_MINOR 0

#define WIFEYE_MAGIC0 0xA5u
#define WIFEYE_MAGIC1 0x5Au
#define WIFEYE_MAX_PAYLOAD 40u

/* magic(2) + type(1) + len(1) + crc(1) */
#define WIFEYE_FRAME_OVERHEAD 5u

typedef enum {
    WifeyeMsgHello = 0x01, /* ESP -> Flipper: version, sensitivity, chip name */
    WifeyeMsgMotion = 0x02, /* ESP -> Flipper, 20 Hz: motion, rssi, target clusters */
    WifeyeMsgCommand = 0x10, /* Flipper -> ESP: calibrate / sensitivity */
    WifeyeMsgDebug = 0x7E,   /* ESP -> host, 1 Hz: gate, floor, sensitivity */
} WifeyeMsgType;

typedef enum {
    WifeyeCmdCalibrate = 1, /* arg ignored */
    WifeyeCmdSensitivity = 2, /* arg = 0..10 */
} WifeyeCommand;

/* motion flags */
#define WIFEYE_FLAG_CALIBRATED (1u << 0)
#define WIFEYE_FLAG_NO_FRAMES (1u << 1)
#define WIFEYE_FLAG_PRESENCE (1u << 2)

/*
 * Payloads.
 *
 * motion: motion:u16 (0..1000), rssi:i8, rate:u8, flags:u8, count:u8,
 *         then count * target: pos:u8 (0..255 across the band),
 *         width:u8 (subcarriers), energy:u16 (0..1000)
 * command: cmd:u8, arg:u8
 * hello: major:u8, minor:u8, sensitivity:u8, csi:u8, chip_len:u8, chip[]
 *
 * The cluster list travels with the motion frame: one packet per tick carries
 * both the aggregate level and where in the band the movement sits, so the
 * display can track several movers without a second message type.
 */
#define WIFEYE_MOTION_FIXED_SIZE 6u
#define WIFEYE_TARGET_SIZE 4u
#define WIFEYE_TARGETS_MAX 4u
#define WIFEYE_MOTION_PAYLOAD_MAX (WIFEYE_MOTION_FIXED_SIZE + WIFEYE_TARGETS_MAX * WIFEYE_TARGET_SIZE)
#define WIFEYE_COMMAND_PAYLOAD_SIZE 2u
#define WIFEYE_HELLO_FIXED_SIZE 5u
#define WIFEYE_CHIP_NAME_MAX 12u

static inline uint8_t wifeye_crc8(const uint8_t* data, size_t len) {
    uint8_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; bit++) {
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x07u) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

/** Encode one frame into out (must hold at least WIFEYE_MAX_PAYLOAD + 5 bytes).
 * Returns the frame size, or 0 when len does not fit. */
static inline size_t wifeye_encode(uint8_t* out, uint8_t type, const uint8_t* payload, uint8_t len) {
    if (len > WIFEYE_MAX_PAYLOAD) return 0;
    out[0] = WIFEYE_MAGIC0;
    out[1] = WIFEYE_MAGIC1;
    out[2] = type;
    out[3] = len;
    if (len) memcpy(&out[4], payload, len);
    out[4 + len] = wifeye_crc8(&out[2], (size_t)len + 2);
    return (size_t)len + WIFEYE_FRAME_OVERHEAD;
}

static inline bool wifeye_type_valid(uint8_t type) {
    return type == WifeyeMsgHello || type == WifeyeMsgMotion || type == WifeyeMsgCommand;
}

typedef struct {
    uint8_t buf[WIFEYE_MAX_PAYLOAD + WIFEYE_FRAME_OVERHEAD];
    uint8_t n;
} WifeyeParser;

static inline void wifeye_parser_reset(WifeyeParser* p) {
    p->n = 0;
}

static inline void wifeye_parser_drop(WifeyeParser* p, size_t count) {
    memmove(p->buf, &p->buf[count], (size_t)(p->n - count));
    p->n = (uint8_t)(p->n - count);
}

/** Feed one byte. Returns true when a valid frame completed; then type/len/
 * payload describe it. Undecodable bytes are dropped one at a time, so the
 * parser always resynchronises on the next magic pair - even when a false
 * magic pair or a truncated frame sits in front of a real one. */
static inline bool
    wifeye_parser_feed(WifeyeParser* p, uint8_t byte, uint8_t* type, uint8_t* len, uint8_t* payload) {
    if (p->n == sizeof(p->buf)) wifeye_parser_drop(p, 1);
    p->buf[p->n++] = byte;

    for(;;) {
        if (p->n < 2) return false;
        if (p->buf[0] != WIFEYE_MAGIC0 || p->buf[1] != WIFEYE_MAGIC1) {
            wifeye_parser_drop(p, 1);
            continue;
        }
        if (p->n < 4) return false;

        uint8_t plen = p->buf[3];
        if (plen > WIFEYE_MAX_PAYLOAD || !wifeye_type_valid(p->buf[2])) {
            wifeye_parser_drop(p, 1);
            continue;
        }

        uint8_t frame_len = (uint8_t)(plen + WIFEYE_FRAME_OVERHEAD);
        if (p->n < frame_len) return false;
        if (wifeye_crc8(&p->buf[2], (size_t)plen + 2) != p->buf[frame_len - 1]) {
            wifeye_parser_drop(p, 1);
            continue;
        }

        *type = p->buf[2];
        *len = plen;
        if (plen) memcpy(payload, &p->buf[4], plen);
        wifeye_parser_drop(p, frame_len);
        return true;
    }
}

/* Byte access helpers for building/reading little endian payloads. */
static inline void wifeye_put_u16(uint8_t* p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)(v >> 8);
}

static inline uint16_t wifeye_get_u16(const uint8_t* p) {
    return (uint16_t)(p[0] | (uint16_t)(p[1] << 8));
}
