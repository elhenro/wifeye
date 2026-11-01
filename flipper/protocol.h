/*
 * Heartbeat wire protocol, shared by the ESP32 firmware and the Flipper app.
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

#define HB_PROTO_VERSION_MAJOR 1
#define HB_PROTO_VERSION_MINOR 0

#define HB_MAGIC0 0xA5u
#define HB_MAGIC1 0x5Au
#define HB_MAX_PAYLOAD 40u

/* magic(2) + type(1) + len(1) + crc(1) */
#define HB_FRAME_OVERHEAD 5u

typedef enum {
    HbMsgHello = 0x01, /* ESP -> Flipper: version, sensitivity, chip name */
    HbMsgMotion = 0x02, /* ESP -> Flipper, 20 Hz: motion, rssi, presence, rate */
    HbMsgContact = 0x03, /* ESP -> Flipper: motion event (radar blip) */
    HbMsgCommand = 0x10, /* Flipper -> ESP: calibrate / sensitivity */
} HbMsgType;

typedef enum {
    HbCmdCalibrate = 1, /* arg ignored */
    HbCmdSensitivity = 2, /* arg = 0..10 */
} HbCommand;

/* motion flags */
#define HB_FLAG_CALIBRATED (1u << 0)
#define HB_FLAG_NO_FRAMES (1u << 1)

/*
 * Payloads.
 *
 * motion:  motion:u16 (0..1000), rssi:i8, presence:u8, rate:u8, flags:u8
 * contact: peak:u16 (0..1000), rssi:i8
 * command: cmd:u8, arg:u8
 * hello:   major:u8, minor:u8, sensitivity:u8, csi:u8, chip_len:u8, chip[]
 */
#define HB_MOTION_PAYLOAD_SIZE 6u
#define HB_CONTACT_PAYLOAD_SIZE 3u
#define HB_COMMAND_PAYLOAD_SIZE 2u
#define HB_HELLO_FIXED_SIZE 5u
#define HB_CHIP_NAME_MAX 12u

static inline uint8_t hb_crc8(const uint8_t* data, size_t len) {
    uint8_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; bit++) {
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x07u) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

/** Encode one frame into out (must hold at least HB_MAX_PAYLOAD + 5 bytes).
 * Returns the frame size, or 0 when len does not fit. */
static inline size_t hb_encode(uint8_t* out, uint8_t type, const uint8_t* payload, uint8_t len) {
    if (len > HB_MAX_PAYLOAD) return 0;
    out[0] = HB_MAGIC0;
    out[1] = HB_MAGIC1;
    out[2] = type;
    out[3] = len;
    if (len) memcpy(&out[4], payload, len);
    out[4 + len] = hb_crc8(&out[2], (size_t)len + 2);
    return (size_t)len + HB_FRAME_OVERHEAD;
}

static inline bool hb_type_valid(uint8_t type) {
    return type == HbMsgHello || type == HbMsgMotion || type == HbMsgContact ||
           type == HbMsgCommand;
}

typedef struct {
    uint8_t buf[HB_MAX_PAYLOAD + HB_FRAME_OVERHEAD];
    uint8_t n;
} HbParser;

static inline void hb_parser_reset(HbParser* p) {
    p->n = 0;
}

static inline void hb_parser_drop(HbParser* p, size_t count) {
    memmove(p->buf, &p->buf[count], (size_t)(p->n - count));
    p->n = (uint8_t)(p->n - count);
}

/** Feed one byte. Returns true when a valid frame completed; then type/len/
 * payload describe it. Undecodable bytes are dropped one at a time, so the
 * parser always resynchronises on the next magic pair - even when a false
 * magic pair or a truncated frame sits in front of a real one. */
static inline bool
    hb_parser_feed(HbParser* p, uint8_t byte, uint8_t* type, uint8_t* len, uint8_t* payload) {
    if (p->n == sizeof(p->buf)) hb_parser_drop(p, 1);
    p->buf[p->n++] = byte;

    for(;;) {
        if (p->n < 2) return false;
        if (p->buf[0] != HB_MAGIC0 || p->buf[1] != HB_MAGIC1) {
            hb_parser_drop(p, 1);
            continue;
        }
        if (p->n < 4) return false;

        uint8_t plen = p->buf[3];
        if (plen > HB_MAX_PAYLOAD || !hb_type_valid(p->buf[2])) {
            hb_parser_drop(p, 1);
            continue;
        }

        uint8_t frame_len = (uint8_t)(plen + HB_FRAME_OVERHEAD);
        if (p->n < frame_len) return false;
        if (hb_crc8(&p->buf[2], (size_t)plen + 2) != p->buf[frame_len - 1]) {
            hb_parser_drop(p, 1);
            continue;
        }

        *type = p->buf[2];
        *len = plen;
        if (plen) memcpy(payload, &p->buf[4], plen);
        hb_parser_drop(p, frame_len);
        return true;
    }
}

/* Byte access helpers for building/reading little endian payloads. */
static inline void hb_put_u16(uint8_t* p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)(v >> 8);
}

static inline uint16_t hb_get_u16(const uint8_t* p) {
    return (uint16_t)(p[0] | (uint16_t)(p[1] << 8));
}
