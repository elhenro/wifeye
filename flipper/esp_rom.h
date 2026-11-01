#pragma once

/* Pure framing for the ESP32 ROM bootloader protocol: no Flipper APIs, so the
 * host test can exercise it. Byte layouts follow esptool's loader (the ROM is
 * the other end of the wire, so esptool is the specification). */

#include <stdint.h>
#include <string.h>

#define WIFEYE_SLIP_END 0xC0u
#define WIFEYE_SLIP_ESC 0xDBu
#define WIFEYE_SLIP_ESC_END 0xDCu
#define WIFEYE_SLIP_ESC_ESC 0xDDu

/* ROM's checksum seed, XORed with every byte of the payload. */
#define WIFEYE_ROM_CHECKSUM_MAGIC 0xEFu

#define WIFEYE_ROM_HEADER_SIZE 8u

/** SLIP-wrap a request: 0xC0 delimiters, escape 0xC0/0xDB. Worst case output
 * is 2 bytes per input plus 2 delimiters. */
static inline size_t wifeye_slip_encode(uint8_t* out, const uint8_t* in, size_t len) {
    size_t n = 0;
    out[n++] = WIFEYE_SLIP_END;
    for (size_t i = 0; i < len; i++) {
        uint8_t byte = in[i];
        if (byte == WIFEYE_SLIP_END) {
            out[n++] = WIFEYE_SLIP_ESC;
            out[n++] = WIFEYE_SLIP_ESC_END;
        } else if (byte == WIFEYE_SLIP_ESC) {
            out[n++] = WIFEYE_SLIP_ESC;
            out[n++] = WIFEYE_SLIP_ESC_ESC;
        } else {
            out[n++] = byte;
        }
    }
    out[n++] = WIFEYE_SLIP_END;
    return n;
}

/** 8-byte request header: direction 0, opcode, payload length, checksum. */
static inline void wifeye_rom_header(uint8_t* out, uint8_t op, uint16_t len, uint32_t checksum) {
    out[0] = 0x00;
    out[1] = op;
    out[2] = (uint8_t)(len & 0xFF);
    out[3] = (uint8_t)(len >> 8);
    out[4] = (uint8_t)(checksum & 0xFF);
    out[5] = (uint8_t)((checksum >> 8) & 0xFF);
    out[6] = (uint8_t)((checksum >> 16) & 0xFF);
    out[7] = (uint8_t)((checksum >> 24) & 0xFF);
}

/** FLASH_BEGIN payload: erase size, block count, block size, offset, encrypted
 * flag. 20 bytes because the S2's ROM understands the extended form. */
/* esptool sends (size, num_write_blocks, write_block, offset, encrypted)
 * verbatim - confirmed against esptool 5.6 ESP32S2ROM.flash_begin. */
static inline void wifeye_rom_flash_begin(
    uint8_t out[20],
    uint32_t size,
    uint32_t offset,
    uint32_t block_size) {
    uint32_t blocks = (size + block_size - 1) / block_size;
    uint32_t empty = 0;
    memcpy(&out[0], &size, 4);
    memcpy(&out[4], &blocks, 4);
    memcpy(&out[8], &block_size, 4);
    memcpy(&out[12], &offset, 4);
    memcpy(&out[16], &empty, 4);
}

/** Fill a FLASH_DATA payload: 16-byte header plus `block_size` bytes of data,
 * which the caller has already placed (padded to the block size) at `out + 16`.
 * Returns the ROM checksum over that block. */
static inline uint32_t wifeye_rom_flash_data(
    uint8_t* out,
    uint32_t seq,
    uint32_t block_size) {
    uint32_t zero = 0;
    memcpy(&out[0], &block_size, 4);
    memcpy(&out[4], &seq, 4);
    memcpy(&out[8], &zero, 4);
    memcpy(&out[12], &zero, 4);

    uint32_t checksum = WIFEYE_ROM_CHECKSUM_MAGIC;
    for (uint32_t i = 0; i < block_size; i++) checksum ^= out[16 + i];
    return checksum;
}
