/* Checks the ROM bootloader framing in flipper/esp_rom.h against byte-exact
 * vectors produced by esptool (the ROM is the peer, so esptool is spec).
 * Build/run: ./build.sh test */

#include "../flipper/esp_rom.h"

#include <assert.h>
#include <stdio.h>

/* esptool 5.6.0: struct.pack("<BBHI", 0, op, len(data), chk) + data, SLIP-wrapped. */
static const uint8_t REF_SYNC_FRAME[] = {
    0xC0, 0x00, 0x08, 0x24, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0x07, 0x12, 0x20, 0x55, 0x55, 0x55,
    0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55,
    0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0xC0,
};

/* FLASH_BEGIN(size=447038, offset=0x10000, block=1024): 20-byte params with the
 * encrypted flag the S2 ROM expects. */
static const uint8_t REF_BEGIN_FRAME[] = {
    0xC0, 0x00, 0x02, 0x14, 0x00, 0x00, 0x00, 0x00, 0x00, 0x3E, 0xD2, 0x06, 0x00, 0xB5, 0x01, 0x00,
    0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0xC0,
};

/* FLASH_END(reboot=True): "<I" 0. */
static const uint8_t REF_END_FRAME[] = {
    0xC0, 0x00, 0x04, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xC0,
};

/* FLASH_DATA seq 3, 1 KiB block, same payload bytes the C side builds. */
static const uint8_t REF_DATA_PREFIX[] = {
    0x00, 0x03, 0x10, 0x04, 0xB5, 0x00, 0x00, 0x00, /* header: data len 1040, chk 0xB5 */
    0x00, 0x04, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, /* block 1024, seq 3 */
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, /* reserved */
};
#define REF_DATA_PREFIX_LEN 20u
#define REF_DATA_SLIP_LEN 1057u

static size_t encode(uint8_t* out, uint8_t op, const uint8_t* payload, uint16_t len, uint32_t chk) {
    uint8_t raw[8 + 2048];
    assert(len <= sizeof(raw) - 8);
    wifeye_rom_header(raw, op, len, chk);
    memcpy(&raw[8], payload, len);
    return wifeye_slip_encode(out, raw, 8u + len);
}

static uint32_t fill_block(uint8_t* block, uint32_t seq, uint32_t block_size) {
    for (uint32_t i = 0; i < block_size; i++) {
        block[16 + i] = (uint8_t)((i * 37 + (i >> 3) * 11 + 5) & 0xFF);
    }
    block[16] ^= 0x5A;
    return wifeye_rom_flash_data(block, seq, block_size);
}

static void check_slip_escapes(void) {
    uint8_t out[16];
    const uint8_t input[] = {0xC0, 0xDB, 0x01};
    size_t n = wifeye_slip_encode(out, input, sizeof(input));
    const uint8_t want[] = {0xC0, 0xDB, 0xDC, 0xDB, 0xDD, 0x01, 0xC0};
    assert(n == sizeof(want));
    for (size_t i = 0; i < n; i++) assert(out[i] == want[i]);
}

static void check_sync(void) {
    uint8_t payload[36] = {0x07, 0x07, 0x12, 0x20};
    memset(&payload[4], 0x55, 32);
    uint8_t out[128];
    size_t n = encode(out, 0x08, payload, sizeof(payload), 0);
    assert(n == sizeof(REF_SYNC_FRAME));
    for (size_t i = 0; i < n; i++) assert(out[i] == REF_SYNC_FRAME[i]);
}

static void check_begin(void) {
    uint8_t payload[20];
    wifeye_rom_flash_begin(payload, 447038, 0x10000, 1024);
    uint8_t out[128];
    size_t n = encode(out, 0x02, payload, sizeof(payload), 0);
    assert(n == sizeof(REF_BEGIN_FRAME));
    for (size_t i = 0; i < n; i++) assert(out[i] == REF_BEGIN_FRAME[i]);
}

static void check_end(void) {
    uint8_t reboot[4] = {0};
    uint8_t out[32];
    size_t n = encode(out, 0x04, reboot, sizeof(reboot), 0);
    assert(n == sizeof(REF_END_FRAME));
    for (size_t i = 0; i < n; i++) assert(out[i] == REF_END_FRAME[i]);
}

static void check_data(void) {
    static uint8_t block[16 + 1024];
    uint32_t checksum = fill_block(block, 3, 1024);
    assert(checksum == 0xB5); /* esptool's checksum for these exact bytes */

    uint8_t out[2048];
    size_t n = encode(out, 0x03, block, sizeof(block), checksum);
    assert(n == REF_DATA_SLIP_LEN);
    assert(out[0] == 0xC0 && out[n - 1] == 0xC0);

    /* Unwrap our SLIP and compare the whole packet, not just the length. */
    uint8_t raw[2048];
    size_t m = 0;
    for (size_t i = 1; i + 1 < n; i++) {
        if (out[i] == 0xDB) raw[m++] = (out[++i] == 0xDC) ? 0xC0 : 0xDB;
        else raw[m++] = out[i];
    }
    assert(m == sizeof(block) + 8);
    for (size_t i = 0; i < REF_DATA_PREFIX_LEN; i++) assert(raw[i] == REF_DATA_PREFIX[i]);
    assert(memcmp(&raw[8], block, sizeof(block)) == 0);
}

int main(void) {
    check_slip_escapes();
    check_sync();
    check_begin();
    check_end();
    check_data();
    puts("esp_rom: esptool vectors match");
    return 0;
}
