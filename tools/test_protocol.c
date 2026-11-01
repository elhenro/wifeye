/*
 * Host-side smoke test for the shared wire protocol.
 * Build & run: ./build.sh test
 */
#include <stdio.h>
#include <string.h>

#include "../flipper/protocol.h"

static int failures;

#define CHECK(cond)                                        \
    do {                                                   \
        if (!(cond)) {                                     \
            printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, \
                   #cond);                                 \
            failures++;                                    \
        }                                                  \
    } while (0)

static int feed_stream(WifeyeParser* p, const uint8_t* data, size_t n, uint8_t* type,
                       uint8_t* len, uint8_t* payload) {
    int frames = 0;
    for (size_t i = 0; i < n; i++) {
        if (wifeye_parser_feed(p, data[i], type, len, payload)) frames++;
    }
    return frames;
}

int main(void) {
    uint8_t frame[WIFEYE_MAX_PAYLOAD + WIFEYE_FRAME_OVERHEAD];
    uint8_t payload[WIFEYE_MAX_PAYLOAD];
    uint8_t type = 0, len = 0;

    /* Known CRC-8/ATM vector. */
    CHECK(wifeye_crc8((const uint8_t*)"123456789", 9) == 0xF4);

    /* Motion frame round-trip with two cluster tracks. */
    uint8_t motion[WIFEYE_MOTION_FIXED_SIZE + 2 * WIFEYE_TARGET_SIZE];
    memset(motion, 0, sizeof(motion));
    wifeye_put_u16(&motion[0], 900);
    motion[2] = (uint8_t)(int8_t)-42;
    motion[3] = 20; /* frame rate */
    motion[4] = WIFEYE_FLAG_CALIBRATED | WIFEYE_FLAG_PRESENCE;
    motion[5] = 2; /* cluster count */
    motion[6] = 64; /* pos */
    motion[7] = 5; /* width */
    wifeye_put_u16(&motion[8], 420);
    motion[10] = 191;
    motion[11] = 2;
    wifeye_put_u16(&motion[12], 120);
    size_t n = wifeye_encode(frame, WifeyeMsgMotion, motion, sizeof(motion));
    CHECK(n == sizeof(motion) + WIFEYE_FRAME_OVERHEAD);

    WifeyeParser p = {0};
    CHECK(feed_stream(&p, frame, n, &type, &len, payload) == 1);
    CHECK(type == WifeyeMsgMotion);
    CHECK(len == sizeof(motion));
    CHECK(wifeye_get_u16(payload) == 900);
    CHECK((int8_t)payload[2] == -42);
    CHECK(payload[3] == 20);
    CHECK((payload[4] & WIFEYE_FLAG_CALIBRATED) && (payload[4] & WIFEYE_FLAG_PRESENCE));
    CHECK(payload[5] == 2);
    CHECK(payload[WIFEYE_MOTION_FIXED_SIZE] == 64);
    CHECK(wifeye_get_u16(&payload[WIFEYE_MOTION_FIXED_SIZE + 2]) == 420);
    CHECK(payload[WIFEYE_MOTION_FIXED_SIZE + WIFEYE_TARGET_SIZE] == 191);

    /* Full track list fits in one frame. */
    uint8_t full[WIFEYE_MOTION_PAYLOAD_MAX];
    uint8_t fullframe[WIFEYE_MAX_PAYLOAD + WIFEYE_FRAME_OVERHEAD];
    memset(full, 0, sizeof(full));
    full[5] = WIFEYE_TARGETS_MAX;
    CHECK(wifeye_encode(fullframe, WifeyeMsgMotion, full, sizeof(full)) ==
          WIFEYE_MOTION_PAYLOAD_MAX + WIFEYE_FRAME_OVERHEAD);

    /* Noise before, between and after frames is dropped without losing them. */
    WifeyeParser noisy = {0};
    const uint8_t noise[] = {0x00, 0xA5, 0x11, 0xFF, 0xA5, 0x5A, 0xFF};
    CHECK(feed_stream(&noisy, noise, sizeof(noise), &type, &len, payload) == 0);
    CHECK(feed_stream(&noisy, frame, n, &type, &len, payload) == 1);
    CHECK(feed_stream(&noisy, noise, sizeof(noise), &type, &len, payload) == 0);
    CHECK(feed_stream(&noisy, frame, n, &type, &len, payload) == 1);

    /* Corrupted CRC is rejected and the next frame still arrives. */
    uint8_t bad[sizeof(frame)];
    memcpy(bad, frame, sizeof(bad));
    bad[n - 1] ^= 0x01; /* break the CRC */
    WifeyeParser corrupt = {0};
    CHECK(feed_stream(&corrupt, bad, n, &type, &len, payload) == 0);
    CHECK(feed_stream(&corrupt, frame, n, &type, &len, payload) == 1);

    /* Oversized length byte cannot overflow the parser buffer. */
    uint8_t bogus[] = {0xA5, 0x5A, WifeyeMsgMotion, 0xFF, 0x00, 0x00};
    WifeyeParser oversize = {0};
    CHECK(feed_stream(&oversize, bogus, sizeof(bogus), &type, &len, payload) == 0);
    CHECK(feed_stream(&oversize, frame, n, &type, &len, payload) == 1);

    /* Max payload boundary. */
    for (uint8_t i = 0; i < WIFEYE_MAX_PAYLOAD; i++) payload[i] = i;
    size_t max_n = wifeye_encode(frame, WifeyeMsgHello, payload, WIFEYE_MAX_PAYLOAD);
    CHECK(max_n == WIFEYE_MAX_PAYLOAD + WIFEYE_FRAME_OVERHEAD);
    WifeyeParser maxp = {0};
    CHECK(feed_stream(&maxp, frame, max_n, &type, &len, payload) == 1);
    CHECK(len == WIFEYE_MAX_PAYLOAD);
    CHECK(payload[WIFEYE_MAX_PAYLOAD - 1] == WIFEYE_MAX_PAYLOAD - 1);

    /* Too-large payloads are refused by the encoder. */
    CHECK(wifeye_encode(frame, WifeyeMsgHello, payload, WIFEYE_MAX_PAYLOAD + 1) == 0);

    if (failures) {
        printf("%d protocol check(s) failed\n", failures);
        return 1;
    }
    printf("protocol: all checks passed\n");
    return 0;
}
