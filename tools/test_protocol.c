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

static int feed_stream(HbParser* p, const uint8_t* data, size_t n, uint8_t* type,
                       uint8_t* len, uint8_t* payload) {
    int frames = 0;
    for (size_t i = 0; i < n; i++) {
        if (hb_parser_feed(p, data[i], type, len, payload)) frames++;
    }
    return frames;
}

int main(void) {
    uint8_t frame[HB_MAX_PAYLOAD + HB_FRAME_OVERHEAD];
    uint8_t payload[HB_MAX_PAYLOAD];
    uint8_t type = 0, len = 0;

    /* Known CRC-8/ATM vector. */
    CHECK(hb_crc8((const uint8_t*)"123456789", 9) == 0xF4);

    /* Motion frame round-trip, byte by byte. */
    uint8_t motion[HB_MOTION_PAYLOAD_SIZE] = {0};
    hb_put_u16(&motion[0], 900);
    motion[2] = (uint8_t)(int8_t)-42;
    motion[3] = 1;
    motion[4] = 60;
    motion[5] = HB_FLAG_CALIBRATED;
    size_t n = hb_encode(frame, HbMsgMotion, motion, sizeof(motion));
    CHECK(n == sizeof(motion) + HB_FRAME_OVERHEAD);

    HbParser p = {0};
    CHECK(feed_stream(&p, frame, n, &type, &len, payload) == 1);
    CHECK(type == HbMsgMotion);
    CHECK(len == HB_MOTION_PAYLOAD_SIZE);
    CHECK(hb_get_u16(payload) == 900);
    CHECK((int8_t)payload[2] == -42);
    CHECK(payload[3] == 1);
    CHECK(payload[5] == HB_FLAG_CALIBRATED);

    /* Noise before, between and after frames is dropped without losing them. */
    HbParser noisy = {0};
    const uint8_t noise[] = {0x00, 0xA5, 0x11, 0xFF, 0xA5, 0x5A, 0xFF};
    CHECK(feed_stream(&noisy, noise, sizeof(noise), &type, &len, payload) == 0);
    CHECK(feed_stream(&noisy, frame, n, &type, &len, payload) == 1);
    CHECK(feed_stream(&noisy, noise, sizeof(noise), &type, &len, payload) == 0);
    CHECK(feed_stream(&noisy, frame, n, &type, &len, payload) == 1);

    /* Corrupted CRC is rejected and the next frame still arrives. */
    uint8_t bad[sizeof(frame)];
    memcpy(bad, frame, sizeof(bad));
    bad[n - 1] ^= 0x01; /* break the CRC */
    HbParser corrupt = {0};
    CHECK(feed_stream(&corrupt, bad, n, &type, &len, payload) == 0);
    CHECK(feed_stream(&corrupt, frame, n, &type, &len, payload) == 1);

    /* Oversized length byte cannot overflow the parser buffer. */
    uint8_t bogus[] = {0xA5, 0x5A, HbMsgMotion, 0xFF, 0x00, 0x00};
    HbParser oversize = {0};
    CHECK(feed_stream(&oversize, bogus, sizeof(bogus), &type, &len, payload) == 0);
    CHECK(feed_stream(&oversize, frame, n, &type, &len, payload) == 1);

    /* Max payload boundary. */
    for (uint8_t i = 0; i < HB_MAX_PAYLOAD; i++) payload[i] = i;
    size_t max_n = hb_encode(frame, HbMsgHello, payload, HB_MAX_PAYLOAD);
    CHECK(max_n == HB_MAX_PAYLOAD + HB_FRAME_OVERHEAD);
    HbParser maxp = {0};
    CHECK(feed_stream(&maxp, frame, max_n, &type, &len, payload) == 1);
    CHECK(len == HB_MAX_PAYLOAD);
    CHECK(payload[HB_MAX_PAYLOAD - 1] == HB_MAX_PAYLOAD - 1);

    /* Too-large payloads are refused by the encoder. */
    CHECK(hb_encode(frame, HbMsgHello, payload, HB_MAX_PAYLOAD + 1) == 0);

    if (failures) {
        printf("%d protocol check(s) failed\n", failures);
        return 1;
    }
    printf("protocol: all checks passed\n");
    return 0;
}
