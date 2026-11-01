/*
 * Wifeye - ESP32 firmware.
 *
 * Passive WiFi CSI motion sensor: hops onto the busiest 2.4 GHz channel and
 * sniffs every frame it can decode (CSI fires once per received frame, so
 * management frames alone would cap the sample rate), then streams a motion
 * intensity derived from channel-state-information amplitude deviations to
 * the Flipper over UART. Perturbed subcarriers are grouped into runs so the
 * display can show several movers at once instead of one aggregate number.
 *
 * Tested on the official Flipper Zero WiFi devboard (ESP32-S2-WROVER,
 * UART0 on GPIO43/GPIO44, 4 MB flash). The CSI API is the generic ESP-IDF
 * one, so other ESP32 variants with SOC_WIFI_CSI_SUPPORT build too - only
 * the UART pin block below is S2-specific.
 *
 * Tuning knobs, in order of usefulness:
 *   WIFEYE_MOTION_GAIN   - overall sensitivity of the intensity scale
 *   WIFEYE_BASE_ALPHA    - how fast the no-motion baseline re-learns the room
 *   s_cluster_thr    - per-subcarrier deviation that counts as movement
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

#include "wifeye_cluster.h"
#include "protocol.h"

#define WIFEYE_UART_PORT UART_NUM_0
#define WIFEYE_UART_BAUD 230400
#define WIFEYE_UART_RX_BUF 512
#define WIFEYE_UART_TX_BUF 2048

#define WIFEYE_TICK_MS 50 /* 20 Hz motion stream */
#define WIFEYE_HELLO_TICKS 40 /* hello every 2 s */
#define WIFEYE_RATE_WINDOW_TICKS 20 /* frame rate window: 1 s */
#define WIFEYE_PRESENCE_TICKS 8 /* >gate for 400 ms => presence */
/* The idle floor is not a constant: it depends on the AP we landed on, its
 * RSSI and the room's static multipath. Three seconds of quiet boot measure
 * it, and the gate sits above whatever this room actually produces. */
#define WIFEYE_FLOOR_TICKS 60 /* 3 s at 20 Hz */
#define WIFEYE_GATE_PCT 40     /* margin above the idle floor at sensitivity 0 */
#define WIFEYE_GATE_PCT_SENS 3 /* each sensitivity step removes 3 % of margin */
#define WIFEYE_GATE_MIN 50 /* learned floor + 25% */
#define WIFEYE_GATE_MAX 900 /* never learn a gate that mutes the sensor */

#define WIFEYE_MOTION_GAIN 12
#define WIFEYE_BASE_ALPHA 16 /* baseline follow: 1/16 per quiet frame */
#define WIFEYE_BASE_QUIET_DEV 6 /* adapt baseline only below 6% deviation */
#define WIFEYE_MAX_SUBCARRIERS WIFEYE_CLUSTER_MAX_SUB
/* Null and guard subcarriers come back with magnitude ~0, where a percent
 * deviation is pure division noise. Only bins with a real signal enter the
 * mean and the cluster scan. */
#define WIFEYE_MIN_MAG 8
/* Smallest reference a bin may be divided by: two counts of noise on a weak
 * bin must not read as 50 % deviation. */
#define WIFEYE_REF_FLOOR 24

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

/* CSI callback state (WiFi task), motion math happens there. */
static int16_t s_base[WIFEYE_MAX_SUBCARRIERS];
static int16_t s_dev[WIFEYE_MAX_SUBCARRIERS];
static uint8_t s_valid[WIFEYE_MAX_SUBCARRIERS];
static int32_t s_base_ref; /* mean magnitude of the calibrated frame */
static bool s_base_ready;
static uint16_t s_motion_ema;
static int8_t s_rssi;
static uint32_t s_frames;
static bool s_csi_supported;
static WifeyeClusterResult s_clusters; /* guarded by s_mux */

/* Timer task state. */
static uint16_t s_cluster_thr = 14;
static uint8_t s_sensitivity = 5;
static uint16_t s_presence_ticks;
static bool s_presence;
static uint32_t s_rate_frames;
static uint8_t s_rate;
static uint8_t s_flags;
static uint16_t s_gate; /* motion threshold for presence and blips */
static uint16_t s_floor; /* highest idle motion seen while learning */
static uint8_t s_floor_ticks;
static uint32_t s_ticks;

static uart_port_t s_uart = WIFEYE_UART_PORT;
static QueueHandle_t s_uart_queue;

static uint8_t s_tx_buf[WIFEYE_MAX_PAYLOAD + WIFEYE_FRAME_OVERHEAD];

static uint8_t s_chip_len;
static char s_chip[WIFEYE_CHIP_NAME_MAX];

static void send_frame(uint8_t type, const uint8_t* payload, uint8_t len) {
    size_t n = wifeye_encode(s_tx_buf, type, payload, len);
    if (n) uart_write_bytes(s_uart, (const char*)s_tx_buf, n);
}

static void send_hello(void) {
    uint8_t pl[WIFEYE_HELLO_FIXED_SIZE + WIFEYE_CHIP_NAME_MAX];
    pl[0] = WIFEYE_PROTO_VERSION_MAJOR;
    pl[1] = WIFEYE_PROTO_VERSION_MINOR;
    pl[2] = s_sensitivity;
    pl[3] = s_csi_supported ? 1 : 0;
    pl[4] = s_chip_len;
    memcpy(&pl[5], s_chip, s_chip_len);
    send_frame(WifeyeMsgHello, pl, (uint8_t)(WIFEYE_HELLO_FIXED_SIZE + s_chip_len));
}

/* ------------------------------------------------------------------ CSI -- */

static void csi_rx_cb(void* ctx, wifi_csi_info_t* info) {
    (void)ctx;
    if (!info || !info->buf || info->len < 4) return;

    portENTER_CRITICAL(&s_mux);
    s_rssi = info->rx_ctrl.rssi;
    s_frames++;
    bool ready = s_base_ready;
    portEXIT_CRITICAL(&s_mux);

    /* One frame geometry only. A 20 MHz frame carries 64 subcarriers; HT40
     * frames carry 128, and their first 64 are a different chunk of the
     * band, so mixing the two feeds alien magnitudes into the same baseline
     * and the deviation turns into permanent fake motion. */
    if (info->len != WIFEYE_MAX_SUBCARRIERS * 2) return;
    uint8_t n = WIFEYE_MAX_SUBCARRIERS;

    /* First pass: per-frame mean magnitude. Receiver gain is not constant -
     * an AGC step or a reflector changing the path rescales *every*
     * subcarrier at once, and comparing raw magnitudes reads that gain jump
     * as huge motion (measured: idle deviation 150 -> 250 with nobody
     * moving). Normalising each frame to the baseline's reference level
     * removes the common scale, so only the pattern across the band moves. */
    int32_t mags[WIFEYE_MAX_SUBCARRIERS];
    int32_t sum = 0;
    uint8_t used = 0;
    for (uint8_t i = 0; i < n; i++) {
        int ci = info->buf[2 * i];
        int cq = info->buf[2 * i + 1];
        int32_t mag = (ci < 0 ? -ci : ci) + (cq < 0 ? -cq : cq);
        mags[i] = mag;
        if (mag >= WIFEYE_MIN_MAG) {
            sum += mag;
            used++;
        }
    }
    if (used < 8) return; /* frame too damaged to judge */

    if (!ready) {
        for (uint8_t i = 0; i < n; i++) {
            s_base[i] = (int16_t)mags[i];
            s_valid[i] = (uint8_t)(mags[i] >= WIFEYE_MIN_MAG);
            s_dev[i] = 0;
        }
        s_base_ref = sum / used;

        portENTER_CRITICAL(&s_mux);
        s_base_ready = true;
        s_clusters.count = 0;
        s_clusters.dev_sum = 0;
        portEXIT_CRITICAL(&s_mux);
        return;
    }

    int32_t frame_ref = sum / used;
    int32_t q8 = s_base_ref > 0 ? (s_base_ref * 256) / frame_ref : 256;
    if (q8 > 1024) q8 = 1024; /* clamp a 4x step, do not trust it */
    if (q8 < 64) q8 = 64;

    for (uint8_t i = 0; i < n; i++) {
        if (!s_valid[i]) {
            s_dev[i] = 0;
            continue;
        }

        int32_t mag = (mags[i] * q8) >> 8;
        int32_t ref = s_base[i] + 8;
        /* Weak bins carry a count or two of noise: without a floor those
         * couple of counts divide up to 50 % and never settle. */
        if (ref < WIFEYE_REF_FLOOR) ref = WIFEYE_REF_FLOOR;
        int32_t diff = mag - s_base[i];
        int32_t pct = diff * 100 / ref;
        if (pct > 32767) pct = 32767;
        if (pct < -32768) pct = -32768;
        s_dev[i] = (int16_t)pct;

        if (pct < WIFEYE_BASE_QUIET_DEV && pct > -WIFEYE_BASE_QUIET_DEV) {
            s_base[i] = (int16_t)(s_base[i] + (mag - s_base[i]) / WIFEYE_BASE_ALPHA);
        }
    }

    /* Group the perturbed bins: each run is one reflector's fingerprint. */
    WifeyeClusterResult res;
    wifeye_cluster_scan(s_dev, n, s_cluster_thr, &res);

    /* Magnitude-weighted deviation. A weak bin at magnitude 8 swings +/-37 %
     * on a couple of counts of noise, a strong bin at 60 only +/-5 %, yet the
     * unweighted mean counted both the same - measured idle peak 153 against
     * a walking mean of 129, i.e. no gate can separate them. Weighting by the
     * bin's own strength keeps the noise out of the number. */
    int64_t wdev = 0, wsum = 0;
    for (uint8_t i = 0; i < n; i++) {
        if (!s_valid[i]) continue;
        int32_t w = s_base[i];
        if (w < WIFEYE_MIN_MAG) w = WIFEYE_MIN_MAG;
        int32_t d = s_dev[i];
        wdev += (int64_t)(d < 0 ? -d : d) * w;
        wsum += w;
    }
    int32_t mean = wsum > 0 ? (int32_t)(wdev / wsum) : 0;
    int32_t raw = mean * WIFEYE_MOTION_GAIN;
    if (raw > 1000) raw = 1000;
    if (raw < 0) raw = 0;

    portENTER_CRITICAL(&s_mux);
    s_motion_ema = (uint16_t)((s_motion_ema * 3 + raw) / 4);
    /* Blips only exist for actual movement: a quiet band has no reflectors
     * to draw, and weak runs just add jitter to the display. Gated at the
     * same level as presence (thr/2) so the blips and the presence pill can
     * never disagree; measured idle floor is ~110 at sens 5 (thr 400). */
    if (s_motion_ema < s_gate) res.count = 0;
    s_clusters = res;
    portEXIT_CRITICAL(&s_mux);
}

static void calibrate(void) {
    portENTER_CRITICAL(&s_mux);
    s_base_ready = false;
    s_base_ref = 0;
    s_motion_ema = 0;
    s_floor = 0;
    s_floor_ticks = 0;
    s_gate = WIFEYE_GATE_MIN;
    portEXIT_CRITICAL(&s_mux);
}

static void set_sensitivity(uint8_t sens) {
    if (sens > 10) sens = 10;
    s_sensitivity = sens;
    /* High sensitivity -> lower bar for a bin to count as moving. */
    s_cluster_thr = (uint16_t)(24 - sens * 2);
    /* Re-learn the idle floor: the new sensitivity changes every threshold. */
    s_floor = 0;
    s_floor_ticks = 0;
}

/* -------------------------------------------------------------- channel -- */

static uint8_t pick_channel(void) {
    wifi_scan_config_t scan = {0};
    if (esp_wifi_scan_start(&scan, true) != ESP_OK) return 6;

    uint16_t count = 0;
    esp_wifi_scan_get_ap_num(&count);
    if (count > 32) count = 32;
    if (count == 0) return 6;

    wifi_ap_record_t* recs = calloc(count, sizeof(wifi_ap_record_t));
    if (!recs) return 6;

    /* Busiest channel wins, but a weak AP is useless: CSI from a -88 dBm
     * beacon is mostly noise, so stronger APs are weighted in. */
    uint8_t best = 6;
    int best_score = -1000;
    if (esp_wifi_scan_get_ap_records(&count, recs) == ESP_OK) {
        uint8_t per_channel[14] = {0};
        int8_t best_rssi[14];
        for (uint8_t ch = 0; ch < 14; ch++) best_rssi[ch] = -128;
        for (uint16_t i = 0; i < count; i++) {
            uint8_t ch = recs[i].primary;
            if (ch < 1 || ch > 13) continue;
            per_channel[ch]++;
            if (recs[i].rssi > best_rssi[ch]) best_rssi[ch] = recs[i].rssi;
        }
        for (uint8_t ch = 1; ch <= 13; ch++) {
            if (!per_channel[ch]) continue;
            int score = per_channel[ch] * 20 + (best_rssi[ch] + 100);
            if (score > best_score) {
                best_score = score;
                best = ch;
            }
        }
    }
    free(recs);
    return best;
}

/* -------------------------------------------------------------- telemetry */

static void send_motion(void) {
    uint16_t motion;
    int8_t rssi;
    uint8_t count;
    WifeyeCluster list[WIFEYE_CLUSTER_MAX];
    portENTER_CRITICAL(&s_mux);
    motion = s_motion_ema;
    rssi = s_rssi;
    count = s_clusters.count;
    memcpy(list, s_clusters.list, sizeof(list));
    portEXIT_CRITICAL(&s_mux);

    if (count > WIFEYE_TARGETS_MAX) count = WIFEYE_TARGETS_MAX;

    uint8_t pl[WIFEYE_MOTION_PAYLOAD_MAX];
    wifeye_put_u16(&pl[0], motion);
    pl[2] = (uint8_t)rssi;
    pl[3] = s_rate;
    uint8_t flags = s_flags;
    if (s_base_ready) flags |= WIFEYE_FLAG_CALIBRATED;
    if (s_presence) flags |= WIFEYE_FLAG_PRESENCE;
    pl[4] = flags;
    pl[5] = count;

    for (uint8_t i = 0; i < count; i++) {
        uint8_t o = (uint8_t)(WIFEYE_MOTION_FIXED_SIZE + i * WIFEYE_TARGET_SIZE);
        pl[o] = list[i].pos;
        pl[o + 1] = list[i].width;
        wifeye_put_u16(&pl[o + 2], list[i].energy);
    }

    send_frame(WifeyeMsgMotion, pl, (uint8_t)(WIFEYE_MOTION_FIXED_SIZE + count * WIFEYE_TARGET_SIZE));
}

static void tick_cb(void* arg) {
    (void)arg;

    uint16_t motion;
    uint32_t frames;
    portENTER_CRITICAL(&s_mux);
    motion = s_motion_ema;
    frames = s_frames;
    portEXIT_CRITICAL(&s_mux);

    /* Learn the idle floor while nothing is happening, then keep the gate
     * above it. A quiet room can sit at 220 on a weak AP; a fixed gate would
     * report presence forever. */
    if (s_base_ready && s_floor_ticks < WIFEYE_FLOOR_TICKS) {
        if (motion > s_floor) s_floor = motion;
        s_floor_ticks++;
    }
    /* The gate is a percentage above the idle floor this room actually
     * produced; a hardcoded 200 had no relation to it (idle peaked at 153,
     * walking at 213). Higher sensitivity = smaller margin. */
    int32_t pct = WIFEYE_GATE_PCT - (int32_t)s_sensitivity * WIFEYE_GATE_PCT_SENS;
    int32_t learned = s_floor + s_floor * pct / 100;
    if (learned > WIFEYE_GATE_MAX) learned = WIFEYE_GATE_MAX;
    if (learned < WIFEYE_GATE_MIN) learned = WIFEYE_GATE_MIN;
    uint16_t gate = (uint16_t)learned;
    portENTER_CRITICAL(&s_mux);
    s_gate = gate;
    portEXIT_CRITICAL(&s_mux);

    /* Presence hysteresis. */
    if (motion > gate) {
        if (s_presence_ticks < WIFEYE_PRESENCE_TICKS) s_presence_ticks++;
    } else {
        if (s_presence_ticks) s_presence_ticks--;
    }
    s_presence = s_presence_ticks >= WIFEYE_PRESENCE_TICKS;

    /* Frame rate once per second. */
    if (++s_ticks % WIFEYE_RATE_WINDOW_TICKS == 0) {
        uint32_t delta = frames - s_rate_frames;
        s_rate_frames = frames;
        s_rate = delta > 255 ? 255 : (uint8_t)delta;
        s_flags = (delta == 0) ? WIFEYE_FLAG_NO_FRAMES : 0;
        uint8_t dbg[6] = {
            (uint8_t)(gate & 0xFF), (uint8_t)(gate >> 8),
            (uint8_t)(s_floor & 0xFF), (uint8_t)(s_floor >> 8),
            s_sensitivity, (uint8_t)s_presence};
        send_frame(WifeyeMsgDebug, dbg, sizeof(dbg));
    }

    send_motion();
    if (s_ticks % WIFEYE_HELLO_TICKS == 0) send_hello();
}

/* ------------------------------------------------------------------ UART */

static void handle_command(const uint8_t* pl, uint8_t len) {
    if (len < WIFEYE_COMMAND_PAYLOAD_SIZE) return;
    switch (pl[0]) {
    case WifeyeCmdCalibrate:
        calibrate();
        break;
    case WifeyeCmdSensitivity:
        set_sensitivity(pl[1]);
        break;
    default:
        break;
    }
}

static void uart_task(void* arg) {
    (void)arg;
    uint8_t buf[128];
    WifeyeParser parser = {0};

    for (;;) {
        uart_event_t ev;
        if (xQueueReceive(s_uart_queue, &ev, portMAX_DELAY) != pdTRUE) continue;
        if (ev.type != UART_DATA) continue;

        int len = uart_read_bytes(s_uart, buf, sizeof(buf), 0);
        for (int i = 0; i < len; i++) {
            uint8_t type, plen, payload[WIFEYE_MAX_PAYLOAD];
            if (wifeye_parser_feed(&parser, buf[i], &type, &plen, payload) &&
                type == WifeyeMsgCommand) {
                handle_command(payload, plen);
            }
        }
    }
}

static void init_uart(void) {
    uart_config_t cfg = {
        .baud_rate = WIFEYE_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(s_uart, WIFEYE_UART_RX_BUF, WIFEYE_UART_TX_BUF, 8, &s_uart_queue, 0));
    ESP_ERROR_CHECK(uart_param_config(s_uart, &cfg));
#if CONFIG_IDF_TARGET_ESP32S2
    /* Official Flipper WiFi devboard: ESP32-S2 UART0 on GPIO43/44. */
    ESP_ERROR_CHECK(uart_set_pin(s_uart, 43, 44, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
#endif
}

/* ------------------------------------------------------------------ WiFi */

static void init_wifi(void) {
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    uint8_t channel = pick_channel();
    ESP_ERROR_CHECK(esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20));

    wifi_csi_config_t csi_cfg = {
        .lltf_en = true,
        .htltf_en = true,
        .stbc_htltf2_en = true,
        .ltf_merge_en = true,
        .channel_filter_en = false, /* keep subcarriers independent */
        .manu_scale = false,
        .shift = 0,
    };
    s_csi_supported = esp_wifi_set_csi_config(&csi_cfg) == ESP_OK;
    if (s_csi_supported) {
        esp_wifi_set_csi_rx_cb(csi_rx_cb, NULL);
    }

    /* Management frames alone give ~6 CSI samples/s, which smears the motion
     * EMA over ~0.7 s. Every frame makes the same filter respond in ~20 ms. */
    wifi_promiscuous_filter_t filter = {.filter_mask = WIFI_PROMIS_FILTER_MASK_ALL};
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_filter(&filter));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));
    if (s_csi_supported) esp_wifi_set_csi(true);
}

void app_main(void) {
    strncpy(s_chip, CONFIG_IDF_TARGET, sizeof(s_chip) - 1);
    s_chip_len = (uint8_t)strlen(s_chip);
    set_sensitivity(s_sensitivity);

    init_uart();

    const esp_timer_create_args_t timer_args = {
        .callback = tick_cb,
        .name = "wifeye",
    };
    esp_timer_handle_t timer;
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, WIFEYE_TICK_MS * 1000));

    xTaskCreate(uart_task, "uart_rx", 3072, NULL, 6, NULL);

    init_wifi();
}
