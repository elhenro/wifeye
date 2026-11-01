/*
 * Heartbeat - ESP32 firmware.
 *
 * Passive WiFi CSI motion sensor: hops onto the busiest 2.4 GHz channel,
 * sniffs management frames (beacons/probes), and streams a motion intensity
 * derived from channel-state-information amplitude deviations to the
 * Flipper over UART.
 *
 * Tested on the official Flipper Zero WiFi devboard (ESP32-S2-WROVER,
 * UART0 on GPIO43/GPIO44, 4 MB flash). The CSI API is the generic ESP-IDF
 * one, so other ESP32 variants with SOC_WIFI_CSI_SUPPORT build too - only
 * the UART pin block below is S2-specific.
 *
 * Tuning knobs, in order of usefulness:
 *   HB_MOTION_GAIN   - overall sensitivity of the intensity scale
 *   HB_BASE_ALPHA    - how fast the no-motion baseline re-learns the room
 *   HB_CONTACT_THR   - default event threshold (0..10 sensitivity overrides)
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

#include "protocol.h"

#define HB_UART_PORT UART_NUM_0
#define HB_UART_BAUD 230400
#define HB_UART_RX_BUF 512
#define HB_UART_TX_BUF 2048

#define HB_TICK_MS 50 /* 20 Hz motion stream */
#define HB_HELLO_TICKS 40 /* hello every 2 s */
#define HB_RATE_WINDOW_TICKS 20 /* frame rate window: 1 s */
#define HB_PRESENCE_TICKS 8 /* >thr/2 for 400 ms => presence */

#define HB_MOTION_GAIN 12
#define HB_BASE_ALPHA 16 /* baseline follow: 1/16 per quiet frame */
#define HB_BASE_QUIET_DEV 6 /* adapt baseline only below 6% deviation */
#define HB_COOLDOWN_US 900000
#define HB_MAX_SUBCARRIERS 64

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

/* CSI callback state (WiFi task), motion math happens there. */
static int16_t s_base[HB_MAX_SUBCARRIERS];
static uint8_t s_base_n;
static bool s_base_ready;
static uint16_t s_motion_ema;
static int8_t s_rssi;
static uint32_t s_frames;
static bool s_csi_supported;

/* Timer task state. */
static uint16_t s_contact_thr = 400;
static uint8_t s_sensitivity = 5;
static uint16_t s_peak;
static uint64_t s_last_contact_us;
static uint16_t s_presence_ticks;
static bool s_presence;
static uint32_t s_rate_frames;
static uint32_t s_rate_last_frames;
static uint8_t s_rate;
static uint8_t s_flags;
static uint32_t s_ticks;

static uart_port_t s_uart = HB_UART_PORT;
static QueueHandle_t s_uart_queue;

static uint8_t s_tx_buf[HB_MAX_PAYLOAD + HB_FRAME_OVERHEAD];

static uint8_t s_chip_len;
static char s_chip[HB_CHIP_NAME_MAX];

static void send_frame(uint8_t type, const uint8_t* payload, uint8_t len) {
    size_t n = hb_encode(s_tx_buf, type, payload, len);
    if (n) uart_write_bytes(s_uart, (const char*)s_tx_buf, n);
}

static void send_hello(void) {
    uint8_t pl[HB_HELLO_FIXED_SIZE + HB_CHIP_NAME_MAX];
    pl[0] = HB_PROTO_VERSION_MAJOR;
    pl[1] = HB_PROTO_VERSION_MINOR;
    pl[2] = s_sensitivity;
    pl[3] = s_csi_supported ? 1 : 0;
    pl[4] = s_chip_len;
    memcpy(&pl[5], s_chip, s_chip_len);
    send_frame(HbMsgHello, pl, (uint8_t)(HB_HELLO_FIXED_SIZE + s_chip_len));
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

    uint8_t n = (uint8_t)(info->len / 2);
    if (n > HB_MAX_SUBCARRIERS) n = HB_MAX_SUBCARRIERS;
    if (n != s_base_n) {
        s_base_n = n;
        ready = false;
    }

    int32_t dev_sum = 0;
    for (uint8_t i = 0; i < n; i++) {
        int ci = info->buf[2 * i];
        int cq = info->buf[2 * i + 1];
        int mag = (ci < 0 ? -ci : ci) + (cq < 0 ? -cq : cq);

        if (!ready) {
            s_base[i] = (int16_t)mag;
            continue;
        }

        int32_t ref = s_base[i] + 8;
        int32_t diff = mag - s_base[i];
        dev_sum += (diff < 0 ? -diff : diff) * 100 / ref;

        if (diff < 0) diff = -diff;
        if (diff * 100 < ref * HB_BASE_QUIET_DEV) {
            s_base[i] = (int16_t)(s_base[i] + (mag - s_base[i]) / HB_BASE_ALPHA);
        }
    }

    if (!ready) {
        portENTER_CRITICAL(&s_mux);
        s_base_ready = true;
        portEXIT_CRITICAL(&s_mux);
        return;
    }

    int32_t mean = dev_sum / n; /* percent deviation from baseline */
    int32_t raw = mean * HB_MOTION_GAIN;
    if (raw > 1000) raw = 1000;
    if (raw < 0) raw = 0;

    portENTER_CRITICAL(&s_mux);
    s_motion_ema = (uint16_t)((s_motion_ema * 3 + raw) / 4);
    portEXIT_CRITICAL(&s_mux);
}

static void calibrate(void) {
    portENTER_CRITICAL(&s_mux);
    s_base_ready = false;
    s_motion_ema = 0;
    portEXIT_CRITICAL(&s_mux);
}

static void set_sensitivity(uint8_t sens) {
    if (sens > 10) sens = 10;
    s_sensitivity = sens;
    s_contact_thr = (uint16_t)(600 - sens * 40);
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

    uint8_t best = 6;
    uint8_t best_count = 0;
    if (esp_wifi_scan_get_ap_records(&count, recs) == ESP_OK) {
        uint8_t per_channel[14] = {0};
        for (uint16_t i = 0; i < count; i++) {
            uint8_t ch = recs[i].primary;
            if (ch >= 1 && ch <= 13) per_channel[ch]++;
        }
        for (uint8_t ch = 1; ch <= 13; ch++) {
            if (per_channel[ch] > best_count) {
                best_count = per_channel[ch];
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
    uint32_t frames;
    portENTER_CRITICAL(&s_mux);
    motion = s_motion_ema;
    rssi = s_rssi;
    frames = s_frames;
    portEXIT_CRITICAL(&s_mux);

    uint8_t pl[HB_MOTION_PAYLOAD_SIZE];
    hb_put_u16(&pl[0], motion);
    pl[2] = (uint8_t)rssi;
    pl[3] = s_presence ? 1 : 0;
    pl[4] = s_rate;
    uint8_t flags = s_flags;
    if (s_base_ready) flags |= HB_FLAG_CALIBRATED;
    pl[5] = flags;
    send_frame(HbMsgMotion, pl, sizeof(pl));

    (void)frames;
}

static void tick_cb(void* arg) {
    (void)arg;
    uint64_t now_us = esp_timer_get_time();

    uint16_t motion;
    uint32_t frames;
    portENTER_CRITICAL(&s_mux);
    motion = s_motion_ema;
    frames = s_frames;
    portEXIT_CRITICAL(&s_mux);

    /* Presence hysteresis. */
    if (motion > s_contact_thr / 2) {
        if (s_presence_ticks < HB_PRESENCE_TICKS) s_presence_ticks++;
    } else {
        if (s_presence_ticks) s_presence_ticks--;
    }
    s_presence = s_presence_ticks >= HB_PRESENCE_TICKS;

    /* Contact = rate limited rising event above the threshold. Peak is the
     * strongest sample seen since the previous event. */
    if (motion > s_contact_thr) {
        if (motion > s_peak) s_peak = motion;
        if (s_peak && (now_us - s_last_contact_us) > HB_COOLDOWN_US) {
            uint8_t pl[HB_CONTACT_PAYLOAD_SIZE];
            hb_put_u16(&pl[0], s_peak);
            pl[2] = (uint8_t)s_rssi;
            send_frame(HbMsgContact, pl, sizeof(pl));
            s_last_contact_us = now_us;
            s_peak = 0;
        }
    } else {
        s_peak = 0;
    }

    /* Frame rate once per second. */
    if (++s_ticks % HB_RATE_WINDOW_TICKS == 0) {
        uint32_t delta = frames - s_rate_frames;
        s_rate_frames = frames;
        s_rate = delta > 255 ? 255 : (uint8_t)delta;
        s_flags = (delta == 0) ? HB_FLAG_NO_FRAMES : 0;
    }

    send_motion();
    if (s_ticks % HB_HELLO_TICKS == 0) send_hello();
}

/* ------------------------------------------------------------------ UART */

static void handle_command(const uint8_t* pl, uint8_t len) {
    if (len < HB_COMMAND_PAYLOAD_SIZE) return;
    switch (pl[0]) {
    case HbCmdCalibrate:
        calibrate();
        break;
    case HbCmdSensitivity:
        set_sensitivity(pl[1]);
        break;
    default:
        break;
    }
}

static void uart_task(void* arg) {
    (void)arg;
    uint8_t buf[128];
    HbParser parser = {0};

    for (;;) {
        uart_event_t ev;
        if (xQueueReceive(s_uart_queue, &ev, portMAX_DELAY) != pdTRUE) continue;
        if (ev.type != UART_DATA) continue;

        int len = uart_read_bytes(s_uart, buf, sizeof(buf), 0);
        for (int i = 0; i < len; i++) {
            uint8_t type, plen, payload[HB_MAX_PAYLOAD];
            if (hb_parser_feed(&parser, buf[i], &type, &plen, payload) &&
                type == HbMsgCommand) {
                handle_command(payload, plen);
            }
        }
    }
}

static void init_uart(void) {
    uart_config_t cfg = {
        .baud_rate = HB_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(s_uart, HB_UART_RX_BUF, HB_UART_TX_BUF, 8, &s_uart_queue, 0));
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

    wifi_promiscuous_filter_t filter = {.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT};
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
        .name = "heartbeat",
    };
    esp_timer_handle_t timer;
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, HB_TICK_MS * 1000));

    xTaskCreate(uart_task, "uart_rx", 3072, NULL, 6, NULL);

    init_wifi();
}
