/*
 * Heartbeat - Flipper Zero app.
 *
 * Draws a PPI-style radar fed by CSI motion frames from the WiFi devboard
 * over USART (Flipper pins 13/14 <-> ESP32 UART0).
 *
 * Keys:  Up/Down = sensitivity, OK = recalibrate, Back = exit.
 */

#include <furi.h>
#include <furi_hal.h>
#include <gui/gui.h>
#include <input/input.h>
#include <math.h>
#include <stdio.h>
#include <notification/notification.h>
#include <notification/notification_messages.h>

#include "protocol.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define HB_RX_RING 256
#define HB_CONTACT_MAX 8
#define HB_CONTACT_LIFE_MS 8000
#define HB_LINK_TIMEOUT_MS 1500
#define HB_NO_SIGNAL_MS 1500
#define HB_FRAME_PERIOD_MS 30
#define HB_SWEEP_PERIOD_MS 2400
#define HB_CALIB_FLASH_MS 1500

#define HB_RADAR_CX 30
#define HB_RADAR_CY 34
#define HB_RADAR_R 21

typedef struct {
    uint8_t angle;
    uint16_t peak;
    uint32_t born;
} HbContact;

typedef struct {
    FuriMessageQueue* queue;
    ViewPort* view_port;
    Gui* gui;
    NotificationApp* notifications;
    FuriHalSerialHandle* serial;
    HbParser parser;

    /* ISR -> main thread ring buffer. */
    uint8_t rx_buf[HB_RX_RING];
    volatile uint32_t rx_head;
    volatile uint32_t rx_tail;

    /* Link / sensor identity. */
    bool link_ok;
    uint32_t last_motion_ms;
    char chip[HB_CHIP_NAME_MAX + 1];
    uint8_t fw_major;
    uint8_t fw_minor;
    bool sensor_csi;

    /* Latest motion frame. */
    uint16_t motion;
    uint16_t motion_disp;
    int8_t rssi;
    bool presence;
    uint8_t rate;
    uint8_t flags;
    uint8_t sensitivity;

    /* Contact blips. */
    HbContact contacts[HB_CONTACT_MAX];
    uint8_t contact_next;
    uint16_t contact_total;
    uint32_t last_vibro_ms;

    uint32_t calib_flash_until;
    bool running;
} HeartbeatApp;

typedef struct {
    InputKey key;
    InputType type;
} HbInputEvent;

/* ------------------------------------------------------------- telemetry */

static void hb_send_command(HeartbeatApp* app, uint8_t cmd, uint8_t arg) {
    if (!app->serial) return;
    uint8_t payload[HB_COMMAND_PAYLOAD_SIZE] = {cmd, arg};
    uint8_t frame[HB_COMMAND_PAYLOAD_SIZE + HB_FRAME_OVERHEAD];
    size_t n = hb_encode(frame, HbMsgCommand, payload, sizeof(payload));
    if (n) furi_hal_serial_tx(app->serial, frame, n);
}

static uint16_t hb_sweep_angle(uint32_t now) {
    uint32_t phase = now % HB_SWEEP_PERIOD_MS;
    return (uint16_t)((phase * 360) / HB_SWEEP_PERIOD_MS);
}

static void hb_add_contact(HeartbeatApp* app, uint16_t peak, int8_t rssi) {
    uint32_t now = furi_get_tick();
    HbContact* c = &app->contacts[app->contact_next];
    app->contact_next = (uint8_t)((app->contact_next + 1) % HB_CONTACT_MAX);
    c->angle = (uint8_t)hb_sweep_angle(now);
    c->peak = peak ? peak : 1;
    c->born = now;
    if (app->contact_total < UINT16_MAX) app->contact_total++;

    (void)rssi;
    if (app->notifications && (now - app->last_vibro_ms) > 1200) {
        app->last_vibro_ms = now;
        notification_message(app->notifications, &sequence_single_vibro);
    }
}

static void hb_handle_frame(HeartbeatApp* app, uint8_t type, const uint8_t* pl, uint8_t len) {
    uint32_t now = furi_get_tick();

    switch (type) {
    case HbMsgHello:
        if (len < HB_HELLO_FIXED_SIZE) break;
        app->fw_major = pl[0];
        app->fw_minor = pl[1];
        app->sensitivity = pl[2];
        app->sensor_csi = pl[3] != 0;
        {
            uint8_t chip_len = pl[4];
            if (chip_len > HB_CHIP_NAME_MAX) chip_len = HB_CHIP_NAME_MAX;
            if (chip_len > len - HB_HELLO_FIXED_SIZE) chip_len = (uint8_t)(len - HB_HELLO_FIXED_SIZE);
            memcpy(app->chip, &pl[5], chip_len);
            app->chip[chip_len] = '\0';
        }
        break;
    case HbMsgMotion:
        if (len < HB_MOTION_PAYLOAD_SIZE) break;
        app->motion = hb_get_u16(&pl[0]);
        app->rssi = (int8_t)pl[2];
        app->presence = pl[3] != 0;
        app->rate = pl[4];
        app->flags = pl[5];
        app->last_motion_ms = now;
        app->link_ok = true;
        break;
    case HbMsgContact:
        if (len < HB_CONTACT_PAYLOAD_SIZE) break;
        hb_add_contact(app, hb_get_u16(&pl[0]), (int8_t)pl[2]);
        break;
    default:
        break;
    }
}

static void hb_drain_rx(HeartbeatApp* app) {
    uint8_t type, len, payload[HB_MAX_PAYLOAD];
    while (app->rx_tail != app->rx_head) {
        uint8_t byte = app->rx_buf[app->rx_tail];
        app->rx_tail = (app->rx_tail + 1) & (HB_RX_RING - 1);
        if (hb_parser_feed(&app->parser, byte, &type, &len, payload)) {
            hb_handle_frame(app, type, payload, len);
        }
    }
}

/* -------------------------------------------------------------- drawing */

static const char* hb_chip_label(const char* id) {
    if (!strcmp(id, "esp32s2")) return "ESP32-S2";
    if (!strcmp(id, "esp32s3")) return "ESP32-S3";
    if (!strcmp(id, "esp32c3")) return "ESP32-C3";
    if (!strcmp(id, "esp32c6")) return "ESP32-C6";
    if (!strcmp(id, "esp32c5")) return "ESP32-C5";
    if (!strcmp(id, "esp32")) return "ESP32";
    return id[0] ? id : "ESP32";
}

static void hb_draw_radar(Canvas* canvas, HeartbeatApp* app, uint32_t now) {
    const int cx = HB_RADAR_CX;
    const int cy = HB_RADAR_CY;
    const int r = HB_RADAR_R;

    canvas_set_color(canvas, ColorWhite);
    canvas_draw_circle(canvas, cx, cy, r);
    canvas_draw_circle(canvas, cx, cy, (size_t)(r * 2 / 3));
    canvas_draw_circle(canvas, cx, cy, (size_t)(r / 3));

    /* Crosshair. */
    canvas_draw_dot(canvas, cx, cy - r);
    canvas_draw_dot(canvas, cx, cy + r);
    canvas_draw_dot(canvas, cx - r, cy);
    canvas_draw_dot(canvas, cx + r, cy);

    /* Contact blips: position encodes the sweep angle when the motion event
     * happened; distance encodes its peak intensity. Dither = age fade. */
    for (size_t i = 0; i < HB_CONTACT_MAX; i++) {
        const HbContact* c = &app->contacts[i];
        uint32_t age = now - c->born;
        if (age > HB_CONTACT_LIFE_MS) continue;

        int dist = 5 + (int)((uint32_t)c->peak * (r - 7) / 1000);
        if (dist > r - 2) dist = r - 2;
        float a = (float)c->angle * (float)M_PI / 180.0f;
        int x = cx + (int)lroundf(cosf(a) * (float)dist);
        int y = cy + (int)lroundf(sinf(a) * (float)dist);

        if (age < 2500) {
            canvas_draw_disc(canvas, x, y, 2);
        } else if (age < 6000) {
            canvas_draw_disc(canvas, x, y, 1);
            canvas_draw_circle(canvas, x, y, 2);
        } else {
            canvas_draw_dot(canvas, x, y);
        }
    }

    /* Sweep with a fading wedge trail. */
    uint16_t angle = hb_sweep_angle(now);
    for (int i = 23; i >= 0; i--) {
        float a = (float)((angle + 360 - (uint16_t)(i * 4)) % 360) * (float)M_PI / 180.0f;
        float dx = cosf(a);
        float dy = sinf(a);
        int step = (i < 8) ? 1 : (i < 16) ? 2 : 3;
        for (int rr = 4; rr <= r; rr += step) {
            canvas_draw_dot(canvas, cx + (int)lroundf(dx * (float)rr),
                            cy + (int)lroundf(dy * (float)rr));
        }
    }

    float sa = (float)angle * (float)M_PI / 180.0f;
    canvas_draw_line(canvas, cx, cy, cx + (int)lroundf(cosf(sa) * (float)r),
                     cy + (int)lroundf(sinf(sa) * (float)r));
}

static void hb_draw_no_link(Canvas* canvas, HeartbeatApp* app) {
    uint32_t now = furi_get_tick();
    if (app->link_ok && (now - app->last_motion_ms) < HB_NO_SIGNAL_MS) return;

    canvas_set_color(canvas, ColorBlack);
    canvas_draw_rbox(canvas, 9, 15, 110, 34, 3);
    canvas_set_color(canvas, ColorWhite);
    canvas_draw_rframe(canvas, 9, 15, 110, 34, 3);

    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str_aligned(canvas, 64, 26, AlignCenter, AlignCenter, "NO SIGNAL");
    canvas_set_font(canvas, FontSecondary);
    char line[32];
    snprintf(line, sizeof(line), "no data from %s", hb_chip_label(app->chip));
    canvas_draw_str_aligned(canvas, 64, 41, AlignCenter, AlignCenter, line);

    const char* hint = app->serial ? "check UART wiring" : "UART busy";
    canvas_draw_str_aligned(canvas, 64, 55, AlignCenter, AlignCenter, hint);
}

static void hb_draw_callback(Canvas* canvas, void* context) {
    HeartbeatApp* app = context;
    uint32_t now = furi_get_tick();

    canvas_clear(canvas);
    canvas_set_font(canvas, FontSecondary);
    canvas_set_color(canvas, ColorWhite);
    canvas_draw_str(canvas, 2, 9, "HEARTBEAT");

    /* Presence / clear pill. */
    bool motion_now = app->presence && app->link_ok;
    const char* pill = motion_now ? "MOTION" : "CLEAR";
    int pill_w = motion_now ? 44 : 38;
    int pill_x = 126 - pill_w;
    if (motion_now) {
        canvas_draw_rbox(canvas, pill_x, 1, pill_w, 10, 2);
        canvas_set_color(canvas, ColorBlack);
        canvas_draw_str_aligned(canvas, pill_x + pill_w / 2, 6, AlignCenter, AlignCenter, pill);
        canvas_set_color(canvas, ColorWhite);
    } else {
        canvas_draw_rframe(canvas, pill_x, 1, pill_w, 10, 2);
        canvas_draw_str_aligned(canvas, pill_x + pill_w / 2, 6, AlignCenter, AlignCenter, pill);
    }

    hb_draw_radar(canvas, app, now);

    /* Motion bar. */
    canvas_draw_frame(canvas, 62, 16, 63, 7);
    int fill = (int)((uint32_t)app->motion_disp * 61 / 1000);
    if (fill > 0) canvas_draw_box(canvas, 63, 17, (size_t)fill, 5);

    /* Session contacts still on screen. */
    int active = 0;
    for (size_t i = 0; i < HB_CONTACT_MAX; i++) {
        if ((now - app->contacts[i].born) <= HB_CONTACT_LIFE_MS &&
            app->contacts[i].born != 0)
            active++;
    }
    char line[24];
    snprintf(line, sizeof(line), "TARGETS %d", active);
    canvas_draw_str(canvas, 62, 32, line);

    snprintf(line, sizeof(line), "RSSI %d", app->link_ok ? app->rssi : 0);
    canvas_draw_str(canvas, 62, 42, line);

    snprintf(line, sizeof(line), "SENS %u", app->sensitivity);
    canvas_draw_str(canvas, 62, 52, line);

    if (now < app->calib_flash_until) {
        canvas_draw_str_aligned(canvas, 91, 62, AlignCenter, AlignCenter, "CALIBRATING");
    } else {
        canvas_draw_str_aligned(canvas, 91, 62, AlignCenter, AlignCenter, "OK CAL");
    }

    hb_draw_no_link(canvas, app);
}

/* ---------------------------------------------------------------- input */

static void hb_input_callback(InputEvent* event, void* context) {
    HeartbeatApp* app = context;
    HbInputEvent ev = {.key = event->key, .type = event->type};
    furi_message_queue_put(app->queue, &ev, 0);
}

static void hb_handle_input(HeartbeatApp* app, const HbInputEvent* ev) {
    if (ev->type != InputTypePress && ev->type != InputTypeRepeat) return;

    switch (ev->key) {
    case InputKeyBack:
        app->running = false;
        break;
    case InputKeyOk:
        if (ev->type != InputTypePress) break;
        hb_send_command(app, HbCmdCalibrate, 0);
        app->calib_flash_until = furi_get_tick() + HB_CALIB_FLASH_MS;
        break;
    case InputKeyUp:
        if (ev->type != InputTypePress) break;
        if (app->sensitivity < 10) app->sensitivity++;
        hb_send_command(app, HbCmdSensitivity, app->sensitivity);
        break;
    case InputKeyDown:
        if (ev->type != InputTypePress) break;
        if (app->sensitivity > 0) app->sensitivity--;
        hb_send_command(app, HbCmdSensitivity, app->sensitivity);
        break;
    default:
        break;
    }
}

/* ----------------------------------------------------------------- UART */

static void hb_serial_rx_callback(
    FuriHalSerialHandle* handle,
    FuriHalSerialRxEvent event,
    void* context) {
    HeartbeatApp* app = context;
    if (event != FuriHalSerialRxEventData) return;

    while (furi_hal_serial_async_rx_available(handle)) {
        uint8_t byte = furi_hal_serial_async_rx(handle);
        uint32_t head = app->rx_head;
        uint32_t next = (head + 1) & (HB_RX_RING - 1);
        if (next != app->rx_tail) {
            app->rx_buf[head] = byte;
            app->rx_head = next;
        }
    }
}

/* ------------------------------------------------------------------ app */

int32_t heartbeat_app(void* p) {
    (void)p;

    HeartbeatApp* app = malloc(sizeof(HeartbeatApp));
    memset(app, 0, sizeof(HeartbeatApp));
    app->running = true;
    app->sensitivity = 5;
    app->queue = furi_message_queue_alloc(8, sizeof(HbInputEvent));

    app->notifications = furi_record_open(RECORD_NOTIFICATION);

    app->view_port = view_port_alloc();
    view_port_draw_callback_set(app->view_port, hb_draw_callback, app);
    view_port_input_callback_set(app->view_port, hb_input_callback, app);

    app->gui = furi_record_open(RECORD_GUI);
    gui_add_view_port(app->gui, app->view_port, GuiLayerFullscreen);

    app->serial = furi_hal_serial_control_acquire(FuriHalSerialIdUsart);
    if (app->serial) {
        furi_hal_serial_init(app->serial, 230400);
        furi_hal_serial_async_rx_start(app->serial, hb_serial_rx_callback, app, false);
    }

    while (app->running) {
        HbInputEvent ev;
        if (furi_message_queue_get(app->queue, &ev, HB_FRAME_PERIOD_MS) == FuriStatusOk) {
            hb_handle_input(app, &ev);
        }

        hb_drain_rx(app);

        uint32_t now = furi_get_tick();
        bool link = app->link_ok && (now - app->last_motion_ms) < HB_LINK_TIMEOUT_MS;
        app->link_ok = link;
        uint16_t target = link ? app->motion : 0;
        app->motion_disp = (uint16_t)((app->motion_disp * 3 + target) / 4);
        if (!link) app->presence = false;

        view_port_update(app->view_port);
    }

    if (app->serial) {
        furi_hal_serial_async_rx_stop(app->serial);
        furi_hal_serial_deinit(app->serial);
        furi_hal_serial_control_release(app->serial);
    }

    gui_remove_view_port(app->gui, app->view_port);
    view_port_free(app->view_port);
    furi_record_close(RECORD_GUI);
    furi_record_close(RECORD_NOTIFICATION);
    furi_message_queue_free(app->queue);
    free(app);

    return 0;
}
