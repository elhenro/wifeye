/*
 * Wifeye - Flipper Zero app.
 *
 * Draws a PPI-style radar fed by CSI motion frames from the WiFi devboard
 * over USART (Flipper pins 13/14 <-> ESP32 UART0).
 *
 * Keys:  Up/Down = sensitivity, OK = recalibrate, Back = exit,
 *        Left = flash ESP32 firmware from SD (apps_data/wifeye).
 */

#include <furi.h>
#include <furi_hal.h>
#include <gui/gui.h>
#include <input/input.h>
#include <math.h>
#include <stdio.h>
#include <expansion/expansion.h>
#include <notification/notification.h>
#include <notification/notification_messages.h>

#include "protocol.h"
#include "flash.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define WIFEYE_RX_RING 256
#define WIFEYE_TRACK_MAX 6
#define WIFEYE_TRACK_TTL_MS 1200 /* a blip unseen this long is gone */
#define WIFEYE_TRACK_MATCH_POS 40 /* same blip if its band position moved less */
#define WIFEYE_TRACK_MIN_ENERGY 150 /* weaker runs are residual noise, not movers */
#define WIFEYE_LINK_TIMEOUT_MS 1500
#define WIFEYE_NO_SIGNAL_MS 1500
#define WIFEYE_FRAME_PERIOD_MS 30
#define WIFEYE_SWEEP_PERIOD_MS 2400
#define WIFEYE_SENS_HUD_MS 1200
#define WIFEYE_VIBRO_GAP_MS 700

#define WIFEYE_RADAR_CX 64
#define WIFEYE_RADAR_CY 29
#define WIFEYE_RADAR_R 17

typedef struct {
    uint8_t pos; /* 0..255 across the band, from the firmware */
    uint16_t energy;
    uint32_t seen;
    uint32_t born;
    bool used;
} WifeyeTrack;

typedef enum {
    WifeyeScreenRadar,
    WifeyeScreenMenu,
    WifeyeScreenFlash,
    WifeyeScreenInfo,
} WifeyeScreen;

typedef struct {
    FuriMessageQueue* queue;
    ViewPort* view_port;
    Gui* gui;
    NotificationApp* notifications;
    FuriHalSerialHandle* serial;
    Expansion* expansion;
    WifeyeParser parser;
    WifeyeFlasher* flasher;
    WifeyeScreen screen;
    uint8_t menu_index;

    /* ISR -> main thread ring buffer. */
    uint8_t rx_buf[WIFEYE_RX_RING];
    volatile uint32_t rx_head;
    volatile uint32_t rx_tail;
    volatile uint32_t rx_bytes;

    /* Link / sensor identity. */
    bool link_ok;
    uint32_t last_motion_ms;
    char chip[WIFEYE_CHIP_NAME_MAX + 1];
    uint8_t fw_major;
    uint8_t fw_minor;
    bool sensor_csi;

    /* Latest motion frame. */
    uint16_t motion;
    int8_t rssi;
    bool presence;
    uint8_t rate;
    uint8_t flags;
    uint8_t sensitivity;

    /* Tracked blips (associated across motion frames). */
    WifeyeTrack tracks[WIFEYE_TRACK_MAX];
    uint32_t last_vibro_ms;
    uint32_t sens_hud_until;

    bool running;
} WifeyeApp;

typedef struct {
    InputKey key;
    InputType type;
} WifeyeInputEvent;

/* ------------------------------------------------------------- telemetry */

static void wifeye_send_command(WifeyeApp* app, uint8_t cmd, uint8_t arg) {
    if (!app->serial) return;
    uint8_t payload[WIFEYE_COMMAND_PAYLOAD_SIZE] = {cmd, arg};
    uint8_t frame[WIFEYE_COMMAND_PAYLOAD_SIZE + WIFEYE_FRAME_OVERHEAD];
    size_t n = wifeye_encode(frame, WifeyeMsgCommand, payload, sizeof(payload));
    if (n) furi_hal_serial_tx(app->serial, frame, n);
}

static uint16_t wifeye_sweep_angle(uint32_t now) {
    uint32_t phase = now % WIFEYE_SWEEP_PERIOD_MS;
    return (uint16_t)((phase * 360) / WIFEYE_SWEEP_PERIOD_MS);
}

static uint8_t wifeye_live_tracks(WifeyeApp* app, uint32_t now) {
    uint8_t live = 0;
    for (size_t i = 0; i < WIFEYE_TRACK_MAX; i++) {
        const WifeyeTrack* t = &app->tracks[i];
        if (!t->used) continue;
        if ((now - t->seen) > WIFEYE_TRACK_TTL_MS) {
            app->tracks[i].used = false;
            continue;
        }
        live++;
    }
    return live;
}

/** Fold one cluster into the blip set. Clusters arrive at 20 Hz and their band
 * position jitters, so the nearest recent blip within WIFEYE_TRACK_MATCH_POS takes
 * the update instead of spawning a new one. */
static void wifeye_track_update(WifeyeApp* app, uint8_t pos, uint16_t energy, uint32_t now) {
    if (energy < WIFEYE_TRACK_MIN_ENERGY) return;

    int best = -1;
    int best_dist = WIFEYE_TRACK_MATCH_POS + 1;
    int free_slot = -1;
    int oldest = 0;

    for (size_t i = 0; i < WIFEYE_TRACK_MAX; i++) {
        WifeyeTrack* t = &app->tracks[i];
        if (!t->used && free_slot < 0) free_slot = (int)i;
        if (t->used && (now - t->seen) > WIFEYE_TRACK_TTL_MS) {
            t->used = false;
            if (free_slot < 0) free_slot = (int)i;
        }
        if (t->used && t->seen < app->tracks[oldest].seen) oldest = (int)i;
        if (!t->used) continue;

        int d = (int)t->pos - (int)pos;
        if (d < 0) d = -d;
        if (d < best_dist) {
            best_dist = d;
            best = (int)i;
        }
    }

    if (best >= 0) {
        WifeyeTrack* t = &app->tracks[best];
        t->pos = (uint8_t)((t->pos * 3u + pos) / 4u);
        t->energy = (uint16_t)((t->energy + energy) / 2u);
        t->seen = now;
        return;
    }

    int slot = free_slot >= 0 ? free_slot : oldest;
    WifeyeTrack* t = &app->tracks[slot];
    t->used = true;
    t->pos = pos;
    t->energy = energy;
    t->seen = now;
    t->born = now;

    if (app->notifications && (now - app->last_vibro_ms) > WIFEYE_VIBRO_GAP_MS) {
        app->last_vibro_ms = now;
        notification_message(app->notifications, &sequence_single_vibro);
    }
}

static void wifeye_handle_frame(WifeyeApp* app, uint8_t type, const uint8_t* pl, uint8_t len) {
    uint32_t now = furi_get_tick();

    switch (type) {
    case WifeyeMsgHello:
        if (len < WIFEYE_HELLO_FIXED_SIZE) break;
        app->fw_major = pl[0];
        app->fw_minor = pl[1];
        app->sensitivity = pl[2];
        app->sensor_csi = pl[3] != 0;
        {
            uint8_t chip_len = pl[4];
            if (chip_len > WIFEYE_CHIP_NAME_MAX) chip_len = WIFEYE_CHIP_NAME_MAX;
            if (chip_len > len - WIFEYE_HELLO_FIXED_SIZE) chip_len = (uint8_t)(len - WIFEYE_HELLO_FIXED_SIZE);
            memcpy(app->chip, &pl[5], chip_len);
            app->chip[chip_len] = '\0';
        }
        break;
    case WifeyeMsgMotion: {
        if (len < WIFEYE_MOTION_FIXED_SIZE) break;
        app->motion = wifeye_get_u16(&pl[0]);
        app->rssi = (int8_t)pl[2];
        app->rate = pl[3];
        app->flags = pl[4];
        app->presence = (pl[4] & WIFEYE_FLAG_PRESENCE) != 0;
        app->last_motion_ms = now;
        app->link_ok = true;

        uint8_t count = pl[5];
        if (count > WIFEYE_TARGETS_MAX) count = WIFEYE_TARGETS_MAX;
        if (len < WIFEYE_MOTION_FIXED_SIZE + count * WIFEYE_TARGET_SIZE) break;
        for (uint8_t i = 0; i < count; i++) {
            const uint8_t* t = &pl[WIFEYE_MOTION_FIXED_SIZE + i * WIFEYE_TARGET_SIZE];
            wifeye_track_update(app, t[0], wifeye_get_u16(&t[2]), now);
        }
        break;
    }
    default:
        break;
    }
}

static void wifeye_drain_rx(WifeyeApp* app) {
    uint8_t type, len, payload[WIFEYE_MAX_PAYLOAD];
    while (app->rx_tail != app->rx_head) {
        uint8_t byte = app->rx_buf[app->rx_tail];
        app->rx_tail = (app->rx_tail + 1) & (WIFEYE_RX_RING - 1);
        if (wifeye_parser_feed(&app->parser, byte, &type, &len, payload)) {
            wifeye_handle_frame(app, type, payload, len);
        }
    }
}

/* -------------------------------------------------------------- drawing */

static const char* wifeye_chip_label(const char* id) {
    if (!strcmp(id, "esp32s2")) return "ESP32-S2";
    if (!strcmp(id, "esp32s3")) return "ESP32-S3";
    if (!strcmp(id, "esp32c3")) return "ESP32-C3";
    if (!strcmp(id, "esp32c6")) return "ESP32-C6";
    if (!strcmp(id, "esp32c5")) return "ESP32-C5";
    if (!strcmp(id, "esp32")) return "ESP32";
    return id[0] ? id : "ESP32";
}

static void wifeye_draw_radar(Canvas* canvas, WifeyeApp* app, uint32_t now) {
    const int cx = WIFEYE_RADAR_CX;
    const int cy = WIFEYE_RADAR_CY;
    const int r = WIFEYE_RADAR_R;

    canvas_set_color(canvas, ColorBlack);
    canvas_draw_circle(canvas, cx, cy, r);
    canvas_draw_circle(canvas, cx, cy, (size_t)(r * 2 / 3));
    canvas_draw_circle(canvas, cx, cy, (size_t)(r / 3));
    canvas_draw_dot(canvas, cx, cy);

    /* Sweep with a fading wedge trail, under the blips. */
    uint16_t angle = wifeye_sweep_angle(now);
    for (int i = 23; i >= 0; i--) {
        float a = (float)((angle + 360 - (uint16_t)(i * 4)) % 360) * (float)M_PI / 180.0f;
        float dx = cosf(a);
        float dy = sinf(a);
        int step = (i < 8) ? 1 : (i < 16) ? 2 : 3;
        for (int rr = 3; rr <= r - 1; rr += step) {
            canvas_draw_dot(canvas, cx + (int)lroundf(dx * (float)rr),
                            cy + (int)lroundf(dy * (float)rr));
        }
    }

    float sa = (float)angle * (float)M_PI / 180.0f;
    canvas_draw_line(canvas, cx, cy, cx + (int)lroundf(cosf(sa) * (float)r),
                     cy + (int)lroundf(sinf(sa) * (float)r));

    /* Blips: angle is the band position the movement sits in, so a reflector
     * keeps its bearing while it moves; radius is the strength of the run. */
    for (size_t i = 0; i < WIFEYE_TRACK_MAX; i++) {
        const WifeyeTrack* t = &app->tracks[i];
        if (!t->used || (now - t->seen) > WIFEYE_TRACK_TTL_MS) continue;

        uint16_t energy = t->energy > 600 ? 600 : t->energy;
        int dist = 5 + (int)((uint32_t)energy * (uint32_t)(r - 7) / 600u);
        float a = (float)t->pos * (float)M_PI / 128.0f;
        int x = cx + (int)lroundf(cosf(a) * (float)dist);
        int y = cy + (int)lroundf(sinf(a) * (float)dist);

        if ((now - t->born) < 900) {
            canvas_draw_disc(canvas, x, y, 2);
        } else {
            canvas_draw_disc(canvas, x, y, 1);
        }
    }
}

static void wifeye_draw_no_link(Canvas* canvas, WifeyeApp* app) {
    uint32_t now = furi_get_tick();
    if (app->link_ok && (now - app->last_motion_ms) < WIFEYE_NO_SIGNAL_MS) return;

    canvas_set_color(canvas, ColorBlack);
    canvas_draw_rbox(canvas, 9, 15, 110, 34, 3);
    canvas_set_color(canvas, ColorWhite);
    canvas_draw_rframe(canvas, 9, 15, 110, 34, 3);

    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str_aligned(canvas, 64, 26, AlignCenter, AlignCenter, "NO SIGNAL");
    canvas_set_font(canvas, FontSecondary);
    char line[32];
    snprintf(
        line,
        sizeof(line),
        "%s rx %lu",
        wifeye_chip_label(app->chip),
        (unsigned long)app->rx_bytes);
    canvas_draw_str_aligned(canvas, 64, 41, AlignCenter, AlignCenter, line);

    const char* hint = app->serial ? "check UART wiring" : "UART busy";
    canvas_draw_str_aligned(canvas, 64, 55, AlignCenter, AlignCenter, hint);
}

static void wifeye_draw_main(Canvas* canvas, WifeyeApp* app, uint32_t now) {
    canvas_clear(canvas);
    canvas_set_font(canvas, FontSecondary);
    canvas_set_color(canvas, ColorBlack);
    canvas_draw_str(canvas, 2, 9, "WIFI EYE");

    /* Presence pill. */
    bool motion_now = app->presence && app->link_ok;
    const char* pill = motion_now ? "MOTION" : "CLEAR";
    int pill_w = 40;
    int pill_x = 126 - pill_w;
    if (motion_now) {
        canvas_draw_rbox(canvas, pill_x, 1, pill_w, 10, 2);
        canvas_set_color(canvas, ColorWhite);
        canvas_draw_str_aligned(canvas, pill_x + pill_w / 2, 6, AlignCenter, AlignCenter, pill);
        canvas_set_color(canvas, ColorBlack);
    } else {
        canvas_draw_rframe(canvas, pill_x, 1, pill_w, 10, 2);
        canvas_draw_str_aligned(canvas, pill_x + pill_w / 2, 6, AlignCenter, AlignCenter, pill);
    }

    wifeye_draw_radar(canvas, app, now);

    /* One status line: what the sensor sees right now. */
    char line[24];
    if (now < app->sens_hud_until) {
        snprintf(line, sizeof(line), "SENS %u", app->sensitivity);
    } else if (!(app->flags & WIFEYE_FLAG_CALIBRATED)) {
        snprintf(line, sizeof(line), "calibrating");
    } else {
        uint8_t live = wifeye_live_tracks(app, now);
        if (live == 0) {
            snprintf(line, sizeof(line), "still");
        } else {
            snprintf(line, sizeof(line), "%u moving", live);
        }
    }
    canvas_draw_str_aligned(canvas, WIFEYE_RADAR_CX, 52, AlignCenter, AlignCenter, line);

    wifeye_draw_no_link(canvas, app);

    canvas_set_color(canvas, ColorBlack);
    canvas_draw_str_aligned(canvas, 64, 62, AlignCenter, AlignCenter, "LEFT menu  OK calibrate");
}

static const char* const wifeye_menu_items[] = {"Radar", "Flash firmware", "Info / help"};
#define WIFEYE_MENU_COUNT ((uint8_t)(sizeof(wifeye_menu_items) / sizeof(wifeye_menu_items[0])))

static void wifeye_draw_menu(Canvas* canvas, WifeyeApp* app) {
    canvas_clear(canvas);
    canvas_set_color(canvas, ColorBlack);
    canvas_set_font(canvas, FontSecondary);
    canvas_draw_str(canvas, 2, 9, "WIFI EYE");

    for (uint8_t i = 0; i < WIFEYE_MENU_COUNT; i++) {
        int y = 20 + (int)i * 14;
        if (i == app->menu_index) {
            canvas_draw_rbox(canvas, 2, y, 124, 12, 2);
            canvas_set_color(canvas, ColorWhite);
            canvas_draw_str(canvas, 8, y + 9, wifeye_menu_items[i]);
            canvas_set_color(canvas, ColorBlack);
        } else {
            canvas_draw_str(canvas, 8, y + 9, wifeye_menu_items[i]);
        }
    }
}

static void wifeye_draw_info(Canvas* canvas, WifeyeApp* app) {
    canvas_clear(canvas);
    canvas_set_color(canvas, ColorBlack);
    canvas_set_font(canvas, FontSecondary);
    canvas_draw_str(canvas, 2, 9, "HOW IT WORKS");

    char line[40];
    snprintf(
        line,
        sizeof(line),
        "%.18s %u.%u",
        wifeye_chip_label(app->chip),
        app->fw_major,
        app->fw_minor);
    const char* rows[] = {
        "Passive WiFi CSI radar.",
        "No camera, no IR: it reads",
        "channel state on the 2.4 GHz",
        "band and reports movement.",
        line,
        "UART 13/14 @115200, 20 Hz",
    };
    for (size_t i = 0; i < sizeof(rows) / sizeof(rows[0]); i++) {
        canvas_draw_str(canvas, 2, 18 + (int)i * 7, rows[i]);
    }
    canvas_draw_str_aligned(canvas, 64, 62, AlignCenter, AlignCenter, "BACK");
}

static void wifeye_draw_callback(Canvas* canvas, void* context) {
    WifeyeApp* app = context;
    uint32_t now = furi_get_tick();

    switch (app->screen) {
    case WifeyeScreenMenu:
        wifeye_draw_menu(canvas, app);
        break;
    case WifeyeScreenFlash:
        wifeye_flasher_draw(canvas, app->flasher);
        break;
    case WifeyeScreenInfo:
        wifeye_draw_info(canvas, app);
        break;
    case WifeyeScreenRadar:
    default:
        wifeye_draw_main(canvas, app, now);
        break;
    }
}

/* ---------------------------------------------------------------- input */

static void wifeye_serial_start(WifeyeApp* app);
static void wifeye_serial_stop(WifeyeApp* app);

static void wifeye_input_callback(InputEvent* event, void* context) {
    WifeyeApp* app = context;
    WifeyeInputEvent ev = {.key = event->key, .type = event->type};
    furi_message_queue_put(app->queue, &ev, 0);
}

static void wifeye_handle_flash_input(WifeyeApp* app, const WifeyeInputEvent* ev) {
    if (ev->type != InputTypePress) return;

    if (ev->key == InputKeyBack) {
        if (wifeye_flasher_busy(app->flasher)) return;
        app->screen = WifeyeScreenMenu;
        wifeye_serial_start(app);
        return;
    }

    if (ev->key == InputKeyOk) {
        if (wifeye_flasher_busy(app->flasher)) return;
        wifeye_flasher_refresh(app->flasher);
        if (!wifeye_flasher_files_ready(app->flasher)) {
            notification_message(app->notifications, &sequence_error);
            return;
        }
        /* The ROM loader owns the USART for the whole flash. */
        wifeye_serial_stop(app);
        app->link_ok = false;
        app->presence = false;
        wifeye_flasher_start(app->flasher);
    }
}

static void wifeye_handle_menu_input(WifeyeApp* app, const WifeyeInputEvent* ev) {
    if (ev->type != InputTypePress && ev->type != InputTypeRepeat) return;

    if (ev->key == InputKeyBack) {
        app->screen = WifeyeScreenRadar;
        return;
    }
    if (ev->type != InputTypePress) return;

    if (ev->key == InputKeyUp) {
        app->menu_index = (app->menu_index + WIFEYE_MENU_COUNT - 1) % WIFEYE_MENU_COUNT;
    } else if (ev->key == InputKeyDown) {
        app->menu_index = (app->menu_index + 1) % WIFEYE_MENU_COUNT;
    } else if (ev->key == InputKeyOk) {
        switch (app->menu_index) {
        case 0:
            app->screen = WifeyeScreenRadar;
            break;
        case 1:
            /* Free the USART so the flasher can take it on OK. */
            wifeye_serial_stop(app);
            app->link_ok = false;
            app->presence = false;
            wifeye_flasher_refresh(app->flasher);
            app->screen = WifeyeScreenFlash;
            break;
        default:
            app->screen = WifeyeScreenInfo;
            break;
        }
    }
}

static void wifeye_handle_main_input(WifeyeApp* app, const WifeyeInputEvent* ev) {
    switch (ev->key) {
    case InputKeyBack:
        if (ev->type != InputTypePress) break;
        app->running = false;
        break;
    case InputKeyLeft:
        if (ev->type != InputTypePress) break;
        app->screen = WifeyeScreenMenu;
        break;
    case InputKeyOk:
        if (ev->type != InputTypePress) break;
        wifeye_send_command(app, WifeyeCmdCalibrate, 0);
        break;
    case InputKeyUp:
        if (ev->type != InputTypePress) break;
        if (app->sensitivity < 10) app->sensitivity++;
        wifeye_send_command(app, WifeyeCmdSensitivity, app->sensitivity);
        app->sens_hud_until = furi_get_tick() + WIFEYE_SENS_HUD_MS;
        break;
    case InputKeyDown:
        if (ev->type != InputTypePress) break;
        if (app->sensitivity > 0) app->sensitivity--;
        wifeye_send_command(app, WifeyeCmdSensitivity, app->sensitivity);
        app->sens_hud_until = furi_get_tick() + WIFEYE_SENS_HUD_MS;
        break;
    default:
        break;
    }
}

static void wifeye_handle_input(WifeyeApp* app, const WifeyeInputEvent* ev) {
    switch (app->screen) {
    case WifeyeScreenMenu:
        wifeye_handle_menu_input(app, ev);
        break;
    case WifeyeScreenFlash:
        wifeye_handle_flash_input(app, ev);
        break;
    case WifeyeScreenInfo:
        if (ev->type == InputTypePress && ev->key == InputKeyBack) app->screen = WifeyeScreenMenu;
        break;
    case WifeyeScreenRadar:
    default:
        wifeye_handle_main_input(app, ev);
        break;
    }
}

/* ----------------------------------------------------------------- UART */

static void wifeye_serial_rx_callback(
    FuriHalSerialHandle* handle,
    FuriHalSerialRxEvent event,
    void* context);

static void wifeye_serial_start(WifeyeApp* app) {
    if (app->serial) return;
    app->serial = furi_hal_serial_control_acquire(FuriHalSerialIdUsart);
    if (!app->serial) return;
    furi_hal_serial_init(app->serial, 230400);
    furi_hal_serial_async_rx_start(app->serial, wifeye_serial_rx_callback, app, false);
}

static void wifeye_serial_stop(WifeyeApp* app) {
    if (!app->serial) return;
    furi_hal_serial_async_rx_stop(app->serial);
    furi_hal_serial_deinit(app->serial);
    furi_hal_serial_control_release(app->serial);
    app->serial = NULL;
}

static void wifeye_serial_rx_callback(
    FuriHalSerialHandle* handle,
    FuriHalSerialRxEvent event,
    void* context) {
    WifeyeApp* app = context;
    (void)event;
    /* The event is a bitmask (data may arrive together with idle or an error
     * flag). Skipping the read on those leaves RXNE set and the IRQ re-enters
     * forever, which hangs the firmware. Always drain whatever is pending. */
    while (furi_hal_serial_async_rx_available(handle)) {
        uint8_t byte = furi_hal_serial_async_rx(handle);
        app->rx_bytes++;
        uint32_t head = app->rx_head;
        uint32_t next = (head + 1) & (WIFEYE_RX_RING - 1);
        if (next != app->rx_tail) {
            app->rx_buf[head] = byte;
            app->rx_head = next;
        }
    }
}

/* ------------------------------------------------------------------ app */

int32_t wifeye_app(void* p) {
    (void)p;

    WifeyeApp* app = malloc(sizeof(WifeyeApp));
    memset(app, 0, sizeof(WifeyeApp));
    app->running = true;
    app->sensitivity = 5;
    app->queue = furi_message_queue_alloc(8, sizeof(WifeyeInputEvent));

    app->notifications = furi_record_open(RECORD_NOTIFICATION);

    app->view_port = view_port_alloc();
    view_port_draw_callback_set(app->view_port, wifeye_draw_callback, app);
    view_port_input_callback_set(app->view_port, wifeye_input_callback, app);

    app->gui = furi_record_open(RECORD_GUI);
    gui_add_view_port(app->gui, app->view_port, GuiLayerFullscreen);

    /* The expansion service polls the USART for modules and reconfigures its
     * pins; it must be told to let go before the port can be used. */
    app->expansion = furi_record_open(RECORD_EXPANSION);
    expansion_disable(app->expansion);

    app->flasher = wifeye_flasher_alloc();
    wifeye_serial_start(app);

    while (app->running) {
        WifeyeInputEvent ev;
        if (furi_message_queue_get(app->queue, &ev, WIFEYE_FRAME_PERIOD_MS) == FuriStatusOk) {
            wifeye_handle_input(app, &ev);
        }

        wifeye_drain_rx(app);

        uint32_t now = furi_get_tick();
        bool link = app->link_ok && (now - app->last_motion_ms) < WIFEYE_LINK_TIMEOUT_MS;
        app->link_ok = link;
        if (!link) app->presence = false;

        view_port_update(app->view_port);
    }

    wifeye_serial_stop(app);
    wifeye_flasher_free(app->flasher);
    expansion_enable(app->expansion);
    furi_record_close(RECORD_EXPANSION);

    gui_remove_view_port(app->gui, app->view_port);
    view_port_free(app->view_port);
    furi_record_close(RECORD_GUI);
    furi_record_close(RECORD_NOTIFICATION);
    furi_message_queue_free(app->queue);
    free(app);

    return 0;
}
