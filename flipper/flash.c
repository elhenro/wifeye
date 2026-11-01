#include "flash.h"
#include "esp_rom.h"

#include <furi.h>
#include <furi_hal_serial.h>
#include <furi_hal_serial_control.h>
#include <storage/storage.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* ESP32 ROM bootloader over SLIP. Reference implementation for this app is
 * esptool's serial protocol: 8-byte request header, SLIP-escaped, framed by
 * 0xC0, answered by a response frame with a status byte. Framing lives in
 * esp_rom.h so the host test can check it against esptool's bytes. */

#define WIFEYE_ROM_SYNC 0x08u
#define WIFEYE_ROM_FLASH_BEGIN 0x02u
#define WIFEYE_ROM_FLASH_DATA 0x03u
#define WIFEYE_ROM_FLASH_END 0x04u

/* esptool flashes the S2's ROM in 1 KiB blocks (ESP32S2ROM.FLASH_WRITE_SIZE);
 * larger blocks are not what the ROM is exercised with. */
#define WIFEYE_FLASH_BLOCK 0x400u
/* FLASH_BEGIN carries the 4 KiB erase size and the 1 KiB write block
 * separately; wifeye_rom_flash_begin derives the erase size itself. */
#define WIFEYE_FLASH_BAUD 115200u
#define WIFEYE_SYNC_TRIES 40u
#define WIFEYE_SYNC_TIMEOUT_MS 250u
#define WIFEYE_CMD_TIMEOUT_MS 3000u
/* esptool retries every ROM command three times; a single lost ACK otherwise
 * kills a whole flash. */
#define WIFEYE_CMD_TRIES 3u
/* A failed part means the chip probably browned out and restarted its loader,
 * so the only cheap recovery is a fresh sync and a full re-flash. */
#define WIFEYE_FLASH_ROUNDS 3u
/* esptool allows ~30 s/MB for a ROM erase; ours targets a ~450 KB image. */
#define WIFEYE_ERASE_TIMEOUT_MS 30000u

#define WIFEYE_FLASH_RX_RING 1024u
#define WIFEYE_RESET_TIMEOUT_MS 4000u

typedef struct {
    const char* name;
    uint32_t addr;
    uint8_t from;
    uint8_t to;
} WifeyeFlashPart;

/* ESP32-S2 addresses; the bootloader moved to 0x0000 on later chips, this
 * firmware only targets S2. */
static const WifeyeFlashPart wifeye_flash_parts[] = {
    {"bootloader.bin", 0x1000, 0, 25},
    {"partition-table.bin", 0x8000, 25, 40},
    {"wifeye.bin", 0x10000, 40, 100},
};

#define WIFEYE_FLASH_PART_COUNT (sizeof(wifeye_flash_parts) / sizeof(wifeye_flash_parts[0]))
#define WIFEYE_FLASH_DIR EXT_PATH("apps_data/wifeye")
#define WIFEYE_FLASH_VERIFY_MS 700u

struct WifeyeFlasher {
    FuriThread* thread;
    FuriHalSerialHandle* serial;

    volatile WifeyeFlashState state;
    volatile uint8_t progress;
    char status[24];
    char error[48];

    bool files_ready;
    /* The ROM still answered SYNC after FLASH_END: the chip never left its
     * loader, so the new firmware is not running and only a RESET helps. */
    bool stuck_in_loader;

    uint8_t fail_code;
    uint32_t fail_ms;
    uint16_t fail_n;

    uint8_t rx[WIFEYE_FLASH_RX_RING];
    volatile uint32_t rx_head;
    volatile uint32_t rx_tail;

    uint8_t* raw;
    uint8_t* enc;
    uint8_t resp[64];
};

/* ------------------------------------------------------------------- log */

/** Append one line to <sd>/apps_data/wifeye/flash.log. Flashing is a one-shot
 * button dance on a device with no console, so the log is the only evidence
 * that survives a failed attempt. */
static void wifeye_flasher_log(WifeyeFlasher* flasher, const char* fmt, ...) {
    UNUSED(flasher);
    char line[80];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line, sizeof(line) - 2, fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if (n > (int)sizeof(line) - 2) n = (int)sizeof(line) - 2;
    line[n++] = '\n';

    Storage* storage = furi_record_open(RECORD_STORAGE);
    File* file = storage_file_alloc(storage);
    if (storage_file_open(file, EXT_PATH("apps_data/wifeye/flash.log"), FSAM_WRITE, FSOM_OPEN_APPEND)) {
        storage_file_write(file, line, (size_t)n);
        storage_file_close(file);
    }
    storage_file_free(file);
    furi_record_close(RECORD_STORAGE);
}

/* ------------------------------------------------------------------ rx/tx */

static void wifeye_flasher_rx_callback(
    FuriHalSerialHandle* handle,
    FuriHalSerialRxEvent event,
    void* context) {
    WifeyeFlasher* flasher = context;
    (void)event;
    while (furi_hal_serial_async_rx_available(handle)) {
        uint8_t byte = furi_hal_serial_async_rx(handle);
        uint32_t head = flasher->rx_head;
        uint32_t next = (head + 1) & (WIFEYE_FLASH_RX_RING - 1);
        if (next != flasher->rx_tail) {
            flasher->rx[head] = byte;
            flasher->rx_head = next;
        }
    }
}

static size_t wifeye_flasher_read(WifeyeFlasher* flasher, uint8_t* out, size_t len, uint32_t timeout_ms) {
    uint32_t deadline = furi_get_tick() + furi_ms_to_ticks(timeout_ms);
    size_t got = 0;
    while (got < len && furi_get_tick() < deadline) {
        if (flasher->rx_tail != flasher->rx_head) {
            out[got++] = flasher->rx[flasher->rx_tail];
            flasher->rx_tail = (flasher->rx_tail + 1) & (WIFEYE_FLASH_RX_RING - 1);
        } else {
            furi_delay_ms(1);
        }
    }
    return got;
}

/** Wait for one response frame. SLIP delimiters are dropped, escapes undone,
 * and the frame is accepted only when its direction byte says "response" and
 * the ROM's status byte is zero. The failure details land in fail_* so the log
 * tells a timeout apart from a NAK and from line noise. */
static uint8_t wifeye_flasher_wait_ok(WifeyeFlasher* flasher, uint32_t timeout_ms) {
    uint32_t start = furi_get_tick();
    uint32_t deadline = start + furi_ms_to_ticks(timeout_ms);
    uint8_t byte;
    bool started = false;
    bool escaped = false;
    size_t n = 0;
    memset(flasher->resp, 0xFF, sizeof(flasher->resp));

    while (furi_get_tick() < deadline) {
        if (wifeye_flasher_read(flasher, &byte, 1, 10) == 0) continue;
        if (!started) {
            if (byte == WIFEYE_SLIP_END) started = true;
            continue;
        }
        if (byte == WIFEYE_SLIP_END) break;
        if (escaped) {
            escaped = false;
            byte = (byte == WIFEYE_SLIP_ESC_END) ? WIFEYE_SLIP_END : WIFEYE_SLIP_ESC;
        } else if (byte == WIFEYE_SLIP_ESC) {
            escaped = true;
            continue;
        }
        if (n < sizeof(flasher->resp)) flasher->resp[n++] = byte;
    }

    uint32_t elapsed = furi_get_tick() - start;
    flasher->fail_ms = elapsed * 1000u / furi_ms_to_ticks(1000u);
    flasher->fail_n = (uint16_t)n;

    if (!started || n < 8) return 1; /* nothing back: chip reset, brownout or noise */
    if (flasher->resp[0] != 0x01) return 3;
    /* The ROM answers FLASH_BEGIN/DATA/END with a 4-byte payload whose first
     * two bytes are the status (esptool check_command), so a 8-byte frame has
     * no status to judge and counts as OK. */
    if (n < 9) return 0;
    return flasher->resp[8] == 0x00 ? 0 : 2;
}

static void wifeye_flasher_flush(WifeyeFlasher* flasher) {
    flasher->rx_tail = flasher->rx_head;
}

static bool wifeye_flasher_cmd(
    WifeyeFlasher* flasher,
    uint8_t cmd,
    const uint8_t* data,
    uint16_t len,
    uint32_t checksum,
    uint32_t timeout_ms) {
    size_t framed = 0;
    for (uint32_t attempt = 0; attempt < WIFEYE_CMD_TRIES; attempt++) {
        uint8_t* raw = flasher->raw;
        wifeye_rom_header(raw, cmd, len, checksum);
        if (len) memcpy(&raw[WIFEYE_ROM_HEADER_SIZE], data, len);
        framed = wifeye_slip_encode(flasher->enc, raw, WIFEYE_ROM_HEADER_SIZE + len);

        wifeye_flasher_flush(flasher);
        furi_hal_serial_tx(flasher->serial, flasher->enc, framed);
        uint8_t code = wifeye_flasher_wait_ok(flasher, timeout_ms);
        if (code == 0) return true;

        flasher->fail_code = code;
        if (code == 2 || code == 3) {
            char hex[3 * 16 + 1];
            size_t lim = flasher->fail_n < 16 ? flasher->fail_n : 16;
            for (size_t i = 0; i < lim; i++)
                snprintf(&hex[i * 3], 4, "%02x ", flasher->resp[i]);
            hex[lim * 3] = '\0';
            wifeye_flasher_log(flasher, "resp %s", hex);
        }
        wifeye_flasher_log(
            flasher,
            "cmd %02x len %u try %lu -> code %u n %u ms %lu",
            cmd,
            len,
            (unsigned long)attempt,
            code,
            flasher->fail_n,
            (unsigned long)flasher->fail_ms);
        furi_delay_ms(20);
    }
    return false;
}

/* ------------------------------------------------------------- ROM steps */

static bool wifeye_flasher_sync(WifeyeFlasher* flasher) {
    /* The chip answers any of these; it needs one while it sits in its ROM
     * loader, having just been reset with BOOT held. */
    uint8_t payload[36] = {0x07, 0x07, 0x12, 0x20};
    memset(&payload[4], 0x55, 32);

    for (uint32_t i = 0; i < WIFEYE_SYNC_TRIES; i++) {
        if (wifeye_flasher_cmd(
               flasher, WIFEYE_ROM_SYNC, payload, sizeof(payload), 0, WIFEYE_SYNC_TIMEOUT_MS)) {
            return true;
        }
        furi_delay_ms(50);
    }
    return false;
}

/* One SYNC attempt with a short timeout. The ROM loader answers within
 * milliseconds, a chip already running the flashed firmware cannot answer at
 * all, so a clean ACK means the board is still waiting for a RESET. */
static bool wifeye_flasher_rom_alive(WifeyeFlasher* flasher) {
    uint8_t payload[36] = {0x07, 0x07, 0x12, 0x20};
    memset(&payload[4], 0x55, sizeof(payload) - 4);

    uint8_t raw[WIFEYE_ROM_HEADER_SIZE + sizeof(payload)];
    wifeye_rom_header(raw, WIFEYE_ROM_SYNC, sizeof(payload), 0);
    memcpy(&raw[WIFEYE_ROM_HEADER_SIZE], payload, sizeof(payload));
    size_t framed = wifeye_slip_encode(flasher->enc, raw, sizeof(raw));

    wifeye_flasher_flush(flasher);
    furi_hal_serial_tx(flasher->serial, flasher->enc, framed);
    return wifeye_flasher_wait_ok(flasher, 500) == 0;
}

static bool wifeye_flasher_begin(WifeyeFlasher* flasher, uint32_t size, uint32_t offset) {
    uint8_t payload[20];
    wifeye_rom_flash_begin(payload, size, offset, WIFEYE_FLASH_BLOCK);
    return wifeye_flasher_cmd(
        flasher, WIFEYE_ROM_FLASH_BEGIN, payload, sizeof(payload), 0, WIFEYE_ERASE_TIMEOUT_MS);
}

static bool wifeye_flasher_data(
    WifeyeFlasher* flasher,
    const uint8_t* chunk,
    size_t chunk_len,
    uint32_t seq) {
    static uint8_t block[16 + WIFEYE_FLASH_BLOCK];
    memset(block, 0xFF, sizeof(block));
    memcpy(&block[16], chunk, chunk_len);

    uint32_t checksum = wifeye_rom_flash_data(block, seq, WIFEYE_FLASH_BLOCK);

    return wifeye_flasher_cmd(
        flasher, WIFEYE_ROM_FLASH_DATA, block, sizeof(block), checksum, WIFEYE_CMD_TIMEOUT_MS);
}

static bool wifeye_flasher_file(WifeyeFlasher* flasher, const WifeyeFlashPart* part) {
    /* esptool restarts the block sequence at 0 for every region it writes
     * after its own FLASH_BEGIN, so a new part must not continue the count. */
    uint32_t seq = 0;
    Storage* storage = furi_record_open(RECORD_STORAGE);
    File* file = storage_file_alloc(storage);
    char path[96];
    snprintf(path, sizeof(path), WIFEYE_FLASH_DIR "/%s", part->name);

    bool ok = false;
    uint8_t* buf = malloc(WIFEYE_FLASH_BLOCK);

    if (!storage_file_open(file, path, FSAM_READ, FSOM_OPEN_EXISTING)) {
        snprintf(flasher->error, sizeof(flasher->error), "open %.22s", part->name);
        goto out;
    }

    uint32_t size = (uint32_t)storage_file_size(file);
    wifeye_flasher_log(
        flasher,
        "part %s %lu B at %08lx",
        part->name,
        (unsigned long)size,
        (unsigned long)part->addr);

    if (!wifeye_flasher_begin(flasher, size, part->addr)) {
        snprintf(flasher->error, sizeof(flasher->error), "begin %.20s c%u", part->name, flasher->fail_code);
        goto out;
    }

    uint32_t done = 0;
    uint32_t blocks = (size + WIFEYE_FLASH_BLOCK - 1) / WIFEYE_FLASH_BLOCK;
    if (blocks == 0) blocks = 1;

    while (done < size) {
        size_t chunk = storage_file_read(file, buf, WIFEYE_FLASH_BLOCK);
        if (chunk == 0) break;
        if (!wifeye_flasher_data(flasher, buf, chunk, seq)) {
            snprintf(
                flasher->error,
                sizeof(flasher->error),
                "wr %.14s @%lu c%u",
                part->name,
                (unsigned long)done,
                flasher->fail_code);
            goto out;
        }
        seq++;
        done += chunk;
        uint32_t span = (uint32_t)(part->to - part->from);
        flasher->progress = (uint8_t)(part->from + (done * span) / (size ? size : 1));
    }

    ok = done == size;
    if (!ok) snprintf(flasher->error, sizeof(flasher->error), "short read %.22s", part->name);

out:
    free(buf);
    storage_file_close(file);
    storage_file_free(file);
    furi_record_close(RECORD_STORAGE);
    return ok;
}

/* ---------------------------------------------------------------- thread */

static int32_t wifeye_flasher_thread(void* context) {
    WifeyeFlasher* flasher = context;

    flasher->serial = furi_hal_serial_control_acquire(FuriHalSerialIdUsart);
    if (!flasher->serial) {
        snprintf(flasher->error, sizeof(flasher->error), "UART busy");
        flasher->state = WifeyeFlashError;
        return 1;
    }

    furi_hal_serial_init(flasher->serial, WIFEYE_FLASH_BAUD);
    furi_hal_serial_async_rx_start(flasher->serial, wifeye_flasher_rx_callback, flasher, false);
    wifeye_flasher_log(flasher, "-- flash start");

    bool ok = false;

    for (uint32_t round = 0; round < WIFEYE_FLASH_ROUNDS && !ok; round++) {
        if (round) {
            wifeye_flasher_log(flasher, "round %lu restart", (unsigned long)round);
            flasher->progress = 0;
        }

        snprintf(flasher->status, sizeof(flasher->status), "sync");
        if (!wifeye_flasher_sync(flasher)) {
            wifeye_flasher_log(flasher, "sync failed code %u n %u", flasher->fail_code, flasher->fail_n);
            snprintf(flasher->error, sizeof(flasher->error), "no sync: BOOT+RESET");
            continue;
        }
        wifeye_flasher_log(flasher, "synced");

        bool parts = true;
        for (size_t i = 0; i < WIFEYE_FLASH_PART_COUNT; i++) {
            snprintf(flasher->status, sizeof(flasher->status), "%.18s", wifeye_flash_parts[i].name);
            if (!wifeye_flasher_file(flasher, &wifeye_flash_parts[i])) {
                wifeye_flasher_log(
                    flasher,
                    "part %u failed code %u ms %lu",
                    (unsigned)i,
                    flasher->fail_code,
                    (unsigned long)flasher->fail_ms);
                parts = false;
                break;
            }
        }
        if (!parts) continue;

        snprintf(flasher->status, sizeof(flasher->status), "reboot");
        uint32_t reboot = 0;
        wifeye_flasher_cmd(
            flasher, WIFEYE_ROM_FLASH_END, (const uint8_t*)&reboot, 4, 0, WIFEYE_FLASH_VERIFY_MS);
        /* FLASH_END asks the ROM to reboot, but the S2 does not always leave
         * download mode on its own - check instead of guessing. */
        furi_delay_ms(300);
        flasher->stuck_in_loader = wifeye_flasher_rom_alive(flasher);
        wifeye_flasher_log(
            flasher, "after end: rom %s", flasher->stuck_in_loader ? "still up" : "silent");
        flasher->progress = 100;
        ok = true;
    }

    if (!ok) wifeye_flasher_log(flasher, "giving up: %s", flasher->error);

    furi_hal_serial_async_rx_stop(flasher->serial);
    furi_hal_serial_deinit(flasher->serial);
    furi_hal_serial_control_release(flasher->serial);
    flasher->serial = NULL;

    flasher->state = ok ? WifeyeFlashDone : WifeyeFlashError;
    return ok ? 0 : 1;
}

/* ------------------------------------------------------------------- api */

void wifeye_flasher_refresh(WifeyeFlasher* flasher) {
    Storage* storage = furi_record_open(RECORD_STORAGE);
    flasher->files_ready = true;
    for (size_t i = 0; i < WIFEYE_FLASH_PART_COUNT; i++) {
        char path[96];
        snprintf(path, sizeof(path), "%s/%s", WIFEYE_FLASH_DIR, wifeye_flash_parts[i].name);
        if (!storage_file_exists(storage, path)) flasher->files_ready = false;
    }
    furi_record_close(RECORD_STORAGE);
}

WifeyeFlasher* wifeye_flasher_alloc(void) {
    WifeyeFlasher* flasher = malloc(sizeof(WifeyeFlasher));
    memset(flasher, 0, sizeof(WifeyeFlasher));
    flasher->state = WifeyeFlashIdle;
    flasher->raw = malloc(8 + 16 + WIFEYE_FLASH_BLOCK);
    flasher->enc = malloc(2 * (8 + 16 + WIFEYE_FLASH_BLOCK) + 2);
    wifeye_flasher_refresh(flasher);
    return flasher;
}

void wifeye_flasher_free(WifeyeFlasher* flasher) {
    if (!flasher) return;
    if (flasher->thread) {
        furi_thread_join(flasher->thread);
        furi_thread_free(flasher->thread);
    }
    free(flasher->enc);
    free(flasher->raw);
    free(flasher);
}

bool wifeye_flasher_files_ready(const WifeyeFlasher* flasher) {
    return flasher->files_ready;
}

bool wifeye_flasher_busy(const WifeyeFlasher* flasher) {
    return flasher->state == WifeyeFlashRunning;
}

WifeyeFlashState wifeye_flasher_state(const WifeyeFlasher* flasher) {
    return flasher->state;
}

void wifeye_flasher_start(WifeyeFlasher* flasher) {
    if (flasher->thread) {
        furi_thread_join(flasher->thread);
        furi_thread_free(flasher->thread);
        flasher->thread = NULL;
    }
    flasher->progress = 0;
    flasher->error[0] = '\0';
    snprintf(flasher->status, sizeof(flasher->status), "start");
    flasher->state = WifeyeFlashRunning;
    flasher->thread = furi_thread_alloc_ex("WifeyeFlash", 4096, wifeye_flasher_thread, flasher);
    furi_thread_start(flasher->thread);
}

/* ------------------------------------------------------------------ draw */

void wifeye_flasher_draw(Canvas* canvas, const WifeyeFlasher* flasher) {
    canvas_clear(canvas);
    canvas_set_color(canvas, ColorBlack);
    canvas_set_font(canvas, FontSecondary);
    canvas_draw_str(canvas, 2, 9, "FLASH ESP32-S2");

    char line[40];
    WifeyeFlashState state = flasher->state;

    if (state == WifeyeFlashRunning) {
        snprintf(line, sizeof(line), "%.20s %u%%", flasher->status, flasher->progress);
        canvas_draw_str(canvas, 2, 22, line);
        canvas_draw_frame(canvas, 2, 27, 124, 8);
        canvas_draw_box(canvas, 4, 29, (uint8_t)((120u * flasher->progress) / 100u), 4);
        canvas_draw_str(canvas, 2, 48, "do not unplug");
        canvas_draw_str(canvas, 2, 60, "flashing 115200 baud");
        return;
    }

    if (state == WifeyeFlashDone) {
        canvas_draw_str(canvas, 2, 26, "flashed");
        if (flasher->stuck_in_loader) {
            canvas_draw_str(canvas, 2, 40, "still in ROM: press");
            canvas_draw_str(canvas, 2, 52, "RESET on the devboard");
            canvas_draw_str(canvas, 2, 62, "Back = radar");
        } else {
            canvas_draw_str(canvas, 2, 40, "rebooted, running");
            canvas_draw_str(canvas, 2, 56, "Back = radar");
        }
        return;
    }

    if (state == WifeyeFlashError) {
        canvas_draw_str(canvas, 2, 26, "flash failed");
        canvas_draw_str(canvas, 2, 38, flasher->error);
        canvas_draw_str(canvas, 2, 52, "OK = retry");
        canvas_draw_str(canvas, 2, 62, "Back = radar");
        return;
    }

    if (!flasher->files_ready) {
        canvas_draw_str(canvas, 2, 26, "firmware missing on SD:");
        canvas_draw_str(canvas, 2, 38, "/ext/apps_data/wifeye/");
        canvas_draw_str(canvas, 2, 50, "bootloader/partition/wifeye");
        canvas_draw_str(canvas, 2, 62, "Back = radar");
        return;
    }

    canvas_draw_str(canvas, 2, 26, "1. hold BOOT on devboard");
    canvas_draw_str(canvas, 2, 38, "2. tap RESET, release");
    canvas_draw_str(canvas, 2, 52, "OK = flash   Back = radar");
}
