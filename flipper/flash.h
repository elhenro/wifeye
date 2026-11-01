#pragma once

#include <gui/canvas.h>

/* Flashes this app's ESP32 firmware onto the devboard from the SD card, so a
 * board running something else can be switched back without a computer.
 *
 * Files come from the release bundle, unpacked as:
 *   /ext/apps_data/wifeye/bootloader.bin        @ 0x1000
 *   /ext/apps_data/wifeye/partition-table.bin   @ 0x8000
 *   /ext/apps_data/wifeye/wifeye.bin            @ 0x10000
 *
 * The transport is the ESP32 ROM bootloader protocol over the same USART the
 * app uses for telemetry, so the caller must release the port before starting.
 */

typedef enum {
    WifeyeFlashIdle,
    WifeyeFlashRunning,
    WifeyeFlashDone,
    WifeyeFlashError,
} WifeyeFlashState;

typedef struct WifeyeFlasher WifeyeFlasher;

WifeyeFlasher* wifeye_flasher_alloc(void);
void wifeye_flasher_free(WifeyeFlasher* flasher);

/** Re-scan the SD card for the firmware files (call when the flash screen opens). */
void wifeye_flasher_refresh(WifeyeFlasher* flasher);

/** True when all three firmware files are on the SD card. */
bool wifeye_flasher_files_ready(const WifeyeFlasher* flasher);

/** True while the flash thread is writing. */
bool wifeye_flasher_busy(const WifeyeFlasher* flasher);

WifeyeFlashState wifeye_flasher_state(const WifeyeFlasher* flasher);

/** Spawn the flash thread. Caller must have released the USART first. */
void wifeye_flasher_start(WifeyeFlasher* flasher);

void wifeye_flasher_draw(Canvas* canvas, const WifeyeFlasher* flasher);
