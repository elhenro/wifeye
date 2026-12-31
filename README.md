# wifeye 🛜👁️

Passive motion radar for the Flipper Zero and its Wi-Fi devboard. The ESP32
reads 802.11 channel state information (CSI) - the per-subcarrier amplitude of
every frame it overhears - and the Flipper draws what changed since the room
was quiet. No cameras, no IR, no pairing, no traffic of its own. It only
listens.

> **Status:** works, tuned on an ESP32-S2 devboard with a few busy 2.4 GHz APs
> in range. Expect a room-scale presence/motion sense, not a tracking device:
> the radar angle is a display convention, not a bearing.

<!-- Drop captures in docs/screenshots/ and uncomment:
| Idle | Motion |
|------|--------|
| ![idle](docs/screenshots/idle.png) | ![motion](docs/screenshots/motion.png) |
-->

## What you see

- **Presence pill** - `MOTION` once the room has been disturbed for 400 ms,
  back to `CLEAR` when it settles.
- **Radar sweep** - a rotating sweep over a PPI dial. Blips are the
  subcarrier clusters that moved: up to 4 at once, radius = perturbation
  strength, angle = the subcarrier band (a stable placeholder, not a bearing).
- **Link state** - `NO LINK` / `NO SIGNAL` when the devboard stops talking.

## Hardware

| Part | Notes |
|------|-------|
| Flipper Zero | stock firmware or Momentum, API ≥ 87 |
| Wi-Fi devboard | ESP32-S2-WROVER (official board), or any ESP32 with `SOC_WIFI_CSI_SUPPORT` |
| Flipper ↔ devboard | UART0 on the devboard's GPIO43/44, wired to the Flipper's USART |

The Flipper app owns the USART and reads frames with a 0-byte timeout; the
firmware logs nothing so the link stays clean (`CONFIG_ESP_CONSOLE_NONE`).

## Install

### 1. Firmware on the devboard

**From a computer, through the Flipper** (recommended - it opens the USB-UART
bridge for you):

```sh
./build.sh fw
./.venv/bin/python tools/flash_esp32.py
```

It prints when to hold **BOOT** and tap **RESET** on the devboard; the buttons
are not wired to DTR/RTS, so this step stays manual.

**From the Flipper, no computer:** put the three images where the app looks
for them and let it drive the ESP32 ROM loader itself:

```sh
./build.sh fw       # ESP32 images into esp32/build/
./build.sh install  # .fap + images onto the SD card
```

Then on the Flipper: **Left → Flash firmware → OK**, with the board in
download mode (**hold BOOT, tap RESET, release BOOT**). The screen reports
progress and then whether the chip rebooted on its own; if it says *still in
ROM*, tap **RESET** once on the devboard - the ROM does not always leave
download mode after a flash.

The images live in `/ext/apps_data/wifeye/` and can equally be flashed from
another tool, e.g. [ESP Flasher](https://github.com/0xchocolate/flipperzero-esp-flasher)
at `0x1000`, `0x8000`, `0x10000`. The release page ships the same SD bundle.

### 2. App on the Flipper

```sh
./build.sh app        # flipper/dist/wifeye.fap
./build.sh install-app  # or copy the .fap to /ext/apps/GPIO/
```

Or grab `wifeye.fap` from the release page.

### 3. Use

**Apps → GPIO → WiFi Eye**. Stand still for ~3 s after power-up: the firmware
locks a baseline and measures this room's idle noise floor in that window, then
gates presence above it.

| Key | Action |
|-----|--------|
| Up / Down | sensitivity 0–10 |
| OK (short) | recalibrate the baseline (do this when the room is empty) |
| Left | menu: Radar, Flash firmware, Info / help |
| Back | exit |

## Build from source

```sh
./build.sh test   # host unit tests: wire protocol, clustering, ROM frames
./build.sh app     # Flipper FAP
./build.sh fw      # ESP-IDF firmware, target esp32s2 by default
./build.sh install # FAP + ESP32 images onto the SD card
./build.sh all
```

Requirements: `ESP-IDF` (v5.4 tested, set `IDF_PATH`), `python3`, `cc`. The
build script creates `.venv` with `ufbt`, `pyserial` and `esptool` on first run.

## Tuning

Sensitivity on the device changes `contact_thr = 600 − 40·sens`. The rest are
compile-time and documented in [docs/TUNING.md](docs/TUNING.md) - motion gain,
baseline adaptation, cluster threshold and the UART pin block for non-S2
boards.

## How it works

1. The firmware hops to the busiest 2.4 GHz channel and enables promiscuous
   mode with CSI reporting for every frame it can decode.
2. Each frame's per-subcarrier amplitudes are compared to a slow baseline of
   the same length; the mean absolute deviation over valid bins becomes
   `motion`, after an EMA and a gain.
3. Bins deviating past `cluster_thr` are grouped into runs (bridging small
   gaps) - one run ≈ one moving reflector. Runs are only reported while the
   room counts as disturbed.
4. Frames go to the Flipper at 20 Hz over UART with a CRC-8-checked framing;
   the app associates runs across frames so blips fade instead of flickering.

The wire format lives in `flipper/protocol.h` and is shared by both sides -
one source of truth, host-tested.

## Limitations

- CSI is only available on 802.11 *received* frames: a silent channel = no
  data. One busy AP per room is enough; an empty 2.4 GHz band is not.
- Weak frames (RSSI below roughly −85 dBm) are noisy; motion readings get
  jumpy when the only AP is far away.
- Frames with different FFT sizes are not comparable; the firmware locks the
  baseline to the length it first calibrated on.
- Radar angle is cosmetic. Presence, not direction.

## License

MITNC-1.1 - see [LICENSE](LICENSE). Not affiliated with Flipper Devices. Passive
sensing of radio characteristics only; you are responsible for what local law
allows you to sense.
