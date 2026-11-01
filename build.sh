#!/usr/bin/env bash
# Build / flash helper for Wifeye.
#
#   ./build.sh app           build the Flipper .fap
#   ./build.sh install-app   build + copy to the connected Flipper
#   ./build.sh fw            build the ESP32 firmware (default target esp32s2)
#   ./build.sh flash-fw [PORT]  flash the ESP32 (USB-C on the devboard, or a
#                               USB-TTL adapter on GPIO43/44)
#   ./build.sh install       push the .fap and the ESP32 images to the SD card
#                            (for the on-device flasher)
#   ./build.sh test          host smoke test for the wire protocol
#   ./build.sh all           app + fw + test
#   ./build.sh clean
set -euo pipefail
cd "$(dirname "$0")"
ROOT=$PWD

IDF_PATH=${IDF_PATH:-$HOME/esp/esp-idf}
IDF_TARGET=${IDF_TARGET:-esp32s2}
VENV="$ROOT/.venv"

ensure_venv() {
    if [ ! -x "$VENV/bin/python" ]; then
        python3 -m venv "$VENV"
        "$VENV/bin/pip" install -q --upgrade pip ufbt pyserial esptool
    fi
}

build_app() {
    ensure_venv
    # The Flipper runs Momentum dev (API 87.2). A newer SDK (e.g. 1.5.1 = API
    # 88.2) produces a FAP the loader rejects with "app too new", so pin the
    # SDK once with:
    #   ufbt update -t f7 --local <(curl -sL \
    #     https://update.flipperzero.one/builds/firmware/1.4.3/flipper-z-f7-sdk-1.4.3.zip)
    (cd flipper && "$VENV/bin/ufbt")
    echo "FAP: flipper/dist/wifeye.fap"
}

install_app() {
    ensure_venv
    (cd flipper && "$VENV/bin/ufbt" launch)
}

idf_env() {
    if [ ! -f "$IDF_PATH/export.sh" ]; then
        echo "ESP-IDF not found at $IDF_PATH (set IDF_PATH)" >&2
        exit 1
    fi
    # shellcheck disable=SC1091
    source "$IDF_PATH/export.sh" >/dev/null
}

build_fw() {
    idf_env
    (cd esp32 && IDF_TARGET=$IDF_TARGET idf.py build)
    echo "FW: esp32/build/wifeye.bin"
}

run_tests() {
    cc -std=c11 -Wall -Wextra -Werror -O1 \
        tools/test_protocol.c -o /tmp/wifeye_protocol_test
    /tmp/wifeye_protocol_test
    cc -std=c11 -Wall -Wextra -Werror -O1 \
        tools/test_cluster.c -o /tmp/wifeye_cluster_test
    /tmp/wifeye_cluster_test
    cc -std=c11 -Wall -Wextra -Werror -O1 \
        tools/test_esp_rom.c -o /tmp/wifeye_esp_rom_test
    /tmp/wifeye_esp_rom_test
}

install_all() {
    ensure_venv
    build_app
    local py="$VENV/bin/python"
    "$py" tools/install_fap.py flipper/dist/wifeye.fap --no-launch
    for f in bootloader/bootloader.bin partition_table/partition-table.bin wifeye.bin; do
        "$py" tools/install_fap.py "esp32/build/$f" --no-launch \
            -d "/ext/apps_data/wifeye/$(basename "$f")"
    done
    echo "installed: fap + /ext/apps_data/wifeye/{bootloader,partition-table,wifeye}.bin"
}

find_port() {
    local port=${1:-}
    if [ -z "$port" ]; then
        port=$(ls /dev/cu.usbmodem* /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | grep -v 'flip' | head -1 || true)
    fi
    if [ -z "$port" ]; then
        echo "No ESP32 serial port found; pass one explicitly" >&2
        exit 1
    fi
    echo "$port"
}

flash_fw() {
    idf_env
    local port
    port=$(find_port "${1:-}")
    local esptool
    esptool=$(command -v esptool.py || command -v esptool)
    (cd esp32/build &&
        "$esptool" --chip "$IDF_TARGET" -p "$port" -b 460800 \
            --before default_reset --after hard_reset \
            write_flash @flash_args)
    echo "flashed $IDF_TARGET on $port"
}

case "${1:-all}" in
app) build_app ;;
install-app) install_app ;;
install) install_all ;;
fw) build_fw ;;
flash-fw) shift || true; flash_fw "${1:-}" ;;
test)
    run_tests
    ;;
all) build_app; build_fw; run_tests ;;
clean)
    rm -rf flipper/dist flipper/.ufbt esp32/build esp32/sdkconfig esp32/sdkconfig.old
    ;;
*)
    sed -n '2,10p' "$0"
    exit 1
    ;;
esac
