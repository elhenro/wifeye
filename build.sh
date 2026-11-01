#!/usr/bin/env bash
# Build / flash helper for Heartbeat.
#
#   ./build.sh app           build the Flipper .fap
#   ./build.sh install-app   build + copy to the connected Flipper
#   ./build.sh fw            build the ESP32 firmware (default target esp32s2)
#   ./build.sh flash-fw [PORT]  flash the ESP32 (USB-C on the devboard, or a
#                               USB-TTL adapter on GPIO43/44)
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
        "$VENV/bin/pip" install -q --upgrade pip ufbt pyserial
    fi
}

build_app() {
    ensure_venv
    (cd flipper && "$VENV/bin/ufbt")
    echo "FAP: flipper/dist/heartbeat.fap"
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
    echo "FW: esp32/build/heartbeat.bin"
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
fw) build_fw ;;
flash-fw) shift || true; flash_fw "${1:-}" ;;
test)
    cc -std=c11 -Wall -Wextra -Werror -O1 \
        tools/test_protocol.c -o /tmp/heartbeat_protocol_test
    /tmp/heartbeat_protocol_test
    ;;
all) build_app; build_fw; cc -std=c11 -Wall -Wextra -Werror -O1 \
        tools/test_protocol.c -o /tmp/heartbeat_protocol_test && /tmp/heartbeat_protocol_test ;;
clean)
    rm -rf flipper/dist flipper/.ufbt esp32/build esp32/sdkconfig esp32/sdkconfig.old
    ;;
*)
    sed -n '2,10p' "$0"
    exit 1
    ;;
esac
