# Contributing

Small project, small rules.

## Before you open a PR

```sh
./build.sh test   # host unit tests, must stay green
./build.sh app    # FAP must build
./build.sh fw     # firmware must build (needs ESP-IDF v5.4+, IDF_PATH set)
```

CI runs these three plus both builds on every push; a red run is a blocker.

## What belongs where

| Path | Contents |
|------|----------|
| `esp32/` | ESP-IDF firmware: CSI capture, motion math, clustering |
| `flipper/` | Flipper app: framing, tracking, radar drawing |
| `flipper/protocol.h` | the wire format - the only shared header |
| `tools/` | host tests, flashing/installing helpers |

Anything that both sides must agree on goes in `flipper/protocol.h` and gets a
case in `tools/test_protocol.c`. Bump `WIFEYE_PROTO_VERSION_*` when the layout
changes, and keep both sides in the same PR.

## Style

- C11, no dynamic allocation on the ESP32 hot path.
- ESP-IDF headers never leak into `wifeye_cluster.h` or `protocol.h`; they must
  stay host-compilable so the tests can link them.
- Comments explain *why* a threshold or a guard exists, not what the line does.
- Firmware must not log: UART0 is the Flipper link. Use `tools/monitor.py`.

## Reporting sensing bugs

State the hardware (board, ESP32 variant), the sensitivity setting, the RSSI
shown in the stream, and whether you recalibrated in an empty room. A capture
from `tools/monitor.py` answers most of it before I ask.
