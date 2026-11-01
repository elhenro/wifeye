# Tuning WiFi Eye

Two layers: what the ESP32 computes per frame, and how the Flipper decides to
call it motion. On-device sensitivity only moves one number; the rest are
compile-time.

## On device

| Key | Effect |
|-----|--------|
| Left / Right | sensitivity `0..10`, `contact_thr = 600 − 40·sens` |
| OK (short) | recalibrate: re-learn the empty-room baseline |

Presence requires `motion > gate` for 8 ticks (400 ms); blips are gated at the
same `gate`, so the pill and the blips never disagree.

`gate` is the larger of `contact_thr / 2` and the idle floor learned at boot:
three seconds of quiet after the baseline locks record the highest `motion`
seen, and the gate sits 25 % above it. The floor is a property of the room and
of the AP the hop landed on - a −90 dBm band idles around 220, which would trip
a fixed 200 gate forever. Learning only happens while `s_floor_ticks` is still
counting, so stand still (or leave the room) for the first three seconds after
opening the app; moving during that window teaches it your own motion and the
gate is clamped at `WIFEYE_GATE_MAX`. OK (recalibrate) restarts the learning.

## Firmware constants (`esp32/main/wifeye.c`)

| Constant | Default | Meaning |
|----------|---------|---------|
| `WIFEYE_MOTION_GAIN` | 12 | scale of the motion intensity: raise it if waving never crosses `contact_thr/2` |
| `WIFEYE_BASE_ALPHA` | 16 | baseline follows the room by 1/16 per quiet frame |
| deviation weighting | by baseline magnitude | weak bins swing tens of percent on two counts of noise; unweighted they drown the strong bins |
| `WIFEYE_BASE_QUIET_DEV` | 6 | baseline only re-learns below 6 % deviation (a mover must not become the baseline) |
| `WIFEYE_MIN_MAG` | 8 | subcarriers below this magnitude are null/guard bins and never enter the math |
| `WIFEYE_REF_FLOOR` | 24 | smallest divisor for a bin's deviation: two noise counts on a weak bin must not read as 50 % |
| frame gain normalisation | on | every frame is rescaled to the calibration frame's mean magnitude; an AGC step changes all bins at once and must not look like motion |
| `s_cluster_thr` | 14 | per-subcarrier deviation (%) that counts as movement |
| `WIFEYE_TICK_MS` | 50 | UART stream rate (20 Hz) |
| `WIFEYE_PRESENCE_TICKS` | 8 | ticks above `gate` needed to latch presence |

`tools/monitor.py` also prints the 1 Hz diagnostics frame: `gate`, learned
`floor`, sensitivity and presence, so a capture shows what the device was
comparing against instead of inferring it from the motion column.
| `WIFEYE_FLOOR_TICKS` | 60 | ticks (3 s) of quiet boot spent measuring the idle floor |
| `WIFEYE_GATE_PCT` | 40 | margin above the learned idle floor at sensitivity 0 |
| `WIFEYE_GATE_PCT_SENS` | 3 | each sensitivity step removes 3 % of that margin |
| `WIFEYE_GATE_MIN` | 50 | floor for the gate, used until the idle floor is learned |
| `WIFEYE_GATE_MAX` | 900 | ceiling on the learned gate, so a noisy boot can never mute the sensor |

### Symptom → knob

| Symptom | Try |
|---------|-----|
| Never shows MOTION while you move | `WIFEYE_MOTION_GAIN` up, or `s_cluster_thr` down |
| Idle motion drifts between 150 and 250 with nobody moving | already handled by frame gain normalisation; if it persists the AP is too weak (-85 dBm and below) |
| MOTION never clears when the room is empty | recalibrate while standing still (re-learns the floor), then sensitivity down, then `WIFEYE_BASE_ALPHA` faster (smaller) |
| Blips jitter around the dial | `s_cluster_thr` up (fewer, stronger runs) |
| Only one blip for two people | expected: near-equal path lengths share a band |
| Clicks/baseline never settles | check RSSI in the stream: below ~−85 dBm frames are too weak |
| Band hop picks a dead channel | AP selection scores by frame count + RSSI; a quieter band in a busy room is normal |

## Clustering (`esp32/main/wifeye_cluster.h`)

| Constant | Default | Meaning |
|----------|---------|---------|
| `WIFEYE_CLUSTER_MAX` | 4 | blips per frame |
| `WIFEYE_CLUSTER_MAX_SUB` | 64 | subcarriers processed (HT20 = 64) |
| `WIFEYE_CLUSTER_GAP` | 2 | bins a run may skip and stay one run |
| `WIFEYE_CLUSTER_MIN_WIDTH` | 2 | narrower runs are treated as noise |

## Other boards

`WIFEYE_UART_PORT`, `WIFEYE_UART_BAUD` and the pin block in `app_main` are the
only non-portable parts. The official devboard routes UART0 to GPIO43/44 and
the Flipper reads it on its USART. Boards with native USB (C3/C6) also work
over UART, but USB-CDC would tie the console to the same pins - keep UART0.

## Measuring instead of guessing

`tools/monitor.py` prints per-second `motion now/avg/max`, frame rate, cluster
energies and RSSI. Use it with the WiFi Eye app closed and the
**GPIO → USB-UART Bridge** open:

```sh
./.venv/bin/python tools/monitor.py -t 30
```
