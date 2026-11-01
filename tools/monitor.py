#!/usr/bin/env python3
"""Live view of the motion frames, one line per second.

    tools/monitor.py [-p PORT] [-t SECONDS]

Close the WiFi Eye app first (it owns the Flipper's USART), then open the
GPIO > USB-UART Bridge so the host can read the stream.
"""
import argparse
import glob
import time

import serial


def pick_port(explicit=None):
    if explicit:
        return explicit
    found = sorted(glob.glob("/dev/cu.usbmodemflip*") + glob.glob("/dev/ttyACM*"))
    if not found:
        raise SystemExit("no Flipper serial port found")
    return found[0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-p", "--port")
    ap.add_argument("-t", "--seconds", type=int, default=20)
    args = ap.parse_args()

    ser = serial.Serial(args.port or pick_port(), 230400, timeout=0.2)
    buf = b""
    start = time.time()
    window = None
    print("  t | motion now/avg/max | rate | count | rssi")
    while time.time() - start < args.seconds:
        buf += ser.read(4096)
        while True:
            i = buf.find(b"\xa5\x5a")
            if i < 0:
                buf = buf[-1:]
                break
            buf = buf[i:]
            if len(buf) < 5:
                break
            length = buf[3]
            if len(buf) < 4 + length + 1:
                break
            typ, pl = buf[2], buf[4:4 + length]
            buf = buf[4 + length + 1:]
            if typ == 1:
                print(f"hello: proto {pl[0]}.{pl[1]} sens={pl[2]} csi={pl[3]} "
                      f"chip={pl[5:5 + pl[4]].decode(errors='replace')}")
            elif typ == 126:
                print(f"gate={pl[0] | pl[1] << 8} floor={pl[2] | pl[3] << 8} "
                      f"sens={pl[4]} presence={pl[5]}")
            elif typ == 2:
                sec = int(time.time() - start)
                window = window or {"s": sec, "m": [], "rates": [], "rssi": [], "counts": [], "e": []}
                m = pl[0] | pl[1] << 8
                window["m"].append(m)
                window["rates"].append(pl[3])
                window["counts"].append(pl[5])
                window["rssi"].append(pl[2] - 256 if pl[2] > 127 else pl[2])
                for k in range(pl[5]):
                    o = 6 + k * 4
                    window["e"].append(pl[o + 2] | pl[o + 3] << 8)
                if sec != window["s"]:
                    w = window
                    print(f"{w['s']:3d} | {w['m'][-1]:4d}/{sum(w['m']) // len(w['m']):4d}/{max(w['m']):4d} "
                          f"| {w['rates'][-1]:4d} | {max(w['counts'])} @ {w['e'][:4]} "
                          f"| {w['rssi'][-1]}")
                    window = None
    ser.close()


if __name__ == "__main__":
    main()
