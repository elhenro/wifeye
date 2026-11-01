#!/usr/bin/env python3
"""Flash the ESP32 devboard through the Flipper's USB-UART bridge.

    tools/flash_esp32.py            # prompt for the BOOT/RESET dance, then flash
    tools/flash_esp32.py --check    # only prove the bridge carries bytes

The Flipper has no CLI command for the bridge, so this drives the GPIO app's
menu instead (its first item is "USB-UART Bridge"), then hands the port to
esptool. The two buttons still have to be pressed by hand: the official devboard
does not wire DTR/RTS to BOOT/EN.
"""
import argparse
import glob
import os
import subprocess
import sys
import time

import serial

CLI_EOL = b"\r"
CLI_PROMPT = b">: "
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FW_DIR = os.path.join(HERE, "esp32", "build")
IMAGES = [
    ("0x1000", "bootloader/bootloader.bin"),
    ("0x8000", "partition_table/partition-table.bin"),
    ("0x10000", "wifeye.bin"),
]


def ports():
    return sorted(glob.glob("/dev/cu.usbmodemflip*") + glob.glob("/dev/ttyACM*"))


def pick_port(explicit=None):
    if explicit:
        return explicit
    found = ports()
    if not found:
        sys.exit("no Flipper CDC port (connected? qFlipper closed?)")
    return found[0]


def read_until(ser, needle, timeout=10.0):
    buf = b""
    deadline = time.time() + timeout
    while time.time() < deadline:
        buf += ser.read(4096)
        if needle in buf:
            return buf
    raise TimeoutError(f"timeout waiting for {needle!r}, got {buf[-200:]!r}")


def cli(ser, command):
    ser.write(command.encode() + CLI_EOL)
    return read_until(ser, CLI_PROMPT)


def cli_alive(ser):
    """The CLI answers with its prompt; a bridge passes raw bytes through instead."""
    ser.reset_input_buffer()
    ser.write(b"\x03")
    try:
        read_until(ser, CLI_PROMPT, timeout=1.5)
    except TimeoutError:
        return False
    ser.write(CLI_EOL)
    try:
        read_until(ser, CLI_PROMPT, timeout=2.0)
    except TimeoutError:
        return False
    return True


def ensure_bridge(port):
    """Start GPIO > USB-UART Bridge unless it is already running."""
    with serial.Serial(port, 115200, timeout=0.1) as ser:
        if not cli_alive(ser):
            print("bridge already open, skipping GPIO app")
            return

        if b'Application "' in cli(ser, "loader info"):
            ser.write(b"input send back short" + CLI_EOL)
            time.sleep(1.0)
            read_until(ser, CLI_PROMPT, timeout=5.0)
            if b'Application "' in cli(ser, "loader info"):
                sys.exit("an app is still open on the Flipper; close it by hand")

        cli(ser, "loader open GPIO")
        time.sleep(1.0)
        ser.write(b"input send ok short" + CLI_EOL)
        time.sleep(1.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-p", "--port")
    ap.add_argument("-b", "--baud", type=int, default=115200)
    ap.add_argument("--check", action="store_true")
    args = ap.parse_args()

    port = pick_port(args.port)
    missing = [p for _, p in IMAGES if not os.path.exists(os.path.join(FW_DIR, p))]
    if missing and not args.check:
        sys.exit(f"build the firmware first (./build.sh fw), missing: {missing}")

    print(f"{port}: ensuring USB-UART bridge")
    ensure_bridge(port)
    time.sleep(1.0)

    found = ports()
    if not found:
        sys.exit("bridge did not re-enumerate; open GPIO > USB-UART Bridge by hand")
    bridge = found[0]

    if args.check:
        with serial.Serial(bridge, 230400, timeout=1.0) as ser:
            data = b""
            deadline = time.time() + 4.0
            while time.time() < deadline and len(data) < 64:
                data += ser.read(4096)
        frames = data.count(b"\xa5\x5a")
        print(f"{len(data)} bytes, {frames} frame sync(s): {data[:32].hex()}")
        print("Bridge left open: press Back, then Left (Exit) on the Flipper to get the CLI back.")
        sys.exit(0 if data else "no bytes from the devboard (attached? powered?)")

    cmd = [
        sys.executable, "-m", "esptool",
        "--chip", "esp32s2",
        "--port", bridge,
        "--baud", str(args.baud),
        "--before", "no_reset",
        "--after", "no_reset",
        "--connect-attempts", "30",
        "write_flash",
        "--flash-mode", "dio", "--flash-freq", "80m", "--flash-size", "4MB",
    ]
    for addr, rel in IMAGES:
        cmd += [addr, os.path.join(FW_DIR, rel)]

    print("\nOn the devboard: hold BOOT, tap RESET, release BOOT.")
    print("Starting esptool now; it retries the sync for a few seconds.")
    time.sleep(6)
    result = subprocess.run(cmd)
    if result.returncode != 0:
        sys.exit(
            f"esptool failed ({result.returncode}); the devboard is probably not in "
            "download mode - press BOOT/RESET and rerun. Leave the bridge with Back "
            "> Exit on the Flipper if you want the CLI back"
        )
    print("\nFlashed. Tap RESET on the devboard, then open the WiFi Eye app.")
    print("The bridge is still open: Back > Exit on the Flipper, then run the app.")


if __name__ == "__main__":
    main()
