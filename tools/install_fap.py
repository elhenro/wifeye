#!/usr/bin/env python3
"""Install a Flipper .fap over USB using the CLI storage protocol.

  tools/install_fap.py <file.fap> [-p PORT] [-d /ext/apps/GPIO/wifeye.fap]

The Flipper must be connected over USB and not claimed by qFlipper.
Works with stock, Momentum and other firmware that exposes the
`storage write_chunk` CLI command.
"""
import argparse
import glob
import hashlib
import sys
import time

import serial

CLI_EOL = b"\r"  # the shell dispatches on CR; a following LF would become chunk data
CLI_PROMPT = b">: "


def pick_port(explicit):
    if explicit:
        return explicit
    for pattern in ("/dev/cu.usbmodemflip*", "/dev/ttyACM*"):
        ports = sorted(glob.glob(pattern))
        if ports:
            return ports[0]
    sys.exit("no Flipper CDC port found (is it connected and not in use?)")


def read_until(ser, needle, timeout=10.0):
    buf = b""
    deadline = time.time() + timeout
    while time.time() < deadline:
        chunk = ser.read(4096)
        if chunk:
            buf += chunk
            if needle in buf:
                return buf
    raise TimeoutError(f"timeout waiting for {needle!r}, last output {buf[-200:]!r}")


def cli(ser, command):
    ser.write(command.encode() + CLI_EOL)
    return read_until(ser, CLI_PROMPT)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("fap")
    ap.add_argument("-p", "--port")
    ap.add_argument("-d", "--dest", default="/ext/apps/GPIO/wifeye.fap")
    ap.add_argument("-n", "--name", default="", help="app id/path to launch (default: dest)")
    ap.add_argument("--no-launch", action="store_true")
    args = ap.parse_args()

    data = open(args.fap, "rb").read()
    port = pick_port(args.port)
    print(f"{port}: writing {len(data)} bytes to {args.dest}")

    with serial.Serial(port, 115200, timeout=0.1) as ser:
        ser.dtr = True
        ser.rts = True
        time.sleep(0.5)
        ser.reset_input_buffer()
        ser.write(b"\x03")
        read_until(ser, CLI_PROMPT)
        ser.write(CLI_EOL)
        read_until(ser, CLI_PROMPT)

        acc = ""
        for part in args.dest.rsplit("/", 1)[0].split("/"):
            if part:
                acc += "/" + part
                cli(ser, f"storage mkdir \"{acc}\"")
        cli(ser, f"storage remove \"{args.dest}\"")

        chunk = 8192
        for offset in range(0, len(data), chunk):
            piece = data[offset : offset + chunk]
            # The chunk size passed here must match the bytes sent next.
            ser.write(f'storage write_chunk "{args.dest}" {len(piece)}'.encode() + CLI_EOL)
            response = read_until(ser, b"Ready", timeout=5.0)
            if b"Storage error" in response:
                sys.exit(f"device refused chunk at {offset}: {response.decode(errors='replace')}")
            ser.write(piece)
            read_until(ser, CLI_PROMPT, timeout=15.0)

        stat = cli(ser, f'storage md5 "{args.dest}"').decode(errors="replace")
        expected = hashlib.md5(data).hexdigest()
        if expected not in stat.lower():
            sys.exit(f"checksum mismatch: expected {expected}, device said {stat!r}")
        print(f"installed, md5 {expected}")

        if not args.no_launch:
            time.sleep(0.5)
            launch = args.name or args.dest
            print(cli(ser, f"loader open {launch}").decode(errors="replace").strip())


if __name__ == "__main__":
    main()
