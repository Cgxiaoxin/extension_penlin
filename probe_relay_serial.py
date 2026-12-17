#!/usr/bin/env python3
"""Safe probe for USB relay / spray boards on FTDI serial.

Does NOT talk STC-ISP programming protocol.
Listens first, then tries common 9600 8N1 relay frames with short ON/OFF.
"""

from __future__ import annotations

import argparse
import sys
import time
from typing import Iterable

import serial

DEFAULT_PORT = "/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_BH00JJYQ-if00-port0"

# name, ON frame, OFF frame
CANDIDATES = [
    ("LCUS A0 checksum", bytes([0xA0, 0x01, 0x01, 0xA2]), bytes([0xA0, 0x01, 0x00, 0xA1])),
    ("KMTronic FF", bytes([0xFF, 0x01, 0x01]), bytes([0xFF, 0x01, 0x00])),
    ("Juying 55", bytes([0x55, 0x01, 0x01, 0x02, 0x00, 0x00, 0x00, 0x59]), bytes([0x55, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x58])),
    ("ASCII ON/OFF", b"ON\r\n", b"OFF\r\n"),
    ("ASCII 1/0", b"1\r\n", b"0\r\n"),
]


def hx(data: bytes) -> str:
    return " ".join(f"{b:02X}" for b in data) if data else "(empty)"


def drain(ser: serial.Serial, seconds: float = 0.3) -> bytes:
    end = time.time() + seconds
    buf = bytearray()
    while time.time() < end:
        n = ser.in_waiting
        if n:
            buf.extend(ser.read(n))
        else:
            time.sleep(0.02)
    return bytes(buf)


def listen_pass(port: str, bauds: Iterable[int], seconds: float) -> None:
    print(f"== listen {seconds:.1f}s each baud on {port}")
    for baud in bauds:
        with serial.Serial(port, baudrate=baud, timeout=0.05) as ser:
            time.sleep(0.05)
            data = drain(ser, seconds)
            print(f"  {baud:>6}: rx={len(data):3d}  {hx(data[:64])}")
            if data and all(32 <= b < 127 or b in (9, 10, 13) for b in data):
                print(f"         ascii={data[:128]!r}")


def try_frames(port: str, baud: int, on_ms: int, gap_ms: int) -> None:
    print(f"== try candidate frames @ {baud} 8N1 (ON {on_ms}ms then OFF)")
    print("   Watch relay click / spray / LED while each name runs.")
    with serial.Serial(port, baudrate=baud, timeout=0.05) as ser:
        time.sleep(0.05)
        leftover = drain(ser, 0.2)
        if leftover:
            print(f"  pre-rx: {hx(leftover)}")

        for name, on_frame, off_frame in CANDIDATES:
            print(f"\n-- {name}")
            print(f"   TX ON : {hx(on_frame)}")
            ser.write(on_frame)
            ser.flush()
            rx_on = drain(ser, on_ms / 1000.0)
            print(f"   RX    : {hx(rx_on)}")

            print(f"   TX OFF: {hx(off_frame)}")
            ser.write(off_frame)
            ser.flush()
            rx_off = drain(ser, max(0.2, gap_ms / 1000.0))
            print(f"   RX    : {hx(rx_off)}")
            time.sleep(gap_ms / 1000.0)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", default=DEFAULT_PORT)
    ap.add_argument("--listen-only", action="store_true")
    ap.add_argument("--baud", type=int, default=9600)
    ap.add_argument("--on-ms", type=int, default=800, help="hold ON before sending OFF")
    ap.add_argument("--gap-ms", type=int, default=400)
    args = ap.parse_args()

    listen_pass(args.port, (9600, 115200, 57600, 38400, 19200), 1.0)
    if args.listen_only:
        return 0
    try_frames(args.port, args.baud, args.on_ms, args.gap_ms)
    print("\nDone. If none clicked, need board protocol / Windows control app (not STC-ISP).")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except serial.SerialException as e:
        print(f"serial error: {e}", file=sys.stderr)
        raise SystemExit(2)
