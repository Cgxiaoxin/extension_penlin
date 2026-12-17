#!/usr/bin/env python3
"""FH-RS RS485 proportional valve control via Modbus-RTU (9600 8N1)."""

from __future__ import annotations

import argparse
import struct
import sys
import time

import serial

'''
python3 control_valve.py --action open   # 开
python3 control_valve.py --action close  # 关
python3 control_valve.py --action read   # 读角度
'''

# default port for the FTDI USB-to-RS485 adapter
DEFAULT_PORT = "/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_BH00JJYQ-if00-port0"

# Manual examples (slave=0x01)
CMD_READ_POS = bytes.fromhex("01 03 00 03 00 01 74 0A")
CMD_SET_0 = bytes.fromhex("01 06 00 01 00 00 D8 0A")
CMD_SET_90 = bytes.fromhex("01 06 00 01 23 28 C1 24")


def hx(data: bytes) -> str:
    return " ".join(f"{b:02X}" for b in data) if data else "(empty)"


def transact(ser: serial.Serial, frame: bytes, expect: int = 8, wait_s: float = 0.5) -> bytes:
    ser.reset_input_buffer()
    ser.write(frame)
    ser.flush()
    # RS485 turnaround
    time.sleep(0.05)
    deadline = time.time() + wait_s
    buf = bytearray()
    while time.time() < deadline and len(buf) < expect + 8:
        n = ser.in_waiting
        if n:
            buf.extend(ser.read(n))
            # short settle after first bytes
            time.sleep(0.03)
        else:
            time.sleep(0.01)
            if buf and time.time() > deadline - wait_s + 0.15:
                # already got something and gap
                if ser.in_waiting == 0:
                    break
    return bytes(buf)


def parse_pos(resp: bytes) -> float | None:
    # 01 03 02 HI LO CRC CRC
    if len(resp) < 7 or resp[0] != 0x01 or resp[1] != 0x03 or resp[2] != 0x02:
        return None
    raw = (resp[3] << 8) | resp[4]
    return raw / 100.0


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=DEFAULT_PORT)
    ap.add_argument("--action", choices=("read", "open", "close", "cycle"), default="cycle")
    ap.add_argument("--baud", type=int, default=9600)
    args = ap.parse_args()

    print(f"port={args.port} baud={args.baud} action={args.action}")
    with serial.Serial(args.port, baudrate=args.baud, bytesize=8, parity="N", stopbits=1, timeout=0.05) as ser:
        time.sleep(0.1)

        def do_read(tag: str) -> float | None:
            print(f"\n[{tag}] TX {hx(CMD_READ_POS)}")
            rx = transact(ser, CMD_READ_POS, expect=7)
            print(f"[{tag}] RX {hx(rx)}")
            ang = parse_pos(rx)
            if ang is not None:
                print(f"[{tag}] position ≈ {ang:.2f}°")
            else:
                print(f"[{tag}] no valid position frame")
            return ang

        do_read("before")

        if args.action == "read":
            return 0

        if args.action in ("close", "cycle"):
            print(f"\n[close] TX {hx(CMD_SET_0)}")
            rx = transact(ser, CMD_SET_0, expect=8)
            print(f"[close] RX {hx(rx)}")
            time.sleep(5.0)  # manual: <5s stroke
            do_read("after-close")

        if args.action in ("open", "cycle"):
            print(f"\n[open] TX {hx(CMD_SET_90)}")
            rx = transact(ser, CMD_SET_90, expect=8)
            print(f"[open] RX {hx(rx)}")
            time.sleep(5.0)
            do_read("after-open")

        if args.action == "cycle":
            # leave closed for safety after test
            print(f"\n[final-close] TX {hx(CMD_SET_0)}")
            rx = transact(ser, CMD_SET_0, expect=8)
            print(f"[final-close] RX {hx(rx)}")
            time.sleep(5.0)
            do_read("after-final-close")

    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except serial.SerialException as e:
        print(f"serial error: {e}", file=sys.stderr)
        raise SystemExit(2)
