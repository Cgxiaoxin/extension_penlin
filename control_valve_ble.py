#!/usr/bin/env python3
"""FH-RS RS485 阀 Modbus-RTU,经 IOT5064(CH9141) 蓝牙转串口控制。

用法:
python3 control_valve_ble.py --action read   # 读角度
python3 control_valve_ble.py --action open   # 开 90°
python3 control_valve_ble.py --action close  # 关 0°

注意:
- 先关闭 BleUart / 断开系统蓝牙对该模块的连接(BLE 从机同一时间只能被一个主机连接)
- 脚本每次连接会自动把模块串口设为 9600 8N1(BleUart 的设置按钮在本机会失败,不用管)
"""

from __future__ import annotations

import argparse
import asyncio
import struct
import sys

from bleak import BleakClient, BleakScanner

from control_valve import CMD_READ_POS, CMD_SET_0, CMD_SET_90, hx, parse_pos

DEFAULT_MAC = "DC:04:5A:0E:3A:9E"

# 透传服务: (RX notify, TX write)
UART_CHARS = {
    "fff": ("0000fff1-0000-1000-8000-00805f9b34fb", "0000fff2-0000-1000-8000-00805f9b34fb"),
    "ffe": ("0000ffe1-0000-1000-8000-00805f9b34fb", "0000ffe2-0000-1000-8000-00805f9b34fb"),
}


CFG_UUID = "0000fff3-0000-1000-8000-00805f9b34fb"  # CH9140 配置特征


def baud_cmd(baud: int, data: int = 8, stop: int = 1, parity: int = 0) -> bytes:
    """CH9140 设置串口参数命令(来自官方 Android Demo CommandUtil)。"""
    b = bytes([0x06, 0x00, 0x09, 0x00]) + struct.pack("<I", baud) + bytes([data, stop, parity])
    return b + bytes([sum(b[3:]) & 0xFF])


async def transact(client: BleakClient, rx_uuid: str, tx_uuid: str, frame: bytes, wait_s: float = 1.0) -> bytes:
    buf = bytearray()
    got = asyncio.Event()

    def on_notify(_, data: bytearray) -> None:
        buf.extend(data)
        got.set()

    await client.start_notify(rx_uuid, on_notify)
    try:
        await client.write_gatt_char(tx_uuid, frame, response=False)
        try:
            await asyncio.wait_for(got.wait(), timeout=wait_s)
            await asyncio.sleep(0.2)  # 等后续分包
        except asyncio.TimeoutError:
            pass
    finally:
        await client.stop_notify(rx_uuid)
    return bytes(buf)


async def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--mac", default=DEFAULT_MAC)
    ap.add_argument("--action", choices=("read", "open", "close"), default="read")
    ap.add_argument("--baud", type=int, default=9600, help="模块串口波特率(每次连接都会下发)")
    ap.add_argument("--chan", choices=tuple(UART_CHARS), default="fff", help="透传通道 fff(默认)/ffe")
    args = ap.parse_args()
    rx_uuid, tx_uuid = UART_CHARS[args.chan]

    print(f"scan {args.mac} ...")
    dev = await BleakScanner.find_device_by_address(args.mac, timeout=15)
    if dev is None:
        print("未找到设备:检查模块供电,并确保 BleUart/系统蓝牙没有占用连接", file=sys.stderr)
        return 2

    async with BleakClient(dev, timeout=20) as client:
        print(f"connected, chan={args.chan}")
        await client.write_gatt_char(CFG_UUID, baud_cmd(args.baud), response=True)
        print(f"module UART set to {args.baud} 8N1")
        await asyncio.sleep(0.3)

        async def do_read(tag: str) -> None:
            print(f"[{tag}] TX {hx(CMD_READ_POS)}")
            rx = await transact(client, rx_uuid, tx_uuid, CMD_READ_POS)
            print(f"[{tag}] RX {hx(rx)}")
            ang = parse_pos(rx)
            print(f"[{tag}] position ≈ {ang:.2f}°" if ang is not None else f"[{tag}] no valid position frame")

        await do_read("before")
        if args.action in ("open", "close"):
            cmd = CMD_SET_90 if args.action == "open" else CMD_SET_0
            print(f"[{args.action}] TX {hx(cmd)}")
            rx = await transact(client, rx_uuid, tx_uuid, cmd)
            print(f"[{args.action}] RX {hx(rx)}")
            await asyncio.sleep(5.0)  # 行程 <5s
            await do_read("after")
    return 0


if __name__ == "__main__":
    raise SystemExit(asyncio.run(main()))
