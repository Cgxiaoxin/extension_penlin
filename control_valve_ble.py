#!/usr/bin/env python3
"""FH-RS RS485 比例调节阀 Modbus-RTU,经 IOT5064(CH9141) 蓝牙转串口控制。

用法:
  python3 control_valve_ble.py --action read   # 读角度
  python3 control_valve_ble.py --action open   # 开 90° (闭环轮询到位)
  python3 control_valve_ble.py --action close  # 关 0°  (闭环轮询到位)

退出码:
  0 - 成功 (读成功 / 写 ACK 确认且轮询到位)
  2 - 蓝牙连接错误 (未扫描到设备 / 连接重试耗尽 / 中途断连)
  3 - Modbus 通信超时 (重试耗尽仍无完整响应)
  4 - Modbus 协议错误 (CRC 校验失败 / 从站异常码 / 写 ACK 回显不匹配)
  5 - 阀门未到位 (写 ACK 成功,但超时未进入目标角度容差范围)

注意:
  - 先关闭 BleUart / 断开系统蓝牙对该模块的连接(BLE 从机同一时间只能被一个主机连接)
  - 脚本每次连接会自动把模块串口设为 9600 8N1
  - 默认按 BlueZ 缓存直连 (建议执行一次 `bluetoothctl trust <MAC>` 使设备常驻 BlueZ 缓存)
  - open/close 默认不做动作前读角度, 需要时加 --pre-read
  - 退出时只等待 --disconnect-wait 秒; 紧接着再次运行会先等待上次链路释放 (约 2s)
"""

from __future__ import annotations

import argparse
import asyncio
import struct
import sys
import time
from typing import Callable

from bleak import BleakClient, BleakScanner
from bleak.backends.device import BLEDevice
from bleak.exc import BleakDeviceNotFoundError, BleakError

DEFAULT_MAC = "DC:04:5A:0E:3A:9E"
SLAVE_ADDR = 0x01

# 退出码定义
EXIT_OK = 0
EXIT_CONNECT_ERR = 2
EXIT_TIMEOUT_ERR = 3
EXIT_PROTOCOL_ERR = 4
EXIT_NOT_REACHED = 5

# 透传服务: (RX notify, TX write)
UART_CHARS = {
    "fff": ("0000fff1-0000-1000-8000-00805f9b34fb", "0000fff2-0000-1000-8000-00805f9b34fb"),
    "ffe": ("0000ffe1-0000-1000-8000-00805f9b34fb", "0000ffe2-0000-1000-8000-00805f9b34fb"),
}

CFG_UUID = "0000fff3-0000-1000-8000-00805f9b34fb"  # CH9140 配置特征

# 标准命令帧 (slave=0x01, 寄存器单位 0.01°, 0x2328 = 9000 -> 90.00°)
CMD_READ_POS = bytes.fromhex("01 03 00 03 00 01 74 0A")
CMD_SET_0 = bytes.fromhex("01 06 00 01 00 00 D8 0A")
CMD_SET_90 = bytes.fromhex("01 06 00 01 23 28 C1 24")

MODBUS_EXC_DESC = {
    0x01: "非法功能码 (Illegal Function)",
    0x02: "非法数据地址 (Illegal Data Address)",
    0x03: "非法数据值 (Illegal Data Value)",
    0x04: "从站设备故障 (Slave Device Failure)",
    0x06: "从站设备忙 (Slave Device Busy)",
}


# ---------------- 异常定义 ----------------
class BleConnectError(Exception):
    """BLE 扫描失败、连接失败或中途意外断开。"""


class ModbusTimeoutError(Exception):
    """Modbus 等待响应超时。"""


class ModbusProtocolError(Exception):
    """Modbus 协议层错误基类。"""


class ModbusCRCError(ModbusProtocolError):
    """收到响应字节但帧不完整或 CRC16 校验失败。"""


class ModbusAckError(ModbusProtocolError):
    """写寄存器响应回显与请求不一致。"""


class ModbusExceptionError(ModbusProtocolError):
    """从站返回 Modbus 异常响应帧 (功能码最高位为 1)。"""

    def __init__(self, req_fc: int, exc_code: int, raw: bytes) -> None:
        self.req_fc = req_fc
        self.exc_code = exc_code
        self.raw = raw
        desc = MODBUS_EXC_DESC.get(exc_code, "未知异常")
        super().__init__(
            f"从站返回异常帧: FC=0x{req_fc | 0x80:02X}, 异常码=0x{exc_code:02X} ({desc}), RX={hx(raw)}"
        )


class ValveNotReachedError(Exception):
    """写指令已确认,但阀门在规定时间内未到达目标角度。"""


# ---------------- 协议工具 ----------------
def hx(data: bytes | bytearray) -> str:
    return " ".join(f"{b:02X}" for b in data) if data else "(empty)"


def crc16(data: bytes | bytearray | memoryview) -> int:
    """标准 Modbus-RTU CRC16 (初值 0xFFFF, 多项式 0xA001, 低字节在前)。"""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if (crc & 1) else (crc >> 1)
    return crc


def crc_ok(frame: bytes | bytearray) -> bool:
    return len(frame) >= 4 and crc16(memoryview(frame)[:-2]) == int.from_bytes(frame[-2:], "little")


def extract_modbus_frame(
    buf: bytes | bytearray,
    slave: int,
    req_fc: int,
    expect_len: int,
) -> bytes | None:
    """在接收缓冲中滑动提取首个 CRC16 合法的正常响应帧或 5 字节异常响应帧。"""
    exc_fc = req_fc | 0x80
    n = len(buf)
    for i in range(n):
        if buf[i] != slave or i + 2 > n:
            continue
        fc = buf[i + 1]
        if fc == exc_fc and i + 5 <= n:
            cand = bytes(buf[i : i + 5])
            if crc_ok(cand):
                return cand
        elif fc == req_fc and i + expect_len <= n:
            cand = bytes(buf[i : i + expect_len])
            if crc_ok(cand):
                return cand
    return None


def parse_pos(resp: bytes, slave: int = SLAVE_ADDR) -> float:
    """解析 FC03 位置反馈帧 (7 字节: ADDR 03 02 HI LO CRC_L CRC_H), 校验帧头与 CRC。"""
    if len(resp) != 7 or not crc_ok(resp):
        raise ModbusCRCError(f"位置帧长度或 CRC 错误: RX={hx(resp)}")
    if resp[0] != slave or resp[1] != 0x03 or resp[2] != 0x02:
        raise ModbusProtocolError(f"位置帧头不匹配: RX={hx(resp)}")
    raw = (resp[3] << 8) | resp[4]
    if raw > 18000:
        raise ModbusProtocolError(f"位置原始值超出合理量程: raw={raw}, RX={hx(resp)}")
    return raw / 100.0


def baud_cmd(baud: int, data: int = 8, stop: int = 1, parity: int = 0) -> bytes:
    """CH9140 设置串口参数命令(来自官方 Android Demo CommandUtil)。"""
    b = bytes([0x06, 0x00, 0x09, 0x00]) + struct.pack("<I", baud) + bytes([data, stop, parity])
    return b + bytes([sum(b[3:]) & 0xFF])


# ---------------- BLE 通信与重试 ----------------
async def sleep_with_disconnect_guard(sec: float, disconnected_evt: asyncio.Event) -> None:
    """等待指定秒数; 若期间蓝牙断开则立即唤醒并抛出 BleConnectError。"""
    if disconnected_evt.is_set():
        raise BleConnectError("BLE 连接已断开")
    try:
        await asyncio.wait_for(disconnected_evt.wait(), timeout=sec)
        raise BleConnectError("等待期间 BLE 连接意外断开")
    except asyncio.TimeoutError:
        return


class BleUartLink:
    """BLE 透传链路: 连接后只订阅一次 RX 通知, 事务间复用, 省去每次 start/stop_notify 的 GATT 往返。"""

    RX_BUF_MAX = 256

    def __init__(
        self,
        client: BleakClient,
        rx_uuid: str,
        tx_uuid: str,
        disconnected_evt: asyncio.Event,
        *,
        rx_timeout: float = 0.5,
        retry_delay: float = 0.05,
    ) -> None:
        self.client = client
        self.rx_uuid = rx_uuid
        self.tx_uuid = tx_uuid
        self.disconnected_evt = disconnected_evt
        # 实测读事务 RTT 约 120~210ms (BLE 连接间隔主导), 0.5s 超时留足余量
        self.rx_timeout = rx_timeout
        self.retry_delay = retry_delay
        self._buf = bytearray()
        self._rx_evt = asyncio.Event()
        self._lock = asyncio.Lock()
        self._disc_watch: asyncio.Task | None = None

    @property
    def is_connected(self) -> bool:
        return self.client.is_connected and not self.disconnected_evt.is_set()

    def _on_notify(self, _char: object, data: bytearray) -> None:
        self._buf.extend(data)
        if len(self._buf) > self.RX_BUF_MAX:
            del self._buf[: -self.RX_BUF_MAX]
        self._rx_evt.set()

    async def _watch_disconnect(self) -> None:
        await self.disconnected_evt.wait()
        self._rx_evt.set()

    async def start(self) -> None:
        try:
            await self.client.start_notify(self.rx_uuid, self._on_notify)
        except (BleakError, OSError) as e:
            raise BleConnectError(f"启用 RX 通知失败: {e}") from e
        self._disc_watch = asyncio.create_task(self._watch_disconnect())

    async def close(self) -> None:
        if self._disc_watch is not None:
            self._disc_watch.cancel()
            await asyncio.gather(self._disc_watch, return_exceptions=True)
            self._disc_watch = None

    async def transact(self, frame: bytes, expect_len: int, wait_s: float) -> bytes:
        """执行单次 Modbus 事务, 校验 CRC 并识别异常帧。"""
        async with self._lock:
            if not self.is_connected:
                raise BleConnectError("发送前检测到 BLE 未连接")

            slave, req_fc = frame[0], frame[1]
            self._buf.clear()
            self._rx_evt.clear()
            try:
                await self.client.write_gatt_char(self.tx_uuid, frame, response=False)
            except (BleakError, OSError) as e:
                raise BleConnectError(f"写入 TX 特征失败: {e}") from e

            deadline = time.monotonic() + wait_s
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                try:
                    await asyncio.wait_for(self._rx_evt.wait(), timeout=remaining)
                except asyncio.TimeoutError:
                    break
                self._rx_evt.clear()
                if self.disconnected_evt.is_set():
                    raise BleConnectError("等待响应期间 BLE 连接意外断开")
                f = extract_modbus_frame(self._buf, slave, req_fc, expect_len)
                if f is not None:
                    if f[1] == (req_fc | 0x80):
                        raise ModbusExceptionError(req_fc, f[2], f)
                    return f

            if not self._buf:
                raise ModbusTimeoutError(f"等待 {wait_s:.2f}s 无响应 (TX={hx(frame)})")
            raise ModbusCRCError(
                f"收到 {len(self._buf)} 字节但帧不完整或 CRC 校验失败: RX={hx(self._buf)}"
            )


async def transact_retry(
    link: BleUartLink,
    frame: bytes,
    expect_len: int,
    *,
    tag: str,
    retries: int = 3,
    validator: Callable[[bytes], None] | None = None,
) -> bytes:
    """带重试的 Modbus 事务: 自动对超时、CRC 错误、ACK 不一致及从站忙进行重发。"""
    last_err: Exception | None = None
    attempts = max(1, retries)
    wait_s = link.rx_timeout
    retry_delay = link.retry_delay

    for attempt in range(1, attempts + 1):
        prefix = f"[{tag}]" if attempt == 1 else f"[{tag} retry {attempt}/{attempts}]"
        print(f"{prefix} TX {hx(frame)}")
        try:
            rx = await link.transact(frame, expect_len, wait_s)
            print(f"{prefix} RX {hx(rx)}")
            if validator is not None:
                validator(rx)
            return rx
        except BleConnectError:
            raise
        except ModbusExceptionError as e:
            print(f"{prefix} {e}", file=sys.stderr)
            # 仅 0x06 (从站忙) 允许重试, 其余异常码直接终止
            if e.exc_code != 0x06 or attempt >= attempts:
                raise
            last_err = e
        except (ModbusTimeoutError, ModbusCRCError, ModbusAckError, ModbusProtocolError) as e:
            print(f"{prefix} 告警: {e}", file=sys.stderr)
            last_err = e
            if attempt >= attempts:
                raise

        await sleep_with_disconnect_guard(retry_delay, link.disconnected_evt)

    assert last_err is not None
    raise last_err


async def read_position(link: BleUartLink, *, tag: str, retries: int) -> float:
    """读取并校验当前阀门角度 (°)。"""
    angle_box: list[float] = []

    def _validate_read(rx: bytes) -> None:
        angle_box.append(parse_pos(rx))

    await transact_retry(
        link, CMD_READ_POS, expect_len=7, tag=tag, retries=retries, validator=_validate_read
    )
    ang = angle_box[-1]
    print(f"[{tag}] position = {ang:.2f}° (CRC OK)")
    return ang


async def write_valve_cmd(link: BleUartLink, cmd: bytes, *, tag: str, retries: int) -> None:
    """发送 FC06 写命令并严格确认回显 ACK 与发送帧一致。"""

    def _validate_fc06_ack(rx: bytes) -> None:
        if rx != cmd:
            raise ModbusAckError(f"FC06 写 ACK 回显不匹配: 期望 {hx(cmd)}, 实际 {hx(rx)}")

    await transact_retry(
        link, cmd, expect_len=8, tag=tag, retries=retries, validator=_validate_fc06_ack
    )
    print(f"[{tag}] write ACK verified")


async def wait_until_reached(
    link: BleUartLink,
    *,
    target_deg: float,
    tol_deg: float,
    timeout_s: float,
    poll_interval_s: float,
    tx_retries: int,
    settle_delta_deg: float = 0.3,
) -> float:
    """闭环轮询阀门位置, 直到进入目标容差带且读数稳定, 或超时报错。"""
    t0 = time.monotonic()
    deadline = t0 + timeout_s
    prev_ang: float | None = None
    last_ang: float | None = None
    consecutive_comm_err = 0
    poll_idx = 0

    while time.monotonic() < deadline:
        await sleep_with_disconnect_guard(poll_interval_s, link.disconnected_evt)
        poll_idx += 1
        try:
            ang = await read_position(link, tag=f"poll#{poll_idx}", retries=tx_retries)
            consecutive_comm_err = 0
        except BleConnectError:
            raise
        except (ModbusTimeoutError, ModbusProtocolError) as e:
            consecutive_comm_err += 1
            if consecutive_comm_err >= 2:
                raise
            print(f"[poll#{poll_idx}] 单次轮询读失败, 继续观察: {e}", file=sys.stderr)
            continue

        last_ang = ang
        err = abs(ang - target_deg)
        settled = prev_ang is not None and abs(ang - prev_ang) <= settle_delta_deg
        prev_ang = ang

        if err <= tol_deg and settled:
            elapsed = time.monotonic() - t0
            print(
                f"[reached] 到位确认: {ang:.2f}° (目标 {target_deg:.2f}°±{tol_deg:.2f}°, 耗时 {elapsed:.2f}s)"
            )
            return ang

    elapsed = time.monotonic() - t0
    last_str = f"{last_ang:.2f}°" if last_ang is not None else "未知"
    raise ValveNotReachedError(
        f"等待 {elapsed:.2f}s 未到位: 当前={last_str}, 目标={target_deg:.2f}°±{tol_deg:.2f}°"
    )


def bluez_cached_device(mac: str, adapter: str) -> BLEDevice:
    """按 BlueZ D-Bus 路径构造设备对象, 跳过扫描直连 (要求 BlueZ 对象树中已有该设备)。"""
    mac = mac.upper()
    adapter_path = f"/org/bluez/{adapter}"
    path = f"{adapter_path}/dev_{mac.replace(':', '_')}"
    return BLEDevice(mac, None, {"path": path, "props": {"Adapter": adapter_path, "Alias": mac}})


async def wait_stale_link_released(dev: BLEDevice, timeout_s: float = 3.0) -> None:
    """上次会话快速退出后 BlueZ 可能仍在释放链路; 此时 bleak 会跳过 Connect 并在随后掉线, 需等其断开。"""
    from bleak.backends.bluezdbus.manager import get_global_bluez_manager

    manager = await get_global_bluez_manager()
    path = dev.details["path"]
    if not manager.is_connected(path):
        return
    print("[conn] BlueZ 中该设备仍处于连接态 (上次会话正在释放), 等待断开...")
    deadline = time.monotonic() + timeout_s
    while manager.is_connected(path) and time.monotonic() < deadline:
        await asyncio.sleep(0.05)


async def connect_with_retry(
    mac: str,
    baud: int,
    conn_retries: int,
    closing_guard: list[bool],
    *,
    adapter: str = "hci0",
    direct: bool = True,
    scan_timeout: float = 10.0,
    conn_timeout: float = 15.0,
    cfg_settle_s: float = 0.1,
) -> tuple[BleakClient, asyncio.Event]:
    """带退避重试的 BLE 连接 + 串口参数初始化。

    direct=True 时优先按 BlueZ 缓存路径直连 (省去 1~10s 扫描), 设备不在 BlueZ 缓存中时回退扫描。
    """
    attempts = max(1, conn_retries)
    last_err: Exception | None = None
    use_direct = direct
    attempt = 0

    while attempt < attempts:
        attempt += 1
        disconnected_evt = asyncio.Event()
        client: BleakClient | None = None
        t0 = time.monotonic()

        def _on_disconnect(_c: BleakClient) -> None:
            disconnected_evt.set()
            if not closing_guard[0]:
                print("[ble] 告警: 蓝牙连接意外断开 (unexpected disconnect)", file=sys.stderr)

        try:
            if use_direct:
                print(f"[conn {attempt}/{attempts}] direct connect {mac} (BlueZ cache) ...")
                dev = bluez_cached_device(mac, adapter)
            else:
                print(f"[conn {attempt}/{attempts}] scanning {mac} ...")
                dev = await BleakScanner.find_device_by_address(
                    mac, timeout=scan_timeout, bluez={"adapter": adapter}
                )
                if dev is None:
                    raise BleConnectError(
                        f"扫描 {scan_timeout:.0f}s 未找到设备 {mac} (检查模块供电及是否被其它主机占用)"
                    )
            await wait_stale_link_released(dev)
            t_found = time.monotonic()

            client = BleakClient(dev, disconnected_callback=_on_disconnect, timeout=conn_timeout)
            await client.connect(dangerous_use_bleak_cache=True)
            if not client.is_connected:
                raise BleConnectError("connect() 返回后未处于已连接状态")
            t_conn = time.monotonic()

            await client.write_gatt_char(CFG_UUID, baud_cmd(baud), response=True)
            print(
                f"[conn {attempt}/{attempts}] connected, module UART set to {baud} 8N1 "
                f"(find {t_found - t0:.2f}s, connect {t_conn - t_found:.2f}s, "
                f"cfg {time.monotonic() - t_conn:.2f}s)"
            )
            # 配置写为带响应写, 返回即已被模块接收; 仅留短暂时间让模块切换串口参数
            if cfg_settle_s > 0:
                await sleep_with_disconnect_guard(cfg_settle_s, disconnected_evt)
            return client, disconnected_evt

        except (BleConnectError, BleakError, TimeoutError, asyncio.TimeoutError, OSError) as e:
            last_err = e
            cache_miss = isinstance(e, BleakDeviceNotFoundError) or (
                isinstance(e, BleakError) and "not found" in str(e)
            )
            if use_direct and cache_miss:
                # 缓存未命中不计入重试次数, 立即改为扫描
                print(f"[conn {attempt}/{attempts}] BlueZ 缓存中无该设备, 回退扫描", file=sys.stderr)
                use_direct = False
                attempt -= 1
                continue
            # 直连失败后改用扫描, 以刷新 BlueZ 设备对象
            use_direct = False
            print(f"[conn {attempt}/{attempts}] 连接失败: {e}", file=sys.stderr)
            if client is not None:
                closing_guard[0] = True
                try:
                    await client.disconnect()
                except Exception:
                    pass
                finally:
                    closing_guard[0] = False
            if attempt < attempts:
                backoff = 1.0 * attempt
                print(f"[conn] {backoff:.1f}s 后重试...", file=sys.stderr)
                await asyncio.sleep(backoff)

    raise BleConnectError(f"经过 {attempts} 次尝试仍无法建立 BLE 连接: {last_err}")


async def disconnect_quick(client: BleakClient, wait_s: float) -> None:
    """下发 BlueZ Disconnect 后最多等待 wait_s。

    BlueZ 确认链路释放约需 2s; Disconnect 请求一经发出, 即使本进程提前退出 bluetoothd 也会完成断开。
    """
    try:
        await asyncio.wait_for(client.disconnect(), timeout=wait_s)
    except asyncio.TimeoutError:
        print(f"[ble] disconnect 已下发, 不再等待链路释放确认 (>{wait_s:.1f}s)")
    except Exception:
        pass


async def run() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(line_buffering=True)

    ap = argparse.ArgumentParser(description="FH-RS RS485 比例阀 BLE 控制工具 (带可靠校验与闭环到位检测)")
    ap.add_argument("--mac", default=DEFAULT_MAC, help=f"BLE 模块 MAC (默认 {DEFAULT_MAC})")
    ap.add_argument("--action", choices=("read", "open", "close"), default="read")
    ap.add_argument("--baud", type=int, default=9600, help="模块串口波特率(每次连接都会下发)")
    ap.add_argument("--chan", choices=tuple(UART_CHARS), default="fff", help="透传通道 fff(默认)/ffe")
    ap.add_argument("--adapter", default="hci0", help="BlueZ 适配器 (默认 hci0)")
    ap.add_argument("--scan", action="store_true", help="强制先扫描再连接 (默认按 BlueZ 缓存直连, 失败自动回退扫描)")
    ap.add_argument("--conn-retries", type=int, default=3, help="BLE 连接最大尝试次数 (默认 3)")
    ap.add_argument("--tx-retries", type=int, default=3, help="单次 Modbus 事务最大尝试次数 (默认 3)")
    ap.add_argument("--tol", type=float, default=3.0, help="到位角度容差 ° (默认 3.0, 手册精度 ±3%%≈±2.7°)")
    ap.add_argument("--reach-timeout", type=float, default=6.5, help="到位等待超时秒数 (默认 6.5s)")
    ap.add_argument("--poll-interval", type=float, default=0.2, help="到位轮询间隔秒数 (默认 0.2s)")
    ap.add_argument("--rx-timeout", type=float, default=0.5, help="单次 Modbus 响应超时秒数 (默认 0.5s)")
    ap.add_argument("--retry-delay", type=float, default=0.05, help="Modbus 重发间隔秒数 (默认 0.05s)")
    ap.add_argument("--cfg-settle", type=float, default=0.1, help="下发串口参数后等待秒数 (默认 0.1s)")
    ap.add_argument("--pre-read", action="store_true", help="open/close 前先读一次当前角度 (默认跳过)")
    ap.add_argument(
        "--disconnect-wait", type=float, default=0.3, help="退出时等待断开确认的最长秒数 (默认 0.3s)"
    )
    args = ap.parse_args()

    rx_uuid, tx_uuid = UART_CHARS[args.chan]
    client: BleakClient | None = None
    link: BleUartLink | None = None
    closing_guard = [False]

    try:
        client, disconnected_evt = await connect_with_retry(
            args.mac,
            args.baud,
            conn_retries=args.conn_retries,
            closing_guard=closing_guard,
            adapter=args.adapter,
            direct=not args.scan,
            cfg_settle_s=args.cfg_settle,
        )
        print(f"channel={args.chan}")
        link = BleUartLink(
            client,
            rx_uuid,
            tx_uuid,
            disconnected_evt,
            rx_timeout=args.rx_timeout,
            retry_delay=args.retry_delay,
        )
        await link.start()

        if args.action == "read" or args.pre_read:
            await read_position(link, tag="before", retries=args.tx_retries)

        if args.action in ("open", "close"):
            cmd = CMD_SET_90 if args.action == "open" else CMD_SET_0
            target_deg = 90.0 if args.action == "open" else 0.0

            await write_valve_cmd(link, cmd, tag=args.action, retries=args.tx_retries)
            await wait_until_reached(
                link,
                target_deg=target_deg,
                tol_deg=args.tol,
                timeout_s=args.reach_timeout,
                poll_interval_s=args.poll_interval,
                tx_retries=args.tx_retries,
            )

        return EXIT_OK

    except BleConnectError as e:
        print(f"[ERROR][EXIT={EXIT_CONNECT_ERR}] 蓝牙连接错误: {e}", file=sys.stderr)
        return EXIT_CONNECT_ERR
    except ModbusTimeoutError as e:
        print(f"[ERROR][EXIT={EXIT_TIMEOUT_ERR}] 通信超时: {e}", file=sys.stderr)
        return EXIT_TIMEOUT_ERR
    except ModbusProtocolError as e:
        print(f"[ERROR][EXIT={EXIT_PROTOCOL_ERR}] 协议校验错误: {e}", file=sys.stderr)
        return EXIT_PROTOCOL_ERR
    except ValveNotReachedError as e:
        print(f"[ERROR][EXIT={EXIT_NOT_REACHED}] 阀门未到位: {e}", file=sys.stderr)
        return EXIT_NOT_REACHED
    finally:
        if link is not None:
            await link.close()
        if client is not None and client.is_connected:
            closing_guard[0] = True
            await disconnect_quick(client, args.disconnect_wait)


if __name__ == "__main__":
    raise SystemExit(asyncio.run(run()))
