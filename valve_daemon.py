#!/usr/bin/env python3
"""阀门 BLE 常驻服务: 保持一条 BLE 连接, 通过 Unix socket 接收 read/open/close 请求。

单次动作延迟 = 1 次 GATT 往返 (~130ms) + 阀门行程, 省去每次的连接/配置/断开 (~2s+)。
断线自动后台重连。

启动:  python3 valve_daemon.py [--mac ...] [--sock /tmp/valve.sock]
客户端: python3 valve_client.py open|close|read   (退出码与 control_valve_ble.py 一致)
协议:  每行一个 JSON。请求 {"action": "read|open|close|ping"}
       响应 {"ok": bool, "code": 退出码, "angle": 角度|null, "msg": 说明}
"""

from __future__ import annotations

import argparse
import asyncio
import json
import os
import signal
import sys
import time

import control_valve_ble as cv

DEFAULT_SOCK = "/tmp/valve.sock"


class ValveService:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.rx_uuid, self.tx_uuid = cv.UART_CHARS[args.chan]
        self.client: cv.BleakClient | None = None
        self.link: cv.BleUartLink | None = None
        self.closing_guard = [False]
        self.lock = asyncio.Lock()  # 串行化所有阀门操作
        self.stopping = False

    # ---- 连接管理 ----
    def connected(self) -> bool:
        return self.link is not None and self.link.is_connected

    async def _drop(self) -> None:
        link, client = self.link, self.client
        self.link = self.client = None
        if link is not None:
            await link.close()
        if client is not None and client.is_connected:
            self.closing_guard[0] = True
            await cv.disconnect_quick(client, self.args.disconnect_wait)
            self.closing_guard[0] = False

    async def _ensure(self) -> None:
        if self.connected():
            return
        await self._drop()
        a = self.args
        client, evt = await cv.connect_with_retry(
            a.mac,
            a.baud,
            conn_retries=a.conn_retries,
            closing_guard=self.closing_guard,
            adapter=a.adapter,
            cfg_settle_s=a.cfg_settle,
        )
        link = cv.BleUartLink(
            client, self.rx_uuid, self.tx_uuid, evt, rx_timeout=a.rx_timeout, retry_delay=a.retry_delay
        )
        await link.start()
        self.client, self.link = client, link

    async def maintain(self) -> None:
        """后台保活: 断线后自动重连, 使请求到来时链路通常已就绪。"""
        while not self.stopping:
            if not self.connected():
                async with self.lock:
                    try:
                        await self._ensure()
                        print("[daemon] BLE 链路就绪")
                    except cv.BleConnectError as e:
                        print(f"[daemon] 重连失败: {e}", file=sys.stderr)
            await asyncio.sleep(self.args.reconnect_interval)

    async def shutdown(self) -> None:
        self.stopping = True
        async with self.lock:
            await self._drop()

    # ---- 请求处理 ----
    async def _do(self, action: str) -> float | None:
        a = self.args
        assert self.link is not None
        if action == "read":
            return await cv.read_position(self.link, tag="read", retries=a.tx_retries)
        cmd = cv.CMD_SET_90 if action == "open" else cv.CMD_SET_0
        target = 90.0 if action == "open" else 0.0
        await cv.write_valve_cmd(self.link, cmd, tag=action, retries=a.tx_retries)
        return await cv.wait_until_reached(
            self.link,
            target_deg=target,
            tol_deg=a.tol,
            timeout_s=a.reach_timeout,
            poll_interval_s=a.poll_interval,
            tx_retries=a.tx_retries,
        )

    async def handle(self, action: str) -> dict:
        if action == "ping":
            return {"ok": True, "code": cv.EXIT_OK, "angle": None, "msg": f"connected={self.connected()}"}
        if action not in ("read", "open", "close"):
            return {"ok": False, "code": cv.EXIT_PROTOCOL_ERR, "angle": None, "msg": f"未知 action: {action}"}

        t0 = time.monotonic()
        async with self.lock:
            # 链路中途掉线时重连并重试一次
            for attempt in (1, 2):
                try:
                    await self._ensure()
                    angle = await self._do(action)
                    return {
                        "ok": True, "code": cv.EXIT_OK, "angle": angle,
                        "msg": f"{action} ok ({time.monotonic() - t0:.2f}s)",
                    }
                except cv.BleConnectError as e:
                    await self._drop()
                    if attempt == 2:
                        return {"ok": False, "code": cv.EXIT_CONNECT_ERR, "angle": None, "msg": f"蓝牙连接错误: {e}"}
                except cv.ModbusTimeoutError as e:
                    return {"ok": False, "code": cv.EXIT_TIMEOUT_ERR, "angle": None, "msg": f"通信超时: {e}"}
                except cv.ModbusProtocolError as e:
                    return {"ok": False, "code": cv.EXIT_PROTOCOL_ERR, "angle": None, "msg": f"协议校验错误: {e}"}
                except cv.ValveNotReachedError as e:
                    return {"ok": False, "code": cv.EXIT_NOT_REACHED, "angle": None, "msg": f"阀门未到位: {e}"}
        raise AssertionError("unreachable")

    async def on_conn(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        try:
            line = await asyncio.wait_for(reader.readline(), timeout=5)
            try:
                action = json.loads(line).get("action", "")
            except (ValueError, AttributeError):
                resp = {"ok": False, "code": cv.EXIT_PROTOCOL_ERR, "angle": None, "msg": "请求不是合法 JSON"}
            else:
                resp = await self.handle(action)
            writer.write((json.dumps(resp, ensure_ascii=False) + "\n").encode())
            await writer.drain()
        except (asyncio.TimeoutError, ConnectionError):
            pass
        finally:
            writer.close()


async def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(line_buffering=True)
    ap = argparse.ArgumentParser(description="阀门 BLE 常驻服务")
    ap.add_argument("--sock", default=DEFAULT_SOCK, help=f"Unix socket 路径 (默认 {DEFAULT_SOCK})")
    ap.add_argument("--mac", default=cv.DEFAULT_MAC)
    ap.add_argument("--adapter", default="hci0")
    ap.add_argument("--baud", type=int, default=9600)
    ap.add_argument("--chan", choices=tuple(cv.UART_CHARS), default="fff")
    ap.add_argument("--conn-retries", type=int, default=3)
    ap.add_argument("--tx-retries", type=int, default=3)
    ap.add_argument("--tol", type=float, default=3.0)
    ap.add_argument("--reach-timeout", type=float, default=6.5)
    ap.add_argument("--poll-interval", type=float, default=0.2)
    ap.add_argument("--rx-timeout", type=float, default=0.5)
    ap.add_argument("--retry-delay", type=float, default=0.05)
    ap.add_argument("--cfg-settle", type=float, default=0.1)
    ap.add_argument("--disconnect-wait", type=float, default=0.3)
    ap.add_argument("--reconnect-interval", type=float, default=2.0, help="断线后台重连检查间隔秒")
    args = ap.parse_args()

    svc = ValveService(args)
    if os.path.exists(args.sock):
        os.unlink(args.sock)
    server = await asyncio.start_unix_server(svc.on_conn, path=args.sock)
    os.chmod(args.sock, 0o660)
    print(f"[daemon] listening on {args.sock}")

    stop = asyncio.Event()
    loop = asyncio.get_running_loop()
    for s in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(s, stop.set)

    maint = asyncio.create_task(svc.maintain())
    await stop.wait()
    print("[daemon] shutting down")
    maint.cancel()
    await asyncio.gather(maint, return_exceptions=True)
    server.close()
    await svc.shutdown()
    if os.path.exists(args.sock):
        os.unlink(args.sock)
    return 0


if __name__ == "__main__":
    raise SystemExit(asyncio.run(main()))
