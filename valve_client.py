#!/usr/bin/env python3
"""valve_daemon 的命令行客户端 (无 bleak 依赖)。

用法: python3 valve_client.py {read|open|close|ping} [--sock /tmp/valve.sock] [--timeout 15]
退出码: 与 control_valve_ble.py 一致 (0 成功, 2 蓝牙, 3 超时, 4 协议, 5 未到位); 6 = 无法连接守护进程。

也可作为库使用: from valve_client import send; send("open")
"""

from __future__ import annotations

import argparse
import json
import socket
import sys

DEFAULT_SOCK = "/tmp/valve.sock"
EXIT_DAEMON_UNREACHABLE = 6


def send(action: str, sock_path: str = DEFAULT_SOCK, timeout: float = 15.0) -> dict:
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
        s.settimeout(timeout)
        s.connect(sock_path)
        s.sendall((json.dumps({"action": action}) + "\n").encode())
        data = b""
        while not data.endswith(b"\n"):
            chunk = s.recv(4096)
            if not chunk:
                break
            data += chunk
    return json.loads(data)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("action", choices=("read", "open", "close", "ping"))
    ap.add_argument("--sock", default=DEFAULT_SOCK)
    ap.add_argument("--timeout", type=float, default=15.0, help="等待响应秒数 (含连接重试)")
    args = ap.parse_args()
    try:
        r = send(args.action, args.sock, args.timeout)
    except (OSError, ValueError) as e:
        print(f"[ERROR][EXIT={EXIT_DAEMON_UNREACHABLE}] 无法与守护进程通信 ({args.sock}): {e}", file=sys.stderr)
        return EXIT_DAEMON_UNREACHABLE
    ang = f" angle={r['angle']:.2f}°" if r.get("angle") is not None else ""
    print(f"{'OK' if r['ok'] else 'FAIL'}{ang} {r['msg']}", file=None if r["ok"] else sys.stderr)
    return int(r["code"])


if __name__ == "__main__":
    raise SystemExit(main())
