#!/usr/bin/env python3
"""
SimplexRT Dashboard WebSocket + Static HTTP Proxy (bench/dashboard/ws_proxy.py)

Zero external pip dependencies (Python 3 standard library only):
  - Serves bench/dashboard/ static files on HTTP port 8080
  - Upgrades /ws to RFC 6455 WebSocket, streaming 50 Hz JSON from QNX TCP:9001
  - Forwards POST /cmd to QNX TCP:9002 (interactive human-hand & F2-F6 buttons)
"""

import argparse
import base64
import hashlib
import http.server
import os
import socket
import struct
import threading


WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


def ws_encode_text(payload: bytes) -> bytes:
    n = len(payload)
    if n < 126:
        header = struct.pack("!BB", 0x81, n)
    elif n < 65536:
        header = struct.pack("!BBH", 0x81, 126, n)
    else:
        header = struct.pack("!BBQ", 0x81, 127, n)
    return header + payload


def forward_cmd(qnx_host: str, cmd_port: int, line: str) -> bool:
    try:
        with socket.create_connection((qnx_host, cmd_port), timeout=2.0) as s:
            s.sendall((line.strip() + "\n").encode("utf-8"))
        return True
    except OSError:
        return False


class DashboardHandler(http.server.SimpleHTTPRequestHandler):
    qnx_host = "127.0.0.1"
    telem_port = 9001
    cmd_port = 9002

    def end_headers(self):
        self.send_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0")
        super().end_headers()

    def log_message(self, fmt, *args):
        pass

    def do_POST(self):
        if self.path == "/cmd":
            length = int(self.headers.get("Content-Length", "0"))
            body = self.rfile.read(length).decode("utf-8", errors="ignore")
            ok = forward_cmd(self.qnx_host, self.cmd_port, body)
            self.send_response(200 if ok else 502)
            self.send_header("Content-Type", "text/plain")
            self.end_headers()
            self.wfile.write(b"OK\n" if ok else b"ERR\n")
            return
        self.send_error(404)

    def do_GET(self):
        if self.path == "/ws" and self.headers.get("Upgrade", "").lower() == "websocket":
            self._handle_ws()
            return
        super().do_GET()

    def _handle_ws(self):
        key = self.headers.get("Sec-WebSocket-Key", "")
        accept = base64.b64encode(
            hashlib.sha1((key + WS_GUID).encode("utf-8")).digest()
        ).decode("ascii")
        resp = (
            "HTTP/1.1 101 Switching Protocols\r\n"
            "Upgrade: websocket\r\n"
            "Connection: Upgrade\r\n"
            f"Sec-WebSocket-Accept: {accept}\r\n\r\n"
        )
        self.connection.sendall(resp.encode("ascii"))

        try:
            qnx_sock = socket.create_connection((self.qnx_host, self.telem_port), timeout=5.0)
            qnx_sock.settimeout(None)
        except OSError:
            return

        buf = ""
        try:
            while True:
                chunk = qnx_sock.recv(8192)
                if not chunk:
                    break
                buf += chunk.decode("utf-8", errors="ignore")
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    line = line.strip()
                    if line:
                        self.connection.sendall(ws_encode_text(line.encode("utf-8")))
        except OSError:
            pass
        finally:
            qnx_sock.close()


class ThreadingHTTPServer(http.server.ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def main():
    parser = argparse.ArgumentParser(description="SimplexRT Dashboard WebSocket Proxy")
    parser.add_argument("--http-port", type=int, default=8080)
    parser.add_argument("--bind", default="127.0.0.1")
    parser.add_argument("--qnx-host", default="127.0.0.1")
    parser.add_argument("--telem-port", type=int, default=9001)
    parser.add_argument("--cmd-port", type=int, default=9002)
    args = parser.parse_args()

    os.chdir(os.path.dirname(os.path.abspath(__file__)))
    DashboardHandler.qnx_host = args.qnx_host
    DashboardHandler.telem_port = args.telem_port
    DashboardHandler.cmd_port = args.cmd_port

    srv = ThreadingHTTPServer((args.bind, args.http_port), DashboardHandler)
    print(f"[dashboard] Open http://{args.bind}:{args.http_port} (bridging QNX {args.qnx_host}:{args.telem_port})")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
