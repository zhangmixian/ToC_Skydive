"""Offline-only HTTP API for the XW5800 panel."""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import secrets
import select
import socket
import time

from panel import BODY_SECONDS, Simulation

WEB = Path(__file__).resolve().parent / "web"
ASSETS = {
    "index.html": "text/html",
    "style.css": "text/css",
    "app.js": "text/javascript",
    "scene.js": "text/javascript",
}
RESERVED = {8000, 8001, 18311, 18312}


def unique_keys(pairs):
    body = {}
    for key, value in pairs:
        if key in body:
            raise ValueError("重复字段")
        body[key] = value
    return body


class PanelServer(ThreadingHTTPServer):
    daemon_threads = True
    request_queue_size = 32

    def __init__(self, port: int):
        if port in RESERVED or not 0 <= port <= 65535:
            raise ValueError("端口无效或为原业务保留")
        self.simulation = Simulation()
        self.session = secrets.token_hex(16)
        super().__init__(("127.0.0.1", port), Handler)
        if self.server_port in RESERVED:
            self.server_close()
            raise ValueError("动态端口命中保留端口")

    def verify_request(self, request, client_address):
        return client_address[0] == "127.0.0.1"


class Handler(BaseHTTPRequestHandler):
    server_version = "XW5800-Simulation"
    sys_version = ""
    timeout = BODY_SECONDS

    def handle_one_request(self):
        self.received_at = time.monotonic()
        super().handle_one_request()

    def log_message(self, fmt, *args):
        # The event endpoint contains only typed commands and simulation state.
        pass

    def send_data(self, code, data, mime="application/json", session=False, *, frame_age_ms=None):
        if mime == "application/json":
            data = json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode()
        self.close_connection = True
        self.send_response(code)
        self.send_header("Content-Type", mime + "; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Connection", "close")
        self.send_header("Cache-Control", "no-store")
        if frame_age_ms is not None:
            self.send_header("X-Panel-Frame-Age-Ms", str(frame_age_ms))
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header(
            "Content-Security-Policy",
            "default-src 'none'; script-src 'self'; style-src 'self' 'unsafe-inline'; img-src 'self' data:; font-src 'self'; connect-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'",
        )
        if session:
            self.send_header("Set-Cookie", self.cookie + "; Max-Age=12; Path=/; SameSite=Strict; HttpOnly")
        self.end_headers()
        if self.command != "HEAD":
            self.wfile.write(data)

    @property
    def cookie(self):
        return f"panel_{self.server.server_port}={self.server.session}"

    def fail(self, code, message):
        self.send_data(code, self.server.simulation.snapshot() | {"error": message})

    def send_error(self, code, message=None, explain=None):
        self.fail(code, "不支持的请求")

    def allowed(self):
        hosts = self.headers.get_all("Host", [])
        origins = self.headers.get_all("Origin", [])
        sites = self.headers.get_all("Sec-Fetch-Site", [])
        port = self.server.server_port
        if len(hosts) != 1 or hosts[0] not in (f"127.0.0.1:{port}", f"localhost:{port}"):
            return False
        if origins != ["http://" + hosts[0]] and (origins or self.command == "POST"):
            return False
        if sites and sites != ["same-origin"] and not (self.command in {"GET", "HEAD"} and sites == ["none"]):
            return False
        return not self.headers.get_all("Transfer-Encoding") and not self.headers.get_all("Content-Encoding")

    def do_GET(self):
        if not self.allowed():
            return self.fail(403, "仅允许本机同源请求")
        path = self.path.partition("?")[0]
        if path == "/api/state":
            return self.send_data(200, self.server.simulation.snapshot(), session=True)
        if path == "/api/events":
            return self.send_data(200, self.server.simulation.history())
        name = "index.html" if path == "/" else path.removeprefix("/")
        if name not in ASSETS or path not in {"/", "/" + name}:
            return self.fail(404, "没有此资源")
        file = WEB / name
        if file.is_symlink() or WEB.is_symlink() or not file.is_file():
            return self.fail(404, "未找到界面资源")
        self.send_data(200, file.read_bytes(), ASSETS[name], session=name == "index.html")

    do_HEAD = do_GET

    def do_POST(self):
        started = self.received_at
        if not self.allowed():
            return self.fail(403, "仅允许本机同源请求")
        if self.path != "/api/command":
            return self.fail(404, "没有此命令入口")
        if len(self.headers.get_all("Content-Type", [])) != 1 or self.headers.get_content_type() != "application/json":
            return self.fail(415, "仅接受 JSON 指令")
        sizes = self.headers.get_all("Content-Length", [])
        if (
            len(sizes) != 1
            or not sizes[0].isascii()
            or not sizes[0].isdigit()
            or len(sizes[0]) > 4
            or not 0 < int(sizes[0]) <= 1024
        ):
            return self.fail(413, "指令长度无效")
        try:
            raw = self.rfile.read(int(sizes[0]))
            if len(raw) != int(sizes[0]):
                return self.fail(400, "指令不完整")
            data = json.loads(raw.decode("utf-8"), object_pairs_hook=unique_keys)
        except (ValueError, RecursionError):
            return self.fail(400, "无法解析 JSON 指令")
        except TimeoutError:
            return self.fail(408, "读取指令超时")
        stop = isinstance(data, dict) and data.get("action") == "stop"
        if (
            not stop
            and self.headers.get("Sec-Fetch-Site")
            and self.cookie not in self.headers.get("Cookie", "").split("; ")
        ):
            return self.fail(409, "模拟会话已过期，请重新同步")
        # A lost connection must not cause queued work or a retry.
        if not stop:
            try:
                if (
                    select.select([self.connection], [], [], 0)[0]
                    and self.connection.recv(1, socket.MSG_PEEK | socket.MSG_DONTWAIT) == b""
                ):
                    return
            except (BlockingIOError, TimeoutError):
                pass
        status, snapshot = self.server.simulation.command(data, started)
        self.send_data(status, snapshot)


def main():
    parser = argparse.ArgumentParser(description="XW5800 本机单步模拟面板")
    parser.add_argument("--port", type=int, default=8765, help="本机端口（默认 8765，0 由系统分配）")
    opts = parser.parse_args()
    try:
        server = PanelServer(opts.port)
    except (ValueError, OSError) as exc:
        parser.error(f"不能启动本机面板：{exc}")
    with server:
        print(f"仅模拟 · 未连接实机  http://127.0.0.1:{server.server_port}/  （Ctrl+C 退出）", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            print("模拟已结束")
