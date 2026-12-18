"""Loopback live UI: feedback stays live even when every motion capability is unavailable."""

from __future__ import annotations

import argparse
import hashlib
from http.server import ThreadingHTTPServer
import json
import os
import re
import secrets
import select
import sys
import threading
import time
from urllib.parse import parse_qs, urlsplit

from live_backend import ReadOnlyBridge, empty
from live_curves import DEFAULT_WINDOW_S, MAX_SERIES, MAX_WINDOW_S
from panel import ACTIONS, ARM, HAND, STEPS, valid_id
from panel_server import Handler, RESERVED, unique_keys

HEARTBEAT = 1.2
LEASE = 30.0
BENCH_LEASE = 86400.0 * 365
# Keep returning 403 to older clients even if a provider advertises torso steps.
LEGACY_TORSO = {"waist+", "waist-", "knee+", "knee-"}
MOTION = frozenset(axis + sign for axis in (*ARM, *HAND, "grip") for sign in "+-")
MOTION = MOTION | {"hand_reset"}


class LiveHTTPServer(ThreadingHTTPServer):
    daemon_threads = True
    request_queue_size = 16

    def __init__(self, provider, port=8766, *, executor=None, manual=False):
        if port in RESERVED | {8765} or not 0 <= port <= 65535:
            raise ValueError("端口被保留或无效")
        self.provider = provider
        self.session = secrets.token_hex(16)
        self.executor = executor
        self.manual = manual
        self.bench = bool(getattr(provider, "bench", False))
        self.bench_waiting = set()
        self.bench_health_at = 0.0
        self.lock = threading.RLock()
        self.pages = {}
        self.ids = set()
        self.owner = None
        self.pending = None
        self.pending_until = 0.0
        self.expiry = 0.0
        self.seq = 0
        self.last = None
        self.stop_receipt = None
        self.op = None
        self.op_deadline = 0.0
        self.closed = threading.Event()
        super().__init__(("127.0.0.1", port), LiveHandler)
        if self.server_port in RESERVED | {8765}:
            super().server_close()
            raise ValueError("端口被保留")
        self.watch = threading.Thread(target=self._watchdog, daemon=True)
        self.watch.start()

    def verify_request(self, request, client_address):
        return client_address[0] == "127.0.0.1"

    def _revoke(self, why):
        self.pending = None
        if self.op is not None:
            self.op.set()
        if self.owner is not None:
            self.owner = None
            self.seq += 1
            self.last = dict(action="disable", ok=False, message=why)

    def _watchdog(self):
        while not self.closed.wait(0.025):
            with self.lock:
                if self.pending:
                    try:
                        if time.monotonic() >= self.pending_until or not self._health()["ready"]:
                            self._revoke("待确认许可失效")
                    except Exception:
                        self._revoke("反馈读取失败")
                if self.owner is None:
                    continue
                now = time.monotonic()
                if (not self.bench and now >= self.expiry) or now - self.pages.get(self.owner, 0) > HEARTBEAT:
                    self._revoke("会话或人工授权到期")
                elif self.op is not None and now >= self.op_deadline:
                    self._revoke("单步超时，停止待确认")
                elif self.bench and now < self.bench_health_at:
                    continue
                else:
                    if self.bench:
                        self.bench_health_at = now + 0.1
                    try:
                        if not self._health()["ready"]:
                            self._revoke("反馈失效")
                    except Exception:
                        self._revoke("反馈读取失败")

    def _health(self):
        s = self.provider.snapshot().copy()
        if self.manual:
            s.pop("stamp_diagnostics", None)
        age = s.get("age_ms")
        if s.get("mode") != "live":
            return empty("拒绝非实机数据")
        enabled_axes = sorted(MOTION.intersection(s.get("available", []))) if self.executor is not None else []
        if type(age) not in (int, float) or not 0 <= age <= 250:
            return empty(s.get("reason") or "反馈已过期") | {
                "cameras": s.get("cameras", {}),
                # A common feedback clock error can coexist with fresh camera frames.
                **({"camera_status": s["camera_status"]} if not self.manual and "camera_status" in s else {}),
                "blocked": s.get("blocked", {}),
                **({"stamp_diagnostics": s["stamp_diagnostics"]} if "stamp_diagnostics" in s else {}),
            }
        s["ready"] = bool(
            s.get("ready") is True
            and enabled_axes
            and not self.executor.fault
            and all(s["cameras"].get(v) is True for v in ("head", "wrist"))
        )
        if self.executor and self.executor.fault:
            s["reason"] = "停止或交还未确认，请现场核对"
        s["available"] = enabled_axes if s["ready"] else []
        return s

    def _state(self, token):
        s = self._health()
        now = time.monotonic()
        if self.owner and (not s["ready"] or now >= self.expiry or now - self.pages.get(self.owner, 0) > HEARTBEAT):
            self._revoke("授权或反馈失效")
        owned = bool(token and self.owner == token)
        other_page = bool(self.owner and token and self.owner != token)
        s["preview"] = not self.manual
        if self.owner and not owned:
            s.update(ready=False, available=[], reason="其他页面正在使用")
        if not self.manual and s["ready"]:
            s.update(ready=False, available=[], reason="本次启动仅允许只读")
        stop_status = None
        if self.executor is not None and self.executor.fault:
            stop_status = "unconfirmed"
        elif self.op is not None and self.op.is_set():
            stop_status = "pending"
        elif self.stop_receipt == (token, self.seq):
            stop_status = "confirmed"
        s.update(
            session=token,
            enabled=owned,
            stopped=not owned,
            stop_status=stop_status,
            other_page=other_page,
            recoverable=bool(self.bench and self.executor is not None and getattr(self.executor, "fault", False)),
            seq=self.seq,
            busy=self.op is not None,
            last=self.last,
            no_auth=self.bench,
            expires_ms=max(0, int((self.expiry - now) * 1000)) if owned else 0,
        )
        return s

    def snapshot(self, token=None):
        with self.lock:
            now = time.monotonic()
            if token is None:
                self.pages = {k: v for k, v in self.pages.items() if now - v <= 60 or k == self.owner}
                self.bench_waiting &= set(self.pages)
                if len(self.pages) >= 64:
                    raise ValueError("本机页面数已达上限")
                token = secrets.token_hex(16)
                if self.bench:
                    self.bench_waiting.add(token)
            elif token not in self.pages:
                raise ValueError("会话已失效，请刷新")
            elif token == self.owner and now - self.pages[token] > HEARTBEAT:
                self._revoke("会话心跳过期")
            self.pages[token] = now
            if (
                self.bench
                and self.owner is None
                and token in self.bench_waiting
                and not self.pending
                and self.op is None
                and self._health()["ready"]
            ):
                self.owner = token
                self.expiry = now + BENCH_LEASE
                self.seq += 1
                self.last = dict(action="enable", ok=True, message="bench 已自动进入控制（无需终端授权）")
                self.bench_waiting.discard(token)
            if self.pending == token:
                self.pending = None
                if now < self.pending_until and self._health()["ready"] and not self.owner and not self.op:
                    self.owner = token
                    self.expiry = now + LEASE
                    self.seq += 1
                    self.last = dict(action="enable", ok=True, message="已由终端限时授权")
            return self._state(token)

    def enable(self, prefix):
        with self.lock:
            if self.bench:
                raise ValueError("bench 模式免终端授权")
            if not self.manual or not re.fullmatch("[a-f0-9]{8}", prefix):
                raise ValueError("仅前台终端可限时授权")
            hits = [k for k in self.pages if k.startswith(prefix)]
            if len(hits) != 1 or time.monotonic() - self.pages[hits[0]] > 30.0:
                raise ValueError("页面不唯一或心跳已过期")
            if self.pending or self.owner or self.op:
                raise ValueError("已有授权或操作，不能续期或抢占")
            s = self._health()
            if not s["ready"]:
                raise ValueError(s["reason"] or "没有核验通过的轴")
            self.pending = hits[0]
            self.pending_until = time.monotonic() + 10.0

    def command(self, body, started=None, connected=lambda: True):
        token = body.get("session") if type(body) is dict else None
        with self.lock:

            def reject(code, why):
                return code, self._state(token) | {"error": why}

            if (
                type(body) is not dict
                or set(body) != {"session", "seq", "id", "action", "step"}
                or type(token) is not str
                or token not in self.pages
                or not valid_id(body["id"])
                or type(body["seq"]) is not int
                or not 0 <= body["seq"] < 2**53
                or type(body["step"]) is not str
                or body["step"] not in STEPS
                or type(body["action"]) is not str
                or (
                    body["action"] not in ACTIONS
                    and body["action"] not in LEGACY_TORSO
                    and body["action"] not in ("hand_reset", "clear_fault")
                )
            ):
                return 400, empty("无效请求") | {"error": "会话或请求格式无效", "session": None}
            a = body["action"]
            key = hashlib.sha256(body["id"].encode()).digest()
            if key in self.ids:
                return reject(409, "重复指令")
            if len(self.ids) >= 100000:
                self._revoke("请求过多，已锁定")
                return reject(409, "本次请求上限已到")
            self.ids.add(key)
            if a in ("stop", "disable"):
                if (self.owner or self.pending) and token != (self.owner or self.pending):
                    return reject(403, "不能操作其他页面")
                busy = self.op is not None
                self._revoke("本页已锁定")
                self.seq += 1
                self.last = dict(
                    action=a, ok=not busy, message="已锁定，停止回执待确认" if busy else "本页已锁定，无在途动作"
                )
                return 200, self._state(token)
            if a in LEGACY_TORSO:
                return reject(403, "腰膝仅提供只读反馈")
            if a == "clear_fault":
                if not self.bench or self.executor is None or not getattr(self.executor, "bench", False):
                    return reject(403, "仅 bench 模式可清除异常")
                if not getattr(self.executor, "fault", False):
                    return reject(409, "当前没有异常锁定")
                if self.op is not None or self.pending:
                    return reject(409, "指令过期或忙碌，不补发")
                if body["seq"] != self.seq or started is None or not 0 <= time.monotonic() - started <= 0.25:
                    return reject(409, "指令过期或忙碌，不补发")
                if not connected():
                    return reject(409, "连接已断开")
                try:
                    self.executor.clear_fault()
                except Exception as exc:
                    return reject(409, f"异常清除未通过：{exc}")
                self.seq += 1
                self.stop_receipt = None
                if self._health()["ready"] and not self.op and not self.pending:
                    self.owner = token
                    self.expiry = time.monotonic() + BENCH_LEASE
                    self.last = dict(action="clear_fault", ok=True, message="异常已清除并重新核验，已启用本页控制")
                else:
                    self.bench_waiting.add(token)
                    self.last = dict(action="clear_fault", ok=True, message="异常已清除，等待反馈复核")
                return 200, self._state(token)
            if self.bench and a == "enable":
                if self.pending or self.op:
                    return reject(409, "已有控制或操作")
                s = self._health()
                if not s["ready"]:
                    return reject(403, s.get("reason") or "控制器未就绪")
                if body["seq"] != self.seq or started is None or not 0 <= time.monotonic() - started <= 0.25:
                    return reject(409, "指令过期或忙碌，不补发")
                if not connected():
                    return reject(409, "连接已断开")
                takeover = bool(self.owner and self.owner != token)
                self.owner = token
                self.expiry = time.monotonic() + BENCH_LEASE
                self.bench_waiting.discard(token)
                self.seq += 1
                self.last = dict(
                    action="enable",
                    ok=True,
                    message="bench 已由本页接管控制（无需终端授权）" if takeover else "bench 已启用本页控制（无需终端授权）",
                )
                return 200, self._state(token)
            if a in ("enable", "reset"):
                return reject(403, "网页不可使能或复位实机")
            s = self._state(token)
            if not s["enabled"] or a not in s["available"]:
                return reject(403, s["reason"] or "本页未授权")
            if self.op or body["seq"] != self.seq or started is None or not 0 <= time.monotonic() - started <= 0.25:
                return reject(409, "指令过期或忙碌，不补发")
            if not connected():
                self._revoke("页面断线")
                return reject(409, "连接已断开")
            cancel = self.op = threading.Event()
            self.seq += 1
            self.op_deadline = time.monotonic() + (25.0 if getattr(self.executor, "bench", False) else 2.0)
        finished = threading.Event()

        def monitor():
            while not finished.wait(0.025):
                if not connected():
                    with self.lock:
                        if self.op is cancel:
                            self._revoke("页面断线")
                    return

        threading.Thread(target=monitor, daemon=True).start()
        error = None
        try:
            self.executor.execute(a, body["step"], cancel)
        except Exception as exc:
            error = "停止或交还未确认，需现场核对" if self.executor.fault else "动作未完成，已停在当前位置，可继续下一条"
            detail = str(exc)
            if exc.__cause__ is not None:
                detail += " <- " + type(exc.__cause__).__name__ + ": " + str(exc.__cause__)
            if getattr(self.executor, "bench", False):
                error += " · " + type(exc).__name__ + ": " + detail
            print("单步终止", type(exc).__name__, detail, flush=True)
        finally:
            finished.set()
        with self.lock:
            cancelled = cancel.is_set() and not self.executor.fault
            confirmed = cancelled and getattr(self.executor, "rest_ack", False) is True
            if cancelled:
                error = "已取消并确认停止交还" if confirmed else "动作已取消，本页已锁定"
            if error and (self.executor.fault or cancelled):
                self._revoke(error)
            if confirmed:
                self.stop_receipt = (token, self.seq)
            self.op = None
            self.last = dict(action=a, ok=not error, message=error or "已确认到位并交还")
            return reject(409, error) if error else (200, self._state(token))

    def server_close(self):
        if self.closed.is_set():
            return
        self.closed.set()
        with self.lock:
            self._revoke("服务退出")
        self.watch.join(1)
        end = time.monotonic() + 3
        while self.op and time.monotonic() < end:
            time.sleep(0.02)
        try:
            self.provider.close()
        finally:
            super().server_close()


class LiveHandler(Handler):
    server_version = "XW5800-Live"
    timeout = 0.5

    def fail(self, code, message):
        self.send_data(code, empty(message) | {"session": None, "error": message})

    def do_GET(self):
        if not self.allowed():
            return self.fail(403, "仅本机同源")
        url = urlsplit(self.path)
        if url.path == "/api/state":
            try:
                query = parse_qs(url.query, strict_parsing=True, max_num_fields=2)
                tokens = self.headers.get_all("X-Panel-Session", []) + query.get("session", [])
                if len(tokens) > 1 or set(query) - {"session"}:
                    raise ValueError
                state = self.server.snapshot(tokens[0] if tokens else None)
            except ValueError:
                return self.fail(409, "请刷新页面建立新会话")
            return self.send_data(200, state, session=True)
        if url.path in ("/api/frame/head", "/api/frame/wrist"):
            token = self.headers.get("X-Panel-Session")
            with self.server.lock:
                if token not in self.server.pages or time.monotonic() - self.server.pages[token] > HEARTBEAT:
                    return self.fail(403, "画面会话失效")
            frame = self.server.provider.latest_frame(url.path.split("/")[-1])
            if frame is None:
                return self.fail(503, "没有新鲜帧")
            jpg, age = frame
            if not (
                type(age) in (int, float)
                and 0 <= age <= 500
                and type(jpg) is bytes
                and jpg.startswith(bytes.fromhex("ffd8"))
                and jpg.endswith(bytes.fromhex("ffd9"))
            ):
                return self.fail(503, "画面已过期或无效")
            return self.send_data(200, jpg, "image/jpeg", frame_age_ms=age)
        if url.path == "/api/curves":
            if len(url.query) > 1024:
                return self.fail(400, "曲线参数过长")
            try:
                query = parse_qs(url.query, max_num_fields=4)
                if set(query) - {"series", "window"}:
                    raise ValueError("曲线参数无效")
                window = DEFAULT_WINDOW_S
                if "window" in query:
                    if len(query["window"]) != 1:
                        raise ValueError("曲线时间窗无效")
                    try:
                        window = float(query["window"][0])
                    except ValueError:
                        raise ValueError("曲线时间窗无效") from None
                    if not 1 <= window <= MAX_WINDOW_S:
                        raise ValueError("曲线时间窗无效")
                if "series" in query:
                    if len(query["series"]) != 1:
                        raise ValueError("曲线列表无效")
                    series = [sid for sid in query["series"][0].split(",") if sid]
                    if not 1 <= len(series) <= MAX_SERIES or len(set(series)) != len(series):
                        raise ValueError("曲线数量无效")
                    data = self.server.provider.curve_history(series, window)
                else:
                    data = {"window": DEFAULT_WINDOW_S, "catalog": self.server.provider.curve_catalog()}
            except ValueError as exc:
                return self.fail(400, str(exc))
            return self.send_data(200, data)
        if url.path.startswith("/api/"):
            return self.fail(404, "接口不存在")
        return super().do_GET()

    do_HEAD = do_GET

    def do_POST(self):
        if not self.allowed():
            return self.fail(403, "仅本机同源")
        if self.path != "/api/command":
            return self.fail(404, "接口不存在")
        lengths = self.headers.get_all("Content-Length", [])
        if self.headers.get_content_type() != "application/json" or len(self.headers.get_all("Content-Type", [])) != 1:
            return self.fail(415, "需要 JSON")
        if len(lengths) != 1 or not re.fullmatch("[0-9]{1,4}", lengths[0]) or not 1 <= int(lengths[0]) <= 1024:
            return self.fail(413, "长度错误")
        try:
            raw = self.rfile.read(int(lengths[0]))
            if len(raw) != int(lengths[0]):
                raise ValueError
            body = json.loads(raw.decode(), object_pairs_hook=unique_keys)
        except (TimeoutError, ValueError, RecursionError):
            return self.fail(400, "请求不完整")
        if not (isinstance(body, dict) and body.get("action") in ("stop", "disable")):
            if self.cookie not in self.headers.get("Cookie", "").split("; "):
                return self.fail(403, "页面令牌已过期")

        def connected():
            try:
                return not select.select([self.connection], [], [], 0)[0]
            except (OSError, ValueError):
                return False

        self.send_data(*self.server.command(body, self.received_at, connected))


def terminal(server):
    for line in sys.stdin:
        cmd = line.strip()
        if cmd == "lock":
            with server.lock:
                server._revoke("终端锁定")
        elif cmd.startswith("enable "):
            try:
                server.enable(cmd[7:])
                print("请在 10 秒内返回原页面，复核通过后限时 30 秒，不自动续期", flush=True)
            except ValueError as e:
                print(e, flush=True)
    with server.lock:
        server._revoke("终端断开")


def main():
    from live_start import connect, selfcheck, clean_environment

    parser = argparse.ArgumentParser(description="XW5800 本机面板，默认只读")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--check", action="store_true", help="只做离线依赖检查，不初始化 ROS")
    parser.add_argument("--allow-steps", action="store_true", help="允许终端检查单步条件，缺验证仍锁定")
    parser.add_argument(
        "--bench",
        action="store_true",
        help="跳过现场验收、姿态与左手时基要求，仅开放左臂；需 --allow-steps 和物理急停",
    )
    args = parser.parse_args()
    if args.check:
        selfcheck()
        return
    if args.bench and not args.allow_steps:
        parser.error("--bench 必须与 --allow-steps 同用")
    if args.allow_steps and not args.bench and not sys.stdin.isatty():
        parser.error("人工授权必须使用本机交互终端")
    if (
        args.allow_steps
        and not args.bench
        and any(name in os.environ for name in ("SSH_CLIENT", "SSH_TTY", "SSH_CONNECTION"))
    ):
        parser.error("仅限本机终端")
    clean_environment()
    provider = ReadOnlyBridge(preview=not args.allow_steps, bench=args.bench)
    with LiveHTTPServer(provider, args.port, manual=args.allow_steps) as server:
        connect(provider)
        if args.allow_steps and provider.node is not None:
            from live_station import Station

            server.executor = Station(provider, bench=args.bench)
            provider.control = server.executor
            server.executor.start()
            if args.bench:
                print(
                    "警告：bench 模式已跳过现场验收、姿态和左手时基检查，仅开放左臂；"
                    "保留关节限位、FK/IK 和停止保护，物理急停由现场负责。",
                    flush=True,
                )
                print("bench 模式无需终端授权：打开页面即可直接控制；窗口失焦或页面关闭会自动停用。", flush=True)
            else:
                print("本机终端输入 enable 加空格及页面 8 位会话前缀，lock 立即锁定。", flush=True)
                threading.Thread(target=terminal, args=(server,), daemon=True).start()
        print(
            f"XW5800 live · {'bench 免授权' if args.bench else '初始锁定'} http://127.0.0.1:{server.server_port}/",
            flush=True,
        )
        try:
            server.serve_forever(0.1)
        except KeyboardInterrupt:
            pass
