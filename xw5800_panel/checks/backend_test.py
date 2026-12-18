"""Offline contract checks. One ephemeral loopback listener, always closed."""

import concurrent.futures
import dataclasses
from http.client import HTTPConnection
import json
from math import cos, radians, sin, sqrt
from pathlib import Path
import socket
import sys
import threading
import time
import unittest
from unittest.mock import patch
from uuid import uuid4

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import panel
import panel_server
import step_geometry as geo


def packet(action, seq, step="normal"):
    return dict(id=uuid4().hex, seq=seq, action=action, step=step)


class API(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.server = panel_server.PanelServer(0)
        cls.port = cls.server.server_port
        cls.thread = threading.Thread(target=cls.server.serve_forever)
        cls.thread.start()
        cls.origin = f"http://127.0.0.1:{cls.port}"
        print("Test endpoint", cls.origin, flush=True)

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.server.server_close()
        cls.thread.join(timeout=3)
        with socket.socket() as probe:
            if cls.thread.is_alive() or probe.connect_ex(("127.0.0.1", cls.port)) == 0:
                raise AssertionError("Test listener remains active")
        print("Listener closed", flush=True)

    def setUp(self):
        self.server.simulation = panel.Simulation()

    def request(self, path="/api/state", data=None, method=None, headers=None):
        conn = HTTPConnection("127.0.0.1", self.port, timeout=3)
        try:
            h = {"Origin": self.origin, "Content-Type": "application/json"}
            h.update(headers or {})
            payload = json.dumps(data) if isinstance(data, (dict, list)) else data
            conn.request(method or ("POST" if data is not None else "GET"), path, payload, h)
            response = conn.getresponse()
            raw = response.read()
            return (
                response.status,
                json.loads(raw) if response.getheader("Content-Type").startswith("application/json") else raw,
                dict(response.getheaders()),
            )
        finally:
            conn.close()

    def send(self, p, headers=None):
        return self.request("/api/command", p, headers=headers)[:2]

    def test_state(self):
        code, state, _ = self.request()
        self.assertEqual(code, 200)
        self.assertEqual(
            state,
            dict(
                mode="simulation",
                enabled=True,
                stopped=False,
                busy=False,
                seq=0,
                arm=[0] * 6,
                hand=[0] * 4,
                torso=[0] * 2,
                last=None,
            ),
        )

    def test_directions_and_steps(self):
        seq = 0
        for step, values in [
            ("fine", (5, 1, 2)),
            ("normal", (10, 2, 5)),
            ("coarse", (30, 5, 10)),
            ("fast", (50, 10, 20)),
        ]:
            for group, axes in [
                ("arm", ["x", "y", "z", "roll", "pitch", "yaw"]),
                ("hand", ["thumb", "tip", "base", "middle"]),
            ]:
                for i, axis in enumerate(axes):
                    value = values[2 if group == "hand" else 0 if group == "arm" and i < 3 else 1]
                    for sign in ("+", "-"):
                        code, s = self.send(packet(axis + sign, seq, step))
                        seq += 1
                        self.assertEqual(
                            (code, s["seq"], s["last"]["action"], s["last"]["ok"]), (200, seq, axis + sign, True)
                        )
                        target = [0] * len(axes)
                        target[i] = value if sign == "+" else 0
                        self.assertEqual(s[group], target)
                        for other in {"arm", "hand", "torso"} - {group}:
                            self.assertFalse(any(s[other]))
            for sign in ("+", "-"):
                code, s = self.send(packet("grip" + sign, seq, step))
                seq += 1
                self.assertEqual(s["hand"], [values[2] if sign == "+" else 0] * 4)
        self.assertEqual(seq, 88)

    def test_torso_commands_rejected(self):
        before = self.request()[1]
        for action in ("waist+", "waist-", "knee+", "knee-"):
            self.assertEqual(self.send(packet(action, 0))[0], 400)
        self.assertEqual(self.request()[1], before)

    def test_arm_bounds(self):
        for axis, limit in [
            ("x", 150),
            ("y", 150),
            ("z", 150),
            ("roll", 60),
            ("pitch", 60),
            ("yaw", 90),
        ]:
            for sign in ("+", "-"):
                sim = panel.Simulation()
                count = limit // (30 if axis in ("x", "y", "z") else 5)
                for seq in range(count):
                    self.assertEqual(sim.command(packet(axis + sign, seq, "coarse"), time.monotonic())[0], 200)
                before = sim.snapshot()
                code, error = sim.command(packet(axis + sign, count, "fine"), time.monotonic())
                self.assertEqual(code, 422)
                self.assertIn("边界", error["error"])
                self.assertEqual(sim.snapshot(), before)

    def test_hand_saturation(self):
        self.assertEqual(self.send(packet("thumb-", 0))[0], 422)
        self.send(packet("tip+", 0, "fine"))
        for seq in range(1, 11):
            code, s = self.send(packet("grip+", seq, "coarse"))
            self.assertEqual(code, 200)
        self.assertEqual(s["hand"], [100] * 4)
        self.assertIn("限幅", s["last"]["message"])
        self.assertEqual(self.send(packet("grip+", 11))[0], 422)
        self.assertEqual(self.send(packet("base-", 11))[1]["hand"], [100, 100, 95, 100])

    def test_latch_and_reset(self):
        self.send(packet("x+", 0))
        code, s = self.send(packet("stop", 0))
        self.assertEqual((code, s["seq"], s["enabled"], s["stopped"], s["arm"][0]), (200, 2, False, True, 10))
        self.assertEqual(self.send(packet("grip+", 2))[0], 409)
        s = self.send(packet("reset", 2))[1]
        self.assertEqual((s["arm"], s["stopped"], s["enabled"]), ([0] * 6, True, False))
        self.assertTrue(self.send(packet("disable", 3))[1]["stopped"])
        self.assertTrue(self.send(packet("enable", 4))[1]["enabled"])
        self.assertFalse(self.send(packet("disable", 5))[1]["enabled"])
        self.assertEqual(self.send(packet("z+", 6))[0], 409)
        self.assertEqual(self.send(packet("enable", 6))[1]["seq"], 7)

    def test_invalid(self):
        p = packet("x+", 0)
        for data in [
            None,
            [],
            {},
            {"action": "x+"},
            p | {"seq": True},
            p | {"seq": -1},
            p | {"step": []},
            p | {"step": "huge"},
            p | {"action": "__import__"},
            p | {"action": "right+"},
            p | {"action": "wheel+"},
            p | {"action": {}},
            p | {"id": ""},
            p | {"id": "x" * 129},
            p | {"xyz": [0, 0, 0]},
            p | {"path": "/tmp"},
            p | {"step": 0},
            '{"id":"x","id":"y","seq":0,"step":"fine","action":"x+"}',
            b"\xff",
            b"[",
            b"0" * 1400,
        ]:
            code, state = self.send(data if data is not None else "null")
            self.assertGreaterEqual(code, 400)
            self.assertEqual(state["seq"], 0)
            self.assertTrue(state["error"])
        self.assertEqual(self.send(p, {"Content-Type": "text/plain"})[0], 415)
        self.assertEqual(self.send(p, {"Origin": "null"})[0], 403)
        self.assertEqual(self.request("/api/command", p, method="PUT")[0], 501)

    def test_origin_and_host(self):
        for h in [
            {"Host": "remote.invalid"},
            {"Origin": "https://example.invalid"},
            {"Origin": "http://127.0.0.1:1"},
            {"Sec-Fetch-Site": "cross-site"},
            {"Sec-Fetch-Site": "same-site"},
            {"Origin": ""},
        ]:
            self.assertEqual(self.send(packet("x+", 0), h)[0], 403)
        browser = {"Sec-Fetch-Site": "same-origin"}
        h = self.request(headers=browser)[2]
        self.assertEqual(self.send(packet("x+", 0), browser)[0], 409)
        self.assertEqual(self.send(packet("x+", 0), browser | {"Cookie": h["Set-Cookie"].split(";")[0]})[0], 200)
        self.assertEqual(self.send(packet("stop", 0), browser)[0], 200)

    def test_restarted_session(self):
        browser = {"Sec-Fetch-Site": "same-origin"}
        cookie = self.request(headers=browser)[2]["Set-Cookie"]
        self.assertIn("Max-Age=12", cookie)
        self.assertIn("HttpOnly", cookie)
        stale = browser | {"Cookie": cookie.split(";")[0]}
        self.server.session = uuid4().hex
        self.assertEqual(self.send(packet("x+", 0), stale)[0], 409)
        self.assertEqual(self.send(packet("stop", 0), stale)[1]["stopped"], True)
        self.assertEqual(self.send(packet("enable", 1), stale)[0], 409)
        self.assertEqual(self.request()[1]["arm"], [0] * 6)

    def test_log_and_action_coverage(self):
        sim = panel.Simulation()
        for seq in range(520):
            code, r = sim.command(packet("x+" if seq % 2 == 0 else "x-", seq), time.monotonic())
            self.assertEqual(code, 200)
        events = sim.history()["events"]
        self.assertEqual((len(events), events[0]["seq"], events[-1]["seq"]), (512, 9, 520))
        self.assertEqual(len(panel.ACTIONS), 26)
        self.assertNotIn("step_geometry", vars(panel_server))
        self.assertNotIn("step_geometry", vars(panel))

    def test_reserved_and_forbidden_paths(self):
        for path in ("/api/state", "/api/events"):
            self.assertEqual(self.request(path, headers={"Origin": "http://wrong.invalid"})[0], 403)
        self.assertEqual(self.send(packet("roll+", 0), {"Sec-Fetch-Site": "cross-site"})[0], 403)
        for path in ("/api/command?device=real", "/api/real", "/api/reset", "/api/run"):
            self.assertEqual(self.request(path, packet("x+", 0))[0], 404)
        self.assertEqual(self.request()[1]["seq"], 0)

    def test_static(self):
        for path in [
            "/serve",
            "/panel.py",
            "/step_geometry.py",
            "/web/app.js",
            "/../serve",
            "/%2e%2e/serve",
            "/api/command",
            "/.env",
            "/api/events/path",
        ]:
            self.assertEqual(self.request(path)[0], 404)
        if (panel_server.WEB / "index.html").is_file():
            code, body, h = self.request("/")
            self.assertEqual(code, 200)
            self.assertIn(b"XW5800", body)
            self.assertIn("frame-ancestors 'none'", h["Content-Security-Policy"])
            self.assertNotIn("Access-Control-Allow-Origin", h)

    def test_events(self):
        p = packet("roll+", 0)
        self.send(p)
        self.send(p)
        self.send(packet("x-", 1))
        code, history, _ = self.request("/api/events")
        self.assertEqual(code, 200)
        self.assertEqual([e["ok"] for e in history["events"]], [True, False, True])
        self.assertEqual(history["events"][0]["arm"], [0, 0, 0, 2, 0, 0])
        self.assertNotIn(p["id"], json.dumps(history))
        self.assertEqual(history["seq"], 2)

    def test_concurrency(self):
        with concurrent.futures.ThreadPoolExecutor(max_workers=12) as pool:
            responses = list(pool.map(self.send, [packet("x+", 0) for _ in range(12)]))
        self.assertEqual(sum(code == 200 for code, _ in responses), 1)
        self.assertEqual(self.request()[1]["arm"][0], 10)
        p = packet("x+", 1)
        self.assertEqual(self.send(p)[0], 200)
        self.assertEqual(self.send(p | {"seq": 2})[0], 409)
        self.assertEqual(self.send(packet("x-", 0))[0], 409)
        self.assertEqual(self.send(packet("x-", 99))[0], 409)

    def test_stop_preempts_uncommitted_action(self):
        entered = threading.Event()
        unlock = threading.Event()
        original = panel.move

        def slow(*args):
            entered.set()
            self.assertTrue(unlock.wait(2))
            return original(*args)

        with patch.object(panel, "move", slow), concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
            one = pool.submit(self.send, packet("x+", 0))
            self.assertTrue(entered.wait(1))
            self.assertEqual(self.send(packet("z+", 0))[0], 409)
            two = pool.submit(self.send, packet("stop", 0))
            self.assertTrue(self.server.simulation.stopping.wait(1))
            unlock.set()
            self.assertEqual(one.result()[0], 409)
            self.assertEqual(two.result()[0], 200)
        state = self.request()[1]
        self.assertTrue(state["stopped"])
        self.assertEqual(state["seq"], 1)
        self.assertEqual(state["arm"], [0] * 6)

    def test_expiry_and_truncation(self):
        self.assertEqual(self.server.simulation.command(packet("x+", 0), time.monotonic() - 3)[0], 409)
        with socket.create_connection(("127.0.0.1", self.port)) as s:
            p = json.dumps(packet("x+", 0))
            s.sendall(
                f"POST /api/command HTTP/1.1\r\nHost: 127.0.0.1:{self.port}\r\nOrigin: {self.origin}\r\nContent-Type: application/json\r\nContent-Length: {len(p)+5}\r\n\r\n{p}".encode()
            )
            s.shutdown(socket.SHUT_WR)
            self.assertIn(b"400", s.recv(4096))
        self.assertEqual(self.request()[1]["seq"], 0)

    def test_no_model_ports(self):
        for port in (8000, 8001, 18311, 18312):
            with self.assertRaises(ValueError):
                panel_server.PanelServer(port)


class FakeAdapter:
    """No transport. Test independent conversion against explicit synthetic calibration."""

    def __init__(self):
        self.guard = geo.Guard(1.0, 7, 7, True, False, True)
        self.settings = dict(guard=self.guard, now_s=1.1)
        self.arm = dict(
            frame=geo.BASE_FRAME,
            base_q_panel=(0, 0, 0, 1),
            pose_m_xyzw=(0.25, 0, 0.1, 0, 0, 0, 1),
            joints_rad=(0, 0.5, 0, 0, 0, 0, 0),
            rpy_deg=(0, 0, 0),
        )
        self.hand = dict(
            names=geo.G3,
            measured_rad=(1.1, 0.3, 0.3, 0.3),
            opened_rad=(1.2, 0.1, 0.1, 0.1),
            closed_rad=(0.6, 1.1, 1.1, 1.1),
            homed=True,
        )

    def preview(self, axis, **override):
        group = axis[:-1]
        function, data = (geo.pose_target, self.arm) if group in panel.ARM else (geo.hand_target, self.hand)
        return function(axis, "normal", **(self.settings | data | override))


class Conversion(unittest.TestCase):
    def setUp(self):
        self.fake = FakeAdapter()

    def test_arm(self):
        for i, axis in enumerate(panel.ARM):
            for sign, n in (("+", 1), ("-", -1)):
                out = self.fake.preview(axis + sign)
                if i < 3:
                    self.assertAlmostEqual(out[i], self.fake.arm["pose_m_xyzw"][i] + 0.01 * n)
                else:
                    self.assertAlmostEqual(out[i], sin(radians(1.0)) * n)
                    self.assertAlmostEqual(out[6], cos(radians(1.0)))
        out = self.fake.preview("x+", base_q_panel=(0, 0, sqrt(0.5), sqrt(0.5)))
        self.assertAlmostEqual(out[1], 0.01)
        # Positive roll after yaw of +90 degrees rotates about panel y.
        out = self.fake.preview("roll+", rpy_deg=(0, 0, 90))
        self.assertAlmostEqual(out[4], sin(radians(1.0)))

    def test_hand_order(self):
        for axis, index in zip(panel.HAND, range(4), strict=True):
            result = self.fake.preview(axis + "+")
            self.assertAlmostEqual(result[index], 1.07 if index == 0 else 0.35)
            self.assertEqual(sum(a != b for a, b in zip(result, self.fake.hand["measured_rad"], strict=True)), 1)
        self.assertEqual(self.fake.preview("grip-")[1:], (0.25, 0.25, 0.25))

    def test_rejections(self):
        f = self.fake
        for axis, kw in [
            ("x+", dict(frame="unknown")),
            ("y-", dict(joints_rad=(0,) * 7)),
            ("roll+", dict(base_q_panel=(0, 0, 0, 0))),
            ("tip+", dict(names=geo.G3[::-1])),
            ("thumb+", dict(homed=False)),
            ("thumb-", dict(opened_rad=f.hand["closed_rad"])),
            ("tip+", dict(closed_rad=(0.6, 1.5508, 1.1, 1.1))),
            ("x+", dict(now_s=1.4)),
            ("z+", dict(now_s=float("nan"))),
        ]:
            with self.subTest(axis=axis, kw=kw), self.assertRaises(ValueError):
                f.preview(axis, **kw)
        for override in [dict(stopped=True), dict(exclusive=False), dict(generation=8), dict(interlocks_ok=False)]:
            with self.assertRaises(ValueError):
                f.preview("x+", guard=dataclasses.replace(f.guard, **override))


if __name__ == "__main__":
    unittest.main(verbosity=2)
