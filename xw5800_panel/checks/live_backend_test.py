"""Hardware-free tests; ROS import and external sockets forbidden."""

# Install the audit hook before even importing the implementation under test.
# ruff: noqa: E402
from __future__ import annotations

from http.client import HTTPConnection
import json
import math
from pathlib import Path
import socket
import struct
import sys
import threading
import time
import unittest
from unittest.mock import patch
from uuid import uuid4

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.append("/usr/lib/python3/dist-packages")


def deny(event, args):
    if event == "import" and args[0].split(".")[0] in ("rclpy", "cora", "discover"):
        raise RuntimeError("device import forbidden")
    if event in ("socket.bind", "socket.connect") and args[1][0] != "127.0.0.1":
        raise RuntimeError("external network forbidden")
    if event == "subprocess.Popen":
        raise RuntimeError("external program forbidden")


sys.addaudithook(deny)
from live_backend import ARM_NAMES, ReadOnlyBridge, _relative, check_status, empty
from live_curves import CurveStore, MAX_WINDOW_S, parse_tactile_pressure
from live_step import Planner, ScopedStep, Unconfirmed
from live_server import LiveHTTPServer
from step_geometry import G3
from types import SimpleNamespace as NS
from camera_live import CameraFeed
import numpy as np

STATUS = "generation=0 owner=none readiness=ready stop_state=held hands=left:ok hand_homing=left:homed"


def feedback():
    return {"current": None}, dict(success=True, value=STATUS)


class Fake:
    def __init__(self):
        self.planner = Planner((0.0, 0.0, 0.0, 1.0), ((1.2, 0.15, 0.12, 0.2), (0.6, 1.1, 1.0, 1.1)))
        self.q = np.array([-0.3, 0.75, 0.25, -0.65, 0.12, 0.14, 0.55])
        self.h = np.array([1.1, 0.3, 0.3, 0.4])
        self.frames = 0
        self.calls = []
        self.owner = "none"
        self.gen = "0"
        self.observed = True
        self.foreign = False
        self.gate = True
        self.safe = True
        self.fault = False
        self.executor = ScopedStep(self, self.planner)

    def preflight(self):
        return feedback()

    def controller(self):
        return dict(owner=self.owner, generation=self.gen, stamp=time.monotonic(), frames=self.frames, rejected=0)

    def control(self, action, value):
        self.calls.append(action)
        if action == "acquire":
            self.owner = json.loads(value)["owner"]
            self.gen = "123"
            return self.gen
        assert action == "stop" and value == self.gen
        self.owner, self.gen = "none", "0"
        return "braking" if self.observed else "refused"

    def control_fields(self):
        return dict(owner="unrelated" if self.foreign else self.owner, generation=self.gen, stop_state="held")

    def send(self, generation, q, h):
        assert self.gen == generation and not self.foreign and np.max(abs(self.q - q)) <= 0.0061
        self.frames += 1
        self.q = q.copy()
        if h is not None:
            self.h = h.copy()

    def feedback(self):
        t = self.planner.jb.fk(self.q)
        return dict(
            names=ARM_NAMES,
            hand_names=G3,
            stamp=time.monotonic(),
            q=self.q.copy(),
            hand=self.h.copy(),
            frame="left_base_link",
            bounds=[(-3.5, 3.5)] * 7,
            pose=np.r_[t[:3, 3], self.planner.pm.R_to_quat(t[:3, :3])],
        )

    def path_safe(self, *args):
        return self.safe

    def exclusive(self):
        return self.gate

    def snapshot(self):
        return empty("离线替身") | dict(
            ready=self.gate,
            age_ms=5,
            arm=[1] * 6,
            available=["x+", "grip+", "waist+", "knee-"],
            cameras=dict(head=True, wrist=True, external=False),
        )

    def close(self):
        pass

    def latest_frame(self, view):
        return (bytes.fromhex("ffd800ffd9"), 20.0) if view == "head" else None


def packet(state, action="x+"):
    return dict(id=uuid4().hex, session=state["session"], seq=state["seq"], action=action, step="normal")


class Checks(unittest.TestCase):
    def setUp(self):
        self.f = Fake()

    def server(self, manual=True):
        s = LiveHTTPServer(self.f, 0, executor=self.f.executor, manual=manual)
        self.addCleanup(s.server_close)
        return s

    def armed(self):
        s = self.server()
        key = s.snapshot()["session"]
        s.enable(key[:8])
        return s, s.snapshot(key)

    def test_simulation_torso_axes_never_reach_live_executor(self):
        s, state = self.armed()
        for action in ("waist+", "knee-"):
            self.assertNotIn(action, state["available"])
            self.assertEqual(s.command(packet(state, action), time.monotonic())[0], 403)
        self.assertFalse(self.f.calls)

    def test_orientation(self):
        q = math.sqrt(0.5)
        actual = _relative([0.01, 0, 0, 0, 0, q, q], [0, 0, 0, 0, 0, q, q])
        self.assertAlmostEqual(actual[0], 10)
        self.assertAlmostEqual(actual[1], 0)
        with self.assertRaises(ValueError):
            _relative([0] * 7, [0] * 7)

    def test_actual_feedback_names_and_stamps(self):
        b = ReadOnlyBridge()
        wall = time.time_ns() - 5_000_000
        header = NS(stamp=NS(sec=wall // 10**9, nanosec=wall % 10**9), frame_id="left_base_link")
        info = dict(received_timestamp=wall + 1000)
        for k, n, v in [
            ("arm", ARM_NAMES, self.f.q),
            ("hand", G3, self.f.h),
            ("torso", ("leg_link_joint", "waist_link_joint"), (-0.2, -0.3)),
        ]:
            b.receive(k, NS(header=header, name=n, position=v), info)
        b.receive(
            "pose",
            NS(header=header, pose=NS(position=NS(x=0.3, y=0.1, z=0.2), orientation=NS(x=0, y=0, z=0, w=1))),
            info,
        )
        a = b.snapshot()
        self.assertEqual(a["arm"], [0] * 6)
        self.assertEqual(a["hand_rad"], list(self.f.h))
        self.assertAlmostEqual(a["torso"][0], math.degrees(-0.3))
        self.assertFalse(a["ready"])
        self.assertIsNone(a["hand"])
        b.receive("hand", NS(header=header, name=G3[::-1], position=self.f.h), info)
        self.assertIsNone(b.snapshot()["hand_rad"])
        with patch("live_backend.time.monotonic", return_value=time.monotonic() + 1):
            self.assertIsNone(b.snapshot()["arm"])

    def test_base_link_is_preview_only(self):
        wall = time.time_ns() - 5_000_000
        header = NS(stamp=NS(sec=wall // 10**9, nanosec=wall % 10**9), frame_id="base_link")
        info = dict(received_timestamp=wall + 1000)
        pose = NS(position=NS(x=0.3, y=0.1, z=0.2), orientation=NS(x=0, y=0, z=0, w=1))
        for preview in (True, False):
            b = ReadOnlyBridge("", preview=preview)
            b.receive("arm", NS(header=header, name=ARM_NAMES, position=self.f.q), info)
            b.receive("pose", NS(header=header, pose=pose), info)
            state = b.snapshot()
            self.assertFalse(state["ready"])
            self.assertIn("左手", state["reason"])
            if preview:
                self.assertEqual(state["arm"], [0] * 6)
                self.assertEqual(state["frame"], "base_link")
            else:
                self.assertNotIn("pose", b.samples)
                self.assertIsNone(state["arm"])
                self.assertIn("末端", state["reason"])
                self.assertIn("base_link", state["reason"])

    def test_arm_clock_uses_recent_least_delayed_sample(self):
        b = ReadOnlyBridge()
        with self.assertRaises(ValueError):
            b.arm_clock_ns()
        wall = 1_800_000_000_000_000_000
        for elapsed, lag in ((0, 2), (50, 12), (260, 15)):
            now = wall + elapsed * 10**6
            sec, ns = divmod(now - lag * 10**6, 10**9)
            msg = NS(header=NS(stamp=NS(sec=sec, nanosec=ns), frame_id=""), name=ARM_NAMES, position=self.f.q)
            with (
                patch("live_backend.time.time_ns", return_value=now),
                patch("live_backend.time.monotonic_ns", return_value=(1000 + elapsed) * 10**6),
            ):
                b.receive("arm", msg, dict(received_timestamp=now))
                self.assertEqual(b.arm_clock_ns(), now - (2 if elapsed < 250 else 12) * 10**6)
        with patch("live_backend.time.monotonic_ns", return_value=1_600_000_000), self.assertRaises(ValueError):
            b.arm_clock_ns()

    def test_status_reject(self):
        check_status(*feedback())
        for bad in (
            "estop=1",
            "fault=1",
            "hardware=activating",
            "hand_home=left:failed",
            "hand_homing_required=left",
            "owner=other",
        ):
            with self.assertRaises(ValueError):
                check_status(feedback()[0], dict(success=True, value=STATUS + " " + bad))
        with self.assertRaises(ValueError):
            check_status({"current": {"state": "in_progress"}}, feedback()[1])

    def test_ik_and_limits(self):
        start = self.f.feedback()
        for axis in ("x", "y", "z", "roll", "pitch", "yaw"):
            for sign in ("+", "-"):
                q, g, _, _, target = self.f.planner.plan(start, axis + sign, "fine")
                expected = np.zeros(6)
                expected[("x", "y", "z", "roll", "pitch", "yaw").index(axis)] = 1 if sign == "+" else -1
                actual = _relative(target.tolist(), start["pose"].tolist())
                expected *= 5 if axis in ("x", "y", "z") else 1
                self.assertTrue(np.allclose(actual, expected, rtol=0, atol=1e-9))
                self.assertGreater(max(abs(q - g)), 0)
        with self.assertRaises(ValueError):
            self.f.planner.plan(start | {"bounds": [(1, 2)] * 7}, "x+", "normal")
        for action in ("waist+", "knee-", "reset", "enable"):
            with self.assertRaises(ValueError):
                self.f.planner.plan(start, action, "fine")
        with patch.object(self.f.planner.wrist, "d", return_value=0.0):
            with self.assertRaises(ValueError):
                self.f.planner.plan(start, "x+", "fine")

    def test_hand_order(self):
        for i, a in enumerate(("thumb+", "tip+", "base+", "middle+")):
            h = self.f.planner.plan(self.f.feedback(), a, "normal")[3]
            self.assertEqual(np.flatnonzero(h != self.f.h).tolist(), [i])
        with self.assertRaises(ValueError):
            Planner((0, 0, 0, 1)).plan(self.f.feedback(), "grip+", "fine")

    def test_exclusive_and_collision(self):
        self.f.safe = False
        with self.assertRaises(ValueError):
            self.f.executor.execute("x+", "normal", threading.Event())
        self.f.safe = True
        self.f.gate = False
        with self.assertRaises(ValueError):
            self.f.executor.execute("x+", "normal", threading.Event())
        self.assertFalse(self.f.calls)

    def test_generation_stop(self):
        self.f.foreign = True
        with self.assertRaises(Unconfirmed):
            self.f.executor.execute("x+", "normal", threading.Event())
        self.assertEqual(self.f.calls, ["acquire"])
        self.assertTrue(self.f.executor.fault)

    def test_bad_receipt(self):
        self.f.observed = False
        with self.assertRaises(Unconfirmed):
            self.f.executor.execute("grip+", "normal", threading.Event())
        self.assertEqual(self.f.calls, ["acquire", "stop"])

    def test_one_step(self):
        s, state = self.armed()
        p = packet(state)
        code, answer = s.command(p, time.monotonic())
        self.assertEqual(code, 200, answer)
        self.assertEqual(self.f.calls, ["acquire", "stop"])
        self.assertGreater(self.f.frames, 2)
        self.assertEqual(s.command(p, time.monotonic())[0], 409)
        self.assertEqual(s.command(packet(state), time.monotonic())[0], 409)

    def test_lease(self):
        s, state = self.armed()
        self.assertEqual(s.command(packet(state), time.monotonic() - 1)[0], 409)
        s.expiry = time.monotonic() - 1
        self.assertFalse(s.snapshot(state["session"])["enabled"])
        with self.assertRaises(ValueError):
            s.enable("0000")
        self.assertFalse(self.f.calls)

    def test_missing_heartbeat(self):
        s, state = self.armed()
        s.pages[state["session"]] -= 2
        self.assertFalse(s.snapshot(state["session"])["enabled"])
        self.assertFalse(self.f.calls)

    def test_stop_before_commit(self):
        s, state = self.armed()
        results = []
        sent = threading.Event()
        old = self.f.send

        def send(*args):
            old(*args)
            sent.set()

        self.f.send = send
        thread = threading.Thread(target=lambda: results.append(s.command(packet(state), time.monotonic())))
        thread.start()
        self.assertTrue(sent.wait(1))
        self.assertEqual(s.command(packet(state), time.monotonic())[0], 409)
        self.assertEqual(s.command(packet(state, "stop"))[0], 200)
        thread.join(2)
        self.assertEqual(results[0][0], 409)
        self.assertEqual(self.f.calls, ["acquire", "stop"])
        self.assertFalse(s.snapshot(state["session"])["enabled"])

    def test_foreign_session(self):
        s, state = self.armed()
        other = s.snapshot()
        self.assertEqual(s.command(packet(other, "stop"))[0], 403)
        self.assertTrue(s.snapshot(state["session"])["enabled"])
        self.assertFalse(other["enabled"])
        self.assertFalse(self.f.calls)

    def test_wire_and_no_global_stop(self):
        from live_control import ControlPort
        import concurrent.futures

        calls = []

        def call(req):
            calls.append(json.loads(req.arguments_json))
            result = concurrent.futures.Future()
            result.set_result(
                NS(
                    status_code=200,
                    result_json=json.dumps(
                        dict(success=True, value="42" if calls[-1]["action"] == "acquire" else "braking")
                    ),
                )
            )
            return result

        bridge = NS(
            clients={"/control/manager": NS(service_is_ready=lambda: True, call_async=call)},
            node=NS(count_services=lambda _: 1),
            request_type=NS,
        )
        port = ControlPort(bridge, lambda: True, lambda *_: True)
        for value in ("", "0", "-1"):
            with self.assertRaises(ValueError):
                port.control("stop", value)
        self.assertFalse(calls)
        with self.assertRaises(ValueError):
            port.control("stop", "42")
        sent = []
        port.arm = port.hand = NS(publish=sent.append, get_subscription_count=lambda: 1)
        port.types = (lambda: NS(header=NS(stamp=NS())), NS, NS)
        with self.assertRaises(ValueError):
            port.send("42", self.f.q, self.f.h)
        owner = "model:panel-12345678901234567890"
        self.assertEqual(
            port.control("acquire", json.dumps(dict(owner=owner, command_timeout_ms=500, interpolation="bspline"))),
            "42",
        )
        port.send("42", self.f.q, self.f.h)
        with patch.object(port, "control_fields", return_value=dict(owner=owner, generation="42")):
            with self.assertRaises(ValueError):
                port.control("stop", "43")
            self.assertEqual(port.control("stop", "42"), "braking")
            with self.assertRaises(ValueError):
                port.control("stop", "42")
        self.assertEqual(calls[1:], [dict(action="stop", value="42")])
        self.assertEqual(sent[0].name, list(ARM_NAMES))
        self.assertEqual(sent[0].header.frame_id, "gen:42")
        self.assertIs(sent[0].header, sent[1].header)
        self.assertEqual(sent[1].joint_names, list(G3))
        self.assertEqual(sent[1].points[0].positions, self.f.h.tolist())

    def test_lost_link(self):
        s, state = self.armed()
        self.assertEqual(s.command(packet(state), time.monotonic(), lambda: False)[0], 409)
        self.assertFalse(self.f.calls)
        self.assertFalse(s.snapshot(state["session"])["enabled"])

    def test_feedback_dropout(self):
        s, state = self.armed()
        self.f.gate = False
        time.sleep(0.08)
        self.assertIsNone(s.owner)
        self.assertFalse(self.f.calls)

    def test_stale_before_acquire(self):
        stale = self.f.feedback() | dict(stamp=time.monotonic() - 0.4)
        self.f.feedback = lambda: stale
        with self.assertRaises(ValueError):
            self.f.executor.execute("x+", "fine", threading.Event())
        self.assertFalse(self.f.calls)

    def test_no_progress_timeout(self):
        original = self.f.controller
        self.f.controller = lambda: original() | dict(frames=0)
        start = time.monotonic()
        with self.assertRaisesRegex(ValueError, "接纳回执"):
            self.f.executor.execute("x+", "fine", threading.Event())
        self.assertLess(time.monotonic() - start, 1.0)
        self.assertEqual(self.f.calls, ["acquire", "stop"])

    def test_camera_and_locked_production(self):
        b = ReadOnlyBridge()
        b.camera = CameraFeed()
        b.camera._latest["head"] = (bytes.fromhex("ffd800ffd9"), time.monotonic_ns())
        with LiveHTTPServer(b, 0, manual=True) as server:
            s = server.snapshot()
            self.assertTrue(s["cameras"]["head"])
            self.assertFalse(s["ready"])
            self.assertIsNone(s["arm"])
            self.assertEqual(s["available"], [])
            with self.assertRaises(ValueError):
                server.enable(s["session"][:8])
            self.assertEqual(server.command(packet(s), time.monotonic())[0], 403)
            with patch("camera_live.time.monotonic_ns", return_value=time.monotonic_ns() + 600_000_000):
                self.assertFalse(server.snapshot(s["session"])["cameras"]["head"])

    def test_reject_routed_connection(self):
        from live_start import connect

        b = ReadOnlyBridge()
        with patch("live_start.subprocess.run", return_value=NS(stdout='[{"gateway":"192.0.2.1","dev":"wlp132s0f0"}]')):
            connect(b)
        self.assertIn("直达", b.reason)
        self.assertIsNone(b.node)

    def test_invalid_and_foreign(self):
        s, state = self.armed()
        for malformed in (
            None,
            [],
            {},
            packet(state) | {"session": "expired"},
            packet(state) | {"action": []},
            packet(state) | {"seq": True},
        ):
            self.assertEqual(s.command(malformed, time.monotonic())[0], 400)
        self.assertFalse(self.f.calls)

    def test_http(self):
        s = self.server(False)
        port = s.server_port
        thread = threading.Thread(target=s.serve_forever, args=(0.02,))
        thread.start()

        def call(path, body=None, **kwargs):
            conn = HTTPConnection("127.0.0.1", port, timeout=2)
            headers = {"Origin": f"http://127.0.0.1:{port}", "Content-Type": "application/json"} | kwargs
            conn.request("GET" if body is None else "POST", path, json.dumps(body) if body else None, headers)
            res = conn.getresponse()
            raw = res.read()
            result = res.status, raw, dict(res.getheaders())
            conn.close()
            return result

        try:
            status, raw, h = call("/api/state")
            self.assertEqual(status, 200)
            state = json.loads(raw)
            self.assertFalse(state["enabled"])
            cookie = h["Set-Cookie"].split(";")[0]
            for action in ("x+", "enable", "reset", "waist+"):
                self.assertEqual(call("/api/command", packet(state, action), Cookie=cookie)[0], 403)
            for action in ("stop", "disable"):
                status, raw, _ = call("/api/command", packet(state, action))
                self.assertEqual(status, 200)
                self.assertGreater(json.loads(raw)["seq"], 0)
            headers = {"X-Panel-Session": state["session"]}
            status, _, frame_headers = call("/api/frame/head", **headers)
            self.assertEqual(status, 200)
            self.assertEqual(float(frame_headers["X-Panel-Frame-Age-Ms"]), 20.0)
            self.assertEqual(call("/api/frame/wrist", **headers)[0], 503)
            self.assertEqual(call("/api/frame/external")[0], 404)
            self.assertEqual(call("/api/frame/head")[0], 403)
            self.assertEqual(call("/api/state", Origin="http://foreign.invalid")[0], 403)
            self.assertEqual(call("/api/state", Host="foreign.invalid")[0], 403)
            self.assertEqual(call("/")[0], 200)
            self.assertEqual(call("/api/events")[0], 404)
            self.assertFalse(self.f.calls)
        finally:
            s.shutdown()
            s.server_close()
            thread.join(1)
        with socket.socket() as sock:
            self.assertNotEqual(sock.connect_ex(("127.0.0.1", port)), 0)


class Curves(unittest.TestCase):
    def test_tactile_parse(self):
        def cloud(pressures, width, height, row_step):
            data = b"".join(struct.pack("<H", value) for value in pressures)
            fields = [NS(name="pressure", offset=0, datatype=4, count=1)]
            return NS(fields=fields, width=width, height=height, point_step=2, row_step=row_step, data=data)

        self.assertEqual(parse_tactile_pressure(cloud([0, 3, 9, 12, 1, 5], 3, 2, 6)), [0, 3, 9, 12, 1, 5])
        for msg in (
            NS(fields=[], width=1, height=1, point_step=2, row_step=2, data=b"\0\0"),
            NS(fields=[NS(name="pressure", offset=0, datatype=7, count=1)], width=1, height=1,
               point_step=4, row_step=4, data=b"\0" * 4),
            cloud([1], 2, 1, 4),
        ):
            with self.assertRaises(ValueError):
                parse_tactile_pressure(msg)

    def test_curve_store_and_http(self):
        class Provider:
            def __init__(self):
                self.curves = CurveStore()

            def snapshot(self):
                return empty("离线曲线替身")

            def curve_catalog(self):
                return self.curves.catalog()

            def curve_history(self, series, window):
                return self.curves.history(series, window)

            def close(self):
                pass

        provider = Provider()
        base = 100.0
        provider.curves.record_arm([0] * 7, [0] * 7, [i * 0.1 for i in range(7)], base)
        provider.curves.record_arm([0] * 7, [0] * 7, [1.0] * 7, base + 0.005)
        provider.curves.record_tactile(0, [0, 5, 10], base + 1.0)
        provider.curves.record_imu((1, 2, 3), (4, 5, 6), base + 2.0)
        history = provider.curves.history(
            ["arm.effort.7", "tactile.finger0.max", "imu.left_wrist.gyro.z"], 5, now=base + 2.0
        )
        self.assertEqual([p[1] for p in history["series"][0]["samples"]], [0.6])
        self.assertEqual(history["series"][1]["samples"][-1][1], 10.0)
        self.assertEqual(history["series"][2]["samples"][-1][1], 3.0)
        with self.assertRaises(ValueError):
            provider.curves.history(["unknown"], 5)
        with self.assertRaises(ValueError):
            provider.curves.history(["arm.effort.7"], MAX_WINDOW_S + 1)

        provider.curves.record_arm([0] * 7, [0] * 7, list(range(1, 8)), time.monotonic())
        server = LiveHTTPServer(provider, 0, manual=False)
        thread = threading.Thread(target=server.serve_forever, args=(0.02,), daemon=True)
        thread.start()
        port = server.server_port

        def get(path):
            conn = HTTPConnection("127.0.0.1", port, timeout=2)
            try:
                headers = {"Host": f"127.0.0.1:{port}", "Origin": f"http://127.0.0.1:{port}"}
                conn.request("GET", path, headers=headers)
                res = conn.getresponse()
                raw = res.read()
                return res.status, json.loads(raw)
            finally:
                conn.close()

        try:
            status, catalog = get("/api/curves")
            self.assertEqual(status, 200)
            self.assertIn(
                "J6 力矩（腕）",
                [entry["label"] for topic in catalog["catalog"]["topics"] for entry in topic["series"]],
            )
            status, data = get("/api/curves?series=arm.effort.6,arm.effort.7&window=10")
            self.assertEqual(status, 200)
            self.assertEqual([entry["samples"][-1][1] for entry in data["series"]], [6.0, 7.0])
            for path in (
                "/api/curves?series=unknown",
                "/api/curves?series=arm.effort.6&window=99",
                "/api/curves?series=arm.effort.6,arm.effort.6",
                "/api/curves?what=1",
            ):
                self.assertEqual(get(path)[0], 400, path)
        finally:
            server.shutdown()
            server.server_close()
            thread.join(1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
