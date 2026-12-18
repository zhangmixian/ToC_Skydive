"""Launch the normal server entry against in-memory ROS and a local HTTP client."""

# ruff: noqa: E402
from concurrent.futures import Future
from http.client import HTTPConnection
import io
import tempfile
import json
from pathlib import Path
import runpy
import sys
import threading
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch
from uuid import uuid4

P = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(P), "/usr/lib/python3/dist-packages"]


def offline(event, args):
    if event in ("socket.bind", "socket.connect") and args[1][0] != "127.0.0.1":
        raise AssertionError("external socket")
    if event in ("subprocess.Popen", "os.exec"):
        raise AssertionError("external program")
    if event == "import" and args[0].split(".")[0] in ("cora", "rclpy", "discover"):
        raise AssertionError("driver import")


sys.addaudithook(offline)
import live_server
import live_station as ls
from live_backend import ARM_NAMES, TOPICS
from live_step import Planner
from step_geometry import G3, PAIR
import numpy as np

STROKES = ((1.2, 0.15, 0.12, 0.2), (0.6, 1.1, 1.0, 1.1))
BASIS = (0.0, 0.0, 0.0, 1.0)


def message():
    return NS(header=NS(stamp=NS()))


class Robot:
    def __init__(self):
        self.planner = Planner(BASIS, STROKES)
        self.q = np.array([-0.3, 0.75, 0.25, -0.65, 0.12, 0.14, 0.55])
        self.h = np.array([1.1, 0.3, 0.3, 0.4])
        self.generation = "0"
        self.owner = "none"
        self.operation = None
        self.motion = "idle"
        self.op_kind = "move"
        self.hand_goal = None
        self.calls = []
        self.camera = True
        self.link = ("enp131s0", "192.168.25.99")
        self.torso = "gen:0"
        self.posture = (-0.2, -0.3)
        self.contract = "test"
        self.hand_max = 1.4
        self.accept = True
        self.missing = None
        self.block = False
        self.estop = False
        self.report_release = True
        self.sent = threading.Event()
        self.stopping = threading.Event()
        self.frames = 0
        self.durations = []
        self.duration_fail_once = False
        self.duration_fail = False
        self.operation_code = "reached"
        self.operation_message = ""
        self.pose_source = "left_base_link"
        self.pose_offset = 0.0
        self.fake = NS(
            **{
                "discover.srv": NS(MotionControl=NS(Request=NS)),
                "sensor_msgs.msg": NS(JointState=message),
                "std_msgs.msg": NS(String=str),
                "rclpy.qos": NS(
                    qos_profile_sensor_data=1, QoSProfile=lambda **kw: 1, ReliabilityPolicy=NS(BEST_EFFORT=1)
                ),
            }
        )

    def mount(self, b):
        b.node = self
        b.link = self.link
        b.camera = NS(latest=lambda view: (b"\xff\xd8\x00\xff\xd9", 12) if self.camera else None, close=lambda: None)
        b.reason = ""
        self.b = b
        self.loop = threading.Thread(target=self.pump, daemon=True)
        self.loop.start()

    def destroy_node(self):
        self.stopping.set()
        self.loop.join(1)

    def count_publishers(self, name):
        return 1

    def count_subscribers(self, name):
        return 1

    def count_services(self, name):
        return int(name != self.missing)

    def create_subscription(self, kind, name, callback, qos):
        if name == ls.CONTROLLER:
            self.controller = callback
        return NS(topic_name=name)

    def create_client(self, kind, name):
        return NS(srv_name=name, service_is_ready=lambda: True, call_async=lambda req: self.call(name, req))

    def create_publisher(self, kind, name, qos):
        assert name == ls.HAND_TOPIC
        return NS(topic_name=name, get_subscription_count=lambda: 1, publish=self.publish)

    def publish(self, msg):
        assert msg.name == list(G3) and msg.header.frame_id == "gen:77" and self.owner.startswith("hand_tune:")
        self.calls.append("finger")
        self.h = np.asarray(msg.position)
        self.frames += 1

    def pump(self):
        while not self.stopping.wait(0.006):
            stamp = time.time_ns() - 2_000_000
            info = dict(received_timestamp=stamp + 1_000_000)
            t = self.planner.jb.fk(self.q)
            x, y, z, w = map(float, self.planner.pm.R_to_quat(t[:3, :3]))
            for key in TOPICS:
                msg = message()
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
                msg.header.frame_id = self.torso if key == "torso" else self.pose_source
                if key == "pose":
                    msg.pose = NS(
                        position=NS(x=t[0, 3] + self.pose_offset, y=t[1, 3], z=t[2, 3]),
                        orientation=NS(x=x, y=y, z=z, w=w),
                    )
                else:
                    msg.name, msg.position = {
                        "arm": (ARM_NAMES, self.q),
                        "hand": (G3, self.h),
                        "torso": (PAIR, self.posture),
                    }[key]
                    msg.velocity = [0.0] * len(msg.position)
                    msg.effort = [0.1 * (i + 1) for i in range(len(msg.position))] if key == "arm" else []
                self.b.receive(key, msg, info)
            if hasattr(self, "controller"):
                self.controller(
                    NS(
                        data=json.dumps(
                            dict(owner=self.owner, generation=self.generation, rejected=0, frames=self.frames)
                        )
                    ),
                    info,
                )

    def call(self, name, req):
        args = json.loads(req.arguments_json)
        code = 200
        if name == ls.STATUS:
            grip = dict(
                open_position=[STROKES[0][i] for i in (0, 3, 2, 1)],
                closed_position=[STROKES[1][i] for i in (0, 3, 2, 1)],
            )
            data = dict(
                instance_id="test",
                interface_version=2,
                collision=dict(self_collision="whole_body", model_hash="model", body=dict(known=True)),
                current=dict(state=self.motion, operation_id=self.operation),
                takeover=dict(phase="idle"),
                hand_tune=dict(grip_hand=dict(left=grip)),
            )
        elif name == ls.MANAGER:
            a, v = args["action"], args["value"]
            if a == "status":
                value = f"contract={self.contract} generation={self.generation} owner={self.owner} readiness=ready stop_state=held hands=left:ok hand_homing=left:homed estop={int(self.estop)}"
                if self.report_release and self.calls and self.generation == "0":
                    value += " last_release_generation=77"
            elif a == "joint_limits":
                joints = [dict(name=k, min=-3.5, max=3.5) for k in ARM_NAMES]
                joints.extend(dict(name=k, min=0, max=self.hand_max) for k in G3)
                value = json.dumps(dict(joints=joints, version=self.contract, hand_model="test-hand"))
            elif a == "acquire":
                assert self.generation == "0" and v["command_timeout_ms"] == 500 and v["interpolation"] == "hold"
                self.calls.append(a)
                self.generation = value = "77"
                self.owner = v["owner"]
            elif a == "stop":
                assert self.generation == v == "77" and self.owner != "other"
                self.calls.append("stop:" + v)
                self.owner, self.generation = "none", "0"
                value = "braking" if self.accept else "unconfirmed"
                if self.motion == "in_progress":
                    self.motion = "failed"
            else:
                raise AssertionError(a)
            data = dict(success=True, value=value)
        elif name == ls.MOVE:
            assert name == "/motion/cartesian_goal" and self.generation == "0"
            assert args["frame"] == "base_link" and 300 <= args["duration_ms"] <= 600000
            self.durations.append(args["duration_ms"])
            limit = ls.BENCH_MAX_JOINT_CHANGE_RAD if self.b.bench else ls.MAX_JOINT_CHANGE_RAD
            assert "right" not in args and "trajectory" not in args and args["max_joint_change_rad"] == limit
            assert args["request_id"] == req.request_id
            xyz, quat = args["left"]["position"], args["left"]["orientation"]
            self.target = np.array([xyz[k] for k in "xyz"] + [quat[k] for k in "xyzw"])
            self.operation = req.request_id
            self.op_kind = "move"
            self.hand_goal = None
            self.operation_code = "reached"
            self.operation_message = ""
            self.duration_fail = self.duration_fail_once
            self.duration_fail_once = False
            self.motion = "in_progress"
            self.owner = "motion:" + self.operation
            self.generation = "77"
            self.goal, _, _ = self.planner.jb.ik(self.target, self.q, self.planner.lower, self.planner.upper)
            assert max(abs(self.goal - self.q)) <= limit
            self.until = time.monotonic() + 0.13
            self.calls.append("move")
            self.sent.set()
            time.sleep(0.015)
            data = dict(operation_id=self.operation, state="accepted")
            code = 202
        elif name == ls.OP:
            assert self.operation == args["operation_id"]
            if not self.block and self.motion == "in_progress" and time.monotonic() > self.until:
                if self.duration_fail:
                    self.duration_fail = False
                    self.motion = "failed"
                    self.owner, self.generation = "none", "0"
                    self.operation_code = "duration_infeasible"
                    self.operation_message = (
                        "point 1: time_from_start leaves 0.800000 s, path needs at least 0.826159 s "
                        "at these limits (speed_scale 1.000000)"
                    )
                else:
                    self.motion = "done"
                    if self.op_kind == "hand":
                        self.h = self.hand_goal
                    else:
                        self.q = self.goal
                    self.owner, self.generation = "none", "0"
            data = dict(operation_id=self.operation, state=self.motion, code=self.operation_code)
            if self.operation_message:
                data["message"] = self.operation_message
        else:
            raise AssertionError(name)
        result = Future()
        result.set_result(NS(status_code=code, result_json=json.dumps(data)))
        return result


class FakeGateway:
    def __init__(self, robot):
        self.robot = robot

    def motion(self, method, request, *, read=False):
        if method == "motion/hand_jog":
            return self.robot.hand_jog(request)
        if method == "motion/stop":
            return self.robot.hand_stop()
        services = {"motion/status": ls.STATUS, "motion/cartesian_goal": ls.MOVE, "motion/operation": ls.OP}
        req = NS(request_id=request.get("request_id", ""), arguments_json=json.dumps(request))
        res = self.robot.call(services[method], req).result()
        data = json.loads(res.result_json)
        if res.status_code not in (200, 202):
            raise RuntimeError(json.dumps(data))
        return data if method == "motion/status" else data | {"status_code": res.status_code}

    def manager(self, action, value):
        req = NS(request_id="", arguments_json=json.dumps(dict(action=action, value=value)))
        res = self.robot.call(ls.MANAGER, req).result()
        return json.loads(res.result_json)

    def available(self, method):
        return True


def _robot_hand_jog(self, request):
    assert self.generation == "0"
    self.operation = request["request_id"]
    self.op_kind = "hand"
    self.motion = "in_progress"
    self.owner = "hand_jog:" + self.operation
    self.generation = "77"
    self.hand_goal = np.array(request["target"], dtype=float)
    self.until = time.monotonic() + 0.08
    self.calls.append("hand")
    time.sleep(0.01)
    return dict(operation_id=self.operation, state="accepted", status_code=202)


def _robot_hand_stop(self):
    if self.motion == "in_progress":
        self.motion = "failed"
    self.owner, self.generation = "none", "0"
    return dict(status_code=200)


Robot.hand_jog = _robot_hand_jog
Robot.hand_stop = _robot_hand_stop


class Suite(unittest.TestCase):
    def setUp(self):
        self.robot = Robot()
        self.key = None
        self.headers = {}

    def call(self, body=None):
        port = self.s.server_port
        c = HTTPConnection("127.0.0.1", port, timeout=4)
        headers = {"Origin": f"http://127.0.0.1:{port}", "Content-Type": "application/json"} | self.headers
        c.request(
            "POST" if body else "GET",
            "/api/command" if body else "/api/state",
            json.dumps(body) if body else None,
            headers,
        )
        r = c.getresponse()
        data = json.loads(r.read())
        if not self.key:
            self.key = data["session"]
            self.headers = {"Cookie": r.getheader("Set-Cookie").split(";")[0], "X-Panel-Session": self.key}
        c.close()
        return r.status, data

    def post(self, action, seq):
        return self.call(dict(id=uuid4().hex, step="fine", seq=seq, session=self.key, action=action))

    def launch(
        self, manual=True, cal=(BASIS, STROKES, dict(torso="独立腰膝未核准")), source="left_base_link", bench=False
    ):
        started = threading.Event()
        run = live_server.LiveHTTPServer.serve_forever

        def mark(s, *args):
            self.s = s
            started.set()
            run(s, 0.01)

        self.input = threading.Event()
        self.done = threading.Event()

        def lines():
            while self.input.wait(4):
                self.input.clear()
                if self.done.is_set():
                    return
                yield self.line

        class Terminal(io.StringIO):
            def isatty(self):
                return True

            def __iter__(self):
                return lines()

        approval = ls.Approval(
            "test", "test", "model", "test-hand", (-0.2, -0.3), (0.001, 0.001), ((0, 1.4),) * 4, "fixture"
        )
        for p in (
            patch.dict(sys.modules, self.robot.fake.__dict__),
            patch("live_start.connect", self.robot.mount),
            patch("live_start.clean_environment"),
            patch("live_start.route", side_effect=lambda: self.robot.link),
            patch.object(ls, "calibration", return_value=(*cal, approval, source)),
            patch.object(ls, "Gateway", lambda *args, **kwargs: FakeGateway(self.robot)),
            patch.object(live_server.LiveHTTPServer, "serve_forever", mark),
            patch.object(
                sys,
                "argv",
                ["serve-live", "--port", "0"] + (["--allow-steps"] if manual else []) + (["--bench"] if bench else []),
            ),
            patch.object(sys, "stdin", Terminal()),
        ):
            p.start()
            self.addCleanup(p.stop)
        t = threading.Thread(target=lambda: runpy.run_path(str(P / "serve-live"), run_name="__main__"), daemon=True)
        t.start()
        self.assertTrue(started.wait(2))

        def close():
            self.done.set()
            self.input.set()
            self.s.shutdown()
            t.join(2)
            self.assertFalse(t.is_alive())

        self.addCleanup(close)
        time.sleep(0.17)
        return self.call()[1]

    def arm(self):
        state = self.launch()
        self.assertTrue(state["ready"], state)
        self.assertFalse(state["enabled"])
        self.assertEqual(self.post("enable", state["seq"])[0], 403)
        self.assertFalse(self.post("disable", state["seq"])[1]["enabled"])
        self.line = "enable " + self.key[:8]
        self.input.set()
        time.sleep(0.04)
        self.assertEqual(self.s.pending, self.key)
        state = self.call()[1]
        self.assertTrue(state["enabled"], state)
        return state["seq"]

    def test_private_record(self):
        doc = dict(
            control="0.5.20",
            frame="left_base_link",
            arm_names=ARM_NAMES,
            hand_names=G3,
            review="synthetic",
            station="offline",
            contract="test",
            motion_instance="test",
            collision_model="model",
            arm=dict(motion_review="synthetic", disconnect_stop_ms=250),
            hand=dict(open_rad=STROKES[0], closed_rad=STROKES[1], hold_review="synthetic"),
        )
        with tempfile.TemporaryDirectory() as root:
            record = Path(root) / "calibration"
            record.write_text(json.dumps(doc))
            record.chmod(0o600)

            def checked(doc, group):
                if group == "arm":
                    posture = dict(torso_knee_waist_rad=(-0.2, -0.3), torso_tolerance_rad=(0, 0))
                    return dict(posture=posture, elapsed_ns={"disconnect": 250000000})
                return dict(
                    strokes=STROKES, limits=dict(min_rad=[0] * 4, max_rad=[1.4] * 4), manifest={"hand_model": "test"}
                )

            with patch.object(ls, "SITE", record), patch.object(ls, "checked_record", side_effect=checked):
                self.assertEqual(ls.calibration()[:2], (BASIS, STROKES))
                record.chmod(0o644)
                with self.assertRaises(ValueError):
                    ls.calibration()
                record.chmod(0o600)
                doc["arm"]["left_base_q_panel_xyzw"] = BASIS
                record.write_text(json.dumps(doc))
                with self.assertRaisesRegex(ValueError, "旧方向"):
                    ls.calibration()
                del doc["arm"]["left_base_q_panel_xyzw"]
                doc["pose_source"] = "base_link"
                record.write_text(json.dumps(doc))
                self.assertEqual(ls.calibration()[-1], "base_link")
                doc["arm"]["disconnect_stop_ms"] = 501
                record.write_text(json.dumps(doc))
                with self.assertRaises(ValueError):
                    ls.calibration()

    def test_unreviewed_posture_blocks_arm(self):
        self.robot.posture = (-0.3, -0.2)
        state = self.launch()
        self.assertNotIn("x+", state["available"])
        self.assertIn("thumb+", state["available"])
        self.assertFalse(self.robot.calls)

    def test_changed_hand_limits_block_hand(self):
        self.robot.hand_max = 1.42
        state = self.launch()
        self.assertNotIn("thumb+", state["available"])
        self.assertIn("x+", state["available"])
        self.assertFalse(self.robot.calls)

    def test_revoked_calibration_before_request(self):
        seq = self.arm()
        with patch.object(ls, "calibration", return_value=(None, None, ls.BLOCKERS, None, "left_base_link")):
            self.assertEqual(self.post("x+", seq)[0], 409)
        self.assertFalse(self.robot.calls)

    def test_changed_contract(self):
        self.robot.contract = "other"
        self.assertFalse(self.launch()["ready"])
        self.assertFalse(self.robot.calls)

    def test_readonly(self):
        self.assertFalse(self.launch(False)["ready"])
        self.assertIsNone(self.s.executor)
        self.assertEqual(self.post("x+", 0)[0], 403)
        self.assertFalse(self.robot.calls)

    def test_reviewed_motion_frame_requires_matching_fk(self):
        self.robot.pose_source = "base_link"
        self.assertTrue(self.launch(source="base_link")["ready"])
        self.robot.pose_offset = 0.003
        time.sleep(0.04)
        self.assertFalse(self.call()[1]["ready"])
        self.assertFalse(self.robot.calls)

    def test_metrics_generation_is_not_ownership(self):
        status = dict(mode="standby", owner="none", generation=42)
        self.assertTrue(ls.standby(status, "42"))
        self.assertFalse(ls.standby(status, None))
        self.assertFalse(ls.standby(status, "41"))
        self.assertFalse(ls.standby(dict(status, mode="owned"), "42"))
        self.assertFalse(ls.standby(dict(status, owner="other"), "42"))
        self.assertFalse(ls.standby(dict(status, mode="owned", generation=0), "42"))

    def test_missing_calibration(self):
        state = self.launch(cal=(None, None, ls.BLOCKERS))
        self.assertFalse(state["ready"])
        self.assertEqual(state["available"], [])
        self.assertFalse(self.robot.calls)

    def test_arm(self):
        seq = self.arm()
        status, state = self.post("x+", seq)
        self.assertEqual(status, 200, state)
        self.assertEqual(self.robot.calls, ["move"])
        self.assertEqual(self.post("x+", seq)[0], 409)
        self.assertEqual(self.post("knee+", state["seq"])[0], 403)

    def test_arm_only(self):
        state = self.launch(cal=(BASIS, None, dict(hand="未验收", torso="未验收")))
        self.assertIn("z+", state["available"])
        self.assertNotIn("grip+", state["available"])

    def test_cartesian_units(self):
        seq = self.arm()
        r = self.robot
        before = r.planner.jb.fk(r.q)
        status, state = self.call(dict(id=uuid4().hex, step="normal", seq=seq, session=self.key, action="z+"))
        self.assertEqual(status, 200, state)
        self.assertTrue(np.allclose(r.target[:3] - before[:3, 3], [0, 0, 0.01], atol=1e-10))
        before = r.planner.jb.fk(r.q)
        status, state = self.post("yaw-", state["seq"])
        self.assertEqual(status, 200, state)
        a = -np.pi / 180
        expected = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
        quat = r.planner.pm.R_to_quat(expected @ before[:3, :3])
        self.assertAlmostEqual(abs(np.dot(quat, r.target[3:])), 1)
        self.assertEqual(r.calls, ["move", "move"])

    def test_hand(self):
        seq = self.arm()
        status, state = self.post("thumb+", seq)
        self.assertEqual(status, 200, state)
        self.assertAlmostEqual(self.robot.h[0], 1.088)
        self.assertEqual(self.robot.calls[0], "acquire")
        self.assertEqual(self.robot.calls[-1], "stop:77")

    def interrupt(self, mode):
        seq = self.arm()
        self.robot.block = True
        answers = []
        t = threading.Thread(target=lambda: answers.append(self.post("x+", seq)))
        t.start()
        self.assertTrue(self.robot.sent.wait(1))
        time.sleep(0.06)
        self.assertEqual(self.post("x+", seq)[0], 409)
        if mode == "camera":
            self.robot.camera = False
        elif mode == "transfer":
            self.robot.owner = "other"
        else:
            self.assertEqual(self.post("stop", seq)[0], 200)
        t.join(3)
        self.assertEqual(answers[0][0], 409)
        self.assertFalse(self.call()[1]["enabled"])
        self.assertEqual(self.s.executor.rest_ack, mode != "transfer" and self.robot.report_release)
        self.assertEqual(self.robot.calls, ["move"] + ([] if mode == "transfer" else ["stop:77"]))

    def test_missing_release_receipt(self):
        self.robot.report_release = False
        self.interrupt("stop")
        self.assertEqual(self.call()[1]["stop_status"], "unconfirmed")

    def test_stop(self):
        self.interrupt("stop")
        self.assertEqual(self.call()[1]["stop_status"], "confirmed")
        self.assertIsNone(self.s.snapshot()["stop_status"])
        self.assertIsNone(self.post("disable", self.s.seq)[1]["stop_status"])

    def test_busy_executor_cannot_reuse_previous_stop(self):
        station = ls.Station(NS())
        station.rest_ack = True
        with station.lock, self.assertRaisesRegex(ValueError, "准入检查忙"):
            station.execute("x+", "fine", threading.Event())
        self.assertFalse(station.rest_ack)

    def test_bench_release_accepts_terminal_or_unregistered_operation(self):
        for state in ("done", "failed", "not_found"):
            station = ls.Station(NS(_lock=threading.Lock()))
            station.bench = True
            station.owner = "motion:test"
            station.operation = "test"
            station.generation = "77"
            station.manager = lambda action="status", value="": dict(
                success=True,
                value="0 generation=0 owner=none last_owner=motion:test last_release_generation=77 stop_state=held",
            )
            station.operation_state = lambda missing=None, state=state: dict(operation_id="test", state=state)
            station.confirm_rest = lambda end: None
            station.release()
            self.assertFalse(station.fault)
            self.assertTrue(station.rest_ack)
            self.assertIsNone(station.owner)
            self.assertIsNone(station.operation)

    def test_unsteady_intermediate_sample_blocks_stop_receipt(self):
        station = ls.Station(NS(_lock=threading.Lock(), samples={}))
        station.controller_state = lambda: dict(generation=0, owner="none")
        now = 1.0

        def advance(_):
            nonlocal now
            now += 0.01
            q = 0.01 if now > 1.015 else 0.0
            station.b.samples = dict(arm=(now, (q,)), hand=(now, (0.0,)))

        station.b.pair_clock = None
        station.b.joint_clocks = {}
        with (
            patch.object(ls, "time", NS(monotonic=lambda: now, sleep=advance)),
            self.assertRaisesRegex(ValueError, "仍在移动"),
        ):
            station.confirm_rest(1.1)

    def test_bench_stop_receipt_waits_for_settled_window(self):
        station = ls.Station(NS(_lock=threading.Lock(), samples={}))
        station.bench = True
        station.controller_state = lambda: dict(generation=0, owner="none")
        now = 1.0

        def advance(_):
            nonlocal now
            now += 0.01
            q = 0.005 if now > 1.015 else 0.0
            station.b.samples = dict(arm=(now, (q,)))

        station.b.pair_clock = None
        station.b.joint_clocks = {}
        with patch.object(ls, "time", NS(monotonic=lambda: now, sleep=advance)):
            station.confirm_rest(1.2)

    def test_loss(self):
        self.interrupt("camera")

    def test_transfer(self):
        self.interrupt("transfer")
        self.assertEqual(self.call()[1]["stop_status"], "unconfirmed")

    def test_bad_receipt(self):
        self.robot.accept = False
        self.assertEqual(self.post("tip+", self.arm())[0], 409)
        self.assertTrue(self.s.executor.fault)

    def test_network_change(self):
        seq = self.arm()
        self.robot.link = ("enp131s0", "192.168.25.98")
        self.assertFalse(self.call()[1]["enabled"])
        self.assertEqual(self.post("x+", seq)[0], 403)
        self.assertFalse(self.robot.calls)

    def test_same_address_different_interface_locks_session(self):
        seq = self.arm()
        original = self.robot.link
        self.robot.link = ("wlp132s0f0", original[1])
        state = self.call()[1]
        self.assertFalse(state["enabled"])
        self.assertEqual(state["available"], [])
        self.robot.link = original
        with self.assertRaisesRegex(ValueError, "直连网卡"):
            self.s.executor.network()
        self.assertEqual(self.post("x+", seq)[0], 403)
        self.assertFalse(self.robot.calls)

    def test_motion_timeout(self):
        seq = self.arm()
        self.robot.block = True
        result = []
        t = threading.Thread(target=lambda: result.append(self.post("x+", seq)))
        t.start()
        for _ in range(9):
            self.call()
            if not t.is_alive():
                break
            t.join(0.24)
        t.join(1)
        self.assertEqual(result[0][0], 409)
        self.assertEqual(self.robot.calls, ["move", "stop:77"])
        self.assertFalse(self.s.executor.fault)

    def test_limits(self):
        seq = self.arm()
        self.robot.h[0] = 0.6
        time.sleep(0.04)
        self.assertEqual(self.post("thumb+", seq)[0], 409)
        self.assertFalse(self.robot.calls)

    def test_torso(self):
        self.robot.torso = "gen:12"
        self.assertFalse(self.launch()["ready"])
        self.assertFalse(self.robot.calls)

    def test_estop(self):
        self.robot.estop = True
        self.assertFalse(self.launch()["ready"])
        self.assertFalse(self.robot.calls)

    def test_hand_only(self):
        self.robot.missing = ls.MOVE
        state = self.launch()
        self.assertIn("thumb+", state["available"])
        self.assertNotIn("x+", state["available"])
        self.assertEqual(self.robot.calls, [])

    def test_bench_skips_acceptance_and_hand_timing(self):
        self.robot.pose_source = "base_link"
        state = self.launch(manual=True, cal=(None, None, ls.BLOCKERS), bench=True)
        self.assertTrue(state["ready"], state)
        self.assertTrue(state["enabled"], state)
        self.assertTrue(state["no_auth"], state)
        self.assertIn("x+", state["available"])
        self.assertIn("thumb+", state["available"])
        self.assertIn("hand_reset", state["available"])
        self.assertNotIn("waist+", state["available"])
        self.robot.h = np.array([1.478, 0.0555, 0.0227, 0.038])
        time.sleep(0.04)
        status, state = self.post("x+", state["seq"])
        self.assertEqual(status, 200, state)
        self.robot.h = np.array([1.1, 0.3, 0.3, 0.4])
        time.sleep(0.04)
        status, state = self.post("thumb-", state["seq"])
        self.assertEqual(status, 200, state)
        self.assertEqual(self.robot.calls, ["move", "hand"])
        self.assertAlmostEqual(self.robot.h[0], 1.112)
        status, state = self.post("hand_reset", state["seq"])
        self.assertEqual(status, 200, state)
        self.assertEqual(self.robot.calls, ["move", "hand", "hand"])
        self.assertTrue(np.allclose(self.robot.h, [1.1590, 0.4028, 0.2826, 0.3470]))
        status, state = self.post("disable", state["seq"])
        self.assertEqual(status, 200, state)
        self.assertFalse(state["enabled"])
        status, state = self.post("enable", state["seq"])
        self.assertEqual(status, 200, state)
        self.assertTrue(state["enabled"])

    def test_bench_clear_fault_rechecks_free_control_and_rest(self):
        self.robot.pose_source = "base_link"
        state = self.launch(manual=True, cal=(None, None, ls.BLOCKERS), bench=True)
        self.assertTrue(state["ready"] and state["enabled"])
        self.assertFalse(state["recoverable"])
        self.s.executor.fault = True
        state = self.call()[1]
        self.assertTrue(state["recoverable"])
        self.assertFalse(state["ready"])
        self.assertEqual(state["stop_status"], "unconfirmed")
        self.robot.owner, self.robot.generation = "other", "99"
        status, state = self.post("clear_fault", state["seq"])
        self.assertEqual(status, 409, state)
        self.assertTrue(self.s.executor.fault)
        self.robot.owner, self.robot.generation = "none", "0"
        status, state = self.post("clear_fault", state["seq"])
        self.assertEqual(status, 200, state)
        self.assertFalse(self.s.executor.fault)
        self.assertFalse(state["recoverable"])
        self.assertTrue(state["ready"])
        self.assertTrue(state["enabled"])
        self.assertEqual(state["last"]["action"], "clear_fault")
        self.assertTrue(state["last"]["ok"])

    def test_clear_fault_is_bench_only(self):
        seq = self.arm()
        status, state = self.post("clear_fault", seq)
        self.assertEqual(status, 403, state)
        self.assertFalse(self.s.executor.fault)

    def test_nonfatal_step_error_keeps_page_usable(self):
        self.robot.pose_source = "base_link"
        state = self.launch(manual=True, cal=(None, None, ls.BLOCKERS), bench=True)
        self.assertTrue(state["ready"] and state["enabled"])
        with patch.object(ls.Station, "plan_bench", side_effect=ValueError("模拟规划错误")):
            status, state = self.post("x+", state["seq"])
        self.assertEqual(status, 409, state)
        self.assertFalse(self.s.executor.fault)
        self.assertTrue(state["enabled"], state)
        self.assertTrue(state["ready"], state)
        self.assertIn("停在当前位置", state["last"]["message"])
        self.assertIn("模拟规划错误", state["last"]["message"])
        self.assertNotIn("已锁定", state["last"]["message"])
        status, state = self.post("x+", state["seq"])
        self.assertEqual(status, 200, state)
        self.assertEqual(self.robot.calls[-1], "move")

    def test_bench_retries_short_motion_duration(self):
        self.robot.pose_source = "base_link"
        state = self.launch(manual=True, cal=(None, None, ls.BLOCKERS), bench=True)
        self.robot.durations.clear()
        self.robot.duration_fail_once = True
        status, state = self.post("x+", state["seq"])
        self.assertEqual(status, 200, state)
        self.assertEqual(self.robot.durations[:2], [800, 977])
        self.assertEqual(self.robot.calls.count("move"), 2)

    def test_bench_second_page_takes_over(self):
        self.robot.pose_source = "base_link"
        state = self.launch(manual=True, cal=(None, None, ls.BLOCKERS), bench=True)
        self.assertTrue(state["enabled"])
        old_key, old_headers = self.key, dict(self.headers)
        port = self.s.server_port
        c = HTTPConnection("127.0.0.1", port, timeout=4)
        headers = {"Origin": f"http://127.0.0.1:{port}", "Sec-Fetch-Site": "same-origin"}
        c.request("GET", "/api/state", headers=headers)
        r = c.getresponse()
        data = json.loads(r.read())
        cookie = r.getheader("Set-Cookie").split(";")[0]
        c.close()
        self.assertFalse(data["enabled"])
        self.assertTrue(data["other_page"])
        self.assertEqual(data["reason"], "其他页面正在使用")
        self.key = data["session"]
        self.headers = {"Cookie": cookie, "X-Panel-Session": self.key}
        status, state = self.post("enable", data["seq"])
        self.assertEqual(status, 200, state)
        self.assertTrue(state["enabled"])
        self.assertFalse(state["other_page"])
        self.assertIn("接管", state["last"]["message"])
        self.key, self.headers = old_key, old_headers
        old_state = self.call()[1]
        self.assertFalse(old_state["enabled"])
        self.assertTrue(old_state["other_page"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
