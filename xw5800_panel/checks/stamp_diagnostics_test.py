"""No ROS, sockets, subprocess or field records are needed for these regression tests."""

import json
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch


def deny(event, args):
    if event.startswith("socket.") or event in ("subprocess.Popen", "os.system"):
        raise AssertionError(event)
    if event == "import" and args[0].split(".")[0] in ("cora", "rclpy"):
        raise AssertionError(event)


sys.addaudithook(deny)
sys.path[:0] = [str(Path(__file__).resolve().parent), str(Path(__file__).resolve().parents[1])]
from live_backend import ARM_NAMES, G3, PAIR, ReadOnlyBridge  # noqa: E402
from live_server import LiveHTTPServer  # noqa: E402
from watch_preview import health, stamp_delta, summarize  # noqa: E402


def feed(provider, source, rx):
    for key, names in (("pose", ()), ("arm", ARM_NAMES), ("hand", G3), ("torso", PAIR)):
        sec, nanosec = divmod(source, 10**9)
        msg = NS(
            header=NS(stamp=NS(sec=sec, nanosec=nanosec), frame_id="left_base_link"),
            name=names,
            position=[0] * len(names),
            pose=NS(position=NS(x=0, y=0, z=0), orientation=NS(x=0, y=0, z=0, w=1)),
        )
        provider.receive(key, msg, {"received_timestamp": rx})


def state(provider, manual=False):
    server = NS(provider=provider, manual=manual, executor=None)
    result = LiveHTTPServer._health(server)
    assert result["available"] == [] and not result["ready"]
    return json.loads(json.dumps(result, allow_nan=False))


class StampTest(unittest.TestCase):
    def test_cameras_survive_missing_joint_feedback_in_preview(self):
        provider = ReadOnlyBridge("", preview=True)
        eyes = {name: dict(ready=True, frames=5, age_ms=60.0, reason="") for name in ("head", "wrist")}
        provider.camera = NS(status=lambda: eyes, latest=lambda name: (b"jpeg", 60.0))
        preview = state(provider)
        self.assertEqual(preview["camera_status"], eyes)
        self.assertTrue(all(item["ok"] for item in summarize(preview)["cameras"].values()))
        self.assertFalse(any(summarize(preview)["channels"].values()))
        self.assertNotIn("camera_status", state(provider, manual=True))
        self.assertFalse(health(summarize(preview), summarize(preview))["head"])
        del preview["camera_status"]
        preview["cameras"]["wrist"] = False
        status = health(summarize(preview), {})
        self.assertIsNone(status["head"])
        self.assertFalse(status["wrist"])

    def test_all_invalid_and_recovery(self):
        provider = ReadOnlyBridge("", preview=True)
        now = 2_000_000_000
        with patch("live_backend.time.time_ns", return_value=now):
            feed(provider, now - 1000, now)
            first = summarize(state(provider))["stamp_diagnostics"]
            feed(provider, now - 1000, now)
            feed(provider, now - 1001, now)
            feed(provider, now + 123, now)
            missing = state(provider)
            self.assertIsNone(missing["age_ms"])
            self.assertNotIn("stamp_diagnostics", state(provider, manual=True))
            feed(provider, now - 10, now)
            restored = state(provider)
            self.assertIsNotNone(restored["arm"])
            self.assertEqual(restored["stamp_diagnostics"], missing["stamp_diagnostics"])
            self.assertNotIn("stamp_diagnostics", state(provider, manual=True))
            live = summarize(restored)["stamp_diagnostics"]
            event, changes = stamp_delta(live, first)
            self.assertEqual(event, "delta")
            self.assertEqual(len(changes), 12)
            for key in ("pose", "arm", "hand", "torso"):
                for kind, diff in [("duplicate", 0), ("rollback", -1), ("clock", -123)]:
                    name = f"{key}.{kind}"
                    self.assertEqual(changes[name], 1)
                    self.assertEqual(live["records"][name]["delta_ns"], diff)
                    self.assertEqual(live["records"][name]["at_ns"], now)
            feed(provider, now - 10, now)
            new = summarize(state(provider))["stamp_diagnostics"]
            self.assertEqual(stamp_delta(new, live)[1], {f"{k}.duplicate": 1 for k in ("pose", "arm", "hand", "torso")})
            self.assertEqual(stamp_delta(new, new), ("delta", {}))

    def test_legacy_and_counter_restart(self):
        provider = ReadOnlyBridge("", preview=False)
        old = state(provider, manual=True)
        self.assertNotIn("stamp_diagnostics", old)
        old["reason"] = "反馈源戳重复或倒退"
        self.assertIsNone(summarize(old)["stamp_diagnostics"])
        self.assertTrue(summarize(old)["nonincreasing_stamp"])
        a = {"epoch_ns": 1, "records": {"pose.clock": {"count": 3}, "arm.duplicate": {"count": 5}}}
        b = {"epoch_ns": 1, "records": {"pose.clock": {"count": 1}, "arm.duplicate": {"count": 6}}}
        self.assertEqual(stamp_delta(a, None), ("baseline", {}))
        self.assertEqual(stamp_delta(b, a), ("reset", {"pose.clock": 1, "arm.duplicate": 1}))
        self.assertEqual(stamp_delta(dict(b, epoch_ns=2), a), ("restart", {"pose.clock": 1, "arm.duplicate": 6}))


if __name__ == "__main__":
    unittest.main()
