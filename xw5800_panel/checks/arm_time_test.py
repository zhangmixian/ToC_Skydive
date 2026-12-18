"""No ROS, network or field data. Cross-clock validation and preview isolation."""

import contextlib
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from arm_time import ArmTime, JointTime, Probe, SERVICE, query  # noqa: E402
from live_backend import ARM_NAMES, ReadOnlyBridge  # noqa: E402

MS = 1_000_000


def probe(offset=0, drift=0):
    return Probe((1000 + offset) * MS, (1002 + offset) * MS, (1031 + offset) * MS + drift, (1002 + offset) * MS)


def pair(clock, offset=0, diff=0):
    src = (1070 + offset) * MS
    for key in ("arm", "pose"):
        stamp = src + (diff if key == "pose" else 0)
        clock.add(key, stamp, stamp + MS, (1043 + offset) * MS, [0] * 7, "base_link")


class ClockTest(unittest.TestCase):
    def test_drift_age_and_expiry(self):
        clock = ArmTime()
        clock.advance(probe())
        pair(clock)
        clock.advance(probe(50, 5_000))
        info, sample = clock.snapshot(1053 * MS, 1053 * MS)
        self.assertIsNotNone(sample)
        low, high = info["age_ms"]
        self.assertLessEqual(low, 13)
        self.assertGreaterEqual(high, 13)
        self.assertLessEqual(high - low, 10)
        self.assertIsNone(clock.snapshot(1053 * MS, 1080 * MS)[1])
        self.assertIsNone(clock.snapshot(1180 * MS, 1180 * MS)[1])
        clock.advance(probe(100))
        self.assertIsNone(clock.snapshot(1103 * MS, 1103 * MS)[1])

    def test_old_pair_distinct_stamp_and_recovery(self):
        clock = ArmTime()
        clock.advance(probe())
        pair(clock, -300)
        clock.advance(probe(50))
        self.assertIsNone(clock.sample)
        pair(clock, 50, 31 * MS)
        clock.advance(probe(100))
        self.assertIsNone(clock.sample)
        pair(clock, 100)
        clock.advance(probe(150))
        self.assertIsNotNone(clock.sample)

    def test_bad_clocks(self):
        for value in (probe(50, -40 * MS), probe(50, 40 * MS), probe(200), Probe(1, 15 * MS, 2, 3)):
            with self.assertRaises(ValueError):
                value.check(probe())
        clock = ArmTime()
        clock.advance(probe())
        pair(clock)
        with self.assertRaises(ValueError):
            pair(clock, -1)
        with self.assertRaises(ValueError):
            pair(clock)
        with self.assertRaises(ValueError):
            clock.add("arm", 1075 * MS, 1074 * MS, 1049 * MS, [], "")

    def test_query_only_accepts_current_status(self):
        def reply(seq):
            h = NS(request_id=NS(sequence_number=seq), received_timestamp=1001 * MS, source_timestamp=1031 * MS)
            return h, NS(status_code=200, result_json='{"success":true}')

        node = NS(count_services=lambda name: 1)
        requests = []
        for seq in (2, 3):
            queue = iter([reply(1), reply(seq)])
            handle = contextlib.nullcontext()
            handle.send_request = lambda req: requests.append(req.arguments_json) or 2
            handle.take_response = lambda _: next(queue)
            client = NS(handle=handle, srv_name=SERVICE, service_is_ready=lambda: True)
            with (
                patch("arm_time.raw_ns", side_effect=[1000 * MS] * 3 + [1002 * MS]),
                patch("arm_time.time.time_ns", return_value=1002 * MS),
            ):
                service = NS(Request=NS, Response=NS)
                if seq == 2:
                    self.assertEqual(query(node, client, service), probe())
                else:
                    with self.assertRaises(ValueError):
                        query(node, client, service)
        self.assertEqual(requests, ['{"action":"status","value":""}'] * 2)

    def test_manual_pair_requires_both_channels(self):
        b = ReadOnlyBridge("", preview=False)
        b.pose_source = "base_link"
        b.pair_clock = ArmTime()
        b.pair_clock.advance(probe())
        pair(b.pair_clock)
        with (
            patch("live_backend.time.time_ns", return_value=1053 * MS),
            patch("arm_time.raw_ns", return_value=1053 * MS),
        ):
            b._commit_pair(probe(50))
            self.assertEqual(b.samples["arm"][0], b.samples["pose"][0])
        pair(b.pair_clock, offset=50, diff=1)
        with (
            patch("live_backend.time.time_ns", return_value=1103 * MS),
            patch("arm_time.raw_ns", return_value=1103 * MS),
        ):
            b._commit_pair(probe(100))
            self.assertFalse(b.samples or b.previous)

    def test_independent_torso_probe_and_gap(self):
        b = ReadOnlyBridge("", preview=False)
        clock = b.joint_clocks["torso"] = JointTime("torso")
        clock.advance(probe())
        clock.add(1070 * MS, 1071 * MS, 1043 * MS, (0.1, 0.2), "gen:0")
        with (
            patch("live_backend.time.time_ns", return_value=1053 * MS),
            patch("arm_time.raw_ns", return_value=1053 * MS),
        ):
            b._commit_joint("torso", probe(50))
            self.assertEqual(b.samples["torso"][1], (0.1, 0.2))
            self.assertEqual(b.frames["torso"], "gen:0")
            self.assertIsNone(clock.snapshot(1054 * MS, 1060 * MS)[1])
            b._commit_joint("torso", probe(100, 35 * MS))
            self.assertFalse(b.samples or b.previous)
            self.assertIsNone(clock.prev)

    def test_hand_measurement_has_no_independent_error_bound(self):
        b = ReadOnlyBridge("", preview=False)
        clock = b.joint_clocks["hand"] = JointTime("hand")
        for frame, source in (("received", 1070 * MS), ("measured", 1072 * MS), ("measured", 1070 * MS + 1)):
            with self.assertRaises(ValueError):
                clock.add(source, 1071 * MS, 1043 * MS, (0,) * 4, frame)
        for synced in (False, True):
            clock.reset("new window")
            clock.advance(Probe(**(vars(probe()) | {"hand_sync": synced})))
            clock.add(1070 * MS, 1071 * MS, 1043 * MS, (0,) * 4, "measured")
            with (
                patch("live_backend.time.time_ns", return_value=1053 * MS),
                patch("arm_time.raw_ns", return_value=1053 * MS),
            ):
                b._commit_joint("hand", Probe(**(vars(probe(50)) | {"hand_sync": synced})))
                info, row = clock.snapshot(1053 * MS, 1053 * MS)
                self.assertEqual(row is not None, synced)
                self.assertTrue(info["preview_only"])
                self.assertFalse(b.samples or b.previous)
                self.assertIsNone(clock.snapshot(1400 * MS, 1400 * MS)[1])

    def test_preview_never_populates_control(self):
        b = ReadOnlyBridge("", preview=True)
        b.pair_clock = ArmTime()
        b.pair_clock.advance(probe())
        msg = NS(
            header=NS(stamp=NS(sec=1, nanosec=70 * MS), frame_id="base_link"),
            name=ARM_NAMES,
            position=[0] * 7,
            pose=NS(position=NS(x=0, y=0, z=0), orientation=NS(x=0, y=0, z=0, w=1)),
        )
        info = dict(received_timestamp=1043 * MS, source_timestamp=1071 * MS)
        with patch("live_backend.time.time_ns", return_value=1044 * MS):
            for key in ("arm", "pose"):
                b.receive(key, msg, info)
        b.pair_clock.advance(probe(50))
        with (
            patch("live_backend.time.time_ns", return_value=1053 * MS),
            patch("arm_time.raw_ns", return_value=1053 * MS),
        ):
            state = b.snapshot()
            self.assertEqual(state["arm"], [0] * 6)
            self.assertEqual(state["arm_joints"], [0] * 7)
            self.assertFalse(state["ready"])
            self.assertFalse(b.samples or b.previous or b.arm_clocks)
            b.receive("arm", msg, info)
            self.assertIsNone(b.snapshot()["arm"])
            self.assertIsNone(b.snapshot()["arm_joints"])


if __name__ == "__main__":
    unittest.main()
