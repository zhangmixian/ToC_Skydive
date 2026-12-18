"""Offline rejection tests for independent stop evidence."""

import hashlib
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from field_evidence import HAND_TOPIC, MOVE, check_stop  # noqa: E402
import live_station as ls  # noqa: E402


class StopEvidence(unittest.TestCase):
    def setUp(self):
        self.rows = [
            dict(
                station="test",
                path=MOVE,
                operation_id="offline",
                clock_id="test-clock",
                interlocked=True,
                takeover=False,
                t_ns=1_000_000_000 + i * 50_000_000,
                arm_rad=[0.01 * min(i, 3)] * 7,
                hand_rad=[0.0] * 4,
                owner="motion:offline" if i < 3 else "none",
                generation=22 if i < 3 else 0,
                event="disconnect" if i == 2 else "sample",
                stop_state="held",
                last_release_generation=22,
                cause="independent_brake",
            )
            for i in range(6)
        ]

    def check(self):
        return check_stop(self.rows, "test", "arm", "disconnect")

    def test_pinned_posture_and_stop_records(self):
        with tempfile.TemporaryDirectory() as tmp:
            site = Path(tmp) / "private"
            folder = site.parent / "evidence" / "arm"
            folder.mkdir(parents=True)
            station = dict(
                station="test",
                motion_instance="instance",
                contract="contract",
                collision_model="model",
                pose_source="left_base_link",
                control="0.5.20",
                arm_names=ls.ARM_NAMES,
                hand_names=ls.G3,
            )
            posture = dict(
                frame="left_base_link",
                torso_knee_waist_rad=[-0.2, -0.3],
                torso_tolerance_rad=[0.001, 0.001],
            )
            trace = dict(clock="observer_monotonic_ns", points=1, target_time_ns=800_000_000)
            stopped = [
                dict(
                    r,
                    generation=21 if r["generation"] else 0,
                    last_release_generation=21,
                    owner="motion:stop" if r["generation"] else "none",
                    operation_id="stop",
                    event="stop" if r["event"] == "disconnect" else "sample",
                    cause="scoped_stop",
                )
                for r in self.rows
            ]
            data = dict(
                interlock=dict(exclusive=True, competing_request="rejected"),
                posture=posture,
                stop=dict(trace, rows=stopped),
                disconnect=dict(trace, rows=self.rows),
            )
            hashes = {}
            for name, item in data.items():
                raw = json.dumps(dict(item, station="test", group="arm", path=MOVE)).encode()
                (folder / (name + ".json")).write_bytes(raw)
                hashes[name] = hashlib.sha256(raw).hexdigest()
            manifest = json.dumps(
                dict(station, group="arm", sha256=hashes, witness="test", source="independent")
            ).encode()
            (folder / "review.json").write_bytes(manifest)
            arm = dict(
                motion_review="test",
                disconnect_stop_ms=100,
                review_sha256=hashlib.sha256(manifest).hexdigest(),
            )
            doc = dict(station, frame="left_base_link", review="test", arm=arm)
            site.write_text(json.dumps(doc))
            site.chmod(0o600)
            with patch.object(ls, "SITE", site):
                approval = ls.calibration()[3]
                approval.check_posture((-0.2, -0.3))
                with self.assertRaisesRegex(ValueError, "姿态"):
                    approval.check_posture((-0.3, -0.2))
                for key in ("station", "motion_instance", "contract", "collision_model"):
                    site.write_text(json.dumps(doc | {key: "wrong"}))
                    with self.assertRaisesRegex(ValueError, "实机"):
                        ls.calibration()
                site.write_text(json.dumps(doc | {"arm": arm | {"disconnect_stop_ms": 12}}))
                with self.assertRaisesRegex(ValueError, "断链"):
                    ls.calibration()
                site.write_text(json.dumps(doc))
                (folder / "disconnect.json").write_bytes(b"{}")
                with self.assertRaisesRegex(ValueError, "摘要"):
                    ls.calibration()
                (folder / "review.json").write_bytes(b"{}")
                with self.assertRaisesRegex(ValueError, "清单"):
                    ls.calibration()

    def test_time_includes_confirmation(self):
        self.assertEqual(self.check(), (22, 100_000_000))

    def test_invalid_proof(self):
        for index, field, value in (
            (2, "station", "other"),
            (3, "path", "other"),
            (2, "owner", "other"),
            (2, "interlocked", False),
            (3, "takeover", True),
            (4, "clock_id", "changed"),
            (2, "event", "stop"),
            (3, "generation", 23),
            (3, "last_release_generation", 21),
            (4, "stop_state", "braking"),
            (3, "cause", "scoped_stop"),
            (4, "t_ns", 1_900_000_000),
            (5, "arm_rad", [0.3] * 7),
            (5, "hand_rad", [0.1] * 4),
            (0, "arm_rad", [0.01] * 7),
        ):
            with self.subTest(field=field):
                prev = self.rows[index][field]
                self.rows[index][field] = value
                with self.assertRaises(ValueError):
                    self.check()
                self.rows[index][field] = prev

    def test_late_stop(self):
        self.rows[3:3] = [dict(self.rows[2], event="sample") for _ in range(4)]
        for i, r in enumerate(self.rows):
            r["t_ns"] = 1_000_000_000 + i * 100_000_000
        with self.assertRaisesRegex(ValueError, "500 ms"):
            self.check()

    def test_hand_records_feed_calibration(self):
        with tempfile.TemporaryDirectory() as tmp:
            site = Path(tmp) / "private"
            folder = site.parent / "evidence" / "hand"
            folder.mkdir(parents=True)
            station = dict(
                station="test",
                motion_instance="instance",
                contract="contract",
                collision_model="model",
                hand_model="v1p5",
                pose_source="left_base_link",
                control="0.5.20",
                arm_names=list(ls.ARM_NAMES),
                hand_names=list(ls.G3),
            )

            def rows(operation, generation, event, cause):
                return [
                    dict(
                        station="test",
                        path=HAND_TOPIC,
                        operation_id=operation,
                        clock_id="test-clock",
                        interlocked=True,
                        takeover=False,
                        t_ns=1_000_000_000 + i * 50_000_000,
                        arm_rad=[0.0] * 7,
                        hand_rad=[0.2 + 0.01 * min(i, 2), 0.3, 0.3, 0.3],
                        owner=f"hand_tune:{operation}" if i < 3 else "none",
                        generation=generation if i < 3 else 0,
                        event=event if i == 2 else "sample",
                        stop_state="held",
                        last_release_generation=generation,
                        cause=cause,
                    )
                    for i in range(6)
                ]

            trace = dict(clock="observer_monotonic_ns", interpolation="hold", delay_ms=24, timeout_ms=500)
            data = dict(
                interlock=dict(exclusive=True, competing_request="rejected"),
                stop=dict(trace, rows=rows("hand-stop", 22, "stop", "scoped_stop")),
                disconnect=dict(trace, rows=rows("hand-disc", 21, "disconnect", "independent_brake")),
                open=dict(names=list(ls.G3), hand_rad=[[1.2, 0.3, 0.2, 0.2]] * 2),
                closed=dict(names=list(ls.G3), hand_rad=[[0.6, 0.9, 0.8, 0.9]] * 2),
                limits=dict(
                    names=list(ls.G3), min_rad=[0, 0, 0, 0], max_rad=[1.4835, 1.5707963, 1.5707963, 1.5707963]
                ),
            )
            hashes = {}
            for name, item in data.items():
                raw = json.dumps(dict(item, station="test", group="hand", path=HAND_TOPIC)).encode()
                (folder / (name + ".json")).write_bytes(raw)
                hashes[name] = hashlib.sha256(raw).hexdigest()
            manifest = json.dumps(
                dict(station, group="hand", sha256=hashes, witness="test", source="independent")
            ).encode()
            (folder / "review.json").write_bytes(manifest)
            hand = dict(
                open_rad=[1.2, 0.3, 0.2, 0.2],
                closed_rad=[0.6, 0.9, 0.8, 0.9],
                hold_review="test",
                review_sha256=hashlib.sha256(manifest).hexdigest(),
            )
            doc = dict(station, frame="left_base_link", review="test", hand=hand)
            del doc["hand_model"]
            site.write_text(json.dumps(doc))
            site.chmod(0o600)
            with patch.object(ls, "SITE", site):
                _, strokes, _, approval, _ = ls.calibration()
                self.assertEqual(strokes, ((1.2, 0.3, 0.2, 0.2), (0.6, 0.9, 0.8, 0.9)))
                self.assertEqual(approval.hand_model, "v1p5")
                self.assertEqual(approval.limits[0], (0, 1.4835))


if __name__ == "__main__":
    unittest.main()
