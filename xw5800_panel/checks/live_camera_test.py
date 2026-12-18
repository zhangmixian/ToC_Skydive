"""Two synthetic streams, real CPU codec, no ROS or device I/O. Run with python3 -IB."""

from __future__ import annotations

from fractions import Fraction
import inspect
import io
from pathlib import Path
import subprocess
import sys
import threading
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import camera_live as camera  # noqa: E402

NS_PER_S = 1_000_000_000


def sample(av, *, flipped=False, size=(640, 480)):
    image = Image.new("RGB", size, "white")
    for i, color in enumerate(("red", "green", "blue", "yellow")):
        x, y = (i % 2) * 320, (i // 2) * 240
        image.paste(color, (x, y, x + 320, y + 240))
    if flipped:
        image = image.transpose(Image.Transpose.FLIP_LEFT_RIGHT)
    encoder = av.CodecContext.create("libx264", "w")
    encoder.width, encoder.height = size
    encoder.time_base = Fraction(1, 10)
    encoder.pix_fmt = "yuv420p"
    encoder.options = {"preset": "ultrafast", "tune": "zerolatency"}
    encoder.thread_count = 1
    result = []
    for i in range(2):
        frame = av.VideoFrame.from_image(image)
        frame.pts = i
        (packet,) = encoder.encode(frame)
        assert packet.is_keyframe == (i == 0)
        result.append(bytes(packet))
    return result


def length_prefixed(annex):
    units = camera._NAL.split(annex)[1:]
    return b"".join(len(x).to_bytes(4, "big") + x for x in units)


class CameraTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.av = camera._load_av()
        cls.key, cls.delta = sample(cls.av)
        cls.mirror, _ = sample(cls.av, flipped=True)

    def setUp(self):
        self.mono = 20 * NS_PER_S
        self.wall = 1_780_000_000 * NS_PER_S
        self.stamp = 300 * NS_PER_S
        self.clock = NS(monotonic_ns=lambda: self.mono, time_ns=lambda: self.wall)
        clock_patch = patch.object(camera, "time", self.clock)
        clock_patch.start()
        self.addCleanup(clock_patch.stop)
        self.callbacks = {}
        self.counts = {view: 1 for view in camera.TOPICS}
        self.flip = {view: False for view in camera.TOPICS}
        self.lifecycle = []
        self.node = NS(create_subscription=self.subscribe, destroy_node=lambda: self.lifecycle.append("node"))
        self.context = NS(init=Mock(), ok=lambda: True, try_shutdown=lambda: self.lifecycle.append("context"))
        self.executor = NS(
            add_node=lambda n: n is self.node, spin_once=self.spin, shutdown=lambda: self.lifecycle.append("executor")
        )
        self.create_node = Mock(return_value=self.node)
        self.ros = {
            "rclpy": NS(create_node=self.create_node),
            "rclpy.context": NS(Context=lambda: self.context),
            "rclpy.executors": NS(SingleThreadedExecutor=lambda context: self.executor),
            "rclpy.qos": NS(QoSProfile=NS, ReliabilityPolicy=NS(BEST_EFFORT=1)),
            "foxglove_msgs.msg": NS(CompressedVideo=NS),
        }
        mods = patch.dict(sys.modules, self.ros)
        mods.start()
        self.addCleanup(mods.stop)
        self.feed = camera.CameraFeed()
        self.addCleanup(self.feed.close)

    @staticmethod
    def spin(timeout_sec):
        threading.Event().wait(timeout_sec)

    def subscribe(self, kind, topic, callback, qos):
        self.assertIs(kind, NS)
        self.assertEqual((qos.depth, qos.reliability), (1, 1))
        self.assertEqual(len(inspect.signature(callback).parameters), 2)
        self.callbacks[topic] = callback
        view = next(k for k, v in camera.TOPICS.items() if v == topic)
        return NS(topic_name=topic, get_publisher_count=lambda: self.counts[view])

    def advance(self, ms):
        elapsed = round(ms * 1e6)
        self.mono += elapsed
        self.wall += elapsed
        self.stamp += elapsed

    def send(self, view="head", *, stamp=None, packet=None, fmt="h264", queue_ms=0, info=None):
        # A fresh timestamp alone cannot make a repeated key picture a new scene.
        if packet is None and stamp is None and fmt == "h264" and info is None and 0 <= queue_ms <= camera.MAX_AGE_MS:
            packet = self.mirror if self.flip[view] else self.key
            self.flip[view] = not self.flip[view]
        sec, ns = divmod(self.stamp if stamp is None else stamp, NS_PER_S)
        msg = NS(timestamp=NS(sec=sec, nanosec=ns), format=fmt, data=self.key if packet is None else packet)
        if info is None:
            info = {"received_timestamp": self.wall - round(queue_ms * 1e6)}
        self.callbacks[camera.TOPICS[view]](msg, info)

    def test_import_is_inert(self):
        code = """
import builtins, sys, threading
sys.path.insert(0, sys.argv[1])
orig=builtins.__import__
def guard(name,*args,**kwargs):
    assert name.split('.')[0] not in ('rclpy','foxglove_msgs','av','PIL','cv2','cora')
    return orig(name,*args,**kwargs)
builtins.__import__=guard
before=threading.active_count()
import camera_live
feed=camera_live.CameraFeed()
assert all(feed.latest(v) is None for v in ('head','wrist','external'))
feed.close()
assert before==threading.active_count()
"""
        subprocess.run([sys.executable, "-IBS", "-c", code, str(ROOT)], check=True, timeout=5)

    def test_only_left_eyes_and_teardown(self):
        self.feed.start()
        self.context.init.assert_called_once_with(args=[], initialize_logging=False)
        self.create_node.assert_called_once_with(
            "xw5800_panel_cameras",
            context=self.context,
            use_global_arguments=False,
            enable_rosout=False,
            start_parameter_services=False,
            enable_logger_service=False,
        )
        self.assertEqual(
            camera.TOPICS, {"head": "/camera/head/left/compressed", "wrist": "/camera/left_wrist/left/compressed"}
        )
        self.assertEqual(set(self.callbacks), set(camera.TOPICS.values()))
        self.assertIsNone(self.feed.latest("external"))
        with self.assertRaises(RuntimeError):
            self.feed.start()
        self.send()
        self.feed.close()
        self.feed.close()
        self.assertEqual(self.lifecycle, ["executor", "node", "context"])
        self.assertIsNone(self.feed.latest("head"))
        self.feed.start()
        self.assertIsNone(self.feed.latest("head"))

    def test_failed_init_rolls_back(self):
        self.node.create_subscription = lambda *a: NS(topic_name="/wrong")
        with self.assertRaisesRegex(RuntimeError, "remap"):
            self.feed.start()
        self.assertEqual(self.lifecycle, ["executor", "node", "context"])

    def test_real_h264_to_jpeg_and_direction(self):
        self.feed.start()
        self.send()
        self.send("wrist", packet=length_prefixed(self.mirror), info=NS(received_timestamp=self.mono))
        for view, expected in (
            ("head", [(255, 0, 0), (0, 128, 0), (0, 0, 255), (255, 255, 0)]),
            ("wrist", [(0, 128, 0), (255, 0, 0), (255, 255, 0), (0, 0, 255)]),
        ):
            jpeg, age = self.feed.latest(view)
            self.assertEqual(age, 0.0)
            with Image.open(io.BytesIO(jpeg)) as decoded:
                self.assertEqual((decoded.format, decoded.size), ("JPEG", (640, 480)))
                for pos, wanted in zip(((100, 100), (540, 100), (100, 380), (540, 380)), expected, strict=True):
                    self.assertLess(max(abs(v - w) for v, w in zip(decoded.getpixel(pos), wanted, strict=True)), 12)
        self.advance(100)
        self.send(packet=self.delta)
        self.assertIsNotNone(self.feed.latest("head"))
        self.assertEqual(self.feed.latest("wrist")[1], 100)

    def test_age_includes_queue_and_decode_and_never_refreshes(self):
        self.feed.start()
        original = self.av.Packet

        def delayed(data):
            self.advance(17)
            return original(data)

        with patch.object(self.av, "Packet", delayed):
            self.send(queue_ms=12)
        jpeg, age = self.feed.latest("head")
        self.assertEqual(age, 29)
        self.advance(471)
        self.assertEqual(self.feed.latest("head"), (jpeg, 500))
        self.advance(0.000001)
        self.assertIsNone(self.feed.latest("head"))
        self.send(packet=self.delta)
        self.assertIsNone(self.feed.latest("head"))
        self.advance(100)
        self.send()
        self.assertIsNotNone(self.feed.latest("head"))

    def test_slow_encoder_invalidates_image(self):
        self.feed.start()
        original = Image.Image.save

        def delayed(image, *args, **kwargs):
            self.advance(501)
            return original(image, *args, **kwargs)

        with patch.object(Image.Image, "save", delayed):
            self.send()
        self.assertEqual(self.mono, 20 * NS_PER_S + 501_000_000)
        self.assertIsNone(self.feed.latest("head"))

    def test_replayed_dds_timestamp_rejects_even_if_message_advances(self):
        self.feed.start()
        self.send()
        self.assertIsNotNone(self.feed.latest("head"))
        old = self.wall
        self.advance(100)
        self.send(info={"received_timestamp": old})
        self.assertIsNone(self.feed.latest("head"))

    def test_source_lag_and_timestamp_replay(self):
        self.feed.start()
        self.send()
        self.advance(100)
        self.send(stamp=self.stamp - 100_000_000)
        self.assertIsNone(self.feed.latest("head"))
        self.advance(100)
        self.send()
        self.assertIsNotNone(self.feed.latest("head"))
        self.advance(700)
        self.send(stamp=self.stamp - 501_000_000)
        self.assertIsNone(self.feed.latest("head"))
        self.advance(100)
        self.send()
        self.assertIsNotNone(self.feed.latest("head"))

    def test_malformed_input_and_delta_recovery(self):
        self.feed.start()
        small, _ = sample(self.av, size=(320, 240))
        for bad in (
            dict(packet=b""),
            dict(packet=b"wrong"),
            dict(fmt="h265"),
            dict(packet=b"\0\0\0\x20\x67a"),
            dict(packet=self.key[:128]),
            dict(packet=small),
            dict(packet=b"\0\0\1\x65bad"),
            dict(packet=b"\0\0\1\x67bad\0\0\1\x65bad"),
            dict(stamp=0),
            dict(info={}),
            dict(info=NS(received_timestamp=0)),
            dict(queue_ms=501),
            dict(queue_ms=-1),
        ):
            with self.subTest(keys=tuple(bad)):
                self.advance(100)
                self.send()
                self.send("wrist")
                self.assertIsNotNone(self.feed.latest("head"))
                self.advance(50)
                self.send(**bad)
                self.assertIsNone(self.feed.latest("head"))
                self.assertIsNotNone(self.feed.latest("wrist"))
                self.advance(60)
                self.send(packet=self.delta)
                self.assertIsNone(self.feed.latest("head"))


if __name__ == "__main__":
    unittest.main(verbosity=2)
