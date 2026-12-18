"""Read-only XW5800 camera subscriptions. No ROS or codec initialization on import."""

from __future__ import annotations

import hashlib
import importlib.util
import io
import os
import re
import sys
import threading
import time
from contextlib import ExitStack
from functools import partial
from pathlib import Path

TOPICS = {
    "head": "/camera/head/left/compressed",
    "wrist": "/camera/left_wrist/left/compressed",
}
MAX_AGE_MS = 500
_MAX_AGE_NS = MAX_AGE_MS * 1_000_000
_START = b"\x00\x00\x00\x01"
_NAL = re.compile(b"\x00\x00\x00?\x01")


def _load_av():
    """serve-live uses system Python. Load just the local PyAV package, never a venv's .pth files."""
    if importlib.util.find_spec("av") is not None:
        import av

        return av

    root = Path(__file__).resolve().parent
    runtime = Path(os.environ.get("XW5800_PANEL_RUNTIME") or root / "vendor/runtime").expanduser()
    configured = os.environ.get("XW5800_PANEL_AV")
    candidates = [Path(configured).expanduser()] if configured else [runtime / "av/__init__.py"]
    candidates.append(root / "vendor/runtime/av/__init__.py")
    path = next((item for item in candidates if item.is_file()), None)
    if sys.version_info[:2] != (3, 12) or path is None:
        raise ImportError("PyAV is unavailable for this Python")
    spec = importlib.util.spec_from_file_location("av", path)
    module = importlib.util.module_from_spec(spec)
    sys.modules["av"] = module
    try:
        spec.loader.exec_module(module)
    except BaseException:
        sys.modules.pop("av", None)
        raise
    return module


def _packet(data: bytes) -> tuple[bytes, bool]:
    """Accept one Annex B or big-endian length-prefixed H.264 access unit."""
    if not data.startswith((_START, _START[1:])):
        parts = []
        at = 0
        while at < len(data):
            size = int.from_bytes(data[at : at + 4], "big")
            at += 4
            if size <= 0 or at + size > len(data):
                raise ValueError("invalid H.264 NAL length")
            parts.extend((_START, data[at : at + size]))
            at += size
        data = b"".join(parts)
    units = _NAL.split(data)[1:]
    if not units or any(len(unit) < 2 or unit[0] & 0x80 for unit in units):
        raise ValueError("invalid H.264 NAL")
    kinds = {unit[0] & 31 for unit in units}
    if not kinds.intersection((1, 5)) or (5 in kinds and 7 not in kinds):
        raise ValueError("incomplete H.264 picture")
    return data, 5 in kinds


class _Stream:
    """One decoder per eye, owned by the single-threaded executor."""

    def __init__(self, av):
        self.av = av
        self.decoder = None
        self.stamp_ns = 0
        self.last_rx_ns = None
        self.best_offset = None
        self.last_dds_ns = 0
        self.content = None
        self.changed_ns = 0
        self.published_ns = 0

    def decode(self, msg, received_ns: int) -> tuple[bytes, int] | None:
        if msg.format != "h264" or not 0 < len(msg.data) <= 2_097_152:
            raise ValueError("invalid video format or packet size")
        sec, ns = msg.timestamp.sec, msg.timestamp.nanosec
        if type(sec) is not int or type(ns) is not int or sec < 0 or not 0 <= ns < 1_000_000_000:
            raise ValueError("invalid frame timestamp")
        stamp = sec * 1_000_000_000 + ns
        if stamp <= self.stamp_ns:
            raise ValueError("missing, duplicate or reversed frame timestamp")
        if type(received_ns) is not int or received_ns <= 0:
            raise ValueError("missing local receive timestamp")
        if self.last_rx_ns is not None:
            if received_ns <= self.last_rx_ns:
                raise ValueError("out-of-order receive time")
            if received_ns - self.last_rx_ns > _MAX_AGE_NS or stamp - self.stamp_ns > _MAX_AGE_NS:
                self.decoder = None
        data, idr = _packet(bytes(msg.data))
        self.stamp_ns = stamp
        self.last_rx_ns = received_ns
        # Cross-board clocks have no guaranteed common epoch. Detect increasing
        # delivery lag relative to the smallest observed offset for this eye.
        offset = received_ns - stamp
        best = offset if self.best_offset is None else min(offset, self.best_offset)
        origin = stamp + best
        if time.monotonic_ns() - origin > _MAX_AGE_NS:
            raise ValueError("stale frame or source backlog")
        if self.decoder is None:
            if not idr:
                return None
            self.decoder = self.av.CodecContext.create("h264", "r")
            self.decoder.thread_count = 1
            self.decoder.options = {"err_detect": "explode"}
        frames = self.decoder.decode(self.av.Packet(data))
        if len(frames) != 1:
            raise ValueError("expected one decoded frame per message")
        frame = frames[0]
        if frame.is_corrupt or (frame.width, frame.height) != (640, 480) or bool(frame.key_frame) != idr:
            raise ValueError("invalid drawer image")
        # Both left eyes are upright for the Motion/G3 station. No mirror or turn.
        with io.BytesIO() as buffer:
            with frame.to_image() as image:
                luma = image.convert("L")
                low, high = luma.getextrema()
                if high - low < 3 or sum(luma.histogram()[:13]) >= frame.width * frame.height * 0.995:
                    raise ValueError("blank frame")
                image.save(buffer, format="JPEG", quality=85)
            jpeg = buffer.getvalue()
        if not jpeg.startswith(b"\xff\xd8") or not jpeg.endswith(b"\xff\xd9"):
            raise ValueError("incomplete JPEG")
        self.best_offset = best
        content = hashlib.blake2s(jpeg, digest_size=16).digest()
        if content != self.content:
            self.content = content
            self.changed_ns = origin
        # Re-encoded frozen pictures cannot extend the display deadline.
        return jpeg, min(self.changed_ns, origin)


class CameraFeed:
    """Explicitly started by the direct-link live backend. No device discovery in __init__."""

    def __init__(self):
        self._lifecycle = threading.Lock()
        self._lock = threading.Lock()
        self._latest: dict[str, tuple[bytes, int]] = {}
        self._reasons = dict.fromkeys(TOPICS, "尚未启动")
        self._sequences = dict.fromkeys(TOPICS, 0)
        self._sources = {}
        self._restart = set()
        self._stop = threading.Event()
        self._thread = None
        self._resources = None

    def start(self) -> None:
        """Subscribe once. Return before the first IDR. Missing dependencies raise."""
        with self._lifecycle:
            if self._thread is not None:
                raise RuntimeError("camera feed already started")
            av = _load_av()
            from foxglove_msgs.msg import CompressedVideo
            from PIL import Image
            from rclpy import create_node
            from rclpy.context import Context
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.qos import QoSProfile, ReliabilityPolicy

            if "JPEG" not in Image.registered_extensions().values():
                raise RuntimeError("JPEG encoding unavailable")
            av.Codec("h264", "r")
            with ExitStack() as resources:
                context = Context()
                context.init(args=[], initialize_logging=False)
                resources.callback(context.try_shutdown)
                node = create_node(
                    "xw5800_panel_cameras",
                    context=context,
                    use_global_arguments=False,
                    enable_rosout=False,
                    start_parameter_services=False,
                    enable_logger_service=False,
                )
                resources.callback(node.destroy_node)
                executor = SingleThreadedExecutor(context=context)
                resources.callback(executor.shutdown)
                qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
                sources = {}
                for view, topic in TOPICS.items():
                    callback = partial(self._receive, view, _Stream(av))
                    subscription = node.create_subscription(CompressedVideo, topic, callback, qos)
                    if subscription.topic_name != topic:
                        raise RuntimeError("unexpected camera topic remap")
                    sources[view] = subscription
                if not executor.add_node(node):
                    raise RuntimeError("camera node registration failed")
                with self._lock:
                    self._sources = sources
                    self._restart.clear()
                    self._reasons = dict.fromkeys(TOPICS, "等待完整关键帧")
                    self._sequences = dict.fromkeys(TOPICS, 0)
                    self._stop.clear()
                thread = threading.Thread(
                    target=self._run,
                    args=(context, executor),
                    daemon=True,
                    name="panel-cameras",
                )
                thread.start()
                self._thread = thread
                self._resources = resources.pop_all()

    def _run(self, context, executor):
        try:
            while not self._stop.is_set() and context.ok():
                executor.spin_once(timeout_sec=0.05)
        finally:
            self._stop.set()
            with self._lock:
                self._latest.clear()
                self._sources.clear()
                self._reasons = dict.fromkeys(TOPICS, "相机订阅已停止")

    def _unique(self, view):
        sub = self._sources.get(view)
        if sub is None:
            return False
        try:
            return sub.get_publisher_count() == 1
        except (RuntimeError, AttributeError):
            return False

    def _receive(self, view, stream, msg, info):
        received = time.monotonic_ns()
        with self._lock:
            if self._stop.is_set() or not self._unique(view):
                self._latest.pop(view, None)
                self._reasons[view] = "相机发布者缺失或不唯一"
                stream.decoder = None
                return
            if view in self._restart:
                stream.decoder = None
                self._restart.discard(view)
        try:
            # Jazzy returns MessageInfo as a mapping. Only use local RMW
            # receipt timestamps that map to a known local clock.
            taken = info.get("received_timestamp") if isinstance(info, dict) else info.received_timestamp
            if type(taken) is not int or taken <= stream.last_dds_ns:
                raise ValueError("missing or repeated DDS receive time")
            # Require exactly one close local clock rather than guessing an epoch.
            ages = [clock - taken for clock in (received, time.time_ns()) if 0 <= clock - taken <= _MAX_AGE_NS]
            if len(ages) != 1:
                raise ValueError("stale or unknown DDS receive time")
            stream.last_dds_ns = taken
            frame = stream.decode(msg, received - ages[0])
            reason = "等待完整关键帧"
        except (ValueError, TypeError, AttributeError, OSError, stream.av.error.FFmpegError) as error:
            # Drop the full dependency chain. A new IDR can restart this eye.
            stream.decoder = None
            frame = None
            reason = {
                "blank frame": "黑帧或画面无有效对比",
                "missing, duplicate or reversed frame timestamp": "源时间戳无效、重复或倒退",
                "missing or repeated DDS receive time": "DDS 接收时间缺失或重复",
                "stale or unknown DDS receive time": "DDS 接收过期或时基不明",
                "stale frame or source backlog": "源帧积压或过期",
            }.get(str(error), "帧格式、尺寸或视频解码无效")
        with self._lock:
            if (
                frame is None
                or self._stop.is_set()
                or view in self._restart
                or not 0 <= time.monotonic_ns() - frame[1] <= _MAX_AGE_NS
            ):
                # Keep decoding an otherwise healthy, stationary GOP, but never serve an expired picture.
                if frame is None or self._stop.is_set() or view in self._restart:
                    stream.decoder = None
                self._latest.pop(view, None)
                self._reasons[view] = reason if frame is None else "画面冻结或解码过期"
            else:
                # A failed packet may have removed the cache. Only changed
                # pictures count toward the two-stream acceptance check.
                if stream.changed_ns != stream.published_ns:
                    stream.published_ns = stream.changed_ns
                    self._sequences[view] += 1
                self._latest[view] = frame
                self._reasons[view] = ""

    def _read(self, view, now):
        if self._stop.is_set():
            return None, None, "相机订阅已停止"
        if view in self._sources and not self._unique(view):
            self._restart.add(view)
            self._latest.pop(view, None)
            self._reasons[view] = "相机发布者缺失或不唯一"
        frame = self._latest.get(view)
        if frame is None:
            return None, None, self._reasons[view]
        jpeg, origin = frame
        age = now - origin
        if not 0 <= age <= _MAX_AGE_NS:
            self._latest.pop(view, None)
            self._reasons[view] = "超过 500 ms 未收到有效新画面"
            return None, None, self._reasons[view]
        return jpeg, age / 1_000_000, ""

    def status(self):
        """Provide both eyes from one snapshot without exposing any pixels in the status API."""
        with self._lock:
            now = time.monotonic_ns()
            result = {}
            for view in TOPICS:
                jpeg, age, reason = self._read(view, now)
                result[view] = {
                    "ready": jpeg is not None,
                    "age_ms": age,
                    "reason": reason,
                    "frames": self._sequences[view],
                }
            result["external"] = {"ready": False, "age_ms": None, "reason": "未配置外部相机", "frames": 0}
            return result

    def latest(self, view: str) -> tuple[bytes, float] | None:
        """Age includes local receipt, decoding and relative source backlog, not a cross-host wall-clock delta."""
        if view not in TOPICS:
            return None
        with self._lock:
            jpeg, age, _ = self._read(view, time.monotonic_ns())
            return (jpeg, age) if jpeg is not None else None

    def close(self) -> None:
        """Invalidate both eyes immediately. Never destroy a node while its callback is running."""
        with self._lifecycle:
            self._stop.set()
            with self._lock:
                self._latest.clear()
            if self._thread is None:
                return
            self._thread.join(timeout=2)
            if self._thread.is_alive():
                raise TimeoutError("camera reader did not exit")
            self._resources.close()
            self._thread = self._resources = None
