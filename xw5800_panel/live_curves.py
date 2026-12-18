"""In-memory history for the read-only realtime curve panel.

Curves are display-only telemetry. They are recorded from the same DDS messages
the panel already relies on plus a few extra read-only sensor topics; they never
participate in motion admission or stop confirmation.
"""

from collections import deque
import math
import struct
import threading
import time

MAX_WINDOW_S = 20.0
DEFAULT_WINDOW_S = 10.0
MAX_SERIES = 8
MIN_INTERVAL_S = 0.02
_POINTS = int(MAX_WINDOW_S / MIN_INTERVAL_S) + 64

ARM_TOPIC = "/control/left/arm/joint_states"
HAND_TOPIC = "/control/left/hand/joint_states"
IMU_TOPIC = "/imu/left_wrist"
TACTILE_TOPICS = tuple(f"/arm/left/tactile/finger{i}" for i in range(3))
HAND_SERIES = ("拇指 l41j", "食指末端 l32j", "食指根部 l31j", "中指 l11j")
FINGER_LABELS = {0: "拇指", 1: "食指", 2: "中指"}


def _catalog():
    topics = [
        {
            "topic": ARM_TOPIC,
            "label": "左臂关节状态",
            "series": (
                [
                    {
                        "id": f"arm.effort.{i + 1}",
                        "label": f"J{i + 1} 力矩" + ("（腕）" if i >= 5 else ""),
                        "unit": "N·m",
                    }
                    for i in range(7)
                ]
                + [
                    {"id": f"arm.velocity.{i + 1}", "label": f"J{i + 1} 速度", "unit": "rad/s"}
                    for i in range(7)
                ]
                + [
                    {"id": f"arm.position.{i + 1}", "label": f"J{i + 1} 角度", "unit": "rad"}
                    for i in range(7)
                ]
            ),
        },
        {
            "topic": HAND_TOPIC,
            "label": "左手关节状态",
            "series": [
                {"id": f"hand.position.{i}", "label": label, "unit": "rad"}
                for i, label in enumerate(HAND_SERIES)
            ],
        },
    ]
    for finger, label in FINGER_LABELS.items():
        topics.append(
            {
                "topic": TACTILE_TOPICS[finger],
                "label": f"左手指尖触觉（{label}）",
                "series": [
                    {"id": f"tactile.finger{finger}.max", "label": f"{label}最大压力", "unit": "raw"},
                    {"id": f"tactile.finger{finger}.mean", "label": f"{label}平均压力", "unit": "raw"},
                    {"id": f"tactile.finger{finger}.contact", "label": f"{label}接触点", "unit": "点"},
                ],
            }
        )
    topics.append(
        {
            "topic": IMU_TOPIC,
            "label": "左腕 IMU",
            "series": [
                {"id": f"imu.left_wrist.gyro.{axis}", "label": f"角速度 {axis.upper()}", "unit": "rad/s"}
                for axis in ("x", "y", "z")
            ]
            + [
                {"id": f"imu.left_wrist.accel.{axis}", "label": f"加速度 {axis.upper()}", "unit": "m/s²"}
                for axis in ("x", "y", "z")
            ],
        }
    )
    return topics


TOPICS = _catalog()
SERIES = {
    entry["id"]: entry | {"topic": topic["topic"]}
    for topic in TOPICS
    for entry in topic["series"]
}


def parse_tactile_pressure(msg):
    """Extract the UINT16 pressure samples from a tactile PointCloud2 message."""
    fields = [field for field in msg.fields if field.name == "pressure"]
    if len(fields) != 1 or fields[0].datatype != 4 or fields[0].count != 1:
        raise ValueError("触觉数据缺少唯一 UINT16 pressure 字段")
    field = fields[0]
    width, height = msg.width, msg.height
    point_step, row_step = msg.point_step, msg.row_step
    if not (width > 0 and height > 0 and point_step >= field.offset + 2 and row_step >= width * point_step):
        raise ValueError("触觉点云尺寸无效")
    data = bytes(msg.data)
    if len(data) < (height - 1) * row_step + (width - 1) * point_step + field.offset + 2:
        raise ValueError("触觉点云数据不完整")
    values = []
    for row in range(height):
        base = row * row_step + field.offset
        for col in range(width):
            values.append(struct.unpack_from("<H", data, base + col * point_step)[0])
    return values


class CurveStore:
    def __init__(self):
        self._lock = threading.Lock()
        self._series = {sid: deque(maxlen=_POINTS) for sid in SERIES}
        self._last_t = {}

    @staticmethod
    def catalog():
        return {"window_max": MAX_WINDOW_S, "max_series": MAX_SERIES, "topics": TOPICS}

    def _append(self, sid, value, t):
        if not math.isfinite(value):
            return
        last = self._last_t.get(sid)
        if last is not None and t - last < MIN_INTERVAL_S:
            return
        self._last_t[sid] = t
        self._series[sid].append((t, float(value)))

    def _record(self, items, t):
        with self._lock:
            for sid, value in items:
                self._append(sid, value, t)

    def record_arm(self, positions, velocities, efforts, t):
        items = []
        for metric, values in (("position", positions), ("velocity", velocities), ("effort", efforts)):
            if len(values) == 7:
                items.extend((f"arm.{metric}.{i + 1}", float(value)) for i, value in enumerate(values))
        if items:
            self._record(items, t)

    def record_hand(self, positions, t):
        if len(positions) == 4:
            self._record([(f"hand.position.{i}", float(value)) for i, value in enumerate(positions)], t)

    def record_tactile(self, finger, pressures, t):
        if finger not in FINGER_LABELS:
            raise ValueError("未知触觉手指编号")
        if not pressures:
            raise ValueError("触觉压力为空")
        values = [float(value) for value in pressures]
        self._record(
            [
                (f"tactile.finger{finger}.max", max(values)),
                (f"tactile.finger{finger}.mean", sum(values) / len(values)),
                (f"tactile.finger{finger}.contact", sum(1 for value in values if value > 0)),
            ],
            t,
        )

    def record_imu(self, gyro, accel, t):
        items = []
        for metric, values in (("gyro", gyro), ("accel", accel)):
            if len(values) == 3:
                items.extend(
                    (f"imu.left_wrist.{metric}.{axis}", float(value))
                    for axis, value in zip(("x", "y", "z"), values, strict=True)
                )
        if items:
            self._record(items, t)

    def history(self, ids, window, now=None):
        if not 1 <= len(ids) <= MAX_SERIES or len(set(ids)) != len(ids):
            raise ValueError("曲线数量无效")
        for sid in ids:
            if sid not in SERIES:
                raise ValueError(f"未知曲线 {sid}")
        if type(window) not in (int, float) or not 1 <= window <= MAX_WINDOW_S:
            raise ValueError("曲线时间窗无效")
        now = time.monotonic() if now is None else float(now)
        cutoff = now - window
        with self._lock:
            series = []
            for sid in ids:
                entry = SERIES[sid]
                samples = [
                    [round(t - now, 3), round(value, 5)]
                    for t, value in self._series[sid]
                    if t >= cutoff and t <= now
                ]
                series.append(
                    {
                        "id": sid,
                        "topic": entry["topic"],
                        "label": entry["label"],
                        "unit": entry["unit"],
                        "samples": samples,
                    }
                )
        return {"window": float(window), "series": series}
