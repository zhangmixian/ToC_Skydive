"""ROS 2 feedback with read-only Control status time observations in preview."""

from __future__ import annotations

from collections import deque
from contextlib import ExitStack
from functools import partial
import hashlib
import json
import math
import os
import select
import subprocess
from pathlib import Path
import sys
import threading
import time

import arm_time
from live_curves import (
    IMU_TOPIC,
    TACTILE_TOPICS,
    CurveStore,
    parse_tactile_pressure,
)
from step_geometry import BASE_FRAME, G3, PAIR, _inverse, _mul, _unit

ROOT = Path(__file__).resolve().parent
BRIDGE = ROOT / "vendor/xw5800_bridge"
if not BRIDGE.is_dir():
    BRIDGE = Path("/home/robot/Discover_Forge/openpi-drawer/examples/xw5800_bridge")
WRIST = ROOT / "vendor/wrist_distance_map.npz"
if not WRIST.is_file():
    WRIST = Path(__file__).resolve().parents[1] / "arm_client/wrist_distance_map.npz"
ARM_NAMES = tuple(f"arm_left_link{i}_joint" for i in range(1, 8))
PINNED = {
    "hand_model.py": "4919226998dd0841372c2e7082e2c0c88d3e45445912d6aa1146ec45e83b15db",
    "joint_bounds.py": "91e99d6d43f2b8aaf2b88de829fe63aecd86d147e3abd509a6a400a6132c5307",
    "safety.py": "c37526e9a91af23f1851629e4536504693e9d88aa64ab85846d34ab833d6b645",
    "pose_math.py": "ad5cb601e8ad8c472a9839e9001b7a37d97cca69c68d6669f9c9aecfc80325f3",
}
TOPICS = {
    "pose": "/motion/left/arm/pose_state",
    "arm": "/control/left/arm/joint_states",
    "hand": "/control/left/hand/joint_states",
    "torso": "/torso/joint_states",
}
BLOCKERS = {
    "arm": "左臂基座轴 · 现场限位、停止与断链制动待核实",
    "hand": "缺少 G3 四槽开闭行程及独立停止验收",
}
FRESH = 0.25
LABELS = {"pose": "末端", "arm": "左臂七轴", "hand": "左手", "torso": "腰膝"}


def verify_math():
    for name, digest in PINNED.items():
        path = BRIDGE / name
        if path.is_symlink() or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise RuntimeError(f"只读数学依赖版本不符 {name}")
    if (
        WRIST.is_symlink()
        or hashlib.sha256(WRIST.read_bytes()).hexdigest()
        != "98c516533ccb11d54036e9cc5f003f055c4ed76f8e95950bcff6d1d641824f36"
    ):
        raise RuntimeError("腕部距离图未通过校验")
    if str(BRIDGE) not in sys.path:
        sys.path.insert(0, str(BRIDGE))


def _relative(pose, origin):
    if len(pose) != 7 or len(origin) != 7 or not all(math.isfinite(v) for v in [*pose, *origin]):
        raise ValueError("末端反馈无效")
    # Both translation and relative rotation are expressed in the fixed left base.
    x, y, z, w = _mul(_unit(tuple(pose[3:])), _inverse(_unit(tuple(origin[3:]))))
    s = 2 * (w * y - z * x)
    if abs(s) >= 0.999999:
        raise ValueError("姿态接近奇异")
    angles = (
        math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
        math.asin(s),
        math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
    )
    return [(a - b) * 1000 for a, b in zip(pose[:3], origin[:3], strict=True)] + [math.degrees(v) for v in angles]


def empty(reason):
    return dict(
        mode="live",
        enabled=False,
        stopped=True,
        busy=False,
        seq=0,
        arm=None,
        arm_joints=None,
        hand=None,
        hand_rad=None,
        torso=None,
        last=None,
        ready=False,
        reason=reason,
        available=[],
        cameras=dict(head=False, wrist=False, external=False),
        age_ms=None,
        frame=BASE_FRAME,
        blocked=BLOCKERS,
    )


def check_status(motion, control, *, allow_failed=False):
    if (
        not isinstance(motion, dict)
        or "current" not in motion
        or not isinstance(control, dict)
        or control.get("success") is not True
    ):
        raise ValueError("状态回复缺少确认")
    current = motion["current"]
    takeover = motion.get("takeover")
    states = ("done", "idle", "failed") if allow_failed else ("done", "idle")
    if current is not None and (
        not isinstance(current, dict) or current.get("state") not in states or current.get("taken_over")
    ):
        raise ValueError("Motion 正忙或状态不明")
    if takeover is not None and (not isinstance(takeover, dict) or takeover.get("phase") != "idle"):
        raise ValueError("Motion 交接未结束")
    raw = control.get("value")
    if type(raw) is not str:
        raise ValueError("缺少 Control 反馈")
    pairs = [w.split("=", 1) for w in raw.split() if "=" in w]
    fields = dict(pairs)
    if (
        len(fields) != len(pairs)
        or fields.get("generation") != "0"
        or fields.get("owner") not in ("none", "-")
        or fields.get("stop_state") != "held"
    ):
        raise ValueError("所有权或刹停未确认")
    if fields.get("readiness") != "ready" or any(
        fields.get(k, "0") not in ("0", "false", "none", "-") for k in ("fault", "estop")
    ):
        raise ValueError("Control 未就绪、故障或急停")
    if (
        "left:ok" not in fields.get("hands", "").split(",")
        or "hardware" in fields
        or "left" in fields.get("hand_homing_required", "").split(",")
    ):
        raise ValueError("左手降级或零位未确认")
    homed = any(s.split(",")[0] == "left:homed" for s in fields.get("hand_homing", "").split(";"))
    job = fields.get("hand_home", "").split(":")
    if not homed or (job[0] and (len(job) < 2 or job[1] != "succeeded")):
        raise ValueError("左手回零状态未确认")


class ReadOnlyBridge:
    def __init__(self, reason="等待已核验的 ROS 数据链路", *, preview=False, bench=False):
        self.reason = reason
        self.preview = preview
        self.bench = bench
        self.pose_source = BASE_FRAME
        self._lock = threading.Lock()
        self.samples = {}
        self.previous = {}
        self.frames = {}
        self.errors = {}
        self.curves = CurveStore()
        self.curve_errors = {}
        self.control = None
        self.latest_stamp = {}
        self.stamp_epoch_ns = time.monotonic_ns()
        self.stamp_rejects = {key: {} for key in TOPICS}
        self.pair_clock = None
        self.joint_clocks = {}
        self.arm_clocks = deque(maxlen=400)
        self.origin = None
        self.camera = None
        self.camera_reason = ""
        self.quit = threading.Event()
        self.threads = []
        self.profiles = ExitStack()
        self.context = self.node = self.executor = None

    def start(self):
        from rclpy import create_node
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from geometry_msgs.msg import PoseStamped
        from sensor_msgs.msg import JointState
        from sensor_msgs.msg import Imu, PointCloud2
        from camera_live import CameraFeed

        self.context = Context()
        self.context.init(args=[], initialize_logging=False)
        self.node = create_node(
            "xw5800_panel_readonly",
            context=self.context,
            use_global_arguments=False,
            enable_rosout=False,
            start_parameter_services=False,
            enable_logger_service=False,
        )
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for key, topic in TOPICS.items():
            sub = self.node.create_subscription(
                PoseStamped if key == "pose" else JointState, topic, partial(self.receive, key), qos
            )
            if sub.topic_name != topic:
                raise RuntimeError("反馈话题被重映射")
        for finger, topic in enumerate(TACTILE_TOPICS):
            sub = self.node.create_subscription(PointCloud2, topic, partial(self._curve_tactile, finger), qos)
            if sub.topic_name != topic:
                raise RuntimeError("触觉话题被重映射")
        sub = self.node.create_subscription(Imu, IMU_TOPIC, self._curve_imu, qos)
        if sub.topic_name != IMU_TOPIC:
            raise RuntimeError("IMU 话题被重映射")
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.camera = CameraFeed()
        try:
            self.camera.start()
        except (ImportError, RuntimeError, OSError, ValueError) as error:
            self.camera.close()
            self.camera = None
            self.camera_reason = "相机初始化失败 " + type(error).__name__
        self.reason = ""
        t = threading.Thread(target=self._spin, daemon=True)
        self.threads.append(t)
        t.start()

    def start_pair_clock(self):
        from discover.srv import MotionControl
        from rclpy import create_node

        if self.control or self.pair_clock is not None:
            raise ValueError("左臂校时须在控制初始化前启动")
        node = create_node(
            "xw5800_panel_clock_readonly",
            context=self.context,
            use_global_arguments=False,
            enable_rosout=False,
            start_parameter_services=False,
            enable_logger_service=False,
        )
        self.clock_node = node
        client = node.create_client(MotionControl, arm_time.SERVICE)
        with self._lock:
            self.pair_clock = arm_time.ArmTime()
            self.joint_clocks = {k: arm_time.JointTime(k) for k in ("hand", "torso")}
            self.samples.clear()
            self.previous.clear()
            self.origin = None
        thread = threading.Thread(target=self._observe_clock, args=(node, client, MotionControl), daemon=True)
        self.threads.append(thread)
        thread.start()

        thread = threading.Thread(target=self._torso_clock, daemon=True)
        self.threads.append(thread)
        thread.start()

    def _reject_joint(self, key, reason):
        self.joint_clocks[key].reset(reason)
        self.samples.pop(key, None)
        self.previous.pop(key, None)
        self.errors[key] = reason

    def _commit_joint(self, key, probe):
        clock = self.joint_clocks[key]
        try:
            clock.advance(probe)
            now = time.monotonic()
            info, row = clock.snapshot(arm_time.raw_ns(), time.time_ns())
            if not row:
                self.samples.pop(key, None)
                self.previous.pop(key, None)
                self.errors[key] = info["reason"]
                return
            if self.preview:
                self.errors.pop(key, None)
                return
            if info["preview_only"]:
                self.errors[key] = "缺少 G3 独立同步误差上界，不能确认静止"
                return
            values, frame = row
            stamp = now - info["age_ms"][1] / 1000
            if stamp <= self.samples.get(key, (0,))[0]:
                raise ValueError("测量时间未前进")
            if key in self.samples:
                self.previous[key] = self.samples[key]
            self.samples[key] = stamp, values
            self.frames[key] = frame
            self.errors.pop(key, None)
        except ValueError as exc:
            self._reject_joint(key, str(exc))

    def _torso_clock(self):
        profile = os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"]
        env = dict(
            PATH="/usr/bin:/bin",
            LANG="C.UTF-8",
            FASTRTPS_DEFAULT_PROFILES_FILE=profile,
            FASTDDS_DEFAULT_PROFILES_FILE=profile,
        )
        args = ["/usr/bin/python3", "-IBS", str(Path(__file__).with_name("torso_time.py")), *self.link]
        try:
            with subprocess.Popen(args, env=env, stdin=subprocess.PIPE, stdout=subprocess.PIPE) as proc:
                try:
                    while not self.quit.wait(arm_time.PERIOD_NS / 1e9):
                        torso_count = self.clock_node.count_publishers(TOPICS["torso"])
                        if torso_count != 1:
                            with self._lock:
                                self._reject_joint("torso", f"腰膝发布者 {torso_count}，要求 1")
                            continue
                        proc.stdin.write(b"status\n")
                        proc.stdin.flush()
                        if not select.select([proc.stdout], [], [], 1.0)[0]:
                            raise RuntimeError("腰膝校时进程超时")
                        line = proc.stdout.readline()
                        if not line:
                            raise RuntimeError("腰膝校时中断，请核对本机 Cora 和管理端")
                        with self._lock:
                            if line.startswith(b"failed "):
                                self._reject_joint("torso", line.decode().strip()[7:])
                            elif line == b"discovering\n":
                                self._reject_joint("torso", "等待管理端回复通道发现")
                            elif line == b"missing\n":
                                self._reject_joint("torso", "等待唯一腰膝管理端")
                            else:
                                self._commit_joint("torso", arm_time.Probe(*json.loads(line)))
                finally:
                    proc.stdin.close()
                    try:
                        proc.wait(timeout=0.5)
                    except subprocess.TimeoutExpired:
                        proc.terminate()
        except (OSError, RuntimeError, ValueError, TypeError) as exc:
            with self._lock:
                self._reject_joint("torso", str(exc))

    def _commit_pair(self, probe):
        self.pair_clock.advance(probe)
        if self.preview:
            return
        now = time.monotonic()
        info, pair = self.pair_clock.snapshot(arm_time.raw_ns(), time.time_ns())
        if pair is None:
            self._clear_pair()
            return
        joints, pose, frame = pair
        stamp = now - info["age_ms"][1] / 1000
        if not self.pose_frame_ok(frame) or stamp <= self.samples.get("arm", (0,))[0]:
            raise ValueError("校时后坐标系不符或测量时间未前进")
        for key, value in (("arm", joints), ("pose", pose)):
            if key in self.samples:
                self.previous[key] = self.samples[key]
            self.samples[key] = stamp, value
        self.frames["pose"] = frame

    def pose_frame_ok(self, frame):
        return frame == self.pose_source or ((self.preview or self.bench) and frame == "base_link")

    def _clear_pair(self):
        for key in ("arm", "pose"):
            self.samples.pop(key, None)
            self.previous.pop(key, None)
        self.arm_clocks.clear()
        self.origin = None

    def _observe_clock(self, node, client, service):
        from live_start import route

        while not self.quit.wait(arm_time.PERIOD_NS / 1e9):
            try:
                if route() != self.link:
                    raise RuntimeError("专网路径变更")
                arm_count = node.count_publishers(TOPICS["arm"])
                pose_count = node.count_publishers(TOPICS["pose"])
                if arm_count != 1 or pose_count != 1:
                    raise ValueError(f"左臂发布者 {arm_count}，末端发布者 {pose_count}，各要求 1")
                probe = arm_time.query(node, client, service)
                with self._lock:
                    self._commit_pair(probe)
                    self._commit_joint("hand", probe)
            except (ValueError, RuntimeError, OSError, TypeError, AttributeError) as exc:
                with self._lock:
                    self._reject_joint("hand", str(exc))
                    self.pair_clock.reset(str(exc))
                    self._clear_pair()
                if not isinstance(exc, ValueError):
                    return
                self.quit.wait(0.2)

    def _spin(self):
        while not self.quit.is_set() and self.context.ok():
            self.executor.spin_once(timeout_sec=0.05)

    def _curve_tactile(self, finger, msg):
        try:
            pressures = parse_tactile_pressure(msg)
        except (ValueError, TypeError) as exc:
            self.curve_errors[TACTILE_TOPICS[finger]] = str(exc)
            return
        self.curve_errors.pop(TACTILE_TOPICS[finger], None)
        self.curves.record_tactile(finger, pressures, time.monotonic())

    def _curve_imu(self, msg):
        av, la = msg.angular_velocity, msg.linear_acceleration
        self.curves.record_imu((av.x, av.y, av.z), (la.x, la.y, la.z), time.monotonic())

    def receive(self, key, msg, info):
        rejection = None
        try:
            stamp = msg.header.stamp
            source = stamp.sec * 1_000_000_000 + stamp.nanosec
            rx = info["received_timestamp"] if isinstance(info, dict) else info.received_timestamp
            now_ns = time.monotonic_ns()
            now = time.time_ns()
            paired = self.pair_clock is not None and key in ("arm", "pose") and not self.bench
            valid_time = (
                0 < rx <= now and now - rx <= 250_000_000
                if self.bench
                else 0 < rx <= now
                and now - rx <= 250_000_000
                and source > 0
                and 0 <= stamp.nanosec < 1_000_000_000
            )
            if not valid_time or (
                not self.bench
                and not paired
                and key not in self.joint_clocks
                and (source > rx or now - source > 250_000_000)
            ):
                rejection = ("clock", rx - source)
                raise ValueError(
                    f"时钟异常，接收减源戳 {(rx - source) / 1e6:.1f} ms，源戳龄 {(now - source) / 1e6:.1f} ms"
                )
            if not self.bench:
                step_ns = source - self.latest_stamp.get(key, 0)
                if step_ns <= 0:
                    rejection = ("duplicate" if step_ns == 0 else "rollback", step_ns)
                    raise ValueError("反馈源戳重复" if step_ns == 0 else "反馈源戳倒退")
            if key == "pose":
                # In manual mode only the explicitly reviewed source is eligible for FK verification.
                frame = msg.header.frame_id
                if not self.pose_frame_ok(frame):
                    raise ValueError(f"坐标系不符 {frame[:48]!r}")
                p, q = msg.pose.position, msg.pose.orientation
                values = (p.x, p.y, p.z, *_unit((q.x, q.y, q.z, q.w)))
            else:
                names = {"arm": ARM_NAMES, "hand": G3, "torso": PAIR}[key]
                if tuple(msg.name) != names or len(msg.position) != len(names):
                    raise ValueError(f"关节槽序不符，位置数 {len(msg.position)}，首项 {str(msg.name[:1])[:48]}")
                values = tuple(float(x) for x in msg.position)
            if not all(math.isfinite(x) for x in values):
                raise ValueError("反馈含非有限值")
            if key == "arm":
                self.curves.record_arm(
                    msg.position,
                    getattr(msg, "velocity", ()),
                    getattr(msg, "effort", ()),
                    time.monotonic(),
                )
            elif key == "hand":
                self.curves.record_hand(msg.position, time.monotonic())
            if self.node is not None:
                count = self.node.count_publishers(TOPICS[key])
                if count != 1:
                    raise ValueError(f"发布者数量 {count}，要求 1")
            with self._lock:
                if self.bench:
                    # Bench trusts the live DDS messages and uses local receipt time, not the robot clock.
                    self.latest_stamp[key] = source
                    if key in self.samples:
                        self.previous[key] = self.samples[key]
                    if key == "pose" and self.frames.get(key) != msg.header.frame_id:
                        self.origin = None
                    self.frames[key] = msg.header.frame_id
                    self.errors.pop(key, None)
                    self.samples[key] = (now_ns * 1e-9, values)
                    return
                if key in self.joint_clocks:
                    sent = info["source_timestamp"] if isinstance(info, dict) else info.source_timestamp
                    self.joint_clocks[key].add(source, sent, rx, values, msg.header.frame_id)
                    self.latest_stamp[key] = source
                    return
                if paired:
                    sent = info["source_timestamp"] if isinstance(info, dict) else info.source_timestamp
                    self.pair_clock.add(key, source, sent, rx, values, msg.header.frame_id)
                    if not self.preview and key == "arm":
                        self.arm_clocks.append((now_ns, source - now_ns))
                    self.latest_stamp[key] = source
                    self.errors.pop(key, None)
                    return
                self.latest_stamp[key] = source
                if key == "arm":
                    self.arm_clocks.append((now_ns, source - now_ns))
                if key in self.samples:
                    self.previous[key] = self.samples[key]
                if key == "pose" and self.frames.get(key) != msg.header.frame_id:
                    self.origin = None
                self.frames[key] = msg.header.frame_id
                self.errors.pop(key, None)
                self.samples[key] = ((now_ns - (now - source)) * 1e-9, values)
        except (AttributeError, ValueError, KeyError, TypeError, OverflowError) as error:
            with self._lock:
                if key in self.joint_clocks:
                    self._reject_joint(key, str(error))
                if not self.bench and self.pair_clock is not None and key in ("arm", "pose"):
                    self.pair_clock.reset(str(error))
                    self._clear_pair()
                if rejection and self.preview:
                    # Replace the whole record so a previously returned snapshot remains stable.
                    kind, delta_ns = rejection
                    counters = self.stamp_rejects[key]
                    counters[kind] = {
                        "count": counters.get(kind, {}).get("count", 0) + 1,
                        "at_ns": now,
                        "delta_ns": delta_ns,
                        "source_age_ns": now - source,
                    }
                if key == "arm":
                    self.arm_clocks.clear()
                self.samples.pop(key, None)
                self.previous.pop(key, None)
                self.errors[key] = str(error) if type(error) is ValueError else "消息格式错误"

    def arm_clock_ns(self):
        # MotionLink uses the least delayed arm sample to estimate the robot's clock.
        with self._lock:
            now_ns = time.monotonic_ns()
            if "arm" not in self.samples or not 0 <= now_ns * 1e-9 - self.samples["arm"][0] <= FRESH:
                raise ValueError("机械臂时钟反馈缺失或过期")
            return now_ns + max(offset for t, offset in self.arm_clocks if 0 <= now_ns - t <= 250_000_000)

    def _status(self, service):
        if service not in ("/motion/status", "/control/manager"):
            raise ValueError("未知服务")
        client = self.clients[service]
        if not client.service_is_ready() or self.node.count_services(service) != 1:
            raise ValueError("状态服务不可用或不唯一")
        req = self.request_type()
        req.request_id = ""
        req.arguments_json = "{}" if service == "/motion/status" else '{"action":"status","value":""}'
        done = threading.Event()
        future = client.call_async(req)
        future.add_done_callback(lambda _: done.set())
        if not done.wait(0.4):
            future.cancel()
            raise TimeoutError("状态超时")
        res = future.result()
        if res is None or res.status_code != 200:
            raise ValueError("状态请求未确认")
        return json.loads(res.result_json)

    def snapshot(self):
        why = self.reason
        state = empty(why or "只读反馈，未验证的运动轴已锁定")
        with self._lock:
            if self.preview:
                state["stamp_diagnostics"] = {
                    "epoch_ns": self.stamp_epoch_ns,
                    "channels": {k: dict(items) for k, items in self.stamp_rejects.items()},
                }
            now = time.monotonic()
            valid = {k: (t, v) for k, (t, v) in self.samples.items() if 0 <= now - t <= FRESH}
            if self.preview and self.pair_clock is not None:
                valid.pop("arm", None)
                valid.pop("pose", None)
                info, pair = self.pair_clock.snapshot(arm_time.raw_ns(), time.time_ns())
                state["stamp_diagnostics"]["arm_clock"] = info
                if pair is not None:
                    joints, pose, actual_frame = pair
                    if self.frames.get("pose") != actual_frame:
                        self.origin = None
                    self.frames["pose"] = actual_frame
                    stamp = now - info["age_ms"][1] / 1000
                    valid.update(arm=(stamp, joints), pose=(stamp, pose))
                else:
                    why = "左臂校时 · " + info["reason"]
                for key, clock in self.joint_clocks.items():
                    info, row = clock.snapshot(arm_time.raw_ns(), time.time_ns())
                    state["stamp_diagnostics"][key + "_clock"] = info
                    if row is None:
                        self.errors[key] = info["reason"]
                    else:
                        valid[key] = (now - info["age_ms"][1] / 1000, row[0])
            missing = [
                f"{label} · {self.errors.get(k, '已过期' if k in self.samples else '未收到')}"
                for k, label in LABELS.items()
                if k not in valid
            ]
            frame = self.frames.get("pose")
            if (
                self.origin is None
                and "pose" in valid
                and "arm" in valid
                and abs(valid["pose"][0] - valid["arm"][0]) <= 0.03
            ):
                self.origin = valid["pose"][1]
            origin = self.origin
        if frame:
            state["frame"] = frame
        if valid:
            state["age_ms"] = round(1000 * max(now - t for t, v in valid.values()), 2)
        if "pose" in valid and origin is not None:
            try:
                state["arm"] = _relative(valid["pose"][1], origin)
            except ValueError:
                state["reason"] = "末端姿态异常"
        if "arm" in valid:
            state["arm_joints"] = list(valid["arm"][1])
        if "hand" in valid:
            state["hand_rad"] = list(valid["hand"][1])
        if "torso" in valid:
            state["torso"] = [math.degrees(x) for x in reversed(valid["torso"][1])]
        if not why:
            if "pose" in valid and "arm" in valid and origin is None:
                skew_ms = 1000 * abs(valid["pose"][0] - valid["arm"][0])
                missing.append(f"末端与关节相差 {skew_ms:.1f} ms，等待 30 ms 内配对")
            if missing:
                state["reason"] = "；".join(missing)
            elif self.preview and state["arm"] is not None:
                state["reason"] = f"只读预览 · 末端相对位姿 {frame} · 动作锁定"
        if why and self.pair_clock is not None:
            state["reason"] = why
        elif self.preview and self.pair_clock is not None and state["arm"] is not None:
            state["reason"] = "只读 · 左臂同戳配对，时延按上界计算 · " + state["reason"]
        if self.preview and "hand" in self.joint_clocks and "hand" in valid:
            state["reason"] += " · 左手时延为估算，仅供预览"
        if self.camera_reason:
            state["reason"] += "；" + self.camera_reason
        state["cameras"].update({v: self.latest_frame(v) is not None for v in ("head", "wrist")})
        if self.camera is not None and hasattr(self.camera, "status"):
            state["camera_status"] = self.camera.status()
            for v in ("head", "wrist"):
                state["cameras"][v] &= state["camera_status"][v]["ready"] is True
        if self.control is not None:
            self.control.decorate(state)
        return state

    def latest_frame(self, view):
        return self.camera.latest(view) if self.camera and view in ("head", "wrist") else None

    def curve_catalog(self):
        return self.curves.catalog()

    def curve_history(self, series, window):
        return self.curves.history(series, window)

    def close(self):
        self.quit.set()
        if self.control is not None:
            self.control.close()
        for thread in self.threads:
            thread.join(2)
        if self.camera:
            self.camera.close()
        if self.executor:
            self.executor.shutdown(timeout_sec=1)
        if getattr(self, "clock_node", None):
            self.clock_node.destroy_node()
            self.clock_node = None
        if self.node:
            self.node.destroy_node()
        if self.context:
            self.context.try_shutdown()
        self.context = self.node = self.executor = self.camera = None
        self.profiles.close()
        with self._lock:
            self.samples.clear()
            self.arm_clocks.clear()
