"""Control 0.5.20 service and packet adapter. Not selected by serve-live without site interlocks.
No module import initializes an SDK, creates a participant or starts an operation.
"""

import json
import math
import time

from live_backend import ARM_NAMES
from step_geometry import G3, require


class ControlPort:
    def __init__(self, bridge, exclusive, path_safe):
        self.bridge = bridge
        self.exclusive = exclusive
        self.path_safe = path_safe
        self.arm = self.hand = None
        self.last_stamp = 0
        self.state = None
        self.bounds = None
        self.lease = None

    def _rpc(self, action, value):
        # MotionControl request wire. Never retry an ambiguous response.
        bridge = self.bridge
        client = bridge.clients["/control/manager"]
        require(client.service_is_ready() and bridge.node.count_services("/control/manager") == 1, "控制服务不唯一")
        req = bridge.request_type()
        req.request_id = ""
        req.arguments_json = json.dumps({"action": action, "value": value})
        import threading

        event = threading.Event()
        future = client.call_async(req)
        future.add_done_callback(lambda _: event.set())
        if not event.wait(0.2):
            future.cancel()
            raise TimeoutError("Control 应答超时，禁止补发")
        response = future.result()
        require(response.status_code == 200, "Control 请求未确认")
        payload = json.loads(response.result_json)
        require(payload.get("success") is True, "Control 未接纳请求")
        return payload["value"]

    def control(self, action, value):
        require(action in ("acquire", "stop"), "非单步协议")
        if action == "acquire":
            require(
                self.lease is None and self.exclusive() is True and self.arm is not None and self.hand is not None,
                "排他条件未就绪",
            )
            value = json.loads(value)
            require(
                value["owner"].startswith("model:panel-")
                and value["command_timeout_ms"] == 500
                and value["interpolation"] == "bspline",
                "非面板租约",
            )
            generation = self._rpc(action, json.dumps(value))
            require(
                type(generation) is str and generation.isascii() and generation.isdecimal() and int(generation) > 0,
                "无效控制代号",
            )
            self.lease = (value["owner"], generation)
            return generation
        require(self.lease is not None and value == self.lease[1], "禁止停止本次租约以外的代号")
        fields = self.control_fields()
        require((fields["owner"], fields["generation"]) == self.lease, "控制权已变化")
        result = self._rpc(action, value)
        self.lease = None
        return result

    def control_fields(self):
        body = self.bridge._status("/control/manager")
        require(body.get("success") is True, "读取控制权失败")
        pairs = [x.split("=", 1) for x in body["value"].split() if "=" in x]
        require(len(dict(pairs)) == len(pairs), "控制权字段重复")
        return dict(pairs)

    def preflight(self):
        require(self.exclusive(), "未确认策略及腰膝互斥")
        limits = json.loads(self._rpc("joint_limits", ""))["joints"]
        mapping = {item["name"]: item for item in limits}
        require(len(mapping) == len(limits), "限位表重复")
        self.bounds = [(mapping[k]["min"], mapping[k]["max"]) for k in ARM_NAMES]
        require(all(math.isfinite(lo) and math.isfinite(hi) and lo < hi for lo, hi in self.bounds), "现场限位无效")
        return self.bridge._status("/motion/status"), self.bridge._status("/control/manager")

    def prepare(self):
        # Only an externally verified interlock may create the command channels.
        require(self.exclusive() is True, "缺少站点互斥")
        from discover.srv import MotionControl
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        from rclpy.qos import QoSProfile, ReliabilityPolicy

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.types = (JointState, JointTrajectory, JointTrajectoryPoint)
        node = self.bridge.node
        self.bridge.request_type = MotionControl.Request
        self.bridge.clients = {s: node.create_client(MotionControl, s) for s in ("/motion/status", "/control/manager")}
        self.arm = node.create_publisher(JointState, "/control/left/arm/joint_command", qos)
        self.hand = node.create_publisher(JointTrajectory, "/control/left/hand/joint_trajectory", qos)
        self.reader = node.create_subscription(String, "/control/controller_state", self.observe, qos)

    def observe(self, msg):
        self.state = None
        body = json.loads(msg.data)
        require(type(body) is dict, "控制器反馈格式错误")
        self.state = body | dict(stamp=time.monotonic())

    def controller(self):
        return self.state

    def feedback(self):
        import numpy as np

        with self.bridge._lock:
            rows = self.bridge.samples.copy()
        now = time.monotonic()
        require(
            set(rows) == {"arm", "hand", "pose", "torso"} and all(0 <= now - t <= 0.25 for t, _ in rows.values()),
            "反馈缺失或超时",
        )
        require(abs(rows["arm"][0] - rows["pose"][0]) <= 0.03, "臂与末端时标不一致")
        return dict(
            names=ARM_NAMES,
            hand_names=G3,
            stamp=min(t for t, _ in rows.values()),
            frame="left_base_link",
            q=np.asarray(rows["arm"][1]),
            hand=np.asarray(rows["hand"][1]),
            pose=np.asarray(rows["pose"][1]),
            bounds=self.bounds,
        )

    def send(self, generation, q, hand):
        require(
            self.exclusive() is True
            and self.arm.get_subscription_count() == 1
            and self.hand.get_subscription_count() == 1,
            "命令接收者或互斥状态变化",
        )
        require(self.lease is not None and generation == self.lease[1], "控制代号不属于本次租约")
        # The synchronized source clock is verified by the site interlock.
        stamp = time.time_ns() + 40_000_000
        require(stamp > self.last_stamp, "时钟倒退")
        self.last_stamp = stamp
        js, trajectory, point = self.types
        msg = js()
        msg.header.frame_id = "gen:" + generation
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
        msg.name = list(ARM_NAMES)
        msg.position = q.tolist()
        self.arm.publish(msg)
        if hand is not None:
            require(self.exclusive() is True, "手指发布前互斥丢失")
            command = trajectory()
            command.header = msg.header
            command.joint_names = list(G3)
            target = point()
            target.positions = hand.tolist()
            command.points = [target]
            self.hand.publish(command)
