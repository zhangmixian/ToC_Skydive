"""Station gates and single-operation executor for the local panel. No device access on import."""

from __future__ import annotations

from dataclasses import dataclass
import arm_time
import hashlib
import http.client
import json
import math
import os
from pathlib import Path
import re
import secrets
import threading
import time

from field_evidence import HAND_TOPIC, MOVE, delta, review
from live_backend import ARM_NAMES, BLOCKERS, check_status, verify_math
from live_step import BENCH_MAX_JOINT_CHANGE_RAD, MAX_JOINT_CHANGE_RAD, Planner, Unconfirmed
from panel import ARM, HAND, increment
from panel_server import unique_keys
from step_geometry import G3, HAND_MAX, require

SITE = Path(__file__).with_name("station-calibration.json")
MANAGER = "/control/manager"
STATUS = "/motion/status"
OP = "/motion/operation"
CONTROLLER = "/control/controller_state"
NAMES = ("pose", "arm", "hand", "torso")
ARM_GATEWAY = os.environ.get("XW5800_ARM_GATEWAY", "192.168.25.201:8767")
HAND_RESET_POSITION = (1.1590, 0.4028, 0.2826, 0.3470)  # thumb, index tip, index base, middle


def duration_retry_ms(message, current_ms):
    match = re.search(r"needs at least ([0-9]+(?:\.[0-9]+)?)", str(message or ""))
    if match:
        needed = math.ceil(float(match.group(1)) * 1000) + 150
        return min(max(needed, current_ms + 100), 600000)
    return min(max(current_ms * 2, 1000), 600000)


GATEWAY_METHODS = {
    STATUS: "motion/status",
    MANAGER: "control/manager",
    MOVE: "motion/cartesian_goal",
    OP: "motion/operation",
}


class Gateway:
    """Robot HTTP Gateway v2 client, matching Robot Viewer's control channel."""

    def __init__(self, address=None):
        host, sep, port = (address or ARM_GATEWAY).rpartition(":")
        require(bool(host) and bool(sep) and port.isdecimal() and 0 < int(port) < 65536, "机械臂板网关地址无效")
        self.host, self.port = host, int(port)
        self.interfaces_cache = None
        self.interfaces_at = 0.0

    def call(self, method, params, *, timeout=8.0, retry_busy=False):
        body = json.dumps({"jsonrpc": "2.0", "id": 1, "method": method, "params": params}, allow_nan=False)
        attempts = 3 if retry_busy else 1
        for attempt in range(attempts):
            conn = http.client.HTTPConnection(self.host, self.port, timeout=timeout)
            try:
                conn.request("POST", "/api/v2/rpc", body, {"Content-Type": "application/json"})
                response = conn.getresponse()
                raw, status = response.read(), response.status
            finally:
                conn.close()
            if status == 503:
                try:
                    busy = json.loads(raw).get("error", {}).get("code") == "SERVER_BUSY"
                except (ValueError, AttributeError):
                    busy = False
                if busy and attempt + 1 < attempts:
                    time.sleep(0.3 * (attempt + 1))
                    continue
                raise RuntimeError("控制网关忙，稍后再试")
            if status != 200:
                raise RuntimeError(f"控制网关返回 {status}")
            try:
                data = json.loads(raw, object_pairs_hook=unique_keys)
            except ValueError as exc:
                raise RuntimeError("控制网关响应不是 JSON") from exc
            require(
                isinstance(data, dict) and data.get("jsonrpc") == "2.0" and data.get("id") == 1,
                "控制网关响应与请求不匹配",
            )
            if "error" in data:
                error = data["error"]
                message = error.get("message") if isinstance(error, dict) else error
                raise RuntimeError(str(message or "控制网关错误"))
            require("result" in data, "控制网关缺少 result")
            return data["result"]
        raise RuntimeError("控制网关忙，稍后再试")

    def _motion_error(self, method, result):
        reason = result.get("reason") if isinstance(result, dict) else ""
        value = result.get("value") if isinstance(result, dict) else None
        message = ""
        if isinstance(value, str) and value:
            try:
                item = json.loads(value, object_pairs_hook=unique_keys)
            except ValueError:
                item = None
            if isinstance(item, dict):
                message = str(item.get("message") or item.get("error") or "")
            else:
                message = value[:120]
        return f"{method}: {reason or '拒绝'}" + (f" · {message}" if message else "")

    def motion(self, method, request, *, read=False):
        result = self.call(
            method,
            {"value": json.dumps(request, allow_nan=False)},
            timeout=8.0,
            retry_busy=read,
        )
        if not isinstance(result, dict) or result.get("success") is not True:
            raise RuntimeError(self._motion_error(method, result))
        value = result.get("value")
        if not isinstance(value, str) or not value:
            raise RuntimeError(f"{method}: 缺少回复内容")
        try:
            payload = json.loads(value, object_pairs_hook=unique_keys)
        except ValueError as exc:
            raise RuntimeError(f"{method}: 回复不是 JSON") from exc
        require(isinstance(payload, dict), f"{method}: 回复格式不符")
        return payload

    def manager(self, action, value):
        read = action in ("status", "joint_limits")
        result = self.call(
            "control/manager",
            {"action": action, "value": value},
            timeout=8.0,
            retry_busy=read,
        )
        require(isinstance(result, dict), "Control 网关回复格式不符")
        return result

    def available(self, method):
        now = time.monotonic()
        if self.interfaces_cache is None or now - self.interfaces_at > 2.0:
            conn = http.client.HTTPConnection(self.host, self.port, timeout=5.0)
            try:
                conn.request("GET", "/api/v2/interfaces")
                response = conn.getresponse()
                raw, status = response.read(), response.status
            finally:
                conn.close()
            require(status == 200, f"控制网关接口清单返回 {status}")
            try:
                data = json.loads(raw, object_pairs_hook=unique_keys)
            except ValueError as exc:
                raise RuntimeError("控制网关接口清单不是 JSON") from exc
            require(isinstance(data, dict) and isinstance(data.get("interfaces"), list), "控制网关接口清单格式不符")
            self.interfaces_cache = {
                item["name"]: item.get("available") is True
                for item in data["interfaces"]
                if isinstance(item, dict) and item.get("type") == "dds_rpc" and isinstance(item.get("name"), str)
            }
            self.interfaces_at = now
        return self.interfaces_cache.get(method) is True


@dataclass(frozen=True)
class Approval:
    motion_instance: str
    contract: str
    collision_model: str
    hand_model: str | None
    posture: tuple | None
    tolerance: tuple | None
    limits: tuple | None
    site_sha256: str

    def check_status(self, motion, control):
        require(
            motion.get("instance_id") == self.motion_instance
            and motion.get("interface_version") == 2
            and fields(control).get("contract") == self.contract,
            "工位 Motion 实例、接口或 Control 限位合同变化",
        )

    def check_collision(self, motion):
        collision = motion["collision"]
        require(
            collision["self_collision"] == "whole_body"
            and collision["model_hash"] == self.collision_model
            and collision["body"]["known"] is True,
            "整机碰撞模型或腰膝状态未经确认",
        )

    def check_posture(self, torso):
        require(
            all(abs(x - y) <= limit for x, y, limit in zip(torso, self.posture, self.tolerance, strict=True)),
            "当前膝腰姿态不在受审姿态范围内",
        )

    def check_hand(self, hand):
        require(
            all(lo <= angle <= hi - 0.02 for angle, (lo, hi) in zip(hand, self.limits, strict=True)),
            "手指超出独立实测限位",
        )


def checked_record(doc, group):
    # The manual approval pins a specific witness manifest, never just a displayed time.
    digest = doc[group]["review_sha256"]
    require(type(digest) is str and len(digest) == 64, "未登记独立验收清单摘要")
    record = review(SITE.parent / "evidence" / group, group, expected_sha256=digest)
    manifest = record["manifest"]
    for key in ("station", "motion_instance", "contract", "collision_model"):
        require(type(doc[key]) is str and doc[key].strip() and doc[key] == manifest[key], "工位或验收版本不符 " + key)
    require(manifest["pose_source"] == doc.get("pose_source", "left_base_link"), "验收末端来源不符")
    return record


def calibration():
    """The arm always uses its own base axes. Only G3 uses calibrated strokes."""
    blocked = BLOCKERS.copy()
    blocked["arm"] = "缺少工位记录及末端目标停止、断链制动验收"
    blocked["hand"] = "缺少本站 G3 开闭实测及独占停稳验收"
    if not SITE.exists():
        return None, None, blocked, None, "left_base_link"
    st = SITE.lstat()
    require(
        SITE.is_file()
        and not SITE.is_symlink()
        and st.st_uid == os.getuid()
        and not st.st_mode & 0o077
        and st.st_size < 4096,
        "标定文件须为本人私有普通文件",
    )
    content = SITE.read_bytes()
    doc = json.loads(content, object_pairs_hook=unique_keys)
    require(
        doc["control"] == "0.5.20"
        and doc["frame"] == "left_base_link"
        and tuple(doc["arm_names"]) == ARM_NAMES
        and tuple(doc["hand_names"]) == G3,
        "标定工位或代次不符",
    )
    require(type(doc["review"]) is str and doc["review"].strip(), "缺少工位验收记录")
    basis = strokes = posture = tolerance = bounds = model = None
    if "arm" in doc:
        arm = doc["arm"]
        require("left_base_q_panel_xyzw" not in arm, "旧方向映射不适用于基座轴点动")
        basis = (0.0, 0.0, 0.0, 1.0)
        require(
            type(arm["disconnect_stop_ms"]) in (float, int)
            and 0 < arm["disconnect_stop_ms"] <= 500
            and type(arm["motion_review"]) is str
            and arm["motion_review"].strip(),
            "缺少规划碰撞及独立失联刹停实测",
        )
        record = checked_record(doc, "arm")
        require(
            arm["disconnect_stop_ms"] == record["elapsed_ns"]["disconnect"] / 1e6,
            "断链时间与独立验收不符",
        )
        posture = tuple(record["posture"]["torso_knee_waist_rad"])
        tolerance = tuple(record["posture"]["torso_tolerance_rad"])
        del blocked["arm"]
    if "hand" in doc:
        hand = doc["hand"]
        require(type(hand["hold_review"]) is str and hand["hold_review"].strip(), "缺少手部按代号保持及停稳验收")
        strokes = tuple(tuple(hand[k]) for k in ("open_rad", "closed_rad"))
        require(all(len(row) == 4 for row in strokes), "手行程须为四槽")
        for op, cl, hi in zip(*strokes, HAND_MAX, strict=True):
            require(
                all(type(x) in (float, int) and 0 <= x <= hi - 0.02 for x in (op, cl)) and abs(op - cl) > 0.02,
                "手行程与安全边界冲突",
            )
        record = checked_record(doc, "hand")
        require(strokes == record["strokes"], "手行程与独立验收不符")
        limits = record["limits"]
        bounds = tuple(zip(limits["min_rad"], limits["max_rad"], strict=True))
        model = record["manifest"]["hand_model"]
        require(type(model) is str and model.strip(), "缺少手型确认")
        del blocked["hand"]
    source = doc.get("pose_source", "left_base_link")
    require(source in ("left_base_link", "base_link"), "未知的末端来源坐标系")
    approval = Approval(
        doc["motion_instance"],
        doc["contract"],
        doc["collision_model"],
        model,
        posture,
        tolerance,
        bounds,
        hashlib.sha256(content).hexdigest(),
    )
    return basis, strokes, blocked, approval, source


def fields(body):
    require(body.get("success") is True and type(body.get("value")) is str, "Control 未确认")
    pairs = [word.split("=", 1) for word in body["value"].split() if "=" in word]
    require(len(pairs) == len(dict(pairs)), "Control 状态重复")
    return dict(pairs)


def free(motion, control, *, bench=False):
    current = motion.get("current")
    if current == {}:
        motion = motion | {"current": None}
    check_status(motion, control, allow_failed=bench)
    require((motion.get("takeover") or {}).get("phase") == "idle", "缺少交接空闲确认")


def standby(status, released):
    # Control's stream metrics retain their generation after the actual owner releases.
    if status["owner"] not in ("none", "-") or status.get("mode", "standby") != "standby":
        return False
    generation = str(status["generation"])
    return generation == "0" or (
        status.get("mode") == "standby"
        and generation.isascii()
        and generation.isdecimal()
        and int(generation) > 0
        and generation == released
    )


def stroke_match(motion, strokes):
    import hand_model

    entry = motion["hand_tune"]["grip_hand"]["left"]
    for name, expected in zip(("open_position", "closed_position"), strokes, strict=True):
        raw = entry[name]
        require(len(raw) == 4 and all(type(x) in (int, float) and math.isfinite(x) for x in raw), "手部配置无效")
        require(delta(hand_model.grip_to_slots(raw), expected) <= 0.005, "在线 G3 标定与本站实测不一致")


class Station:
    def __init__(self, bridge, *, bench=False):
        self.b = bridge
        self.bench = bench
        self.joint_limit = BENCH_MAX_JOINT_CHANGE_RAD if bench else MAX_JOINT_CHANGE_RAD
        self.lock = threading.Lock()
        self.fault = False
        self.rest_ack = False
        self.stop = threading.Event()
        self.link_lost = False
        self.blocked = BLOCKERS.copy()
        self.thread = None
        self.report = (0.0, [], BLOCKERS.copy(), "等待准入检查")
        self.controller = None
        self.publisher = None
        self.last_controller_rx = 0
        self.operation = None
        self.generation = None
        self.owner = None
        self.hand_type = None
        self.last_ns = 0
        self.released = None
        self.gateway = None
        self.contract_cache = None
        self.bench_strokes = None

    def start(self):
        try:
            if self.bench:
                self.reviewed = None
                basis, strokes = (0.0, 0.0, 0.0, 1.0), None
                self.blocked = {}
                self.approval = None
            else:
                self.reviewed = calibration()
                basis, strokes, self.blocked, self.approval, self.b.pose_source = self.reviewed
                if basis is None and strokes is None:
                    self.report = (0.0, [], self.blocked, "未登记本站运动保护和停稳验收")
                    return
            verify_math()
            self.plan = Planner(basis, strokes)
            self.setup()
        except Exception as exc:
            self.report = (0.0, [], BLOCKERS.copy(), "准入初始化失败 " + type(exc).__name__)
            return
        self.thread = threading.Thread(target=self.watch, daemon=True)
        self.thread.start()

    def setup(self):
        from std_msgs.msg import String
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState

        self.hand_type = JointState
        node = self.b.node
        if self.bench:
            self.gateway = Gateway()
        else:
            from discover.srv import MotionControl

            self.request = MotionControl.Request
            self.clients = {key: node.create_client(MotionControl, key) for key in (STATUS, MANAGER, MOVE, OP)}
            require(all(c.srv_name == k for k, c in self.clients.items()), "服务重映射")
        self.reader = node.create_subscription(String, CONTROLLER, self.observe, qos_profile_sensor_data)
        require(self.reader.topic_name == CONTROLLER, "控制器反馈被重映射")

    def close(self):
        self.stop.set()
        if self.thread:
            self.thread.join(1)

    def observe(self, msg, info):
        try:
            rx = info["received_timestamp"] if isinstance(info, dict) else info.received_timestamp
            now = time.time_ns()
            require(type(rx) is int and self.last_controller_rx < rx and 0 <= now - rx < 150_000_000, "控制状态延迟")
            body = json.loads(msg.data, object_pairs_hook=unique_keys)
            require(type(body) is dict and self.b.node.count_publishers(CONTROLLER) == 1, "控制状态来源不唯一")
            self.last_controller_rx = rx
            self.controller = time.monotonic() - (now - rx) * 1e-9, body
        except (KeyError, AttributeError, TypeError, ValueError):
            self.controller = None

    def network(self):
        from live_start import route

        # A restored route cannot establish continuity with the original DDS participant.
        if not self.link_lost:
            try:
                if route() != self.b.link:
                    self.link_lost = True
            except (RuntimeError, ValueError):
                self.link_lost = True
                raise
        require(not self.link_lost, "直连网卡或地址变化，须重新核验并重启面板")

    def rpc(self, name, args):
        self.network()
        if self.bench:
            method = GATEWAY_METHODS.get(name)
            require(method is not None, "未知服务 " + str(name))
            require(self.gateway.available(method), "服务缺失或不可用 " + name)
            if name == MANAGER:
                return self.gateway.manager(args["action"], args["value"])
            return self.gateway.motion(method, args, read=name in (STATUS, OP))
        c = self.clients[name]
        require(self.present(name), "服务缺失或不唯一 " + name)
        req = self.request()
        req.request_id = args.get("request_id", "")
        req.arguments_json = json.dumps(args, allow_nan=False)
        event = threading.Event()
        future = c.call_async(req)
        future.add_done_callback(lambda _: event.set())
        if not event.wait(0.12):
            future.cancel()
            raise TimeoutError("服务超时，禁止重发")
        res = future.result()
        require(res.status_code in ((200, 202) if name == MOVE else (200,)), "服务拒绝 " + name)
        data = json.loads(res.result_json, object_pairs_hook=unique_keys)
        require(type(data) is dict, "服务响应格式不符")
        return data

    def present(self, name):
        if self.bench:
            method = GATEWAY_METHODS.get(name)
            return method is not None and self.gateway.available(method)
        return self.clients[name].service_is_ready() and self.b.node.count_services(name) == 1

    def manager(self, action="status", value=""):
        require(action in ("status", "joint_limits", "stop", "acquire"), "未知动作")
        data = self.rpc(MANAGER, dict(action=action, value=value))
        require(data.get("success") is True, "Control 拒绝" + (f" · {data['reason']}" if data.get("reason") else ""))
        return data

    def checked_rows(self):
        b = self.b
        if self.bench:
            return b.samples.copy()
        if b.pair_clock is not None:
            info, pair = b.pair_clock.snapshot(arm_time.raw_ns(), time.time_ns())
            require(pair is not None, "左臂校时 " + info["reason"])
        for key, clock in b.joint_clocks.items():
            info, row = clock.snapshot(arm_time.raw_ns(), time.time_ns())
            require(row is not None, key + " 校时 " + info["reason"])
            require(not info["preview_only"], "缺少 G3 独立同步误差上界，不能确认静止")
        return b.samples.copy()

    def feedback(self, stationary=False):
        b = self.b
        with b._lock:
            rows = self.checked_rows()
            prev = b.previous.copy()
            frame = b.frames.get("torso")
            pose_frame = b.frames.get("pose")
            errors = b.errors.copy()
        now = time.monotonic()
        required = ("pose", "arm") if self.bench else NAMES
        for key in required:
            require(key in rows and 0 <= now - rows[key][0] <= 0.25, key + " " + errors.get(key, "反馈缺失或过期"))
        require(abs(rows["pose"][0] - rows["arm"][0]) <= 0.03, "末端与关节时间差过大")
        if self.bench:
            require(pose_frame in ("base_link", "left_base_link"), "末端坐标系未经运动核验")
        else:
            require(pose_frame == b.pose_source, "末端坐标系未经运动核验")
        # Both allowed wire labels must match the pinned left-arm chain and tool.
        np = self.plan.np
        t = self.plan.jb.fk(rows["arm"][1])
        ep, er = self.plan.pm.distance(rows["pose"][1], np.r_[t[:3, 3], self.plan.pm.R_to_quat(t[:3, :3])])
        require(ep <= 0.001 and er <= math.radians(0.3), "左臂基座与实测工具点不符")
        if not self.bench:
            require(frame == "gen:0", "腰膝代号非空闲或未知")
            for key in ("torso", "arm", "hand") if stationary else ("torso",):
                require(
                    key in prev
                    and 0 < rows[key][0] - prev[key][0] <= 0.15
                    and delta(prev[key][1], rows[key][1]) <= 0.002,
                    "未确认静止 " + key,
                )
        require(all(b.latest_frame(v) is not None for v in ("head", "wrist")), "两路画面未就绪")
        if self.bench:
            hand_row = rows.get("hand")
            hand = tuple(hand_row[1]) if hand_row is not None and 0 <= now - hand_row[0] <= 0.25 else (0.0, 0.0, 0.0, 0.0)
        else:
            hand = rows["hand"][1]
        torso = (0.0, 0.0) if self.bench else rows["torso"][1]
        return dict(
            names=ARM_NAMES,
            hand_names=G3,
            frame="left_base_link",
            stamp=min(rows[k][0] for k in required),
            q=np.asarray(rows["arm"][1]),
            hand=np.asarray(hand),
            pose=np.asarray(rows["pose"][1]),
            torso=torso,
            bounds=self.bounds,
        )

    def controller_state(self):
        row = self.controller
        require(row is not None and 0 <= time.monotonic() - row[0] < 0.2, "控制器反馈缺失或过期")
        return row[1]

    def bench_hand_config(self, motion):
        import hand_model

        entry = (motion.get("hand_tune") or {}).get("grip_hand", {}).get("left")
        require(isinstance(entry, dict), "Motion 缺少左手开闭配置")
        strokes = []
        for name in ("open_position", "closed_position"):
            raw = entry.get(name)
            require(
                isinstance(raw, list)
                and len(raw) == 4
                and all(type(x) in (int, float) and math.isfinite(x) for x in raw),
                "Motion 左手配置无效",
            )
            slots = tuple(float(x) for x in hand_model.grip_to_slots(raw))
            require(all(0 <= x <= hi for x, hi in zip(slots, HAND_MAX, strict=True)), "Motion 左手配置超限")
            strokes.append(slots)
        for op, cl in zip(*strokes, strict=True):
            require(abs(op - cl) > 0.02, "Motion 左手开闭配置重合")
        return tuple(strokes)

    def inspect(self):
        self.network()
        began = time.monotonic()
        status = self.controller_state()
        m = self.rpc(STATUS, {})
        control = self.manager()
        free(m, control, bench=self.bench)
        self.released = fields(control).get("last_release_generation")
        require(standby(status, self.released), "控制器不空闲或交还代号不符")
        if not self.bench:
            self.approval.check_status(m, control)
        if self.bench and self.contract_cache and time.monotonic() - self.contract_cache[0] < 5.0:
            contract = self.contract_cache[1]
        else:
            contract = json.loads(self.manager("joint_limits")["value"], object_pairs_hook=unique_keys)
            if self.bench:
                self.contract_cache = (time.monotonic(), contract)
        if not self.bench:
            require(contract["version"] == self.approval.contract, "在线限位与验收合同不符")
        limits = contract["joints"]
        by_name = {r["name"]: r for r in limits}
        require(len(by_name) == len(limits), "限位重复")
        self.bounds = [(by_name[k]["min"], by_name[k]["max"]) for k in ARM_NAMES]
        sample = self.feedback(True)
        self.plan.validate(sample["q"], self.bounds)
        blocked = self.blocked.copy()
        available = []
        if self.plan.basis is not None:
            try:
                if not self.bench:
                    self.approval.check_posture(sample["torso"])
                    self.approval.check_collision(m)
                require(self.present(MOVE) and self.present(OP), "缺少唯一 Motion 规划或操作回执服务")
                available.extend(axis + sign for axis in ARM for sign in "+-")
            except (ValueError, KeyError, TypeError) as exc:
                blocked["arm"] = str(exc) if type(exc) is ValueError else "缺少腰膝姿态或整机碰撞状态"
        if self.plan.strokes is not None:
            try:
                require(contract["hand_model"] == self.approval.hand_model, "在线手型与现场验收不符")
                limits = tuple((by_name[k]["min"], by_name[k]["max"]) for k in G3)
                require(limits == self.approval.limits, "在线 G3 限位与独立验收不符")
                self.approval.check_hand(sample["hand"])
                stroke_match(m, self.plan.strokes)
                self.b.arm_clock_ns()
                require(self.b.node.count_subscribers(HAND_TOPIC) == 1, "手指通道订阅者不唯一")
                for k, op, cl, q in zip(G3, *self.plan.strokes, sample["hand"], strict=True):
                    require(
                        by_name[k]["min"] <= min(op, cl) <= q <= max(op, cl) <= by_name[k]["max"] - 0.02,
                        "手指超出现场行程",
                    )
                available.extend(axis + sign for axis in (*HAND, "grip") for sign in "+-")
            except (ValueError, KeyError, TypeError) as exc:
                blocked["hand"] = str(exc) if type(exc) is ValueError else "缺少现场 G3 握持配置或限位"
        elif self.bench:
            try:
                require(self.gateway.available("motion/hand_jog"), "缺少 Motion 手部点动接口")
                with self.b._lock:
                    hand_row = self.b.samples.get("hand")
                require(
                    hand_row is not None and 0 <= time.monotonic() - hand_row[0] <= 0.25,
                    "左手反馈缺失或过期",
                )
                for q, hi in zip(sample["hand"], HAND_MAX, strict=True):
                    require(math.isfinite(q) and 0 <= q <= hi, "手指反馈超限")
                self.bench_strokes = self.bench_hand_config(m)
                available.extend(axis + sign for axis in (*HAND, "grip") for sign in "+-")
                available.append("hand_reset")
            except (ValueError, KeyError, TypeError) as exc:
                self.bench_strokes = None
                blocked["hand"] = str(exc) if type(exc) is ValueError else "缺少 Motion 左手配置或接口"
        require(time.monotonic() - began < 0.22, "状态应答过慢")
        return (began, available, blocked, "单步条件已核实" if available else "；".join(blocked.values())), sample

    def watch(self):
        while not self.stop.is_set():
            if self.lock.acquire(False):
                try:
                    self.report, _ = self.inspect()
                except Exception as exc:
                    reason = (
                        str(exc)
                        if type(exc) in (ValueError, TimeoutError, RuntimeError)
                        else "准入检查失败 " + type(exc).__name__
                    )
                    self.report = (0.0, [], self.blocked, reason)
                finally:
                    self.lock.release()
            self.stop.wait(
                (1.0 if self.report[1] else 0.15) if self.bench else 0.10
            )

    def decorate(self, s):
        stamp, axes, blocked, why = self.report
        s["blocked"] = blocked
        s["reason"] = why
        if not axes:
            return
        if not 0 <= time.monotonic() - stamp <= (2.0 if self.bench else 0.35):
            s["reason"] = "准入回执过期"
            return
        try:
            self.network()
            row = self.feedback()
            require(s["arm"] is not None, "末端姿态未确认")
            ctrl = self.controller_state()
            if self.owner is None and not self.lock.locked():
                require(standby(ctrl, self.released), "当前存在其他控制者或交还代号不符")
        except (ValueError, KeyError, RuntimeError, OSError) as exc:
            s["reason"] = str(exc)
            return
        if not self.bench and self.plan.basis is not None and "arm" not in blocked:
            try:
                self.approval.check_posture(row["torso"])
            except ValueError as exc:
                s["reason"] = str(exc)
                return
        if self.plan.strokes is not None and "hand" not in blocked:
            s["hand"] = [
                100 * (angle - op) / (cl - op) for angle, op, cl in zip(row["hand"], *self.plan.strokes, strict=True)
            ]
        s.update(ready=True, available=axes)

    def check(self):
        require(
            not self.stop.is_set() and not self.cancel.is_set() and time.monotonic() < self.deadline, "已撤销或超时"
        )
        self.network()
        require(abs(time.time() - time.monotonic() - self.clock) < 0.01, "系统时钟跳变")

    def execute(self, action, step, cancel):
        # A cancelled lock wait must never inherit the previous operation's receipt.
        self.rest_ack = False
        require(self.lock.acquire(timeout=0.12), "准入检查忙")
        self.cancel = cancel
        self.deadline = time.monotonic() + (22.0 if self.bench else 1.75)
        self.clock = time.time() - time.monotonic()
        try:
            require(not self.fault and self.owner is None, "交还未确认")
            self.check()
            # Revalidate the original records before each command, outside the tracking loop.
            if not self.bench:
                require(calibration() == self.reviewed, "验收记录改变，须重新核验并重启面板")
            self.check()
            self.report, start = self.inspect()
            require(action in self.report[1], "轴已锁定")
            if self.bench:
                q, goal, h, hand, pose = self.plan_bench(start, action, step)
            else:
                q, goal, h, hand, pose = self.plan.plan(start, action, step)
            self.check()
            current = self.feedback(True)
            require(
                delta(current["q"], q) < 0.001
                and ((self.bench and hand is None) or delta(current["hand"], h) < 0.002)
                and time.monotonic() - start["stamp"] <= 0.25,
                "规划期间起点改变",
            )
            self.initial = start
            self.goals = goal, hand, pose
            if hand is None:
                self.arm_move(pose)
            else:
                self.hand_move(hand)
            self.check()
            self.settled()
            self.report, _ = self.inspect()
            self.check()
            require(action in self.report[1], "操作后准入失效")
        except Exception:
            if not self.fault and not self.cancel.is_set():
                try:
                    self.report, _ = self.inspect()
                except Exception as exc:
                    self.report = (0.0, [], self.blocked, "单步中断，待复核：" + (str(exc) or type(exc).__name__))
            else:
                self.report = (0.0, [], self.blocked, "单步中断，须重新核验")
            raise
        finally:
            self.lock.release()

    def tracking(self):
        self.check()
        sample = self.feedback()
        self.plan.validate(sample["q"], sample["bounds"])
        require(delta(sample["torso"], self.initial["torso"]) < 0.003, "腰膝移动")
        goal, hand, _ = self.goals
        if not self.bench:
            if hand is None:
                self.approval.check_posture(sample["torso"])
            else:
                self.approval.check_hand(sample["hand"])
        if self.bench:
            # Motion solves its own IK within max_joint_change_rad; a redundant solution may differ from local IK.
            lower = self.initial["q"] - (self.joint_limit + 0.015)
            upper = self.initial["q"] + (self.joint_limit + 0.015)
        else:
            lower = self.plan.np.minimum(self.initial["q"], goal) - 0.008
            upper = self.plan.np.maximum(self.initial["q"], goal) + 0.008
        require((lower <= sample["q"]).all() and (sample["q"] <= upper).all(), "关节偏离单步范围")
        if hand is not None or not self.bench:
            target = hand if hand is not None else self.initial["hand"]
            margin = 0.03 if self.bench else 0.01
            for a, b, c in zip(self.initial["hand"], target, sample["hand"], strict=True):
                require(min(a, b) - margin <= c <= max(a, b) + margin, "手指偏离单步范围")
        self.report = (time.monotonic(), *self.report[1:])
        return sample

    def plan_bench(self, start, action, step):
        require(self.bench_strokes is not None, "缺少 Motion 左手开闭配置")
        np = self.plan.np
        q = np.asarray(start["q"], dtype=float)
        h = np.asarray(start["hand"], dtype=float)
        pose = np.asarray(start["pose"], dtype=float)
        require(h.shape == (4,) and np.isfinite(h).all(), "左手反馈无效")
        if action == "hand_reset":
            target = np.asarray(HAND_RESET_POSITION, dtype=float)
            require(float(np.max(np.abs(target - h))) > 1e-4, "已在手部复位位置")
            return q, q, h, target, pose
        axis, delta = increment(action, step)
        if axis not in HAND and axis != "grip":
            return self.plan.plan(start, action, step, bench=True, max_change=self.joint_limit)
        indices = range(4) if axis == "grip" else (HAND.index(axis),)
        target = h.copy()
        for i in indices:
            opened, closed = self.bench_strokes[0][i], self.bench_strokes[1][i]
            span = closed - opened
            position = (float(h[i]) - opened) / span
            direction = 1 if delta > 0 else -1
            if (direction > 0 and position >= 1 - 1e-3) or (direction < 0 and position <= 1e-3):
                continue
            position = min(1.0, max(0.0, position + direction * abs(delta) / 100.0))
            target[i] = opened + span * position
        require(float(np.max(np.abs(target - h))) > 1e-4, "已到手指限位或无需移动")
        return q, q, h, target, pose

    def arrived(self, sample):
        goal, hand, pose = self.goals
        ep, er = self.plan.pm.distance(sample["pose"], pose)
        q_tol, ep_tol, er_tol = (0.01, 0.002, 0.5) if self.bench else (0.005, 0.0006, 0.3)
        q_far = (
            (self.plan.np.abs(sample["q"] - self.initial["q"]) > self.joint_limit + 0.015).any()
            if self.bench
            else delta(sample["q"], goal) > q_tol
        )
        if q_far or ep > ep_tol or er > math.radians(er_tol):
            return False
        if hand is not None:
            for index, (initial, actual, target) in enumerate(zip(self.initial["hand"], sample["hand"], hand, strict=True)):
                change = target - initial
                if not self.bench:
                    tolerance = min(0.008, abs(change) * 0.35) if abs(change) >= 1e-9 else 0.008
                    if abs(actual - target) > tolerance:
                        return False
                    continue
                if abs(change) < 1e-9:
                    if abs(actual - target) > 0.012:
                        return False
                    continue
                tolerance = max(0.004, min(0.012, abs(change) * 0.35))
                if abs(actual - target) <= tolerance:
                    continue
                if hand is not None and not self.bench:
                    pass
                opened, closed = self.bench_strokes[0][index], self.bench_strokes[1][index]
                if abs(target - opened) <= 1e-6:
                    if abs(actual - target) <= 0.03 or (actual - opened) * (closed - opened) <= 0:
                        continue
                elif abs(target - closed) <= 1e-6:
                    if abs(actual - target) <= 0.03 or (actual - closed) * (opened - closed) <= 0:
                        continue
                if (actual - initial) * change < 0.65 * change * change:
                    return False
        return True

    def settled(self):
        after = time.monotonic()
        seen = None
        while True:
            sample = self.tracking()
            if sample["stamp"] > after and self.arrived(sample):
                if seen is None:
                    seen = sample
                elif sample["stamp"] - seen["stamp"] >= 0.04:
                    if delta(sample["q"], seen["q"]) <= 0.001 and delta(sample["hand"], seen["hand"]) <= 0.002:
                        return
                    seen = sample
                elif delta(sample["q"], seen["q"]) > 0.001 or delta(sample["hand"], seen["hand"]) > 0.002:
                    seen = sample
            else:
                seen = None
            self.cancel.wait(0.015)

    def actual(self):
        ctrl = self.manager()
        f = fields(ctrl)
        require(
            f["owner"] == self.owner
            and f["generation"].isascii()
            and f["generation"].isdecimal()
            and int(f["generation"]) > 0,
            "所有者变化",
        )
        if self.generation is not None:
            require(f["generation"] == self.generation, "控制代号已变化")
        self.generation = f["generation"]
        return ctrl

    def operation_state(self, missing=None):
        try:
            detail = self.rpc(OP, {"operation_id": self.operation})
        except RuntimeError as exc:
            if self.bench and "operation_not_found" in str(exc):
                if missing is not None:
                    return {"operation_id": self.operation, "state": missing}
                return {"operation_id": self.operation, "state": "accepted"}
            raise
        require(detail["operation_id"] == self.operation, "操作回执错配")
        return detail

    def check_owner(self):
        m = self.rpc(STATUS, {})
        require(m["takeover"]["phase"] == "idle", "操作交接中")
        if self.operation:
            current = m["current"]
            require(current["operation_id"] == self.operation and not current.get("taken_over"), "操作已被接管")
        ctl = self.actual()
        if not self.bench:
            self.approval.check_status(m, ctl)
            if self.operation:
                self.approval.check_collision(m)
        status = self.controller_state()
        require(
            status["owner"] == self.owner
            and str(status["generation"]) == self.generation
            and (self.bench or status["rejected"] == 0),
            "控制器反馈不符",
        )
        # Validate live fault and homing flags even while we hold the generation.
        f = fields(ctl)
        if not self.operation:
            require(not m["current"] or m["current"].get("state") in ("done", "idle"), "Motion 占用")
        require(
            f["readiness"] == "ready" and all(f.get(k, "0") in ("0", "false", "none", "-") for k in ("fault", "estop")),
            "控制器故障",
        )
        if not self.bench:
            import hand_model

            require(not hand_model.hand_unavailable(ctl["value"], "left"), "手部状态异常")
        return status

    def confirm_rest(self, end):
        # Cancellation cannot depend on a working camera. It still needs measured rest after the held receipt.
        keys = ("arm",) if self.bench else ("arm", "hand")
        began = time.monotonic()
        anchor = None
        while time.monotonic() < end:
            with self.b._lock:
                rows = self.checked_rows()
            status = self.controller_state()
            if standby(status, self.released) and all(
                k in rows and began < rows[k][0] <= time.monotonic() for k in keys
            ):
                if anchor is None:
                    anchor = rows
                else:
                    moved = delta(rows["arm"][1], anchor["arm"][1]) > 0.001 or (
                        not self.bench and delta(rows["hand"][1], anchor["hand"][1]) > 0.002
                    )
                    if moved:
                        if not self.bench:
                            raise ValueError("交还后仍在移动")
                        # Bench release can have a short brake/settling transient; restart the
                        # continuous-rest window instead of locking on the first moving sample.
                        anchor = rows
                    elif all(rows[k][0] - anchor[k][0] >= 0.04 for k in keys):
                        return
            elif anchor is not None:
                raise ValueError("停稳确认期间控制权或反馈中断")
            time.sleep(0.01)
        raise TimeoutError("交还后静止未确认")

    def clear_fault(self):
        """Re-verify a bench session after a panel-side lock, then clear its local fault latch."""
        require(self.bench, "仅 bench 模式可清除异常")
        require(self.fault, "当前没有异常锁定")
        require(not self.lock.locked(), "准入检查忙")
        self.network()
        motion = self.rpc(STATUS, {})
        control = self.manager()
        free(motion, control, bench=True)
        f = fields(control)
        require(
            f.get("generation") == "0"
            and f.get("owner") in ("none", "-")
            and f.get("stop_state") == "held",
            "控制尚未空闲或未保持",
        )
        require(self.lock.acquire(timeout=0.12), "准入检查忙")
        try:
            self.released = f.get("last_release_generation") or self.released
            self.confirm_rest(time.monotonic() + 0.8)
            control = self.manager()
            motion = self.rpc(STATUS, {})
            free(motion, control, bench=True)
            f = fields(control)
            require(
                f.get("generation") == "0"
                and f.get("owner") in ("none", "-")
                and f.get("stop_state") == "held",
                "清除期间控制权或保持状态变化",
            )
            self.owner = None
            self.operation = None
            self.generation = None
            self.rest_ack = False
            self.fault = False
            self.report = (0.0, [], self.blocked, "异常已清除，正在重新核验")
            try:
                self.report, _ = self.inspect()
            except Exception as exc:
                self.report = (0.0, [], self.blocked, "异常已清除，准入待复核：" + (str(exc) or type(exc).__name__))
            return self.report[1]
        finally:
            self.lock.release()

    def release(self, normal=False):
        if self.bench:
            return self.release_bench(normal)
        try:
            if not normal:
                if self.operation:
                    m = self.rpc(STATUS, {})
                    current = m["current"]
                    require(
                        m["takeover"]["phase"] == "idle"
                        and current["operation_id"] == self.operation
                        and not current.get("taken_over")
                        and self.operation_state()["state"] in ("accepted", "in_progress"),
                        "本操作已失去控制权",
                    )
                self.actual()
                reply = self.manager("stop", self.generation)
                require(reply["value"] in ("braking", "adopted"), "停止未接纳")
            end = time.monotonic() + (1.5 if self.bench else 0.55)
            while time.monotonic() < end:
                f = fields(self.manager())
                if f["generation"] == "0" and f["owner"] in ("none", "-") and f["stop_state"] == "held":
                    if not self.operation or self.operation_state()["state"] in ("done", "failed"):
                        self.released = f.get("last_release_generation")
                        require(self.generation and self.released == self.generation, "交还代号缺失或不符")
                        self.confirm_rest(end)
                        self.rest_ack = True
                        self.owner = self.generation = self.operation = None
                        return
                require(f["generation"] in ("0", self.generation), "交还时代号改变")
                time.sleep(0.10 if self.bench else 0.02)
            raise TimeoutError("未确认保持")
        except Exception as exc:
            self.fault = True
            raise Unconfirmed("停止或交还不明") from exc

    def release_bench(self, normal=False):
        try:
            end = time.monotonic() + 1.5
            stop_sent = normal
            while time.monotonic() < end:
                f = fields(self.manager())
                state = None
                if self.operation:
                    state = self.operation_state(missing="not_found")["state"]
                free = f["generation"] == "0" and f["owner"] in ("none", "-") and f["stop_state"] == "held"
                if free and (not self.operation or state in ("done", "failed", "not_found")):
                    self.released = f.get("last_release_generation") or self.released
                    self.confirm_rest(time.monotonic() + 1.0)
                    self.rest_ack = True
                    self.owner = self.generation = self.operation = None
                    return
                if not normal and not stop_sent and self.operation:
                    if f["owner"] == self.owner and str(f["generation"]).isdecimal() and int(f["generation"]) > 0:
                        if self.generation is None:
                            self.generation = f["generation"]
                        reply = self.manager("stop", self.generation)
                        require(reply["value"] in ("braking", "adopted"), "停止未接纳")
                        stop_sent = True
                    elif f["owner"] not in ("none", "-", self.owner):
                        require(state in ("done", "failed", "not_found"), "本操作已失去控制权")
                elif normal:
                    require(f["owner"] in ("none", "-", self.owner), "交还时所有者变化")
                    if self.generation is not None:
                        require(f["generation"] in ("0", self.generation), "交还时代号改变")
                time.sleep(0.05)
            raise TimeoutError("未确认保持")
        except Exception as exc:
            self.fault = True
            raise Unconfirmed("停止或交还不明") from exc

    def release_bench_hand(self):
        try:
            end = time.monotonic() + 1.5
            stop_sent = False
            while time.monotonic() < end:
                f = fields(self.manager())
                state = self.operation_state(missing="not_found")["state"] if self.operation else None
                free = f["generation"] == "0" and f["owner"] in ("none", "-") and f["stop_state"] == "held"
                if free and (not self.operation or state in ("done", "failed", "not_found")):
                    self.released = f.get("last_release_generation") or self.released
                    self.confirm_rest(time.monotonic() + 1.0)
                    self.rest_ack = True
                    self.owner = self.generation = self.operation = None
                    return
                if not stop_sent:
                    try:
                        self.gateway.motion(
                            "motion/stop",
                            dict(request_id="panel-hand-stop-" + secrets.token_hex(8), client="openpi:panel"),
                        )
                    except Exception:
                        pass
                    stop_sent = True
                if f["owner"] not in ("none", "-") and f["owner"] != self.owner:
                    require(False, "交还时出现其他控制者")
                if f["owner"] == self.owner and str(f["generation"]).isdecimal() and int(f["generation"]) > 0:
                    self.generation = f["generation"]
                time.sleep(0.05)
            raise TimeoutError("手部交还未确认")
        except Exception as exc:
            self.fault = True
            raise Unconfirmed("手部停止或交还不明") from exc

    def bench_hand_move(self, hand):
        self.deadline = min(self.deadline, time.monotonic() + 5.0)
        operation = "panel-hand-" + secrets.token_hex(10)
        request = dict(request_id=operation, side="left", target=[float(x) for x in hand])
        sample = self.preflight()
        require(
            delta(sample["hand"], self.initial["hand"]) < 0.002 and delta(sample["q"], self.initial["q"]) < 0.001,
            "手指起点改变",
        )
        self.check()
        self.operation = operation
        self.owner = "hand_jog:" + operation
        try:
            self.gateway.motion("motion/hand_jog", request, read=False)
            while True:
                self.check()
                detail = self.operation_state(missing="accepted")
                state = detail.get("state")
                if state in ("done", "failed"):
                    require(
                        state == "done"
                        and (
                            detail.get("result") == "succeeded"
                            or detail.get("code") in ("reached", "reached_coarse")
                        ),
                        "手部动作未成功：" + str(detail.get("message") or detail.get("code") or state),
                    )
                    break
                require(state in ("accepted", "in_progress", "pending"), "未知手部状态")
                self.cancel.wait(0.05)
            self.settled()
        finally:
            self.release_bench_hand()

    def preflight(self):
        motion, control = self.rpc(STATUS, {}), self.manager()
        free(motion, control, bench=self.bench)
        if not self.bench:
            self.approval.check_status(motion, control)
            if self.goals[1] is None:
                self.approval.check_collision(motion)
            else:
                stroke_match(motion, self.plan.strokes)
        return self.feedback(True)

    def arm_move(self, pose):
        duration_ms = 800
        attempt = 0
        while True:
            operation = "panel-" + secrets.token_hex(12)
            request = dict(
                request_id=operation,
                client="openpi:panel",
                frame="base_link",
                left=dict(
                    position=dict(zip("xyz", pose[:3].tolist(), strict=True)),
                    orientation=dict(zip("xyzw", pose[3:].tolist(), strict=True)),
                ),
                duration_ms=duration_ms,
                max_joint_change_rad=self.joint_limit,
            )
            sample = self.preflight()
            require(
                delta(sample["q"], self.initial["q"]) < 0.001 and delta(sample["torso"], self.initial["torso"]) < 0.002,
                "轨迹起点变化",
            )
            self.check()
            if not self.bench:
                self.approval.check_posture(sample["torso"])
            self.operation = operation
            self.owner = "motion:" + operation
            complete = False
            retry_ms = None
            try:
                reply = self.rpc(MOVE, request)
                require(
                    reply["operation_id"] == operation and reply["state"] in ("accepted", "in_progress"), "Motion 未确认"
                )
                last_poll = 0.0
                while True:
                    self.tracking()
                    if self.bench and time.monotonic() - last_poll < 0.2:
                        self.cancel.wait(0.025)
                        continue
                    last_poll = time.monotonic()
                    detail = self.operation_state()
                    if detail["state"] in ("done", "failed"):
                        complete = True
                        why = detail.get("message") or detail.get("code") or detail.get("result") or detail["state"]
                        if (
                            self.bench
                            and attempt < 2
                            and detail["state"] == "failed"
                            and (
                                detail.get("code") == "duration_infeasible"
                                or "path needs at least" in str(detail.get("message") or "")
                            )
                        ):
                            retry_ms = duration_retry_ms(detail.get("message"), duration_ms)
                            break
                        require(
                            self.generation
                            and detail["state"] == "done"
                            and (
                                detail["code"] in (("reached", "reached_coarse") if self.bench else ("reached",))
                                or (self.bench and detail.get("result") == "succeeded")
                            ),
                            f"未精确到位或控制代号未知：{why}",
                        )
                        return
                    require(detail["state"] in ("accepted", "in_progress"), "未知轨迹状态")
                    if detail["state"] == "in_progress":
                        self.check_owner()
                    self.cancel.wait(0.025)
            finally:
                self.release(complete)
            if retry_ms is None:
                return
            duration_ms = retry_ms
            attempt += 1

    def hand_move(self, hand):
        if self.bench:
            self.bench_hand_move(hand)
            return
        # SideHand on the per-side stack: Control's hold interpolation enforces speed and acceleration.
        if self.publisher is None:
            from rclpy.qos import QoSProfile, ReliabilityPolicy

            self.publisher = self.b.node.create_publisher(
                self.hand_type, HAND_TOPIC, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            )
            require(self.publisher.topic_name == HAND_TOPIC, "手部通道重映射")
        while self.publisher.get_subscription_count() != 1:
            self.check()
            require(self.publisher.get_subscription_count() < 2, "手指订阅不唯一")
            self.cancel.wait(0.02)
        sample = self.preflight()
        require(
            delta(sample["hand"], self.initial["hand"]) < 0.002 and delta(sample["q"], self.initial["q"]) < 0.001,
            "手指起点改变",
        )
        self.check()
        self.b.arm_clock_ns()
        self.approval.check_hand(sample["hand"])
        self.approval.check_hand(hand)
        self.owner = "hand_tune:" + secrets.token_hex(10)
        try:
            value = dict(owner=self.owner, interpolation="hold", delay_ms=24, command_timeout_ms=500)
            generation = self.manager("acquire", value)["value"]
            require(
                type(generation) is str and generation.isascii() and generation.isdecimal() and int(generation) > 0,
                "无效代号",
            )
            self.generation = generation
            self.actual()
            while standby(self.controller_state(), self.released):
                self.check()
                self.cancel.wait(0.01)
            first = None
            last = None
            while True:
                sample = self.tracking()
                status = self.check_owner()
                if first is not None and status["frames"] > 0 and sample["stamp"] > first and self.arrived(sample):
                    return
                require(
                    self.publisher.topic_name == HAND_TOPIC and self.publisher.get_subscription_count() == 1,
                    "手指通道变化",
                )
                msg = self.hand_type()
                msg.header.frame_id = "gen:" + generation
                msg.name = list(G3)
                msg.position = hand.tolist()
                self.check()
                self.approval.check_hand(self.feedback()["hand"])
                self.check()
                # Route and feedback checks must not consume the command's lead time.
                tick = time.monotonic()
                require(last is None or tick - last < 0.10, "手指发送间隔超限")
                stamp = self.b.arm_clock_ns() + 24_000_000
                require(stamp > self.last_ns, "命令时钟倒退")
                self.last_ns = stamp
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
                self.publisher.publish(msg)
                first = first or tick
                last = tick
                self.cancel.wait(0.02)
        finally:
            self.release()
