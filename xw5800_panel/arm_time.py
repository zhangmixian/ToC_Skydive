"""Bound the age of paired Control / Motion measurements using read-only status replies."""

from __future__ import annotations

from dataclasses import dataclass
import json
import re
import time

SERVICE = "/control/manager"
PERIOD_NS = 50_000_000
MAX_RTT_NS = 10_000_000
MAX_GAP_NS = 120_000_000
MAX_AGE_NS = 250_000_000


def raw_ns():
    return time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)


@dataclass(frozen=True)
class Probe:
    start: int
    end: int
    source: int
    wall: int
    hand_sync: bool = False

    def check(self, prev):
        if self.source <= 0 or not 0 < self.end - self.start <= MAX_RTT_NS:
            raise ValueError("发布端时钟往返无效或超过 10 ms")
        if prev is None:
            return
        shortest = self.start - prev.end
        longest = self.end - prev.start
        if not 0 < shortest < longest <= MAX_GAP_NS:
            raise ValueError("发布端时钟探测中断")
        elapsed = self.source - prev.source
        # Same 0.9..1.1 clock-rate envelope as torso_clock. Account for RTPS rounding.
        if not 9 * shortest - 20 <= elapsed * 10 <= 11 * longest + 20:
            raise ValueError("发布端时钟跳变")
        if abs(self.wall - prev.wall - (self.end - prev.end)) > 1_000_000:
            raise ValueError("笔记本系统时钟跳变")


def interval(first, second, source, sent, rx):
    """Return a conservative RAW interval for one identical arm and pose stamp."""
    second.check(first)
    if not first.source < source <= sent < second.source or not first.wall < rx <= second.wall:
        raise ValueError("测量或发送时刻不在两次时钟观测内")
    # Round outward. Anchor send times are contained inside the two RPCs. Also
    # require the earliest possible Control send to precede the DDS reception.
    left = source - first.source
    right = second.source - source
    low = max(first.start + (10 * left - 10) // 11, second.start - (10 * right + 19) // 9)
    high = min(first.end + (10 * left + 19) // 9, second.end - (10 * right - 10) // 11)
    tx_low = max(
        first.start + (10 * (sent - first.source) - 20) // 11, second.start - (10 * (second.source - sent) + 29) // 9
    )
    if low > high or high - low > MAX_RTT_NS or tx_low > second.end - (second.wall - rx) + 1_000_000:
        raise ValueError("发布端测量时间区间矛盾或宽度超过 10 ms")
    return low, high


def query(node, client, service):
    """Use a dedicated client outside the executor so the RTPS header survives."""
    if client.srv_name != SERVICE or not client.service_is_ready() or node.count_services(SERVICE) != 1:
        raise ValueError("Control 状态服务尚未唯一匹配")
    req = service.Request()
    req.arguments_json = '{"action":"status","value":""}'
    with client.handle:
        start = raw_ns()
        seq = client.handle.send_request(req)
        while raw_ns() - start <= MAX_RTT_NS:
            response = client.handle.take_response(service.Response)
            if response and response[0] is not None:
                if response[0].request_id.sequence_number < seq:
                    continue
                break
            time.sleep(0.0003)
        else:
            raise ValueError("Control 时钟状态超时")
        end = raw_ns()
        wall = time.time_ns()
    h, result = response
    if (
        seq != h.request_id.sequence_number
        or result.status_code != 200
        or not 0 < h.received_timestamp <= wall
        or wall - h.received_timestamp > end - start
        or node.count_services(SERVICE) != 1
        or not client.service_is_ready()
        or json.loads(result.result_json).get("success") is not True
    ):
        raise ValueError("Control 状态回包编号、时间或结果无效")
    status = json.loads(result.result_json).get("value", "")
    fields = [part.split("=", 1) for part in status.split() if "=" in part]
    state = dict(fields)
    sync = re.fullmatch(r"([0-9/+]+):answered=[1-9][0-9]*,age_ms=([0-9]+)", state.get("timesync", ""))
    hand_sync = bool(
        len(fields) == len(state)
        and state.get("clock_synced") == "1"
        and "left:ok" in state.get("hands", "").split(",")
        and sync
        and "2/9" in sync[1].split("+")
        and int(sync[2]) <= 10000
    )
    return Probe(start, end, h.source_timestamp, wall, hand_sync)


class ArmTime:
    """State belongs to the bridge lock. Only a closed, coherent interval is visible."""

    def __init__(self):
        self.prev = None
        self.pending = {"arm": {}, "pose": {}}
        self.last = {}
        self.sample = None
        self.count = self.rejects = self.pairs = 0
        self.reason = "等待 Control 时钟观测"

    def reset(self, reason):
        self.prev = self.sample = None
        for pending in self.pending.values():
            pending.clear()
        self.reason = reason
        self.rejects += 1

    def add(self, key, source, sent, rx, values, frame):
        if self.prev is None:
            return
        if source <= self.last.get(key, 0) or (key == "arm" and sent < source):
            raise ValueError("测量时间重复、倒退或晚于发送")
        self.last[key] = source
        if len(self.pending[key]) >= 64:
            raise ValueError("时钟窗口过期")
        self.pending[key][source] = sent, rx, values, frame

    def advance(self, probe):
        first = self.prev
        probe.check(first)
        self.prev = probe
        self.count += 1
        if first is None:
            self.reason = "等待第二次 Control 时钟观测"
            return
        arm, pose = self.pending["arm"], self.pending["pose"]
        candidates = sorted(arm.keys() & pose.keys(), reverse=True)
        self.sample = None
        self.reason = "等待同一测量时刻的末端与七轴"
        for source in candidates:
            sent, rx, joints, _ = arm[source]
            _, pose_rx, position, frame = pose[source]
            if source <= first.source or min(rx, pose_rx) <= first.wall:
                continue
            if sent >= probe.source or max(rx, pose_rx) > probe.wall:
                continue
            low, high = interval(first, probe, source, sent, rx)
            if low > probe.end - (probe.wall - pose_rx) + 1_000_000:
                raise ValueError("末端接收与关节测量时序矛盾")
            self.sample = low, high, joints, position, frame
            self.pairs += 1
            self.reason = ""
            break
        arm.clear()
        pose.clear()

    def snapshot(self, now, wall):
        prev = self.prev
        info = dict(
            basis="control_status_raw", probes=self.count, rejected=self.rejects, pairs=self.pairs, reason=self.reason
        )
        if prev is not None:
            info["rtt_ms"] = (prev.end - prev.start) / 1e6
            if not 0 <= now - prev.end <= MAX_GAP_NS or abs(wall - prev.wall - (now - prev.end)) > 1_000_000:
                info["reason"] = "Control 时钟观测过期或笔记本时钟跳变"
                return info, None
        if self.sample is None:
            return info, None
        low, high, joints, pose, frame = self.sample
        if not 0 <= now - high <= now - low <= MAX_AGE_NS:
            info["reason"] = "左臂反馈已过期"
            return info, None
        info["age_ms"] = [(now - high) / 1e6, (now - low) / 1e6]
        return info, (joints, pose, frame)


class JointTime:
    """Close each auxiliary feedback window against its own publisher's status."""

    def __init__(self, key):
        self.key = key
        self.count = self.rejects = self.accepted = 0
        self.pending = {}
        self.prev = self.sample = None
        self.reason = "等待发布端校时"

    def reset(self, reason):
        self.reason = reason
        self.pending.clear()
        self.prev = self.sample = None
        self.rejects += 1

    def add(self, source, sent, rx, values, frame):
        if self.key == "hand" and (frame != "measured" or source % 1000):
            raise ValueError("G3 无同步测量源戳")
        if source > sent or sent - source > MAX_AGE_NS or len(self.pending) >= 64:
            raise ValueError("源戳与发布时序不符或缓存过期")
        if self.prev is not None:
            self.pending[source] = sent, rx, values, frame

    def advance(self, probe):
        first = self.prev
        probe.check(first)
        self.prev = probe
        self.count += 1
        self.sample = None
        self.reason = "等待两次状态往返之间的测量"
        if first is None:
            return
        if self.key == "hand" and not (first.hand_sync and probe.hand_sync):
            self.pending.clear()
            self.reason = "未确认左手板同步配置与状态"
            return
        for source, (sent, rx, values, frame) in reversed(self.pending.items()):
            if first.source < source <= sent < probe.source and first.wall < rx <= probe.wall:
                low, high = interval(first, probe, source, sent, rx)
                self.sample = low, high, values, frame
                self.accepted += 1
                self.reason = ""
                break
        self.pending.clear()

    def snapshot(self, now, wall):
        hand = self.key == "hand"
        info = dict(
            basis="g3_measured_control_estimate" if hand else "torso_manager_raw",
            probes=self.count,
            rejected=self.rejects,
            accepted=self.accepted,
            reason=self.reason,
            preview_only=hand,
        )
        p = self.prev
        if p is not None:
            info["rtt_ms"] = (p.end - p.start) / 1e6
            if not 0 <= now - p.end <= MAX_GAP_NS or abs(wall - p.wall - (now - p.end)) > 1_000_000:
                info["reason"] = "校时观测过期或笔记本时钟跳变"
                return info, None
        if self.sample is None:
            return info, None
        low, high, values, frame = self.sample
        if not 0 <= now - high <= now - low <= MAX_AGE_NS:
            info["reason"] = "测量过期或时间矛盾"
            return info, None
        info["age_ms"] = [(now - high) / 1e6, (now - low) / 1e6]
        return info, (values, frame)
