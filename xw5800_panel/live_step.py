"""Single-target planner and generation-scoped executor. No ROS initialization here."""

from __future__ import annotations

import json
import math
import secrets
import threading
import time

from live_backend import ARM_NAMES, WRIST, check_status, verify_math
from panel import ARM, HAND, increment
from step_geometry import G3, HAND_MAX, check_arm_joints, _mul, _unit, _rpy, require

MAX_JOINT_CHANGE_RAD = 0.5
BENCH_MAX_JOINT_CHANGE_RAD = 0.8
MOTION_JOINT_MARGIN_RAD = 0.02


class Unconfirmed(RuntimeError):
    """No proof of a clean handoff. Explicit inspection is required."""


class Planner:
    def __init__(self, basis, strokes=None):
        verify_math()
        import numpy as np
        import joint_bounds as jb
        import safety
        import pose_math as pm

        self.np = np
        self.jb = jb
        self.pm = pm
        self.wrist = safety.WristMap(WRIST)
        require(basis is None or basis == (0.0, 0.0, 0.0, 1.0), "仅支持左臂基座轴")
        self.basis = basis
        self.strokes = strokes
        self.lower = np.maximum(jb.LOWER + jb.MARGIN, safety.LOWER[:7])
        self.upper = np.minimum(jb.UPPER - jb.MARGIN, safety.UPPER[:7])
        if strokes is not None:
            require(len(strokes) == 2 and all(len(row) == 4 for row in strokes), "手部行程标定不全")
            for opened, closed, upper in zip(*strokes, HAND_MAX, strict=True):
                require(
                    0 <= opened <= upper - 0.02 and 0 <= closed <= upper - 0.02 and opened != closed, "手部行程无效"
                )

    def validate(self, q, bounds):
        np = self.np
        check_arm_joints(tuple(map(float, q)))
        require(np.shape(bounds) == (7, 2) and np.isfinite(bounds).all(), "实时关节限位不全")
        margin = MOTION_JOINT_MARGIN_RAD + 0.005
        lo = np.maximum(self.lower, np.array(bounds)[:, 0] + margin)
        hi = np.minimum(self.upper, np.array(bounds)[:, 1] - margin)
        require(np.all(lo <= q) and np.all(q <= hi), "超出现场标定和保护余量")
        require(
            self.wrist.g6[0] <= q[5] <= self.wrist.g6[-1]
            and self.wrist.g7[0] <= q[6] <= self.wrist.g7[-1]
            and self.wrist.d(q[5], q[6]) >= 0.0003,
            "腕部距离不足或超出标定图",
        )
        return lo, hi

    def plan(self, feedback, action, step, *, bench=False, max_change=MAX_JOINT_CHANGE_RAD):
        np = self.np
        axis, delta = increment(action, step)
        require(feedback["names"] == ARM_NAMES and feedback["hand_names"] == G3, "实测名称或槽序不符")
        q = np.asarray(feedback["q"], dtype=float)
        bounds = feedback["bounds"]
        lo, hi = self.validate(q, bounds)
        h = np.asarray(feedback["hand"], dtype=float)
        if bench:
            require(h.shape == (4,) and np.isfinite(h).all(), "左手反馈无效")
        else:
            require(
                h.shape == (4,) and np.isfinite(h).all() and np.all(h >= 0) and np.all(h <= np.array(HAND_MAX) - 0.02),
                "左手超限",
            )
        pose = np.array(feedback["pose"], dtype=float)
        require(
            pose.shape == (7,) and np.isfinite(pose).all() and feedback["frame"] == "left_base_link", "末端坐标错误"
        )
        _unit(tuple(map(float, pose[3:])))
        t = self.jb.fk(q)
        ep, er = self.pm.distance(pose, np.r_[t[:3, 3], self.pm.R_to_quat(t[:3, :3])])
        require(ep <= 0.001 and er <= math.radians(0.3), "实测位姿和工具点正解不符")
        if axis in ARM:
            require(self.basis is not None, "左臂未准入")
            target = pose.copy()
            index = ARM.index(axis)
            if index < 3:
                target[index] += delta / 1000.0
            else:
                # Left multiplication rotates about a base-parallel axis through the TCP.
                angles = [0.0, 0.0, 0.0]
                angles[index - 3] = delta
                target[3:] = _mul(_rpy(angles), tuple(pose[3:]))
            goal, ep, er = self.jb.ik(target, q, lo, hi)
            require(ep <= 0.0002 and er <= math.radians(0.1), "逆解残差超限")
            change = float(np.max(abs(goal - q)))
            require(change <= max_change, f"单步关节位移过大（{change:.2f} rad > {max_change:.2f} rad）")
            for sample in np.linspace(q, goal, 21):
                self.validate(sample, bounds)
            return q, goal, h, None, target
        require(axis in HAND or axis == "grip", "腰膝独立点动未经核准")
        require(self.strokes is not None, "缺少手部行程标定")
        target = h.copy()
        for i, (op, cl) in enumerate(zip(*self.strokes, strict=True)):
            if axis == "grip" or HAND[i] == axis:
                require(min(op, cl) <= h[i] <= max(op, cl), "手部实测不在标定范围")
                target[i] += (cl - op) * delta / 100.0
                require(min(op, cl) <= target[i] <= max(op, cl) and abs(target[i] - h[i]) <= 0.1, "手部单步超限")
        return q, q, h, target, pose


class ScopedStep:
    """One bounded Control bspline transaction. Driver must supply independently verified interlocks."""

    def __init__(self, driver, planner):
        self.driver = driver
        self.planner = planner
        self.lock = threading.Lock()
        self.fault = False

    def _release(self, owner, generation):
        d = self.driver
        try:
            state = d.control_fields()
            require((state["owner"], state["generation"]) == (owner, generation), "所有权变化，拒绝停止")
            result = d.control("stop", generation)
            require(result in ("braking", "adopted"), "制动请求未被接纳")
            deadline = time.monotonic() + 0.5
            while time.monotonic() < deadline:
                after = d.control_fields()
                if after["generation"] == "0" and after["owner"] in ("none", "-") and after["stop_state"] == "held":
                    return
                time.sleep(0.02)
        except Exception as exc:
            self.fault = True
            raise Unconfirmed("本代号停止回执未确认") from exc
        self.fault = True
        raise Unconfirmed("未确认释放并保持")

    def execute(self, action, step, cancel):
        require(self.lock.acquire(False), "已有单步")
        try:
            require(not self.fault, "上一动作交还不明")
            d = self.driver
            deadline = time.monotonic() + 1.85

            def check():
                require(not cancel.is_set() and time.monotonic() < deadline, "单步撤销或超时")
                require(d.exclusive() is True, "缺少独立排他保护")

            check()
            check_status(*d.preflight())
            start = d.feedback()
            require(0 <= time.monotonic() - start["stamp"] <= 0.25, "初始反馈已过期")
            q, goal, h, hand, pose = self.planner.plan(start, action, step)
            require(d.path_safe(q, goal, h, hand) is True, "整条路径自碰检查未确认")
            check()
            require(0 <= time.monotonic() - start["stamp"] <= 0.25, "规划后反馈已过期")
            owner = "model:panel-" + secrets.token_hex(10)
            try:
                generation = d.control(
                    "acquire", json.dumps(dict(owner=owner, interpolation="bspline", command_timeout_ms=500))
                )
                require(
                    isinstance(generation, str)
                    and generation.isascii()
                    and generation.isdecimal()
                    and int(generation) > 0,
                    "无效控制代号",
                )
            except Exception as exc:
                self.fault = True
                raise Unconfirmed("申请结果不明确，禁止补发") from exc
            try:
                check()
                fields = d.control_fields()
                require((fields["owner"], fields["generation"]) == (owner, generation), "代号不匹配")
                now = time.monotonic()
                last = now
                started = now
                sent = 0
                duration = max(0.2, float(max(abs(goal - q))) / 0.2)
                fraction = 0.0
                target_sent = None
                success = 0
                frames = 0
                advanced = started
                while True:
                    check()
                    now = time.monotonic()
                    require(now - last <= 0.1, "发布间隔过长")
                    sample = d.feedback()
                    require(max(abs(sample["q"] - (q + fraction * (goal - q)))) < 0.08, "跟踪误差过大")
                    self.planner.validate(sample["q"], sample["bounds"])
                    state = d.controller()
                    if state is not None and state["stamp"] > started:
                        require(
                            str(state["generation"]) == generation
                            and state["owner"] == owner
                            and state["rejected"] == 0
                            and 0 <= time.monotonic() - state["stamp"] <= 0.25,
                            "控制器反馈异常",
                        )
                        require(type(state["frames"]) is int and state["frames"] >= frames, "接纳计数异常")
                        if state["frames"] > frames:
                            frames = state["frames"]
                            advanced = now
                            fraction = min(1.0, fraction + min(0.02, now - last) / duration)
                    elif fraction > 0:
                        raise ValueError("控制器反馈丢失")
                    require(now - advanced <= 0.25, "未收到新接纳回执")
                    require(0 <= time.monotonic() - sample["stamp"] <= 0.25, "实测过期")
                    if target_sent is not None and sample["stamp"] > target_sent and advanced > target_sent:
                        ep, er = self.planner.pm.distance(sample["pose"], pose)
                        arrived = max(abs(sample["q"] - goal)) <= 0.005 and ep <= 0.0006 and er <= math.radians(0.3)
                        if hand is not None:
                            arrived = arrived and max(abs(sample["hand"] - hand)) < 0.01
                        if arrived and sample["stamp"] > success:
                            if success:
                                return
                            success = sample["stamp"]
                        elif not arrived:
                            success = 0
                    command = q + fraction * (goal - q)
                    self.planner.validate(command, sample["bounds"])
                    finger = hand if hand is not None and fraction == 1 and not sent else None
                    check()
                    d.send(generation, command, finger)
                    if fraction == 1 and target_sent is None:
                        target_sent = time.monotonic()
                        sent += 1
                    last = now
                    cancel.wait(0.02)
            finally:
                self._release(owner, generation)
        finally:
            self.lock.release()
