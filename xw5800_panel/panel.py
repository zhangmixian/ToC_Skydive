"""One input, one atomic simulation step. No device or transport dependencies."""

from collections import deque
import hashlib
import re
import threading
import time

# Translation (mm), rotation/joint angle (degrees), closure (percentage points).
STEPS = {"fine": (5, 1, 2), "normal": (10, 2, 5), "coarse": (30, 5, 10), "fast": (50, 10, 20)}
ARM = ("x", "y", "z", "roll", "pitch", "yaw")
HAND = ("thumb", "tip", "base", "middle")
AXES = ARM + HAND + ("grip",)
LABELS = dict(
    zip(
        AXES,
        (
            "前后",
            "左右",
            "升降",
            "滚转",
            "俯仰",
            "偏航",
            "拇指",
            "食指末端",
            "食指根部",
            "中指",
            "三指联动",
        ),
        strict=True,
    )
)
DIRECTIONS = {"x": ("后退", "前进"), "y": ("向右", "向左"), "z": ("下降", "上升")}
ACTIONS = frozenset(axis + sign for axis in AXES for sign in "+-") | {"enable", "disable", "stop", "reset"}
# Display envelope, intentionally separate from any real actuator limits.
ARM_RANGE = (150, 150, 150, 60, 60, 90)
BODY_SECONDS = 2.0


def increment(action: str, step: str) -> tuple[str, int]:
    if action not in ACTIONS or action[-1] not in "+-" or step not in STEPS:
        raise ValueError("未知单步动作或档位")
    axis = action[:-1]
    column = 0 if axis in ARM[:3] else 2 if axis in HAND or axis == "grip" else 1
    return axis, STEPS[step][column] * (1 if action[-1] == "+" else -1)


def move(state: dict, action: str, step: str) -> str:
    axis, delta = increment(action, step)
    if axis in HAND or axis == "grip":
        indices = range(4) if axis == "grip" else (HAND.index(axis),)
        values = state["hand"]
        old = values.copy()
        for i in indices:
            values[i] = min(100, max(0, old[i] + delta))
        if values == old:
            raise ValueError(f"{LABELS[axis]}已到{'握合' if delta > 0 else '张开'}边界")
        if any(values[i] - old[i] != delta for i in indices):
            return f"{LABELS[axis]}已限幅 · " + "/".join(f"{values[i]}%" for i in indices)
        return f"{LABELS[axis]}{'握合' if delta > 0 else '张开'} {abs(delta)} 个百分点"
    index = ARM.index(axis)
    value = state["arm"][index] + delta
    unit = "mm" if axis in DIRECTIONS else "°"
    if abs(value) > ARM_RANGE[index]:
        raise ValueError(f"{LABELS[axis]}超出模拟边界 ±{ARM_RANGE[index]} {unit}")
    state["arm"][index] = value
    if axis in DIRECTIONS:
        return f"{DIRECTIONS[axis][delta > 0]} {abs(delta)} mm"
    return f"{LABELS[axis]} {delta:+d}°"


def valid_id(value: object) -> bool:
    return isinstance(value, str) and re.fullmatch(r"[A-Za-z0-9._:-]{1,128}", value) is not None


class Simulation:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.stopping = threading.Event()
        self.state = dict(
            mode="simulation",
            enabled=True,
            stopped=False,
            busy=False,
            seq=0,
            arm=[0] * 6,
            hand=[0] * 4,
            torso=[0] * 2,
            last=None,
        )
        self.events = deque(maxlen=512)
        self.seen = set()
        self.started = time.monotonic()

    def snapshot(self) -> dict:
        # Committed dictionaries and their vectors are never mutated again.
        return self.state.copy()

    def history(self) -> dict:
        with self.lock:
            return {"mode": "simulation", "seq": self.state["seq"], "events": list(self.events)}

    def _event(self, action: str, step: str, ok: bool, message: str) -> None:
        s = self.state
        self.events.append(
            dict(
                ms=round((time.monotonic() - self.started) * 1000),
                action=action,
                step=step,
                ok=ok,
                message=message,
                seq=s["seq"],
                enabled=s["enabled"],
                stopped=s["stopped"],
                arm=s["arm"],
                hand=s["hand"],
                torso=s["torso"],
            )
        )

    def command(self, body: object, arrived: float) -> tuple[int, dict]:
        if (
            type(body) is not dict
            or set(body) != {"id", "seq", "action", "step"}
            or not valid_id(body["id"])
            or type(body["seq"]) is not int
            or not 0 <= body["seq"] < 2**53
            or not isinstance(body["action"], str)
            or body["action"] not in ACTIONS
            or not isinstance(body["step"], str)
            or body["step"] not in STEPS
        ):
            return 400, self.snapshot() | {"error": "指令格式、动作或档位无效"}
        action, step = body["action"], body["step"]
        key = hashlib.sha256(body["id"].encode()).digest()
        stop = action == "stop"
        if stop:
            self.stopping.set()
        if not self.lock.acquire(blocking=stop):
            return 409, self.snapshot() | {"busy": True, "error": "操作冲突，请先同步状态"}
        try:

            def reject(message: str, status: int = 409) -> tuple[int, dict]:
                self._event(action, step, False, message)
                return status, self.snapshot() | {
                    "error": message,
                    "last": dict(action=action, ok=False, message=message),
                }

            if key in self.seen:
                return reject("重复请求，未再次执行")
            if len(self.seen) >= 100_000:
                if not stop:
                    return reject("本次模拟已达请求上限，请导出记录后重启")
                if self.state["stopped"]:
                    return reject("已处于停止锁定状态")
            else:
                self.seen.add(key)
            if not stop and (self.stopping.is_set() or body["seq"] != self.state["seq"]):
                return reject("状态已变化，请同步后再操作")
            if not stop and not 0 <= time.monotonic() - arrived <= BODY_SECONDS:
                return reject("请求已超时，请刷新状态")
            s = self.snapshot()
            if action == "stop":
                s.update(enabled=False, stopped=True)
                message = "已停止并锁定，请手动启用"
            elif action == "enable":
                s.update(enabled=True, stopped=False)
                message = "已启用模拟单步"
            elif action == "disable":
                s.update(enabled=False)
                message = "已禁用，停止锁定仍有效" if s["stopped"] else "已禁用模拟单步"
            elif action == "reset":
                s.update(arm=[0] * 6, hand=[0] * 4, torso=[0] * 2)
                message = "模拟已复原" if s["enabled"] else "模拟已复原，仍未启用"
            elif not s["enabled"] or s["stopped"]:
                return reject("已锁定，请先手动启用" if s["stopped"] else "未启用，请先启用模拟")
            else:
                for name in ("arm", "hand"):
                    s[name] = s[name].copy()
                try:
                    message = move(s, action, step)
                except ValueError as exc:
                    return reject(str(exc), 422)
            if not stop and self.stopping.is_set():
                return reject("停止优先，已取消本次操作")
            s.update(seq=s["seq"] + 1, last=dict(action=action, ok=True, message=message))
            self.state = s
            self._event(action, step, True, message)
            return 200, self.snapshot()
        finally:
            if stop:
                self.stopping.clear()
            self.lock.release()
