"""Pure XW5800 single-step target arithmetic. Never imported by the HTTP process.

A result is an unexecuted geometric proposal. The caller must retain ownership,
tracking, trajectory, collision, watchdog and handoff checks in the existing stack.
"""

from dataclasses import dataclass
from math import cos, isfinite, radians, sin, sqrt

from panel import ARM, HAND, increment

BASE_FRAME = "left_base_link"
G3 = ("left_g3_l41j", "left_g3_l32j", "left_g3_l31j", "left_g3_l11j")
PAIR = ("leg_link_joint", "waist_link_joint")
# Motion arm_left_g3_body_guard.urdf caps all four at 1.5707963 rad. Keep the tighter l41j guard.
HAND_MAX = (1.4835, 1.5707963, 1.5707963, 1.5707963)
LOWER = (-3.0415, 0.0, -2.8458, -1.5349, -2.6652, -0.7522, -1.5208)
UPPER = (1.9234, 1.5307, 2.8458, 1.5349, 3.0415, 0.7522, 1.5208)
MARGIN = (0.03, 0.005, 0.03, 0.03, 0.03, 0.005, 0.03)


def require(condition: bool, message: str) -> None:
    if not condition:
        raise ValueError(message)


def vector(values: tuple, count: int) -> None:
    require(
        isinstance(values, tuple)
        and len(values) == count
        and all(type(v) in (float, int) and isfinite(v) for v in values),
        "反馈必须是指定维度的有限值",
    )


@dataclass(frozen=True)
class Guard:
    feedback_s: float
    generation: int
    observed_generation: int
    exclusive: bool
    stopped: bool
    interlocks_ok: bool

    def check(self, now_s: float) -> None:
        vector((now_s, self.feedback_s), 2)
        require(0 <= now_s - self.feedback_s <= 0.25, "反馈过时或时间基准错误")
        require(
            type(self.generation) is int
            and self.generation > 0
            and type(self.observed_generation) is int
            and self.observed_generation == self.generation
            and self.exclusive is True
            and self.stopped is False
            and self.interlocks_ok is True,
            "未确认独占、代号或保护状态",
        )


def _unit(q):
    vector(q, 4)
    n = sqrt(sum(x * x for x in q))
    require(abs(n - 1) < 1e-5, "姿态或坐标标定不是单位四元数")
    return tuple(x / n for x in q)


def _mul(a, b):
    x, y, z, w = a
    i, j, k, scalar = b
    return (
        w * i + x * scalar + y * k - z * j,
        w * j - x * k + y * scalar + z * i,
        w * k + x * j - y * i + z * scalar,
        w * scalar - x * i - y * j - z * k,
    )


def _inverse(q):
    x, y, z, w = q
    return (-x, -y, -z, w)


def _rpy(angles):
    q = (0, 0, 0, 1)
    for i, angle in enumerate(angles):
        half = radians(angle) / 2
        parts = [0.0, 0.0, 0.0, cos(half)]
        parts[i] = sin(half)
        q = _mul(parts, q)
    return q


def check_arm_joints(joints_rad: tuple) -> None:
    vector(joints_rad, 7)
    for i, (q, lo, hi, m) in enumerate(zip(joints_rad, LOWER, UPPER, MARGIN, strict=True), 1):
        require(lo + m <= q <= hi - m, f"左臂 J{i} 超出含余量限位")


def pose_target(
    action: str,
    step: str,
    *,
    guard: Guard,
    now_s: float,
    frame: str,
    base_q_panel: tuple,
    pose_m_xyzw: tuple,
    joints_rad: tuple,
    rpy_deg: tuple,
) -> tuple:
    """Express a panel-axis increment in the calibrated left base, before IK validation."""
    guard.check(now_s)
    axis, delta = increment(action, step)
    require(axis in ARM and frame == BASE_FRAME, "动作或左臂坐标系不符")
    vector(pose_m_xyzw, 7)
    vector(rpy_deg, 3)
    check_arm_joints(joints_rad)
    basis = _unit(base_q_panel)
    orientation = _unit(pose_m_xyzw[3:])
    xyz = pose_m_xyzw[:3]
    i = ARM.index(axis)
    if i < 3:
        d = [0.0, 0.0, 0.0, 0.0]
        d[i] = delta / 1000.0
        xyz_delta = _mul(_mul(basis, d), _inverse(basis))[:3]
        xyz = tuple(x + dx for x, dx in zip(xyz, xyz_delta, strict=True))
    else:
        angles = list(rpy_deg)
        angles[i - 3] += delta
        require(abs(angles[1]) < 90 and abs(rpy_deg[1]) < 90, "俯仰超出姿态表示范围")
        # Preserve the same Rz Ry Rx convention even after several different increments.
        difference = _mul(_rpy(angles), _inverse(_rpy(rpy_deg)))
        base_delta = _mul(_mul(basis, difference), _inverse(basis))
        orientation = _unit(_mul(base_delta, orientation))
    return xyz + orientation


def hand_target(
    action: str,
    step: str,
    *,
    guard: Guard,
    now_s: float,
    names: tuple,
    measured_rad: tuple,
    opened_rad: tuple,
    closed_rad: tuple,
    homed: bool,
) -> tuple:
    """Use an explicitly calibrated stroke for each physical slot; no guessed thumb direction."""
    guard.check(now_s)
    axis, delta = increment(action, step)
    require(names == G3 and homed is True and (axis in HAND or axis == "grip"), "左手代际、槽序、回零或动作未确认")
    for sample in (measured_rad, opened_rad, closed_rad):
        vector(sample, 4)
        require(all(0 <= q <= upper - 0.02 for q, upper in zip(sample, HAND_MAX, strict=True)), "左手角度超出保护范围")
    target = list(measured_rad)
    for i, (q, opened, closed) in enumerate(zip(measured_rad, opened_rad, closed_rad, strict=True)):
        require(opened != closed and min(opened, closed) <= q <= max(opened, closed), "请先核对手指标定范围")
        if axis == "grip" or HAND[i] == axis:
            value = q + (closed - opened) * delta / 100
            target[i] = min(max(opened, closed), max(min(opened, closed), value))
            require(abs(target[i] - q) <= 0.1, "手部步长过大，须由受保护轨迹分段")
    require(tuple(target) != measured_rad, "手部已到边界")
    return tuple(target)
