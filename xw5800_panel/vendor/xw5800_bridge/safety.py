"""Limits every target passes through before it is sent to the XW5800 left arm and its G3 hand.

The numbers come from arm-2c, configs/projects/ARM_APP/left_arm/arm_models.json: the arm's revision-11 profile
(`xw5800_2c_left_v1`; the recordings of this robot fit it and not revision 10) and the G3 combination. arm-2c clamps
positions itself, but it has no rejection of a target far from the last one, so the step is limited here.
"""

import pathlib

import numpy as np

ARM_JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7")
HAND_JOINTS = ("g3_l11j", "g3_l31j", "g3_l32j", "g3_l41j")
# The limits of the left arm's URDF (xw5800_client/urdf/left.urdf), which are the ones arm-2c enforces on the robot of
# 2026-11-23 (FZJAC6B0000B64410008): its teleoperation commands stay within them by 0.004 rad (joint2 never below
# 0.004, joint7 never above 1.1777, joint6 within +-0.741), and a servo target outside them is refused whole: arm-2c
# keeps its last target and every joint stands still (run 1123-223345: joint2 asked to go to -0.005). The table used
# until then (arm_models.json revision 11: joint2 from -0.2094, joint6 +-0.7854, joint7 to 1.2217, joint4 +-1.5708) let
# such targets through.
ARM_LIMITS = np.array(
    [
        [-3.141592654, 1.923495408],
        [0.0, 1.530796327],
        [-2.839793266, 2.839793266],
        [-1.530796327, 1.530796327],
        [-2.665260341, 3.141592654],
        [-0.745398163, 0.745398163],
        [-1.530796327, 1.181730476],
    ]
)
HAND_LIMITS = np.array([[0.0, 1.5708], [0.0, 1.5708], [0.0, 1.5708], [0.0, 1.4835]])
# Kept just inside the arm's limits; the hand is commanded down to 0 in the recordings, so only its upper end has one.
ARM_MARGIN = 0.005  # arm-2c's own servo margin is 0.004
HAND_UPPER_MARGIN = 0.02
LOWER = np.concatenate([ARM_LIMITS[:, 0] + ARM_MARGIN, HAND_LIMITS[:, 0]])
UPPER = np.concatenate([ARM_LIMITS[:, 1] - ARM_MARGIN, HAND_LIMITS[:, 1] - HAND_UPPER_MARGIN])


class WristMap:
    """Distance (m) between the meshes of link5 and link7 over (joint6, joint7), bilinear; from the folding client
    (`xw5800_client/xw5800_ik.py`, measured against arm_app 0.5.4). arm-2c takes no servo target whose wrist is in
    contact there: it keeps its last target, for every joint, and the arm stands still while the stream goes on
    (run 1123-222212: the model asked for joint6 -0.69 with joint7 still at 0.98)."""

    def __init__(
        self, path: pathlib.Path = pathlib.Path(__file__).with_name("wrist_distance_map.npz"), side: str = "left"
    ) -> None:
        data = np.load(path)
        self.g6, self.g7, self.distance = data[f"{side}_g6"], data[f"{side}_g7"], data[f"{side}_D"]
        self.h6, self.h7 = self.g6[1] - self.g6[0], self.g7[1] - self.g7[0]

    def d(self, q6: float, q7: float) -> float:
        x = min(max((q6 - self.g6[0]) / self.h6, 0.0), len(self.g6) - 1.000001)
        y = min(max((q7 - self.g7[0]) / self.h7, 0.0), len(self.g7) - 1.000001)
        i, j = int(x), int(y)
        u, v = x - i, y - j
        table = self.distance
        return float(
            (1 - u) * (1 - v) * table[i, j]
            + u * (1 - v) * table[i + 1, j]
            + (1 - u) * v * table[i, j + 1]
            + u * v * table[i + 1, j + 1]
        )

    def grad(self, q6: float, q7: float) -> np.ndarray:
        return np.array(
            [
                (self.d(q6 + self.h6, q7) - self.d(q6 - self.h6, q7)) / (2 * self.h6),
                (self.d(q6, q7 + self.h7) - self.d(q6, q7 - self.h7)) / (2 * self.h7),
            ]
        )

    def step(self, a: np.ndarray, b: np.ndarray, margin: float) -> np.ndarray:
        """(joint6, joint7) from `a` toward `b` that keeps `margin` of distance: stops at the edge and slides along it.
        From inside the margin only moves that open the gap are taken (`xw5800_ik.PinDLS._wrist_project`)."""
        a, b = np.asarray(a, dtype=np.float64), np.asarray(b, dtype=np.float64)
        if self.d(*b) >= margin:
            return b
        here = self.d(*a)
        if here < margin:
            return b if self.d(*b) > here else a
        low, high = 0.0, 1.0
        for _ in range(14):
            middle = 0.5 * (low + high)
            if self.d(*(a + middle * (b - a))) >= margin:
                low = middle
            else:
                high = middle
        edge = a + low * (b - a)
        gradient = self.grad(*edge)
        norm = float(np.linalg.norm(gradient))
        if norm > 0:
            rest = b - edge
            into = float(rest @ gradient / norm)
            if into < 0:
                rest = rest - into * gradient / norm  # without the part that goes into the region
            for fraction in (1.0, 0.5, 0.25):
                candidate = edge + fraction * rest
                if self.d(*candidate) >= margin:
                    return candidate
        return edge


# Mesh distance kept between link5 and link7. The folding client keeps 0.1 mm and names 0.3 mm for when arm_app still
# refuses; teleoperation's own commands of 2026-11-23 come no nearer than 0.23 mm.
WRIST_MARGIN_M = 0.0003


class Limiter:
    """Clamps a target `[arm(7), hand(4)]` to the joint limits, keeps the wrist (joint6, joint7) out of the contact
    region of link5 and link7, and limits the step from the last target sent."""

    def __init__(self, max_arm_speed: float, max_hand_speed: float) -> None:
        self.max_speed = np.concatenate([np.full(7, max_arm_speed), np.full(4, max_hand_speed)])
        self.last: np.ndarray | None = None
        # How often each limit changed a target, for the summary at the end of a run.
        self.position_clamped = np.zeros(11, dtype=int)
        self.speed_clamped = np.zeros(11, dtype=int)
        self.calls = 0
        self.wrist = WristMap()
        self.wrist_held = 0  # targets whose wrist was kept at the edge of the contact region

    def reset(self, measured: np.ndarray) -> None:
        """Starts from the measured joints: the first targets are steps away from where the robot is."""
        self.last = np.clip(np.asarray(measured, dtype=np.float64), LOWER, UPPER)

    def __call__(self, target: np.ndarray, dt: float) -> np.ndarray:
        if self.last is None:
            raise RuntimeError("Limiter.reset(measured) has to be called first")
        target = np.asarray(target, dtype=np.float64)
        if target.shape != (11,) or not np.all(np.isfinite(target)):
            raise ValueError(f"A target is 11 finite joint positions, got {target}")
        inside = np.clip(target, LOWER, UPPER)
        step = self.max_speed * dt
        safe = np.clip(inside, self.last - step, self.last + step)
        # Last, so that what is sent is what was checked: the wrist's step from the last target, kept out of contact.
        wrist = self.wrist.step(self.last[5:7], safe[5:7], WRIST_MARGIN_M)
        self.wrist_held += int(np.any(wrist != safe[5:7]))
        self.calls += 1
        self.position_clamped += inside != target
        self.speed_clamped += safe != inside
        safe[5:7] = wrist
        self.last = safe
        return safe

    def summary(self) -> str:
        names = (*ARM_JOINTS, *HAND_JOINTS)
        rows = [
            f"{name}: limit {p}, speed {s}"
            for name, p, s in zip(names, self.position_clamped, self.speed_clamped, strict=True)
            if p or s
        ]
        wrist = f"; wrist kept out of contact in {self.wrist_held}" if self.wrist_held else ""
        return f"{self.calls} targets; clamped -> " + ("; ".join(rows) if rows else "none") + wrist
