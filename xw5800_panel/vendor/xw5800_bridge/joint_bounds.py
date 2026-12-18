"""joint_bounds.py: keep a gear's rows inside the left arm's joint limits, by projecting them onto what the arm can
reach (2026-12-02).

Why: the cards were trained on teleoperation of the old stack with the same joint contract, but a run here asked for
poses that this build's Control cannot reach -- its limits are a little tighter than the URDF's (J2 inner -0.1792 vs
-0.2094, J4 +/-1.5349 vs 1.5708, J7 upper 1.5208 vs 1.5708). Reconstructed offline from the recorded end poses of
run 1202-213021-stream, the commands sat on J2's lower limit in 212 of 1431 samples, J4's in 554 and J7's in 43; 40%
of the seconds-long tail could not be reached within 3 mm (up to 37 mm out). There the arm held at the limit while
the target kept asking past it, and the measured end moved at 2.8 Hz with a 4 mm amplitude (Motion's log: the
collision damper cycling at the same rate) while the commanded reference had no such component.

What this does: each row whose inverse kinematics (this arm's chain, that same joint contract, a margin off the
limits) lands inside the limits is left byte for byte alone. A row that would need a joint past a limit is replaced by
the pose that joint clamped gives (forward kinematics of the clamped solution), so the target is one the arm can
actually hold -- no more target beyond the stop. The shift is capped per row.

The margin is per joint (`MARGIN`), not one number for all seven: J2's lower side is a hard 0 that the grasp works
right against, so a blanket 0.03 rad was taking away the part of its range the task needs (2026-12-08).

The chain below is the left arm as the ROBOT has it: the seven joints and the tool point of Motion's own model
(mc-motion `app/models/xw5800_2c_g3/arm_left_g3/arm_left_g3_body_guard.urdf`, synced from robot_descriptions
`xw5800_2c` 3d3e8dd; the v1.5 flange `tool_fixed` 0.05462 m). Checked joint by joint against that file and against
upstream 9da0204 on 2026-12-09: every `origin` of joints 1..7 agrees to the last digit, in xyz and in rpy, and the
tool point was the one thing that did not -- it was the old arm_app URDF's 0.09321 m until then, which put this
chain 38.59 mm past the robot's own tool.

So the rows handed to `project_rows` are in the ROBOT's frame, not a card's: a card whose poses sit elsewhere
(`profiles.tool_shift_m`) is moved into this frame by the caller and back out afterwards (run_stream.shape_chunk).
The limits are Control's (control/manager joint_limits, contract b8be8b278ff2, read 2026-12-02).
"""

from __future__ import annotations

import dataclasses

import numpy as np

# joint1..joint7: (xyz, rpy), axis +z, then the fixed tool. Values from the robot's own model (see the docstring).
JOINTS = [
    ((0.0, 0.0, 0.06), (0.0, 0.0, 0.0)),
    ((0.0226, 0.0, 0.0), (1.5708, -1.5708, 0.0)),
    ((0.0, -0.3794, 0.0), (1.5708, 0.0, 0.0)),
    ((0.0, 0.0, 0.0), (1.5708, -1.570796327, 0.0)),
    ((0.115, -0.213, 0.0), (-1.5708, -3.141592654, 3.1416)),
    ((0.0, 0.0, 0.0), (1.5708, -1.5708, 0.0)),
    ((0.0, 0.0, 0.0), (1.5708, -1.5708, 0.0)),
]
# Motion's `tool_fixed` for the left arm: the v1.5 flange. `profiles.MOTION_TOOL_M` is this same number, and the
# test holds the two together.
TOOL = ((0.0, -0.05462, 0.0), (1.5708, 0.0, 0.0))
# Control's limits of the left arm (arm_left_joint1..7), with J2's inner side at 0 instead of the contract's -0.1792:
# Motion's teleop Servo keeps J2 inner at 0 (teleop_j2_inner_guard, application_node.cpp) and its reset refuses a
# measured pose a hair below it ("Invalid reset joint pose", 2026-12-03: the arm rests on the J2 stop at -0.0002). A
# target that leaves J2 at or under 0 parks the arm there and the next start fails, so commands stay off that stop.
LOWER = np.array([-3.0415, 0.0, -2.8458, -1.5349, -2.6652, -0.7522, -1.5208])
UPPER = np.array([1.9234, 1.5307, 2.8458, 1.5349, 3.0415, 0.7522, 1.5208])
# How far off each limit a solution is kept, per joint (2026-12-08). 0.03 rad everywhere was costing J2 the part of
# its range the task actually uses: J2's hard lower side IS 0 (Motion's teleop_j2_inner_guard, not a soft stop), and
# the grasp sits at J2 ~ 0.004. Measured on the 1,924 old grasping poses: margin 0.03 rewrote 28.9% of the rows and
# moved them 13.5 mm at p90; 0.005 rewrote 11% and moved every one of them by at most 1.8 mm; 0.004 rewrote 2.4%,
# at most 1.14 mm. So J2 and J6 -- the two whose working range the limits actually bite into -- get 0.005 and the
# rest keep 0.03. A scalar may still be passed to `project_rows` (it then applies to all seven).
MARGIN = np.array([0.03, 0.005, 0.03, 0.03, 0.03, 0.005, 0.03])
# A rewritten row whose pose moved less than this is reachable for every practical purpose (the margin alone can
# move it by a millimetre): it is not counted as the arm being asked for what it cannot do. run_stream.py's
# BLOCKED_SHARE counts the rows over this, not the rewritten ones -- with a 0.005 margin a grasp at J2 ~ 0.004
# rewrites every row by a fraction of a millimetre, and counting those sent the run home after two chunks.
BLOCKED_MOVE_M = 0.0015


def _rot(rpy) -> np.ndarray:
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def _m(xyz, rpy) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = _rot(rpy), xyz
    return t


def _axis_rot(q: float) -> np.ndarray:
    c, s = np.cos(q), np.sin(q)
    t = np.eye(4)
    t[:3, :3] = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return t


_BASE = [_m(xyz, rpy) for xyz, rpy in JOINTS] + [_m(*TOOL)]
_ROT = [_axis_rot(0.0) for _ in range(7)]


def fk(q) -> np.ndarray:
    """The tool pose (4x4) of joint angles `q` (arm joints 1..7)."""
    t = np.eye(4)
    for i in range(7):
        t = t @ _BASE[i] @ _axis_rot(float(q[i]))
    return t @ _BASE[7]


def _pose_error(t: np.ndarray, p, q) -> np.ndarray:
    """6-vector: position error (m) and rotation-error vector (rad) from the tool pose `t` to target (p, qxyzw)."""
    ep = t[:3, 3] - np.asarray(p)
    qt = _quat_of(t[:3, :3])
    d = _quat_mul(qt, _quat_conj(np.asarray(q)))
    if d[3] < 0:
        d = -d
    n = np.linalg.norm(d[:3])
    ev = np.zeros(3) if n < 1e-12 else d[:3] / n * (2 * np.arctan2(n, d[3]))
    return np.concatenate([ep, ev])


def _quat_of(r: np.ndarray) -> np.ndarray:
    w = np.sqrt(max(0.0, 1 + r[0, 0] + r[1, 1] + r[2, 2])) / 2
    if w > 1e-8:
        return np.array(
            [(r[2, 1] - r[1, 2]) / (4 * w), (r[0, 2] - r[2, 0]) / (4 * w), (r[1, 0] - r[0, 1]) / (4 * w), w]
        )
    i = int(np.argmax(np.diag(r)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = np.sqrt(max(0.0, 1 + r[i, i] - r[j, j] - r[k, k])) * 2
    q = np.zeros(4)
    q[i], q[j], q[k], q[3] = s / 4, (r[i, j] + r[j, i]) / s, (r[i, k] + r[k, i]) / s, (r[k, j] - r[j, k]) / s
    return q


def _quat_conj(q) -> np.ndarray:
    return np.array([-q[0], -q[1], -q[2], q[3]])


def _quat_mul(a, b) -> np.ndarray:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array(
        [
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        ]
    )


def _rotvec_of(t: np.ndarray) -> np.ndarray:
    return _pose_error(t, t[:3, 3], _quat_of(t[:3, :3]))[3:]


def ik(pose, seed, lower=LOWER, upper=UPPER, iterations: int = 40, damping: float = 1e-3):
    """Damped least squares from `seed` toward `pose` [x y z qx qy qz qw]; returns (q clamped to [lower, upper],
    position error in m, rotation error in rad)."""
    q = np.clip(np.asarray(seed, dtype=np.float64), lower, upper)
    e = np.ones(6)
    delta = 1e-6
    for _ in range(iterations):
        t = fk(q)
        e = _pose_error(t, pose[:3], pose[3:])
        if np.linalg.norm(e[:3]) < 1e-5 and np.linalg.norm(e[3:]) < 1e-4:
            break
        jac = np.empty((6, 7))
        for i in range(7):
            qq = q.copy()
            qq[i] += delta
            jac[:, i] = (_pose_error(fk(qq), pose[:3], pose[3:]) - e) / delta
        step = -jac.T @ np.linalg.solve(jac @ jac.T + damping * np.eye(6), e)
        step = np.clip(step, -0.2, 0.2)
        q = np.clip(q + step, lower, upper)
    t = fk(q)
    e = _pose_error(t, pose[:3], pose[3:])
    return q, float(np.linalg.norm(e[:3])), float(np.linalg.norm(e[3:]))


@dataclasses.dataclass(frozen=True)
class Projection:
    """What `project_rows` did to a chunk."""

    rows: np.ndarray
    # Rows replaced by the pose a clamped joint gives, whatever the size of the replacement.
    rewritten: int
    # Of those, the rows whose pose moved more than `blocked_move_m`: the arm really cannot do what was asked.
    blocked: int
    # The joints the rewritten rows sit at, as (index, -1 lower / +1 upper).
    hit: list[tuple[int, int]]
    # The largest a row moved, in metres (0 when nothing was rewritten).
    max_move_m: float


def project_rows(
    poses: np.ndarray,
    seed=None,
    fixed: int = 0,
    margin=None,
    max_shift: float = 0.06,
    blocked_move_m: float = BLOCKED_MOVE_M,
) -> Projection:
    """Rows (n, 7 poses in the training frame) with any row needing a joint past its limit replaced by the pose the
    clamped joint gives, which is the nearest pose the arm can hold (2026-12-04: weighting height or orientation in
    the solve moved the replacement by the same 5 mm up, so no sideways slide exists at that boundary). Rows
    0..fixed-1 are left alone (the join to what Motion follows). A row already reachable inside the limits is
    returned unchanged.

    `margin` is per joint (`MARGIN`); a single number still applies to all seven. Returns a `Projection`, which
    separates the rows that were rewritten at all from the ones the rewrite actually moved (`blocked`): only the
    latter mean the arm is being asked for what it cannot reach."""
    poses = np.asarray(poses, dtype=np.float64).copy()
    margin = MARGIN if margin is None else np.broadcast_to(np.asarray(margin, dtype=np.float64), (7,))
    lower, upper = LOWER + margin, UPPER - margin
    q = None if seed is None else np.clip(np.asarray(seed, dtype=np.float64), lower, upper)
    rewritten = blocked = 0
    worst = 0.0
    hit: set[tuple[int, int]] = set()
    for i in range(len(poses)):
        if q is None:
            q, ep, er = ik(poses[i], (LOWER + UPPER) / 2, lower, upper)
        else:
            q, ep, er = ik(poses[i], q, lower, upper)
        if i < fixed or (ep < 1e-4 and er < 1e-3):
            continue
        t = fk(q)
        new = np.concatenate([t[:3, 3], _quat_of(t[:3, :3])])
        shift = float(np.linalg.norm(new[:3] - poses[i, :3]))
        if shift > max_shift:
            new[:3] = poses[i, :3] + (new[:3] - poses[i, :3]) * (max_shift / shift)
            shift = max_shift
        poses[i] = new
        rewritten += 1
        blocked += shift > blocked_move_m
        worst = max(worst, shift)
        for j in range(7):
            if q[j] - lower[j] < 1e-3:
                hit.add((j, -1))
            elif upper[j] - q[j] < 1e-3:
                hit.add((j, 1))
    return Projection(rows=poses, rewritten=rewritten, blocked=blocked, hit=sorted(hit), max_move_m=worst)
