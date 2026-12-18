"""Poses as `[x, y, z, qx, qy, qz, qw]` and the frames of the XW5800 pose cards, with numpy only (xw5800_ik has the same
functions but imports pinocchio; check_pose_math.py compares the two)."""

from __future__ import annotations

import numpy as np


def quat_to_R(quat) -> np.ndarray:
    x, y, z, w = np.asarray(quat, dtype=np.float64) / np.linalg.norm(quat)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])  # fmt: skip


def R_to_quat(R) -> np.ndarray:
    """A unit quaternion `[x, y, z, w]` with w >= 0."""
    R = np.asarray(R, dtype=np.float64)
    trace = R[0, 0] + R[1, 1] + R[2, 2]
    if trace > 0:
        s = 2 * np.sqrt(trace + 1)
        q = np.array([(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, s / 4])
    else:
        i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2 * np.sqrt(1 + R[i, i] - R[j, j] - R[k, k])
        q = np.zeros(4)
        q[i], q[j], q[k], q[3] = s / 4, (R[j, i] + R[i, j]) / s, (R[k, i] + R[i, k]) / s, (R[k, j] - R[j, k]) / s
    q /= np.linalg.norm(q)
    return q if q[3] >= 0 else -q


def rot6d_to_R(a6) -> np.ndarray:
    """The rotation whose first two columns are (the orthonormalised) `a6[:3]` and `a6[3:]`."""
    a6 = np.asarray(a6, dtype=np.float64)
    x = a6[:3] / np.linalg.norm(a6[:3])
    y = a6[3:6] - (x @ a6[3:6]) * x
    y /= np.linalg.norm(y)
    return np.stack([x, y, np.cross(x, y)], axis=1)


def frame(pose, hand) -> np.ndarray:
    """A pose and the hand's four joints -> the 13 values of a card's frame: `[xyz, R.col0, R.col1, hand(4)]`."""
    pose = np.asarray(pose, dtype=np.float64)
    R = quat_to_R(pose[3:7])
    return np.concatenate([pose[:3], R[:, 0], R[:, 1], np.asarray(hand, dtype=np.float64)]).astype(np.float32)


def absolute(anchor, relative9) -> np.ndarray:
    """`[xyz, R.col0, R.col1]` in the anchor pose's frame -> the pose in the anchor's base: T(anchor) @ T(relative)."""
    anchor, relative9 = np.asarray(anchor, dtype=np.float64), np.asarray(relative9, dtype=np.float64)
    R = quat_to_R(anchor[3:7])
    return np.concatenate([anchor[:3] + R @ relative9[:3], R_to_quat(R @ rot6d_to_R(relative9[3:9]))])


def relative(anchor, pose) -> np.ndarray:
    """A pose in the anchor pose's frame, as the 9 values `[xyz, R.col0, R.col1]`: the inverse of `absolute`."""
    anchor, pose = np.asarray(anchor, dtype=np.float64), np.asarray(pose, dtype=np.float64)
    R = quat_to_R(anchor[3:7])
    turned = R.T @ quat_to_R(pose[3:7])
    return np.concatenate([R.T @ (pose[:3] - anchor[:3]), turned[:, 0], turned[:, 1]])


def interpolate(a, b, weight: float) -> np.ndarray:
    """The pose `weight` of the way from a to b: position linearly, rotation along the geodesic."""
    a, b = np.asarray(a, dtype=np.float64), np.asarray(b, dtype=np.float64)
    qa, qb = a[3:7] / np.linalg.norm(a[3:7]), b[3:7] / np.linalg.norm(b[3:7])
    dot = float(qa @ qb)
    if dot < 0:
        qb, dot = -qb, -dot
    if dot > 0.999999:
        q = qa + weight * (qb - qa)
    else:
        theta = np.arccos(dot)
        q = (np.sin((1 - weight) * theta) * qa + np.sin(weight * theta) * qb) / np.sin(theta)
    return np.concatenate([(1 - weight) * a[:3] + weight * b[:3], q / np.linalg.norm(q)])


def distance(a, b) -> tuple[float, float]:
    """(metres, radians) between two poses."""
    a, b = np.asarray(a, dtype=np.float64), np.asarray(b, dtype=np.float64)
    dot = abs(float((a[3:7] / np.linalg.norm(a[3:7])) @ (b[3:7] / np.linalg.norm(b[3:7]))))
    return float(np.linalg.norm(a[:3] - b[:3])), float(2 * np.arccos(min(1.0, dot)))
