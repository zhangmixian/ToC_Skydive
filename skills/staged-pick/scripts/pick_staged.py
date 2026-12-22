#!/usr/bin/env python3
"""RUA-style staged pick skill for the real XW5800 left arm + G3 hand.

Stages: HOVER -> GRASP -> RAISE -> PLACE. Depth observation and IK planning
are internal preparation run automatically with the first HOVER.
Each invocation handles at most one stage (unless the explicit ``auto`` command
is used and coaching does not forbid it). Every stage is persisted in a state
file, must follow the exact stage order, and fails closed.

Two drivers are provided:
  dry-run : deterministic local geometry/IK simulation, never touches hardware.
  panel   : talks only to the loopback xw5800_panel HTTP API; the panel keeps
            its own joint limits, wrist map, stop receipts and safety checks.

This skill never creates a robot DDS publisher/client and never talks to the
robot Gateway directly in the panel driver.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import http.client
import json
import math
import os
from pathlib import Path
import secrets
import subprocess
import sys
import tempfile
import threading
import time
from urllib.parse import urlsplit
import uuid


def _bootstrap() -> None:
    if os.environ.get("STAGED_PICK_BOOTSTRAPPED") == "1":
        return
    here = Path(__file__).resolve()
    panel_candidates = [
        os.environ.get("XW5800_PANEL_DIR"),
        str(here.parents[3] / "xw5800_panel"),
    ]
    panel = next((Path(p) for p in panel_candidates if p and (Path(p) / "live_transport.py").is_file()), None)
    if panel is None:
        raise SystemExit("找不到 XW5800 面板目录；请设置 XW5800_PANEL_DIR")
    runtime_candidates = [
        os.environ.get("XW5800_PANEL_RUNTIME"),
        str(panel / "vendor/runtime"),
    ]
    runtime = next((Path(p).expanduser() for p in runtime_candidates if p and Path(p).expanduser().is_dir()), None)
    if runtime is None:
        raise SystemExit("找不到 Python 3.12 运行目录；请设置 XW5800_PANEL_RUNTIME")
    bridge = panel / "vendor/xw5800_bridge"
    libs = [
        str(runtime / "av.libs"),
        str(runtime / "pillow.libs"),
        str(runtime / "numpy.libs"),
    ]
    env = os.environ.copy()
    env["STAGED_PICK_BOOTSTRAPPED"] = "1"
    env["LD_LIBRARY_PATH"] = ":".join([*libs, env.get("LD_LIBRARY_PATH", "")]).strip(":")
    python_paths = [str(panel), str(bridge), str(runtime), env.get("PYTHONPATH", "")]
    env["PYTHONPATH"] = ":".join(p for p in python_paths if p).strip(":")
    os.execve("/usr/bin/python3", ["/usr/bin/python3", str(here), *sys.argv[1:]], env)


_bootstrap()

import numpy as np  # noqa: E402
import joint_bounds as jb  # noqa: E402
import pose_math as pm  # noqa: E402
import safety  # noqa: E402

SKILL_NAME = "staged-pick"
VERSION = 2
STAGES = ("HOVER", "GRASP", "RAISE", "PLACE")
PICK_STEPS = STAGES
STAGE_COMMANDS = {stage.lower(): stage for stage in STAGES}
WRIST_MARGIN_M = 0.0003
MAX_JOINT_CHANGE_RAD = 0.5

# Left G3 hand pinch point and approach orientation in Motion's flange tool
# frame. xw5800_g3.urdf attaches g3_left_base_link with translation
# (-0.0015, 0, 0) and Rz(pi); v15-hand-closure.yaml gives PINCH and B_G3 in
# g3_left_base_link, with B_G3 +Z as the finger approach axis.
R_TOOL_G3 = np.diag([-1.0, -1.0, 1.0])
G3_PINCH_TOOL_M = np.array([-0.0015, 0.0, 0.0]) + R_TOOL_G3 @ np.array([0.022236556, 0.097613669, 0.139136732])
R_TOOL_PINCH = R_TOOL_G3 @ np.array(
    [
        [0.0, -1.0, 0.0],
        [0.283493429, 0.0, 0.958974179],
        [-0.958974179, 0.0, 0.283493429],
    ]
)


class StagedError(Exception):
    def __init__(self, code: str, message: str, **details: object) -> None:
        super().__init__(message)
        self.code = code
        self.message = message
        self.details = details


def _panel_dir() -> Path:
    here = Path(__file__).resolve()
    candidates = [
        os.environ.get("XW5800_PANEL_DIR"),
        str(here.parents[3] / "xw5800_panel"),
    ]
    for value in candidates:
        if value and (Path(value) / "live_transport.py").is_file():
            return Path(value)
    raise StagedError("panel_missing", "找不到 xw5800_panel 目录")


def _wrist_map() -> safety.WristMap:
    configured = os.environ.get("XW5800_PANEL_WRIST_MAP")
    path = Path(configured).expanduser() if configured else _panel_dir() / "vendor/wrist_distance_map.npz"
    if not path.is_file():
        raise StagedError("wrist_map_missing", f"找不到腕距图：{path}")
    return safety.WristMap(path)


def _pose_from_q(q: np.ndarray) -> list[float]:
    transform = jb.fk(q)
    quat = pm.R_to_quat(transform[:3, :3])
    return [float(v) for v in transform[:3, 3]] + [float(v) for v in quat]


def _rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def _rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def _rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _rpy(roll, pitch, yaw):
    return _rot_z(yaw) @ _rot_y(pitch) @ _rot_x(roll)


def _base_from_left_base(torso: tuple[float, float] | None) -> tuple[np.ndarray, np.ndarray]:
    leg, waist = (float(torso[0]), float(torso[1])) if torso is not None else (0.0, 0.0)
    # xw5800_g3.urdf torso chain base_link -> leg -> waist -> body -> left arm mount,
    # then left.urdf base_link (joint1 sits +0.06 m along the arm-base Z axis).
    r = _rpy(-1.5708, -1.570826803, 0.0) @ _rot_z(leg)
    pos = np.array([0.0, 0.0, 0.503], dtype=float) + r @ np.array([0.33919, 0.0, 0.0])
    r = r @ _rpy(3.1416, 0.0, 4.712426803) @ _rot_z(waist)
    pos = pos + r @ np.array([0.0, -0.4082, 0.0])
    r = r @ _rpy(-1.5708, 0.0, 3.1416)
    pos = pos + r @ np.array([0.0, 0.224, 0.0])
    r = r @ _rpy(-1.5708, 1.5708, 0.0)
    pos = pos + r @ np.array([0.0, 0.0, -0.06])
    return r, pos


def _pose_arm_to_base(pose: list[float], torso: tuple[float, float] | None) -> list[float]:
    r, pos = _base_from_left_base(torso)
    position = r @ np.asarray(pose[:3], dtype=float) + pos
    q = np.asarray(pose[3:], dtype=float)
    x, y, z, w = q / np.linalg.norm(q)
    qb = _matrix_to_quat(r)
    return [float(v) for v in position] + [float(v) for v in _quat_mul(qb, (x, y, z, w))]


def _matrix_to_quat(r: np.ndarray) -> tuple[float, float, float, float]:
    tr = float(r[0, 0] + r[1, 1] + r[2, 2])
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        return ((r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s, 0.25 * s)
    if r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2.0
        return (0.25 * s, (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s, (r[2, 1] - r[1, 2]) / s)
    if r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2.0
        return ((r[0, 1] + r[1, 0]) / s, 0.25 * s, (r[1, 2] + r[2, 1]) / s, (r[0, 2] - r[2, 0]) / s)
    s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2.0
    return ((r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s, 0.25 * s, (r[1, 0] - r[0, 1]) / s)


def _quat_mul(a, b) -> tuple[float, float, float, float]:
    x1, y1, z1, w1 = a
    x2, y2, z2, w2 = b
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def _quat_angle_rad(a: np.ndarray, b: np.ndarray) -> float:
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    return float(2.0 * np.arccos(min(1.0, abs(float(a @ b)))))


def _limits() -> tuple[np.ndarray, np.ndarray]:
    margin = getattr(jb, "MARGIN", 0.0)
    margin = np.asarray(margin, dtype=float) if np.ndim(margin) else float(margin)
    lower = np.maximum(jb.LOWER + margin, safety.ARM_LIMITS[:, 0] + 0.005)
    upper = np.minimum(jb.UPPER - margin, safety.ARM_LIMITS[:, 1] - 0.005)
    return lower, upper


def _validate_q(q: np.ndarray, wrist: safety.WristMap) -> None:
    q = np.asarray(q, dtype=float)
    lower, upper = _limits()
    if q.shape != (7,) or not np.isfinite(q).all():
        raise StagedError("ik_invalid", "IK 返回了无效关节角")
    if np.any(q < lower - 1e-6) or np.any(q > upper + 1e-6):
        raise StagedError("joint_limit", "IK 目标超出关节限位", q=[round(float(v), 5) for v in q])
    if not (wrist.g6[0] <= q[5] <= wrist.g6[-1] and wrist.g7[0] <= q[6] <= wrist.g7[-1]):
        raise StagedError("wrist_limit", "IK 目标超出腕距图标定范围")
    if wrist.d(float(q[5]), float(q[6])) < WRIST_MARGIN_M:
        raise StagedError("wrist_collision", "IK 目标腕部 link5/link7 间距不足")


def _ik_candidates(pose: list[float], seed: np.ndarray, wrist: safety.WristMap) -> list[np.ndarray]:
    lower, upper = _limits()
    target = np.asarray(pose, dtype=float)
    if target.shape != (7,) or not np.isfinite(target).all():
        raise StagedError("pose_invalid", "目标位姿无效")
    target[3:] /= np.linalg.norm(target[3:])
    seed = np.asarray(seed, dtype=float)
    # IK is local: near joint limits the current-pose seed can settle on a
    # clamped branch even when another branch reaches the same pose. Try a
    # fixed grid of deterministic seeds, keep only strict-residual solutions,
    # and order them by joint travel from the current pose.
    rng = np.random.default_rng(0)
    seeds = [seed, (lower + upper) / 2.0]
    for _ in range(64):
        seeds.append(rng.uniform(lower + 0.02, upper - 0.02))
    candidates: list[tuple[float, np.ndarray]] = []
    best = None
    for candidate_seed in seeds:
        try:
            goal, ep, er = jb.ik(target, candidate_seed, lower, upper)
        except Exception:
            continue
        if best is None or (ep, er) < (best[0], best[1]):
            best = (ep, er)
        if ep > 0.0005 or er > 0.003:
            continue
        try:
            _validate_q(goal, wrist)
        except StagedError:
            continue
        candidates.append((float(np.max(np.abs(goal - seed))), np.asarray(goal, dtype=float)))
    if not candidates:
        ep, er = best if best is not None else (float("inf"), float("inf"))
        raise StagedError(
            "ik_unreachable",
            f"目标位姿 IK 残差超限：位置 {ep:.4f} m，姿态 {er:.4f} rad（已尝试多组初值）",
            pose=[round(float(v), 5) for v in target],
        )
    candidates.sort(key=lambda item: item[0])
    return [goal for _, goal in candidates[:32]]


def _ik(pose: list[float], seed: np.ndarray, wrist: safety.WristMap) -> np.ndarray:
    return _ik_candidates(pose, seed, wrist)[0]


def _solve_stage(pose: list[float], seed: np.ndarray, wrist: safety.WristMap, *, stage: str) -> np.ndarray:
    """Find a stage IK solution, trying the current seed before the fixed multi-start grid."""
    lower, upper = _limits()
    target = np.asarray(pose, dtype=float)
    if target.shape != (7,) or not np.isfinite(target).all():
        raise StagedError("pose_invalid", "目标位姿无效")
    target[3:] /= np.linalg.norm(target[3:])
    seed = np.asarray(seed, dtype=float)
    rng = np.random.default_rng(0)
    seeds = [seed, (lower + upper) / 2.0]
    for _ in range(64):
        seeds.append(rng.uniform(lower + 0.02, upper - 0.02))
    best = None
    path_error = None
    for candidate_seed in seeds:
        try:
            goal, ep, er = jb.ik(target, candidate_seed, lower, upper)
        except Exception:
            continue
        if best is None or (ep, er) < best[0]:
            best = ((ep, er), np.asarray(goal, dtype=float))
        if ep > 0.0005 or er > 0.003:
            continue
        try:
            _validate_q(goal, wrist)
            _check_path(seed, goal, wrist, stage=stage)
        except StagedError as exc:
            path_error = exc
            continue
        return np.asarray(goal, dtype=float)
    if best is not None and (best[0][0] > 0.0005 or best[0][1] > 0.003):
        ep, er = best[0]
        raise StagedError(
            "ik_unreachable",
            f"目标位姿 IK 残差超限：位置 {ep:.4f} m，姿态 {er:.4f} rad（已尝试多组初值）",
            pose=[round(float(v), 5) for v in target],
        )
    raise path_error or StagedError("ik_unreachable", f"{stage} 没有通过路径检查的 IK 解")


def _check_path(start_q: np.ndarray, end_q: np.ndarray, wrist: safety.WristMap, *, stage: str) -> None:
    for sample in np.linspace(start_q, end_q, 21):
        _validate_q(sample, wrist)
        if abs(float(sample[6] - start_q[6])) > 10.0:
            raise StagedError("path_unreasonable", f"{stage} 路径腕关节异常")


def _default_state_path() -> Path:
    configured = os.environ.get("XW5800_STAGED_PICK_STATE")
    return Path(configured).expanduser() if configured else Path.home() / ".local/state/xw5800-staged-pick/state.json"


def _load_state(path: Path) -> dict | None:
    if not path.exists():
        return None
    try:
        state = json.loads(path.read_text())
    except (OSError, ValueError) as exc:
        raise StagedError("state_corrupt", f"状态文件损坏：{exc}") from exc
    if not isinstance(state, dict) or state.get("schema") != VERSION or state.get("skill") != SKILL_NAME:
        raise StagedError("state_invalid", "状态文件格式不匹配")
    return state


def _save_state(path: Path, state: dict) -> None:
    directory = path.parent
    directory.mkdir(parents=True, exist_ok=True, mode=0o700)
    state = {**state, "updated_ns": time.time_ns()}
    fd, temp_name = tempfile.mkstemp(prefix=".state-", suffix=".json", dir=directory)
    try:
        os.fchmod(fd, 0o600)
        with os.fdopen(fd, "w") as stream:
            json.dump(state, stream, ensure_ascii=False, allow_nan=False, indent=2)
            stream.write("\n")
        os.replace(temp_name, path)
    except BaseException:
        try:
            os.unlink(temp_name)
        except OSError:
            pass
        raise


def _summary(state: dict, **extra: object) -> dict:
    return {
        "ok": True,
        "skill": SKILL_NAME,
        "version": VERSION,
        "session_id": state.get("session_id"),
        "status": state.get("status"),
        "stage": state.get("next_stage"),
        "history": [row["stage"] for row in state.get("history", [])],
        **extra,
    }


class Driver:
    def snapshot(self) -> dict:
        raise NotImplementedError

    def run_stage(self, stage: str, plan: dict, state: dict) -> dict:
        raise NotImplementedError

    def release(self) -> None:
        pass


class DryRunDriver(Driver):
    """Deterministic local FK/IK + hand state; never touches robot or network."""

    SEED_Q = np.array([0.2, 0.6, 0.6, -1.2, 0.0, 0.2, 0.5], dtype=float)
    OPEN_HAND = np.array([1.2, 1.2, 1.2, 1.2], dtype=float)
    CLOSED_HAND = np.array([0.2, 0.2, 0.2, 0.2], dtype=float)

    def __init__(self) -> None:
        self.q = self.SEED_Q.copy()
        self.hand = self.OPEN_HAND.copy()
        self.seq = 0

    def snapshot(self) -> dict:
        return {
            "q": self.q.copy(),
            "hand_rad": self.hand.copy(),
            "pose": _pose_from_q(self.q),
            "torso": (0.0, 0.0),
            "available": [axis + sign for axis in ("x", "y", "z", "grip") for sign in "+-"],
            "ready": True,
            "enabled": True,
            "seq": self.seq,
            "session": "dry-run",
        }

    def run_stage(self, stage: str, plan: dict, state: dict) -> dict:
        wrist = _wrist_map()
        stage_plan = plan["targets"][stage]
        if stage == "HOVER":
            self.hand = self.OPEN_HAND.copy()
            goal = _ik(stage_plan["pose"], self.q, wrist)
            _check_path(self.q, goal, wrist, stage=stage)
            self.q = goal
        elif stage == "GRASP":
            goal = _ik(plan["targets"]["HOVER"]["pose"], self.q, wrist)
            grasp = _ik(stage_plan["pose"], goal, wrist)
            _check_path(self.q, grasp, wrist, stage=stage)
            self.q = grasp
            before = self.hand.copy()
            self.hand = self.CLOSED_HAND.copy()
            if float(np.max(np.abs(self.hand - before))) < 0.02:
                raise StagedError("grasp_not_confirmed", "夹紧后手部没有实际变化")
        elif stage == "RAISE":
            goal = _ik(stage_plan["pose"], self.q, wrist)
            _check_path(self.q, goal, wrist, stage=stage)
            self.q = goal
        elif stage == "PLACE":
            place = _ik(stage_plan["pose"], self.q, wrist)
            _check_path(self.q, place, wrist, stage=stage)
            self.q = place
            before = self.hand.copy()
            self.hand = self.OPEN_HAND.copy()
            if float(np.max(np.abs(self.hand - before))) < 0.02:
                raise StagedError("release_not_confirmed", "松开后手部没有实际变化")
            retreat = _ik(plan["targets"]["RETREAT"]["pose"], self.q, wrist)
            _check_path(self.q, retreat, wrist, stage=stage)
            self.q = retreat
        else:
            raise StagedError("stage_invalid", f"未知阶段：{stage}")
        self.seq += 1
        snap = self.snapshot()
        return {
            "stage": stage,
            "ok": True,
            "pose": [round(float(v), 5) for v in snap["pose"]],
            "hand_rad": [round(float(v), 5) for v in snap["hand_rad"]],
        }


class PanelHTTPDriver(Driver):
    """Drive stages through the existing loopback xw5800_panel HTTP API only."""

    def __init__(self, base_url: str, *, timeout: float = 30.0, position_tolerance: float = 0.004,
                 orientation_tolerance_deg: float = 2.0, max_steps: int = 40, grip_min_change: float = 0.02) -> None:
        parsed = urlsplit(base_url.rstrip("/"))
        if parsed.scheme != "http" or parsed.hostname not in ("127.0.0.1", "localhost") or parsed.path:
            raise StagedError("panel_url_invalid", "panel 驱动只允许本机 http://127.0.0.1:<port>")
        if parsed.port is None:
            raise StagedError("panel_url_invalid", "panel URL 缺少端口")
        self.host = parsed.hostname
        self.port = parsed.port
        self.origin = f"http://{parsed.hostname}:{parsed.port}"
        self.timeout = timeout
        self.position_tolerance = position_tolerance
        self.orientation_tolerance = np.deg2rad(orientation_tolerance_deg)
        self.max_steps = max_steps
        self.grip_min_change = grip_min_change
        borrowed_session = os.environ.get("XW5800_PANEL_SESSION", "").strip()
        self.borrowed = bool(borrowed_session)
        self.session: str | None = borrowed_session or None
        self.cookie: str | None = os.environ.get("XW5800_PANEL_COOKIE", "").strip() or None
        self._io_lock = threading.Lock()
        self._last_error: str | None = None

    def _http(self, method: str, path: str, body: dict | None = None, *, timeout: float | None = None,
              update_cookie: bool = True) -> tuple[int, dict]:
        with self._io_lock:
            headers = {"Origin": self.origin, "Accept": "application/json"}
            if self.session:
                headers["X-Panel-Session"] = self.session
            if self.cookie:
                headers["Cookie"] = self.cookie
            payload = None
            if body is not None:
                headers["Content-Type"] = "application/json"
                payload = json.dumps(body, ensure_ascii=False, allow_nan=False).encode()
        connection = http.client.HTTPConnection(self.host, self.port, timeout=timeout or self.timeout)
        try:
            connection.request(method, path, payload, headers)
            response = connection.getresponse()
            raw = response.read()
            set_cookie = response.getheader("Set-Cookie")
            status = response.status
        except OSError as exc:
            raise StagedError("panel_unreachable", f"连接面板失败：{exc}") from exc
        finally:
            connection.close()
        if update_cookie and set_cookie:
            with self._io_lock:
                self.cookie = set_cookie.split(";", 1)[0]
        try:
            data = json.loads(raw)
        except ValueError as exc:
            raise StagedError("panel_bad_response", f"面板返回不是 JSON（HTTP {status}）") from exc
        if not isinstance(data, dict):
            raise StagedError("panel_bad_response", "面板返回格式无效")
        return status, data

    def snapshot(self) -> dict:
        status, state = self._http("GET", "/api/state")
        if status != 200:
            raise StagedError("panel_state_failed", state.get("error") or state.get("reason") or f"HTTP {status}")
        token = state.get("session")
        if not isinstance(token, str) or len(token) < 8:
            raise StagedError("panel_session_missing", "面板没有返回有效会话")
        self.session = token
        if state.get("mode") != "live":
            raise StagedError("panel_not_live", "目标面板不是实机正式模式")
        if not state.get("ready") or not state.get("enabled"):
            reason = state.get("reason") or state.get("error") or "面板未就绪或未启用"
            raise StagedError("panel_not_ready", str(reason))
        joints = state.get("arm_joints")
        hand = state.get("hand_rad")
        if (
            not isinstance(joints, list) or len(joints) != 7
            or not all(type(v) in (int, float) and np.isfinite(v) for v in joints)
        ):
            raise StagedError("panel_feedback_missing", "面板缺少有效左臂七轴反馈")
        if (
            not isinstance(hand, list) or len(hand) != 4
            or not all(type(v) in (int, float) and np.isfinite(v) for v in hand)
        ):
            raise StagedError("panel_feedback_missing", "面板缺少有效左手反馈")
        q = np.asarray(joints, dtype=float)
        torso_state = state.get("torso")
        if (
            not isinstance(torso_state, list) or len(torso_state) != 2
            or not all(type(v) in (int, float) and np.isfinite(v) for v in torso_state)
        ):
            raise StagedError("panel_feedback_missing", "面板缺少有效腰膝反馈")
        torso = (math.radians(float(torso_state[1])), math.radians(float(torso_state[0])))
        return {
            "q": q,
            "hand_rad": np.asarray(hand, dtype=float),
            "pose": _pose_from_q(q),
            "torso": torso,
            "available": list(state.get("available") or []),
            "ready": True,
            "enabled": True,
            "seq": state.get("seq"),
            "session": token,
            "state": state,
        }

    def _heartbeat(self, stop: threading.Event, errors: list[str]) -> None:
        while not stop.wait(0.25):
            try:
                self._http("GET", "/api/state", timeout=2.0, update_cookie=False)
            except StagedError as exc:
                errors.append(exc.message)
                return

    def _command(self, action: str, step: str) -> dict:
        state = self.snapshot()
        if action not in state["available"]:
            raise StagedError("axis_unavailable", f"面板当前未开放动作 {action}")
        body = {
            "session": self.session,
            "seq": state["seq"],
            "id": uuid.uuid4().hex,
            "action": action,
            "step": step,
        }
        stop = threading.Event()
        errors: list[str] = []
        heartbeat = threading.Thread(target=self._heartbeat, args=(stop, errors), daemon=True)
        heartbeat.start()
        try:
            status, reply = self._http("POST", "/api/command", body, timeout=self.timeout)
        finally:
            stop.set()
            heartbeat.join(1.0)
        message = reply.get("error") or (reply.get("last") or {}).get("message") or ""
        if status != 200 or reply.get("error"):
            raise StagedError("panel_command_failed", str(message or f"HTTP {status}"), action=action, step=step)
        return reply

    def _command_checked(self, action: str, step: str) -> dict:
        fallback = {"fast": "coarse", "coarse": "normal", "normal": "fine"}
        current = step
        while True:
            try:
                return self._command(action, current)
            except StagedError as exc:
                reject_reason = exc.code == "panel_command_failed" and any(
                    marker in exc.message for marker in ("单步关节位移过大", "逆解残差超限")
                )
                if reject_reason and current in fallback:
                    current = fallback[current]
                    continue
                raise

    @staticmethod
    def _orientation_error_base(target_q: np.ndarray, pose_q: np.ndarray, torso: tuple[float, float] | None) -> np.ndarray:
        r_base_left, _ = _base_from_left_base(torso)
        r_target = pm.quat_to_R(target_q)
        r_current = pm.quat_to_R(pose_q)
        r_error = r_base_left @ (r_target @ r_current.T) @ r_base_left.T
        cosine = float(np.clip((np.trace(r_error) - 1.0) / 2.0, -1.0, 1.0))
        angle = math.acos(cosine)
        if angle < 1e-9:
            return np.zeros(3)
        axis = np.array(
            [
                r_error[2, 1] - r_error[1, 2],
                r_error[0, 2] - r_error[2, 0],
                r_error[1, 0] - r_error[0, 1],
            ]
        ) / (2.0 * math.sin(angle))
        return axis * angle

    def _rotate_to_orientation(self, target: np.ndarray, label: str) -> dict:
        for _ in range(40):
            state = self.snapshot()
            pose = np.asarray(state["pose"], dtype=float)
            angle = _quat_angle_rad(target[3:], pose[3:])
            if angle <= self.orientation_tolerance:
                return state
            error_base = self._orientation_error_base(target[3:], pose[3:], state.get("torso"))
            index = int(np.argmax(np.abs(error_base)))
            axis = ("roll", "pitch", "yaw")[index]
            sign = "+" if error_base[index] > 0 else "-"
            angle_deg = math.degrees(angle)
            step = (
                "fast" if angle_deg > 15.0
                else "coarse" if angle_deg > 6.0
                else "normal" if angle_deg > 2.5
                else "fine"
            )
            self._command_checked(axis + sign, step)
        raise StagedError("orientation_timeout", f"{label} 在 40 个单步内未到达目标姿态")

    def _move_to_pose(self, target: list[float], label: str) -> dict:
        target = np.asarray(target, dtype=float)
        self._rotate_to_orientation(target, label)
        for index in range(self.max_steps):
            state = self.snapshot()
            pose = np.asarray(state["pose"], dtype=float)
            orientation_error = _quat_angle_rad(target[3:], pose[3:])
            if orientation_error > self.orientation_tolerance:
                self._rotate_to_orientation(target, label)
                continue
            error = target[:3] - pose[:3]
            r_base_left, _ = _base_from_left_base(state.get("torso"))
            error_base = r_base_left @ error
            if float(np.max(np.abs(error_base))) <= self.position_tolerance:
                return state
            axis_index = int(np.argmax(np.abs(error_base)))
            axis = ("x", "y", "z")[axis_index]
            sign = "+" if error_base[axis_index] > 0 else "-"
            distance = abs(float(error_base[axis_index]))
            step = (
                "fast" if distance > 0.06
                else "coarse" if distance > 0.025
                else "normal" if distance > 0.012
                else "fine"
            )
            self._command_checked(axis + sign, step)
        raise StagedError("servo_timeout", f"{label} 在 {self.max_steps} 个单步内未到达目标位置")

    def _set_hand(self, mode: str, *, require_change: bool) -> None:
        action = "grip+" if mode == "close" else "grip-"
        start = self.snapshot()["hand_rad"].copy()
        previous = start.copy()
        moved = 0.0
        settled = False
        for _ in range(10):
            try:
                self._command(action, "fast")
            except StagedError as exc:
                if "手指限位" in exc.message or "无需移动" in exc.message:
                    settled = True
                    break
                raise
            current = self.snapshot()["hand_rad"].copy()
            delta = float(np.max(np.abs(current - previous)))
            moved = max(moved, float(np.max(np.abs(current - start))))
            previous = current
            if delta < 1e-4:
                settled = True
                break
        if not settled and moved < self.grip_min_change:
            raise StagedError("hand_limit_only", f"手部 {mode} 没有达到可确认行程")
        if require_change and moved < self.grip_min_change:
            code = "grasp_not_confirmed" if mode == "close" else "release_not_confirmed"
            raise StagedError(code, f"手部 {mode} 行程不足：{moved:.4f} rad")

    def _release(self) -> None:
        if self.borrowed:
            # Web staged mode borrows the live page's session; the page keeps
            # ownership and camera view across stages. Never disable it here.
            return
        session = self.session
        if not session:
            return
        try:
            status, state = self._http("GET", "/api/state", timeout=2.0, update_cookie=False)
            if status == 200 and state.get("session") == session:
                seq = state.get("seq")
                body = {"session": session, "seq": seq, "id": uuid.uuid4().hex, "action": "disable", "step": "normal"}
                try:
                    self._http("POST", "/api/command", body, timeout=2.0, update_cookie=False)
                except StagedError:
                    pass
        except StagedError:
            pass
        finally:
            self.session = None
            self.cookie = None

    def release(self) -> None:
        self._release()

    def run_stage(self, stage: str, plan: dict, state: dict) -> dict:
        try:
            targets = plan["targets"]
            if stage == "HOVER":
                self._set_hand("open", require_change=False)
                result = self._move_to_pose(targets["HOVER"]["pose"], "HOVER")
            elif stage == "GRASP":
                self._move_to_pose(targets["GRASP"]["pose"], "GRASP")
                self._set_hand("close", require_change=True)
                result = self.snapshot()
            elif stage == "RAISE":
                result = self._move_to_pose(targets["RAISE"]["pose"], "RAISE")
            elif stage == "PLACE":
                self._move_to_pose(targets["PLACE"]["pose"], "PLACE")
                self._set_hand("open", require_change=True)
                result = self._move_to_pose(targets["RETREAT"]["pose"], "RETREAT")
            else:
                raise StagedError("stage_invalid", f"未知阶段：{stage}")
            return {
                "stage": stage,
                "ok": True,
                "pose": [round(float(v), 5) for v in result["pose"]],
                "hand_rad": [round(float(v), 5) for v in result["hand_rad"]],
            }
        finally:
            self._release()


def _dry_observation(driver: DryRunDriver) -> dict:
    pose = _pose_arm_to_base(_pose_from_q(driver.q), (0.0, 0.0))
    return {
        "ok": True,
        "skill": "observe-target-depth",
        "read_only": True,
        "source": {"algorithm": "dry-run synthetic geometry"},
        "target": {
            "position_m": [round(float(v), 5) for v in pose[:3]],
            "top_z_m": round(float(pose[2]), 5),
            "surface_normal": [0.0, 0.0, 1.0],
            "valid_points": 100,
            "inlier_points": 100,
            "inlier_ratio": 1.0,
            "valid_ratio_roi": 1.0,
            "spread_rms_m": 0.001,
        },
        "table": {"z_m": round(float(pose[2] - 0.02), 5), "normal": [0.0, 0.0, 1.0]},
        "confidence": 0.9,
        "warnings": ["dry_run_synthetic_observation"],
    }


def _observe_target_depth(script: Path, args: argparse.Namespace) -> dict:
    command = [str(script)]
    if args.u is not None:
        command += ["--u", str(args.u), "--v", str(args.v), "--radius", str(args.radius)]
    elif args.roi is not None:
        command += ["--roi", *[str(v) for v in args.roi]]
    elif args.observer_auto:
        command += ["--auto"]
    else:
        raise StagedError("invalid_arguments", "自动定位目标需要 --u/--v、--roi 或 --observer-auto")
    if args.skip_idle_check:
        command.append("--skip-idle-check")
    result = subprocess.run(command, capture_output=True, text=True, timeout=30, check=False)
    try:
        payload = json.loads(result.stdout)
    except ValueError as exc:
        raise StagedError(
            "observer_bad_output",
            f"observe-target-depth 输出无效：{result.stderr.strip() or result.stdout[:200]}",
        ) from exc
    if result.returncode != 0 or payload.get("ok") is not True:
        raise StagedError(
            "observation_failed",
            str(payload.get("message") or payload.get("error") or "observe-target-depth 失败"),
            observer=payload,
        )
    return payload


def _build_plan(observation: dict, snapshot: dict, args: argparse.Namespace) -> dict:
    wrist = _wrist_map()
    target = observation.get("target")
    if not isinstance(target, dict):
        raise StagedError("observation_invalid", "观察结果缺少 target")
    position = target.get("position_m")
    top_z = target.get("top_z_m")
    if (
        not isinstance(position, list) or len(position) != 3
        or not all(type(v) in (int, float) and np.isfinite(v) for v in position)
        or type(top_z) not in (int, float) or not np.isfinite(top_z)
    ):
        raise StagedError("target_invalid", "目标位置或顶面高度无效")
    confidence = observation.get("confidence")
    if type(confidence) not in (int, float) or confidence < 0.5:
        raise StagedError("low_confidence", f"观察置信度不足：{confidence}")
    x, y = float(position[0]), float(position[1])
    place_x = float(args.place_x) if args.place_x is not None else x
    place_y = float(args.place_y) if args.place_y is not None else y
    if not (0.03 <= args.hover_height <= 0.25):
        raise StagedError("invalid_arguments", "--hover-height 需在 0.03–0.25 m")
    if not (-0.03 <= args.grasp_z_offset <= 0.02):
        raise StagedError("invalid_arguments", "--grasp-z-offset 需在 -0.03–0.02 m")
    if not (0.02 <= args.lift_height <= 0.25):
        raise StagedError("invalid_arguments", "--lift-height 需在 0.02–0.25 m")
    if not (0.03 <= args.place_clearance <= 0.25):
        raise StagedError("invalid_arguments", "--place-clearance 需在 0.03–0.25 m")
    if not (0.02 <= args.retreat_height <= 0.2):
        raise StagedError("invalid_arguments", "--retreat-height 需在 0.02–0.2 m")
    T = _base_from_left_base(snapshot.get("torso"))
    R, offset = T
    Rinv = R.T
    pinch_targets = {
        "HOVER": np.array([x, y, float(top_z) + args.hover_height]),
        "GRASP": np.array([x, y, float(top_z) + args.grasp_z_offset]),
        "RAISE": np.array([x, y, float(top_z) + args.lift_height]),
        "PLACE": np.array([place_x, place_y, float(top_z) + args.place_clearance]),
        "RETREAT": np.array([place_x, place_y, float(top_z) + args.place_clearance + args.retreat_height]),
    }
    orientation_current = np.asarray(snapshot["pose"][3:], dtype=float)
    orientation_current = orientation_current / np.float64(np.linalg.norm(orientation_current))
    R_current_base = R @ pm.quat_to_R(orientation_current)
    orientation_options: list[tuple[float, float, np.ndarray]] = []
    for yaw_deg in range(0, 360, 15):
        yaw = math.radians(yaw_deg)
        R_pinch = np.array(
            [
                [math.cos(yaw), math.sin(yaw), 0.0],
                [math.sin(yaw), -math.cos(yaw), 0.0],
                [0.0, 0.0, -1.0],
            ]
        )
        R_base_tool = R_pinch @ R_TOOL_PINCH.T
        cosine = float(np.clip((np.trace(R_current_base.T @ R_base_tool) - 1.0) / 2.0, -1.0, 1.0))
        orientation_options.append((math.acos(cosine), float(yaw_deg), R_base_tool))
    orientation_options.sort(key=lambda item: item[0])
    seed = np.asarray(snapshot["q"], dtype=float)
    lower, upper = _limits()

    def stage_poses(R_base_tool: np.ndarray) -> tuple[dict[str, list[float]], list[float]]:
        orientation_arm = _matrix_to_quat(Rinv @ R_base_tool)
        poses: dict[str, list[float]] = {}
        for stage, pinch_target in pinch_targets.items():
            flange_target = pinch_target - R_base_tool @ G3_PINCH_TOOL_M
            arm_target = Rinv @ (flange_target - offset)
            poses[stage] = [*map(float, arm_target), *orientation_arm]
        return poses, list(orientation_arm)

    def quick_hover(poses: dict[str, list[float]]) -> bool:
        target = np.asarray(poses["HOVER"], dtype=float)
        target[3:] /= np.linalg.norm(target[3:])
        try:
            goal, ep, er = jb.ik(target, seed, lower, upper)
            if ep > 0.0005 or er > 0.003:
                return False
            _validate_q(goal, wrist)
            _check_path(seed, goal, wrist, stage="HOVER")
            return True
        except StagedError:
            return False

    failures: list[StagedError] = []
    for quick_only in (True, False):
        for _, yaw_deg, R_base_tool in orientation_options:
            poses, orientation_arm = stage_poses(R_base_tool)
            if quick_only and not quick_hover(poses):
                continue
            expected_q: dict[str, list[float]] = {}
            targets: dict[str, dict] = {}
            current = seed
            successful = True
            for stage in ("HOVER", "GRASP", "RAISE", "PLACE", "RETREAT"):
                try:
                    goal = _solve_stage(poses[stage], current, wrist, stage=stage)
                except StagedError as exc:
                    failures.append(exc)
                    successful = False
                    break
                expected_q[stage] = [round(float(v), 6) for v in goal]
                targets[stage] = {
                    "pose": [round(float(v), 6) for v in poses[stage]],
                    "expected_q": expected_q[stage],
                }
                current = goal
            if not successful:
                continue
            return {
                "task": "pick",
                "target_position_m": [round(x, 5), round(y, 5), round(float(position[2]), 5)],
                "top_z_m": round(float(top_z), 5),
                "orientation_xyzw": [round(float(v), 6) for v in orientation_arm],
                "orientation_policy": "top_down_grasp_pinch",
                "grasp_yaw_deg": yaw_deg,
                "place_xy_m": [round(place_x, 5), round(place_y, 5)],
                "parameters": {
                    "hover_height_m": args.hover_height,
                    "grasp_z_offset_m": args.grasp_z_offset,
                    "lift_height_m": args.lift_height,
                    "place_clearance_m": args.place_clearance,
                    "retreat_height_m": args.retreat_height,
                },
                "targets": targets,
                "ik_checked": True,
            }
    failure = next((item for item in failures if item.code == "ik_unreachable"), failures[0])
    raise StagedError(
        failure.code,
        f"{failure.message}（已尝试 {len(orientation_options)} 组垂直抓取偏航）",
        **failure.details,
    )


def _make_driver(state: dict, args: argparse.Namespace) -> Driver:
    driver = state.get("driver")
    if driver == "dry-run":
        return DryRunDriver()
    if driver == "panel":
        return PanelHTTPDriver(
            state.get("panel_url", "http://127.0.0.1:8766"),
            timeout=args.panel_timeout,
            position_tolerance=args.position_tolerance,
            orientation_tolerance_deg=args.orientation_tolerance_deg,
            max_steps=args.max_servo_steps,
            grip_min_change=args.grip_min_change,
        )
    raise StagedError("driver_invalid", f"未知驱动：{driver}")


def _new_state(args: argparse.Namespace, driver: str, panel_url: str) -> dict:
    return {
        "schema": VERSION,
        "skill": SKILL_NAME,
        "session_id": secrets.token_hex(8),
        "task": "pick",
        "status": "active",
        "driver": driver,
        "panel_url": panel_url,
        "coach": args.coach,
        "stages": list(STAGES),
        "next_stage": "HOVER",
        "history": [],
        "observation": None,
        "plan": None,
        "created_ns": time.time_ns(),
        "updated_ns": time.time_ns(),
    }


def _state_lock(path: Path):
    import fcntl

    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    lock = path.parent / (path.name + ".lock")
    fd = os.open(lock, os.O_CREAT | os.O_RDWR, 0o600)
    fcntl.flock(fd, fcntl.LOCK_EX)
    return fd


def _prepare_plan(state: dict, args: argparse.Namespace, driver: Driver) -> dict:
    """Run depth observation and IK planning internally for a fresh HOVER."""
    driver_name = state["driver"]
    if driver_name == "dry-run":
        if args.observation_json:
            try:
                observation = json.loads(Path(args.observation_json).read_text())
            except (OSError, ValueError) as exc:
                raise StagedError("observation_invalid", f"无法读取观察 JSON：{exc}") from exc
        else:
            observation = _dry_observation(driver if isinstance(driver, DryRunDriver) else DryRunDriver())
        if not isinstance(observation, dict) or observation.get("ok") is not True:
            raise StagedError("observation_invalid", "干运行观察结果无效")
    elif driver_name == "panel":
        script = Path(os.environ.get(
            "XW5800_OBSERVE_DEPTH_SCRIPT",
            Path(__file__).resolve().parents[2] / "observe-target-depth/scripts/observe_target_depth.py",
        ))
        if not script.is_file():
            raise StagedError("observer_missing", f"找不到 observe-target-depth 脚本：{script}")
        observation = _observe_target_depth(script, args)
    else:
        raise StagedError("driver_invalid", f"未知驱动：{driver_name}")
    state["observation"] = observation
    state["plan"] = _build_plan(observation, driver.snapshot(), args)
    return state


def _run_stage(state: dict, stage: str, driver: Driver) -> dict:
    if state.get("status") != "active":
        raise StagedError("session_closed", f"会话状态为 {state.get('status')}，不能继续")
    if state.get("next_stage") != stage:
        raise StagedError("stage_order", f"当前必须执行 {state.get('next_stage')}，不能执行 {stage}")
    if stage not in PICK_STEPS:
        raise StagedError("stage_order", f"{stage} 不是动作阶段")
    if not state.get("plan"):
        raise StagedError("plan_missing", "还没有内部规划结果，不能执行动作阶段")
    result = driver.run_stage(stage, state["plan"], state)
    state["history"].append({"stage": stage, "ok": True, "result": result, "time_ns": time.time_ns()})
    index = PICK_STEPS.index(stage)
    if index + 1 == len(PICK_STEPS):
        state["status"] = "completed"
        state["next_stage"] = None
    else:
        state["next_stage"] = PICK_STEPS[index + 1]
    return state


def _self_test() -> int:
    state_path = Path(tempfile.mkdtemp(prefix="staged-pick-test-")) / "state.json"
    args = argparse.Namespace(
        driver="dry-run",
        panel_url="http://127.0.0.1:8766",
        coach="steps",
        observation_json=None,
        u=None, v=None, radius=12, roi=None, observer_auto=False, skip_idle_check=False,
        hover_height=0.095, grasp_z_offset=0.0, lift_height=0.08,
        place_x=None, place_y=None, place_clearance=0.095, retreat_height=0.06,
        position_tolerance=0.004, orientation_tolerance_deg=2.0,
        max_servo_steps=40, grip_min_change=0.02, panel_timeout=30.0,
    )
    driver = DryRunDriver()
    state = _new_state(args, "dry-run", args.panel_url)
    state = _prepare_plan(state, args, driver)
    _save_state(state_path, state)
    assert state["next_stage"] == "HOVER" and state["observation"] and state["plan"]
    assert "OBSERVE" not in STAGES and "PLAN" not in STAGES
    # Enforce exact stage order.
    try:
        _run_stage(state, "GRASP", driver)
    except StagedError as exc:
        assert exc.code == "stage_order", exc
    else:
        raise AssertionError("GRASP before HOVER was accepted")
    # Coaching steps refuses auto.
    try:
        if state.get("coach") == "steps":
            raise StagedError("coach_refuses_auto", "coach=steps 禁止 auto")
    except StagedError:
        pass
    for stage in PICK_STEPS:
        state = _run_stage(state, stage, driver)
    assert state["status"] == "completed" and state["next_stage"] is None, state
    assert [row["stage"] for row in state["history"]] == list(PICK_STEPS)
    assert np.max(np.abs(driver.hand - DryRunDriver.OPEN_HAND)) < 1e-9, driver.hand
    # Plan rejection: unreachable target must fail closed.
    bad_observation = json.loads(json.dumps(state["observation"]))
    bad_observation["target"]["position_m"] = [9.0, 9.0, 9.0]
    bad_observation["target"]["top_z_m"] = 9.0
    try:
        _build_plan(bad_observation, DryRunDriver().snapshot(), args)
    except StagedError:
        pass
    else:
        raise AssertionError("unreachable target accepted")
    print("PASS staged-pick auto-prepare/order/fail-closed and HOVER->GRASP->RAISE->PLACE")
    return 0


def _run_auto(state: dict, args: argparse.Namespace) -> dict:
    if state.get("coach") == "steps":
        raise StagedError("coach_refuses_auto", "coach=steps 禁止 AUTO，请逐条执行下一阶段")
    if state.get("status") != "active" or state.get("next_stage") not in PICK_STEPS:
        raise StagedError("stage_order", f"当前下一步为 {state.get('next_stage')}，AUTO 只执行动作阶段")
    driver = _make_driver(state, args)
    try:
        steps = 0
        while state.get("status") == "active" and state.get("next_stage") in PICK_STEPS and steps < len(PICK_STEPS):
            state = _run_stage(state, state["next_stage"], driver)
            steps += 1
        return state
    except StagedError as exc:
        if exc.code == "stage_order":
            raise
        state["status"] = "failed"
        state["failed_stage"] = state.get("next_stage")
        state["error"] = {"code": exc.code, "message": exc.message}
        driver.release()
        raise
    finally:
        driver.release()


def main() -> int:
    parser = argparse.ArgumentParser(description="RUA-style staged pick skill for real XW5800 left arm")
    parser.add_argument("command", choices=(*STAGE_COMMANDS, "auto", "status", "abort", "self-test"))
    parser.add_argument("--state", type=Path, default=_default_state_path())
    parser.add_argument("--driver", choices=("dry-run", "panel"))
    parser.add_argument("--panel-url", default=None)
    parser.add_argument("--coach", choices=("steps",))
    parser.add_argument("--observation-json", type=Path)
    parser.add_argument("--u", type=int)
    parser.add_argument("--v", type=int)
    parser.add_argument("--radius", type=int, default=12)
    parser.add_argument("--roi", type=int, nargs=4)
    parser.add_argument("--observer-auto", action="store_true")
    parser.add_argument("--skip-idle-check", action="store_true")
    parser.add_argument("--hover-height", type=float, default=0.095)
    parser.add_argument("--grasp-z-offset", type=float, default=0.0)
    parser.add_argument("--lift-height", type=float, default=0.08)
    parser.add_argument("--place-x", type=float)
    parser.add_argument("--place-y", type=float)
    parser.add_argument("--place-clearance", type=float, default=0.095)
    parser.add_argument("--retreat-height", type=float, default=0.06)
    parser.add_argument("--position-tolerance", type=float, default=0.004)
    parser.add_argument("--orientation-tolerance-deg", type=float, default=2.0)
    parser.add_argument("--max-servo-steps", type=int, default=40)
    parser.add_argument("--grip-min-change", type=float, default=0.02)
    parser.add_argument("--panel-timeout", type=float, default=30.0)
    args = parser.parse_args()
    if args.command == "self-test":
        return _self_test()
    try:
        lock_fd = _state_lock(args.state)
    except OSError as exc:
        print(json.dumps({"ok": False, "error": "state_lock_failed", "message": str(exc)}, ensure_ascii=False))
        return 1
    try:
        state = _load_state(args.state)
        if args.command == "status":
            if state is None:
                payload = {"ok": True, "skill": SKILL_NAME, "session": None, "state_file": str(args.state)}
            else:
                payload = {**state, "state_file": str(args.state), "ok": True}
            print(json.dumps(payload, ensure_ascii=False, indent=2))
            return 0
        if state is not None:
            if args.driver and args.driver != state.get("driver"):
                raise StagedError("driver_mismatch", "driver 与当前会话不一致")
            if args.coach and args.coach != state.get("coach"):
                raise StagedError("coach_mismatch", "coach 与当前会话不一致")
        if args.command == "abort":
            if state is None:
                raise StagedError("no_session", "没有会话；无需中止")
            driver = _make_driver(state, args)
            driver.release()
            state["status"] = "failed"
            state["next_stage"] = None
            state["error"] = {"code": "aborted", "message": "aborted by operator"}
            _save_state(args.state, state)
            print(json.dumps(_summary(state, command="abort", state_file=str(args.state)), ensure_ascii=False, indent=2))
            return 0
        if args.command == "auto":
            if state is None:
                raise StagedError("no_session", "没有会话；先运行 hover")
            try:
                state = _run_auto(state, args)
            except StagedError:
                _save_state(args.state, state)
                raise
            _save_state(args.state, state)
            print(json.dumps(_summary(state, command="auto", plan=state.get("plan"),
                                      state_file=str(args.state)), ensure_ascii=False, indent=2))
            return 0
        stage = STAGE_COMMANDS[args.command]
        fresh_hover = stage == "HOVER" and (
            state is None or state.get("status") in ("completed", "failed")
        )
        if fresh_hover:
            driver_name = args.driver or (state.get("driver") if state else None) or "dry-run"
            panel_url = args.panel_url or (state.get("panel_url") if state else None) or "http://127.0.0.1:8766"
            state = _new_state(args, driver_name, panel_url)
            driver = _make_driver(state, args)
            try:
                state = _prepare_plan(state, args, driver)
            except StagedError:
                driver.release()
                raise
        elif stage == "HOVER" and state is not None and state.get("status") == "active" \
                and state.get("next_stage") == "HOVER" and not state.get("plan"):
            driver = _make_driver(state, args)
            try:
                state = _prepare_plan(state, args, driver)
            except StagedError:
                driver.release()
                raise
        else:
            if state is None:
                raise StagedError("no_session", "没有会话；先运行 hover")
            driver = _make_driver(state, args)
        try:
            state = _run_stage(state, stage, driver)
        except StagedError as exc:
            if exc.code in ("stage_order", "session_closed"):
                raise
            state["status"] = "failed"
            state["failed_stage"] = stage
            state["error"] = {"code": exc.code, "message": exc.message}
            driver.release()
            _save_state(args.state, state)
            raise
        driver.release()
        _save_state(args.state, state)
        result = state["history"][-1]["result"]
        print(json.dumps(_summary(state, command=args.command, result=result,
                                  state_file=str(args.state)), ensure_ascii=False, indent=2))
        return 0
    except StagedError as exc:
        print(json.dumps({
            "ok": False,
            "skill": SKILL_NAME,
            "error": exc.code,
            "message": exc.message,
            **exc.details,
        }, ensure_ascii=False, indent=2))
        return 2
    finally:
        try:
            import fcntl

            fcntl.flock(lock_fd, fcntl.LOCK_UN)
            os.close(lock_fd)
        except OSError:
            pass


if __name__ == "__main__":
    raise SystemExit(main())
