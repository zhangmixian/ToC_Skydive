#!/usr/bin/env python3
"""Read-only head stereo depth observation skill for XW5800.

Consumes the head stereo depth published by tinyarm2:
  /inference/stereo/depth  (16UC1 millimetres, left head optical frame)

The depth image is unprojected to base_link with the head-camera intrinsics and
extrinsics recovered from an earlier aligned depth/cloud capture on this robot;
it does not require /inference/stereo/points.

It never creates a publisher, service client, or action client, so it cannot
command the arm, hands, waist, or knees.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import http.client
import json
import os
from pathlib import Path
import re
import sys
import time


def _bootstrap() -> None:
    """Put ROS 2 Jazzy, the panel helpers, and the runtime path on this interpreter."""
    if os.environ.get("OBSERVE_DEPTH_BOOTSTRAPPED") == "1":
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
    ros = Path("/opt/ros/jazzy")
    libs = [
        str(runtime / "av.libs"),
        str(runtime / "pillow.libs"),
        str(runtime / "numpy.libs"),
        str(ros / "lib"),
        str(ros / "lib/x86_64-linux-gnu"),
    ]
    env = os.environ.copy()
    env["OBSERVE_DEPTH_BOOTSTRAPPED"] = "1"
    env["LD_LIBRARY_PATH"] = ":".join([*libs, env.get("LD_LIBRARY_PATH", "")]).strip(":")
    python_paths = [
        str(ros / "lib/python3.12/site-packages"),
        "/usr/lib/python3/dist-packages",
        str(panel),
        str(runtime),
        env.get("PYTHONPATH", ""),
    ]
    env["PYTHONPATH"] = ":".join(p for p in python_paths if p).strip(":")
    script = str(here)
    os.execve("/usr/bin/python3", ["/usr/bin/python3", script, *sys.argv[1:]], env)


_bootstrap()

import numpy as np  # noqa: E402
from rclpy.context import Context  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from live_transport import dds_profile, route  # noqa: E402

DEPTH_TOPIC = "/inference/stereo/depth"
WORKFLOW_STATE_TOPIC = "/workflow/state_text"
SKILL_NAME = "observe-target-depth"
VERSION = 1
DEPTH_WIDTH, DEPTH_HEIGHT = 1280, 1024
# Recovered from the saved aligned depth + base_link cloud capture (head_depth_sample /
# head_points_sample, same robot/session); validated against live depth whose dominant
# work-table plane falls at z ~= 0.717 m, matching the earlier 0.712 m depth reading.
HEAD_K = np.array(
    [
        [537.0237215215417, 0.0, 639.999983607155],
        [0.0, 537.0237411424432, 512.0000124838579],
        [0.0, 0.0, 1.0],
    ],
    dtype=np.float64,
)
HEAD_BASE_FROM_CAMERA_R = np.array(
    [
        [-0.016115378237495356, -0.5336681839396409, 0.8455403976362265],
        [-0.9998239024750137, 0.000468543687069653, -0.018760184072864658],
        [0.009615540749064427, -0.8456938275270661, -0.5335817570520229],
    ],
    dtype=np.float64,
)
HEAD_BASE_FROM_CAMERA_T = np.array(
    [0.08728405966119812, 0.06718939373007375, 1.1777795589740503], dtype=np.float64
)


class SkillError(Exception):
    """Fail-closed observation error with a stable machine-readable code."""

    def __init__(self, code: str, message: str, **details: object) -> None:
        super().__init__(message)
        self.code = code
        self.message = message
        self.details = details


@dataclass(frozen=True)
class Pair:
    stamp_ns: int
    received_s: float
    depth: Image


def _parse_depth(message: Image) -> np.ndarray:
    """Validate the 16UC1 depth image and return metres with NaN for invalid pixels."""
    if (
        message.header.frame_id != "camera/head/left/optical_frame"
        or message.encoding != "16UC1"
        or message.is_bigendian
        or message.step != message.width * 2
        or len(message.data) != message.width * message.height * 2
        or (message.height, message.width) != (DEPTH_HEIGHT, DEPTH_WIDTH)
    ):
        raise SkillError("depth_format_invalid", "头部深度图格式不符合 16UC1/1280x1024 约定")
    mm = np.frombuffer(message.data, dtype="<u2").reshape(message.height, message.width).astype(np.float64)
    depth_m = mm * 0.001
    depth_m[mm <= 0] = np.nan
    return depth_m


def _reconstruct_points(depth_m: np.ndarray) -> np.ndarray:
    """Unproject a rectified depth image to base_link using the recovered head calibration."""
    height, width = depth_m.shape
    if (width, height) != (DEPTH_WIDTH, DEPTH_HEIGHT):
        raise SkillError("depth_format_invalid", "头部深度图尺寸不符合 1280x1024 约定")
    yy, xx = np.mgrid[0:height, 0:width]
    z = depth_m
    x_cam = (xx - HEAD_K[0, 2]) * z / HEAD_K[0, 0]
    y_cam = (yy - HEAD_K[1, 2]) * z / HEAD_K[1, 1]
    camera = np.stack((x_cam, y_cam, z), axis=-1)
    xyz = camera @ HEAD_BASE_FROM_CAMERA_R.T + HEAD_BASE_FROM_CAMERA_T
    xyz[~np.isfinite(depth_m)] = np.nan
    return xyz


def _valid_mask(xyz: np.ndarray, depth_m: np.ndarray | None = None) -> np.ndarray:
    ok = np.isfinite(xyz).all(axis=2) & (np.linalg.norm(xyz, axis=2) > 1e-6)
    if depth_m is not None:
        ok &= np.isfinite(depth_m) & (depth_m >= 0.05) & (depth_m <= 2.0)
    return ok


def _detect_table(xyz: np.ndarray, valid: np.ndarray) -> dict | None:
    """Estimate the dominant horizontal table plane in base_link (z up)."""
    pts = xyz[valid]
    if len(pts) < 1000:
        return None
    z = pts[:, 2]
    in_range = (z > 0.05) & (z < 1.5)
    if int(in_range.sum()) < 1000:
        return None
    pts_in = pts[in_range]
    z_in = pts_in[:, 2]
    bins = np.arange(0.05, 1.5, 0.01)
    hist, edges = np.histogram(z_in, bins=bins)
    peak = int(np.argmax(hist))
    if hist[peak] < max(300, int(0.03 * len(z_in))):
        return None
    z0, z1 = float(edges[peak]), float(edges[peak + 1])
    table_points = pts_in[(z_in >= z0) & (z_in < z1 + 0.005)]
    if len(table_points) < 300:
        return None
    # Refine using a narrow band around the median of the mode.
    coarse = float(np.median(table_points[:, 2]))
    band = pts[np.abs(pts[:, 2] - coarse) <= 0.015]
    if len(band) < 300:
        return None
    table_z = float(np.median(band[:, 2]))
    center = np.median(band, axis=0)
    cov = np.cov((band - center).T)
    _, vectors = np.linalg.eigh(cov)
    normal = vectors[:, 0]
    if normal[2] < 0:
        normal = -normal
    if abs(float(normal[2])) < 0.7:
        return None
    return {
        "z_m": round(table_z, 5),
        "normal": [round(float(v), 5) for v in normal],
        "inlier_points": int(len(band)),
        "x_range_m": [round(float(np.percentile(band[:, 0], 2)), 4), round(float(np.percentile(band[:, 0], 98)), 4)],
        "y_range_m": [round(float(np.percentile(band[:, 1], 2)), 4), round(float(np.percentile(band[:, 1], 98)), 4)],
    }


def _surface_normal(points: np.ndarray, center: np.ndarray) -> list[float]:
    if len(points) < 3:
        return [0.0, 0.0, 1.0]
    cov = np.cov((points - center).T)
    _, vectors = np.linalg.eigh(cov)
    normal = vectors[:, 0]
    if normal[2] < 0:
        normal = -normal
    if abs(float(normal[2])) < 0.35:
        return [0.0, 0.0, 1.0]
    return [round(float(v), 5) for v in normal]


def _estimate_roi(
    xyz: np.ndarray,
    depth_m: np.ndarray,
    roi: tuple[int, int, int, int],
    *,
    min_points: int,
    max_spread_m: float,
) -> dict:
    h, w = xyz.shape[:2]
    x0, y0, x1, y1 = roi
    if not (0 <= x0 < x1 < w and 0 <= y0 < y1 < h):
        raise SkillError("roi_out_of_range", f"ROI 越界：{roi}，图像为 {w}x{h}")
    valid = _valid_mask(xyz, depth_m)
    region = valid[y0 : y1 + 1, x0 : x1 + 1]
    pixels = int(region.size)
    points = xyz[y0 : y1 + 1, x0 : x1 + 1][region]
    if len(points) < min_points:
        raise SkillError(
            "target_not_visible",
            f"ROI 内有效深度点不足：{len(points)} < {min_points}",
            valid_points=int(len(points)),
            roi_pixels=pixels,
        )
    center = np.median(points, axis=0)
    distances = np.linalg.norm(points - center, axis=1)
    mad = float(np.median(distances))
    scale = max(1.4826 * mad, 0.001)
    inliers = points[distances <= max(0.004, 3.0 * scale)]
    if len(inliers) < min_points:
        raise SkillError(
            "target_depth_spread",
            f"ROI 内点云离散，可用内点不足：{len(inliers)} < {min_points}",
            valid_points=int(len(points)),
            inlier_points=int(len(inliers)),
        )
    center = np.median(inliers, axis=0)
    residual = inliers - center
    rms = float(np.sqrt(np.mean(np.sum(residual * residual, axis=1))))
    if rms > max_spread_m:
        raise SkillError(
            "target_depth_spread",
            f"ROI 内 3D 离散过大：rms={rms:.4f} m > {max_spread_m:.3f} m",
            valid_points=int(len(points)),
            inlier_points=int(len(inliers)),
            spread_rms_m=round(rms, 5),
        )
    top_z = float(np.percentile(inliers[:, 2], 95))
    return {
        "position_m": [round(float(v), 5) for v in center],
        "top_z_m": round(top_z, 5),
        "surface_normal": _surface_normal(inliers, center),
        "valid_points": int(len(points)),
        "inlier_points": int(len(inliers)),
        "inlier_ratio": round(float(len(inliers) / len(points)), 5),
        "valid_ratio_roi": round(float(len(points) / pixels), 5),
        "spread_rms_m": round(rms, 5),
        "spread_mad_m": round(mad, 5),
        "roi": [int(x0), int(y0), int(x1), int(y1)],
    }


def _components(mask: np.ndarray, step: int = 4) -> list[tuple[np.ndarray, np.ndarray]]:
    """8-connected components on a downsampled mask; returns (ys, xs) in downsampled coords."""
    small = mask[::step, ::step]
    h, w = small.shape
    seen = np.zeros_like(small, dtype=bool)
    out: list[tuple[np.ndarray, np.ndarray]] = []
    for sy in range(h):
        for sx in range(w):
            if not small[sy, sx] or seen[sy, sx]:
                continue
            stack = [(sy, sx)]
            seen[sy, sx] = True
            ys: list[int] = []
            xs: list[int] = []
            while stack:
                y, x = stack.pop()
                ys.append(y)
                xs.append(x)
                for ny in (y - 1, y, y + 1):
                    if not 0 <= ny < h:
                        continue
                    for nx in (x - 1, x, x + 1):
                        if 0 <= nx < w and small[ny, nx] and not seen[ny, nx]:
                            seen[ny, nx] = True
                            stack.append((ny, nx))
            out.append((np.asarray(ys), np.asarray(xs)))
    return out


def _auto_candidates(
    xyz: np.ndarray,
    depth_m: np.ndarray,
    table: dict | None,
    *,
    step: int = 4,
) -> list[dict]:
    valid = _valid_mask(xyz, depth_m)
    if table is None:
        return []
    tz = table["z_m"]
    x0, x1 = table["x_range_m"]
    y0, y1 = table["y_range_m"]
    above = (
        valid
        & (xyz[..., 2] > tz + 0.025)
        & (xyz[..., 2] < tz + 0.25)
        & (xyz[..., 0] >= x0 - 0.05)
        & (xyz[..., 0] <= x1 + 0.05)
        & (xyz[..., 1] >= y0 - 0.05)
        & (xyz[..., 1] <= y1 + 0.05)
    )
    h, w = xyz.shape[:2]
    candidates = []
    for ys, xs in _components(above, step):
        area_px = int(len(ys) * step * step)
        if area_px < 200 or area_px > 40000:
            continue
        full_y = np.clip(ys * step, 0, h - 1)
        full_x = np.clip(xs * step, 0, w - 1)
        pts = xyz[full_y, full_x]
        pts = pts[np.isfinite(pts).all(axis=1)]
        if len(pts) < 20:
            continue
        center = np.median(pts, axis=0)
        spread = float(np.sqrt(np.mean(np.sum((pts - center) ** 2, axis=1))))
        if float(np.percentile(pts[:, 2], 95)) - tz < 0.01:
            continue
        candidates.append(
            {
                "pixel_bbox": [int(xs.min() * step), int(ys.min() * step), int(xs.max() * step), int(ys.max() * step)],
                "pixel_center": [int(np.mean(xs) * step), int(np.mean(ys) * step)],
                "position_m": [round(float(v), 5) for v in center],
                "top_z_m": round(float(np.percentile(pts[:, 2], 95)), 5),
                "height_above_table_m": round(float(np.percentile(pts[:, 2], 95) - tz), 5),
                "area_px": area_px,
                "sampled_points": int(len(pts)),
                "spread_m": round(spread, 5),
                "bbox_xy_m": [
                    [round(float(v), 4) for v in pts.min(axis=0)],
                    [round(float(v), 4) for v in pts.max(axis=0)],
                ],
            }
        )
    candidates.sort(key=lambda c: (c["area_px"], -c["spread_m"]), reverse=True)
    return candidates


def _gateway_control_status(gateway: str, timeout: float = 2.0) -> str:
    host, sep, port = gateway.rpartition(":")
    if not host or not sep or not port.isdecimal():
        raise SkillError("robot_status_unavailable", f"网关地址无效：{gateway}")
    body = json.dumps(
        {"jsonrpc": "2.0", "id": 1, "method": "control/manager", "params": {"action": "status", "value": ""}}
    )
    conn = http.client.HTTPConnection(host, int(port), timeout=timeout)
    try:
        conn.request("POST", "/api/v2/rpc", body, {"Content-Type": "application/json"})
        response = conn.getresponse()
        raw = response.read()
    except OSError as exc:
        raise SkillError("robot_status_unavailable", f"网关只读状态查询失败：{exc}") from exc
    finally:
        conn.close()
    try:
        payload = json.loads(raw)
        value = payload.get("result", {}).get("value", "")
    except (ValueError, AttributeError) as exc:
        raise SkillError("robot_status_unavailable", "网关只读状态响应格式无效") from exc
    if response.status != 200 or "success" not in payload.get("result", {}):
        raise SkillError("robot_status_unavailable", f"网关只读状态返回异常：{response.status}")
    owner = re.search(r"(?:^| )owner=([^ ]+)", str(value))
    return owner.group(1) if owner else "unknown"


def _confidence(estimate: dict, temporal_shift_m: float, max_shift_m: float, min_points: int) -> float:
    count_score = min(1.0, estimate["inlier_points"] / max(40.0, 2.0 * min_points))
    inlier_score = estimate["inlier_ratio"]
    spread_score = max(0.0, 1.0 - estimate["spread_rms_m"] / 0.04)
    stability_score = max(0.0, 1.0 - temporal_shift_m / max_shift_m)
    return round(0.25 * count_score + 0.25 * inlier_score + 0.25 * spread_score + 0.25 * stability_score, 4)


def _self_test() -> int:
    h, w = 96, 128
    y, x = np.mgrid[0:h, 0:w]
    z = np.full((h, w), 0.7, dtype=np.float64)
    z[30:66, 44:84] = 0.78
    xyz = np.stack((0.5 + (x - w / 2) * 0.001, (y - h / 2) * 0.001, z), axis=-1)
    depth = np.where(np.isfinite(xyz).all(axis=2), z, 0.0)
    table = _detect_table(xyz, _valid_mask(xyz, depth))
    assert table is not None and abs(table["z_m"] - 0.7) < 0.005, table
    estimate = _estimate_roi(xyz, depth, (44, 30, 83, 65), min_points=20, max_spread_m=0.04)
    assert abs(estimate["position_m"][2] - 0.78) < 0.005, estimate
    # Empty ROI must fail closed.
    try:
        _estimate_roi(xyz, np.full_like(depth, np.nan), (0, 0, 10, 10), min_points=5, max_spread_m=0.04)
    except SkillError as exc:
        assert exc.code == "target_not_visible"
    else:
        raise AssertionError("empty ROI did not fail")
    candidates = _auto_candidates(xyz, depth, table)
    assert candidates and candidates[0]["position_m"][2] > 0.74, candidates
    # Depth-only unprojection round trip with the recovered calibration.
    h2, w2 = DEPTH_HEIGHT // 32, DEPTH_WIDTH // 32
    yy, xx = np.mgrid[0:h2, 0:w2]
    u = xx * 32.0 + 16.0
    v = yy * 32.0 + 16.0
    z_sample = np.full((h2, w2), 0.8, dtype=np.float64)
    cam = np.stack(
        (
            (u - HEAD_K[0, 2]) * z_sample / HEAD_K[0, 0],
            (v - HEAD_K[1, 2]) * z_sample / HEAD_K[1, 1],
            z_sample,
        ),
        axis=-1,
    )
    expected = cam @ HEAD_BASE_FROM_CAMERA_R.T + HEAD_BASE_FROM_CAMERA_T
    # Build a full-size sparse depth image to exercise the exact production projection.
    full_depth = np.full((DEPTH_HEIGHT, DEPTH_WIDTH), np.nan, dtype=np.float64)
    full_depth[yy * 32 + 16, xx * 32 + 16] = 0.8
    reconstructed = _reconstruct_points(full_depth)[yy * 32 + 16, xx * 32 + 16]
    assert np.allclose(reconstructed, expected, atol=1e-9)
    print("PASS synthetic ROI/table/auto/fail-closed and depth-only calibration checks")
    return 0


def _capture(
    *,
    frames: int,
    timeout: float,
    depth_topic: str,
    require_idle: bool,
    gateway: str,
) -> tuple[list[Pair], dict]:
    depth_by_stamp: dict[int, tuple[float, Image]] = {}
    pairs: list[Pair] = []
    state: dict[str, str | None] = {"workflow": None}
    with dds_profile(route()):
        context = Context()
        context.init(args=[], initialize_logging=False)
        node = Node("observe_target_depth_readonly", context=context, use_global_arguments=False)
        best = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        def on_depth(message: Image) -> None:
            stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
            depth_by_stamp[stamp] = (time.monotonic(), message)
            if not pairs or stamp > pairs[-1].stamp_ns:
                pairs.append(Pair(stamp, time.monotonic(), message))
                pairs.sort(key=lambda p: p.stamp_ns)
                if len(pairs) > frames:
                    del pairs[:-frames]
            if len(depth_by_stamp) > 16:
                for old in sorted(depth_by_stamp)[:-8]:
                    depth_by_stamp.pop(old, None)

        def on_state(message: String) -> None:
            state["workflow"] = message.data

        node.create_subscription(Image, depth_topic, on_depth, best)
        node.create_subscription(String, WORKFLOW_STATE_TOPIC, on_state, latched)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        try:
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline and (len(pairs) < frames or state["workflow"] is None):
                executor.spin_once(timeout_sec=0.05)
            if require_idle:
                if state["workflow"] is not None and state["workflow"].strip() != "idle":
                    raise SkillError("robot_busy", f"实机 workflow 状态不是 idle：{state['workflow']!r}")
                owner = _gateway_control_status(gateway)
                if owner != "none":
                    raise SkillError("robot_busy", f"实机 Control owner 不是 none：{owner!r}")
            if len(pairs) < frames:
                raise SkillError(
                    "depth_unavailable",
                    f"在 {timeout:.1f} 秒内没有收到 {frames} 帧头部深度图",
                    got_frames=len(pairs),
                    depth_topic=depth_topic,
                )
            selected = list(pairs[-frames:])
            now = time.monotonic()
            if now - selected[-1].received_s > max(1.5, 2.0 * (selected[-1].stamp_ns - selected[0].stamp_ns) / 1e9):
                raise SkillError("stale_frame", "头部深度帧接收时间过旧")
            return selected, {"workflow_state": state["workflow"]}
        finally:
            executor.shutdown()
            node.destroy_node()
            context.try_shutdown()


def _observer(args: argparse.Namespace) -> dict:
    if args.auto and (args.u is not None or args.roi is not None):
        raise SkillError("invalid_arguments", "--auto 不能与 --u/--v 或 --roi 同用")
    if args.u is None and args.v is None and args.roi is None and not args.auto:
        raise SkillError("invalid_arguments", "请指定 --u U --v V、--roi X0 Y0 X1 Y1 或 --auto")
    if (args.u is None) != (args.v is None):
        raise SkillError("invalid_arguments", "--u 与 --v 必须成对提供")
    gateway = os.environ.get("XW5800_ARM_GATEWAY", "192.168.25.201:8767")
    pairs, meta = _capture(
        frames=args.frames,
        timeout=args.timeout,
        depth_topic=args.depth_topic,
        require_idle=not args.skip_idle_check,
        gateway=gateway,
    )
    estimates: list[dict] = []
    capture_meta: dict | None = None
    table: dict | None = None
    last_xyz: np.ndarray | None = None
    last_depth: np.ndarray | None = None
    for pair in pairs:
        depth_m = _parse_depth(pair.depth)
        xyz = _reconstruct_points(depth_m)
        last_xyz, last_depth = xyz, depth_m
        valid = _valid_mask(xyz, depth_m)
        if not valid.any():
            raise SkillError("depth_unavailable", "头部深度帧没有有效像素")
        # Depth/cloud consistency: both are raw head stereo products for the same capture.
        valid_ratio = float(valid.mean())
        if valid_ratio < 0.05:
            raise SkillError("depth_unavailable", f"头部深度有效像素比例过低：{valid_ratio:.3f}")
        if table is None:
            table = _detect_table(xyz, valid)
        if args.auto:
            candidates = _auto_candidates(xyz, depth_m, _detect_table(xyz, valid))
            if not candidates:
                raise SkillError("target_not_visible", "桌面上方没有检测到稳定目标簇")
            if args.candidate_index >= len(candidates):
                raise SkillError(
                    "candidate_out_of_range",
                    f"候选目标索引 {args.candidate_index} 越界，共 {len(candidates)} 个",
                    candidates=candidates,
                )
            selected = candidates[args.candidate_index]
            estimates.append(
                {
                    "position_m": selected["position_m"],
                    "top_z_m": selected["top_z_m"],
                    "surface_normal": [0.0, 0.0, 1.0],
                    "valid_points": selected["sampled_points"],
                    "inlier_points": selected["sampled_points"],
                    "inlier_ratio": 1.0,
                    "valid_ratio_roi": 1.0,
                    "spread_rms_m": selected["spread_m"],
                    "spread_mad_m": selected["spread_m"],
                    "pixel_roi": selected["pixel_bbox"],
                    "candidate": selected,
                }
            )
        else:
            if args.roi is not None:
                roi = tuple(int(v) for v in args.roi)
            else:
                x0 = max(0, int(args.u) - args.radius)
                y0 = max(0, int(args.v) - args.radius)
                x1 = min(xyz.shape[1] - 1, int(args.u) + args.radius)
                y1 = min(xyz.shape[0] - 1, int(args.v) + args.radius)
                roi = (x0, y0, x1, y1)
            estimate = _estimate_roi(
                xyz,
                depth_m,
                roi,
                min_points=args.min_points,
                max_spread_m=args.max_spread_m,
            )
            estimates.append(estimate)
        capture_meta = {
            "stamp_ns": pair.stamp_ns,
            "width": pair.depth.width,
            "height": pair.depth.height,
            "points_frame": "base_link (reconstructed from depth)",
            "depth_frame": pair.depth.header.frame_id,
            "depth_encoding": pair.depth.encoding,
            "valid_ratio": round(float(valid.mean()), 5),
            "age_at_processing_ms": round((time.monotonic() - pair.received_s) * 1000.0, 2),
        }
    # Temporal stability across all captured frames.
    first = np.asarray(estimates[0]["position_m"])
    shifts = [float(np.linalg.norm(np.asarray(e["position_m"]) - first)) for e in estimates]
    temporal_shift = max(shifts)
    if temporal_shift > args.max_shift_m:
        raise SkillError(
            "target_unstable",
            f"连续帧目标位置变化过大：{temporal_shift:.4f} m > {args.max_shift_m:.3f} m",
            temporal_shift_m=round(temporal_shift, 5),
        )
    confidence = min(
        _confidence(e, temporal_shift, args.max_shift_m, args.min_points) for e in estimates
    )
    if args.auto:
        # Auto candidates are geometric heuristics; require visual confirmation by caller.
        confidence = round(min(confidence, 0.5), 4)
    threshold = min(args.min_confidence, 0.5) if args.auto else args.min_confidence
    if confidence < threshold:
        raise SkillError(
            "low_confidence",
            f"目标观测置信度不足：{confidence:.3f} < {args.min_confidence:.2f}",
            confidence=confidence,
            estimates=estimates,
        )
    latest = dict(estimates[-1])
    latest.pop("candidate", None)
    result = {
        "ok": True,
        "skill": SKILL_NAME,
        "version": VERSION,
        "read_only": True,
        "source": {
            "depth_topic": args.depth_topic,
            "algorithm": "tinyarm2 head stereo depth image + calibrated depth-only unprojection to base_link",
            "points_topic": None,
            "calibration": {
                "source": "recovered from saved aligned depth/base_link cloud sample",
                "width": DEPTH_WIDTH,
                "height": DEPTH_HEIGHT,
                "K": HEAD_K.tolist(),
                "base_from_camera_R": HEAD_BASE_FROM_CAMERA_R.tolist(),
                "base_from_camera_t_m": HEAD_BASE_FROM_CAMERA_T.tolist(),
            },
        },
        "capture": {**capture_meta, "frames_checked": len(estimates), "temporal_shift_m": round(temporal_shift, 5)},
        "robot_state": {**meta, "gateway_owner_checked": not args.skip_idle_check},
        "target": latest,
        "table": table,
        "confidence": confidence,
        "warnings": [],
    }
    if table is None:
        result["warnings"].append("table_plane_not_detected")
    if args.auto:
        result["warnings"].append("auto_candidate_requires_visual_confirmation")
        result["candidates"] = [
            {
                **c,
                "confidence_note": "geometric heuristic; confirm target visually before motion",
            }
            for c in _auto_candidates(last_xyz, last_depth, table)
        ]
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description="Read-only head stereo depth target observation (XW5800)")
    parser.add_argument("--u", type=int, help="target pixel column in the rectified left head image")
    parser.add_argument("--v", type=int, help="target pixel row in the rectified left head image")
    parser.add_argument("--radius", type=int, default=12, help="square radius in pixels around --u/--v")
    parser.add_argument("--roi", type=int, nargs=4, metavar=("X0", "Y0", "X1", "Y1"), help="inclusive pixel ROI")
    parser.add_argument("--auto", action="store_true", help="enumerate table-above object clusters (verify visually)")
    parser.add_argument("--candidate-index", type=int, default=0, help="candidate index for --auto")
    parser.add_argument("--frames", type=int, default=2, help="number of depth frames to check")
    parser.add_argument("--timeout", type=float, default=8.0, help="DDS capture timeout seconds")
    parser.add_argument("--min-points", type=int, default=20)
    parser.add_argument("--max-spread-m", type=float, default=0.04)
    parser.add_argument("--max-shift-m", type=float, default=0.02)
    parser.add_argument("--min-confidence", type=float, default=0.55)
    parser.add_argument("--points-topic", default=None, help=argparse.SUPPRESS)
    parser.add_argument("--depth-topic", default=DEPTH_TOPIC)
    parser.add_argument("--skip-idle-check", action="store_true", help="do not require workflow idle / Control owner none")
    parser.add_argument("--self-test", action="store_true", help="run offline geometry checks without ROS")
    args = parser.parse_args()
    if args.self_test:
        return _self_test()
    try:
        result = _observer(args)
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return 0
    except SkillError as exc:
        payload = {"ok": False, "skill": SKILL_NAME, "error": exc.code, "message": exc.message, "read_only": True, **exc.details}
        print(json.dumps(payload, ensure_ascii=False, indent=2))
        return 2
    except Exception as exc:  # pragma: no cover - unexpected runtime error still fails closed
        payload = {
            "ok": False,
            "skill": SKILL_NAME,
            "error": "internal_error",
            "message": f"{type(exc).__name__}: {exc}",
            "read_only": True,
        }
        print(json.dumps(payload, ensure_ascii=False, indent=2))
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
