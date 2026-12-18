"""Validate independent field records both offline and at manual station startup."""

import hashlib
import json
from pathlib import Path
from statistics import median

from live_backend import ARM_NAMES
from panel_server import unique_keys
from step_geometry import G3, HAND_MAX, require, vector

MOVE = "/motion/cartesian_goal"
HAND_TOPIC = "/control/left/hand/joint_command"
PATHS = {"arm": MOVE, "hand": HAND_TOPIC}


def delta(a, b):
    return max(abs(float(x) - float(y)) for x, y in zip(a, b, strict=True))


def check_stop(rows: list[dict], station: str, group: str, event: str) -> tuple[int, int]:
    # Independent monitor receives evidence on both sides of the link event. Wall time is unusable here.
    require(type(rows) is list and len(rows) >= 5, "缺少连续停止记录")
    first = rows[0]
    gen, owner, op, clock = (first[k] for k in ("generation", "owner", "operation_id", "clock_id"))
    require(type(gen) is int and gen > 0, "缺少正控制代号")
    require(all(type(v) is str and v.strip() for v in (op, clock, owner)), "操作或时钟标识为空")
    require(owner == ("motion:" if group == "arm" else "hand_tune:") + op, "持有者和操作不匹配")
    begin = anchor = end = previous = None
    points = []
    for r in rows:
        require(
            r["station"] == station
            and r["path"] == PATHS[group]
            and r["operation_id"] == op
            and r["clock_id"] == clock
            and r["interlocked"] is True
            and r["takeover"] is False,
            "实机、路径、操作、时钟或独占状态不符",
        )
        t = r["t_ns"]
        require(
            type(t) is int and t > 0 and (previous is None or 0 < t - previous <= 150_000_000), "时序异常或反馈中断"
        )
        previous = t
        q, hand = tuple(r["arm_rad"]), tuple(r["hand_rad"])
        vector(q, 7)
        vector(hand, 4)
        require(type(r["generation"]) is int, "控制代号无效")
        if r["generation"] == gen:
            require(anchor is None and r["owner"] == owner, "持有者改变或重复获得控制")
            if begin is None:
                if r["event"] == event:
                    require(len(points) >= 2, "无事件前运动记录")
                    tol = 0.001 if group == "arm" else 0.002
                    require(delta(points[-1], points[-2]) > tol, "不能证明事件前设备正在运动")
                    begin = t
                else:
                    require(r["event"] == "sample", "事件类型不符")
                    points.append(q if group == "arm" else hand)
            else:
                require(r["event"] == "sample", "重复事件")
        else:
            require(begin is not None and r["generation"] == 0 and r["owner"] == "none", "未交还或提前失去控制")
            require(
                r["event"] == "sample"
                and r["stop_state"] == "held"
                and type(r["last_release_generation"]) is int
                and r["last_release_generation"] == gen,
                "缺少同代号的保持回执",
            )
            cause = "independent_brake" if event == "disconnect" else "scoped_stop"
            require(r["cause"] == cause, "主动停止或正常到位不能替代独立制动")
            if anchor is None:
                anchor = (t, q, hand)
            else:
                require(delta(anchor[1], q) <= 0.001 and delta(anchor[2], hand) <= 0.002, "交还后仍有位移")
                if end is None and t - anchor[0] >= 40_000_000:
                    end = t
    require(end is not None and begin is not None, "未确认连续停稳")
    require(end - begin <= 500_000_000, "独立观测到的停稳超过 500 ms")
    return gen, end - begin


def review(folder: Path, group: str, *, expected_sha256: str | None = None) -> dict:
    require(folder.is_dir() and folder.resolve() == folder.absolute(), "验收目录不可包含软链")
    path = folder / "review.json"
    require(path.is_file() and not path.is_symlink(), "缺少独立验收清单")
    content = path.read_bytes()
    if expected_sha256 is not None:
        require(hashlib.sha256(content).hexdigest() == expected_sha256, "验收清单与签核摘要不符")
    manifest = json.loads(content, object_pairs_hook=unique_keys)
    require(group in PATHS and type(manifest) is dict, "验收对象不符")
    station = manifest["station"]
    require(type(station) is str and station.strip(), "缺少实机身份")
    identity = ["motion_instance", "contract", "collision_model"]
    if group == "hand":
        identity.append("hand_model")
    for key in identity:
        require(type(manifest.get(key)) is str and manifest[key].strip(), f"缺少验收设备信息 {key}")
    require(manifest.get("pose_source") in ("left_base_link", "base_link"), "缺少受审末端来源")
    require(manifest["group"] == group and manifest["control"] == "0.5.20", "组别或 Control 版本不符")
    require(tuple(manifest["arm_names"]) == ARM_NAMES and tuple(manifest["hand_names"]) == G3, "槽序不一致")
    require(
        manifest["source"] == "independent" and type(manifest["witness"]) is str and manifest["witness"].strip(),
        "缺少独立记录和见证人",
    )
    names = (
        ["interlock", "stop", "disconnect", "posture"]
        if group == "arm"
        else ["interlock", "stop", "disconnect", "open", "closed", "limits"]
    )
    records = {}
    for name in names:
        path = folder / (name + ".json")
        require(path.is_file() and not path.is_symlink(), "缺少独立验收原件 " + path.name)
        data = path.read_bytes()
        require(hashlib.sha256(data).hexdigest() == manifest["sha256"][name], path.name + " 摘要不符")
        item = json.loads(data, object_pairs_hook=unique_keys)
        require(item["station"] == station and item["group"] == group and item["path"] == PATHS[group], "错站或错路径")
        records[name] = item
    lock = records["interlock"]
    require(lock["exclusive"] is True and lock["competing_request"] == "rejected", "未确认排他联锁")
    generations = set()
    operations = set()
    elapsed_ns = {}
    for name in ("stop", "disconnect"):
        trace = records[name]
        require(trace["clock"] == "observer_monotonic_ns", "必须使用独立观测端的单调时钟")
        if group == "arm":
            require(
                type(trace["points"]) is int and trace["points"] == 1 and trace["target_time_ns"] == 800_000_000,
                "单点轨迹不匹配",
            )
        else:
            require(
                trace["interpolation"] == "hold" and trace["delay_ms"] == 24 and trace["timeout_ms"] == 500,
                "手部协议不符",
            )
        gen, elapsed = check_stop(trace["rows"], station, group, name)
        require(gen not in generations, "停止和断链不能复用同一控制代号")
        generations.add(gen)
        operation = trace["rows"][0]["operation_id"]
        require(operation not in operations, "停止和断链不能复用同一操作")
        operations.add(operation)
        elapsed_ns[name] = elapsed
    if group == "arm":
        a = records["posture"]
        posture = tuple(a["torso_knee_waist_rad"])
        vector(posture, 2)
        require(a["frame"] == "left_base_link", "左臂基座坐标系错误")
        # Never infer an admissible workspace from a single stationary capture.
        tolerances = tuple(a["torso_tolerance_rad"])
        vector(tolerances, 2)
        require(all(x >= 0 for x in tolerances), "膝腰姿态实测范围不能为负")
    else:
        limits = records["limits"]
        require(tuple(limits["names"]) == G3, "限位槽序不符")
        for key in ("min_rad", "max_rad"):
            vector(tuple(limits[key]), 4)
        opened = []
        for name in ("open", "closed"):
            m = records[name]
            require(tuple(m["names"]) == G3, "手位槽序不符")
            samples = m["hand_rad"]
            require(type(samples) is list and len(samples) >= 2, "手位缺少重复测量")
            for row in samples:
                vector(tuple(row), 4)
                require(delta(samples[0], row) <= 0.002, "手位测量不稳定")
                for q, lo, hi, hard in zip(row, limits["min_rad"], limits["max_rad"], HAND_MAX, strict=True):
                    require(max(0, lo) <= q <= min(hi, hard) - 0.02, "手位原件超出限位")
            opened.append([median(column) for column in zip(*samples, strict=True)])
        for op, cl, lo, hi, hard in zip(*opened, limits["min_rad"], limits["max_rad"], HAND_MAX, strict=True):
            require(
                max(0, lo) <= min(op, cl) and max(op, cl) <= min(hi, hard) - 0.02 and abs(op - cl) > 0.02,
                "手部行程或限位不符",
            )
        records["strokes"] = tuple(map(tuple, opened))
        for name in ("stop", "disconnect"):
            for row in records[name]["rows"]:
                for angle, lo, hi, hard in zip(
                    row["hand_rad"], limits["min_rad"], limits["max_rad"], HAND_MAX, strict=True
                ):
                    require(max(0, lo) <= angle <= min(hi, hard) - 0.02, "手部停止记录超出限位")
    return dict(manifest=manifest, elapsed_ns=elapsed_ns, **records)
