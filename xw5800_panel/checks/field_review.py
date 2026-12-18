"""Read-only field measurements and cross-checks. No actuator, broker, or calibration writer."""

import argparse
from datetime import datetime
from http.client import HTTPConnection
import json
import math
import os
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "checks")]
from field_evidence import delta, review  # noqa: E402
from live_station import SITE, calibration  # noqa: E402
from record_preview import sample  # noqa: E402
from step_geometry import require  # noqa: E402

NEED = {
    "arm": "腰膝姿态、末端目标停止与断链实测",
    "hand": "G3 四槽开闭及限位、保持停止与断链实测",
}
COMMON = "实机资产号、排他联锁记录和独立见证的原始记录"


def capture(label: str) -> None:
    # Read the existing unarmed live page. Querying its state cannot grant a new session motion authority.
    conn = HTTPConnection("127.0.0.1", 8766, timeout=1)
    headers = {}
    rows = []
    try:
        for _ in range(12):
            row = sample(conn, headers)
            for name in ("head", "wrist"):
                camera = row["camera_status"][name]
                require(camera["ready"] and 0 <= camera["age_ms"] < 500, name + " 画面过期")
            rows.append(row)
            time.sleep(0.1)
    finally:
        conn.close()
    require(len({v["frame"] for v in rows}) == 1, "采集中坐标系改变")
    for key, tol in (("arm_joints", 0.001), ("hand_rad", 0.002), ("torso", math.degrees(0.002))):
        require(all(delta(v[key], rows[0][key]) <= tol for v in rows), key + " 采样不稳定，请先核实实机状态")
    for name in ("head", "wrist"):
        counts = [row["camera_status"][name]["frames"] for row in rows]
        require(counts[-1] > counts[0], name + " 画面未更新")
    folder = ROOT / "evidence"
    folder.mkdir(mode=0o700, exist_ok=True)
    path = folder / (label + datetime.now().strftime("-%Y%m%d-%H%M%S-%f.json"))
    with path.open("x") as out:
        json.dump({"source": "unarmed-readonly", "label": label, "observations": rows}, out, allow_nan=False)
    print(f"仅预览记录 {path}")
    print("腰、膝角度", rows[-1]["torso"], "手指弧度", rows[-1]["hand_rad"])


def main() -> None:
    os.umask(0o077)
    p = argparse.ArgumentParser(description="8766 分组验收。仅读取本机文件或正式模式未授权只读状态。")
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--capture", choices=("arm", "hand-open", "hand-closed"))
    mode.add_argument("--review", choices=tuple(NEED))
    p.add_argument("folder", nargs="?", type=Path)
    args = p.parse_args()
    if bool(args.review) != bool(args.folder):
        p.error("--review 需带独立验收记录目录，其余模式不接受目录")
    if args.capture:
        capture(args.capture)
    elif args.review:
        result = review(args.folder, args.review)
        for name, value in result["elapsed_ns"].items():
            print(f"{name} 从事件到连续静止复核 {value / 1e6:.3f} ms")
        if args.review == "arm":
            print("限定膝腰姿态 rad", result["posture"]["torso_knee_waist_rad"])
        else:
            print("实测开、闭端点 rad", *result["strokes"])
        print("原始记录内部一致。须现场复核来源、设备身份和验收签字。未写入标定或授权。")
    else:
        _, _, blocked, _, _ = calibration()
        print(f"本站标定文件 {SITE} " + ("已登记" if SITE.exists() else "缺失"))
        print(COMMON)
        for group, need in NEED.items():
            print(group, need if group in blocked else "已登记，仍需在线核对状态")
        print("步骤见 FIELD.md。工具不会直接授权。")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, TypeError, AttributeError, OSError, IndexError) as exc:
        raise SystemExit(f"未通过核对 · {exc}") from exc
