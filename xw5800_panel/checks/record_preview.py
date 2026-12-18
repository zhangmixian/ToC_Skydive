"""Record panel observations for review. No hardware clients or command requests."""

from datetime import datetime
from http.client import HTTPConnection
import json
import math
import os
from pathlib import Path
import time


def sample(connection: HTTPConnection, headers: dict) -> dict:
    connection.request("GET", "/api/state", headers=headers)
    result = connection.getresponse()
    body = json.loads(result.read())
    if result.status != 200 or body["mode"] != "live" or not body["preview"] or body["enabled"]:
        raise ValueError("需要 8766 实机只读预览")
    headers["X-Panel-Session"] = body["session"]
    if body["age_ms"] is None or body["age_ms"] > 250 or body["arm"] is None:
        raise ValueError("反馈不全或过期 · " + str(body.get("reason", "未知通道")))
    for key, size in (("arm_joints", 7), ("hand_rad", 4), ("torso", 2)):
        values = body[key]
        if values is None or len(values) != size or not all(math.isfinite(v) for v in values):
            raise ValueError("缺少有效反馈 " + key)
    return {
        "time_ns": time.time_ns(),
        "monotonic_ns": time.monotonic_ns(),
        **{k: body[k] for k in ("frame", "age_ms", "arm_joints", "hand_rad", "torso", "camera_status")},
    }


def main() -> None:
    os.umask(0o077)
    folder = Path(__file__).resolve().parents[1] / "evidence"
    folder.mkdir(mode=0o700, exist_ok=True)
    path = folder / ("preview-" + datetime.now().strftime("%Y%m%d-%H%M%S-%f") + ".jsonl")
    conn = HTTPConnection("127.0.0.1", 8766, timeout=1)
    headers = {}
    try:
        with path.open("x") as stream:
            for _ in range(30):
                stream.write(json.dumps(sample(conn, headers), allow_nan=False) + "\n")
                time.sleep(0.1)
    finally:
        conn.close()
    print(f"30 次只读预览采样，不能作为停稳或断链试验证明。{path}")


if __name__ == "__main__":
    main()
