"""Watch preview telemetry only. Stop on a live control page or when the panel is gone."""

from collections import Counter
from datetime import datetime
import fcntl
from http.client import HTTPConnection
from http.client import HTTPException
import json
from logging import getLogger
from logging.handlers import RotatingFileHandler
import math
import os
from pathlib import Path
import re
import signal
from threading import Event
import time

PANEL = Path(__file__).resolve().parents[1]
EVIDENCE = PANEL / "evidence"
LOG = EVIDENCE / "preview-watch.jsonl"
RECORDS = {
    "review.json",
    "interlock.json",
    "stop.json",
    "disconnect.json",
    "posture.json",
    "open.json",
    "closed.json",
    "limits.json",
}
CAMERAS = ("head", "wrist")
CHANNELS = {"arm": 6, "arm_joints": 7, "hand_rad": 4, "torso": 2}
STAMP_FIELDS = ("count", "at_ns", "delta_ns", "source_age_ns")


def evidence() -> dict:
    # New files trigger review. File presence does not imply successful acceptance.
    paths = [PANEL / "station-calibration.json"]
    paths.extend(p for p in EVIDENCE.rglob("*.json") if p.name in RECORDS)
    return {
        str(p.relative_to(PANEL)): p.stat().st_mtime_ns
        for p in paths
        if not p.is_symlink() and p.is_file()
    }


def read_panel() -> dict:
    # Never send a browser cookie or session header. At 5 s intervals this uses <=13 of 64 slots.
    conn = HTTPConnection("127.0.0.1", 8766, timeout=1)
    try:
        conn.request("GET", "/api/state")
        response = conn.getresponse()
        if response.status != 200:
            return {"state": "offline", "reason": f"HTTP {response.status}"}
        data = json.loads(response.read(65536))
    except (OSError, HTTPException, ValueError) as exc:
        return {"state": "offline", "reason": type(exc).__name__}
    finally:
        conn.close()
    if (
        not isinstance(data, dict)
        or data.get("mode") != "live"
        or data.get("preview") is not True
    ):
        return {"state": "stop", "reason": "not_live_preview"}
    if (
        data.get("enabled") is not False
        or data.get("busy") is not False
        or data.get("available") != []
    ):
        return {"state": "stop", "reason": "control_state_changed"}
    return summarize(data)


def valid_age(age: float | None, maximum: int) -> bool:
    return type(age) in (int, float) and 0 <= age <= maximum


def label(value: str) -> str:
    return re.sub(r"[a-fA-F0-9]{16,}", "[redacted]", value)[:320]


def diagnostics(data: dict) -> dict | None:
    # Never copy arbitrary response fields or session data into the journal.
    source = data.get("stamp_diagnostics")
    if not isinstance(source, dict) or type(source.get("epoch_ns")) is not int:
        return None
    channels = source.get("channels")
    records = {}
    for key in ("pose", "arm", "hand", "torso"):
        if not isinstance(channels, dict) or not isinstance(channels.get(key), dict):
            return None
        for kind in ("clock", "duplicate", "rollback"):
            item = channels[key].get(kind)
            if item is None:
                continue
            if not isinstance(item, dict) or any(
                type(item.get(k)) is not int for k in STAMP_FIELDS
            ):
                return None
            if item["count"] < 0:
                return None
            records[f"{key}.{kind}"] = {k: item[k] for k in STAMP_FIELDS}
    return {"epoch_ns": source["epoch_ns"], "records": records}


def stamp_delta(current: dict, prior: dict | None) -> tuple[str, dict]:
    counts = {k: item["count"] for k, item in current["records"].items()}
    if prior is None:
        return "baseline", {}
    if current["epoch_ns"] != prior["epoch_ns"]:
        return "restart", counts
    reset = False
    for key, old in prior["records"].items():
        if counts.get(key, 0) < old["count"]:
            reset = True
        else:
            counts[key] -= old["count"]
    return ("reset" if reset else "delta"), {k: n for k, n in counts.items() if n}


def summarize(data: dict) -> dict:
    reason = label(data["reason"])
    age = data.get("age_ms")
    channels = {}
    for key, size in CHANNELS.items():
        values = data.get(key)
        channels[key] = (
            valid_age(age, 250)
            and isinstance(values, list)
            and len(values) == size
            and all(type(v) in (float, int) and math.isfinite(v) for v in values)
        )
    cameras = {}
    for name in CAMERAS:
        item = data.get("camera_status", {}).get(name, {})
        delay = item.get("age_ms")
        frames = item.get("frames")
        # Older previews omit per-eye metadata when all joint samples expire.
        # Only a reported fault or a measured age/count may establish failure.
        reported = data["cameras"].get(name)
        ok = None
        if reported is False or item.get("ready") is False:
            ok = False
        elif (
            reported is True
            and item.get("ready") is True
            and type(frames) is int
            and type(delay) in (int, float)
        ):
            ok = valid_age(delay, 500)
        cameras[name] = {
            "frames": frames if type(frames) is int else None,
            "age_ms": round(delay, 2)
            if type(delay) in (int, float) and math.isfinite(delay)
            else None,
            "ok": ok,
            "reason": "相机状态未提供" if ok is None else label(item.get("reason", "")),
        }
    return {
        "state": "preview",
        "reason": reason,
        "clock_error": "时钟异常" in reason,
        "nonincreasing_stamp": "源戳重复" in reason or "源戳倒退" in reason,
        "stamp_diagnostics": diagnostics(data),
        "channels": channels,
        "age_ms": age if valid_age(age, 250) else None,
        "cameras": cameras,
        "blocked": {
            key: label(data.get("blocked", {}).get(key, ""))
            for key in ("arm", "hand", "torso")
        },
    }


def health(sample: dict, previous: dict) -> dict:
    status = {
        k: sample[k]
        for k in ("state", "channels", "blocked", "clock_error")
        if k in sample
    }
    status["reason"] = re.sub(r"-?\d+(?:\.\d+)? ms", "* ms", sample["reason"])
    for name, cam in sample.get("cameras", {}).items():
        before = previous.get("cameras", {}).get(name, {}).get("frames")
        status[name] = (
            cam["ok"]
            and cam["frames"] is not None
            and (before is None or cam["frames"] > before)
        )
        status[name + "_reason"] = cam["reason"]
    return status


def watch() -> None:
    stopping = Event()
    signal.signal(signal.SIGTERM, lambda *_: stopping.set())
    signal.signal(signal.SIGINT, lambda *_: stopping.set())
    logger = getLogger("preview-watch")
    logger.setLevel("INFO")
    logger.addHandler(
        RotatingFileHandler(LOG, maxBytes=2_000_000, backupCount=2, encoding="utf-8")
    )

    def write(event: str, **details) -> None:
        record = {
            "at": datetime.now().astimezone().isoformat(timespec="milliseconds"),
            "monotonic_ns": time.monotonic_ns(),
            "event": event,
            **details,
        }
        logger.info(json.dumps(record, ensure_ascii=False, allow_nan=False))

    previous, last_status, records, peak = {}, {}, {}, {}
    totals = Counter()
    prior = None
    rejected = Counter()
    last_summary = time.monotonic()
    offline_since = None
    while not stopping.is_set():
        sample = read_panel()
        now = time.monotonic()
        if sample["state"] == "stop":
            write("end", reason=sample["reason"])
            return
        status = health(sample, previous)
        totals["samples"] += 1
        if sample["state"] == "offline":
            totals["offline"] += 1
            if offline_since is None:
                offline_since = now
            if now - offline_since >= 300:
                write("end", reason="offline_5min")
                return
        else:
            offline_since = None
            current_stamps = sample["stamp_diagnostics"]
            if current_stamps is not None:
                event, changes = stamp_delta(current_stamps, prior)
                if event != "delta":
                    write("stamp_" + event, diagnostics=current_stamps)
                rejected.update(changes)
                prior = current_stamps
            else:
                totals["no_stamp_counters"] += 1
            totals["clock_errors"] += int(sample["clock_error"])
            totals["nonincreasing_stamps"] += int(sample["nonincreasing_stamp"])
            for key in (*CHANNELS, *CAMERAS):
                valid = status["channels"].get(key, status.get(key))
                if valid is None:
                    totals[key + "_unknown"] += 1
                elif not valid:
                    totals[key + "_missing"] += 1
            for name, value in (("feedback", sample), *sample["cameras"].items()):
                if value["age_ms"] is not None:
                    peak[name] = max(peak.get(name, 0), value["age_ms"])
        current = evidence()
        if not previous or current != records:
            write("evidence_inventory", files=current)
            records = current
        if status != last_status or now - last_summary >= 60:
            summary = now - last_summary >= 60
            write(
                "summary" if summary else "change",
                sample=sample,
                health=status,
                counts=totals,
                max_age_ms=peak,
                stamp_rejects=rejected,
            )
            if summary:
                totals.clear()
                peak.clear()
                rejected.clear()
                last_summary = now
        previous, last_status = sample, status
        stopping.wait(5)
    write("end", reason="operator_stop")


if __name__ == "__main__":
    os.umask(0o077)
    EVIDENCE.mkdir(mode=0o700, exist_ok=True)
    with (EVIDENCE / ".preview-watch.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        watch()
