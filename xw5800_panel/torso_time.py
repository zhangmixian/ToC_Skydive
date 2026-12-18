"""Isolated read-only Cora clock. Jazzy and Cora require incompatible DDS libraries."""

import hashlib
import json
import os
from pathlib import Path
import sys
import time

ROOT = Path(
    os.environ.get("XW5800_PANEL_TORSO_CLOCK_ROOT")
    or Path.home() / ".local/share/openpi-drawer/releases/c8808afb/opt/openpi-drawer"
).expanduser()
FILES = {
    "cli-port/torso_clock.py": "3880b340c3aa7e68ac3b4bf4c2c2466bb3c9e6908dca13052519f2f4169f76b8",
    "root/examples/xw5800_bridge/torso.py": "f3a09a657982d76bdc8627d9b408b16771f11efffed30725603a3273b8de23bb",
}


def main():
    pipe = os.fdopen(os.dup(1), "w", buffering=1)
    os.dup2(2, 1)
    for name, digest in FILES.items():
        path = ROOT / name
        if path.is_symlink() or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise RuntimeError("本机腰膝校时依赖版本不符")
    sys.path.extend(
        [
            str(Path(__file__).resolve().parent),
            *(str(ROOT / k) for k in ("python", "cli-port", "root/examples/xw5800_bridge")),
        ]
    )
    import cora
    import torso_clock
    from live_start import route

    torso_clock.verify_sdk(cora)
    link = tuple(sys.argv[1:])
    if route() != link:
        raise RuntimeError("腰膝校时专网路径变更")
    cora.init(
        domain_id=0,
        participant_name="panel_torso_clock_readonly",
        use_shared_memory=False,
        use_udp=True,
        interface_whitelist=[link[1]],
    )
    try:
        clock = torso_clock.BodyClock(cora, "torso/manager")
        first_seen = None
        try:
            for line in sys.stdin:
                if line != "status\n" or route() != link:
                    raise RuntimeError("腰膝校时请求或专网路径变化")
                if clock._client.matched_servers != 1:
                    first_seen = None
                    print("missing", file=pipe)
                    continue
                if first_seen is None:
                    first_seen = time.monotonic()
                if time.monotonic() - first_seen < 0.5:
                    print("discovering", file=pipe)
                    continue
                try:
                    clock.sync()
                except torso_clock.ClockError as exc:
                    # A missing or late raw reply must never satisfy the next request.
                    # Discard the failed client and its entire correlation history.
                    print("failed " + str(exc).replace("\n", " "), file=pipe)
                    clock.close()
                    del clock
                    clock = torso_clock.BodyClock(cora, "torso/manager")
                    first_seen = None
                    continue
                anchor = clock._anchors[-1]
                before = torso_clock.raw_ns()
                wall = time.time_ns()
                now = torso_clock.raw_ns()
                if now - before > 100_000 or now - anchor.end > 1_000_000:
                    print("failed 本机调度超时", file=pipe)
                    continue
                print(json.dumps([anchor.start, anchor.end, anchor.source, wall - (now - anchor.end)]), file=pipe)
        finally:
            clock.close()
            del clock
    finally:
        cora.shutdown()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
