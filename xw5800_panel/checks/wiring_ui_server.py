"""Exercise the real HTTP handlers with only memory state and generated JPEGs."""

import base64
import json
from pathlib import Path
import sys
import threading
import time


def deny_devices(event, args):
    if event == "import" and args[0].split(".")[0] in {
        "rclpy",
        "cora",
        "discover",
        "live_start",
        "live_station",
        "camera_live",
    }:
        raise RuntimeError("Hardware import forbidden")
    if event in {"socket.connect", "socket.bind"} and args[1][0] != "127.0.0.1":
        raise RuntimeError("External network forbidden")
    if event == "subprocess.Popen":
        raise RuntimeError("Child processes forbidden")


sys.addaudithook(deny_devices)
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from live_server import LiveHTTPServer  # noqa: E402
from live_curves import CurveStore  # noqa: E402


class Fixture:
    fault = False
    delayed = False
    rest_ack = False

    def __init__(self, images):
        self.frames = {k: base64.b64decode(value, validate=True) for k, value in images.items()}
        self.history = []
        self.curves = CurveStore()
        now = time.monotonic()
        for i in range(40):
            t = now - 4 + i * 0.1
            self.curves.record_arm([0.1] * 7, [0.01] * 7, [0.5 + i * 0.05] * 7, t)
            self.curves.record_hand([1.0, 0.1, 0.1, 0.2], t)
            for finger in range(3):
                self.curves.record_tactile(finger, [0, finger + 1, i], t)

    def latest_frame(self, name):
        return self.frames[name], 5

    def curve_catalog(self):
        return self.curves.catalog()

    def curve_history(self, series, window):
        return self.curves.history(series, window)

    def snapshot(self):
        return dict(
            mode="live",
            arm=[1.1, 2.3, 0, 0, 1, -1],
            hand=[3, 4, 5, 6],
            torso=[4.8, 6.3],
            age_ms=7,
            ready=True,
            available=["x+", "x-", "grip+", "thumb-", "knee+"],
            blocked={"waist+": "替身腰部正向未核验"},
            reason="离线联调 · 合成数据",
            cameras=dict(head=True, wrist=True, external=False),
        )

    def execute(self, action, step, cancel):
        self.rest_ack = False
        self.history.append([action, step])
        if self.delayed:
            assert cancel.wait(1.8), "Missed cancellation"
            threading.Event().wait(0.20)
            self.rest_ack = True

    def close(self):
        pass


def main():
    fixture = Fixture(json.loads(input()))
    with LiveHTTPServer(fixture, 0, executor=fixture, manual=True) as server:
        thread = threading.Thread(target=server.serve_forever, args=(0.05,), daemon=True)
        thread.start()
        print(server.server_port, flush=True)
        try:
            for line in sys.stdin:
                cmd = line.strip()
                if cmd == "grant":
                    with server.lock:
                        assert len(server.pages) == 1
                        server.enable(next(iter(server.pages))[:8])
                elif cmd == "delay":
                    fixture.delayed = True
                elif cmd != "history":
                    raise ValueError("Unknown fixture instruction")
                print(json.dumps(fixture.history), flush=True)
        finally:
            server.shutdown()
            thread.join(1)


if __name__ == "__main__":
    main()
