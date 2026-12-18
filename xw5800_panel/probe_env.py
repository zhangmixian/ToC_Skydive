#!/usr/bin/env python3
"""Read-only machine summary for bringing up the panel on another Linux laptop.

Collects OS/Python/ROS checks, IPv4 interfaces and routes, and panel asset paths.
It does not probe the robot, open sockets, or modify network settings.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import platform
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
IP = shutil.which("ip") or "/usr/bin/ip"


def run(command: list[str]) -> dict:
    try:
        result = subprocess.run(command, capture_output=True, text=True, timeout=2, check=False)
    except (OSError, subprocess.SubprocessError) as exc:
        return {"ok": False, "error": str(exc)}
    return {
        "ok": result.returncode == 0,
        "code": result.returncode,
        "stdout": result.stdout.strip(),
        "stderr": result.stderr.strip(),
    }


def ip_json(args: list[str]) -> tuple[list | None, dict]:
    raw = run([IP, "-j", "-4", *args])
    if not raw["ok"]:
        return None, raw
    try:
        data = json.loads(raw["stdout"])
    except ValueError as exc:
        return None, {"ok": False, "error": f"invalid ip JSON: {exc}", "stdout": raw["stdout"]}
    return data if isinstance(data, list) else None, raw


def os_release() -> dict[str, str]:
    values = {}
    try:
        for line in Path("/etc/os-release").read_text().splitlines():
            if "=" in line:
                key, value = line.split("=", 1)
                values[key] = value.strip().strip('"')
    except OSError:
        pass
    return values


def file_state(path: Path) -> dict:
    state = {"path": str(path), "exists": path.exists()}
    if path.is_file():
        state["size"] = path.stat().st_size
    elif path.is_dir():
        state["directory"] = True
    return state


def asset_state(name: str, env_key: str | None, default: Path, markers: tuple[str, ...] = ()) -> dict:
    configured = os.environ.get(env_key) if env_key else None
    path = Path(configured).expanduser() if configured else default
    state = file_state(path)
    state["source"] = "env" if configured else "default"
    if state["exists"] and markers:
        state["markers"] = {marker: (path / marker).exists() for marker in markers}
    if state["exists"] and path.is_file() and path.suffix == ".npz":
        state["sha256"] = hashlib.sha256(path.read_bytes()).hexdigest()
    return state


def network() -> dict:
    addresses, address_raw = ip_json(["address", "show"])
    routes, route_raw = ip_json(["route", "show"])
    route_get, route_get_raw = ip_json(["route", "get", "192.168.25.10"])
    interfaces = []
    for link in addresses or []:
        name = link.get("ifname", "")
        path = Path("/sys/class/net") / name
        interfaces.append(
            {
                "ifname": name,
                "operstate": link.get("operstate"),
                "flags": link.get("flags", []),
                "physical": bool(name and name != "lo" and path.is_dir() and (path / "device").exists()),
                "wireless": bool(path.is_dir() and ((path / "wireless").exists() or (path / "phy80211").exists())),
                "addresses": [
                    {
                        "local": address.get("local"),
                        "prefixlen": address.get("prefixlen"),
                        "scope": address.get("scope"),
                    }
                    for address in link.get("addr_info", [])
                    if address.get("family") == "inet"
                ],
            }
        )
    return {
        "interfaces": interfaces,
        "routes": routes or [],
        "route_to_robot": route_get or [],
        "route_raw": route_get_raw,
        "address_raw": address_raw,
        "route_raw_all": route_raw,
    }


def collect() -> dict:
    ros = Path("/opt/ros/jazzy")
    required_ros = {
        "rclpy": ros / "lib/python3.12/site-packages/rclpy/__init__.py",
        "geometry_msgs": ros / "lib/python3.12/site-packages/geometry_msgs/msg/_pose_stamped.py",
        "sensor_msgs": ros / "lib/python3.12/site-packages/sensor_msgs/msg/_joint_state.py",
        "foxglove_msgs": ros / "lib/python3.12/site-packages/foxglove_msgs/msg/_compressed_video.py",
        "rmw_fastrtps_cpp": ros / "lib/librmw_fastrtps_cpp.so",
    }
    torso_default = ROOT / "vendor/openpi-drawer"
    runtime_default = ROOT / "vendor/runtime"
    runtime = Path(os.environ.get("XW5800_PANEL_RUNTIME") or runtime_default).expanduser()
    av_default = runtime / "av/__init__.py"
    info = {
        "hostname": platform.node(),
        "os": os_release(),
        "kernel": platform.release(),
        "architecture": platform.machine(),
        "python": sys.version.split()[0],
        "python_executable": sys.executable,
        "user": os.environ.get("USER") or str(os.getuid()),
        "ros_jazzy": {name: file_state(path) for name, path in required_ros.items()},
        "env": {
            key: value
            for key, value in sorted(os.environ.items())
            if key.startswith("XW5800_") or key in ("LD_LIBRARY_PATH", "AMENT_PREFIX_PATH", "ROS_DOMAIN_ID")
        },
        "network": network(),
        "assets": {
            "wrist_map": asset_state(
                "wrist_map", "XW5800_PANEL_WRIST_MAP", ROOT / "vendor/wrist_distance_map.npz"
            ),
            "motion_ws": asset_state(
                "motion_ws",
                "XW5800_PANEL_MOTION_WS",
                ROOT / "vendor/motion_client/ws/install",
                (
                    "lib/python3.12/site-packages/discover/srv/_motion_control.py",
                    "share/discover/srv/MotionControl.srv",
                ),
            ),
            "runtime": asset_state(
                "runtime", "XW5800_PANEL_RUNTIME", runtime_default, ("av", "PIL", "numpy")
            ),
            "av": asset_state("av", "XW5800_PANEL_AV", av_default),
            "torso_clock": asset_state(
                "torso_clock",
                "XW5800_PANEL_TORSO_CLOCK_ROOT",
                torso_default,
                ("cli-port/torso_clock.py", "root/examples/xw5800_bridge/torso.py", "python/cora"),
            ),
        },
    }
    try:
        sys.path.insert(0, str(ROOT))
        from live_transport import station_link

        interface, address = station_link()
        info["station_link"] = {"interface": interface, "address": address}
    except Exception as exc:  # noqa: BLE001 - probe should report, not fail
        info["station_link_error"] = f"{type(exc).__name__}: {exc}"
    return info


def print_text(info: dict) -> None:
    print(f"host: {info['hostname']}  os: {info['os'].get('PRETTY_NAME', '?')}  kernel: {info['kernel']}")
    print(f"python: {info['python']} ({info['python_executable']})  user: {info['user']}")
    print("\n[ROS 2 Jazzy]")
    for name, state in info["ros_jazzy"].items():
        print(f"  {name}: {'OK' if state['exists'] else 'MISSING'}  {state['path']}")
    print("\n[Network interfaces]")
    for item in info["network"]["interfaces"]:
        addresses = ", ".join(f"{a['local']}/{a['prefixlen']}" for a in item["addresses"]) or "-"
        kind = "wifi" if item["wireless"] else "ethernet" if item["physical"] else "virtual"
        print(f"  {item['ifname']}: {item['operstate']} {kind} addresses={addresses}")
    print("\n[Route to robot 192.168.25.10]")
    if info["network"]["route_to_robot"]:
        for route in info["network"]["route_to_robot"]:
            print(f"  {json.dumps(route, ensure_ascii=False)}")
    else:
        print(f"  unavailable: {info['network']['route_raw']}")
    print(f"\n[Panel station_link]")
    if "station_link" in info:
        print(f"  OK: {info['station_link']}")
    else:
        print(f"  FAIL: {info['station_link_error']}")
    print("\n[Assets]")
    for name, state in info["assets"].items():
        if name == "torso_clock" and not state["exists"]:
            print(
                f"  {name}: OPTIONAL/MISSING ({state['source']}) {state['path']}"
                "（默认放宽模式不需要；仅严格正式模式需要）"
            )
        else:
            print(f"  {name}: {'OK' if state['exists'] else 'MISSING'} ({state['source']}) {state['path']}")
        if "markers" in state:
            missing = [key for key, ok in state["markers"].items() if not ok]
            if missing:
                print(f"    missing markers: {', '.join(missing)}")
        if "sha256" in state:
            print(f"    sha256: {state['sha256']}")
    print("\n[Environment]")
    if info["env"]:
        for key, value in info["env"].items():
            print(f"  {key}={value}")
    else:
        print("  (no XW5800_* or ROS variables set)")
    print("\nShare this output (or `probe_env.py --json`) when reporting a laptop setup issue.")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json", action="store_true", help="print machine-readable JSON")
    args = parser.parse_args()
    info = collect()
    if args.json:
        print(json.dumps(info, ensure_ascii=False, indent=2))
    else:
        print_text(info)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
